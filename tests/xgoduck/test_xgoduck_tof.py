"""Freshness, invalidation and exact grid representation for the real ToF API."""
from copy import deepcopy
import math
from pathlib import Path
import struct
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ros2_ws/src/xgoduck/xgoduck_bridge"))
from xgoduck_bridge.tof import TofFrame, TofState, color_view, range_bytes


def packet():
    distances = [100+i for i in range(64)]
    return dict(state="ranging", resolution=[8, 8], seq=10, sample_ms=2000, age_ms=100,
                fresh=True, distance_mm=distances, target_status=[5]*64, target_count=[1]*64,
                grid_mm=[list(reversed(distances[r*8:r*8+8])) for r in range(8)])


class TofTests(unittest.TestCase):
    def test_orientation_and_per_zone_quality_match_vendor_grid(self):
        data = packet()
        for index, status, count, distance in ((0, 255, 1, 100), (1, 5, 0, 101), (2, 5, 1, 0), (3, 9, 1, 103)):
            data['target_status'][index], data['target_count'][index], data['distance_mm'][index] = status, count, distance
            data['grid_mm'][index//8][7-index%8] = distance if index == 3 else None
        frame = TofFrame.decode(data)
        self.assertEqual(frame.distance_mm[:8], (107,106,105,104,103,0,101,100))
        self.assertEqual(frame.zone_valid[:8], (True,True,True,True,True,False,False,False))
        self.assertEqual(frame.target_status[4], 9)

    def test_transport_and_elapsed_time_count_against_freshness(self):
        state = TofState(.6)
        state.receive(packet(), 10., 10.1, 100_100_000_000)
        values, mask, status = state.snapshot(10.49)
        self.assertTrue(status['fresh'])
        self.assertAlmostEqual(values[0], .107)
        self.assertEqual(state.stamp_ns, 99_950_000_000)
        values, mask, status = state.snapshot(10.51)
        self.assertFalse(status['fresh'])
        self.assertFalse(any(mask))
        self.assertTrue(all(math.isnan(v) for v in values))

    def test_duplicate_frames_cannot_extend_lifetime_or_change_stamp(self):
        state = TofState(.6)
        state.receive(packet(), 10., 10.1, 100_100_000_000)
        stamp = state.stamp_ns
        same = packet() | {'age_ms': 0}
        state.receive(same, 10.3, 10.4, 100_400_000_000)
        self.assertEqual(state.stamp_ns, stamp)
        self.assertFalse(state.snapshot(10.51)[2]['fresh'])

    def test_source_staleness_and_http_errors_clear_previous_ranges(self):
        state = TofState(.6)
        state.receive(packet(), 1., 1.01, 100_000_000_000)
        self.assertTrue(state.snapshot(1.02)[2]['usable'])
        state.fail('timeout')
        self.assertFalse(state.snapshot(1.03)[2]['usable'])
        stale = packet() | {'seq':11,'sample_ms':2200,'fresh':False}
        stale['grid_mm'] = [[None]*8 for _ in range(8)]
        state.receive(stale, 1.1, 1.2, 100_200_000_000)
        self.assertFalse(state.snapshot(1.21)[2]['fresh'])
        good = packet() | {'seq':12,'sample_ms':2400}
        state.receive(good, 1.3, 1.31, 100_310_000_000)
        self.assertTrue(state.snapshot(1.32)[2]['usable'])

    def test_empty_startup_and_counter_regression_do_not_create_measurements(self):
        state = TofState()
        state.receive({'state':'initializing'}, 1., 1.01, 100_000_000_000)
        self.assertFalse(state.snapshot(1.02)[2]['usable'])
        state.receive(packet(), 2., 2.01, 101_000_000_000)
        with self.assertRaisesRegex(ValueError, 'regressed'):
            state.receive(packet() | {'seq':9,'sample_ms':1000}, 3., 3.01, 102_000_000_000)

    def test_malformed_packets_and_grid_mismatch_are_rejected(self):
        changes = ({'resolution':[4,4]}, {'fresh':1}, {'seq':True}, {'age_ms':-1},
                   {'age_ms':float('nan')}, {'distance_mm':[1]*63}, {'target_count':[1]*65},
                   {'grid_mm':[[0]*8 for _ in range(8)]})
        for change in changes:
            with self.subTest(change=change), self.assertRaises(ValueError):
                TofFrame.decode(packet() | change)
        for key in ('distance_mm','target_count','target_status'):
            data=deepcopy(packet()); data[key][0]=True
            with self.subTest(key=key), self.assertRaises(ValueError):
                TofFrame.decode(data)

    def test_image_encoding_preserves_metres_nan_and_invalid_color(self):
        state = TofState()
        state.receive(packet(), 1., 1.01, 100_000_000_000)
        values, mask, _ = state.snapshot(1.02)
        packed = range_bytes(values)
        self.assertEqual(len(packed), 256)
        self.assertAlmostEqual(struct.unpack('<64f',packed)[0], .107, places=7)
        state.fail('offline')
        values, mask, _ = state.snapshot(1.03)
        self.assertTrue(all(math.isnan(v) for v in struct.unpack('<64f',range_bytes(values))))
        rgb = color_view(values,mask)
        self.assertEqual(len(rgb), 256*256*3)
        self.assertEqual(rgb[:3], bytes((40,40,40)))
        self.assertEqual(rgb[31*3:32*3], b'\x00\x00\x00')


if __name__ == '__main__':
    unittest.main()

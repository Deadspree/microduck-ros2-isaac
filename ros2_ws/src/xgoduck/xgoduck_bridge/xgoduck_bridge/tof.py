"""Validate and display VL53L5CX snapshots without ROS or geometry assumptions."""
from dataclasses import dataclass
import math
import struct


def integer(value, name, minimum=0, maximum=None):
    if type(value) is not int or value < minimum or (maximum is not None and value > maximum):
        raise ValueError(f"Invalid ToF {name}")
    return value


def finite(value, name):
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        raise ValueError(f"Invalid ToF {name}")
    return float(value)


@dataclass(frozen=True)
class TofFrame:
    state: str
    seq: int | None
    sample_ms: int | None
    age_ms: float
    fresh: bool
    distance_mm: tuple
    target_status: tuple
    target_count: tuple
    zone_valid: tuple

    @classmethod
    def decode(cls, packet):
        if not isinstance(packet, dict) or not isinstance(packet.get("state"), str):
            raise ValueError("Expected a ToF state object")
        state = packet["state"]
        if state != "ranging":
            return cls(state, None, None, 0., False, (0,)*64, (255,)*64, (0,)*64, (False,)*64)
        if packet.get("resolution") != [8, 8] or type(packet.get("fresh")) is not bool:
            raise ValueError("Expected an 8x8 ToF snapshot with an explicit freshness flag")
        seq = integer(packet.get("seq"), "seq")
        sample = integer(packet.get("sample_ms"), "sample_ms")
        age = finite(packet.get("age_ms"), "age_ms")
        arrays = []
        for name, low, high in (("distance_mm", -32768, 32767), ("target_status", 0, 255), ("target_count", 0, 255)):
            values = packet.get(name)
            if not isinstance(values, list) or len(values) != 64:
                raise ValueError(f"Expected 64 ToF {name} entries")
            # Match the vendor grid: reverse columns within each row, not rows.
            arrays.append(tuple(integer(values[r*8+7-c], name, low, high)
                                for r in range(8) for c in range(8)))
        grid = packet.get("grid_mm")
        if not isinstance(grid, list) or len(grid) != 8 or any(not isinstance(row, list) or len(row) != 8 for row in grid):
            raise ValueError("Expected an 8x8 filtered ToF grid")
        distances, statuses, counts = arrays
        valid = []
        for index, (distance, status, count) in enumerate(zip(*arrays)):
            cell = grid[index//8][index%8]
            if cell is not None and (type(cell) is not int or cell != distance):
                raise ValueError("ToF filtered grid differs from raw distances or expected column order")
            valid.append(packet["fresh"] and cell is not None and distance > 0 and count > 0 and status in (5, 9))
        return cls(state, seq, sample, age, packet["fresh"], distances, statuses, counts, tuple(valid))


class TofState:
    """A duplicate packet cannot extend a sample's finite useful lifetime."""
    def __init__(self, max_age_s=.6):
        if not math.isfinite(max_age_s) or not 0.1 <= max_age_s <= 1.:
            raise ValueError("ToF maximum age must be between 0.1 and 1 second")
        self.max_age_s = max_age_s
        self.frame = None
        self.key = None
        self.deadline = -math.inf
        self.stamp_ns = 0
        self.connected = False
        self.error = "waiting_for_tof"
        self.roundtrip_ms = None
        self.received_at = None

    def receive(self, packet, started, finished, received_wall_ns):
        frame = TofFrame.decode(packet)
        elapsed = max(0., finished-started)
        if (self.frame and self.frame.state == "ranging" and frame.state == "ranging"
                and (frame.seq < self.frame.seq or frame.sample_ms < self.frame.sample_ms)):
            raise ValueError("ToF source counter regressed; restart the publisher after checking the robot clock/reset")
        candidate = finished + self.max_age_s - frame.age_ms/1000 - elapsed
        key = (frame.seq, frame.sample_ms)
        if key == self.key:
            self.deadline = min(self.deadline, candidate)
        else:
            self.deadline = candidate
            # Approximate acquisition time; HTTP asymmetry/clock offsets and
            # sensor integration timing still require calibration before SLAM.
            self.stamp_ns = max(0, received_wall_ns-round((frame.age_ms/1000+elapsed/2)*1e9))
        self.frame, self.key = frame, key
        self.connected, self.error = True, ""
        self.roundtrip_ms, self.received_at = elapsed*1000, finished

    def fail(self, reason):
        self.connected, self.error = False, str(reason)

    def snapshot(self, now):
        frame = self.frame
        reason = self.error
        if self.connected and frame:
            if frame.state != "ranging": reason = "sensor_" + frame.state
            elif not frame.fresh: reason = "runtime_reports_stale"
            elif now >= self.deadline: reason = "sample_or_transport_too_old"
        fresh = bool(self.connected and frame and not reason)
        mask = frame.zone_valid if fresh else (False,)*64
        if fresh and not any(mask):
            reason = "no_valid_zones"
        distances = tuple(d/1000 if valid else math.nan
                          for d, valid in zip(frame.distance_mm if frame else (0,)*64, mask))
        status = {
            "connected": self.connected, "fresh": fresh, "usable": any(mask), "reason": reason,
            "source_state": frame.state if frame else None,
            "source_seq": frame.seq if frame else None, "source_sample_ms": frame.sample_ms if frame else None,
            "source_age_ms": frame.age_ms if frame else None,
            "conservative_age_ms": max(0., (now-self.deadline+self.max_age_s)*1000) if frame else None,
            "http_roundtrip_ms": self.roundtrip_ms, "max_age_s": self.max_age_s,
            "valid_zones": sum(mask), "resolution": [8, 8],
            "ordering": "vendor grid: native rows, reversed columns",
            "timestamp_method": "HTTP midpoint minus reported age; estimated, not synchronized",
            "target_status": list(frame.target_status) if frame else [],
            "target_count": list(frame.target_count) if frame else [],
            "grid_mm": [[round(distances[r*8+c]*1000) if mask[r*8+c] else None for c in range(8)] for r in range(8)],
        }
        return distances, mask, status


def range_bytes(distances):
    return struct.pack("<64f", *distances)


def color_view(distances, mask, maximum_m=2., cell_size=32):
    if not math.isfinite(maximum_m) or maximum_m <= 0:
        raise ValueError("Color display maximum must be positive")
    rows = []
    for row in range(8):
        pixels = bytearray()
        for col in range(8):
            index = row*8+col
            if mask[index]:
                value = min(1., max(0., distances[index]/maximum_m))
                color = bytes((round(255*(1-value)), round(255*(1-abs(2*value-1))), round(255*value)))
            else:
                color = bytes((40, 40, 40))
            pixels.extend(color*(cell_size-1) + b'\x00\x00\x00')
        rows.extend([bytes(pixels)]*(cell_size-1) + [b'\x00'*(8*cell_size*3)])
    return b''.join(rows)

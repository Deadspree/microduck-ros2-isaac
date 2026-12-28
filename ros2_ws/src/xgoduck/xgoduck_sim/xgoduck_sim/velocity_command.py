"""Bounded planar velocity requests with a receipt-time watchdog, independent of ROS."""
import math


class VelocityCommand:
    MAX_FORWARD = .1
    MAX_YAW = .3

    def __init__(self, timeout_s=.5):
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("Command timeout must be finite and positive")
        self.timeout_s = timeout_s
        self.received_at = None
        self.requested = self.target = (0., 0., 0.)
        self.limited = self.invalid = False
        self.reason = "No command received"
        self.accepted_count = self.rejected_count = 0

    def receive(self, components, now):
        """Components follow Twist: linear xyz, then angular xyz; times are monotonic."""
        try:
            values = tuple(float(value) for value in components)
            if len(values) != 6 or not all(math.isfinite(v) for v in values):
                raise ValueError("All six Twist components must be finite")
            vx, vy, vz, wx, wy, wz = values
            if any(v != 0. for v in (vy, vz, wx, wy)) or vx < 0.:
                raise ValueError("Use forward linear.x >= 0 and angular.z; other axes must be zero")
        except (ValueError, TypeError) as error:
            self.target = self.requested = (0., 0., 0.)
            self.invalid, self.limited = True, False
            self.reason = str(error)
            self.received_at = now
            self.rejected_count += 1
            return False
        self.requested = (vx, 0., wz)
        self.target = (min(vx, self.MAX_FORWARD), 0., max(-self.MAX_YAW, min(wz, self.MAX_YAW)))
        self.limited = self.target != self.requested
        self.invalid = False
        self.received_at = now
        self.reason = "Request limited to simulation speed bounds" if self.limited else "Valid command"
        self.accepted_count += 1
        return True

    def sample(self, now, *, ready=True, fallen=False):
        age = None if self.received_at is None else max(0., now - self.received_at)
        command = (0., 0., 0.)
        if fallen:
            state = "fallen"
        elif not ready:
            state = "settling"
        elif self.invalid:
            state = "invalid"
        elif age is None:
            state = "waiting"
        elif age >= self.timeout_s:
            state = "timed_out"
        else:
            command = self.target
            state = "active" if any(command) else "stopped"
        return {
            "state": state, "requested": list(self.requested), "applied": list(command),
            "age_wall_s": age, "timeout_wall_s": self.timeout_s,
            "limited": self.limited, "reason": self.reason,
            "accepted_count": self.accepted_count, "rejected_count": self.rejected_count,
        }

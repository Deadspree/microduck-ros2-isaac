"""HTTP transport and command checks, usable without ROS or third-party packages."""
from __future__ import annotations

import argparse
import json
import math
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener


ZERO = (0.0, 0.0, 0.0)
# Initial commissioning bounds, deliberately below the runtime's own limits.
LIMITS = (0.05, 0.0, 0.2)


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def validate_twist(values):
    values = tuple(values)
    if len(values) != 3 or any(not finite_number(x) for x in values):
        raise ValueError("Velocity must contain three finite numbers")
    if any(abs(x) > limit for x, limit in zip(values, LIMITS)):
        raise ValueError("Commissioning limits: |vx| <= 0.05 m/s, vy = 0, |wz| <= 0.2 rad/s")
    return values


def motion_problem(status):
    """Require the inspected runtime's ordinary walking state; missing data blocks."""
    expected = {
        "mode": "policy", "input_source": "web", "enabled": True,
        "control_ready": True, "full_robot_ready": True, "imu_ok": True,
        "fault_hold": False, "bridge_recovery": False, "mcu_watchdog": False,
    }
    for key, value in expected.items():
        actual = status.get(key)
        if type(actual) is not type(value) or actual != value:
            return f"Runtime is not ready: {key} must be {value!r}"
    for key, maximum in (("feedback_age_ms", 150), ("mcu_command_age_us", 150000)):
        age = status.get(key)
        if not finite_number(age) or not 0 <= age < maximum:
            return f"Runtime feedback is stale or missing: {key}"
    if status.get("active_model") != "xgoduck_walk.onnx":
        return "Ordinary xgoduck_walk.onnx must be active"
    roller, battery = status.get("roller"), status.get("battery")
    if not isinstance(roller, dict) or roller.get("enabled") is not False:
        return "Ordinary feet are required; roller mode must be off"
    if not isinstance(battery, dict) or battery.get("low") is not False:
        return "Battery status is missing or low battery protection is active"
    return ""


class VelocityGate:
    """Expire commands and require neutral after startup, rejection, or a fault."""

    def __init__(self, timeout=0.3):
        if not finite_number(timeout) or not 0.1 <= timeout <= 0.5:
            raise ValueError("Command timeout must be between 0.1 and 0.5 seconds")
        self.timeout = timeout
        self.invalidate()

    def invalidate(self):
        self.values = ZERO
        self.received_at = None
        self.needs_neutral = True

    def receive(self, values, now):
        try:
            values = validate_twist(values)
        except ValueError:
            self.invalidate()
            raise
        if values == ZERO:
            self.needs_neutral = False
        if not self.needs_neutral:
            self.values, self.received_at = values, now

    def select(self, now, ready):
        if not ready:
            self.invalidate()
        elif (self.received_at is not None
                and not 0 <= now - self.received_at < self.timeout):
            if self.values != ZERO:
                self.invalidate()
            else:
                # A healthy robot may wait stationary after an explicit neutral.
                self.received_at = None
        return self.values


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        raise ValueError("Runtime redirects are not supported")


class RuntimeClient:
    def __init__(self, robot_url, timeout=0.15, allow_motion=False):
        parsed = urlsplit(robot_url)
        if (parsed.scheme not in ("http", "https") or not parsed.hostname
                or parsed.username or parsed.password or parsed.query or parsed.fragment
                or parsed.path not in ("", "/")):
            raise ValueError("robot_url must be an origin such as http://192.168.1.42:9527")
        maximum_timeout = 0.25 if allow_motion else 2.0
        if not finite_number(timeout) or not 0 < timeout <= maximum_timeout:
            raise ValueError(f"HTTP timeout must be greater than zero and at most {maximum_timeout:g} seconds")
        self.url, self.timeout = robot_url.rstrip("/"), timeout
        self.allow_motion = allow_motion
        # Robot traffic must stay direct even when the PC has HTTP proxy settings.
        self.opener = build_opener(ProxyHandler({}), NoRedirect())

    def _request(self, path, body=None):
        req = Request(
            self.url + path,
            data=None if body is None else json.dumps(body, allow_nan=False).encode(),
            headers={"Content-Type": "application/json"},
        )
        with self.opener.open(req, timeout=self.timeout) as response:
            if response.geturl() != req.full_url:
                raise ValueError("Runtime redirects are not supported")
            payload = response.read(1024 * 1024 + 1)
        if len(payload) > 1024 * 1024:
            raise ValueError("Runtime response exceeds 1 MiB")
        result = json.loads(payload)
        if not isinstance(result, dict):
            raise ValueError("Runtime response must be a JSON object")
        return result

    def status(self):
        result = self._request("/api/status")
        if not isinstance(result.get("mode"), str) or "feedback_age_ms" not in result:
            raise ValueError("Unrecognized XGO Duck status; check the installed runtime version")
        return result

    def command(self, values):
        if not self.allow_motion:
            raise ValueError("Motion forwarding is disabled")
        values = validate_twist(values)
        result = self._request("/api/command", {"twist": list(values)})
        if result.get("ok") is not True or "ignored" in result:
            raise ValueError(f"Runtime did not accept the command: {result}")
        return result

    def tof_status(self):
        result = self._request("/api/tof/status")
        if not isinstance(result.get("state"), str):
            raise ValueError("Unrecognized ToF status; check the installed DRADUCK runtime")
        return result


def main():
    parser = argparse.ArgumentParser(description="Read XGO Duck status without enabling motors")
    parser.add_argument("robot_url", help="For example http://192.168.1.42:9527")
    parser.add_argument("--http-timeout-s", type=float, default=1.0,
                        help="Read-only request timeout, up to 2 seconds (default: 1)")
    args = parser.parse_args()
    try:
        status = RuntimeClient(args.robot_url, timeout=args.http_timeout_s).status()
    except (OSError, ValueError) as exc:
        parser.exit(1, f"Could not read XGO Duck: {exc}\n")
    keys = ("mode", "input_source", "enabled", "active_model", "motors",
            "servo_ids", "imu_ok", "feedback_age_ms", "full_robot_ready", "battery")
    print(json.dumps({key: status.get(key) for key in keys}, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()

"""Task checks for the XGO commissioning course; no simulation dependencies."""
import math


def assess(scenario, trace):
    active = [i for i, sample in enumerate(trace) if any(sample["command"])]
    begin = trace[max(0, active[0]-1)] if active else trace[0]
    end = trace[active[-1]] if active else trace[-1]
    stable = all(not sample["fallen"] for sample in trace)
    forward = end["xyz_m"][0] - begin["xyz_m"][0]
    yaw = end["yaw_rad"] - begin["yaw_rad"]
    expected_yaw = sum(sample["command"][2] * .02 for sample in trace)
    final_window = [sample for sample in trace if sample["time_s"] >= trace[-1]["time_s"] - 1.]
    speed_rms = math.sqrt(sum(s["planar_speed_m_s"]**2 for s in final_window) / len(final_window))
    rest = trace[active[-1]+1:] if active else trace
    stopped_drift = (max(math.dist(s["xyz_m"][:2], end["xyz_m"][:2]) for s in rest)
                     if rest else None)
    checks = {"stayed_upright": stable}
    if scenario == "stand":
        checks["position_drift_under_5cm"] = math.dist(trace[0]["xyz_m"][:2], trace[-1]["xyz_m"][:2]) < .05
    if scenario in ("walk", "stop", "arc"):
        checks["forward_progress_over_20cm"] = forward > .2
    if scenario in ("turn", "arc"):
        # Initial commissioning tolerance, not a certified tracking specification.
        checks["yaw_error_under_50pct"] = abs(yaw - expected_yaw) < .5 * abs(expected_yaw)
    if scenario in ("stand", "stop", "turn", "arc"):
        checks["final_rms_speed_under_2cm_s"] = speed_rms < .02
    if scenario in ("stop", "turn", "arc"):
        checks["drift_after_stop_under_5cm"] = stopped_drift is not None and stopped_drift < .05
    return {
        "checks": checks, "passed": all(checks.values()),
        "active_forward_displacement_m": forward,
        "active_yaw_deg": math.degrees(yaw), "requested_yaw_deg": math.degrees(expected_yaw),
        "final_second_rms_speed_m_s": speed_rms,
        "max_displacement_after_stop_m": stopped_drift,
    }

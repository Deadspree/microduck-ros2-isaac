#!/usr/bin/env python3
"""Evaluate nominal and boundary dynamics; preserve failures in a compact report."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path

from run_xgoduck_baseline import ROOT, rollout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--nominal-only", action="store_true")
    args = parser.parse_args()
    if args.output_dir.exists():
        raise ValueError("Choose a new output directory to preserve previous results")
    args.output_dir.mkdir(parents=True)
    settings = [("nominal", 3, .5, 7.7)]
    if not args.nominal_only:
        settings += [("no_delay", 0, .5, 7.7), ("max_delay", 6, .5, 7.7),
                     ("low_grip_low_voltage", 6, .2, 7.4), ("high_grip_high_voltage", 0, .8, 8.)]
    trials = []
    for label, lag, friction, voltage in settings:
        for scenario in ("stand", "walk", "stop", "turn", "arc"):
            output = args.output_dir / f"{label}-{scenario}.json"
            options = argparse.Namespace(scenario=scenario, profile="runtime", duration=8.,
                                         delay_steps=lag, friction=friction, voltage=voltage,
                                         output=output, video=None)
            rollout(options, quiet=True)
            summary = json.loads(output.read_text())["summary"]
            trials.append({"condition": label, "scenario": scenario,
                           "completed_without_fall": summary["completed_without_fall"],
                           "duration_s": summary["simulated_duration_s"],
                           "final_xyz_m": summary["final_xyz_m"],
                           "max_tilt_deg": summary["max_tilt_deg"],
                           "assessment": summary["assessment"], "trace_file": output.name})
            print(f"{label}/{scenario}: upright={summary['completed_without_fall']} "
                  f"task_pass={summary['assessment']['passed']}", flush=True)
    lock = json.loads((ROOT / "robots/xgoduck/sources.lock.json").read_text())
    report = {"created_utc": datetime.now(timezone.utc).isoformat(),
              "integration_sha256": {name: hashlib.sha256((Path(__file__).resolve().parent / name).read_bytes()).hexdigest()
                                     for name in ("run_xgoduck_baseline.py", "evaluate_xgoduck.py", "xgoduck_metrics.py")},
              "source_commits": {s["repo"]: s["commit"] for s in lock["sources"]},
              "toolchain": summary["toolchain"], "policy_sha256": summary["policy_sha256"],
              "home_difference_from_export_deg": summary["home_difference_from_export_deg"],
              "mass_kg": summary["mass_kg"], "actuated_joints": summary["actuated_joints"],
              "passive_backlash_joints": summary["passive_backlash_joints"],
              "limitations": summary["limitations"],
              "trial_count": len(trials),
              "upright_count": sum(t["completed_without_fall"] for t in trials),
              "tracking_pass_count": sum(t["assessment"]["passed"] for t in trials),
              "trials": trials}
    path = args.output_dir / "summary.json"
    path.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print(f"Saved {path}: {report['upright_count']}/{len(trials)} upright, "
          f"{report['tracking_pass_count']}/{len(trials)} task checks passed")
    # Emit results even when known limitations prevent tracking; callers inspect
    # the explicit pass counts. There is no blanket 'validated robot' exit status.


if __name__ == "__main__":
    main()

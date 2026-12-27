# XGO Duck CPU walking baseline — 2026-12-27

`summary.json` contains measured results from 25 deterministic, eight-second
MuJoCo trials using the pinned XGO model and released XGO walking policy.
The source revisions, integration script checksums, policy checksum, toolchain,
per-trial criteria and limitations are included in the report.

Each of five conditions runs stand, forward walk, forward/stop, turn in place
and walking arc:

| Condition | Command lag | Sole friction | Supply |
| --- | --- | --- | --- |
| Nominal | 15 ms | 0.5 | 7.7 V |
| No delay | 0 ms | 0.5 | 7.7 V |
| Maximum delay | 30 ms | 0.5 | 7.7 V |
| Low grip / low voltage | 30 ms | 0.2 | 7.4 V |
| High grip / high voltage | 0 ms | 0.8 | 8.0 V |

All 25 trials stayed upright. Twenty passed their movement checks; all five
turn-in-place trials failed the yaw criterion. This is a small deterministic
set, not a statistical robustness estimate or a physical-robot result.

Reproduce from the repository root after setup and fetching:

```bash
work/xgoduck/env/bin/python robots/xgoduck/scripts/evaluate_xgoduck.py \
  --output-dir work/xgoduck/reproduced-baseline
```

Full per-step traces and silent videos remain under ignored `work/xgoduck/`.
The `trace_file` fields refer to files created in the evaluation output
directory, not files bundled with this compact artifact. See
`docs/xgoduck/simulation.md` for setup, assumptions and rendering commands.

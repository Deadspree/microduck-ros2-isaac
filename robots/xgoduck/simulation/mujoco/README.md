# XGO Duck MuJoCo

Entry points are `robots/xgoduck/scripts/run_xgoduck_baseline.py` and
`robots/xgoduck/scripts/run_xgoduck_behaviors.py`. Commands stay together in
`scripts/` so playback, evaluation and rendering share the same local imports.

The source locks in `robots/xgoduck/` own model revisions. Geometry and weights
are fetched to `reference/xgoduck/`; results and the Python environment live in
`work/xgoduck/`. No MicroDuck model or actuator configuration is imported.

The supplied model has 14 actuators plus passive backlash hinges. The roller
variant adds four passive wheels; the hardware's independent beak is absent.
See [the XGO guide](../../README.md) for the tested workflows.

# MicroDuck MuJoCo

The canonical entry point is
`robots/microduck/scripts/run_mujoco_baseline.py`; setup and training commands
live alongside it in `robots/microduck/scripts/`.

Upstream models and policies are downloaded to `reference/microduck/` using
`robots/microduck/upstream.lock`. Outputs and environments use `work/microduck/`.
See [the MicroDuck guide](../../README.md) for commands from the repository root.

# Contributing

Start with the [repository layout](docs/common/repository-layout.md), then the
[contribution guide](docs/common/project/contributing.md) or its
[Chinese version](docs/zh/common/project/contributing.md).

Place robot code in `robots/<robot>/`, ROS packages in `ros2_ws/src/<robot>/`,
and tests in `tests/<robot>/`. Keep joint mappings, model assets and policy
configuration robot-specific. Use `shared/` only for genuinely generic utilities.
Commands belong in `robots/<robot>/scripts/` or `shared/scripts/`; there is no
root `scripts/` compatibility directory.

Run `python3 -m unittest discover -s tests -v` for environment-independent checks.
Use the relevant simulation environment to enable NumPy/physics checks; skipped
runtime checks must be reported accurately.

At minimum, keep upstream inputs pinned, preserve the mixed-license attribution
boundary, do not commit local environments or fetched policies, and report what
was actually tested. Documentation changes must pass:

```bash
npm ci
npm audit --audit-level=high
npm run docs:build
```

Cross-layer code changes should run `./robots/microduck/scripts/validate_all.sh` when the required
ROS, MuJoCo, and Isaac environments are available.

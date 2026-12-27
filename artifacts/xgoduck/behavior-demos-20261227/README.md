# XGO behavior demonstrations — 2026-12-27

The accompanying `index.json` records ten nominal CPU MuJoCo demonstrations:
get-up, sit/stand, pickup body motion, left kick, right kick, roulade, roller
locomotion, backward walking, sidestepping, and head/neck commands.

Eight supplied XGO ONNX policies drive the motions. Walking, backward/sideways
travel and head commands share the walking policy. Sitting and standing share
the sit/stand policy. Source commits, policy checksums, model selection and
behavior-specific outcome checks are included in the index.

The get-up case begins at roughly 90° tilt; its spawn configuration is restored
after BAM recomputes MuJoCo constants. No body pose is reset after initialization.
The kick cases require the intended foot to contact a 70 mm, 15 g ball. Roulade
requires at least 310° integrated pitch and an upright finish. The roller model
has four passive wheels. These checks passed in the recorded nominal runs.

Pickup is explicitly **motion only**: there is no articulated beak in the
supplied MJCF, and no grasp is claimed. Its `task_completed` field is `null`.
Beak opening/closing is a separate servo command rather than an ONNX skill.

Videos, full state traces, the gallery and the combined silent reel are local
outputs in ignored `work/xgoduck/behaviors/`; they are not bundled in this numeric
artifact. `video` entries refer to that directory. All demonstrations use ideal
sensors and simplified behavior transitions, not the complete hardware runtime.

Reproduce using `docs/xgoduck/behaviors.md`. Inputs are pinned in
`robots/xgoduck/sources.lock.json` and `robots/xgoduck/behaviors.lock.json`.

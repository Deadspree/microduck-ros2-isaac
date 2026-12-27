# XGO Duck simulation inputs

The original simulation adapter, evaluation tools and documentation in this
repository are Apache-2.0. Downloaded upstream material retains its own terms.

`robots/xgoduck/sources.lock.json` records repository commits and Git blob hashes for every
downloaded file. `robots/xgoduck/scripts/fetch_xgoduck.py` stores those files in ignored
`reference/` directories. No XGO meshes, ONNX weights or copied upstream Python
modules are bundled in the integration source.

The optional `robots/xgoduck/behaviors.lock.json` records the additional seven behavior
weights and full-contact/roller model inputs at the same upstream revisions.
Local behavior videos are silent recordings of simulated states, with policy
filenames and outcome labels; they are not vendor recordings or physical trials.

- XGO mechanics and training configuration: Luwu Dynamics,
  <https://github.com/LuwuDynamics/xgoduck_rl/tree/a4c78aacd5eaa724cf246fe12d24bfe1e837fa50>.
  The upstream root LICENSE is Apache-2.0 and is retained in the downloaded
  snapshot. This downstream project acknowledges Pollen Robotics' MicroDuck.
- HLS1910 actuator modeling: the BAM sources vendored in that revision of XGO RL,
  by Marc Duclusaud, Grégoire Passault and Rhoban contributors. Their Apache-2.0
  license and source headers are retained. The CPU adapter imports BAM's model
  and controller and adds the XGO encoder-through-backlash feedback and floating
  base DOF indexing used by this integration.
- Walking ONNX and policy/deployment math: Luwu Dynamics,
  <https://github.com/LuwuDynamics/xgoduck_runtime_arduino/tree/6186a14d53d3c4631651c33c76942721df454c82>.
  The imported runtime math acknowledges Pollen Robotics. The download includes
  `provenance/motion.json`. That runtime snapshot has no root LICENSE; this
  integration does not assert a blanket license for its model weights.

The numeric evaluation summary contains this project's simulation measurements.
Local renders show upstream XGO geometry and are not new licenses for that
geometry. Consult the applicable upstream terms before redistributing assets,
weights or derived geometry. The existing MicroDuck assets and their separate
notice remain unchanged; see `robots/microduck/NOTICE.md`.

#!/usr/bin/env bash
set -euo pipefail

project_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
cd "$project_dir"

for required in \
    reference/microduck/microduck_rl/.git \
    reference/microduck/bam/.git \
    reference/microduck/microduck_runtime/.git \
    reference/microduck/policies/walking/manifest.json \
    reference/microduck/policies/v7/roulade.onnx \
    reference/microduck/policies/grasp/policy.onnx \
    reference/microduck/policies/isaac-legacy/alpha_sitstand.onnx \
    work/microduck/mujoco_env/bin/python \
    work/microduck/isaac_python_pkgs/onnxruntime; do
    if [[ ! -e "$project_dir/$required" ]]; then
        printf 'Missing %s; follow README.md setup first.\n' "$required" >&2
        exit 1
    fi
done

printf '[1/13] Environment and pinned-source checks\n'
./robots/microduck/scripts/check_environment.sh

printf '[2/13] Playground, training-task, and bridge contract checks\n'
./robots/microduck/scripts/validate_learning_stack.sh

printf '[3/13] MuJoCo inventory, stand, and walking baselines\n'
./robots/microduck/scripts/run_official_baseline.sh
"$project_dir/work/microduck/mujoco_env/bin/python" robots/microduck/scripts/export_production_usd.py
for exercise in grasp kick-left kick-right rollers; do
    "$project_dir/work/microduck/mujoco_env/bin/python" robots/microduck/scripts/run_mujoco_baseline.py \
        --exercise "$exercise" --vx 0.6 --duration 4 --output "work/microduck/production/$exercise.json"
done

printf '[4/13] Isaac conversion, collision post-process, and USD inventory\n'
./robots/microduck/scripts/convert_mjcf_to_usd.sh

printf '[5/13] Isaac stand policy\n'
./robots/microduck/scripts/run_isaac_policy.sh \
    --usd robots/microduck/assets/isaac/robot_groundcontact/robot_groundcontact.usda \
    --policy reference/microduck/policies/walking/velstand.onnx \
    --duration 5 --action-scale 1.0 \
    --output work/microduck/production/policy_stand_zero_command_scale_1_0.json

printf '[6/13] Isaac walking policy\n'
./robots/microduck/scripts/run_isaac_policy.sh \
    --usd robots/microduck/assets/isaac/robot_groundcontact/robot_groundcontact.usda \
    --policy reference/microduck/policies/walking/velstand.onnx \
    --duration 10 --vx 0.3 --action-scale 0.9 \
    --output work/microduck/production/policy_walk_vx_0_3_scale_0_9.json

printf '[7/13] Interactive multi-policy playground smoke\n'
./robots/microduck/scripts/run_isaac_playground.sh --duration 2 --no-keyboard --headless \
    --usd robots/microduck/assets/isaac/robot_groundcontact/robot_groundcontact.usda

printf '[8/13] Native Isaac Lab training checks on both models\n'
MICRODUCK_TRAIN_ENVS=16 MICRODUCK_TRAIN_ITERATIONS=1 \
    ./robots/microduck/scripts/train_isaac_velocity.sh
MICRODUCK_TRAIN_ENVS=16 MICRODUCK_TRAIN_ITERATIONS=1 \
    ./robots/microduck/scripts/train_isaac_velocity.sh --profile production
MICRODUCK_PLAY_OUTPUT="$project_dir/work/microduck/production/play.json" \
MICRODUCK_PLAY_SCREENSHOT="$project_dir/work/microduck/production/play.png" \
    ./robots/microduck/scripts/play_isaac_velocity.sh --profile production --headless

printf '[9/13] Cross-engine behavioral smoke comparison\n'
"$project_dir/work/microduck/mujoco_env/bin/python" robots/microduck/scripts/compare_rollouts.py \
    --mujoco work/microduck/production/mujoco_walk_vx_0_3_scale_0_9.json \
    --isaac work/microduck/production/policy_walk_vx_0_3_scale_0_9.json \
    --output work/microduck/production/walk_comparison.json

printf '[10/13] ROS description generation and package validation\n'
"$project_dir/work/microduck/mujoco_env/bin/python" robots/microduck/scripts/generate_ros_description.py
"$project_dir/work/microduck/mujoco_env/bin/python" robots/microduck/scripts/validate_ros_mjcf_pose_parity.py
./robots/microduck/scripts/validate_ros2_package.sh

printf '[11/13] ROS description and runnable-example runtime\n'
./robots/microduck/scripts/validate_ros2_runtime.sh
./robots/microduck/scripts/validate_ros_examples_runtime.sh

printf '[12/13] ROS-to-Isaac bridge command and telemetry runtime\n'
./robots/microduck/scripts/validate_ros_bridge_runtime.sh

printf '[13/13] Live ROS-to-Isaac playground round trip\n'
./robots/microduck/scripts/validate_ros_isaac_e2e.sh

printf 'All headless validation stages passed. GUI and hardware remain separate gates.\n'

"""Joint ownership for the supplied XGO model, independent of MicroDuck config."""

POLICY_JOINTS = (
    "left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
    "neck_pitch", "head_pitch", "head_yaw", "head_roll",
    "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
)
HARDWARE_ACTUATORS = 15
SIMULATED_ACTUATORS = 14
BEAK_MOTOR_ID = 34

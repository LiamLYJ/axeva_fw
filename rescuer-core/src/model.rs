//! Rescuer's simulation joint contract, not measured hardware calibration.
//! Source: sibling rescuer project, robot.xml actuator order and HOME_JOINT_POS.
pub const NUM_JOINTS: usize = 14;
pub const SERVO_MODEL: &str = "HD-1910";
pub const JOINT_NAMES: [&str; NUM_JOINTS] = [
    "left_hip_yaw",
    "left_hip_roll",
    "left_hip_pitch",
    "left_knee",
    "left_ankle",
    "neck_pitch",
    "head_pitch",
    "head_yaw",
    "head_roll",
    "right_hip_yaw",
    "right_hip_roll",
    "right_hip_pitch",
    "right_knee",
    "right_ankle",
];
/// STAND2 reference for fake devices only. Never commanded at process startup.
pub const HOME_POSITION: [f64; NUM_JOINTS] = [
    0.0,     // left_hip_yaw
    -0.0873, // left_hip_roll
    -0.4579, // left_hip_pitch
    -0.0049, // left_knee
    0.453,   // left_ankle
    0.3491,  // neck_pitch
    0.3491,  // head_pitch
    0.0,     // head_yaw
    0.0,     // head_roll
    0.0,     // right_hip_yaw
    0.0873,  // right_hip_roll
    0.4579,  // right_hip_pitch
    0.0049,  // right_knee
    -0.453,  // right_ankle
];
/// MJCF limits, pending validation on the assembled HD-1910 robot.
pub const JOINT_LIMITS: [[f64; 2]; NUM_JOINTS] = [
    [-0.4363323129985824, 0.5235987755982988],  // left_hip_yaw
    [-0.3839724354386992, 0.38397243543880577], // left_hip_roll
    [-1.570796326794949, 1.5707963267948442],   // left_hip_pitch
    [-1.5707963267948983, 1.5707963267948948],  // left_knee
    [-1.5707963267949063, 1.5707963267948868],  // left_ankle
    [-1.5707963267948974, 1.0471975511965967],  // neck_pitch
    [-1.5707963267948966, 1.5707963267948966],  // head_pitch
    [-2.9670597283903613, 2.9670597283903595],  // head_yaw
    [-0.43633231299858327, 0.4363323129985815], // head_roll
    [-0.523598775598297, 0.43633231299858416],  // right_hip_yaw
    [-0.3839724354387507, 0.38397243543875426], // right_hip_roll
    [-1.57079632679494, 1.570796326794853],     // right_hip_pitch
    [-1.5707963267949339, 1.5707963267948593],  // right_knee
    [-1.5707963267949028, 1.5707963267948903],  // right_ankle
];

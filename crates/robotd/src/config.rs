use crate::hold::HoldSettings;
use serde::Deserialize;
use std::{
    collections::BTreeMap,
    error::Error,
    fs, io,
    num::{NonZeroU16, NonZeroU32, NonZeroU64, NonZeroUsize},
    path::{Path, PathBuf},
};

const CONFIG_PATH: &str = "config/robotd.json";
const PACKAGED_CONFIG: &str = include_str!("../../../config/robotd.json");

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RuntimeConfig {
    pub sampling: SamplingConfig,
    pub command: CommandConfig,
    pub policy: PolicyConfig,
    pub board: BoardConfig,
    pub servo_control: ServoControlConfig,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SamplingConfig {
    pub hz: NonZeroU16,
    pub max_hz: NonZeroU16,
    pub print_every: NonZeroU64,
}

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CommandConfig {
    pub timeout_ms: NonZeroU64,
    pub max_datagrams_per_tick: NonZeroUsize,
    pub max_datagram_bytes: NonZeroUsize,
    pub speed_limits: [f32; 3],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PolicyConfig {
    pub trained_hz: NonZeroU16,
    pub action_scale: f64,
    pub intra_threads: NonZeroUsize,
    pub ort_library_linux: PathBuf,
    pub ort_library_macos: PathBuf,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoardConfig {
    pub calibration: PathBuf,
    pub servo_port: String,
    pub servo_baud: NonZeroU32,
    pub servo_timeout_ms: NonZeroU64,
    pub max_servo_reply_bytes: NonZeroUsize,
    pub imu_bus: PathBuf,
    pub imu: ImuConfig,
}

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImuConfig {
    pub address: u16,
    pub mount_quaternion_norm_tolerance: f64,
    pub min_vector_norm: f64,
    pub sample_timeout_ms: NonZeroU64,
    pub max_sample_gap_ms: NonZeroU64,
    pub startup_samples: NonZeroUsize,
    pub startup_max_gyro_rad_s: f64,
    pub startup_max_gyro_deviation_rad_s: f64,
    pub startup_max_accel_deviation_m_s2: f64,
    pub gravity_accel_range_m_s2: [f64; 2],
    pub gravity_filter_time_constant_s: f64,
    pub max_tilt_deg: f64,
    pub motion_accel_range_m_s2: [f64; 2],
    pub motion_max_gyro_rad_s: f64,
}

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointTuning {
    pub max_goal_step_counts: NonZeroU16,
    pub settled_error_counts: u16,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ServoControlConfig {
    pub joint_tuning: BTreeMap<u8, JointTuning>,
    pub goal_margin_counts: u16,
    pub preload_tolerance_counts: u16,
    pub arm_tracking_error_counts: u16,
    pub hard_tracking_error_counts: NonZeroU16,
    pub settle_timeout_ms: NonZeroU64,
    pub hold: HoldSettings,
}

impl RuntimeConfig {
    pub fn load(path: Option<&Path>, allow_packaged: bool) -> Result<Self, Box<dyn Error>> {
        let file = path.unwrap_or_else(|| Path::new(CONFIG_PATH));
        let contents = match fs::read_to_string(file) {
            Ok(contents) => contents,
            Err(error)
                if error.kind() == io::ErrorKind::NotFound && path.is_none() && allow_packaged =>
            {
                return Self::parse(PACKAGED_CONFIG);
            }
            Err(error) => return Err(format!("reading {}: {error}", file.display()).into()),
        };
        Self::parse(&contents).map_err(|error| format!("{}: {error}", file.display()).into())
    }

    fn parse(contents: &str) -> Result<Self, Box<dyn Error>> {
        let config: Self = serde_json::from_str(contents)?;
        if config.sampling.hz > config.sampling.max_hz
            || config.policy.trained_hz > config.sampling.max_hz
            || config.command.max_datagram_bytes.get() <= 1
            || config
                .command
                .speed_limits
                .iter()
                .any(|v| !v.is_finite() || *v <= 0.0)
            || !config.policy.action_scale.is_finite()
            || config.policy.action_scale <= 0.0
        {
            return Err("invalid sampling, command or policy limits".into());
        }
        let imu = config.board.imu;
        let [gravity_min, gravity_max] = imu.gravity_accel_range_m_s2;
        let [motion_min, motion_max] = imu.motion_accel_range_m_s2;
        if imu.address > 0x7f
            || !(0.0 < gravity_min && gravity_min < gravity_max)
            || !(0.0 < motion_min && motion_min < motion_max)
            || ![
                imu.mount_quaternion_norm_tolerance,
                imu.min_vector_norm,
                imu.startup_max_gyro_rad_s,
                imu.startup_max_gyro_deviation_rad_s,
                imu.startup_max_accel_deviation_m_s2,
                imu.gravity_filter_time_constant_s,
                imu.max_tilt_deg,
                imu.motion_max_gyro_rad_s,
            ]
            .into_iter()
            .all(|v| v.is_finite() && v > 0.0)
            || imu.max_tilt_deg > 180.0
        {
            return Err("invalid IMU settings".into());
        }
        let servo = &config.servo_control;
        if servo.arm_tracking_error_counts > servo.hard_tracking_error_counts.get()
            || servo.hold.voltage_range_deci_v[0] > servo.hold.voltage_range_deci_v[1]
        {
            return Err("invalid servo control limits".into());
        }
        Ok(config)
    }

    #[cfg(test)]
    pub fn test_config() -> Self {
        Self::parse(PACKAGED_CONFIG).unwrap()
    }
}

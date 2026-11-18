use crate::{
    imu::{Imu, ImuSample},
    model::NUM_JOINTS,
    servo::{JointState, ServoBus, validate_targets},
};
use serde::Serialize;
use std::{error::Error, fmt};

#[derive(Debug)]
pub enum IoError {
    Device(std::io::Error),
    InvalidSample(&'static str),
    InvalidTarget { joint: usize, value: f64 },
}
impl fmt::Display for IoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Device(e) => write!(f, "device: {e}"),
            Self::InvalidSample(e) => write!(f, "invalid sample: {e}"),
            Self::InvalidTarget { joint, value } => {
                write!(f, "invalid target for joint {joint}: {value}")
            }
        }
    }
}
impl Error for IoError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::Device(e) => Some(e),
            _ => None,
        }
    }
}
impl From<std::io::Error> for IoError {
    fn from(e: std::io::Error) -> Self {
        Self::Device(e)
    }
}
pub type Result<T> = std::result::Result<T, IoError>;
#[derive(Debug, Clone, Copy, Serialize)]
pub struct Sensors {
    pub imu: ImuSample,
    pub joints: JointState,
}

/// The daemon only knows this interface; IMU and servos may use separate AX buses.
pub trait RobotIo {
    fn read(&mut self) -> Result<Sensors>;
    fn write_positions(&mut self, targets: &[f64; NUM_JOINTS]) -> Result<()>;
    fn set_torque(&mut self, enabled: bool) -> Result<()>;
}
pub struct Devices<I: Imu, S: ServoBus> {
    imu: I,
    servos: S,
}
impl<I: Imu, S: ServoBus> Devices<I, S> {
    /// Construction does not touch a device or change torque.
    pub fn new(imu: I, servos: S) -> Self {
        Self { imu, servos }
    }
    pub fn into_parts(self) -> (I, S) {
        (self.imu, self.servos)
    }
}
impl<I: Imu, S: ServoBus> RobotIo for Devices<I, S> {
    fn read(&mut self) -> Result<Sensors> {
        // Sequential samples, not a claim of hardware-synchronized acquisition.
        let imu = self.imu.read()?;
        imu.validate()?;
        let joints = self.servos.read()?;
        joints.validate()?;
        Ok(Sensors { imu, joints })
    }
    fn write_positions(&mut self, targets: &[f64; NUM_JOINTS]) -> Result<()> {
        validate_targets(targets)?;
        self.servos.write_positions(targets)
    }
    fn set_torque(&mut self, enabled: bool) -> Result<()> {
        self.servos.set_torque(enabled)
    }
}

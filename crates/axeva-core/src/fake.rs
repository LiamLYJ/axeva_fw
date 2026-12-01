//! Deterministic interface fixture; no dynamics, friction, electrical model or sensor fusion.
use crate::{
    imu::{Imu, ImuSample},
    io::{Devices, Result},
    model::{HOME_POSITION, NUM_JOINTS},
    servo::{JointState, ServoBus, validate_targets},
};

pub struct FakeImu;
impl Imu for FakeImu {
    fn read(&mut self) -> Result<ImuSample> {
        Ok(ImuSample {
            angular_velocity_rad_s: [0.; 3],
            acceleration_m_s2: [0., 0., 9.81],
            estimated_linear_acceleration_body_m_s2: [0.; 3],
            orientation_wxyz: Some([1., 0., 0., 0.]),
        })
    }
}
pub struct FakeServos {
    pub torque_enabled: bool,
    pub writes: usize,
    pub torque_writes: usize,
    positions: [f64; NUM_JOINTS],
}
impl Default for FakeServos {
    fn default() -> Self {
        Self {
            torque_enabled: false,
            writes: 0,
            torque_writes: 0,
            positions: HOME_POSITION,
        }
    }
}
impl ServoBus for FakeServos {
    fn read(&mut self) -> Result<JointState> {
        Ok(JointState {
            positions_rad: self.positions,
            velocities_rad_s: None,
            currents_ma: None,
        })
    }
    fn write_positions(&mut self, targets: &[f64; NUM_JOINTS]) -> Result<()> {
        validate_targets(targets)?;
        self.writes += 1;
        if self.torque_enabled {
            self.positions = *targets;
        }
        Ok(())
    }
    fn set_torque(&mut self, enabled: bool) -> Result<()> {
        self.torque_writes += 1;
        self.torque_enabled = enabled;
        Ok(())
    }
}
pub type FakeIo = Devices<FakeImu, FakeServos>;
pub fn fake_io() -> FakeIo {
    Devices::new(FakeImu, FakeServos::default())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::io::{IoError, RobotIo};
    #[test]
    fn sampling_never_commands_torque_or_motion() {
        let mut io = fake_io();
        for _ in 0..5 {
            assert_eq!(
                RobotIo::read(&mut io).unwrap().joints.positions_rad,
                HOME_POSITION
            );
        }
        let (_, servos) = io.into_parts();
        assert_eq!(servos.writes, 0);
        assert_eq!(servos.torque_writes, 0);
    }
    #[test]
    fn invalid_commands_never_reach_the_bus_and_valid_motion_requires_torque() {
        let mut io = fake_io();
        let mut q = HOME_POSITION;
        q[0] = f64::NAN;
        assert!(io.write_positions(&q).is_err());
        q[0] = 0.1;
        io.write_positions(&q).unwrap();
        assert_eq!(io.read().unwrap().joints.positions_rad, HOME_POSITION);
        io.set_torque(true).unwrap();
        io.write_positions(&q).unwrap();
        assert_eq!(io.read().unwrap().joints.positions_rad, q);
        io.set_torque(false).unwrap();
        let (_, servos) = io.into_parts();
        assert_eq!(servos.writes, 2);
        assert!(!servos.torque_enabled);
    }
    struct BrokenImu;
    impl Imu for BrokenImu {
        fn read(&mut self) -> Result<ImuSample> {
            Err(IoError::InvalidSample("fixture"))
        }
    }
    #[test]
    fn failed_sensor_read_is_not_replaced_with_fake_data() {
        let mut io = Devices::new(BrokenImu, FakeServos::default());
        assert!(io.read().is_err());
        let (_, s) = io.into_parts();
        assert_eq!(s.writes, 0);
    }
}

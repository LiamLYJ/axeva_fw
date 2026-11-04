use crate::{
    io::{IoError, Result},
    model::{JOINT_LIMITS, NUM_JOINTS},
};
use serde::Serialize;

#[derive(Debug, Clone, Copy, Serialize, PartialEq)]
pub struct JointState {
    pub positions_rad: [f64; NUM_JOINTS],
    /// None means unavailable, rather than a measured zero.
    pub velocities_rad_s: Option<[f64; NUM_JOINTS]>,
    pub currents_ma: Option<[f64; NUM_JOINTS]>,
}
impl JointState {
    pub fn validate(&self) -> Result<()> {
        if !self
            .positions_rad
            .iter()
            .chain(self.velocities_rad_s.iter().flatten())
            .chain(self.currents_ma.iter().flatten())
            .all(|x| x.is_finite())
        {
            return Err(IoError::InvalidSample("non-finite servo measurement"));
        }
        Ok(())
    }
}
/// Low-level driver boundary. The physical HD-1910 implementation is pending register-map verification.
pub trait ServoBus {
    fn read(&mut self) -> Result<JointState>;
    fn write_positions(&mut self, targets_rad: &[f64; NUM_JOINTS]) -> Result<()>;
    fn set_torque(&mut self, enabled: bool) -> Result<()>;
}
/// Reject the whole command before any write; the current bounds are the simulation contract.
pub fn validate_targets(targets: &[f64; NUM_JOINTS]) -> Result<()> {
    for (joint, (&value, &[min, max])) in targets.iter().zip(JOINT_LIMITS.iter()).enumerate() {
        if !value.is_finite() || value < min || value > max {
            return Err(IoError::InvalidTarget { joint, value });
        }
    }
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::HOME_POSITION;
    #[test]
    fn home_and_exact_bounds_pass_but_nonfinite_and_out_of_range_fail() {
        assert!(validate_targets(&HOME_POSITION).is_ok());
        for (i, limits) in JOINT_LIMITS.iter().enumerate() {
            for &bound in limits {
                let mut q = HOME_POSITION;
                q[i] = bound;
                assert!(validate_targets(&q).is_ok());
            }
            for bad in [
                f64::NAN,
                f64::INFINITY,
                f64::NEG_INFINITY,
                limits[0] - 0.01,
                limits[1] + 0.01,
            ] {
                let mut q = HOME_POSITION;
                q[i] = bad;
                assert!(
                    matches!(validate_targets(&q),Err(IoError::InvalidTarget{joint,..}) if joint==i)
                );
            }
        }
    }
    #[test]
    fn missing_velocity_and_current_are_not_reported_as_measurements() {
        let mut s = JointState {
            positions_rad: HOME_POSITION,
            velocities_rad_s: None,
            currents_ma: None,
        };
        assert!(s.validate().is_ok());
        s.currents_ma = Some([f64::NAN; NUM_JOINTS]);
        assert!(s.validate().is_err());
    }
}

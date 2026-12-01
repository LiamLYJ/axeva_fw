use crate::io::{IoError, Result};
use serde::Serialize;

/// Body coordinates: x forward, y left, z up. Drivers must apply their mounting rotation.
#[derive(Debug, Clone, Copy, Serialize, PartialEq)]
pub struct ImuSample {
    pub angular_velocity_rad_s: [f64; 3],
    /// Accelerometer specific force; stationary upright reads approximately +g on z.
    pub acceleration_m_s2: [f64; 3],
    /// Gravity-compensated acceleration at the IMU, in body axes (m/s²).
    pub estimated_linear_acceleration_body_m_s2: [f64; 3],
    /// Body-to-world orientation, scalar first. None until valid fusion is available.
    pub orientation_wxyz: Option<[f64; 4]>,
}
impl ImuSample {
    pub fn validate(&self) -> Result<()> {
        if !self
            .angular_velocity_rad_s
            .iter()
            .chain(self.acceleration_m_s2.iter())
            .chain(self.estimated_linear_acceleration_body_m_s2.iter())
            .all(|x| x.is_finite())
        {
            return Err(IoError::InvalidSample("non-finite IMU measurement"));
        }
        if let Some(q) = self.orientation_wxyz {
            let norm2: f64 = q.iter().map(|v| v * v).sum();
            if !norm2.is_finite() || (norm2 - 1.0).abs() > 1e-3 {
                return Err(IoError::InvalidSample(
                    "orientation is not a unit quaternion",
                ));
            }
        }
        Ok(())
    }
}
pub trait Imu {
    fn read(&mut self) -> Result<ImuSample>;
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn unavailable_fusion_is_valid_but_invalid_quaternions_are_rejected() {
        let mut s = ImuSample {
            angular_velocity_rad_s: [0.; 3],
            acceleration_m_s2: [0., 0., 9.81],
            estimated_linear_acceleration_body_m_s2: [0.; 3],
            orientation_wxyz: None,
        };
        assert!(s.validate().is_ok());
        for q in [[0.; 4], [f64::NAN, 0., 0., 0.], [2., 0., 0., 0.]] {
            s.orientation_wxyz = Some(q);
            assert!(s.validate().is_err());
        }
        s.orientation_wxyz = Some([1., 0., 0., 0.]);
        assert!(s.validate().is_ok());
        s.angular_velocity_rad_s[0] = f64::INFINITY;
        assert!(s.validate().is_err());
    }
}

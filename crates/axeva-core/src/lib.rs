//! Portable IMU/servo interfaces and register logic. No platform device transport or inference runtime.
pub mod fake;
pub mod hd1910;
pub mod imu;
pub mod io;
pub mod model;
pub mod qmi8658;
pub mod servo;

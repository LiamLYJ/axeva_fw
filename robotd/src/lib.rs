//! OS-specific transports for standalone hardware bring-up.
#[cfg(target_os = "linux")]
pub mod linux_i2c;

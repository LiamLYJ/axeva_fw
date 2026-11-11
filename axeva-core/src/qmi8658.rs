//! QMI8658A register driver. Output remains in the sensor's axes until mounting is calibrated.
//! Register reference: QST QMI8658A datasheet Rev A, sections 5 and 7.
use serde::Serialize;
use std::{
    io, thread,
    time::{Duration, Instant},
};

pub trait RegisterBus {
    fn read(&mut self, register: u8, bytes: &mut [u8]) -> io::Result<()>;
    fn write(&mut self, register: u8, value: u8) -> io::Result<()>;
}

#[derive(Debug, Serialize)]
pub struct SensorSample {
    pub timestamp_count: u32,
    pub temperature_c: f64,
    pub raw_acceleration: [i16; 3],
    pub raw_angular_velocity: [i16; 3],
    pub acceleration_m_s2: [f64; 3],
    pub angular_velocity_rad_s: [f64; 3],
}

pub struct Qmi8658<B> {
    bus: B,
    last_count: Option<u32>,
    configured: bool,
}

impl<B: RegisterBus> Qmi8658<B> {
    /// No device access or configuration on construction.
    pub fn new(bus: B) -> Self {
        Self {
            bus,
            last_count: None,
            configured: false,
        }
    }

    pub fn identity(&mut self) -> io::Result<(u8, u8)> {
        // Auto-increment may be disabled at power-on: read the two registers separately.
        let who = self.byte(0x00)?;
        let revision = self.byte(0x01)?;
        if who != 0x05 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("QMI8658A identity mismatch: expected 0x05, got 0x{who:02x}"),
            ));
        }
        Ok((who, revision))
    }

    fn byte(&mut self, register: u8) -> io::Result<u8> {
        let mut value = [0];
        self.bus.read(register, &mut value)?;
        Ok(value[0])
    }

    fn write_checked(&mut self, register: u8, value: u8) -> io::Result<()> {
        self.bus.write(register, value)?;
        let actual = self.byte(register)?;
        if actual != value {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("QMI register 0x{register:02x}: wrote 0x{value:02x}, read 0x{actual:02x}"),
            ));
        }
        Ok(())
    }

    /// Polling profile: +-8 g, +-2048 deg/s, nominal 112.1 Hz for both sensors.
    /// No FIFO, fusion, interrupts, soft reset or persistent calibration writes.
    pub fn configure(&mut self) -> io::Result<()> {
        self.identity()?;
        self.configured = false;
        self.write_checked(0x08, 0x00)?;
        thread::sleep(Duration::from_millis(80)); // Complete a prior low-ODR shutdown.
        for (register, value) in [
            (0x02, 0x40),
            (0x03, 0x26),
            (0x04, 0x76),
            (0x06, 0x00),
            (0x09, 0x00),
            (0x14, 0x00),
        ] {
            self.write_checked(register, value)?;
        }
        self.write_checked(0x08, 0x03)?;
        thread::sleep(Duration::from_millis(250)); // Gyro startup plus filter settling.
        self.last_count = None;
        self.configured = true;
        Ok(())
    }

    pub fn sample(&mut self, timeout: Duration) -> io::Result<SensorSample> {
        if !self.configured {
            return Err(io::Error::other("configure the IMU before sampling"));
        }
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            if self.byte(0x2e)? & 3 == 3 {
                // Burst includes count, temperature, accel and gyro. Reject updates during
                // the burst and duplicate counts. This is polling, not FIFO acquisition.
                let mut raw = [0; 17];
                self.bus.read(0x30, &mut raw)?;
                let mut after = [0; 3];
                self.bus.read(0x30, &mut after)?;
                let count = counter(&after);
                if raw[..3] == after && Some(count) != self.last_count {
                    self.last_count = Some(count);
                    return Ok(decode(&raw));
                }
            }
            thread::sleep(Duration::from_millis(1));
        }
        Err(io::Error::new(
            io::ErrorKind::TimedOut,
            "no fresh consistent IMU sample",
        ))
    }
}

fn counter(raw: &[u8]) -> u32 {
    u32::from_le_bytes([raw[0], raw[1], raw[2], 0])
}
fn decode(raw: &[u8; 17]) -> SensorSample {
    let word = |offset| i16::from_le_bytes([raw[offset], raw[offset + 1]]);
    let acceleration = [word(5), word(7), word(9)];
    let gyro = [word(11), word(13), word(15)];
    SensorSample {
        timestamp_count: counter(raw),
        temperature_c: f64::from(word(3)) / 256.,
        raw_acceleration: acceleration,
        raw_angular_velocity: gyro,
        acceleration_m_s2: acceleration.map(|x| f64::from(x) * 9.80665 / 4096.),
        angular_velocity_rad_s: gyro.map(|x| (f64::from(x) / 16.).to_radians()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    struct Mock {
        regs: [u8; 128],
        reads: Vec<(u8, usize)>,
        writes: usize,
        ignore_writes: bool,
    }
    impl Mock {
        fn new() -> Self {
            let mut regs = [0; 128];
            regs[0] = 5;
            regs[1] = 0x7c;
            Self {
                regs,
                reads: vec![],
                writes: 0,
                ignore_writes: false,
            }
        }
    }
    impl RegisterBus for Mock {
        fn read(&mut self, r: u8, b: &mut [u8]) -> io::Result<()> {
            self.reads.push((r, b.len()));
            b.copy_from_slice(&self.regs[usize::from(r)..usize::from(r) + b.len()]);
            Ok(())
        }
        fn write(&mut self, r: u8, v: u8) -> io::Result<()> {
            self.writes += 1;
            if !self.ignore_writes {
                self.regs[usize::from(r)] = v;
            }
            Ok(())
        }
    }
    #[test]
    fn identity_uses_individual_reads_without_writes() {
        let mut d = Qmi8658::new(Mock::new());
        assert_eq!(d.identity().unwrap(), (5, 0x7c));
        assert_eq!(d.bus.reads, [(0, 1), (1, 1)]);
        assert_eq!(d.bus.writes, 0);
        d.bus.regs[0] = 0;
        assert!(d.configure().is_err());
        assert_eq!(d.bus.writes, 0);
    }
    #[test]
    fn readback_failure_is_reported() {
        let mut d = Qmi8658::new(Mock::new());
        d.bus.ignore_writes = true;
        assert!(d.write_checked(2, 0x40).is_err());
    }
    #[test]
    fn signed_little_endian_and_si_units() {
        let mut raw = [0; 17];
        raw[..3].copy_from_slice(&[0xff, 0xff, 0xff]);
        for (i, v) in [-256i16, 4096, -4096, i16::MIN, 1440, -1440, i16::MAX]
            .iter()
            .enumerate()
        {
            raw[3 + i * 2..5 + i * 2].copy_from_slice(&v.to_le_bytes());
        }
        let s = decode(&raw);
        assert_eq!(s.timestamp_count, 0xffffff);
        assert_eq!(s.temperature_c, -1.);
        assert_eq!(s.acceleration_m_s2, [9.80665, -9.80665, -8. * 9.80665]);
        assert!((s.angular_velocity_rad_s[0] - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert_eq!(s.raw_angular_velocity[2], 32767);
    }
    #[test]
    fn stale_samples_timeout_and_counter_wrap_is_fresh() {
        let mut d = Qmi8658::new(Mock::new());
        assert!(d.sample(Duration::ZERO).is_err());
        d.configured = true;
        d.bus.regs[0x2e] = 3;
        d.last_count = Some(0);
        assert_eq!(
            d.sample(Duration::from_millis(3)).unwrap_err().kind(),
            io::ErrorKind::TimedOut
        );
        d.last_count = Some(0xffffff);
        assert_eq!(
            d.sample(Duration::from_millis(3)).unwrap().timestamp_count,
            0
        );
    }
}

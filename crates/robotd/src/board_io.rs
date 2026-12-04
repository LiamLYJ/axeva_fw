//! Linux board I/O for guarded position control.

use crate::config::ImuConfig;
#[cfg(target_os = "linux")]
use crate::{
    board_control::{BoardControl, ServoRange},
    config::{BoardConfig, ServoControlConfig},
    hold::{self, Bus},
};
use axeva_core::hd1910::{self, feedback, status, torque};
#[cfg(target_os = "linux")]
use axeva_core::{
    hd1910::reg,
    imu::ImuSample,
    io::{Result as IoResult, RobotIo, Sensors},
    model::{JOINT_LIMITS, JOINT_NAMES, NUM_JOINTS},
    qmi8658::{Qmi8658, SensorSample},
    servo::JointState,
};
#[cfg(target_os = "linux")]
use robotd::linux_i2c::I2cDevice;
#[cfg(target_os = "linux")]
use serde::Deserialize;
#[cfg(target_os = "linux")]
use serialport::{ClearBuffer, SerialPort};
#[cfg(target_os = "linux")]
use std::{error::Error, fs, path::Path};
use std::{
    io,
    time::{Duration, Instant},
};

#[cfg(target_os = "linux")]
#[derive(Deserialize)]
struct Calibration {
    schema_version: u32,
    status: String,
    intended_use: Option<String>,
    joint_zero_reference: Option<JointZeroReference>,
    imu: ImuMapping,
    joints: [JointMapping; NUM_JOINTS],
}

#[cfg(target_os = "linux")]
#[derive(Deserialize)]
struct JointZeroReference {
    #[serde(default)]
    signs_measured: bool,
    method: String,
}

#[cfg(target_os = "linux")]
#[derive(Deserialize)]
struct ImuMapping {
    body_from_sensor_wxyz: [f64; 4],
    gyro_bias_sensor_rad_s: Option<[f64; 3]>,
    gyro_matrix: Option<[[f64; 3]; 3]>,
    accel_matrix: Option<[[f64; 3]; 3]>,
    accel_offset: Option<[f64; 3]>,
}

#[cfg(target_os = "linux")]
impl ImuMapping {
    fn validate_gyro(&self) -> Result<(), Box<dyn Error>> {
        let bias = self.gyro_bias_sensor_rad_s.unwrap_or([0.0; 3]);
        let matrix =
            self.gyro_matrix
                .unwrap_or([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        if norm(bias) <= 3.0
            && (0..3).all(|i| {
                (0..3).all(|j| {
                    matrix[i][j].is_finite()
                        && if i == j {
                            matrix[i][j] > 0.8 && matrix[i][j] < 1.2
                        } else {
                            matrix[i][j].abs() <= 0.03
                        }
                })
            })
        {
            Ok(())
        } else {
            Err("invalid gyroscope calibration".into())
        }
    }

    fn correct_gyro(&self, raw: [f64; 3], startup_bias: [f64; 3]) -> [f64; 3] {
        let bias = self.gyro_bias_sensor_rad_s.unwrap_or(startup_bias);
        let matrix =
            self.gyro_matrix
                .unwrap_or([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        std::array::from_fn(|i| {
            matrix[i]
                .iter()
                .zip(raw.into_iter().zip(bias))
                .map(|(scale, (value, offset))| *scale * (value - offset))
                .sum()
        })
    }

    fn validate_accel(&self) -> Result<(), Box<dyn Error>> {
        match (self.accel_matrix, self.accel_offset) {
            (None, None) => Ok(()),
            (Some(m), Some(b))
                if norm(b) <= 3.0
                    && (0..3).all(|i| {
                        (0..3).all(|j| {
                            if i == j {
                                m[i][j] > 0.8 && m[i][j] < 1.2
                            } else {
                                m[i][j].abs() <= 1e-9
                            }
                        })
                    }) =>
            {
                Ok(())
            }
            _ => Err("invalid or incomplete accelerometer six-face calibration".into()),
        }
    }

    fn correct_accel(&self, raw: [f64; 3]) -> [f64; 3] {
        match (self.accel_matrix, self.accel_offset) {
            (Some(m), Some(b)) => std::array::from_fn(|i| {
                m[i].iter()
                    .zip(raw)
                    .map(|(scale, x)| *scale * x)
                    .sum::<f64>()
                    + b[i]
            }),
            _ => raw,
        }
    }
}

#[cfg(target_os = "linux")]
#[derive(Deserialize)]
struct JointMapping {
    id: u8,
    name: String,
    zero_count: i32,
    sign: i8,
    offset_bytes: Option<[u8; 2]>,
    safe_range_rad: Option<[f64; 2]>,
    policy_goal_range_rad: Option<[f64; 2]>,
}

#[cfg(target_os = "linux")]
impl Calibration {
    fn load(path: &Path, imu: ImuConfig) -> Result<Self, Box<dyn Error>> {
        let calibration: Self = serde_json::from_slice(&fs::read(path)?)?;
        if calibration.schema_version != 1 {
            return Err("unsupported board calibration schema".into());
        }
        calibration.imu.validate_gyro()?;
        calibration.imu.validate_accel()?;
        let q = calibration.imu.body_from_sensor_wxyz;
        if !q.iter().all(|v| v.is_finite())
            || (q.iter().map(|v| v * v).sum::<f64>() - 1.0).abs()
                > imu.mount_quaternion_norm_tolerance
        {
            return Err("IMU mounting rotation must be a unit quaternion".into());
        }
        hold::validate_ids(&calibration.joints.each_ref().map(|joint| joint.id))?;
        for (joint, name) in calibration.joints.iter().zip(JOINT_NAMES) {
            if joint.name != name
                || !(-i32::from(i16::MAX)..=i32::from(i16::MAX)).contains(&joint.zero_count)
                || !matches!(joint.sign, -1 | 1)
            {
                return Err(
                    format!("invalid board calibration for {} (ID {})", name, joint.id).into(),
                );
            }
        }
        Ok(calibration)
    }

    fn control_ranges(&self) -> Result<[ServoRange; NUM_JOINTS], Box<dyn Error>> {
        if self.status != "calibrated"
            || self.intended_use.as_deref() == Some("offline_test_only")
            || !self
                .joint_zero_reference
                .as_ref()
                .is_some_and(|r| r.signs_measured && r.method == "operator_zero_at_A")
        {
            return Err(
                "board control requires second-A calibration and measured signs for all joints"
                    .into(),
            );
        }
        let mut ranges = Vec::with_capacity(NUM_JOINTS);
        for (index, joint) in self.joints.iter().enumerate() {
            let [lo, hi] = joint.safe_range_rad.ok_or_else(|| {
                format!(
                    "ID {}: board control requires a measured safe_range_rad",
                    joint.id
                )
            })?;
            if !lo.is_finite() || !hi.is_finite() || joint.offset_bytes.is_none() {
                return Err(
                    format!("ID {}: invalid travel or missing offset_bytes", joint.id).into(),
                );
            }
            let mut goal_limits = JOINT_LIMITS[index];
            if let Some([goal_min, goal_max]) = joint.policy_goal_range_rad {
                if !goal_min.is_finite() || !goal_max.is_finite() {
                    return Err(format!("ID {}: invalid policy_goal_range_rad", joint.id).into());
                }
                goal_limits[0] = goal_limits[0].max(goal_min);
                goal_limits[1] = goal_limits[1].min(goal_max);
            }
            let range = ServoRange::from_angles(joint.zero_count, joint.sign, [lo, hi], goal_limits)
                .ok_or_else(|| {
                    format!(
                        "ID {}: measured travel must occupy one encoder interval and overlap policy goal limits",
                        joint.id
                    )
                })?;
            ranges.push(range);
        }
        Ok(ranges
            .try_into()
            .unwrap_or_else(|_| unreachable!("one range per calibrated joint")))
    }
}

#[cfg(target_os = "linux")]
pub struct BoardIo {
    servos: ServoBus,
    imu: Qmi8658<I2cDevice>,
    imu_settings: ImuConfig,
    calibration: Calibration,
    imu_bias_sensor: [f64; 3],
    gravity_body: [f64; 3],
    last_imu_at: Instant,
    last_joints: Option<([f64; NUM_JOINTS], Instant)>,
    control: BoardControl,
    last_released_review: Option<Instant>,
}

#[cfg(target_os = "linux")]
impl BoardIo {
    pub fn open(
        port: &str,
        bus: &Path,
        calibration: &Path,
        settings: &BoardConfig,
        servo_control: ServoControlConfig,
    ) -> Result<Self, Box<dyn Error>> {
        let imu_settings = settings.imu;
        let calibration = Calibration::load(calibration, imu_settings)?;
        if settings.servo_baud.get() != hd1910::DEFAULT_BAUD {
            return Err("board control requires the verified HD-1910 baud rate".into());
        }
        let control = BoardControl::new(
            calibration.joints.each_ref().map(|joint| joint.id),
            calibration.control_ranges()?,
            servo_control,
        )?;
        let timeout = Duration::from_millis(settings.servo_timeout_ms.get());
        let port = serialport::new(port, settings.servo_baud.get())
            .timeout(timeout)
            .open()?;
        let mut servos = ServoBus {
            port,
            timeout,
            max_reply_bytes: settings.max_servo_reply_bytes.get(),
        };
        let mut last_released_review = None;
        for joint in &calibration.joints {
            servos.read_released_position(joint.id, &mut last_released_review)?;
            if let Some(offset) = joint.offset_bytes {
                let actual =
                    servos.read_register(joint.id, reg::POSITION_OFFSET, hd1910::WORD_BYTES)?;
                if actual.as_slice() != offset {
                    return Err(
                        format!("ID {} disagrees with calibrated offset bytes", joint.id).into(),
                    );
                }
            }
        }
        let mut imu = Qmi8658::new(I2cDevice::open(bus, imu_settings.address)?);
        imu.configure()?;
        let (startup_gyro_mean_sensor, acceleration_sensor, last_imu_at) =
            stationary_reference(&mut imu, imu_settings, &calibration.imu)?;
        let imu_bias_sensor = calibration
            .imu
            .gyro_bias_sensor_rad_s
            .unwrap_or(startup_gyro_mean_sensor);
        let gravity_body = unit(
            rotate(calibration.imu.body_from_sensor_wxyz, acceleration_sensor),
            imu_settings.min_vector_norm,
        )
        .ok_or("invalid startup acceleration")?
        .map(|v| -v);
        eprintln!(
            "{}",
            serde_json::json!({
                "event": "board_control_ready",
                "calibration_status": calibration.status,
                "imu_bias_sensor_rad_s": imu_bias_sensor,
                "gyro_bias_source": if calibration.imu.gyro_bias_sensor_rad_s.is_some() {
                    "calibration_json"
                } else {
                    "startup_stationary_mean"
                },
                "startup_gyro_mean_sensor_rad_s": startup_gyro_mean_sensor,
                "initial_gravity_body": gravity_body,
                "verified_offset_count": calibration.joints.iter().filter(|j| j.offset_bytes.is_some()).count(),
                "servo_reads_only": false,
            })
        );
        Ok(Self {
            servos,
            imu,
            imu_settings,
            calibration,
            imu_bias_sensor,
            gravity_body,
            last_imu_at,
            last_joints: None,
            control,
            last_released_review,
        })
    }

    fn read_imu(&mut self) -> io::Result<ImuSample> {
        let settings = self.imu_settings;
        let sample = self
            .imu
            .sample(Duration::from_millis(settings.sample_timeout_ms.get()))?;
        let now = Instant::now();
        let dt = now.duration_since(self.last_imu_at);
        if dt > Duration::from_millis(settings.max_sample_gap_ms.get()) {
            return Err(io::Error::other(format!(
                "IMU sample gap exceeded {} ms",
                settings.max_sample_gap_ms
            )));
        }
        let mount = self.calibration.imu.body_from_sensor_wxyz;
        let gyro = rotate(
            mount,
            self.calibration
                .imu
                .correct_gyro(sample.angular_velocity_rad_s, self.imu_bias_sensor),
        );
        let accel = rotate(
            mount,
            self.calibration.imu.correct_accel(sample.acceleration_m_s2),
        );
        self.gravity_body =
            update_gravity(self.gravity_body, gyro, accel, dt.as_secs_f64(), settings)?;
        self.last_imu_at = now;
        let [min_accel, max_accel] = settings.motion_accel_range_m_s2;
        if -self.gravity_body[2] < settings.max_tilt_deg.to_radians().cos()
            || !(min_accel..=max_accel).contains(&norm(accel))
            || norm(gyro) > settings.motion_max_gyro_rad_s
        {
            return Err(io::Error::other("board control IMU guard stopped motion"));
        }
        Ok(ImuSample {
            angular_velocity_rad_s: gyro,
            acceleration_m_s2: accel,
            estimated_linear_acceleration_body_m_s2: std::array::from_fn(|i| {
                accel[i] + 9.80665 * self.gravity_body[i]
            }),
            orientation_wxyz: Some(tilt_quaternion(self.gravity_body, settings.min_vector_norm)),
        })
    }
}

#[cfg(target_os = "linux")]
impl RobotIo for BoardIo {
    fn read(&mut self) -> IoResult<Sensors> {
        let mut positions = [0.0; NUM_JOINTS];
        for (index, joint) in self.calibration.joints.iter().enumerate() {
            let raw = if self.control.armed() {
                let bytes =
                    self.servos
                        .read_register(joint.id, feedback::START, feedback::BYTES)?;
                self.control.read_position(index, &bytes)?
            } else {
                self.servos
                    .read_released_position(joint.id, &mut self.last_released_review)?
            };
            positions[index] = self.control.feedback_angle(index, raw);
        }
        let now = Instant::now();
        let velocities = self
            .last_joints
            .map_or([0.0; NUM_JOINTS], |(previous, at)| {
                let dt = now.duration_since(at).as_secs_f64();
                std::array::from_fn(|i| (positions[i] - previous[i]) / dt)
            });
        let imu = self.read_imu()?;
        self.last_joints = Some((positions, now));
        Ok(Sensors {
            imu,
            joints: JointState {
                positions_rad: positions,
                velocities_rad_s: Some(velocities),
                currents_ma: None,
            },
        })
    }

    fn write_positions(&mut self, targets: &[f64; NUM_JOINTS]) -> IoResult<()> {
        self.control.write_positions(&mut self.servos, targets)?;
        Ok(())
    }

    fn set_torque(&mut self, enabled: bool) -> IoResult<()> {
        if enabled {
            self.control.arm(&mut self.servos)?;
            // Do not integrate the last gyro value over the arming procedure.
            self.last_imu_at = Instant::now();
        } else {
            self.control.release(&mut self.servos)?;
        }
        Ok(())
    }
}

#[cfg(target_os = "linux")]
impl Drop for BoardIo {
    fn drop(&mut self) {
        if let Err(error) = self.control.release(&mut self.servos) {
            eprintln!("servo release on drop: {error}");
        }
    }
}

#[cfg(target_os = "linux")]
struct ServoBus {
    port: Box<dyn SerialPort>,
    timeout: Duration,
    max_reply_bytes: usize,
}

#[cfg(target_os = "linux")]
impl Bus for ServoBus {
    fn read(&mut self, id: u8, address: u8, count: u8) -> Result<Vec<u8>, Box<dyn Error>> {
        Ok(self.read_register(id, address, count)?)
    }

    fn write(&mut self, id: u8, address: u8, bytes: &[u8]) -> Result<(), Box<dyn Error>> {
        self.transact(id, &hd1910::write_packet(id, address, bytes), 0)?;
        Ok(())
    }
}

#[cfg(target_os = "linux")]
impl ServoBus {
    fn read_register(&mut self, id: u8, address: u8, count: u8) -> io::Result<Vec<u8>> {
        let request = hd1910::read_packet(id, address, count);
        self.transact(id, &request, usize::from(count))
    }

    fn read_released_position(
        &mut self,
        id: u8,
        last_review: &mut Option<Instant>,
    ) -> io::Result<u16> {
        let request = hd1910::read_packet(id, feedback::START, feedback::BYTES);
        read_released_position(id, last_review, Instant::now, std::thread::sleep, || {
            self.transact_status(id, &request, usize::from(feedback::BYTES))
        })
    }

    fn transact(&mut self, id: u8, request: &[u8], reply_bytes: usize) -> io::Result<Vec<u8>> {
        let (reply, params) = self.transact_status(id, request, reply_bytes)?;
        check_reply_status(id, reply)?;
        Ok(params)
    }

    fn transact_status(
        &mut self,
        id: u8,
        request: &[u8],
        reply_bytes: usize,
    ) -> io::Result<(u8, Vec<u8>)> {
        let serial_error = |error: serialport::Error| io::Error::other(error);
        self.port.clear(ClearBuffer::Input).map_err(serial_error)?;
        let deadline = Instant::now() + self.timeout;
        self.port.write_all(request)?;
        let mut raw = Vec::with_capacity(64);
        while Instant::now() < deadline && raw.len() < self.max_reply_bytes {
            let mut chunk = [0; 64];
            let remaining = chunk.len().min(self.max_reply_bytes - raw.len());
            match self.port.read(&mut chunk[..remaining]) {
                Ok(size) => raw.extend_from_slice(&chunk[..size]),
                Err(error)
                    if matches!(
                        error.kind(),
                        io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock
                    ) =>
                {
                    break;
                }
                Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
                Err(error) => return Err(error),
            }
            if let Some(reply) = hd1910::find_reply(&raw, id, request, reply_bytes) {
                return Ok(reply);
            }
        }
        Err(io::Error::new(
            io::ErrorKind::TimedOut,
            format!("no valid reply from servo ID {id}"),
        ))
    }
}

fn check_reply_status(id: u8, reply: u8) -> io::Result<()> {
    match reply {
        status::OK => Ok(()),
        status::MAGNETIC_ENCODER_ERROR => Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("ID {id} reply status {reply:#04x}"),
        )),
        _ => Err(io::Error::other(format!(
            "ID {id} reply status {reply:#04x}"
        ))),
    }
}

// Passive reads only. The deadline includes all serial reads and spacing, and is
// shorter than the board's standard IMU-gap guard. The guard still runs normally.
const RELEASED_RECHECK_SPACING: Duration = Duration::from_millis(20);
const RELEASED_REVIEW_LIMIT: Duration = Duration::from_millis(100);
const MAX_RELEASED_RECHECKS: usize = 4;

fn read_released_position(
    id: u8,
    last_review: &mut Option<Instant>,
    now: impl Fn() -> Instant,
    mut wait: impl FnMut(Duration),
    mut read: impl FnMut() -> io::Result<(u8, Vec<u8>)>,
) -> io::Result<u16> {
    let start = now();
    let elapsed = || now().duration_since(start);
    let deadline = |attempt| {
        io::Error::new(
            io::ErrorKind::TimedOut,
            format!("ID {id}: released encoder review deadline at recheck {attempt}"),
        )
    };
    let mut healthy = 0;
    let mut initial = (0, 0);
    for attempt in 0..=MAX_RELEASED_RECHECKS {
        if attempt > 0 {
            if elapsed() + RELEASED_RECHECK_SPACING >= RELEASED_REVIEW_LIMIT {
                return Err(deadline(attempt));
            }
            wait(RELEASED_RECHECK_SPACING);
            if elapsed() >= RELEASED_REVIEW_LIMIT {
                return Err(deadline(attempt));
            }
        }
        let (reply, bytes) = read().inspect_err(|error| {
            eprintln!(
                "{}",
                serde_json::json!({
                    "event":"released_feedback_read_error", "id":id, "attempt":attempt,
                    "elapsed_ms":elapsed().as_millis(), "error":error.to_string(),
                })
            );
        })?;
        let position = check_reply_status(id, reply).and_then(|()| servo_position(&bytes, id));
        let magnetic_only = bytes.len() == usize::from(feedback::BYTES)
            && bytes[feedback::TORQUE] == torque::DISABLED
            && (reply | bytes[feedback::FAULT]) == status::MAGNETIC_ENCODER_ERROR;
        if attempt > 0 || position.is_err() {
            eprintln!(
                "{}",
                serde_json::json!({
                    "event":"released_encoder_feedback", "id":id, "attempt":attempt,
                    "elapsed_ms":elapsed().as_millis(), "reply_status":reply, "bytes":bytes.len(),
                    "torque":bytes.get(feedback::TORQUE), "fault_register":bytes.get(feedback::FAULT),
                    "position_raw":bytes.get(feedback::POSITION..feedback::POSITION+2).map(|w| u16::from_le_bytes([w[0], w[1]])),
                    "healthy":position.is_ok(), "magnetic_only":magnetic_only,
                })
            );
        }
        if attempt > 0 && elapsed() >= RELEASED_REVIEW_LIMIT {
            return Err(deadline(attempt));
        }
        match position {
            Ok(raw) if attempt == 0 => return Ok(raw),
            Ok(raw) => {
                healthy += 1;
                if healthy == 2 {
                    eprintln!(
                        "{}",
                        serde_json::json!({
                            "event":"released_encoder_recovered", "id":id, "reply_status":initial.0,
                            "fault_register":initial.1, "healthy_reads":healthy, "rechecks":attempt,
                            "elapsed_ms":elapsed().as_millis(), "position_raw":raw,
                        })
                    );
                    return Ok(raw);
                }
            }
            Err(error) if !magnetic_only => return Err(error),
            Err(_) => {
                healthy = 0;
                if attempt == 0 {
                    if last_review
                        .is_some_and(|last| start.duration_since(last) < Duration::from_secs(1))
                    {
                        return Err(io::Error::other(format!(
                            "ID {id}: repeated released encoder fault 0x02 within one second"
                        )));
                    }
                    *last_review = Some(start);
                    initial = (reply, bytes[feedback::FAULT]);
                }
            }
        }
    }
    Err(io::Error::other(format!(
        "ID {id}: released encoder review did not yield two consecutive healthy frames in {MAX_RELEASED_RECHECKS} rechecks"
    )))
}

fn servo_position(bytes: &[u8], id: u8) -> io::Result<u16> {
    if bytes.len() != usize::from(feedback::BYTES) {
        return Err(io::Error::new(
            io::ErrorKind::UnexpectedEof,
            format!("ID {id}: incomplete servo feedback"),
        ));
    }
    if bytes[feedback::TORQUE] != torque::DISABLED || bytes[feedback::FAULT] != 0 {
        let kind = if bytes[feedback::TORQUE] == torque::DISABLED
            && bytes[feedback::FAULT] == hd1910::status::MAGNETIC_ENCODER_ERROR
        {
            io::ErrorKind::InvalidData
        } else {
            io::ErrorKind::Other
        };
        return Err(io::Error::new(
            kind,
            format!(
                "ID {id} torque={} fault={:#04x}; startup requires healthy, released servos",
                bytes[feedback::TORQUE],
                bytes[feedback::FAULT]
            ),
        ));
    }
    Ok(u16::from_le_bytes([
        bytes[feedback::POSITION],
        bytes[feedback::POSITION + 1],
    ]))
}

#[cfg(target_os = "linux")]
fn stationary_reference(
    imu: &mut Qmi8658<I2cDevice>,
    settings: ImuConfig,
    mapping: &ImuMapping,
) -> io::Result<([f64; 3], [f64; 3], Instant)> {
    let count = settings.startup_samples.get();
    let timeout = Duration::from_millis(settings.sample_timeout_ms.get());
    let mut samples = Vec::with_capacity(count);
    for _ in 0..count {
        let mut sample = imu.sample(timeout)?;
        sample.acceleration_m_s2 = mapping.correct_accel(sample.acceleration_m_s2);
        samples.push(sample);
    }
    let now = Instant::now();
    let mean = |field: fn(&SensorSample) -> [f64; 3]| {
        std::array::from_fn(|i| samples.iter().map(|s| field(s)[i]).sum::<f64>() / count as f64)
    };
    let gyro = mean(|s| s.angular_velocity_rad_s);
    let accel = mean(|s| s.acceleration_m_s2);
    let difference = |a: [f64; 3], b: [f64; 3]| norm(std::array::from_fn(|i| a[i] - b[i]));
    if !gravity_like(accel, settings)
        || norm(gyro) > settings.startup_max_gyro_rad_s
        || samples.iter().any(|s| {
            difference(s.angular_velocity_rad_s, gyro) > settings.startup_max_gyro_deviation_rad_s
                || difference(s.acceleration_m_s2, accel)
                    > settings.startup_max_accel_deviation_m_s2
        })
    {
        return Err(io::Error::other(
            "hold the IMU still during board control initialization",
        ));
    }
    Ok((gyro, accel, now))
}

fn norm(v: [f64; 3]) -> f64 {
    v.into_iter().map(|x| x * x).sum::<f64>().sqrt()
}

fn unit(v: [f64; 3], min_norm: f64) -> Option<[f64; 3]> {
    let n = norm(v);
    (n.is_finite() && n > min_norm).then(|| v.map(|x| x / n))
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn rotate([w, x, y, z]: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let axis = [x, y, z];
    let twice = cross(axis, v).map(|value| 2.0 * value);
    let correction = cross(axis, twice);
    std::array::from_fn(|i| v[i] + w * twice[i] + correction[i])
}

fn gravity_like(accel: [f64; 3], settings: ImuConfig) -> bool {
    let [lo, hi] = settings.gravity_accel_range_m_s2;
    (lo..=hi).contains(&norm(accel))
}

fn update_gravity(
    gravity: [f64; 3],
    gyro: [f64; 3],
    accel: [f64; 3],
    dt: f64,
    settings: ImuConfig,
) -> io::Result<[f64; 3]> {
    // A world-fixed vector rotates opposite the body's measured angular velocity.
    let rotation = cross(gyro, gravity);
    let predict = unit(
        std::array::from_fn(|i| gravity[i] - dt * rotation[i]),
        settings.min_vector_norm,
    )
    .ok_or_else(|| io::Error::other("invalid gravity prediction"))?;
    if gravity_like(accel, settings)
        && let Some(up) = unit(accel, settings.min_vector_norm)
    {
        let gain = dt / (settings.gravity_filter_time_constant_s + dt);
        return unit(
            std::array::from_fn(|i| (1.0 - gain) * predict[i] - gain * up[i]),
            settings.min_vector_norm,
        )
        .ok_or_else(|| io::Error::other("invalid gravity correction"));
    }
    Ok(predict)
}

fn tilt_quaternion(gravity: [f64; 3], min_norm: f64) -> [f64; 4] {
    // Shortest body-to-world rotation taking measured body-up into world-up.
    let q = [1.0 - gravity[2], -gravity[1], gravity[0], 0.0];
    let magnitude = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    if magnitude < min_norm {
        [0.0, 1.0, 0.0, 0.0]
    } else {
        q.map(|v| v / magnitude)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::RuntimeConfig;

    #[test]
    fn tilt_quaternion_maps_body_down_to_world_down() {
        let settings = RuntimeConfig::test_config().board.imu;
        for gravity in [[0., 0., -1.], [0., -1., 0.], [1., 0., 0.], [0., 0., 1.]] {
            let world = rotate(tilt_quaternion(gravity, settings.min_vector_norm), gravity);
            assert!(
                world[0].abs() < 1e-12 && world[1].abs() < 1e-12 && (world[2] + 1.0).abs() < 1e-12
            );
        }
        let tipped =
            update_gravity([0., 0., -1.], [1., 0., 0.], [0., 0., 20.], 0.02, settings).unwrap();
        assert!(tipped[1] < 0.0);
    }

    fn packet(reply: u8, torque: u8, fault: u8, position: u16) -> (u8, Vec<u8>) {
        let mut bytes = vec![0; usize::from(feedback::BYTES)];
        bytes[feedback::TORQUE] = torque;
        bytes[feedback::FAULT] = fault;
        bytes[feedback::POSITION..feedback::POSITION + 2].copy_from_slice(&position.to_le_bytes());
        (reply, bytes)
    }

    fn run_reads(
        id: u8,
        last_review: &mut Option<Instant>,
        start: Instant,
        frames: impl IntoIterator<Item = io::Result<(u8, Vec<u8>)>>,
    ) -> io::Result<u16> {
        let clock = std::cell::Cell::new(start);
        let mut frames = frames.into_iter();
        let result = read_released_position(
            id,
            last_review,
            || clock.get(),
            |delay| {
                assert_eq!(delay, RELEASED_RECHECK_SPACING);
                clock.set(clock.get() + delay);
            },
            || frames.next().expect("unexpected extra UART read"),
        );
        assert!(
            frames.next().is_none(),
            "did not consume expected input packet"
        );
        result
    }

    #[test]
    fn released_magnetic_fault_returns_only_consecutive_fresh_healthy_reads() {
        let now = Instant::now();
        for (reply, fault) in [(2, 0), (0, 2), (2, 2)] {
            let mut last = None;
            let packets = [
                packet(reply, 0, fault, 999),
                packet(0, 0, 0, 42),
                packet(0, 0, 0, 43),
            ];
            assert_eq!(run_reads(14, &mut last, now, packets.map(Ok)).unwrap(), 43);
            assert_eq!(last, Some(now));
        }
        let packets = [
            packet(2, 0, 0, 999),
            packet(0, 0, 0, 10),
            packet(0, 0, 2, 888),
            packet(0, 0, 0, 23),
            packet(0, 0, 0, 24),
        ];
        assert_eq!(run_reads(14, &mut None, now, packets.map(Ok)).unwrap(), 24);
    }

    #[test]
    fn released_review_fails_closed_on_torque_mixed_faults_and_transport_errors() {
        let now = Instant::now();
        let bad_packet = || {
            vec![
                Ok(packet(2, 1, 0, 111)),
                Ok(packet(0, 1, 2, 111)),
                Ok(packet(2, 0, 4, 111)),
                Ok(packet(3, 0, 0, 111)),
                Ok(packet(0, 0, 6, 111)),
                Ok((2, vec![])),
                Ok((0, vec![])),
                Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "invalid transport input",
                )),
                Err(io::ErrorKind::TimedOut.into()),
            ]
        };
        for error in bad_packet() {
            let mut last = None;
            assert!(run_reads(14, &mut last, now, [error]).is_err());
            assert_eq!(last, None);
        }
        for error in bad_packet() {
            assert!(run_reads(14, &mut None, now, [Ok(packet(2, 0, 0, 0)), error]).is_err());
        }
    }

    #[test]
    fn released_review_requires_two_clean_frames_before_both_limits() {
        let packets = [
            packet(2, 0, 0, 0),
            packet(0, 0, 2, 0),
            packet(2, 0, 2, 0),
            packet(2, 0, 0, 0),
            packet(0, 0, 0, 9),
        ];
        assert!(
            run_reads(14, &mut None, Instant::now(), packets.map(Ok))
                .unwrap_err()
                .to_string()
                .contains("consecutive")
        );
        let now = Instant::now();
        // Oversleeping before a retry must not issue another UART request.
        let clock = std::cell::Cell::new(now);
        let mut packets = [Ok(packet(2, 0, 0, 0))].into_iter();
        let result = read_released_position(
            14,
            &mut None,
            || clock.get(),
            |_| clock.set(now + RELEASED_REVIEW_LIMIT),
            || packets.next().unwrap(),
        );
        assert_eq!(result.unwrap_err().kind(), io::ErrorKind::TimedOut);
        // A healthy confirmation returned too late is never used.
        clock.set(now);
        let mut packets = [packet(2, 0, 0, 0), packet(0, 0, 0, 9), packet(0, 0, 0, 10)].into_iter();
        let result = read_released_position(
            14,
            &mut None,
            || clock.get(),
            |delay| clock.set(clock.get() + delay),
            || {
                let p = packets.next().unwrap();
                if packets.len() == 0 {
                    clock.set(now + RELEASED_REVIEW_LIMIT);
                }
                Ok(p)
            },
        );
        assert_eq!(result.unwrap_err().kind(), io::ErrorKind::TimedOut);
    }

    #[test]
    fn released_review_quiet_period_covers_all_ids_but_allows_a_later_incident() {
        let now = Instant::now();
        let mut last = Some(now);
        assert_eq!(
            run_reads(14, &mut last, now, [Ok(packet(0, 0, 0, 77))]).unwrap(),
            77
        );
        assert!(
            run_reads(
                31,
                &mut last,
                now + Duration::from_millis(999),
                [Ok(packet(0, 0, 2, 99))]
            )
            .is_err()
        );
        let packets = [
            packet(0, 0, 2, 88),
            packet(0, 0, 0, 44),
            packet(0, 0, 0, 45),
        ];
        assert_eq!(
            run_reads(31, &mut last, now + Duration::from_secs(1), packets.map(Ok)).unwrap(),
            45
        );
    }

    #[test]
    fn feedback_requires_a_released_fault_free_servo() {
        let mut bytes = [0; feedback::BYTES as usize];
        bytes[feedback::POSITION..feedback::POSITION + 2].copy_from_slice(&2048u16.to_le_bytes());
        assert_eq!(servo_position(&bytes, 10).unwrap(), 2048);
        bytes[feedback::TORQUE] = 1;
        assert_eq!(
            servo_position(&bytes, 10).unwrap_err().kind(),
            io::ErrorKind::Other
        );
        bytes[feedback::TORQUE] = 0;
        bytes[feedback::FAULT] = 2;
        assert_eq!(
            servo_position(&bytes, 10).unwrap_err().kind(),
            io::ErrorKind::InvalidData
        );
    }
}

//! Supervised, bounded replay between two measured poses. No model-zero inference.
use super::hold::{self, Bus, Target};
use super::smooth;
use axeva_core::hd1910::{self as servo, position, reg, status, torque, verified};
use axeva_core::qmi8658::SensorSample;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::{
    collections::BTreeMap,
    error::Error,
    thread,
    time::{Duration, Instant},
};
type Result<T> = std::result::Result<T, Box<dyn Error>>;
const TICK_MS: u64 = 40;
const TRACKING_LIMIT: u16 = 32;
const IMU_GRAVITY_LIMIT_DEG: f64 = 8.0;
const DEFAULT_GYRO_LIMIT_RAD_S: f64 = 0.5;
// Operator requested a modest IMU guard increase for the supported fixture on 2026-11-18.
const SUPPORTED_GYRO_LIMIT_RAD_S: f64 = 0.6;
// Loaded ID 13 showed a repeatable 10-count PD/friction residual on a 16-count step.
// Permit that measured residual while retaining the independent 32-count abort.
const SETTLED_LIMIT: u16 = 16;
// User requested matching left/right limits on 2026-11-16; no ID23 exception.
fn readings_settled(readings: &[Value]) -> bool {
    !readings.is_empty()
        && readings.iter().all(|j| {
            j["id"]
                .as_u64()
                .is_some_and(|id| id <= u64::from(servo::MAX_UNICAST_ID))
                && j["error_counts"]
                    .as_i64()
                    .zip(j["settled_limit_counts"].as_u64())
                    .is_some_and(|(error, limit)| error.unsigned_abs() <= limit)
        })
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Point {
    pub id: u8,
    pub position_raw: u16,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Plan {
    pub version: u8,
    pub source: String,
    pub start: Vec<Point>,
    pub standing: Vec<Point>,
    pub rise_ms: u64,
    pub hold_ms: u64,
    pub return_ms: u64,
    pub acceleration_start: [f64; 3],
    pub acceleration_standing: [f64; 3],
    pub gyro_bias: [f64; 3],
}
/// A finite chain of short measured-pose segments; torque stays on at boundaries.
/// Each segment retains Plan's 128-count, speed, position and IMU constraints.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Waypoint {
    pub positions: Vec<Point>,
    pub duration_ms: u64,
    pub acceleration: [f64; 3],
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Sequence {
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub settled_error_counts: BTreeMap<u8, u16>,
    #[serde(default)]
    pub multiturn: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub return_path: Option<ReturnPath>,
    pub version: u8,
    pub source: String,
    pub start: Vec<Point>,
    pub waypoints: Vec<Waypoint>,
    pub hold_ms: u64,
    pub acceleration_start: [f64; 3],
    pub gyro_bias: [f64; 3],
}
/// Described from the desired return endpoint to the shared standing endpoint;
/// execution follows these validated segments in reverse, without releasing torque.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ReturnPath {
    pub start: Vec<Point>,
    pub waypoints: Vec<Waypoint>,
    pub acceleration_start: [f64; 3],
}
/// Explicitly selected runtime envelope; never inferred from the input JSON.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum SequenceProfile {
    #[default]
    Default,
    SupportedPosePair,
}
impl SequenceProfile {
    fn gyro_limit_rad_s(self) -> f64 {
        match self {
            Self::Default => DEFAULT_GYRO_LIMIT_RAD_S,
            Self::SupportedPosePair => SUPPORTED_GYRO_LIMIT_RAD_S,
        }
    }
    fn imu_envelope(self) -> Value {
        json!({"gravity_limit_deg":IMU_GRAVITY_LIMIT_DEG,
            "corrected_gyro_limit_rad_s":self.gyro_limit_rad_s()})
    }
    pub fn description(self) -> Value {
        let (name, points, ms, distance) = match self {
            Self::Default => ("default", 8, 45_000, 1024),
            Self::SupportedPosePair => ("supported_pose_pair", 14, 75_000, 1536),
        };
        json!({"name":name,"max_waypoints":points,"max_nominal_round_trip_ms":ms,
            "max_joint_displacement_counts":distance,"max_segment_counts":128,
            "max_step_counts":2,"max_speed_counts_per_second":50,
            "command_step_counts":if self==Self::SupportedPosePair {1} else {2},
            "speed_multiplier":1.0,"feedback_tick_ms":TICK_MS,"hold_duration_scaled":false,
            "settled_limit_counts":SETTLED_LIMIT,"hard_limit_counts":TRACKING_LIMIT,
            "imu_envelope":self.imu_envelope(),
            "full_hold_charged_to_budget":self==Self::SupportedPosePair,
            "motion_wall_time_deadline_enforced":self==Self::Default})
    }
    fn step_limit(self, speed: f64) -> u16 {
        // Faster supported transitions use an explicitly selected step/rate envelope.
        // Legacy/default and supported speeds <=2 retain their 2-count/50-count/s guard.
        if self == Self::SupportedPosePair {
            speed.ceil().max(2.0) as u16
        } else {
            2
        }
    }
    pub fn description_at_speed(self, speed: f64) -> Value {
        let mut description = self.description();
        description["speed_multiplier"] = json!(speed);
        if self == Self::SupportedPosePair && speed > 1.0 {
            description["command_step_counts"] = json!(speed.ceil() as u16);
        }
        let step_limit = self.step_limit(speed);
        description["max_step_counts"] = json!(step_limit);
        description["max_speed_counts_per_second"] = json!(u64::from(step_limit) * 1000 / TICK_MS);
        description["max_reference_speed_counts_per_second"] = json!(50);
        description
    }
    fn motion_deadline(
        self,
        started: Instant,
        duration_ms: u64,
        segments: usize,
    ) -> Option<Instant> {
        match self {
            Self::Default => Some(
                started
                    + Duration::from_millis(
                        duration_ms + if segments == 1 { 10_000 } else { 15_000 },
                    ),
            ),
            // User approved 2026-11-17: allow this supported trial to run slowly.
            // Finite waypoints, per-I/O deadlines, tracking/IMU/fault checks remain.
            Self::SupportedPosePair => None,
        }
    }
}
/// Explicit timing/step envelope; saved plans, feedback cadence and tracking stay fixed.
pub fn validate_speed(profile: SequenceProfile, speed: f64) -> Result<()> {
    if !speed.is_finite() || !(1.0..=16.0).contains(&speed) {
        return Err("supported speed must be finite and in 1.0..=16.0".into());
    }
    if profile != SequenceProfile::SupportedPosePair && speed != 1.0 {
        return Err("speed scaling requires supported pose-pair profile".into());
    }
    Ok(())
}

pub fn validate_motion(profile: SequenceProfile, speed: f64, smooth: bool) -> Result<()> {
    if !smooth {
        return validate_speed(profile, speed);
    }
    if profile != SequenceProfile::SupportedPosePair
        || !speed.is_finite()
        || !(1.0..=32.0).contains(&speed)
    {
        return Err("smooth speed requires supported profile and finite 1.0..=32.0".into());
    }
    Ok(())
}
pub fn motion_description(profile: SequenceProfile, speed: f64, smooth: bool) -> Value {
    let mut v = profile.description_at_speed(speed);
    v["smooth"] = json!(smooth);
    if smooth {
        v["interpolation"] = json!("monotone_cubic_c1");
        v["feedback_tick_ms"] = json!(smooth::TICK_MS);
        v["max_step_counts"] = json!(smooth::MAX_STEP);
        v["command_step_counts"] = json!(smooth::MAX_STEP);
        v["max_speed_counts_per_second"] = json!(800);
        v["minimum_segment_ms"] = json!(0);
        v["timing_reference"] = json!(
            "legacy 16x segment schedule scaled by 16/speed; virtual time pauses on settling"
        );
    }
    v
}
fn smooth_path(points: Vec<Vec<u16>>, durations: Vec<u64>, speed: f64) -> Result<smooth::Path> {
    let times = points
        .windows(2)
        .zip(durations)
        .map(|(p, d)| {
            let delta = p[0]
                .iter()
                .zip(&p[1])
                .map(|(a, b)| hold::count(*a).abs_diff(hold::count(*b)))
                .max()
                .unwrap_or(0);
            travel_steps(
                SequenceProfile::SupportedPosePair,
                d,
                u64::from(delta),
                16.0,
            ) as f64
                * 40.0
                * 16.0
                / speed
        })
        .collect();
    smooth::Path::new(points, times)
}

fn travel_steps(profile: SequenceProfile, duration_ms: u64, distance: u64, speed: f64) -> u64 {
    let requested = duration_ms.div_ceil(TICK_MS);
    if profile != SequenceProfile::SupportedPosePair {
        return requested;
    }
    let baseline = requested.max(distance);
    // Round up time, retaining the 500ms segment floor and selected step/rate guards.
    // At speed 1 this exactly reproduces the validated fine-step trajectory.
    ((baseline as f64 / speed).ceil() as u64)
        .max(distance.div_ceil(u64::from(profile.step_limit(speed))))
        .max(500_u64.div_ceil(TICK_MS))
}

impl Sequence {
    pub fn plans(&self) -> Result<Vec<Plan>> {
        self.plans_with_profile(SequenceProfile::Default)
    }
    pub fn motion_description(&self, profile: SequenceProfile, speed: f64, smooth: bool) -> Value {
        let mut description = motion_description(profile, speed, smooth);
        description["settled_limit_counts"] = json!(
            self.settled_error_counts
                .values()
                .copied()
                .max()
                .unwrap_or(SETTLED_LIMIT)
        );
        description["settled_error_counts"] = json!(self.settled_error_counts);
        description
    }
    pub fn plans_with_profile(&self, profile: SequenceProfile) -> Result<Vec<Plan>> {
        if !self.settled_error_counts.is_empty() {
            if profile != SequenceProfile::SupportedPosePair {
                return Err(
                    "custom tracking tolerance requires the supported pose-pair profile".into(),
                );
            }
            if self.settled_error_counts.len() != self.start.len()
                || self
                    .start
                    .iter()
                    .any(|p| !self.settled_error_counts.contains_key(&p.id))
                || self
                    .settled_error_counts
                    .values()
                    .any(|limit| !(1..=TRACKING_LIMIT).contains(limit))
            {
                return Err(
                    "settled_error_counts must contain every controlled ID with a limit in 1..=32"
                        .into(),
                );
            }
        }
        if self.multiturn && profile != SequenceProfile::SupportedPosePair {
            return Err("multi-turn sequences require the supported pose-pair profile".into());
        }
        let (max_points, max_ms, max_distance) = match profile {
            SequenceProfile::Default => (8, 45_000, 1024),
            SequenceProfile::SupportedPosePair => (14, 75_000, 1536),
        };
        if self.version != 1
            || self.source.trim().is_empty()
            || !(1..=max_points).contains(&self.waypoints.len())
            || !(1_000..=30_000).contains(&self.hold_ms)
        {
            return Err("invalid sequence version/source/waypoint count".into());
        }
        let mut start = self.start.clone();
        let mut acceleration = self.acceleration_start;
        let mut plans = Vec::new();
        // Keep the original travel budget; only final stationary monitoring may be longer.
        let mut total = match profile {
            SequenceProfile::Default => self.hold_ms.min(5_000),
            SequenceProfile::SupportedPosePair => self.hold_ms,
        };
        for w in &self.waypoints {
            let plan = Plan {
                version: 1,
                source: self.source.clone(),
                start,
                standing: w.positions.clone(),
                rise_ms: w.duration_ms,
                return_ms: w.duration_ms,
                hold_ms: self.hold_ms.min(5_000),
                acceleration_start: acceleration,
                acceleration_standing: w.acceleration,
                gyro_bias: self.gyro_bias,
            };
            plan.validate_in_mode(self.multiturn)?;
            total += w.duration_ms * 2; // bounded above by Plan::validate
            start = w.positions.clone();
            acceleration = w.acceleration;
            plans.push(plan);
        }
        if total > max_ms || angle(unit(self.acceleration_start)?, unit(acceleration)?) > 30.0 {
            return Err("sequence exceeds total duration or IMU envelope".into());
        }
        // No reversal/overshoot on the outward leg: return is explicit and separate.
        let end = &plans.last().unwrap().standing;
        for (j, (a, b)) in self.start.iter().zip(end).enumerate() {
            if hold::count(a.position_raw).abs_diff(hold::count(b.position_raw)) > max_distance {
                return Err("sequence exceeds cumulative joint displacement".into());
            }
            let direction = (hold::count(b.position_raw) - hold::count(a.position_raw)).signum();
            for p in &plans {
                let delta =
                    hold::count(p.standing[j].position_raw) - hold::count(p.start[j].position_raw);
                if delta != 0 && delta.signum() != direction {
                    return Err("sequence reverses a joint before the return leg".into());
                }
            }
        }
        self.validated_return_plans(profile, &plans)?;
        Ok(plans)
    }
    fn validated_return_plans(
        &self,
        profile: SequenceProfile,
        outward: &[Plan],
    ) -> Result<Option<Vec<Plan>>> {
        let Some(path) = &self.return_path else {
            return Ok(None);
        };
        if profile != SequenceProfile::SupportedPosePair {
            return Err("pinned return path requires supported pose-pair profile".into());
        }
        let sequence = Self {
            settled_error_counts: self.settled_error_counts.clone(),
            multiturn: self.multiturn,
            version: 1,
            source: self.source.clone(),
            start: path.start.clone(),
            waypoints: path.waypoints.clone(),
            hold_ms: self.hold_ms,
            acceleration_start: path.acceleration_start,
            gyro_bias: self.gyro_bias,
            return_path: None,
        };
        let returning = sequence.plans_with_profile(profile)?;
        let a = outward.last().ok_or("empty outward path")?;
        let b = returning.last().ok_or("empty return path")?;
        if a.standing != b.standing || a.acceleration_standing != b.acceleration_standing {
            return Err("return path does not join the standing endpoint".into());
        }
        let nominal_ms = self.hold_ms
            + outward.iter().map(|p| p.rise_ms).sum::<u64>()
            + returning.iter().map(|p| p.return_ms).sum::<u64>();
        if nominal_ms > 75_000 {
            return Err("combined paths exceed nominal duration budget".into());
        }
        Ok(Some(returning))
    }
}
// Classify cancellation by error type, never by matching a diagnostic string.
fn cancellation_error(mut error: &(dyn Error + 'static)) -> bool {
    loop {
        if error.is::<hold::StopRequested>()
            || error
                .downcast_ref::<std::io::Error>()
                .is_some_and(|e| e.kind() == std::io::ErrorKind::Interrupted)
        {
            return true;
        }
        match error.source() {
            Some(source) => error = source,
            None => return false,
        }
    }
}

fn norm(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}
fn unit(v: [f64; 3]) -> Result<[f64; 3]> {
    let n = norm(v);
    if !v.iter().all(|x| x.is_finite()) || !(8.0..=12.0).contains(&n) {
        return Err("acceleration reference/sample is invalid or outside 8..12 m/s2".into());
    }
    Ok(v.map(|x| x / n))
}
fn angle(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| x * y)
        .sum::<f64>()
        .clamp(-1.0, 1.0)
        .acos()
        .to_degrees()
}
impl Plan {
    pub fn validate(&self) -> Result<()> {
        self.validate_in_mode(false)
    }

    fn validate_in_mode(&self, multiturn: bool) -> Result<()> {
        let ids: Vec<_> = self.start.iter().map(|p| p.id).collect();
        hold::validate_ids(&ids)?;
        if self.version != 1
            || self.source.trim().is_empty()
            || self.start.len() > 14
            || self.start.len() != self.standing.len()
        {
            return Err("invalid pose cycle version/source/point count".into());
        }
        if !(500..=20_000).contains(&self.rise_ms)
            || !(500..=20_000).contains(&self.return_ms)
            || !(1_000..=5_000).contains(&self.hold_ms)
            || self.rise_ms + self.hold_ms + self.return_ms > 45_000
        {
            return Err("pose-cycle duration is outside the bounded range".into());
        }
        for (a, b) in self.start.iter().zip(&self.standing) {
            let delta =
                u64::from(hold::count(a.position_raw).abs_diff(hold::count(b.position_raw)));
            if a.id != b.id
                || !matches!(a.id,10..=14|20..=24|30..=33)
                || a.position_raw == 0x8000
                || b.position_raw == 0x8000
                || (!multiturn
                    && (a.position_raw > position::MAX || b.position_raw > position::MAX))
                || delta > 128
                || delta * 1000 > 50 * self.rise_ms
                || delta * 1000 > 50 * self.return_ms
            {
                return Err(format!(
                    "ID {}: invalid IDs, range, delta >128 or speed >50 counts/s",
                    a.id
                )
                .into());
            }
        }
        if angle(
            unit(self.acceleration_start)?,
            unit(self.acceleration_standing)?,
        ) > 30.0
            || !self.gyro_bias.iter().all(|x| x.is_finite())
            || norm(self.gyro_bias) > 0.2
        {
            return Err("IMU references exceed the supervised cycle envelope".into());
        }
        Ok(())
    }
}
fn interpolate(start: u16, end: u16, step: u64, steps: u64) -> u16 {
    let a = f64::from(hold::count(start));
    let b = f64::from(hold::count(end));
    hold::wire_count((a + (b - a) * step as f64 / steps as f64).round() as i32)
}
fn check_imu(
    plan: &Plan,
    fraction: f64,
    sample: &SensorSample,
    profile: SequenceProfile,
) -> Result<Value> {
    let a = unit(plan.acceleration_start)?;
    let b = unit(plan.acceleration_standing)?;
    let mut expected = std::array::from_fn(|i| a[i] * (1.0 - fraction) + b[i] * fraction);
    let n = norm(expected);
    expected = expected.map(|x| x / n);
    let deviation = angle(unit(sample.acceleration_m_s2)?, expected);
    let corrected = std::array::from_fn(|i| sample.angular_velocity_rad_s[i] - plan.gyro_bias[i]);
    let speed = norm(corrected);
    let gyro_limit = profile.gyro_limit_rad_s();
    if !speed.is_finite() || speed > gyro_limit || deviation > IMU_GRAVITY_LIMIT_DEG {
        return Err(format!("IMU envelope exceeded: relative gravity error {deviation:.2} deg (limit {IMU_GRAVITY_LIMIT_DEG:.2}), corrected gyro norm {speed:.3} rad/s (limit {gyro_limit:.3})").into());
    }
    Ok(
        json!({"timestamp_count":sample.timestamp_count,"gravity_error_deg":deviation,
        "corrected_gyro_norm_rad_s":speed,"acceleration_m_s2":sample.acceleration_m_s2,
        "limits":profile.imu_envelope(),
        "note":"relative sensor-frame guard, not body-frame balance control"}),
    )
}
struct Runner<'a, B, F, S, E> {
    settled_limits: BTreeMap<u8, u16>,
    bus: &'a mut B,
    plan: &'a Plan,
    profile: SequenceProfile,
    speed: f64,
    smooth: bool,
    sense: F,
    stop: S,
    emit: E,
    started: Instant,
    deadline: Option<Instant>,
    last_imu_count: Option<u32>,
    last_feedback: Vec<Value>,
    segment: usize,
    segments: usize,
}
impl<B: Bus, F: FnMut() -> Result<SensorSample>, S: Fn() -> bool, E: FnMut(Value) -> Result<()>>
    Runner<'_, B, F, S, E>
{
    fn alive(&self) -> Result<()> {
        hold::check_stop(&self.stop)?;
        if self
            .deadline
            .is_some_and(|deadline| Instant::now() >= deadline)
        {
            return Err("pose cycle exceeded total deadline".into());
        }
        Ok(())
    }
    fn observe(&mut self, fraction: f64) -> Result<Value> {
        self.alive()?;
        let sample = (self.sense)()?;
        let checked = if self.last_imu_count == Some(sample.timestamp_count) {
            Err("stale IMU sample".into())
        } else {
            self.last_imu_count = Some(sample.timestamp_count);
            check_imu(self.plan, fraction, &sample, self.profile)
        };
        if let Err(error) = &checked {
            (self.emit)(json!({"event":"imu_failure","error":error.to_string(),
                "elapsed_ms":self.started.elapsed().as_millis(),"raw_sample":sample,
                "segment_index":self.segment,"segment_fraction":fraction,
                "fraction":(self.segment as f64+fraction)/self.segments as f64,
                "expected_start_acceleration":self.plan.acceleration_start,
                "expected_end_acceleration":self.plan.acceleration_standing,
                "gyro_bias":self.plan.gyro_bias,"servo_feedback_most_recent":self.last_feedback,
                "limits":self.profile.imu_envelope(),
                "note":"unfiltered failing sample; sequential reads are not atomic"}))?;
        }
        checked
    }
    fn sample(&mut self, targets: &[Target], fraction: f64, phase: &str) -> Result<u16> {
        self.alive()?;
        let mut worst = 0;
        let mut readings = Vec::new();
        for t in targets {
            self.alive()?;
            let command = t.position;
            let feedback = hold::runtime_feedback(self.bus, *t, TRACKING_LIMIT)?;
            if self.smooth && feedback.goal_position != command {
                return Err(
                    format!("ID {}: target readback mismatch in full feedback", t.id).into(),
                );
            }
            let position = feedback.position;
            let error = hold::count(position).abs_diff(hold::count(t.position)) as u16;
            worst = worst.max(error);
            readings.push(
                json!({"id":t.id,"position_raw":position,"target_raw":t.position,
                "command_raw":command,"goal_readback_raw":feedback.goal_position,"command_error_counts":hold::count(position)-hold::count(command),
                "error_counts":hold::count(position)-hold::count(t.position),
                "settled_limit_counts":self.settled_limits.get(&t.id).copied().unwrap_or(SETTLED_LIMIT),"voltage_deci_v":feedback.voltage,
                "temperature_c":feedback.temperature,"fault":status::OK,"torque":torque::ENABLED,
                "load_deci_percent":feedback.load_deci_percent,"phase_current_raw":feedback.phase_current_raw,
                "runtime_kp":feedback.runtime_kp,"runtime_kd":feedback.runtime_kd,
                "current_limit_raw":feedback.current_limit_raw,"torque_limit_raw":feedback.torque_limit_raw}),
            );
        }
        self.last_feedback = readings.clone();
        let imu = self.observe(fraction)?;
        (self.emit)(
            json!({"event":"cycle_sample","phase":phase,"fraction":(self.segment as f64 + fraction) / self.segments as f64,
            "segment_index":self.segment,"segment_fraction":fraction,
            "elapsed_ms":self.started.elapsed().as_millis(),"max_error_counts":worst,
            "servos":readings,"imu":imu}),
        )?;
        Ok(worst)
    }
    fn fail_tracking(&mut self, phase: &str, fraction: f64, waited_ms: u128) -> Result<()> {
        // Report the exact sample that triggered the guard; another bus read could
        // observe a different position and obscure the failure.
        let joints: Vec<_> = self
            .last_feedback
            .iter()
            .filter(|j| {
                j["error_counts"]
                    .as_i64()
                    .unwrap_or_default()
                    .unsigned_abs()
                    > j["settled_limit_counts"]
                        .as_u64()
                        .unwrap_or(u64::from(SETTLED_LIMIT))
            })
            .cloned()
            .collect();
        let details = joints
            .iter()
            .map(|j| {
                format!(
                    "ID {}: target {}, feedback {}, signed error {} counts (limit {})",
                    j["id"],
                    j["target_raw"],
                    j["position_raw"],
                    j["error_counts"],
                    j["settled_limit_counts"]
                )
            })
            .collect::<Vec<_>>()
            .join("; ");
        let progress = (self.segment as f64 + fraction) / self.segments as f64;
        (self.emit)(json!({"event":"tracking_failure", "phase":phase,
            "elapsed_ms":self.started.elapsed().as_millis(), "fraction":progress,
            "segment_index":self.segment, "settled_limit_counts":self.settled_limits.values().copied().max().unwrap_or(SETTLED_LIMIT),
            "right_knee_settled_limit_counts":self.settled_limits.get(&23).copied().unwrap_or(SETTLED_LIMIT),
            "hard_limit_counts":TRACKING_LIMIT, "waited_ms":waited_ms, "joints":joints}))?;
        Err(format!("joint tracking failed to settle within per-joint limits during {phase}; {details}; waited {waited_ms} ms; commanded path {:.2}%; progression stopped", progress * 100.0).into())
    }
    fn travel(
        &mut self,
        targets: &mut [Target],
        end: &[u16],
        duration_ms: u64,
        returning: bool,
    ) -> Result<()> {
        let begins: Vec<_> = targets.iter().map(|t| t.position).collect();
        let distance = begins
            .iter()
            .zip(end)
            .map(|(a, b)| u64::from(hold::count(*a).abs_diff(hold::count(*b))))
            .max()
            .unwrap_or(0);
        let steps = travel_steps(self.profile, duration_ms, distance, self.speed);
        (self.emit)(
            json!({"event":"segment_timing","segment_index":self.segment,
            "direction":if returning {"return"} else {"outward"},
            "speed_multiplier":self.speed,"reference_duration_ms":duration_ms,
            "interpolation_steps":steps,"minimum_travel_ms":steps*TICK_MS,
            "feedback_tick_ms":TICK_MS,"hold_duration_scaled":false,
            "max_step_counts":self.profile.step_limit(self.speed),
            "max_speed_counts_per_second":u64::from(self.profile.step_limit(self.speed))*1000/TICK_MS}),
        )?;
        let phase = if returning { "lowering" } else { "rising" };
        for step in 1..=steps {
            self.alive()?;
            let tick = Instant::now();
            let u = step as f64 / steps as f64;
            let fraction = if returning { 1.0 - u } else { u };
            // Validate the previous commanded pose before advancing any target.
            self.sample(
                targets,
                if returning {
                    1.0 - (step - 1) as f64 / steps as f64
                } else {
                    (step - 1) as f64 / steps as f64
                },
                phase,
            )?;
            for ((t, &begin), &goal) in targets.iter_mut().zip(&begins).zip(end) {
                self.alive()?;
                let next = interpolate(begin, goal, step, steps);
                if !t.contains(next)
                    || hold::count(t.position).abs_diff(hold::count(next))
                        > u32::from(self.profile.step_limit(self.speed))
                {
                    return Err(format!("ID {}: interpolation step/range rejected", t.id).into());
                }
                if next != t.position {
                    let command = next;
                    self.bus
                        .write(t.id, reg::GOAL_POSITION, &command.to_le_bytes())?;
                    if hold::word(self.bus, t.id, reg::GOAL_POSITION)? != command {
                        return Err(format!("ID {}: target readback mismatch", t.id).into());
                    }
                    t.position = next;
                }
            }
            let settle_started = Instant::now();
            let settle_deadline = settle_started + Duration::from_millis(300);
            loop {
                // Feedback, not elapsed time alone, permits the next increment.
                self.sample(targets, fraction, phase)?;
                if readings_settled(&self.last_feedback) {
                    break;
                }
                if Instant::now() >= settle_deadline {
                    return self.fail_tracking(
                        phase,
                        fraction,
                        settle_started.elapsed().as_millis(),
                    );
                }
                thread::sleep(Duration::from_millis(TICK_MS));
            }
            thread::sleep(Duration::from_millis(TICK_MS).saturating_sub(tick.elapsed()));
        }
        Ok(())
    }

    fn travel_smooth(
        &mut self,
        targets: &mut [Target],
        path: &smooth::Path,
        index: usize,
        returning: bool,
    ) -> Result<()> {
        let phase = if returning { "lowering" } else { "rising" };
        let fraction = |u: f64| if returning { 1.0 - u } else { u };
        (self.emit)(
            json!({"event":"segment_timing","segment_index":self.segment,
            "direction":if returning {"return"}else{"outward"},"speed_multiplier":self.speed,
            "smooth":true,"interpolation":"monotone_cubic_c1","nominal_travel_ms":path.durations_ms[index],
            "feedback_tick_ms":smooth::TICK_MS,"max_step_counts":smooth::MAX_STEP,"minimum_segment_ms":0}),
        )?;
        self.sample(targets, fraction(0.0), phase)?;
        let mut u = 0.0;
        let mut dt_ms = smooth::TICK_MS as f64;
        while u < 1.0 {
            self.alive()?;
            let tick = Instant::now();
            let previous: Vec<_> = targets.iter().map(|t| t.position).collect();
            let (next_u, positions) = path.advance(index, u, dt_ms, &previous);
            if next_u <= u {
                return Err("smooth interpolation failed to advance".into());
            }
            for (t, &next) in targets.iter_mut().zip(&positions) {
                self.alive()?;
                if !t.contains(next)
                    || hold::count(t.position).abs_diff(hold::count(next))
                        > u32::from(smooth::MAX_STEP)
                {
                    return Err(format!("ID {}: smooth step/range rejected", t.id).into());
                }
                if next != t.position {
                    self.bus
                        .write(t.id, reg::GOAL_POSITION, &next.to_le_bytes())?;
                    t.position = next;
                }
            }
            let settle_started = Instant::now();
            let mut waited = false;
            loop {
                // This full feedback verifies the commanded goal as well as position/faults.
                // Every joint must pass before another target increment is allowed.
                self.sample(targets, fraction(next_u), phase)?;
                if readings_settled(&self.last_feedback) {
                    break;
                }
                waited = true;
                if settle_started.elapsed() >= Duration::from_millis(300) {
                    return self.fail_tracking(
                        phase,
                        fraction(next_u),
                        settle_started.elapsed().as_millis(),
                    );
                }
                thread::sleep(Duration::from_millis(TICK_MS));
            }
            u = next_u;
            thread::sleep(Duration::from_millis(smooth::TICK_MS).saturating_sub(tick.elapsed()));
            dt_ms = if waited {
                smooth::TICK_MS as f64
            } else {
                tick.elapsed().as_secs_f64() * 1000.0
            };
            // Delay/review never creates an unbounded catch-up increment.
            dt_ms = dt_ms.min(smooth::MAX_ADVANCE_MS as f64);
        }
        Ok(())
    }
    fn dwell(&mut self, targets: &[Target], fraction: f64, ms: u64, phase: &str) -> Result<()> {
        let start = Instant::now();
        while start.elapsed() < Duration::from_millis(ms) {
            let tick = Instant::now();
            self.sample(targets, fraction, phase)?;
            if !readings_settled(&self.last_feedback) {
                return self.fail_tracking(phase, fraction, 0);
            }
            thread::sleep(Duration::from_millis(TICK_MS).saturating_sub(tick.elapsed()));
        }
        Ok(())
    }
}
/// One finite rise/hold/return cycle. Any error or signal attempts torque release.
pub fn run<
    B: Bus,
    F: FnMut() -> Result<SensorSample>,
    S: Fn() -> bool,
    E: FnMut(Value) -> Result<()>,
>(
    bus: &mut B,
    plan: &Plan,
    sense: F,
    stop: S,
    emit: E,
) -> Result<()> {
    plan.validate()?;
    run_path(
        bus,
        std::slice::from_ref(plan),
        false,
        None,
        json!(plan),
        Finish::ReturnAfter(plan.hold_ms),
        SequenceProfile::Default,
        1.0,
        false,
        BTreeMap::new(),
        sense,
        stop,
        emit,
    )
}
/// Same feedback/cleanup path as a single cycle; only the validated path is longer.
pub fn run_sequence<
    B: Bus,
    F: FnMut() -> Result<SensorSample>,
    S: Fn() -> bool,
    E: FnMut(Value) -> Result<()>,
>(
    bus: &mut B,
    sequence: &Sequence,
    sense: F,
    stop: S,
    emit: E,
) -> Result<()> {
    run_profiled_sequence(
        bus,
        sequence,
        SequenceProfile::Default,
        false,
        sense,
        stop,
        emit,
    )
}
/// Explicit persistent mode. Travel retains its deadline; only the final monitored
/// dwell is unbounded. A handled stop or fault releases torque without returning.
pub fn run_standing_sequence<
    B: Bus,
    F: FnMut() -> Result<SensorSample>,
    S: Fn() -> bool,
    E: FnMut(Value) -> Result<()>,
>(
    bus: &mut B,
    sequence: &Sequence,
    sense: F,
    stop: S,
    emit: E,
) -> Result<()> {
    run_profiled_sequence(
        bus,
        sequence,
        SequenceProfile::Default,
        true,
        sense,
        stop,
        emit,
    )
}
/// Profile validation runs before capture, target writes, or torque enable.
pub fn run_profiled_sequence<
    B: Bus,
    F: FnMut() -> Result<SensorSample>,
    S: Fn() -> bool,
    E: FnMut(Value) -> Result<()>,
>(
    bus: &mut B,
    sequence: &Sequence,
    profile: SequenceProfile,
    stay_standing: bool,
    sense: F,
    stop: S,
    emit: E,
) -> Result<()> {
    run_profiled_sequence_at_speed(
        bus,
        sequence,
        profile,
        1.0,
        stay_standing,
        sense,
        stop,
        emit,
    )
}
/// Explicit supported timing multiplier; reject invalid values before any I/O.
pub fn run_profiled_sequence_at_speed<
    B: Bus,
    F: FnMut() -> Result<SensorSample>,
    S: Fn() -> bool,
    E: FnMut(Value) -> Result<()>,
>(
    bus: &mut B,
    sequence: &Sequence,
    profile: SequenceProfile,
    speed: f64,
    stay_standing: bool,
    sense: F,
    stop: S,
    emit: E,
) -> Result<()> {
    run_profiled_sequence_with_motion(
        bus,
        sequence,
        profile,
        speed,
        false,
        stay_standing,
        sense,
        stop,
        emit,
    )
}
/// Explicit supported timing multiplier; reject invalid values before any I/O.
pub fn run_profiled_sequence_with_motion<
    B: Bus,
    F: FnMut() -> Result<SensorSample>,
    S: Fn() -> bool,
    E: FnMut(Value) -> Result<()>,
>(
    bus: &mut B,
    sequence: &Sequence,
    profile: SequenceProfile,
    speed: f64,
    smooth: bool,
    stay_standing: bool,
    sense: F,
    stop: S,
    emit: E,
) -> Result<()> {
    validate_motion(profile, speed, smooth)?;
    let plans = sequence.plans_with_profile(profile)?;
    let returning = sequence.validated_return_plans(profile, &plans)?;
    if stay_standing && returning.is_some() {
        return Err("pinned return path requires a finite cycle".into());
    }
    let description = json!({"kind":if stay_standing {"persistent_standing"} else {"sequence"},
        "source":sequence.source,"profile":sequence.motion_description(profile,speed,smooth),
        "standing":plans.last().unwrap().standing,"sequence":sequence});
    let ids: Vec<_> = sequence.start.iter().map(|p| p.id).collect();
    let mut limits = hold::MultiturnLimits::default();
    let mut emit = emit;
    let outcome = (|| {
        if sequence.multiturn {
            limits.select(bus, &ids, &stop)?;
        }
        run_path(
            bus,
            &plans,
            sequence.multiturn,
            returning.as_deref(),
            description,
            if stay_standing {
                Finish::HoldUntilStopped
            } else {
                Finish::ReturnAfter(sequence.hold_ms)
            },
            profile,
            speed,
            smooth,
            sequence.settled_error_counts.clone(),
            sense,
            &stop,
            &mut emit,
        )
    })();
    if let Err(error) = limits.restore(bus) {
        emit(json!({"event":"calibration_restore_failed","error":error.to_string()}))?;
        return Err(error);
    }
    outcome
}

#[derive(Clone, Copy)]
enum Finish {
    ReturnAfter(u64),
    HoldUntilStopped,
}
fn run_path<
    B: Bus,
    F: FnMut() -> Result<SensorSample>,
    S: Fn() -> bool,
    E: FnMut(Value) -> Result<()>,
>(
    bus: &mut B,
    plans: &[Plan],
    multiturn: bool,
    return_plans: Option<&[Plan]>,
    description: Value,
    finish: Finish,
    profile: SequenceProfile,
    speed: f64,
    smooth: bool,
    settled_limits: BTreeMap<u8, u16>,
    sense: F,
    stop: S,
    emit: E,
) -> Result<()> {
    let plan = &plans[0];
    let returning = return_plans.unwrap_or(plans);
    let duration_ms: u64 = match finish {
        Finish::ReturnAfter(ms) => {
            plans.iter().map(|p| p.rise_ms).sum::<u64>()
                + returning.iter().map(|p| p.return_ms).sum::<u64>()
                + ms
        }
        Finish::HoldUntilStopped => plans.iter().map(|p| p.rise_ms).sum(),
    };
    let started = Instant::now();
    let mut r = Runner {
        settled_limits,
        bus,
        plan,
        profile,
        speed,
        smooth,
        sense,
        stop,
        emit,
        started,
        deadline: profile.motion_deadline(started, duration_ms, plans.len()),
        last_imu_count: None,
        last_feedback: Vec::new(),
        segment: 0,
        segments: plans.len(),
    };
    let ids: Vec<_> = plan.start.iter().map(|p| p.id).collect();
    let mut targets = if multiturn {
        hold::capture_positions(r.bus, &ids, &r.stop, hold::packaged_hold_settings(), true)?
    } else {
        hold::capture(r.bus, &ids, &r.stop)?
    };
    for ((t, a), b) in targets.iter().zip(&plan.start).zip(&plan.standing) {
        if hold::count(t.position).abs_diff(hold::count(a.position_raw)) > 4
            || !t.contains(b.position_raw)
            || hold::count(t.position).abs_diff(hold::count(b.position_raw)) > 128
            || u64::from(hold::count(t.position).abs_diff(hold::count(b.position_raw))) * 1000
                > 50 * plan.rise_ms
            || u64::from(hold::count(t.position).abs_diff(hold::count(b.position_raw))) * 1000
                > 50 * plan.return_ms
        {
            return Err(format!(
                "ID {}: starting pose changed or path outside bounds; recapture before moving",
                t.id
            )
            .into());
        }
        if hold::bytes(r.bus, t.id, reg::IDENTITY, verified::IDENTITY.len() as u8)?
            != verified::IDENTITY
        {
            return Err("unverified servo firmware identity".into());
        }
    }
    for p in plans.iter().chain(returning) {
        for (t, (start, goal)) in targets.iter().zip(p.start.iter().zip(&p.standing)) {
            if !t.contains(start.position_raw) {
                return Err(format!(
                    "ID {}: return/start waypoint outside read-back limits",
                    t.id
                )
                .into());
            }
            if !t.contains(goal.position_raw) {
                return Err(format!("ID {}: waypoint outside read-back limits", t.id).into());
            }
        }
    }
    let imu = r.observe(0.0)?;
    (r.emit)(
        json!({"event":"cycle_captured","plan":description,"imu":imu,"positions":targets.iter().map(|t|json!({"id":t.id,"position_raw":t.position})).collect::<Vec<_>>()}),
    )?;
    let initial: Vec<_> = targets.iter().map(|t| t.position).collect();
    let outward_smooth = if smooth {
        let points = std::iter::once(initial.clone())
            .chain(
                plans
                    .iter()
                    .map(|p| p.standing.iter().map(|v| v.position_raw).collect()),
            )
            .collect();
        Some(smooth_path(
            points,
            plans.iter().map(|p| p.rise_ms).collect(),
            speed,
        )?)
    } else {
        None
    };
    let return_smooth = if smooth {
        let end = plans
            .last()
            .unwrap()
            .standing
            .iter()
            .map(|v| v.position_raw)
            .collect();
        let points = std::iter::once(end)
            .chain(returning.iter().rev().enumerate().map(|(i, p)| {
                if i + 1 == returning.len() && return_plans.is_none() {
                    initial.clone()
                } else {
                    p.start.iter().map(|v| v.position_raw).collect()
                }
            }))
            .collect();
        Some(smooth_path(
            points,
            returning.iter().rev().map(|p| p.return_ms).collect(),
            speed,
        )?)
    } else {
        None
    };
    let mut armed = Vec::new();
    let outcome = (|| -> Result<()> {
        // Preload errors must pass through the same release path as motion errors.
        for t in &targets {
            r.alive()?;
            hold::near_target(r.bus, *t, 4)?;
            armed.push(t.id);
            r.bus
                .write(t.id, reg::GOAL_POSITION, &t.position.to_le_bytes())?;
            if hold::word(r.bus, t.id, reg::GOAL_POSITION)? != t.position {
                return Err("preload readback mismatch".into());
            }
            // The device may enable torque on the target write itself.
            let torque = hold::bytes(r.bus, t.id, reg::TORQUE_ENABLE, 1)?[0];
            if !matches!(torque, torque::DISABLED | torque::ENABLED) {
                return Err(format!(
                    "ID {}: invalid torque state after target write: {torque}",
                    t.id
                )
                .into());
            }
            hold::near_target(r.bus, *t, 4)?;
            hold::check_environment(r.bus, t.id)?;
            r.observe(0.0)?;
            (r.emit)(
                json!({"event":"target_latched","id":t.id,"target_raw":t.position,"torque":torque}),
            )?;
        }
        for t in &targets {
            r.alive()?;
            hold::near_target(r.bus, *t, 4)?;
            hold::check_environment(r.bus, t.id)?;
            r.bus.write(t.id, reg::TORQUE_ENABLE, &[torque::ENABLED])?;
            if hold::bytes(r.bus, t.id, reg::TORQUE_ENABLE, 1)? != [torque::ENABLED] {
                return Err("torque-on readback mismatch".into());
            }
            hold::near_target(r.bus, *t, TRACKING_LIMIT)?;
            (r.emit)(json!({"event":"armed","id":t.id,"target_raw":t.position}))?;
        }
        for (index, p) in plans.iter().enumerate() {
            r.plan = p;
            r.segment = index;
            let goal: Vec<_> = p.standing.iter().map(|v| v.position_raw).collect();
            if let Some(path) = &outward_smooth {
                r.travel_smooth(&mut targets, path, index, false)?;
            } else {
                r.travel(&mut targets, &goal, p.rise_ms, false)?;
            }
            (r.emit)(json!({"event":"segment_complete","direction":"outward","index":index}))?;
        }
        match finish {
            Finish::ReturnAfter(ms) => r.dwell(&targets, 1.0, ms, "standing")?,
            Finish::HoldUntilStopped => {
                // Validate a settled final sample before reporting ready and dropping
                // the rise deadline. No target writes occur during this dwell.
                r.sample(&targets, 1.0, "standing")?;
                if !readings_settled(&r.last_feedback) {
                    return r.fail_tracking("standing", 1.0, 0);
                }
                r.deadline = None;
                (r.emit)(json!({"event":"standing_ready","hold_until_stopped":true,
                    "elapsed_ms":started.elapsed().as_millis(),"returned_to_start":false}))?;
                while !(r.stop)() {
                    r.dwell(&targets, 1.0, TICK_MS, "standing")?;
                }
                (r.emit)(json!({"event":"standing_stopped","returned_to_start":false}))?;
                return Ok(());
            }
        }
        r.segments = returning.len();
        for (index, p) in returning.iter().enumerate().rev() {
            r.plan = p;
            r.segment = index;
            let goal = if index == 0 && return_plans.is_none() {
                initial.clone()
            } else {
                p.start.iter().map(|v| v.position_raw).collect()
            };
            if let Some(path) = &return_smooth {
                r.travel_smooth(&mut targets, path, returning.len() - 1 - index, true)?;
            } else {
                r.travel(&mut targets, &goal, p.return_ms, true)?;
            }
            (r.emit)(json!({"event":"segment_complete","direction":"return","index":index}))?;
        }
        r.dwell(&targets, 0.0, 500, "returned")?;
        (r.emit)(
            json!({"event":"cycle_complete","elapsed_ms":started.elapsed().as_millis(),"returned_to_start":return_plans.is_none(),"return_reference_reached":return_plans.is_some(),"tracking_tolerance_counts":r.settled_limits.values().copied().max().unwrap_or(SETTLED_LIMIT),"settled_error_counts":r.settled_limits,"right_knee_tracking_tolerance_counts":r.settled_limits.get(&23).copied().unwrap_or(SETTLED_LIMIT)}),
        )?;
        Ok(())
    })();
    let expected_stop = matches!(finish, Finish::HoldUntilStopped)
        && (r.stop)()
        && outcome
            .as_ref()
            .err()
            .is_some_and(|e| cancellation_error(e.as_ref()));
    let stop_detail = if expected_stop {
        outcome.as_ref().err().map(ToString::to_string)
    } else {
        None
    };
    let cleanup = if armed.is_empty() {
        Ok(())
    } else {
        hold::release(r.bus, &armed)
    };
    let report = (r.emit)(
        json!({"event":"released","ids":armed,"torque_off_confirmed":cleanup.is_ok(),
        "cycle_error":if expected_stop {None} else {outcome.as_ref().err().map(ToString::to_string)},
        "stop_requested":(r.stop)(),"stop_detail":stop_detail,"release_error":cleanup.as_ref().err().map(ToString::to_string)}),
    );
    cleanup?;
    if !expected_stop {
        outcome?;
    }
    report
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{cell::Cell, collections::BTreeMap};
    fn plan() -> Plan {
        Plan {
            version: 1,
            source: "deterministic fixture".into(),
            start: vec![
                Point {
                    id: 10,
                    position_raw: 1000,
                },
                Point {
                    id: 20,
                    position_raw: 2000,
                },
            ],
            standing: vec![
                Point {
                    id: 10,
                    position_raw: 1001,
                },
                Point {
                    id: 20,
                    position_raw: 1999,
                },
            ],
            rise_ms: 500,
            hold_ms: 1000,
            return_ms: 500,
            acceleration_start: [0., 0., 9.81],
            acceleration_standing: [0., 0., 9.81],
            gyro_bias: [0.; 3],
        }
    }
    fn sample(count: u32) -> SensorSample {
        SensorSample {
            timestamp_count: count,
            temperature_c: 30.,
            raw_acceleration: [0, 0, 4096],
            raw_angular_velocity: [0; 3],
            acceleration_m_s2: [0., 0., 9.81],
            angular_velocity_rad_s: [0.; 3],
        }
    }
    struct Mock {
        regs: BTreeMap<u8, [u8; 128]>,
        writes: Vec<(u8, u8, Vec<u8>)>,
        lose_on: bool,
        lose_preload_ack: bool,
        auto_enable_on_target: bool,
        deadband: u16,
        fault_on_second_goal: bool,
    }
    impl Mock {
        fn new() -> Self {
            let mut regs = BTreeMap::new();
            for (id, p) in [(10, 1000u16), (20, 2000)] {
                let mut r = [0; 128];
                r[..5].copy_from_slice(&[3, 46, 0, 10, 31]);
                r[5] = id;
                r[0x21] = 4;
                r[0x0b] = 255;
                r[0x0c] = 15;
                r[0x3e] = 83;
                r[0x3f] = 30;
                r[0x38..0x3a].copy_from_slice(&p.to_le_bytes());
                regs.insert(id, r);
            }
            Self {
                regs,
                writes: Vec::new(),
                lose_on: false,
                lose_preload_ack: false,
                auto_enable_on_target: false,
                deadband: 0,
                fault_on_second_goal: false,
            }
        }
    }
    impl Bus for Mock {
        fn read(&mut self, id: u8, reg: u8, n: u8) -> Result<Vec<u8>> {
            let mut data = self.regs[&id][reg as usize..reg as usize + n as usize].to_vec();
            if self.fault_on_second_goal
                && id == 10
                && reg <= 0x41
                && u16::from(reg) + u16::from(n) > 0x41
                && u16::from_le_bytes([self.regs[&id][0x2a], self.regs[&id][0x2b]]) >= 1002
            {
                data[usize::from(0x41 - reg)] = 2;
            }
            Ok(data)
        }

        fn write(&mut self, id: u8, reg: u8, data: &[u8]) -> Result<()> {
            self.writes.push((id, reg, data.to_vec()));
            let r = self.regs.get_mut(&id).unwrap();
            r[reg as usize..reg as usize + data.len()].copy_from_slice(data);
            if reg == 0x2a && self.auto_enable_on_target {
                r[0x28] = 1;
            }
            if reg == 0x2a && self.lose_preload_ack {
                return Err("target applied but ACK lost".into());
            }
            if reg == 0x2a && r[0x28] == 1 {
                let goal = u16::from_le_bytes([data[0], data[1]]);
                let current = u16::from_le_bytes([r[0x38], r[0x39]]);
                if current.abs_diff(goal) > self.deadband {
                    let position = if goal > current {
                        goal - self.deadband
                    } else {
                        goal + self.deadband
                    };
                    r[0x38..0x3a].copy_from_slice(&position.to_le_bytes());
                }
            }
            if self.lose_on && reg == 0x28 && data == [1] {
                return Err("on applied, ACK lost".into());
            }
            Ok(())
        }
    }

    #[test]
    fn multiturn_sequence_crosses_boundaries_and_restores_device_windows() {
        for smooth in [false, true] {
            let mut seq = sequence();
            seq.multiturn = true;
            seq.start[0].position_raw = 4111;
            seq.start[1].position_raw = hold::wire_count(-6);
            seq.waypoints.truncate(1);
            seq.waypoints[0].positions[0].position_raw = 4088;
            seq.waypoints[0].positions[1].position_raw = 6;
            seq.waypoints[0].duration_ms = 500;
            seq.hold_ms = 1000;
            assert!(seq.plans().is_err());
            assert!(
                seq.plans_with_profile(SequenceProfile::SupportedPosePair)
                    .is_ok()
            );
            let mut bus = Mock::new();
            for point in &seq.start {
                let r = bus.regs.get_mut(&point.id).unwrap();
                r[0x37] = 1;
                r[0x38..0x3a].copy_from_slice(&point.position_raw.to_le_bytes());
            }
            let mut timestamp = 0;
            run_profiled_sequence_with_motion(
                &mut bus,
                &seq,
                SequenceProfile::SupportedPosePair,
                16.0,
                smooth,
                false,
                || {
                    timestamp += 1;
                    Ok(sample(timestamp))
                },
                || false,
                |event| {
                    if event["event"] == "cycle_sample" {
                        assert_eq!(event["max_error_counts"], 0);
                        for v in event["servos"].as_array().unwrap() {
                            assert_eq!(v["error_counts"], 0);
                        }
                    }
                    Ok(())
                },
            )
            .unwrap();
            for point in &seq.start {
                let r = bus.regs[&point.id];
                assert_eq!(r[9..13], [0, 0, 255, 15]);
                assert_eq!(r[0x37], 1);
                assert_eq!(r[0x28], 0);
                assert_eq!(u16::from_le_bytes([r[56], r[57]]), point.position_raw);
                let goals: Vec<_> = bus
                    .writes
                    .iter()
                    .filter(|(id, reg, _)| *id == point.id && *reg == reg::GOAL_POSITION)
                    .map(|(_, _, v)| hold::count(u16::from_le_bytes([v[0], v[1]])))
                    .collect();
                assert!(goals.windows(2).all(|v| v[0].abs_diff(v[1]) <= 10));
            }
            assert!(
                bus.writes
                    .iter()
                    .all(|(_, address, _)| *address != reg::EEPROM_LOCK)
            );
        }
    }

    #[test]
    fn multiturn_limits_restore_after_setup_and_preload_failures() {
        for setup_failure in [false, true] {
            let mut seq = sequence();
            seq.multiturn = true;
            let mut bus = Mock::new();
            for r in bus.regs.values_mut() {
                r[0x37] = 1;
            }
            if setup_failure {
                bus.regs.get_mut(&20).unwrap()[0x37] = 0;
            } else {
                bus.lose_preload_ack = true;
                bus.auto_enable_on_target = true;
            }
            let mut timestamp = 0;
            assert!(
                run_profiled_sequence_with_motion(
                    &mut bus,
                    &seq,
                    SequenceProfile::SupportedPosePair,
                    16.0,
                    true,
                    false,
                    || {
                        timestamp += 1;
                        Ok(sample(timestamp))
                    },
                    || false,
                    |_| Ok(())
                )
                .is_err()
            );
            for r in bus.regs.values() {
                assert_eq!(r[9..13], [0, 0, 255, 15]);
                assert_eq!(r[0x28], 0);
            }
            if setup_failure {
                assert!(
                    bus.writes
                        .iter()
                        .all(|(_, address, _)| *address != reg::GOAL_POSITION
                            && *address != reg::TORQUE_ENABLE)
                );
            }
        }
    }
    #[test]
    fn smooth_profile_rejects_invalid_modes_before_io() {
        for (profile, speed, smooth) in [
            (SequenceProfile::Default, 32.0, true),
            (SequenceProfile::SupportedPosePair, 32.0, false),
            (SequenceProfile::SupportedPosePair, 32.01, true),
            (SequenceProfile::SupportedPosePair, f64::NAN, true),
        ] {
            let mut b = Mock::new();
            assert!(
                run_profiled_sequence_with_motion(
                    &mut b,
                    &sequence(),
                    profile,
                    speed,
                    smooth,
                    false,
                    || panic!("no IMU before validation"),
                    || false,
                    |_| Ok(())
                )
                .is_err()
            );
            assert!(b.writes.is_empty());
        }
    }
    #[test]
    fn smooth_cycle_reaches_exact_endpoints_or_releases_on_tracking_and_fault() {
        for (speed, deadband, fault) in [
            (16.0, 0, false),
            (32.0, 0, false),
            (32.0, 17, false),
            (32.0, 0, true),
        ] {
            let mut b = Mock::new();
            b.deadband = deadband;
            b.fault_on_second_goal = fault;
            let mut seq = sequence();
            seq.waypoints.truncate(1);
            seq.waypoints[0].duration_ms = 3000;
            seq.waypoints[0].positions[0].position_raw = 1120;
            seq.waypoints[0].positions[1].position_raw = 1880;
            let mut count = 0;
            let mut events = Vec::new();
            let result = run_profiled_sequence_with_motion(
                &mut b,
                &seq,
                SequenceProfile::SupportedPosePair,
                speed,
                true,
                false,
                || {
                    count += 1;
                    Ok(sample(count))
                },
                || false,
                |e| {
                    events.push(e);
                    Ok(())
                },
            );
            assert_eq!(result.is_ok(), deadband == 0 && !fault);
            assert_eq!(b.regs[&10][0x28], 0);
            assert_eq!(b.regs[&20][0x28], 0);
            for id in [10, 20] {
                let values: Vec<_> = b
                    .writes
                    .iter()
                    .filter(|(i, r, _)| *i == id && *r == 0x2a)
                    .map(|(_, _, v)| u16::from_le_bytes([v[0], v[1]]))
                    .collect();
                assert!(values.windows(2).all(|p| p[0].abs_diff(p[1]) <= 8));
                if result.is_ok() {
                    assert_eq!(
                        values.last().copied(),
                        Some(if id == 10 { 1000 } else { 2000 })
                    );
                }
            }
            if result.is_ok() {
                assert!(events.iter().any(|e| e["event"] == "cycle_complete"));
                assert!(
                    events
                        .iter()
                        .any(|e| e["phase"] == "standing" && e["servos"][0]["target_raw"] == 1120)
                );
            }
        }
    }
    #[test]
    fn smooth_checks_goal_readback_in_same_full_feedback_and_releases() {
        struct WrongGoal(Mock);
        impl Bus for WrongGoal {
            fn write(&mut self, id: u8, reg: u8, bytes: &[u8]) -> Result<()> {
                self.0.write(id, reg, bytes)
            }
            fn read(&mut self, id: u8, reg: u8, count: u8) -> Result<Vec<u8>> {
                let mut v = self.0.read(id, reg, count)?;
                if reg == 0x28
                    && count == 31
                    && u16::from_le_bytes([v[2], v[3]]) != 1000
                    && id == 10
                {
                    v[2] ^= 1;
                }
                Ok(v)
            }
        }
        let mut b = WrongGoal(Mock::new());
        let mut count = 0;
        let e = run_profiled_sequence_with_motion(
            &mut b,
            &sequence(),
            SequenceProfile::SupportedPosePair,
            32.0,
            true,
            false,
            || {
                count += 1;
                Ok(sample(count))
            },
            || false,
            |_| Ok(()),
        )
        .unwrap_err();
        assert!(e.to_string().contains("target readback mismatch"));
        assert_eq!(b.0.regs[&10][0x28], 0);
        assert_eq!(b.0.regs[&20][0x28], 0);
    }
    #[test]
    fn speed_timing_preserves_defaults_endpoints_step_and_rate_guards() {
        let profile = SequenceProfile::SupportedPosePair;
        for (speed, expected) in [
            (1.0, 128),
            (1.25, 103),
            (1.5, 86),
            (2.0, 64),
            (2.5, 52),
            (3.0, 43),
            (4.0, 32),
            (5.0, 26),
            (6.0, 22),
            (7.0, 19),
            (7.5, 18),
            (8.0, 16),
            (10.0, 13),
            (12.0, 13),
            (15.5, 13),
            (16.0, 13),
        ] {
            assert_eq!(travel_steps(profile, 3000, 128, speed), expected);
            let description = profile.description_at_speed(speed);
            assert_eq!(description["speed_multiplier"], speed);
            assert_eq!(description["settled_limit_counts"], 16);
            assert_eq!(description["hard_limit_counts"], 32);
            assert_eq!(
                description["max_speed_counts_per_second"],
                if speed <= 2.0 {
                    50
                } else {
                    (speed.ceil() as u64) * 25
                }
            );
            assert_eq!(description["max_reference_speed_counts_per_second"], 50);
            assert_eq!(description["hold_duration_scaled"], false);
            for duration in [500_u64, 1000, 3000, 20000] {
                for distance in 0..=128_u64 {
                    if distance * 1000 > 50 * duration {
                        continue;
                    }
                    let steps = travel_steps(profile, duration, distance, speed);
                    assert!(steps * TICK_MS >= 500);
                    assert!(
                        distance * 1000
                            <= u64::from(profile.step_limit(speed)) * 25 * steps * TICK_MS
                    );
                    if speed == 1.0 {
                        assert_eq!(steps, duration.div_ceil(TICK_MS).max(distance));
                    }
                    for (begin, end) in [
                        (1000, 1000 + distance as u16),
                        (2000, 2000 - distance as u16),
                    ] {
                        let mut previous = begin;
                        for n in 1..=steps {
                            let next = interpolate(begin, end, n, steps);
                            assert!(previous.abs_diff(next) <= speed.ceil() as u16);
                            assert!((begin.min(end)..=begin.max(end)).contains(&next));
                            previous = next;
                        }
                        assert_eq!(previous, end);
                    }
                }
            }
        }
        for speed in [1.0_f64, 1.25, 1.5, 1.99, 2.0] {
            for distance in 0..=128_u64 {
                for duration in [500_u64, 1000, 3000, 20000] {
                    let old = ((duration.div_ceil(TICK_MS).max(distance) as f64 / speed).ceil()
                        as u64)
                        .max(distance.div_ceil(2))
                        .max(500_u64.div_ceil(TICK_MS));
                    assert_eq!(travel_steps(profile, duration, distance, speed), old);
                }
            }
        }
        assert_eq!(travel_steps(SequenceProfile::Default, 3000, 128, 1.0), 75);
    }

    #[test]
    fn invalid_speed_is_rejected_before_capture_or_motor_writes() {
        for (profile, speed) in [
            (SequenceProfile::SupportedPosePair, f64::NAN),
            (SequenceProfile::SupportedPosePair, f64::INFINITY),
            (SequenceProfile::SupportedPosePair, -1.0),
            (SequenceProfile::SupportedPosePair, 0.0),
            (SequenceProfile::SupportedPosePair, 0.99),
            (SequenceProfile::SupportedPosePair, 16.01),
            (SequenceProfile::Default, 1.5),
        ] {
            let mut b = Mock::new();
            let result = run_profiled_sequence_at_speed(
                &mut b,
                &sequence(),
                profile,
                speed,
                false,
                || panic!("invalid speed must not read IMU"),
                || false,
                |_| Ok(()),
            );
            assert!(result.is_err());
            assert!(b.writes.is_empty());
        }
    }

    #[test]
    fn finer_supported_commands_retain_tracking_abort_and_release() {
        for (speed, deadband) in [
            (1.0, 0),
            (1.0, 17),
            (1.25, 0),
            (1.25, 17),
            (2.0, 0),
            (2.0, 17),
            (3.0, 0),
            (3.0, 17),
            (5.0, 0),
            (5.0, 17),
            (6.0, 0),
            (6.0, 17),
            (8.0, 0),
            (8.0, 17),
            (16.0, 0),
            (16.0, 17),
        ] {
            let mut b = Mock::new();
            b.deadband = deadband;
            let mut seq = sequence();
            seq.waypoints.truncate(1);
            let delta = if speed > 2.0 { 120 } else { 24 };
            seq.waypoints[0].positions[0].position_raw = 1000 + delta;
            seq.waypoints[0].positions[1].position_raw = 2000 - delta;
            if speed > 2.0 {
                seq.waypoints[0].duration_ms = 3000;
            }
            let mut count = 0;
            let mut events = Vec::new();
            let result = run_profiled_sequence_at_speed(
                &mut b,
                &seq,
                SequenceProfile::SupportedPosePair,
                speed,
                false,
                || {
                    count += 1;
                    Ok(sample(count))
                },
                || false,
                |e| {
                    events.push(e);
                    Ok(())
                },
            );
            assert_eq!(result.is_ok(), deadband == 0);
            assert!(b.regs.values().all(|r| r[40] == 0));
            for id in [10, 20] {
                let commands: Vec<_> = b
                    .writes
                    .iter()
                    .filter(|(sid, reg, _)| *sid == id && *reg == 42)
                    .map(|(_, _, data)| u16::from_le_bytes([data[0], data[1]]))
                    .collect();
                assert!(
                    commands
                        .windows(2)
                        .all(|w| w[0].abs_diff(w[1]) <= speed.ceil() as u16)
                );
                if speed > 2.0 && deadband == 0 {
                    assert_eq!(
                        commands.windows(2).map(|w| w[0].abs_diff(w[1])).max(),
                        // The 500ms floor limits a 120-count segment to 10-count steps at 16x.
                        Some(if speed == 16.0 { 10 } else { speed as u16 })
                    );
                }
            }
            if deadband == 0 {
                assert!(events.iter().any(|e| e["event"] == "cycle_complete"));
                assert_eq!(u16::from_le_bytes([b.regs[&10][56], b.regs[&10][57]]), 1000);
                assert_eq!(u16::from_le_bytes([b.regs[&20][56], b.regs[&20][57]]), 2000);
            } else {
                let failure = events
                    .iter()
                    .find(|e| e["event"] == "tracking_failure")
                    .unwrap();
                assert_eq!(failure["settled_limit_counts"], 16);
                assert_eq!(failure["hard_limit_counts"], 32);
            }
        }
    }

    #[test]
    fn supported_motion_preserves_gains_and_releases_on_success_or_imu_failure() {
        for stay_standing in [false, true] {
            for fail_imu in [false, true] {
                let mut b = Mock::new();
                for r in b.regs.values_mut() {
                    r[21..24].copy_from_slice(&[32, 40, 0]);
                    r[50..53].copy_from_slice(&[32, 40, 0]);
                    r[55] = 1;
                }
                let seq = sequence();
                let mut count = 0;
                let mut events = Vec::new();
                let stop = std::cell::Cell::new(false);
                let result = run_profiled_sequence_with_motion(
                    &mut b,
                    &seq,
                    SequenceProfile::SupportedPosePair,
                    32.0,
                    true,
                    stay_standing,
                    || {
                        count += 1;
                        let mut s = sample(count);
                        if fail_imu && count > 3 {
                            s.angular_velocity_rad_s = [0.61, 0., 0.];
                        }
                        Ok(s)
                    },
                    || stop.get(),
                    |event| {
                        if event["event"] == "standing_ready" {
                            stop.set(true);
                        }
                        events.push(event);
                        Ok(())
                    },
                );
                assert_eq!(result.is_ok(), !fail_imu);
                assert!(
                    b.writes
                        .iter()
                        .all(|(_, address, _)| *address == reg::GOAL_POSITION
                            || *address == reg::TORQUE_ENABLE)
                );
                for r in b.regs.values() {
                    assert_eq!(r[40], 0);
                    assert_eq!(&r[50..53], &[32, 40, 0]);
                    assert_eq!(&r[21..24], &[32, 40, 0]);
                    assert_eq!(r[55], 1);
                }
                assert_eq!(
                    events.iter().any(|e| e["event"] == "cycle_complete"),
                    !fail_imu && !stay_standing
                );
                assert_eq!(
                    events.iter().any(|e| e["event"] == "standing_ready"),
                    !fail_imu && stay_standing
                );
                assert!(
                    events
                        .iter()
                        .any(|e| e["event"] == "released" && e["torque_off_confirmed"] == true)
                );
                if !fail_imu {
                    assert!(events.iter().any(|e| {
                        e["event"] == "cycle_sample"
                            && e["servos"]
                                .as_array()
                                .unwrap()
                                .iter()
                                .all(|j| j["runtime_kp"] == 32 && j["runtime_kd"] == 40)
                    }));
                    let target = if stay_standing {
                        &seq.waypoints.last().unwrap().positions
                    } else {
                        &seq.start
                    };
                    for p in target {
                        assert_eq!(
                            u16::from_le_bytes([b.regs[&p.id][56], b.regs[&p.id][57]]),
                            p.position_raw
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn supported_encoder_review_integrates_with_cycle_guards_and_release() {
        use super::super::encoder_review::{ReadStatusError, ReviewBus};
        use std::cell::RefCell;
        struct Injected<'a> {
            mock: &'a mut Mock,
            runtime_reads: usize,
            fault_writes: usize,
            persistent: bool,
        }
        impl Bus for Injected<'_> {
            fn read(&mut self, id: u8, reg: u8, count: u8) -> Result<Vec<u8>> {
                let mut bytes = self.mock.read(id, reg, count)?;
                if reg == 0x28 && count == 31 {
                    self.runtime_reads += 1;
                    if self.runtime_reads == 5 {
                        self.fault_writes = self.mock.writes.len();
                    }
                    if (6..=7).contains(&self.runtime_reads) {
                        assert_eq!(
                            self.mock.writes.len(),
                            self.fault_writes,
                            "targets must stay frozen"
                        );
                    }
                    if self.runtime_reads == 5 || (self.persistent && self.runtime_reads == 6) {
                        bytes[25] = 2;
                        return Err(Box::new(ReadStatusError {
                            id,
                            address: reg,
                            status: 2,
                            bytes,
                            raw_rx: "injected".into(),
                        }));
                    }
                }
                Ok(bytes)
            }
            fn write(&mut self, id: u8, reg: u8, bytes: &[u8]) -> Result<()> {
                self.mock.write(id, reg, bytes)
            }
        }
        for case in 0..3 {
            let mut mock = Mock::new();
            let events = RefCell::new(Vec::new());
            let recovered = Cell::new(false);
            let emit = |e: Value| -> Result<()> {
                if e["event"] == "encoder_review_recovered" {
                    recovered.set(true);
                }
                events.borrow_mut().push(e);
                Ok(())
            };
            let inner = Injected {
                mock: &mut mock,
                runtime_reads: 0,
                fault_writes: 0,
                persistent: case == 1,
            };
            let mut bus = ReviewBus::new(inner, true, || false, emit);
            let mut count = 0;
            let result = run_profiled_sequence(
                &mut bus,
                &sequence(),
                SequenceProfile::SupportedPosePair,
                false,
                || {
                    count += 1;
                    let mut s = sample(count);
                    if case == 2 && recovered.get() {
                        s.acceleration_m_s2 = [9.81, 0., 0.];
                    }
                    Ok(s)
                },
                || false,
                emit,
            );
            drop(bus);
            assert_eq!(result.is_ok(), case == 0);
            assert!(mock.regs.values().all(|r| r[0x28] == 0));
            let events = events.borrow();
            assert_eq!(
                events.iter().any(|e| e["event"] == "cycle_complete"),
                case == 0
            );
            assert_eq!(
                events
                    .iter()
                    .any(|e| e["event"] == "encoder_review_recovered"),
                case != 1
            );
            assert!(
                events
                    .iter()
                    .any(|e| e["event"] == "released" && e["torque_off_confirmed"] == true)
            );
            if case == 2 {
                assert!(result.err().unwrap().to_string().contains("IMU"));
            }
            if case == 0 {
                assert_eq!(
                    u16::from_le_bytes([mock.regs[&10][0x38], mock.regs[&10][0x39]]),
                    1000
                );
            }
        }
    }

    fn sequence() -> Sequence {
        let p = plan();
        let mut last = p.standing.clone();
        last[0].position_raw += 1;
        last[1].position_raw -= 1;
        Sequence {
            settled_error_counts: BTreeMap::new(),
            multiturn: false,
            return_path: None,
            version: 1,
            source: "two-segment fixture".into(),
            start: p.start,
            waypoints: vec![
                Waypoint {
                    positions: p.standing,
                    duration_ms: 500,
                    acceleration: [0., 0., 9.81],
                },
                Waypoint {
                    positions: last,
                    duration_ms: 500,
                    acceleration: [0., 0., 9.81],
                },
            ],
            hold_ms: 1000,
            acceleration_start: [0., 0., 9.81],
            gyro_bias: [0.; 3],
        }
    }
    fn long_sequence(points: usize, displacement: u16, total_ms: u64) -> Sequence {
        let mut s = sequence();
        s.hold_ms = 3000;
        s.waypoints = (1..=points)
            .map(|i| Waypoint {
                positions: s
                    .start
                    .iter()
                    .map(|p| Point {
                        id: p.id,
                        position_raw: if p.id == 10 {
                            p.position_raw
                                + (u64::from(displacement) * i as u64 / points as u64) as u16
                        } else {
                            p.position_raw
                        },
                    })
                    .collect(),
                duration_ms: total_ms / points as u64
                    + u64::from((i as u64) <= total_ms % points as u64),
                acceleration: s.acceleration_start,
            })
            .collect();
        s
    }
    fn pinned_return_fixture() -> Sequence {
        let mut s = sequence();
        let mut start = s.start.clone();
        start[0].position_raw = 997;
        start[1].position_raw = 2003;
        s.return_path = Some(ReturnPath {
            start,
            waypoints: s.waypoints.clone(),
            acceleration_start: s.acceleration_start,
        });
        s
    }
    #[test]
    fn pinned_return_is_explicit_validated_and_cannot_be_silently_ignored() {
        let s = pinned_return_fixture();
        assert!(s.plans().is_err());
        assert!(
            s.plans_with_profile(SequenceProfile::SupportedPosePair)
                .is_ok()
        );
        for case in 0..5 {
            let mut s = s.clone();
            let back = s.return_path.as_mut().unwrap();
            match case {
                0 => back.waypoints.last_mut().unwrap().positions[0].position_raw += 1,
                1 => back.start[0].position_raw = 4096,
                2 => back.start.reverse(),
                3 => back.waypoints[0].duration_ms = 20001,
                _ => back.waypoints.last_mut().unwrap().acceleration = [0., 1., 9.81],
            }
            assert!(
                s.plans_with_profile(SequenceProfile::SupportedPosePair)
                    .is_err()
            );
        }
        let mut bus = Mock::new();
        assert!(
            run_profiled_sequence(
                &mut bus,
                &s,
                SequenceProfile::SupportedPosePair,
                true,
                || Ok(sample(1)),
                || false,
                |_| Ok(())
            )
            .is_err()
        );
        assert!(bus.writes.is_empty());
        let old = serde_json::to_value(sequence()).unwrap();
        assert!(old.get("return_path").is_none());
        let decoded: Sequence = serde_json::from_value(old).unwrap();
        assert!(decoded.return_path.is_none());
    }
    #[test]
    fn explicit_return_reaches_saved_init_without_unloading_at_stand() {
        let mut bus = Mock::new();
        bus.auto_enable_on_target = true;
        let mut count = 0;
        let mut finished = false;
        run_profiled_sequence(
            &mut bus,
            &pinned_return_fixture(),
            SequenceProfile::SupportedPosePair,
            false,
            || {
                count += 1;
                Ok(sample(count))
            },
            || false,
            |e| {
                if e["event"] == "cycle_complete" {
                    assert_eq!(e["returned_to_start"], false);
                    assert_eq!(e["return_reference_reached"], true);
                    finished = true;
                }
                Ok(())
            },
        )
        .unwrap();
        assert!(finished);
        for (id, p) in [(10, 997u16), (20, 2003)] {
            assert_eq!(&bus.regs[&id][0x38..0x3a], &p.to_le_bytes());
            assert_eq!(bus.regs[&id][0x28], 0);
            assert_eq!(
                bus.writes
                    .iter()
                    .filter(|(i, r, d)| *i == id && *r == 0x28 && d == &[0])
                    .count(),
                1
            );
        }
    }
    #[test]
    fn only_supported_profile_omits_total_wall_time_deadline() {
        let started = Instant::now() - Duration::from_secs(100);
        assert!(
            SequenceProfile::Default
                .motion_deadline(started, 73000, 13)
                .unwrap()
                < Instant::now()
        );
        assert_eq!(
            SequenceProfile::SupportedPosePair.motion_deadline(started, 73000, 13),
            None
        );
        assert_eq!(
            SequenceProfile::Default.motion_deadline(started, 3000, 1),
            Some(started + Duration::from_millis(13000))
        );
    }
    #[test]
    fn supported_runtime_still_aborts_imu_fault_and_releases() {
        let mut bus = Mock::new();
        let mut count = 0;
        let error = run_profiled_sequence(
            &mut bus,
            &sequence(),
            SequenceProfile::SupportedPosePair,
            true,
            || {
                count += 1;
                let mut s = sample(count);
                if count > 3 {
                    s.acceleration_m_s2 = [9.81, 0., 0.];
                }
                Ok(s)
            },
            || false,
            |_| Ok(()),
        )
        .unwrap_err();
        assert!(error.to_string().contains("IMU"));
        assert!(bus.writes.iter().any(|(_, r, d)| *r == 0x28 && d == &[1]));
        assert!(bus.regs.values().all(|r| r[0x28] == 0));
    }
    #[test]
    fn supported_profile_requires_explicit_selection_and_is_bounded() {
        let s = long_sequence(13, 1410, 35000);
        assert!(s.plans().is_err());
        assert_eq!(
            s.plans_with_profile(SequenceProfile::SupportedPosePair)
                .unwrap()
                .len(),
            13
        );
        let boundary = long_sequence(14, 1536, 36000);
        assert!(
            boundary
                .plans_with_profile(SequenceProfile::SupportedPosePair)
                .is_ok()
        );
        for bad in [
            long_sequence(15, 1410, 35000),
            long_sequence(14, 1537, 36000),
            long_sequence(14, 1536, 36001),
        ] {
            assert!(
                bad.plans_with_profile(SequenceProfile::SupportedPosePair)
                    .is_err()
            );
        }
        let mut over_hold = boundary.clone();
        over_hold.hold_ms = 3001; // 72000 + 3001, full hold counts in supported mode.
        assert!(
            over_hold
                .plans_with_profile(SequenceProfile::SupportedPosePair)
                .is_err()
        );
    }
    #[test]
    fn supported_profile_retains_speed_segment_order_range_and_imu_checks() {
        for case in 0..6 {
            let mut s = long_sequence(13, 1410, 35000);
            match case {
                0 => s.waypoints[0].positions[0].position_raw = s.start[0].position_raw + 129,
                1 => s.waypoints[0].duration_ms = 500,
                2 => {
                    s.waypoints[2].positions[0].position_raw =
                        s.waypoints[0].positions[0].position_raw
                }
                3 => s.waypoints[0].positions[0].position_raw = 4096,
                4 => s.waypoints[0].acceleration = [f64::NAN, 0., 9.81],
                _ => s.waypoints[0].positions.reverse(),
            }
            assert!(
                s.plans_with_profile(SequenceProfile::SupportedPosePair)
                    .is_err(),
                "case {case}"
            );
        }
        let legacy = long_sequence(8, 1024, 21000);
        assert!(legacy.plans().is_ok()); // Original 45-second boundary still works.
        let mut above = legacy;
        above.waypoints[0].duration_ms += 1;
        assert!(above.plans().is_err());
    }
    #[test]
    fn supported_runtime_accepts_long_path_then_cancels_before_arming() {
        use std::cell::Cell;
        for persistent in [false, true] {
            let mut bus = Mock::new();
            let stop = Cell::new(false);
            let mut captured = false;
            let result = run_profiled_sequence(
                &mut bus,
                &long_sequence(13, 1410, 35000),
                SequenceProfile::SupportedPosePair,
                persistent,
                || Ok(sample(1)),
                || stop.get(),
                |event| {
                    if event["event"] == "cycle_captured" {
                        assert_eq!(event["plan"]["profile"]["name"], "supported_pose_pair");
                        captured = true;
                        stop.set(true);
                    }
                    Ok(())
                },
            );
            assert!(captured, "long path did not reach capture");
            assert_eq!(result.is_ok(), persistent);
            assert!(bus.writes.is_empty());
        }
    }
    #[test]
    fn invalid_profile_path_is_rejected_before_hardware_writes() {
        for profile in [SequenceProfile::Default, SequenceProfile::SupportedPosePair] {
            for persistent in [false, true] {
                let mut bus = Mock::new();
                let bad = long_sequence(15, 1410, 35000);
                assert!(
                    run_profiled_sequence(
                        &mut bus,
                        &bad,
                        profile,
                        persistent,
                        || Ok(sample(1)),
                        || false,
                        |_| Ok(())
                    )
                    .is_err()
                );
                assert!(bus.writes.is_empty());
            }
        }
    }
    #[test]
    fn target_auto_enable_can_complete_the_guarded_round_trip() {
        let mut bus = Mock::new();
        bus.auto_enable_on_target = true;
        let mut counter = 0;
        let mut completed = false;
        run(
            &mut bus,
            &plan(),
            || {
                counter += 1;
                Ok(sample(counter))
            },
            || false,
            |v| {
                if v["event"] == "cycle_complete" {
                    completed = true;
                }
                Ok(())
            },
        )
        .unwrap();
        assert!(completed);
        assert_eq!(bus.regs[&10][0x28], 0);
        assert_eq!(bus.regs[&20][0x28], 0);
    }

    #[test]
    fn auto_enabled_target_is_released_on_lost_ack_or_output_failure() {
        for lose_ack in [false, true] {
            let mut bus = Mock::new();
            bus.auto_enable_on_target = true;
            bus.lose_preload_ack = lose_ack;
            let mut counter = 0;
            let error = run(
                &mut bus,
                &plan(),
                || {
                    counter += 1;
                    Ok(sample(counter))
                },
                || false,
                |v| {
                    if v["event"] == "target_latched" {
                        assert_eq!(v["torque"], 1);
                        return Err("output failed after implicit enable".into());
                    }
                    Ok(())
                },
            )
            .unwrap_err()
            .to_string();
            assert!(error.contains(if lose_ack {
                "ACK lost"
            } else {
                "output failed"
            }));
            assert_eq!(bus.regs[&10][0x28], 0);
            assert_eq!(bus.regs[&20][0x28], 0);
            assert!(
                !bus.writes
                    .iter()
                    .any(|(_, reg, data)| *reg == 0x28 && data == &[1])
            );
            assert!(
                bus.writes
                    .iter()
                    .any(|(id, reg, data)| *id == 10 && *reg == 0x28 && data == &[0])
            );
        }
    }

    #[test]
    fn interrupted_io_is_cancellation_only_with_an_actual_stop_request() {
        for (requested, kind, expected_ok) in [
            (true, 0, true),
            (false, 0, false),
            (true, 1, false),
            (true, 2, true),
        ] {
            let mut bus = Mock::new();
            let ready = Cell::new(false);
            let stop = Cell::new(false);
            let mut count = 0;
            let mut events = Vec::new();
            let result = run_standing_sequence(
                &mut bus,
                &sequence(),
                || {
                    if ready.get() {
                        stop.set(requested);
                        return Err(match kind {
                            0 => Box::new(std::io::Error::from(std::io::ErrorKind::Interrupted))
                                as Box<dyn Error>,
                            1 => "actual device fault".into(),
                            _ => Box::new(hold::StopRequested),
                        });
                    }
                    count += 1;
                    Ok(sample(count))
                },
                || stop.get(),
                |e| {
                    if e["event"] == "standing_ready" {
                        ready.set(true);
                    }
                    events.push(e);
                    Ok(())
                },
            );
            assert_eq!(result.is_ok(), expected_ok);
            assert!(bus.regs.values().all(|r| r[0x28] == 0));
            let last = events.last().unwrap();
            assert_eq!(last["torque_off_confirmed"], true);
            assert_eq!(last["cycle_error"].is_null(), expected_ok);
            assert_eq!(last["stop_detail"].is_string(), expected_ok);
        }
    }

    #[test]
    fn persistent_hold_outlasts_finite_dwell_without_return_then_releases() {
        let mut bus = Mock::new();
        let stop = Cell::new(false);
        let mut count = 0;
        let mut events = Vec::new();
        let mut ready_at = None;
        run_standing_sequence(
            &mut bus,
            &sequence(),
            || {
                count += 1;
                Ok(sample(count))
            },
            || stop.get(),
            |e| {
                if e["event"] == "standing_ready" {
                    ready_at = Some(Instant::now());
                }
                if e["phase"] == "standing"
                    && ready_at.is_some_and(|t| t.elapsed() > Duration::from_millis(1200))
                {
                    stop.set(true);
                }
                events.push(e);
                Ok(())
            },
        )
        .unwrap();
        assert!(ready_at.unwrap().elapsed() > Duration::from_millis(1000));
        assert!(!events.iter().any(|e| e["phase"] == "lowering"
            || e["phase"] == "returned"
            || e["event"] == "cycle_complete"));
        assert_eq!(events.last().unwrap()["torque_off_confirmed"], true);
        for (id, goal) in [(10, 1002u16), (20, 1998)] {
            assert_eq!(bus.regs[&id][0x28], 0);
            assert_eq!(&bus.regs[&id][0x2a..0x2c], &goal.to_le_bytes());
            assert_eq!(
                bus.writes
                    .iter()
                    .filter(|(i, reg, data)| *i == id && *reg == 0x28 && data == &[0])
                    .count(),
                1
            );
        }
    }
    #[test]
    fn gyro_limits_are_explicit_profile_specific_and_inclusive() {
        for (profile, limit) in [
            (SequenceProfile::Default, 0.5),
            (SequenceProfile::SupportedPosePair, 0.6),
        ] {
            for (speed, valid) in [
                (limit - 1e-6, true),
                (limit, true),
                (limit + 1e-6, false),
                (f64::NAN, false),
                (f64::INFINITY, false),
            ] {
                let mut sample = sample(1);
                sample.angular_velocity_rad_s = [speed, 0., 0.];
                assert_eq!(check_imu(&plan(), 0., &sample, profile).is_ok(), valid);
            }
            assert_eq!(
                profile.description()["imu_envelope"]["corrected_gyro_limit_rad_s"],
                limit
            );
            for (angle_deg, valid) in [(7.99_f64, true), (8.01_f64, false)] {
                let mut sample = sample(1);
                let angle = angle_deg.to_radians();
                sample.acceleration_m_s2 = [9.81 * angle.sin(), 0., 9.81 * angle.cos()];
                assert_eq!(check_imu(&plan(), 0., &sample, profile).is_ok(), valid);
            }
        }
    }

    #[test]
    fn recorded_supported_imu_failure_is_inside_new_envelope_only() {
        let mut plan = plan();
        plan.acceleration_start = [9.309709503417968, 0.3404873987630208, -2.5579650537109373];
        plan.acceleration_standing = plan.acceleration_start;
        plan.gyro_bias = [
            -0.06059201386506981,
            0.04102250962708339,
            0.027023514585045535,
        ];
        let mut sample = sample(2184);
        sample.acceleration_m_s2 = [9.49300958251953, 0.5243301635742187, -2.360682836914062];
        sample.angular_velocity_rad_s = [
            0.433059820651093,
            0.037088246604879506,
            -0.11235557059713497,
        ];
        let error =
            check_imu(&plan, 0.4533333333333333, &sample, SequenceProfile::Default).unwrap_err();
        assert!(error.to_string().contains("limit 0.500"));
        let checked = check_imu(
            &plan,
            0.4533333333333333,
            &sample,
            SequenceProfile::SupportedPosePair,
        )
        .unwrap();
        assert!((checked["corrected_gyro_norm_rad_s"].as_f64().unwrap() - 0.513).abs() < 0.001);
        assert!(checked["gravity_error_deg"].as_f64().unwrap() < 2.);
        assert_eq!(checked["limits"]["corrected_gyro_limit_rad_s"], 0.6);
    }

    #[test]
    fn supported_over_limit_gyro_still_aborts_and_releases_all_armed_ids() {
        let mut bus = Mock::new();
        let mut count = 0;
        let mut events = Vec::new();
        let error = run_profiled_sequence(
            &mut bus,
            &sequence(),
            SequenceProfile::SupportedPosePair,
            false,
            || {
                count += 1;
                let mut s = sample(count);
                if count > 3 {
                    s.angular_velocity_rad_s = [0.600001, 0., 0.];
                }
                Ok(s)
            },
            || false,
            |e| {
                events.push(e);
                Ok(())
            },
        )
        .unwrap_err();
        assert!(error.to_string().contains("limit 0.600"));
        assert!(
            bus.writes
                .iter()
                .any(|(_, reg, data)| *reg == 0x28 && data == &[1])
        );
        assert!(bus.regs.values().all(|r| r[0x28] == 0));
        let failure = events.iter().find(|e| e["event"] == "imu_failure").unwrap();
        assert_eq!(failure["limits"]["gravity_limit_deg"], 8.0);
        assert_eq!(failure["limits"]["corrected_gyro_limit_rad_s"], 0.6);
        assert_eq!(events.last().unwrap()["torque_off_confirmed"], true);
    }

    #[test]
    fn imu_norm_boundaries_remain_unchanged() {
        for (z, valid) in [(7.99, false), (8.0, true), (12.0, true), (12.01, false)] {
            let mut s = sample(1);
            s.acceleration_m_s2 = [0.0, 0.0, z];
            for profile in [SequenceProfile::Default, SequenceProfile::SupportedPosePair] {
                assert_eq!(check_imu(&plan(), 0.0, &s, profile).is_ok(), valid);
            }
        }
    }

    #[test]
    fn persistent_hold_still_checks_imu_and_releases_on_fault() {
        let mut bus = Mock::new();
        let ready = Cell::new(false);
        let mut count = 0;
        let mut events = Vec::new();
        let error = run_standing_sequence(
            &mut bus,
            &sequence(),
            || {
                count += 1;
                let mut s = sample(count);
                if ready.get() {
                    s.angular_velocity_rad_s = [0.6, 0., 0.];
                }
                Ok(s)
            },
            || false,
            |e| {
                if e["event"] == "standing_ready" {
                    ready.set(true);
                }
                events.push(e);
                Ok(())
            },
        )
        .unwrap_err();
        assert!(error.to_string().contains("IMU envelope"));
        assert!(bus.regs.values().all(|r| r[0x28] == 0));
        let fault = events.iter().find(|e| e["event"] == "imu_failure").unwrap();
        assert_eq!(fault["raw_sample"]["angular_velocity_rad_s"][0], 0.6);
        assert!(fault["raw_sample"]["timestamp_count"].as_u64().unwrap() > 0);
        assert_eq!(
            fault["servo_feedback_most_recent"]
                .as_array()
                .unwrap()
                .len(),
            2
        );
        assert_eq!(events.last().unwrap()["event"], "released");
    }
    #[test]
    fn persistent_hold_releases_on_output_failure() {
        let mut bus = Mock::new();
        let mut count = 0;
        let error = run_standing_sequence(
            &mut bus,
            &sequence(),
            || {
                count += 1;
                Ok(sample(count))
            },
            || false,
            |e| {
                if e["event"] == "standing_ready" {
                    return Err("log failure".into());
                }
                Ok(())
            },
        )
        .unwrap_err();
        assert!(error.to_string().contains("log failure"));
        assert!(bus.regs.values().all(|r| r[0x28] == 0));
    }
    #[test]
    fn persistent_mode_does_not_relax_path_validation() {
        let mut p = sequence();
        p.waypoints[1].positions[0].position_raw = 1300;
        let mut bus = Mock::new();
        assert!(
            run_standing_sequence(&mut bus, &p, || Ok(sample(1)), || false, |_| Ok(())).is_err()
        );
        assert!(bus.writes.is_empty());
    }
    #[test]
    fn invalid_sequences_never_write() {
        for case in 0..9 {
            let mut p = sequence();
            match case {
                0 => p.waypoints.clear(),
                1 => p.waypoints[1].positions[0].position_raw = 1200,
                2 => p.waypoints[1].positions[0].id = 11,
                3 => p.waypoints[1].positions[0].position_raw = 999,
                4 => p.waypoints[1].acceleration = [f64::NAN, 0., 0.],
                5 => p.waypoints[1].duration_ms = u64::MAX,
                6 => {
                    for w in &mut p.waypoints {
                        w.duration_ms = 20_000;
                    }
                }
                7 => p.hold_ms = 30_001,
                _ => p.start.clear(),
            }
            let mut bus = Mock::new();
            assert!(run_sequence(&mut bus, &p, || Ok(sample(1)), || false, |_| Ok(())).is_err());
            assert!(bus.writes.is_empty());
        }
    }
    #[test]
    fn longer_sequence_dwell_does_not_expand_travel_budget() {
        let mut p = sequence();
        p.hold_ms = 30_000;
        assert!(p.plans().is_ok());
        // Two 20s legs per segment exceed the unchanged path budget.
        for w in &mut p.waypoints {
            w.duration_ms = 20_000;
        }
        assert!(p.plans().is_err());
        let mut single = plan();
        single.hold_ms = 30_000;
        assert!(single.validate().is_err());
    }
    #[test]
    fn complete_sequence_keeps_torque_across_boundaries_and_returns() {
        let mut bus = Mock::new();
        let mut count = 0;
        let mut events = Vec::new();
        run_sequence(
            &mut bus,
            &sequence(),
            || {
                count += 1;
                Ok(sample(count))
            },
            || false,
            |e| {
                events.push(e);
                Ok(())
            },
        )
        .unwrap();
        assert_eq!(
            events
                .iter()
                .filter(|e| e["event"] == "segment_complete")
                .count(),
            4
        );
        let peak: Vec<_> = events.iter().filter(|e| e["phase"] == "standing").collect();
        assert!(!peak.is_empty());
        assert!(peak.iter().all(|e| e["fraction"] == 1.0));
        for (id, initial) in [(10, 1000u16), (20, 2000)] {
            assert_eq!(bus.regs[&id][0x28], 0);
            assert_eq!(&bus.regs[&id][0x38..0x3a], &initial.to_le_bytes());
            let torque: Vec<_> = bus
                .writes
                .iter()
                .filter(|(sid, r, _)| *sid == id && *r == 0x28)
                .map(|(_, _, d)| d.clone())
                .collect();
            assert_eq!(torque, vec![vec![1], vec![0]]);
        }
    }
    #[test]
    fn second_segment_fault_releases_every_armed_servo() {
        let mut bus = Mock::new();
        bus.fault_on_second_goal = true;
        let mut count = 0;
        let mut events = Vec::new();
        let error = run_sequence(
            &mut bus,
            &sequence(),
            || {
                count += 1;
                Ok(sample(count))
            },
            || false,
            |e| {
                events.push(e);
                Ok(())
            },
        )
        .unwrap_err();
        assert!(error.to_string().contains("fault 0x02"));
        assert!(events.iter().any(|e| e["event"] == "segment_complete"));
        assert!(!events.iter().any(|e| e["event"] == "cycle_complete"));
        assert_eq!(bus.regs[&10][0x28], 0);
        assert_eq!(bus.regs[&20][0x28], 0);
    }
    #[test]
    fn interpolation_is_bounded_monotonic_and_exact() {
        for (a, b) in [(0, 128), (4095, 3967), (100, 100)] {
            let values: Vec<_> = (0..=200).map(|i| interpolate(a, b, i, 200)).collect();
            assert_eq!(values[0], a);
            assert_eq!(values[200], b);
            assert!(values.windows(2).all(|v| v[0].abs_diff(v[1]) <= 1));
            assert!(values.iter().all(|&x| x >= a.min(b) && x <= a.max(b)));
        }
    }
    #[test]
    fn rejects_invalid_plan_before_bus_writes() {
        for change in 0..5 {
            let mut p = plan();
            match change {
                0 => p.standing[0].position_raw = 4096,
                1 => p.standing[0].position_raw = 1200,
                2 => p.start[1].id = 10,
                3 => p.acceleration_start = [0.; 3],
                _ => p.gyro_bias[0] = f64::NAN,
            };
            let mut bus = Mock::new();
            assert!(run(&mut bus, &p, || Ok(sample(1)), || false, |_| Ok(())).is_err());
            assert!(bus.writes.is_empty());
        }
    }
    #[test]
    fn changed_start_is_rejected_before_preload() {
        let mut b = Mock::new();
        b.regs.get_mut(&10).unwrap()[0x38..0x3a].copy_from_slice(&1005u16.to_le_bytes());
        assert!(run(&mut b, &plan(), || Ok(sample(1)), || false, |_| Ok(())).is_err());
        assert!(b.writes.is_empty());
    }
    #[test]
    fn complete_cycle_returns_and_releases() {
        let mut b = Mock::new();
        let mut count = 0;
        let mut events = Vec::new();
        run(
            &mut b,
            &plan(),
            || {
                count += 1;
                Ok(sample(count))
            },
            || false,
            |v| {
                events.push(v);
                Ok(())
            },
        )
        .unwrap();
        assert!(events.iter().any(|e| e["event"] == "cycle_complete"));
        for (id, p) in [(10, 1000u16), (20, 2000)] {
            assert_eq!(&b.regs[&id][0x38..0x3a], &p.to_le_bytes());
            assert_eq!(b.regs[&id][0x28], 0);
        }
        assert!(b.writes.iter().all(|(_, r, _)| [0x2a, 0x28].contains(r)));
    }
    #[test]
    fn sustained_tracking_error_identifies_joint_and_exact_failed_sample() {
        let mut p = plan();
        p.standing[1].position_raw = 1976;
        let mut bus = Mock::new();
        bus.deadband = 17;
        let mut count = 0;
        let mut events = Vec::new();
        let error = run(
            &mut bus,
            &p,
            || {
                count += 1;
                Ok(sample(count))
            },
            || false,
            |e| {
                events.push(e);
                Ok(())
            },
        )
        .unwrap_err();
        assert!(
            error
                .to_string()
                .contains("ID 20: target 1983, feedback 2000, signed error 17 counts")
        );
        let failure = events
            .iter()
            .find(|e| e["event"] == "tracking_failure")
            .unwrap();
        assert_eq!(failure["settled_limit_counts"], 16);
        assert_eq!(failure["hard_limit_counts"], 32);
        assert!(failure["waited_ms"].as_u64().unwrap() >= 300);
        assert_eq!(failure["joints"].as_array().unwrap().len(), 1);
        assert_eq!(failure["joints"][0]["id"], 20);
        let sample = events
            .iter()
            .rev()
            .find(|e| e["event"] == "cycle_sample")
            .unwrap();
        assert_eq!(failure["joints"][0], sample["servos"][1]);
        assert_eq!(events.last().unwrap()["torque_off_confirmed"], true);
        assert!(bus.regs.values().all(|r| r[0x28] == 0));
    }
    #[test]
    fn left_and_right_joints_share_signed_tracking_boundaries() {
        for id in [10, 11, 12, 13, 14, 20, 21, 22, 23, 24, 30, 31, 32, 33] {
            for (error, accepted) in [
                (16, true),
                (-16, true),
                (17, false),
                (-17, false),
                (20, false),
            ] {
                assert_eq!(
                    readings_settled(&[
                        json!({"id":id,"error_counts":error,"settled_limit_counts":SETTLED_LIMIT})
                    ]),
                    accepted
                );
            }
        }
        assert!(!readings_settled(&[]));
        assert!(!readings_settled(&[json!({"id":23})]));
        assert_eq!(TRACKING_LIMIT, 32);
    }
    #[test]
    fn configurable_settling_validates_before_io_and_preserves_legacy_default() {
        let mut value = serde_json::to_value(sequence()).unwrap();
        value
            .as_object_mut()
            .unwrap()
            .remove("settled_error_counts");
        let legacy: Sequence = serde_json::from_value(value).unwrap();
        assert!(legacy.settled_error_counts.is_empty());
        for limit in [0, 33, u16::MAX] {
            let mut seq = sequence();
            seq.settled_error_counts = BTreeMap::from([(10, 32), (20, limit)]);
            let mut bus = Mock::new();
            assert!(
                run_profiled_sequence_with_motion(
                    &mut bus,
                    &seq,
                    SequenceProfile::SupportedPosePair,
                    16.0,
                    true,
                    false,
                    || Ok(sample(1)),
                    || false,
                    |_| Ok(())
                )
                .is_err()
            );
            assert!(bus.writes.is_empty());
        }
        let mut seq = sequence();
        seq.settled_error_counts = BTreeMap::from([(10, 32), (20, 24)]);
        assert!(seq.plans().is_err());
        assert!(
            seq.plans_with_profile(SequenceProfile::SupportedPosePair)
                .is_ok()
        );
        for id in [10, 11, 12, 13, 14, 20, 21, 22, 23, 24, 30, 31, 32, 33] {
            for (error, accepted) in [(-25, false), (-24, true), (24, true), (25, false)] {
                assert_eq!(
                    readings_settled(&[
                        json!({"id":id,"error_counts":error,"settled_limit_counts":24})
                    ]),
                    accepted
                );
            }
        }
    }

    #[test]
    fn configured_limits_require_exact_ids_and_accept_thirty_two() {
        for limits in [
            BTreeMap::from([(10, 32)]),
            BTreeMap::from([(10, 32), (22, 32)]),
            BTreeMap::from([(10, 32), (20, 32), (22, 32)]),
        ] {
            let mut seq = sequence();
            seq.settled_error_counts = limits;
            assert!(
                seq.plans_with_profile(SequenceProfile::SupportedPosePair)
                    .is_err()
            );
        }
        for residual in [32, 33] {
            let mut seq = sequence();
            seq.settled_error_counts = BTreeMap::from([(10, 32), (20, 32)]);
            seq.waypoints.truncate(1);
            seq.waypoints[0].positions[0].position_raw = 1040;
            seq.waypoints[0].positions[1].position_raw = 1960;
            seq.waypoints[0].duration_ms = 1000;
            let mut bus = Mock::new();
            bus.deadband = residual;
            let mut timestamp = 0;
            let mut events = Vec::new();
            let result = run_profiled_sequence_with_motion(
                &mut bus,
                &seq,
                SequenceProfile::SupportedPosePair,
                16.0,
                true,
                false,
                || {
                    timestamp += 1;
                    Ok(sample(timestamp))
                },
                || false,
                |e| {
                    events.push(e);
                    Ok(())
                },
            );
            assert_eq!(result.is_ok(), residual == 32, "{result:?}");
            assert_eq!(events.last().unwrap()["torque_off_confirmed"], true);
            assert!(bus.regs.values().all(|r| r[0x28] == 0));
            if residual == 32 {
                assert!(events.iter().any(|e| e["event"] == "cycle_complete"));
            }
        }
    }

    #[test]
    fn configured_settling_is_used_for_motion_return_and_release() {
        for smooth in [false, true] {
            for residual in [24, 25] {
                let mut seq = sequence();
                seq.settled_error_counts = BTreeMap::from([(10, 32), (20, 24)]);
                seq.waypoints.truncate(1);
                seq.waypoints[0].positions[0].position_raw = 1040;
                seq.waypoints[0].positions[1].position_raw = 1960;
                seq.waypoints[0].duration_ms = 1000;
                let mut bus = Mock::new();
                bus.deadband = residual;
                let mut timestamp = 0;
                let mut events = Vec::new();
                let result = run_profiled_sequence_with_motion(
                    &mut bus,
                    &seq,
                    SequenceProfile::SupportedPosePair,
                    16.0,
                    smooth,
                    false,
                    || {
                        timestamp += 1;
                        Ok(sample(timestamp))
                    },
                    || false,
                    |event| {
                        events.push(event);
                        Ok(())
                    },
                );
                assert_eq!(result.is_ok(), residual == 24, "{result:?}");
                let captured = events
                    .iter()
                    .find(|e| e["event"] == "cycle_captured")
                    .unwrap();
                assert_eq!(captured["plan"]["profile"]["settled_limit_counts"], 32);
                assert_eq!(captured["plan"]["profile"]["hard_limit_counts"], 32);
                for event in events.iter().filter(|e| e["event"] == "cycle_sample") {
                    assert!(
                        event["servos"]
                            .as_array()
                            .unwrap()
                            .iter()
                            .all(|j| j["settled_limit_counts"]
                                == if j["id"] == 10 { 32 } else { 24 })
                    );
                }
                if residual == 24 {
                    let complete = events
                        .iter()
                        .find(|e| e["event"] == "cycle_complete")
                        .unwrap();
                    assert_eq!(complete["settled_error_counts"]["20"], 24);
                    for point in &seq.start {
                        let r = bus.regs[&point.id];
                        assert_eq!(u16::from_le_bytes([r[0x2a], r[0x2b]]), point.position_raw);
                        assert!(
                            u16::from_le_bytes([r[0x38], r[0x39]]).abs_diff(point.position_raw)
                                <= 24
                        );
                    }
                } else {
                    let failure = events
                        .iter()
                        .find(|e| e["event"] == "tracking_failure")
                        .unwrap();
                    assert_eq!(failure["joints"][0]["settled_limit_counts"], 24);
                    assert_eq!(failure["hard_limit_counts"], 32);
                    assert!(failure["waited_ms"].as_u64().unwrap() >= 300);
                }
                assert_eq!(events.last().unwrap()["torque_off_confirmed"], true);
                assert!(bus.regs.values().all(|r| r[0x28] == 0));
            }
        }
    }

    #[test]
    fn both_knees_complete_at_sixteen_and_stop_at_seventeen() {
        for id in [13, 23] {
            for residual in [16, 17] {
                let mut p = plan();
                p.start[1].id = id;
                p.standing[1].id = id;
                p.standing[1].position_raw = 1976;
                let mut b = Mock::new();
                let mut regs = b.regs.remove(&20).unwrap();
                regs[5] = id;
                b.regs.insert(id, regs);
                b.deadband = residual;
                let mut count = 0;
                let mut events = Vec::new();
                let result = run(
                    &mut b,
                    &p,
                    || {
                        count += 1;
                        Ok(sample(count))
                    },
                    || false,
                    |e| {
                        events.push(e);
                        Ok(())
                    },
                );
                assert_eq!(result.is_ok(), residual == 16);
                assert!(b.regs.values().all(|r| r[40] == 0));
                if residual == 17 {
                    let failure = events
                        .iter()
                        .find(|e| e["event"] == "tracking_failure")
                        .unwrap();
                    assert_eq!(failure["joints"][0]["id"], id);
                    assert_eq!(failure["joints"][0]["settled_limit_counts"], 16);
                    assert_eq!(failure["right_knee_settled_limit_counts"], 16);
                    assert_eq!(failure["joints"][0]["error_counts"], 17);
                }
            }
        }
    }
    #[test]
    fn measured_ten_count_residual_can_complete_but_larger_lag_still_stops() {
        let mut p = plan();
        p.standing[0].position_raw = 1024;
        p.standing[1].position_raw = 1976;
        let mut b = Mock::new();
        b.deadband = 10;
        let mut count = 0;
        let mut completed = false;
        run(
            &mut b,
            &p,
            || {
                count += 1;
                Ok(sample(count))
            },
            || false,
            |e| {
                completed |= e["event"] == "cycle_complete";
                Ok(())
            },
        )
        .unwrap();
        assert!(completed);
        for (id, initial) in [(10, 1000u16), (20, 2000)] {
            let raw = &b.regs[&id];
            assert_eq!(u16::from_le_bytes([raw[0x2a], raw[0x2b]]), initial);
            assert!(u16::from_le_bytes([raw[0x38], raw[0x39]]).abs_diff(initial) <= SETTLED_LIMIT);
            assert_eq!(raw[0x28], 0);
        }
        let mut b = Mock::new();
        b.deadband = 24;
        let mut count = 0;
        assert!(
            run(
                &mut b,
                &p,
                || {
                    count += 1;
                    Ok(sample(count))
                },
                || false,
                |_| Ok(())
            )
            .is_err()
        );
        assert_eq!(b.regs[&10][0x28], 0);
        assert_eq!(b.regs[&20][0x28], 0);
    }
    #[test]
    fn lost_enable_ack_and_stop_release() {
        let mut b = Mock::new();
        b.lose_on = true;
        assert!(run(&mut b, &plan(), || Ok(sample(1)), || false, |_| Ok(())).is_err());
        assert_eq!(b.regs[&10][0x28], 0);
        let mut b = Mock::new();
        let stop = Cell::new(false);
        assert!(
            run(
                &mut b,
                &plan(),
                || Ok(sample(1)),
                || stop.get(),
                |v| {
                    if v["event"] == "armed" {
                        stop.set(true);
                    }
                    Ok(())
                }
            )
            .is_err()
        );
        assert_eq!(b.regs[&10][0x28], 0);
    }
    #[test]
    fn stale_or_tilted_imu_after_arm_releases() {
        for tilted in [false, true] {
            let mut b = Mock::new();
            let mut count = 0;
            assert!(
                run(
                    &mut b,
                    &plan(),
                    || {
                        count += 1;
                        let mut s = sample(if tilted { count } else { 1 });
                        if tilted && count > 1 {
                            s.acceleration_m_s2 = [9.81, 0., 0.];
                        }
                        Ok(s)
                    },
                    || false,
                    |_| Ok(())
                )
                .is_err()
            );
            assert_eq!(b.regs[&10][0x28], 0);
            assert_eq!(b.regs[&20][0x28], 0);
        }
    }
}

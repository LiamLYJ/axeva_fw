//! HD-1910 hold and supervised calibration in native encoder coordinates.
use axeva_core::hd1910::{self as servo, feedback, position, reg, sign_magnitude, status, torque};
use serde::Deserialize;
use serde_json::{Value, json};
use std::{
    error::Error,
    num::NonZeroUsize,
    sync::OnceLock,
    thread,
    time::{Duration, Instant},
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HoldSettings {
    pub voltage_range_deci_v: [u8; 2],
    pub max_temperature_c: u8,
    pub min_device_window_counts: u16,
    pub capture_stability_delay_ms: u64,
    pub capture_stability_counts: u16,
    pub release_attempts: NonZeroUsize,
    pub release_retry_delay_ms: u64,
}

pub(super) fn packaged_hold_settings() -> &'static HoldSettings {
    #[derive(Deserialize)]
    struct Config {
        servo_control: ServoControl,
    }
    #[derive(Deserialize)]
    struct ServoControl {
        hold: HoldSettings,
    }
    static SETTINGS: OnceLock<HoldSettings> = OnceLock::new();
    SETTINGS.get_or_init(|| {
        serde_json::from_str::<Config>(include_str!("../../../../../config/robotd.json"))
            .expect("invalid packaged servo hold settings")
            .servo_control
            .hold
    })
}

pub trait Bus {
    fn read(&mut self, id: u8, register: u8, count: u8) -> Result<Vec<u8>>;
    fn write(&mut self, id: u8, register: u8, bytes: &[u8]) -> Result<()>;
    fn hold_reading(
        &mut self,
        target: Target,
        tolerance: u16,
        _fixed: bool,
    ) -> Result<(u16, u8, u8)>
    where
        Self: Sized,
    {
        let position = near_target(self, target, tolerance)?;
        let (voltage, temperature) = check_environment(self, target.id)?;
        if bytes(self, target.id, reg::TORQUE_ENABLE, 1)? != [torque::ENABLED] {
            return Err(format!("ID {}: torque unexpectedly disabled", target.id).into());
        }
        Ok((position, voltage, temperature))
    }
    fn feedback(&mut self, target: Target, tolerance: u16) -> Result<Feedback> {
        let bytes = self.read(target.id, feedback::START, feedback::BYTES)?;
        decode_feedback(&bytes, target, tolerance)
    }
}

#[derive(Clone, Copy)]
pub struct Target {
    pub(super) id: u8,
    pub(super) position: u16,
    pub(super) min: u16,
    pub(super) max: u16,
}

// HLS_2 position registers use sign magnitude; never interpolate wire words.
pub(super) fn count(raw: u16) -> i32 {
    sign_magnitude(raw, position::SIGN_BIT)
}

pub(super) fn wire_count(value: i32) -> u16 {
    let magnitude = value.unsigned_abs() as u16;
    if value < 0 {
        magnitude | 0x8000
    } else {
        magnitude
    }
}

// Calibration may begin while an unpowered joint is settling in the operator's support.
const CALIBRATION_CAPTURE_COUNTS: u16 = 8;

impl Target {
    fn capture_tolerance(self, single_turn: u16) -> u16 {
        if self.multiturn() {
            CALIBRATION_CAPTURE_COUNTS
        } else {
            single_turn
        }
    }

    fn multiturn(self) -> bool {
        (self.min, self.max) == (0, 0)
    }

    pub(super) fn contains(self, raw: u16) -> bool {
        self.multiturn() || (self.min..=self.max).contains(&raw)
    }
}

pub fn validate_ids(ids: &[u8]) -> Result<()> {
    if ids.is_empty() || ids.len() > 15 || ids.iter().any(|id| *id > servo::MAX_UNICAST_ID) {
        return Err("specify 1..=15 unicast servo IDs in 0..=253".into());
    }
    for (index, id) in ids.iter().enumerate() {
        if ids[..index].contains(id) {
            return Err(format!("duplicate ID {id}").into());
        }
    }
    Ok(())
}

pub(super) fn bytes(bus: &mut impl Bus, id: u8, reg: u8, count: u8) -> Result<Vec<u8>> {
    let value = bus.read(id, reg, count)?;
    if value.len() != usize::from(count) {
        return Err(format!("ID {id}: short register read").into());
    }
    Ok(value)
}
pub(super) fn word(bus: &mut impl Bus, id: u8, reg: u8) -> Result<u16> {
    let v = bytes(bus, id, reg, servo::WORD_BYTES)?;
    Ok(u16::from_le_bytes([v[0], v[1]]))
}
fn validate_environment(
    id: u8,
    fault: u8,
    voltage: u8,
    temp: u8,
    settings: &HoldSettings,
) -> Result<(u8, u8)> {
    if fault != status::OK {
        return Err(format!("ID {id}: fault 0x{fault:02x}").into());
    }
    let [min_voltage, max_voltage] = settings.voltage_range_deci_v;
    if !(min_voltage..=max_voltage).contains(&voltage) || temp > settings.max_temperature_c {
        return Err(
            format!("ID {id}: voltage/temperature rejected: {voltage} dV, {temp} C").into(),
        );
    }
    Ok((voltage, temp))
}
pub(super) fn check_environment(bus: &mut impl Bus, id: u8) -> Result<(u8, u8)> {
    check_environment_with_settings(bus, id, packaged_hold_settings())
}

pub(super) fn check_environment_with_settings(
    bus: &mut impl Bus,
    id: u8,
    settings: &HoldSettings,
) -> Result<(u8, u8)> {
    let fault = bytes(bus, id, reg::FAULT, 1)?[0];
    let env = bytes(bus, id, reg::VOLTAGE, servo::ENVIRONMENT_BYTES)?;
    validate_environment(id, fault, env[0], env[1], settings)
}
fn validate_position(target: Target, current: u16, tolerance: u16) -> Result<u16> {
    if !target.contains(current) {
        return Err(format!(
            "ID {}: position {current} outside device limits {}..{}",
            target.id, target.min, target.max
        )
        .into());
    }
    let error = count(current).abs_diff(count(target.position));
    if error > u32::from(tolerance) {
        return Err(format!("ID {}: encoder {}, reference {}, difference {error} counts exceeds tolerance {tolerance}",
            target.id, count(current), count(target.position)).into());
    }
    Ok(current)
}
pub(super) fn near_target(bus: &mut impl Bus, target: Target, tolerance: u16) -> Result<u16> {
    validate_position(
        target,
        word(bus, target.id, reg::PRESENT_POSITION)?,
        tolerance,
    )
}
/// Same safety fields plus load/current/gain telemetry in one response.
/// The block narrows sample skew but is not an atomic device-side sensor latch.
pub struct Feedback {
    pub position: u16,
    pub goal_position: u16,
    pub voltage: u8,
    pub temperature: u8,
    pub load_deci_percent: i32,
    pub phase_current_raw: i32,
    pub runtime_kp: u8,
    pub runtime_kd: u8,
    pub current_limit_raw: u16,
    pub torque_limit_raw: u16,
}
pub(super) fn runtime_feedback(
    bus: &mut impl Bus,
    target: Target,
    tolerance: u16,
) -> Result<Feedback> {
    bus.feedback(target, tolerance)
}
pub(super) fn decode_feedback(r: &[u8], target: Target, tolerance: u16) -> Result<Feedback> {
    decode_feedback_with_settings(r, target, tolerance, packaged_hold_settings())
}

pub(super) fn decode_feedback_with_settings(
    r: &[u8],
    target: Target,
    tolerance: u16,
    settings: &HoldSettings,
) -> Result<Feedback> {
    if r.len() != usize::from(feedback::BYTES) {
        return Err(format!("ID {}: short feedback read", target.id).into());
    }
    let (voltage, temperature) = validate_environment(
        target.id,
        r[feedback::FAULT],
        r[feedback::VOLTAGE],
        r[feedback::TEMPERATURE],
        settings,
    )?;
    if r[feedback::TORQUE] != torque::ENABLED {
        return Err(format!("ID {}: torque unexpectedly off", target.id).into());
    }
    let word = |offset: usize| u16::from_le_bytes([r[offset], r[offset + 1]]);
    let position = validate_position(target, word(feedback::POSITION), tolerance)?;
    Ok(Feedback {
        position,
        goal_position: word(feedback::GOAL_POSITION),
        voltage,
        temperature,
        load_deci_percent: sign_magnitude(word(feedback::LOAD), servo::LOAD_SIGN_BIT),
        phase_current_raw: sign_magnitude(word(feedback::PHASE_CURRENT), servo::CURRENT_SIGN_BIT),
        runtime_kp: r[feedback::KP],
        runtime_kd: r[feedback::KD],
        current_limit_raw: word(feedback::CURRENT_LIMIT),
        torque_limit_raw: word(feedback::TORQUE_LIMIT),
    })
}

#[derive(Debug)]
pub(super) struct StopRequested;
impl std::fmt::Display for StopRequested {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "hold interrupted; releasing torque")
    }
}
impl std::error::Error for StopRequested {}

pub(super) fn check_stop(stop: &impl Fn() -> bool) -> Result<()> {
    if stop() {
        Err(Box::new(StopRequested))
    } else {
        Ok(())
    }
}

/// Disable every listed servo even if a preceding one fails. Revisit unconfirmed
/// IDs in bounded rounds so a short bus outage cannot strand the first IDs.
/// An ACK loss is ambiguous: only an independent torque-state read confirms off.
pub fn release(bus: &mut impl Bus, ids: &[u8]) -> Result<()> {
    release_with_settings(bus, ids, packaged_hold_settings())
}

pub(super) fn release_with_settings(
    bus: &mut impl Bus,
    ids: &[u8],
    settings: &HoldSettings,
) -> Result<()> {
    validate_ids(ids)?;
    let mut pending: Vec<u8> = ids.iter().rev().copied().collect();
    let mut details = Vec::new();
    let attempts = settings.release_attempts.get();
    for round in 0..attempts {
        if round > 0 {
            thread::sleep(Duration::from_millis(settings.release_retry_delay_ms));
        }
        details.clear();
        pending.retain(|&id| {
            let write_error = bus
                .write(id, reg::TORQUE_ENABLE, &[torque::DISABLED])
                .err()
                .map(|e| e.to_string());
            match bytes(bus, id, reg::TORQUE_ENABLE, 1) {
                Ok(value) if value == [torque::DISABLED] => false,
                readback => {
                    let reason = match readback {
                        Ok(value) => format!("torque readback {value:?}"),
                        Err(error) => error.to_string(),
                    };
                    details.push(format!("ID {id}: {reason}; write error: {write_error:?}"));
                    true
                }
            }
        });
        if pending.is_empty() {
            return Ok(());
        }
    }
    Err(format!("TORQUE OFF NOT CONFIRMED for IDs {pending:?} after {attempts} rounds: {}; support robot and switch off servo supply", details.join("; ")).into())
}

pub(super) fn capture(
    bus: &mut impl Bus,
    ids: &[u8],
    stop: &impl Fn() -> bool,
) -> Result<Vec<Target>> {
    capture_with_settings(bus, ids, stop, packaged_hold_settings())
}

fn check_device_mode(bus: &mut impl Bus, id: u8) -> Result<()> {
    if bytes(bus, id, reg::ID, 2)? != [id, servo::BAUD_CODE_1_MBPS]
        || bytes(bus, id, reg::MODE, 1)? != [servo::MODE_POSITION_PD]
    {
        return Err(format!("ID {id}: unexpected ID/baud/mode; expected 1 Mbps, mode 4").into());
    }
    Ok(())
}

fn device_limits(
    bus: &mut impl Bus,
    id: u8,
    settings: &HoldSettings,
    multiturn: bool,
) -> Result<(u16, u16)> {
    let limits = bytes(bus, id, reg::MIN_POSITION, servo::POSITION_LIMITS_BYTES)?;
    let min = u16::from_le_bytes([limits[0], limits[1]]);
    let max = u16::from_le_bytes([limits[2], limits[3]]);
    if multiturn {
        if (min, max) == (0, 0) {
            return Ok((min, max));
        }
        return Err(format!(
            "ID {id}: calibration multi-turn configuration changed ({min}..{max})"
        )
        .into());
    }
    if max > position::MAX || max <= min.saturating_add(settings.min_device_window_counts) {
        return Err(format!("ID {id}: invalid device limits {min}..{max}").into());
    }
    Ok((min, max))
}

pub(super) fn capture_with_settings(
    bus: &mut impl Bus,
    ids: &[u8],
    stop: &impl Fn() -> bool,
    settings: &HoldSettings,
) -> Result<Vec<Target>> {
    capture_positions(bus, ids, stop, settings, false)
}

pub(super) fn capture_positions(
    bus: &mut impl Bus,
    ids: &[u8],
    stop: &impl Fn() -> bool,
    settings: &HoldSettings,
    multiturn: bool,
) -> Result<Vec<Target>> {
    validate_ids(ids)?;
    let mut targets = Vec::new();
    for &id in ids {
        check_stop(stop)?;
        check_device_mode(bus, id)?;
        if bytes(bus, id, reg::TORQUE_ENABLE, 1)? != [torque::DISABLED] {
            return Err(format!("ID {id}: torque must initially be off").into());
        }
        check_environment_with_settings(bus, id, settings)?;
        let (min, max) = device_limits(bus, id, settings, multiturn)?;
        let position = word(bus, id, reg::PRESENT_POSITION)?;
        if !multiturn && !(min..=max).contains(&position) {
            return Err(format!("ID {id}: raw position {position} outside verified limits {min}..{max}; no modulo/sign conversion is attempted").into());
        }
        // Holding writes the measured position exactly; it makes no step toward
        // a boundary. Keep the nudge margin in the separate movement path.
        targets.push(Target {
            id,
            position,
            min,
            max,
        });
    }
    // Refresh the unpowered snapshot after a hand adjustment. All joints need
    // a stable pair from the same round before any goal can be written.
    let mut rounds_left = if multiturn { 5 } else { 1 };
    loop {
        thread::sleep(Duration::from_millis(settings.capture_stability_delay_ms));
        rounds_left -= 1;
        let mut stable = true;
        for target in &mut targets {
            check_stop(stop)?;
            let current = word(bus, target.id, reg::PRESENT_POSITION)?;
            let tolerance = target.capture_tolerance(settings.capture_stability_counts);
            if let Err(error) = validate_position(*target, current, tolerance) {
                if rounds_left == 0 {
                    return Err(format!("start position did not settle: {error}").into());
                }
                stable = false;
            }
            target.position = current;
        }
        if stable {
            return Ok(targets);
        }
    }
}

const RECALL_IDS: [u8; 14] = [10, 11, 12, 13, 14, 30, 31, 32, 33, 20, 21, 22, 23, 24];
const RECALL_STEP: u16 = 4;
const SINGLE_TURN_RECALL_MAX_DISTANCE: u16 = 1536;
const RECALL_FOLLOW_COUNTS: u32 = 16;
const HOLD_TRACKING_COUNTS: u16 = 32;
// Leave room for the next command step within the existing tracking guard.
const CALIBRATION_FOLLOW_COUNTS: u32 = (HOLD_TRACKING_COUNTS - RECALL_STEP) as u32;

pub(super) fn validate_recall(ids: &[u8], goals: &[u16], multiturn: bool) -> Result<()> {
    if multiturn && ids != RECALL_IDS {
        return Err("multi-turn calibration requires the supervised 14-axis workbench".into());
    }
    if goals.contains(&0x8000) {
        return Err("saved position encodes negative zero; use 0 for zero counts".into());
    }
    if !goals.is_empty()
        && (ids != RECALL_IDS
            || goals.len() != ids.len()
            || (!multiturn && goals.iter().any(|&p| p > position::MAX)))
    {
        return Err(
            "recall requires 14 encoder positions for the selected mode in workbench model order"
                .into(),
        );
    }
    Ok(())
}

#[derive(Default)]
struct Recall {
    starts: Vec<u16>,
    distance: u16,
    progress: u16,
}

impl Recall {
    fn new(targets: &[Target], goals: &[u16]) -> Result<Self> {
        let mut distance = 0;
        for (t, &goal) in targets.iter().zip(goals) {
            if !t.contains(goal) {
                return Err(format!(
                    "ID {}: saved position {goal} outside servo limits {}..{}",
                    t.id, t.min, t.max
                )
                .into());
            }
            let travel = count(t.position).abs_diff(count(goal)) as u16;
            if !t.multiturn() && travel > SINGLE_TURN_RECALL_MAX_DISTANCE {
                return Err(format!("ID {}: recall travel {travel} counts exceeds single-turn limit {SINGLE_TURN_RECALL_MAX_DISTANCE}", t.id).into());
            }
            distance = distance.max(travel);
        }
        Ok(Self {
            starts: targets.iter().map(|t| t.position).collect(),
            distance,
            progress: 0,
        })
    }

    fn advance(
        &mut self,
        bus: &mut impl Bus,
        targets: &mut [Target],
        goals: &[u16],
        stop: &impl Fn() -> bool,
    ) -> Result<()> {
        self.progress = self.distance.min(self.progress.saturating_add(RECALL_STEP));
        for ((t, &start), &goal) in targets.iter_mut().zip(&self.starts).zip(goals) {
            check_stop(stop)?;
            // At most 65534 counts of travel. Use i64 for the interpolation product.
            let start = i64::from(count(start));
            let delta = i64::from(count(goal)) - start;
            let next = start + delta * i64::from(self.progress) / i64::from(self.distance);
            let p = wire_count(next as i32);
            if p != t.position {
                bus.write(t.id, reg::GOAL_POSITION, &p.to_le_bytes())?;
                t.position = p;
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) struct SavedPose {
    pub(super) positions: [u16; 14],
    pub(super) offsets: [u16; 14],
}
impl SavedPose {
    pub(super) const HEX_DIGITS: usize = RECALL_IDS.len() * 2 * 4;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum AxisCommand {
    Release(u8),
    Free(u8),
    Rehold(u8),
    Recall(SavedPose),
}

// Caller has registered the ID for cleanup: the goal write itself may energize it.
fn preload(bus: &mut impl Bus, target: Target) -> Result<u8> {
    bus.write(
        target.id,
        reg::GOAL_POSITION,
        &target.position.to_le_bytes(),
    )?;
    if word(bus, target.id, reg::GOAL_POSITION)? != target.position {
        return Err(format!("ID {}: preload readback mismatch", target.id).into());
    }
    // HLS target writes may enable torque (observed on the AX robot).
    // Keep that joint monitored and in cleanup even before explicit enable.
    let torque = bytes(bus, target.id, reg::TORQUE_ENABLE, 1)?[0];
    if !matches!(torque, torque::DISABLED | torque::ENABLED) {
        return Err(format!(
            "ID {}: invalid torque state after target write: {torque}",
            target.id
        )
        .into());
    }
    near_target(bus, target, target.capture_tolerance(4))?;
    check_environment(bus, target.id)?;
    Ok(torque)
}

fn enable_target(bus: &mut impl Bus, target: Target, stop: &impl Fn() -> bool) -> Result<()> {
    near_target(bus, target, target.capture_tolerance(4))?;
    check_environment(bus, target.id)?;
    check_stop(stop)?;
    bus.write(target.id, reg::TORQUE_ENABLE, &[torque::ENABLED])?;
    if bytes(bus, target.id, reg::TORQUE_ENABLE, 1)? != [torque::ENABLED] {
        return Err(format!("ID {}: torque-on readback mismatch", target.id).into());
    }
    near_target(bus, target, 32)?;
    Ok(())
}

// Released joints may cross the single-turn boundary by hand. Keep the wire
// word as evidence and decode its native signed value only for measurement.
fn free_reading(bus: &mut impl Bus, id: u8) -> Result<(u16, u8, u8)> {
    let data = bytes(bus, id, feedback::START, feedback::BYTES)?;
    if data[feedback::TORQUE] != torque::DISABLED {
        return Err(format!("ID {id}: released axis unexpectedly powered").into());
    }
    let (voltage, temperature) = validate_environment(
        id,
        data[feedback::FAULT],
        data[feedback::VOLTAGE],
        data[feedback::TEMPERATURE],
        packaged_hold_settings(),
    )?;
    let raw = u16::from_le_bytes([data[feedback::POSITION], data[feedback::POSITION + 1]]);
    Ok((raw, voltage, temperature))
}

enum Rehold {
    Confirmed,
    Rejected(String),
}

fn rehold(bus: &mut impl Bus, target: &mut Target, stop: &impl Fn() -> bool) -> Result<Rehold> {
    let id = target.id;
    let settings = packaged_hold_settings();
    check_device_mode(bus, id)?;
    let (min, max) = device_limits(bus, id, settings, target.multiturn())?;
    let (first, _, _) = free_reading(bus, id)?;
    let range_error = |raw| {
        Rehold::Rejected(format!(
            "ID {id}: position word {raw} outside device limits {min}..{max}"
        ))
    };
    if !target.multiturn() && !(min..=max).contains(&first) {
        return Ok(range_error(first));
    }
    thread::sleep(Duration::from_millis(settings.capture_stability_delay_ms));
    check_stop(stop)?;
    // Read torque, fault, environment and position together for both samples.
    let (current, _, _) = free_reading(bus, id)?;
    if !target.multiturn() && !(min..=max).contains(&current) {
        return Ok(range_error(current));
    }
    if count(current).abs_diff(count(first))
        > u32::from(target.capture_tolerance(settings.capture_stability_counts))
    {
        return Ok(Rehold::Rejected(format!(
            "ID {id}: position moved from {first} to {current} during capture"
        )));
    }
    let captured = Target {
        id,
        position: current,
        min,
        max,
    };
    check_stop(stop)?;
    // The previous hold target is deliberately not used for any write here.
    preload(bus, captured)?;
    enable_target(bus, captured, stop)?;
    bus.hold_reading(captured, 32, false)?;
    if word(bus, id, reg::GOAL_POSITION)? != current {
        return Err(format!("ID {id}: rehold goal readback mismatch").into());
    }
    check_stop(stop)?;
    *target = captured;
    Ok(Rehold::Confirmed)
}

fn mixed_position(bus: &mut impl Bus, target: Target, free: bool) -> Result<u16> {
    let position = if free {
        free_reading(bus, target.id)?.0
    } else {
        // Use one strict runtime block during preparation; a prior fixed pose's
        // transient-encoder review cannot qualify a new motion start.
        let raw = bytes(bus, target.id, feedback::START, feedback::BYTES)?;
        let sample = decode_feedback(&raw, target, HOLD_TRACKING_COUNTS)?;
        if sample.goal_position != target.position {
            return Err(format!("ID {}: prior hold goal changed", target.id).into());
        }
        sample.position
    };
    if !target.contains(position) {
        return Err(format!("ID {}: invalid recall start {position}", target.id).into());
    }
    Ok(position)
}

// Start from live positions within the existing supervisor. No torque-off or
// limit-register writes occur during this transition. The owner's original
// full cleanup scope covers every write, including a preload whose ACK is lost.
fn prepare_live_recall(
    bus: &mut impl Bus,
    targets: &mut [Target],
    free: &[u8],
    pose: SavedPose,
    stop: &impl Fn() -> bool,
) -> Result<Recall> {
    validate_recall(&RECALL_IDS, &pose.positions, true)?;
    let settings = packaged_hold_settings();
    if bytes(bus, 34, reg::TORQUE_ENABLE, 1)? != [torque::DISABLED] {
        return Err("mouth torque must remain off during calibration recall".into());
    }
    let mut positions = Vec::with_capacity(targets.len());
    // Check every saved reference and every joint before rearming the first axis.
    for ((&target, goal), offset) in targets.iter().zip(pose.positions).zip(pose.offsets) {
        check_stop(stop)?;
        let id = target.id;
        check_device_mode(bus, id)?;
        if bytes(
            bus,
            id,
            reg::IDENTITY,
            servo::verified::IDENTITY.len() as u8,
        )? != servo::verified::IDENTITY
            || bytes(bus, id, reg::EEPROM_LOCK, 1)? != [servo::lock::LOCKED]
            || word(bus, id, reg::POSITION_OFFSET)? != offset
            || device_limits(bus, id, settings, target.multiturn())? != (target.min, target.max)
            || !target.contains(goal)
        {
            return Err(format!(
                "ID {id}: saved pose or device configuration does not match this hold"
            )
            .into());
        }
        positions.push(mixed_position(bus, target, free.contains(&id))?);
    }
    thread::sleep(Duration::from_millis(settings.capture_stability_delay_ms));
    for (&target, position) in targets.iter().zip(&mut positions) {
        check_stop(stop)?;
        let measured = mixed_position(bus, target, free.contains(&target.id))?;
        validate_position(
            target_with_position(target, *position),
            measured,
            target.capture_tolerance(settings.capture_stability_counts),
        )?;
        *position = measured;
    }
    for (target, position) in targets.iter_mut().zip(positions) {
        check_stop(stop)?;
        let was_free = free.contains(&target.id);
        // Take one more reading just before latching this ID. Never command the
        // former goal of a hand-moved, released joint.
        let measured = mixed_position(bus, *target, was_free)?;
        validate_position(
            target_with_position(*target, position),
            measured,
            target.capture_tolerance(settings.capture_stability_counts),
        )?;
        let captured = target_with_position(*target, wire_count(count(measured)));
        check_stop(stop)?;
        if was_free || captured.position != target.position {
            preload(bus, captured)?;
        }
        if was_free {
            enable_target(bus, captured, stop)?;
        }
        *target = captured;
    }
    for &target in targets.iter() {
        check_stop(stop)?;
        mixed_position(bus, target, false)?;
    }
    check_stop(stop)?;
    Recall::new(targets, &pose.positions)
}

fn target_with_position(target: Target, position: u16) -> Target {
    Target { position, ..target }
}

#[cfg(test)]
fn run(
    bus: &mut impl Bus,
    ids: &[u8],
    duration: Option<Duration>,
    stop: impl Fn() -> bool,
    emit: impl FnMut(Value) -> Result<()>,
) -> Result<()> {
    run_to(bus, ids, duration, &[], stop, None, emit)
}

/// Capture all targets before writing any goal. A goal write may itself arm a servo.
/// On exit release every ID whose goal or torque-on write may have been sent.
pub(super) fn run_to(
    bus: &mut impl Bus,
    ids: &[u8],
    duration: Option<Duration>,
    goals: &[u16],
    stop: impl Fn() -> bool,
    next_command: Option<&dyn Fn() -> Option<AxisCommand>>,
    emit: impl FnMut(Value) -> Result<()>,
) -> Result<()> {
    run_in_mode(bus, ids, duration, goals, stop, next_command, emit, false)
}

#[derive(Default)]
pub(super) struct MultiturnLimits {
    changed: Vec<(u8, Vec<u8>)>,
}

impl MultiturnLimits {
    pub(super) fn select(
        &mut self,
        bus: &mut impl Bus,
        ids: &[u8],
        stop: &impl Fn() -> bool,
    ) -> Result<()> {
        for &id in ids {
            check_stop(&stop)?;
            check_device_mode(bus, id)?;
            if bytes(
                bus,
                id,
                reg::IDENTITY,
                servo::verified::IDENTITY.len() as u8,
            )? != servo::verified::IDENTITY
                || bytes(bus, id, reg::TORQUE_ENABLE, 1)? != [torque::DISABLED]
                || bytes(bus, id, reg::EEPROM_LOCK, 1)? != [servo::lock::LOCKED]
            {
                return Err(format!(
                    "ID {id}: calibration requires verified HD-1910, torque off and EEPROM locked"
                )
                .into());
            }
            check_environment(bus, id)?;
            let original = bytes(bus, id, reg::MIN_POSITION, servo::POSITION_LIMITS_BYTES)?;
            if original != [0; 4] {
                let before = count(word(bus, id, reg::PRESENT_POSITION)?);
                // HLS_2 uses 0/0 for multi-turn absolute position. Lock=1 selects volatile changes.
                // Remember the original before writing: a lost ACK can follow a successful write.
                self.changed.push((id, original));
                bus.write(id, reg::MIN_POSITION, &[0; 4])?;
                device_limits(bus, id, packaged_hold_settings(), true)?;
                let after = count(word(bus, id, reg::PRESENT_POSITION)?);
                if before.abs_diff(after) > u32::from(CALIBRATION_CAPTURE_COUNTS) {
                    return Err(format!("ID {id}: encoder changed while selecting multi-turn control ({before} to {after})").into());
                }
            }
        }
        Ok(())
    }

    pub(super) fn restore(&mut self, bus: &mut impl Bus) -> Result<()> {
        let mut errors = Vec::new();
        for (id, original) in self.changed.drain(..).rev() {
            let restore = (|| -> Result<()> {
                if bytes(bus, id, reg::TORQUE_ENABLE, 1)? != [torque::DISABLED]
                    || bytes(bus, id, reg::EEPROM_LOCK, 1)? != [servo::lock::LOCKED]
                {
                    return Err("torque off and EEPROM lock required to restore limits".into());
                }
                let write = bus.write(id, reg::MIN_POSITION, &original);
                if bytes(bus, id, reg::MIN_POSITION, servo::POSITION_LIMITS_BYTES)? != original {
                    return Err(format!("limit restoration not confirmed ({write:?})").into());
                }
                Ok(())
            })();
            if let Err(error) = restore {
                errors.push(format!("ID {id}: {error}"));
            }
        }
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors.join(", ").into())
        }
    }
}

pub(super) fn run_calibration(
    bus: &mut impl Bus,
    ids: &[u8],
    goals: &[u16],
    stop: impl Fn() -> bool,
    next_command: Option<&dyn Fn() -> Option<AxisCommand>>,
    mut emit: impl FnMut(Value) -> Result<()>,
) -> Result<()> {
    if next_command.is_none() {
        return Err("multi-turn calibration requires the supervised 14-axis workbench".into());
    }
    validate_recall(ids, goals, true)?;
    let mut limits = MultiturnLimits::default();
    let mut captured = false;
    let outcome = (|| {
        limits.select(bus, ids, &stop)?;
        run_in_mode(
            bus,
            ids,
            None,
            goals,
            &stop,
            next_command,
            |event| {
                if event["event"] == "captured" {
                    captured = true;
                }
                emit(event)
            },
            true,
        )
    })();
    let restored = limits.restore(bus);
    if let Err(error) = &outcome {
        // Early failures precede the inner hold's release event. Confirm the
        // hardware state independently before the UI reports a released robot.
        if !captured && ids.iter().all(|&id| {
            matches!(bytes(bus, id, reg::TORQUE_ENABLE, 1), Ok(v) if v == [torque::DISABLED])
        }) {
            emit(json!({"event":"released","ids":ids,"torque_off_confirmed":true,"hold_error":error.to_string()}))?;
        }
    }
    if let Err(error) = restored {
        emit(json!({"event":"calibration_restore_failed","error":error.to_string()}))?;
        return Err(error);
    }
    outcome
}

fn run_in_mode(
    bus: &mut impl Bus,
    ids: &[u8],
    duration: Option<Duration>,
    goals: &[u16],
    stop: impl Fn() -> bool,
    next_command: Option<&dyn Fn() -> Option<AxisCommand>>,
    mut emit: impl FnMut(Value) -> Result<()>,
    multiturn: bool,
) -> Result<()> {
    validate_ids(ids)?;
    validate_recall(ids, goals, multiturn)?;
    if duration.is_some_and(|d| d.is_zero() || d > Duration::from_secs(60)) {
        return Err("hold duration must be positive and at most 60 seconds".into());
    }
    let mut targets = capture_positions(bus, ids, &stop, packaged_hold_settings(), multiturn)?;
    let mut recall = Recall::new(&targets, goals)?;
    let mut goals = goals.to_vec();
    let live_recall_supported = multiturn && ids == RECALL_IDS && next_command.is_some();
    if !goals.is_empty() {
        for t in &targets {
            check_stop(&stop)?;
            if bytes(
                bus,
                t.id,
                reg::IDENTITY,
                servo::verified::IDENTITY.len() as u8,
            )? != servo::verified::IDENTITY
            {
                return Err(format!("ID {}: unverified servo firmware identity", t.id).into());
            }
        }
    }
    emit(
        json!({"event":"captured", "supports_axis_release":next_command.is_some(), "supports_axis_rehold":next_command.is_some(), "supports_live_recall":live_recall_supported, "hold_ms":duration.map(|d| d.as_millis()), "targets":targets.iter().map(|t| json!({"id":t.id,"position_raw":t.position})).collect::<Vec<_>>()}),
    )?;
    let mut armed = Vec::new();
    let outcome = (|| -> Result<()> {
        // A target write may have side effects even when its ACK is lost.
        // Include preloading in the release scope, before any write is attempted.
        for target in &targets {
            check_stop(&stop)?;
            near_target(bus, *target, target.capture_tolerance(4))?;
            check_stop(&stop)?;
            armed.push(target.id);
            let torque = preload(bus, *target)?;
            emit(
                json!({"event":"target_latched","id":target.id,"target_raw":target.position,"torque":torque}),
            )?;
        }
        for target in &targets {
            check_stop(&stop)?;
            enable_target(bus, *target, &stop)?;
            emit(json!({"event":"armed", "id":target.id,"target_raw":target.position}))?;
        }
        let start = Instant::now();
        let mut rounds = 0_u64;
        let mut last_progress = Instant::now();
        let mut fixed = goals.is_empty();
        let arrival_tolerance = if multiturn {
            u32::from(HOLD_TRACKING_COUNTS)
        } else {
            4
        };
        let follow_tolerance = if multiturn {
            CALIBRATION_FOLLOW_COUNTS
        } else {
            RECALL_FOLLOW_COUNTS
        };
        let expired = || duration.is_some_and(|d| start.elapsed() >= d);
        let mut free_ids = Vec::new();
        let mut settled = false;
        let mut live_arrival_pending = false;
        while !expired() {
            check_stop(&stop)?;
            if let Some(command) = next_command.and_then(|next| next()) {
                if !settled {
                    return Err("single-axis control requires a settled hold".into());
                }
                match command {
                    AxisCommand::Release(id) | AxisCommand::Free(id) => {
                        if !armed.contains(&id) {
                            return Err(format!("ID {id}: outside this hold").into());
                        }
                        release(bus, &[id])?;
                        if !free_ids.contains(&id) {
                            free_ids.push(id);
                        }
                        emit(json!({"event":"axis_released","id":id,"torque_off_confirmed":true}))?;
                        if matches!(command, AxisCommand::Release(_))
                            && free_ids.len() == armed.len()
                        {
                            break;
                        }
                    }
                    AxisCommand::Recall(pose) => {
                        if !live_recall_supported {
                            return Err(
                                "live recall requires the full supervised calibration hold".into(),
                            );
                        }
                        recall = prepare_live_recall(bus, &mut targets, &free_ids, pose, &stop)?;
                        goals = pose.positions.to_vec();
                        fixed = false;
                        live_arrival_pending = true;
                        last_progress = Instant::now();
                        let rearmed: Vec<_> =
                            ids.iter().filter(|id| free_ids.contains(id)).collect();
                        emit(
                            json!({"event":"recall_started","positions_raw":goals,"rearmed_ids":rearmed}),
                        )?;
                        free_ids.clear();
                    }
                    AxisCommand::Rehold(id) => {
                        let free_index = free_ids
                            .iter()
                            .position(|&free| free == id)
                            .ok_or_else(|| format!("ID {id}: rehold requires a released axis"))?;
                        let target = targets.iter_mut().find(|t| t.id == id).unwrap();
                        let previous_goal = target.position;
                        match rehold(bus, target, &stop)? {
                            Rehold::Confirmed => {
                                if !goals.is_empty() && target.position != previous_goal {
                                    // The operator has taught a new pose. The saved-pose
                                    // arrival watchdog no longer describes these targets.
                                    goals.clear();
                                    recall = Recall::default();
                                    fixed = true;
                                }
                                free_ids.remove(free_index);
                                emit(
                                    json!({"event":"axis_reheld","id":id,"position_raw":target.position,"torque_on_confirmed":true}),
                                )?;
                            }
                            Rehold::Rejected(reason) => {
                                check_stop(&stop)?;
                                emit(
                                    json!({"event":"axis_rehold_rejected","id":id,"reason":reason}),
                                )?;
                            }
                        }
                    }
                }
            }
            let mut readings = Vec::new();
            let mut free_readings = Vec::new();
            let mut max_error = 0;
            for target in &targets {
                check_stop(&stop)?;
                // Stop a partial scan at the deadline instead of extending a
                // hold by another complete all-ID round on a slow transport.
                if expired() {
                    break;
                }
                if free_ids.contains(&target.id) {
                    let (raw, voltage, temperature) = free_reading(bus, target.id)?;
                    free_readings.push(json!({"id":target.id,"position_raw":raw,"position_signed":sign_magnitude(raw,position::SIGN_BIT),
                        "voltage_deci_v":voltage,"temperature_c":temperature,"fault":status::OK,"torque":torque::DISABLED}));
                    continue;
                }
                let (position, voltage, temperature) =
                    bus.hold_reading(*target, HOLD_TRACKING_COUNTS, fixed)?;
                max_error = max_error.max(count(position).abs_diff(count(target.position)));
                readings.push(json!({"id":target.id,"position_raw":position,"target_raw":target.position,"error_counts":count(position)-count(target.position),"voltage_deci_v":voltage,"temperature_c":temperature,"fault":status::OK,"torque":torque::ENABLED}));
            }
            if !readings.is_empty() || !free_readings.is_empty() {
                let complete = readings.len() + free_readings.len() == targets.len();
                let arrived = recall.progress == recall.distance && max_error <= arrival_tolerance;
                if multiturn && complete && arrived {
                    fixed = true;
                    if live_arrival_pending {
                        check_stop(&stop)?;
                        emit(json!({"event":"recall_arrived","positions_raw":goals}))?;
                        live_arrival_pending = false;
                    }
                }
                let holding = if multiturn {
                    fixed
                } else {
                    goals.is_empty() || arrived
                };
                settled = complete && holding;
                rounds += 1;
                emit(
                    json!({"event":if holding { "holding" } else { "returning" },"elapsed_ms":start.elapsed().as_millis(),"round":rounds,"round_complete":complete,"servos":readings,"free_servos":free_readings,"progress_counts":recall.progress,"distance_counts":recall.distance}),
                )?;
            }
            // Once calibration recall has arrived, use the ordinary fixed hold and
            // its per-axis tracking/fault checks. The travel watchdog is for transit.
            if !(goals.is_empty() || (multiturn && fixed)) {
                if recall.progress < recall.distance && max_error <= follow_tolerance {
                    recall.advance(bus, &mut targets, &goals, &stop)?;
                    last_progress = Instant::now();
                } else if recall.progress == recall.distance && max_error <= arrival_tolerance {
                    fixed = true;
                    last_progress = Instant::now();
                } else if last_progress.elapsed() >= Duration::from_secs(3) {
                    let phase = if recall.progress == recall.distance {
                        "at final targets"
                    } else {
                        "in transit"
                    };
                    return Err(format!("saved pose tracking did not settle {phase}: maximum error {max_error} counts, progress {}/{}", recall.progress, recall.distance).into());
                }
            }
            let interval = Duration::from_millis(100);
            thread::sleep(duration.map_or(interval, |d| {
                interval.min(d.saturating_sub(start.elapsed()))
            }));
        }
        Ok(())
    })();
    let reported_ids = if next_command.is_some() { ids } else { &armed };
    let cleanup = (|| -> Result<()> {
        if !armed.is_empty() {
            release(bus, &armed)?;
        }
        // Preload registers IDs in order before writing. A workbench release
        // report covers the whole session, including the untouched suffix.
        for &id in &reported_ids[armed.len()..] {
            if bytes(bus, id, reg::TORQUE_ENABLE, 1)? != [torque::DISABLED] {
                return Err(
                    format!("ID {id}: torque off not confirmed on an uncommanded axis").into(),
                );
            }
        }
        Ok(())
    })();
    let report = emit(
        json!({"event":"released","ids":reported_ids,"torque_off_confirmed":cleanup.is_ok(),"hold_error":outcome.as_ref().err().map(ToString::to_string),"release_error":cleanup.as_ref().err().map(ToString::to_string)}),
    );
    cleanup?;
    outcome?;
    report
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{cell::Cell, collections::BTreeMap};
    #[test]
    fn recall_interpolates_without_wrap_and_checks_all_endpoints() {
        let mut bus = Mock::new();
        let mut targets = [
            Target {
                id: 10,
                position: 1000,
                min: 900,
                max: 1300,
            },
            Target {
                id: 20,
                position: 1100,
                min: 980,
                max: 1150,
            },
        ];
        let goals = [1011, 1097];
        assert!(validate_recall(&RECALL_IDS, &[123; 13], false).is_err());
        assert!(validate_recall(&RECALL_IDS, &[4096; 14], false).is_err());
        assert!(Recall::new(&targets, &[1000, 1200]).is_err());
        let mut move_plan = Recall::new(&targets, &goals).unwrap();
        for (expected_a, expected_b) in [(1004, 1099), (1008, 1098), (1011, 1097)] {
            move_plan
                .advance(&mut bus, &mut targets, &goals, &|| false)
                .unwrap();
            assert_eq!(
                (targets[0].position, targets[1].position),
                (expected_a, expected_b)
            );
        }
        assert!(
            move_plan
                .advance(&mut bus, &mut targets, &goals, &|| true)
                .is_err()
        );
        assert_eq!(move_plan.progress, move_plan.distance);
    }

    #[test]
    fn guarded_recall_enforces_device_limits_and_1536_count_displacement() {
        let target = Target {
            id: 11,
            position: 1000,
            min: 0,
            max: position::MAX,
        };
        assert!(Recall::new(&[target], &[2536]).is_ok());
        assert!(Recall::new(&[target], &[2537]).is_err());
        assert!(Recall::new(&[target], &[wire_count(-20)]).is_err());
        let target = Target {
            position: 2537,
            ..target
        };
        assert!(Recall::new(&[target], &[1000]).is_err());
    }

    #[test]
    fn calibration_recall_covers_the_entire_single_turn_in_both_directions() {
        let mut bus = Mock::new();
        let mut targets = [
            Target {
                id: 10,
                position: 0,
                min: 0,
                max: 0,
            },
            Target {
                id: 20,
                position: position::MAX,
                min: 0,
                max: 0,
            },
        ];
        let goals = [position::MAX, 0];
        let mut recall = Recall::new(&targets, &goals).unwrap();
        for step in 1..=position::MAX.div_ceil(RECALL_STEP) {
            recall
                .advance(&mut bus, &mut targets, &goals, &|| false)
                .unwrap();
            let expected = (step * RECALL_STEP).min(position::MAX);
            assert_eq!(targets[0].position, expected);
            assert_eq!(targets[1].position, position::MAX - expected);
        }
        assert_eq!(recall.progress, recall.distance);
    }

    #[test]
    fn recall_holds_until_stopped_and_releases_on_interruption() {
        for stop_event in ["returning", "holding"] {
            let mut bus = Mock::new();
            let mut registers = bus.regs[&10];
            registers[0..servo::verified::IDENTITY.len()]
                .copy_from_slice(&servo::verified::IDENTITY);
            let mut goals = Vec::new();
            for id in RECALL_IDS {
                registers[5] = id;
                bus.regs.insert(id, registers);
                goals.push(1014); // starts at 1010, within the four-count arrival window
            }
            let stop = Cell::new(false);
            let mut events = Vec::new();
            let _ = run_to(
                &mut bus,
                &RECALL_IDS,
                None,
                &goals,
                || stop.get(),
                None,
                |e| {
                    if e["event"] == stop_event {
                        stop.set(true);
                    }
                    events.push(e);
                    Ok(())
                },
            );
            assert!(events.iter().any(|e| e["event"] == stop_event));
            assert_eq!(events.last().unwrap()["torque_off_confirmed"], true);
            assert!(bus.regs.values().all(|r| r[0x28] == 0));
        }
    }
    #[test]
    fn interrupted_supervised_preload_verifies_axes_it_never_commanded() {
        struct BusWithExternalTorque(Mock);
        impl Bus for BusWithExternalTorque {
            fn read(&mut self, id: u8, reg: u8, count: u8) -> Result<Vec<u8>> {
                self.0.read(id, reg, count)
            }
            fn write(&mut self, id: u8, reg: u8, data: &[u8]) -> Result<()> {
                if id == 10 && reg == reg::GOAL_POSITION {
                    // ID 20 changes independently after the initial torque-off scan.
                    self.0.regs.get_mut(&20).unwrap()[usize::from(reg::TORQUE_ENABLE)] =
                        torque::ENABLED;
                }
                self.0.write(id, reg, data)
            }
        }
        let mut bus = BusWithExternalTorque(Mock::new());
        let stop = Cell::new(false);
        let mut report = None;
        let result = run_to(
            &mut bus,
            &[10, 20],
            None,
            &[],
            || stop.get(),
            Some(&|| None),
            |event| {
                if event["event"] == "target_latched" {
                    stop.set(true);
                }
                if event["event"] == "released" {
                    report = Some(event);
                }
                Ok(())
            },
        );
        let report = report.unwrap();
        assert_eq!(report["torque_off_confirmed"], false);
        assert!(result.unwrap_err().to_string().contains("ID 20"));
        assert_eq!(
            bus.0.regs[&10][usize::from(reg::TORQUE_ENABLE)],
            torque::DISABLED
        );
        assert!(bus.0.writes.iter().all(|(id, _, _)| *id == 10));
    }

    #[test]
    fn stop_during_last_unpowered_read_prevents_the_first_goal_write() {
        let mut bus = Mock::new();
        let captured = std::rc::Rc::new(Cell::new(false));
        let stopped = std::rc::Rc::new(Cell::new(false));
        let (armed_for_test, stop_on_read) = (captured.clone(), stopped.clone());
        bus.observe_position = Some(Box::new(move |_, raw| {
            if armed_for_test.get() {
                stop_on_read.set(true);
            }
            raw
        }));
        let status = run(
            &mut bus,
            &[10],
            None,
            || stopped.get(),
            |e| {
                if e["event"] == "captured" {
                    captured.set(true);
                }
                Ok(())
            },
        );
        assert!(status.unwrap_err().is::<StopRequested>());
        assert!(bus.writes.is_empty(), "{:?}", bus.writes);
    }

    #[test]
    fn single_turn_recall_preserves_guard_until_a_new_hand_pose_is_latched() {
        for adjust in [false, true] {
            let mut bus = Mock::new();
            let mut axis = bus.regs[&10];
            axis[..servo::verified::IDENTITY.len()].copy_from_slice(&servo::verified::IDENTITY);
            for id in RECALL_IDS {
                axis[5] = id;
                bus.regs.insert(id, axis);
            }
            bus.follow_goals = true;
            bus.position_after_off = Some(1100);
            let drift = std::rc::Rc::new(Cell::new(false));
            let apply_drift = drift.clone();
            bus.observe_position = Some(Box::new(move |id, raw| {
                if id == 10 && apply_drift.get() {
                    raw - 9
                } else {
                    raw
                }
            }));
            let command = Cell::new(None);
            let done = Cell::new(false);
            let mut sample = None;
            let result = run_to(
                &mut bus,
                &RECALL_IDS,
                Some(Duration::from_secs(2)),
                &[1014; 14],
                || done.get(),
                Some(&|| command.take()),
                |e| {
                    match e["event"].as_str().unwrap() {
                        "axis_reheld" => drift.set(true),
                        "holding" | "returning" if drift.get() => {
                            sample = Some((
                                e["event"].clone(),
                                e["servos"][0]["target_raw"].clone(),
                                e["servos"][0]["error_counts"].clone(),
                            ));
                            done.set(true);
                        }
                        "holding" if !adjust => drift.set(true),
                        "holding" if e["free_servos"].as_array().unwrap().is_empty() => {
                            command.set(Some(AxisCommand::Release(10)));
                        }
                        "holding" => command.set(Some(AxisCommand::Rehold(10))),
                        _ => {}
                    }
                    Ok(())
                },
            );
            assert!(result.unwrap_err().is::<StopRequested>());
            let (phase, goal) = if adjust {
                ("holding", 1100)
            } else {
                ("returning", 1014)
            };
            assert_eq!(sample, Some((json!(phase), json!(goal), json!(-9))));
        }
    }

    struct Mock {
        regs: BTreeMap<u8, [u8; 128]>,
        writes: Vec<(u8, u8, Vec<u8>)>,
        fail_on: Option<u8>,
        lose_preload_ack: bool,
        auto_enable_on_target: bool,
        follow_goals: bool,
        fault_after_on: bool,
        fail_off: Option<u8>,
        transient_off_failures: BTreeMap<u8, usize>,
        lose_off_ack: bool,
        position_after_on: Option<u16>,
        position_after_off: Option<u16>,
        capture_samples: std::collections::VecDeque<u16>,
        free_positions: std::collections::VecDeque<u16>,
        stop_on_rehold_goal: Option<std::rc::Rc<Cell<bool>>>,
        observe_position: Option<Box<dyn FnMut(u8, u16) -> u16>>,
        slow_monitor: bool,
        armed_position_reads: Vec<u8>,
    }
    impl Mock {
        fn new() -> Self {
            let mut regs = BTreeMap::new();
            for id in [10, 20] {
                let mut r = [0; 128];
                r[5] = id;
                r[0x21] = 4;
                r[0x0b] = 255;
                r[0x0c] = 15;
                r[0x3e] = 83;
                r[0x3f] = 30;
                r[0x38..0x3a].copy_from_slice(&(1000 + u16::from(id)).to_le_bytes());
                regs.insert(id, r);
            }
            Self {
                regs,
                writes: Vec::new(),
                fail_on: None,
                lose_preload_ack: false,
                auto_enable_on_target: false,
                follow_goals: false,
                fault_after_on: false,
                fail_off: None,
                transient_off_failures: BTreeMap::new(),
                lose_off_ack: false,
                position_after_on: None,
                position_after_off: None,
                capture_samples: Default::default(),
                free_positions: Default::default(),
                stop_on_rehold_goal: None,
                observe_position: None,
                slow_monitor: false,
                armed_position_reads: Vec::new(),
            }
        }
    }
    impl Bus for Mock {
        fn read(&mut self, id: u8, reg: u8, count: u8) -> Result<Vec<u8>> {
            if reg == reg::PRESENT_POSITION && self.regs[&id][0x28] == 0 {
                if let Some(position) = self.capture_samples.pop_front() {
                    self.regs.get_mut(&id).unwrap()[0x38..0x3a]
                        .copy_from_slice(&position.to_le_bytes());
                }
            }
            if reg == feedback::START && count == feedback::BYTES && self.regs[&id][0x28] == 0 {
                if let Some(position) = self.free_positions.pop_front() {
                    self.regs.get_mut(&id).unwrap()[0x38..0x3a]
                        .copy_from_slice(&position.to_le_bytes());
                }
            }
            if reg == 0x38 && self.regs[&id][0x28] == 1 {
                let is_monitor = self.armed_position_reads.contains(&id);
                self.armed_position_reads.push(id);
                if self.slow_monitor && is_monitor {
                    thread::sleep(Duration::from_millis(50));
                }
            }
            if reg == reg::PRESENT_POSITION && count == servo::WORD_BYTES {
                if let Some(observe) = &mut self.observe_position {
                    let at = usize::from(reg);
                    let value = u16::from_le_bytes([self.regs[&id][at], self.regs[&id][at + 1]]);
                    return Ok(observe(id, value).to_le_bytes().to_vec());
                }
            }
            Ok(self.regs[&id][usize::from(reg)..usize::from(reg) + usize::from(count)].to_vec())
        }
        fn write(&mut self, id: u8, reg: u8, data: &[u8]) -> Result<()> {
            if reg == reg::GOAL_POSITION
                && self.writes.iter().any(|(i, r, v)| {
                    *i == id && *r == reg::TORQUE_ENABLE && v == &[torque::DISABLED]
                })
            {
                if let Some(stop) = &self.stop_on_rehold_goal {
                    stop.set(true);
                }
            }
            self.writes.push((id, reg, data.to_vec()));
            if reg == 0x28 && data == [0] {
                let remaining = self.transient_off_failures.entry(id).or_default();
                if self.fail_off == Some(id) || *remaining > 0 {
                    *remaining = remaining.saturating_sub(1);
                    return Err("off failed".into());
                }
            }
            self.regs.get_mut(&id).unwrap()[usize::from(reg)..usize::from(reg) + data.len()]
                .copy_from_slice(data);
            if reg == reg::GOAL_POSITION && self.follow_goals {
                self.regs.get_mut(&id).unwrap()[0x38..0x3a].copy_from_slice(data);
            }
            if reg == 0x2a && self.auto_enable_on_target {
                self.regs.get_mut(&id).unwrap()[0x28] = 1;
            }
            if reg == 0x2a && self.lose_preload_ack {
                return Err("target applied but ACK lost".into());
            }
            if reg == 0x28 && data == [0] {
                if let Some(position) = self.position_after_off {
                    self.regs.get_mut(&id).unwrap()[0x38..0x3a]
                        .copy_from_slice(&position.to_le_bytes());
                }
            }
            if reg == 0x28 && data == [0] && self.lose_off_ack {
                return Err("off applied but ACK lost".into());
            }
            if reg == 0x28 && data == [1] {
                if let Some(position) = self.position_after_on {
                    self.regs.get_mut(&id).unwrap()[0x38..0x3a]
                        .copy_from_slice(&position.to_le_bytes());
                }
                if self.fault_after_on {
                    self.regs.get_mut(&id).unwrap()[0x41] = 1;
                }
                if self.fail_on == Some(id) {
                    return Err("torque on applied but ACK lost".into());
                }
            }
            Ok(())
        }
    }

    #[test]
    fn selective_release_samples_moving_free_axis_and_finishes_on_last_release() {
        let mut bus = Mock::new();
        bus.position_after_off = Some(0x8002);
        bus.auto_enable_on_target = true;
        let next = Cell::new(None);
        let mut releases = Vec::new();
        let mut rounds = 0;
        let mut final_event = None;
        run_to(
            &mut bus,
            &[10, 20],
            None,
            &[],
            || false,
            Some(&|| next.take()),
            |e| {
                match e["event"].as_str().unwrap() {
                    "captured" => assert_eq!(e["supports_axis_release"], true),
                    "holding" => {
                        assert_eq!(e["round_complete"], true);
                        rounds += 1;
                        let held = e["servos"].as_array().unwrap();
                        let free = e["free_servos"].as_array().unwrap();
                        if rounds == 1 {
                            assert_eq!(held.len(), 2);
                            assert!(free.is_empty());
                        } else {
                            assert_eq!(held.len(), 1);
                            assert_eq!(
                                (held[0]["id"].as_u64(), held[0]["torque"].as_u64()),
                                (Some(20), Some(1))
                            );
                            assert_eq!(free.len(), 1);
                            let f = &free[0];
                            assert_eq!(f["id"], 10);
                            assert_eq!(f["position_raw"], 0x8002);
                            assert_eq!(f["position_signed"], -2);
                            assert_eq!(f["torque"], 0);
                            assert_eq!(f["fault"], 0);
                        }
                        // Repeat the same request once before releasing the remaining axis.
                        next.set(Some(AxisCommand::Release(if rounds <= 2 {
                            10
                        } else {
                            20
                        })));
                    }
                    "axis_released" => {
                        assert_eq!(e["torque_off_confirmed"], true);
                        releases.push(e["id"].as_u64().unwrap());
                    }
                    "released" => final_event = Some(e),
                    _ => {}
                }
                Ok(())
            },
        )
        .unwrap();
        assert_eq!(releases, [10, 10, 20]);
        assert_eq!(rounds, 3);
        let report = final_event.unwrap();
        assert_eq!(report["torque_off_confirmed"], true);
        assert_eq!(report["ids"], json!([10, 20]));
        let first_off = bus
            .writes
            .iter()
            .position(|(_, r, v)| *r == reg::TORQUE_ENABLE && v == &[0])
            .unwrap();
        assert!(
            bus.writes[first_off..]
                .iter()
                .all(|(_, r, v)| *r == reg::TORQUE_ENABLE && v == &[0])
        );
    }

    #[test]
    fn confirming_reholds_only_current_axis_then_allows_another_adjustment() {
        use AxisCommand::{Free, Rehold, Release};
        let mut bus = Mock::new();
        bus.position_after_off = Some(1600);
        bus.auto_enable_on_target = true;
        let next = Cell::new(None);
        let mut rounds = 0;
        let mut confirmed = Vec::new();
        let commands = [
            Release(10),
            Rehold(10),
            Release(10),
            Free(20),
            Rehold(20),
            Release(20),
        ];
        run_to(
            &mut bus,
            &[10, 20],
            Some(Duration::from_secs(3)),
            &[],
            || false,
            Some(&|| next.take()),
            |e| {
                match e["event"].as_str().unwrap() {
                    "captured" => assert_eq!(e["supports_axis_rehold"], true),
                    "holding" => {
                        let held: Vec<_> = e["servos"]
                            .as_array()
                            .unwrap()
                            .iter()
                            .map(|row| {
                                (
                                    row["id"].as_u64().unwrap(),
                                    row["target_raw"].as_u64().unwrap(),
                                )
                            })
                            .collect();
                        let expected = match rounds {
                            0 => vec![(10, 1010), (20, 1020)],
                            1 | 3 => vec![(20, 1020)],
                            2 => vec![(10, 1600), (20, 1020)],
                            4 => vec![],
                            5 => vec![(20, 1600)],
                            _ => panic!("unexpected extra hold round"),
                        };
                        assert_eq!(held, expected);
                        assert_eq!(held.len() + e["free_servos"].as_array().unwrap().len(), 2);
                        assert_eq!(e["round_complete"], true);
                        next.set(Some(commands[rounds]));
                        rounds += 1;
                    }
                    "axis_reheld" => {
                        assert_eq!(e["torque_on_confirmed"], true);
                        assert_eq!(e["position_raw"], 1600);
                        confirmed.push(e["id"].as_u64().unwrap());
                    }
                    "released" => assert_eq!(e["torque_off_confirmed"], true),
                    _ => {}
                }
                Ok(())
            },
        )
        .unwrap();
        assert_eq!(confirmed, [10, 20]);
        assert_eq!(rounds, 6);
        let since_off = bus
            .writes
            .iter()
            .position(|(_, r, v)| *r == reg::TORQUE_ENABLE && v == &[0])
            .unwrap();
        let post: Vec<_> = bus.writes[since_off..]
            .iter()
            .map(|(i, r, v)| (*i, *r, v.as_slice()))
            .collect();
        let goal = 1600u16.to_le_bytes();
        assert_eq!(
            &post[..8],
            &[
                (10, reg::TORQUE_ENABLE, &[0][..]),
                (10, reg::GOAL_POSITION, &goal),
                (10, reg::TORQUE_ENABLE, &[1]),
                (10, reg::TORQUE_ENABLE, &[0]),
                (20, reg::TORQUE_ENABLE, &[0]),
                (20, reg::GOAL_POSITION, &goal),
                (20, reg::TORQUE_ENABLE, &[1]),
                (20, reg::TORQUE_ENABLE, &[0]),
            ]
        );
        assert!(bus.regs.values().all(|r| r[0x28] == 0));
    }

    #[test]
    fn rehold_rejects_motion_and_unsigned_or_signed_out_of_window_without_writes() {
        for (samples, device_min, device_max) in [
            (vec![0x8002], 0, 4095),
            (vec![4096], 0, 4095),
            (vec![105, 99], 100, 1900),
            (vec![2500], 100, 1900),
            (vec![1000, 1005], 0, 4095),
            (vec![4095, 0], 0, 4095),
        ] {
            let mut bus = Mock::new();
            bus.free_positions = samples.into();
            let regs = bus.regs.get_mut(&10).unwrap();
            regs[0x09..0x0b].copy_from_slice(&u16::to_le_bytes(device_min));
            regs[0x0b..0x0d].copy_from_slice(&u16::to_le_bytes(device_max));
            let mut target = Target {
                id: 10,
                position: 1234,
                min: 0,
                max: 4095,
            };
            assert!(matches!(
                rehold(&mut bus, &mut target, &|| false).unwrap(),
                super::Rehold::Rejected(_)
            ));
            assert_eq!(target.position, 1234);
            assert!(bus.writes.is_empty());
        }
        for (first, current) in [(1, 0), (4091, 4095), (1700, 1703)] {
            let mut bus = Mock::new();
            bus.free_positions = [first, current].into();
            let mut target = Target {
                id: 10,
                position: 1234,
                min: 0,
                max: 4095,
            };
            assert!(matches!(
                rehold(&mut bus, &mut target, &|| false).unwrap(),
                super::Rehold::Confirmed
            ));
            assert_eq!(target.position, current);
            assert_eq!(
                bus.writes[0],
                (10, reg::GOAL_POSITION, current.to_le_bytes().to_vec())
            );
        }
    }

    #[test]
    fn stop_after_auto_enabling_rehold_preload_releases_every_axis_without_success_ack() {
        let stop = std::rc::Rc::new(Cell::new(false));
        let mut bus = Mock::new();
        bus.stop_on_rehold_goal = Some(stop.clone());
        bus.auto_enable_on_target = true;
        bus.position_after_off = Some(1800);
        let next = Cell::new(None);
        let mut report = None;
        let result = run_to(
            &mut bus,
            &[10, 20],
            Some(Duration::from_secs(2)),
            &[],
            || stop.get(),
            Some(&|| next.take()),
            |e| {
                match e["event"].as_str().unwrap() {
                    "holding" => {
                        next.set(Some(if e["free_servos"].as_array().unwrap().is_empty() {
                            AxisCommand::Release(10)
                        } else {
                            AxisCommand::Rehold(10)
                        }))
                    }
                    "axis_reheld" => panic!("ack after interruption"),
                    "released" => report = Some(e),
                    _ => {}
                }
                Ok(())
            },
        );
        assert!(result.unwrap_err().is::<StopRequested>());
        assert_eq!(report.unwrap()["torque_off_confirmed"], true);
        let last_goal = bus
            .writes
            .iter()
            .rposition(|(_, r, _)| *r == reg::GOAL_POSITION)
            .unwrap();
        assert_eq!(
            bus.writes[last_goal],
            (10, reg::GOAL_POSITION, 1800u16.to_le_bytes().to_vec())
        );
        assert!(
            bus.writes[last_goal + 1..]
                .iter()
                .all(|(_, r, v)| *r == reg::TORQUE_ENABLE && v == &[0])
        );
        assert!(bus.regs.values().all(|r| r[0x28] == 0));
    }

    #[test]
    fn selective_release_failure_still_releases_other_axes_without_acknowledging() {
        let mut bus = Mock::new();
        bus.fail_off = Some(10);
        let next = Cell::new(None);
        let mut report = None;
        assert!(
            run_to(
                &mut bus,
                &[10, 20],
                None,
                &[],
                || false,
                Some(&|| next.take()),
                |e| {
                    match e["event"].as_str().unwrap() {
                        "holding" => next.set(Some(AxisCommand::Release(10))),
                        "axis_released" => panic!("unconfirmed release acknowledged"),
                        "released" => report = Some(e),
                        _ => {}
                    }
                    Ok(())
                }
            )
            .is_err()
        );
        assert_eq!(bus.regs[&20][0x28], 0);
        assert_eq!(report.unwrap()["torque_off_confirmed"], false);
    }

    #[test]
    fn passive_samples_reject_unexpected_power_and_faults() {
        let mut bus = Mock::new();
        bus.regs.get_mut(&10).unwrap()[0x28] = 1;
        assert!(
            free_reading(&mut bus, 10)
                .unwrap_err()
                .to_string()
                .contains("unexpectedly powered")
        );
        bus.regs.get_mut(&10).unwrap()[0x28] = 0;
        bus.regs.get_mut(&10).unwrap()[0x41] = 2;
        assert!(
            free_reading(&mut bus, 10)
                .unwrap_err()
                .to_string()
                .contains("fault 0x02")
        );
    }

    #[test]
    fn target_auto_enable_is_observed_and_released_even_on_lost_ack() {
        for lose_ack in [false, true] {
            let mut bus = Mock::new();
            bus.auto_enable_on_target = true;
            bus.lose_preload_ack = lose_ack;
            let mut latched = Vec::new();
            let result = run(
                &mut bus,
                &[10, 20],
                Some(Duration::from_millis(20)),
                || false,
                |v| {
                    if v["event"] == "target_latched" {
                        latched.push(v);
                    }
                    Ok(())
                },
            );
            if lose_ack {
                assert!(result.unwrap_err().to_string().contains("ACK lost"));
                assert!(
                    !bus.writes
                        .iter()
                        .any(|(_, reg, data)| *reg == 0x28 && data == &[1])
                );
            } else {
                result.unwrap();
                assert_eq!(latched.len(), 2);
                assert!(latched.iter().all(|v| v["torque"] == 1));
            }
            assert_eq!(bus.regs[&10][0x28], 0);
            assert_eq!(bus.regs[&20][0x28], 0);
            assert!(
                bus.writes
                    .iter()
                    .any(|(id, reg, data)| *id == 10 && *reg == 0x28 && data == &[0])
            );
        }
    }

    #[test]
    fn output_failure_after_auto_enabled_target_releases_it() {
        let mut bus = Mock::new();
        bus.auto_enable_on_target = true;
        let result = run(
            &mut bus,
            &[10, 20],
            Some(Duration::from_millis(20)),
            || false,
            |v| {
                if v["event"] == "target_latched" {
                    return Err("output failed".into());
                }
                Ok(())
            },
        );
        assert!(result.unwrap_err().to_string().contains("output failed"));
        assert_eq!(bus.regs[&10][0x28], 0);
        assert_eq!(bus.regs[&20][0x28], 0);
    }

    #[test]
    fn release_revisits_failed_ids_after_other_ids_and_confirms_recovery() {
        let mut bus = Mock::new();
        for id in [10, 20] {
            bus.regs.get_mut(&id).unwrap()[0x28] = 1;
        }
        bus.transient_off_failures.insert(20, 2);
        release(&mut bus, &[10, 20]).unwrap();
        assert_eq!(
            bus.writes,
            vec![
                (20, 0x28, vec![0]),
                (10, 0x28, vec![0]),
                (20, 0x28, vec![0]),
                (20, 0x28, vec![0])
            ]
        );
        assert_eq!(bus.regs[&20][0x28], 0);
        assert_eq!(bus.regs[&10][0x28], 0);
    }
    #[test]
    fn release_accepts_off_readback_after_lost_write_ack() {
        let mut bus = Mock::new();
        bus.lose_off_ack = true;
        bus.regs.get_mut(&10).unwrap()[0x28] = 1;
        release(&mut bus, &[10]).unwrap();
        assert_eq!(bus.regs[&10][0x28], 0);
        assert_eq!(bus.writes.len(), 1);
    }
    #[test]
    fn permanent_release_failure_is_bounded_and_names_remaining_ids() {
        let mut bus = Mock::new();
        bus.fail_off = Some(20);
        for id in [10, 20] {
            bus.regs.get_mut(&id).unwrap()[0x28] = 1;
        }
        let error = release(&mut bus, &[10, 20]).unwrap_err().to_string();
        assert!(error.contains("IDs [20] after 3 rounds"));
        assert!(error.contains("torque readback [1]"));
        assert_eq!(bus.writes.len(), 4);
        assert_eq!(bus.regs[&10][0x28], 0);
        assert_eq!(bus.regs[&20][0x28], 1);
    }
    #[test]
    fn runtime_block_retains_all_checks_and_little_endian_position() {
        let target = Target {
            id: 10,
            position: 1010,
            min: 0,
            max: 4095,
        };
        let mut bus = Mock::new();
        bus.regs.get_mut(&10).unwrap()[40] = 1;
        assert_eq!(
            runtime_feedback(&mut bus, target, 32).unwrap().position,
            1010
        );
        for (reg, val) in [(40, 0), (65, 2), (62, 86), (63, 61)] {
            let old = bus.regs[&10][reg];
            bus.regs.get_mut(&10).unwrap()[reg] = val;
            assert!(runtime_feedback(&mut bus, target, 32).is_err());
            bus.regs.get_mut(&10).unwrap()[reg] = old;
        }
        for position in [1043u16, 4096, 0x8002] {
            bus.regs.get_mut(&10).unwrap()[56..58].copy_from_slice(&position.to_le_bytes());
            assert!(runtime_feedback(&mut bus, target, 32).is_err());
        }
        assert!(bus.writes.is_empty());
    }
    #[test]
    fn runtime_load_and_current_decode_signed_magnitude_without_losing_guards() {
        let target = Target {
            id: 10,
            position: 1010,
            min: 0,
            max: 4095,
        };
        let mut bus = Mock::new();
        let r = bus.regs.get_mut(&10).unwrap();
        r[40] = 1;
        r[60..62].copy_from_slice(&(0x400u16 | 123).to_le_bytes());
        r[69..71].copy_from_slice(&(0x8000u16 | 42).to_le_bytes());
        r[50] = 32;
        r[51] = 40;
        r[44..46].copy_from_slice(&500u16.to_le_bytes());
        r[48..50].copy_from_slice(&1000u16.to_le_bytes());
        let f = runtime_feedback(&mut bus, target, 32).unwrap();
        assert_eq!((f.load_deci_percent, f.phase_current_raw), (-123, -42));
        assert_eq!(
            (
                f.runtime_kp,
                f.runtime_kd,
                f.current_limit_raw,
                f.torque_limit_raw
            ),
            (32, 40, 500, 1000)
        );
        for (raw, bit, expected) in [
            (0u16, 10, 0),
            (0x400, 10, 0),
            (1000, 10, 1000),
            (32767, 15, 32767),
            (0xffff, 15, -32767),
        ] {
            assert_eq!(sign_magnitude(raw, bit), expected);
        }
    }
    #[test]
    fn voltage_telemetry_allowance_is_one_decivolt_and_faults_still_fail() {
        let mut bus = Mock::new();
        bus.regs.get_mut(&10).unwrap()[0x3e] = 85;
        assert!(check_environment(&mut bus, 10).is_ok());
        for (v, t, f) in [(86, 30, 0), (39, 30, 0), (84, 61, 0), (84, 30, 2)] {
            let r = bus.regs.get_mut(&10).unwrap();
            r[0x3e] = v;
            r[0x3f] = t;
            r[0x41] = f;
            assert!(check_environment(&mut bus, 10).is_err());
        }
        assert!(bus.writes.is_empty());
    }
    fn live_recall_fixture() -> (Mock, SavedPose) {
        let mut bus = Mock::new();
        let base = bus.regs[&10];
        let pose = SavedPose {
            positions: [20; 14],
            offsets: std::array::from_fn(|i| 0x100 + i as u16),
        };
        for (id, offset) in RECALL_IDS.into_iter().zip(pose.offsets) {
            let mut registers = base;
            registers[..servo::verified::IDENTITY.len()]
                .copy_from_slice(&servo::verified::IDENTITY);
            registers[5] = id;
            registers[9..13].fill(0);
            registers[0x1f..0x21].copy_from_slice(&offset.to_le_bytes());
            registers[0x37] = servo::lock::LOCKED;
            registers[0x38..0x3a].copy_from_slice(&20u16.to_le_bytes());
            bus.regs.insert(id, registers);
        }
        bus.regs.insert(34, base);
        bus.follow_goals = true;
        bus.auto_enable_on_target = true;
        (bus, pose)
    }

    #[test]
    fn live_recall_rearms_at_present_position_and_acknowledges_arrival_before_holding() {
        for moved in [false, true] {
            let (mut bus, mut pose) = live_recall_fixture();
            if moved {
                bus.position_after_off = Some(wire_count(-5));
                pose.positions[0] = 28;
                pose.positions[1] = 7;
            }
            let next = Cell::new(None);
            let stop = Cell::new(false);
            let mut stage = 0;
            let mut progress = Vec::new();
            let result = run_in_mode(
                &mut bus,
                &RECALL_IDS,
                Some(Duration::from_secs(3)),
                &[],
                || stop.get(),
                Some(&|| next.take()),
                |e| {
                    match e["event"].as_str().unwrap() {
                        "captured" => assert_eq!(e["supports_live_recall"], true),
                        "holding" if stage == 0 => {
                            next.set(Some(AxisCommand::Release(11)));
                            stage = 1;
                        }
                        "holding" if stage == 1 => {
                            assert_eq!(e["free_servos"][0]["id"], 11);
                            next.set(Some(AxisCommand::Recall(pose)));
                            stage = 2;
                        }
                        "recall_started" => {
                            assert_eq!(stage, 2);
                            assert_eq!(e["rearmed_ids"], json!([11]));
                            assert_eq!(e["positions_raw"], json!(pose.positions));
                            stage = 3;
                        }
                        "returning" => {
                            assert_eq!(stage, 3);
                            assert_eq!(e["free_servos"], json!([]));
                            progress.push(e["progress_counts"].as_u64().unwrap());
                        }
                        "recall_arrived" => {
                            assert_eq!(stage, 3);
                            assert_eq!(e["positions_raw"], json!(pose.positions));
                            stage = 4;
                        }
                        "holding" => {
                            assert_eq!(stage, 4);
                            assert_eq!(e["round_complete"], true);
                            for (row, goal) in
                                e["servos"].as_array().unwrap().iter().zip(pose.positions)
                            {
                                assert_eq!(row["target_raw"], goal);
                                assert_eq!(row["torque"], 1);
                            }
                            stage = 5;
                            stop.set(true);
                        }
                        "released" => assert_eq!(e["torque_off_confirmed"], true),
                        _ => {}
                    }
                    Ok(())
                },
                true,
            );
            assert!(result.unwrap_err().is::<StopRequested>());
            assert_eq!(stage, 5);
            assert_eq!(progress, if moved { vec![0, 4, 8] } else { vec![] });
            let release = bus
                .writes
                .iter()
                .position(|(id, r, v)| *id == 11 && *r == reg::TORQUE_ENABLE && v == &[0])
                .unwrap();
            let writes = &bus.writes[release + 1..];
            let rearmed: Vec<_> = writes
                .iter()
                .filter(|(_, r, v)| *r == reg::TORQUE_ENABLE && v == &[1])
                .map(|w| w.0)
                .collect();
            assert_eq!(rearmed, [11]);
            let goals: Vec<_> = writes
                .iter()
                .filter(|(id, r, _)| *id == 11 && *r == reg::GOAL_POSITION)
                .map(|(_, _, v)| count(u16::from_le_bytes([v[0], v[1]])))
                .collect();
            assert_eq!(goals, if moved { vec![-5, -1, 3, 7] } else { vec![20] });
            assert!(bus.regs.values().all(|r| r[0x28] == 0));
        }
    }

    #[test]
    fn live_recall_preflight_checks_every_saved_offset_before_first_goal() {
        let (mut bus, mut pose) = live_recall_fixture();
        let targets: Vec<_> = RECALL_IDS
            .iter()
            .map(|&id| {
                let regs = bus.regs.get_mut(&id).unwrap();
                regs[0x28] = u8::from(id != 11);
                regs[0x2a..0x2c].copy_from_slice(&20u16.to_le_bytes());
                Target {
                    id,
                    position: 20,
                    min: 0,
                    max: 0,
                }
            })
            .collect();
        pose.offsets[13] ^= 1;
        let err = prepare_live_recall(&mut bus, &mut targets.clone(), &[11], pose, &|| false)
            .err()
            .unwrap();
        assert!(err.to_string().contains("ID 24"));
        assert!(bus.writes.is_empty());
    }

    #[test]
    fn live_recall_stop_after_auto_enabled_preload_releases_all_and_never_acks_start() {
        let (mut bus, pose) = live_recall_fixture();
        let stop = std::rc::Rc::new(Cell::new(false));
        bus.stop_on_rehold_goal = Some(stop.clone());
        let next = Cell::new(None);
        let mut released = false;
        let result = run_in_mode(
            &mut bus,
            &RECALL_IDS,
            Some(Duration::from_secs(3)),
            &[],
            || stop.get(),
            Some(&|| next.take()),
            |e| {
                match e["event"].as_str().unwrap() {
                    "holding" => {
                        next.set(Some(if e["free_servos"].as_array().unwrap().is_empty() {
                            AxisCommand::Release(11)
                        } else {
                            AxisCommand::Recall(pose)
                        }))
                    }
                    "recall_started" | "recall_arrived" => panic!("ack emitted after stop"),
                    "released" => released = e["torque_off_confirmed"] == true,
                    _ => {}
                }
                Ok(())
            },
            true,
        );
        assert!(result.unwrap_err().is::<StopRequested>());
        assert!(released && bus.regs.values().all(|r| r[0x28] == 0));
    }

    #[test]
    fn calibration_recall_holds_final_goal_with_measured_pd_residual() {
        let mut bus = Mock::new();
        let mut registers = bus.regs[&10];
        registers[..servo::verified::IDENTITY.len()].copy_from_slice(&servo::verified::IDENTITY);
        registers[9..13].fill(0);
        let mut goals = Vec::new();
        for id in RECALL_IDS {
            registers[5] = id;
            let goal: u16 = if id == 30 { 1858 } else { 1400 };
            let actual = if id == 30 { goal - 9 } else { goal };
            registers[0x38..0x3a].copy_from_slice(&actual.to_le_bytes());
            bus.regs.insert(id, registers);
            goals.push(goal);
        }
        let rounds = Cell::new(0);
        let result = run_in_mode(
            &mut bus,
            &RECALL_IDS,
            Some(Duration::from_secs(2)),
            &goals,
            || rounds.get() == 3,
            None,
            |event| {
                if event["event"] == "holding" {
                    let axis = &event["servos"][5];
                    assert_eq!(axis["id"], 30);
                    assert_eq!(axis["target_raw"], 1858);
                    assert_eq!(axis["position_raw"], 1849);
                    assert_eq!(axis["torque"], 1);
                    rounds.set(rounds.get() + 1);
                }
                Ok(())
            },
            true,
        );
        assert_eq!(rounds.get(), 3);
        assert!(result.unwrap_err().is::<StopRequested>());
        assert_eq!(bus.regs[&30][0x28], torque::DISABLED);
    }

    // Model a position-PD residual that develops after preload, at the next monitor scan.
    struct LoadedJointBus {
        bus: Mock,
        residual: i32,
    }
    impl Bus for LoadedJointBus {
        fn read(&mut self, id: u8, register: u8, count: u8) -> Result<Vec<u8>> {
            self.bus.read(id, register, count)
        }
        fn write(&mut self, id: u8, register: u8, bytes: &[u8]) -> Result<()> {
            self.bus.write(id, register, bytes)
        }
        fn hold_reading(
            &mut self,
            target: Target,
            tolerance: u16,
            fixed: bool,
        ) -> Result<(u16, u8, u8)> {
            if target.id == 30 {
                let measured = wire_count(count(target.position) + self.residual);
                self.bus.regs.get_mut(&30).unwrap()[0x38..0x3a]
                    .copy_from_slice(&measured.to_le_bytes());
            }
            self.bus.hold_reading(target, tolerance, fixed)
        }
    }

    #[test]
    fn calibration_recalls_continue_with_loaded_joint_residual() {
        let (bus, pose) = live_recall_fixture();
        let mut bus = LoadedJointBus { bus, residual: 17 };
        let first = [wire_count(-12); 14];
        let second = SavedPose {
            positions: [60; 14],
            ..pose
        };
        let next = Cell::new(None);
        let stop = Cell::new(false);
        let mut arrivals = 0;
        let mut holds = 0;
        let result = run_in_mode(
            &mut bus,
            &RECALL_IDS,
            Some(Duration::from_secs(6)),
            &first,
            || stop.get(),
            Some(&|| next.take()),
            |event| {
                match event["event"].as_str().unwrap() {
                    "returning" => {
                        assert!(
                            event["servos"]
                                .as_array()
                                .unwrap()
                                .iter()
                                .all(|row| row["error_counts"].as_i64().unwrap().abs()
                                    <= i64::from(HOLD_TRACKING_COUNTS))
                        );
                    }
                    "recall_started" => assert_eq!(event["rearmed_ids"], json!([])),
                    "recall_arrived" => arrivals += 1,
                    "holding" => {
                        let row = &event["servos"][5];
                        assert_eq!(row["id"], 30);
                        assert_eq!(row["error_counts"], 17);
                        holds += 1;
                        if holds == 1 {
                            assert_eq!(row["target_raw"], first[5]);
                            next.set(Some(AxisCommand::Recall(second)));
                        } else {
                            assert_eq!(row["target_raw"], second.positions[5]);
                            stop.set(true);
                        }
                    }
                    _ => {}
                }
                Ok(())
            },
            true,
        );
        let error = result.unwrap_err();
        assert!(error.is::<StopRequested>(), "{error}");
        assert_eq!((holds, arrivals), (2, 1));
        for id in RECALL_IDS {
            let torque_writes: Vec<_> = bus
                .bus
                .writes
                .iter()
                .filter(|(sid, reg, _)| *sid == id && *reg == reg::TORQUE_ENABLE)
                .map(|(_, _, v)| v.clone())
                .collect();
            assert_eq!(torque_writes, [vec![1], vec![0]]);
        }
    }

    #[test]
    fn calibration_recall_still_releases_above_tracking_guard() {
        let (bus, _) = live_recall_fixture();
        let mut bus = LoadedJointBus { bus, residual: 33 };
        let result = run_in_mode(
            &mut bus,
            &RECALL_IDS,
            Some(Duration::from_secs(1)),
            &[32; 14],
            || false,
            Some(&|| None),
            |_| Ok(()),
            true,
        );
        let error = result.unwrap_err().to_string();
        assert!(
            error.contains("ID 30") && error.contains("33") && error.contains("32"),
            "{error}"
        );
        assert!(bus.bus.regs.values().all(|r| r[0x28] == 0));
    }

    #[test]
    fn signed_recall_walks_through_zero_and_handles_full_register_travel() {
        let mut bus = Mock::new();
        for (start, end) in [(-60, 169), (169, -60), (-32767, 32767), (32767, -32767)] {
            let mut targets = [Target {
                id: 10,
                position: wire_count(start),
                min: 0,
                max: 0,
            }];
            let goals = [wire_count(end)];
            let mut recall = Recall::new(&targets, &goals).unwrap();
            assert_eq!(u32::from(recall.distance), start.abs_diff(end));
            let mut previous = start;
            while recall.progress < recall.distance {
                recall
                    .advance(&mut bus, &mut targets, &goals, &|| false)
                    .unwrap();
                let current = count(targets[0].position);
                assert!((1..=u32::from(RECALL_STEP)).contains(&current.abs_diff(previous)));
                assert_eq!((current - previous).signum(), (end - start).signum());
                previous = current;
            }
            assert_eq!(targets[0].position, goals[0]);
        }
    }

    #[test]
    fn unpowered_multiturn_start_accepts_jitter_and_waits_for_a_stable_pair() {
        let settings = HoldSettings {
            capture_stability_delay_ms: 0,
            ..*packaged_hold_settings()
        };
        for (samples, expected) in [
            (vec![32, 38], Some(38)),
            (vec![32, 48, 56], Some(56)),
            (vec![wire_count(-3), 3], Some(3)),
            (vec![32, 41, 50, 59, 68, 77], None),
        ] {
            let mut bus = Mock::new();
            bus.regs.get_mut(&10).unwrap()[9..13].fill(0);
            bus.capture_samples.extend(samples);
            let result = capture_positions(&mut bus, &[10], &|| false, &settings, true);
            if let Some(latest) = expected {
                assert_eq!(result.unwrap()[0].position, latest);
            } else {
                let error = result.err().unwrap().to_string();
                assert!(error.contains("difference 9 counts exceeds tolerance 8"));
                assert!(!error.contains("limits 0..0"));
            }
            assert!(bus.writes.is_empty());
        }
    }

    #[test]
    fn calibration_restores_device_windows_on_release_and_partial_setup_error() {
        for fail_preflight in [true, false] {
            let mut bus = Mock::new();
            let mut baseline = bus.regs[&10];
            baseline[..servo::verified::IDENTITY.len()].copy_from_slice(&servo::verified::IDENTITY);
            baseline[reg::EEPROM_LOCK as usize] = servo::lock::LOCKED;
            baseline[0x38..0x3a].copy_from_slice(&wire_count(-60).to_le_bytes());
            for id in RECALL_IDS {
                baseline[5] = id;
                bus.regs.insert(id, baseline);
            }
            if fail_preflight {
                bus.regs.get_mut(&11).unwrap()[0x37] = servo::lock::UNLOCKED;
            }
            let stopped = Cell::new(false);
            let mut held = false;
            let mut released = false;
            let _ = run_calibration(
                &mut bus,
                &RECALL_IDS,
                &[],
                || stopped.get(),
                Some(&|| None),
                |event| {
                    if event["event"] == "released" {
                        released = event["torque_off_confirmed"] == true;
                    }
                    if event["event"] == "holding" {
                        assert_eq!(event["servos"][0]["position_raw"], 0x803c);
                        assert_eq!(event["servos"][0]["error_counts"], 0);
                        held = true;
                        stopped.set(true);
                    }
                    Ok(())
                },
            );
            assert!(released);
            assert_eq!(held, !fail_preflight);
            assert!(bus.writes.contains(&(10, reg::MIN_POSITION, vec![0; 4])));
            assert!(bus.writes.iter().all(|(_, r, _)| *r != reg::EEPROM_LOCK));
            assert_eq!(
                bus.writes.iter().any(|(_, r, _)| *r == reg::GOAL_POSITION),
                !fail_preflight
            );
            for id in RECALL_IDS {
                assert_eq!(bus.regs[&id][9..13], baseline[9..13]);
                assert_eq!(bus.regs[&id][0x28], torque::DISABLED);
            }
        }
    }

    #[test]
    fn signed_rehold_captures_hand_position_across_wire_sign_transition() {
        let mut bus = Mock::new();
        bus.regs.get_mut(&10).unwrap()[9..13].fill(0);
        bus.free_positions.extend([wire_count(-2), wire_count(1)]);
        let mut target = Target {
            id: 10,
            position: 169,
            min: 0,
            max: 0,
        };
        assert!(matches!(
            rehold(&mut bus, &mut target, &|| false).unwrap(),
            Rehold::Confirmed
        ));
        assert_eq!(target.position, 1);
        assert!(bus.writes.contains(&(10, reg::GOAL_POSITION, vec![1, 0])));
    }

    #[test]
    fn invalid_snapshot_never_arms_or_preloads_any_id() {
        // 4211 was accepted by the target register but failed a physical hold on ID 23.
        for position in [4096u16, 4210, 4211, 0x8002] {
            let mut bus = Mock::new();
            bus.regs.get_mut(&20).unwrap()[0x38..0x3a].copy_from_slice(&position.to_le_bytes());
            assert!(
                run(
                    &mut bus,
                    &[10, 20],
                    Some(Duration::from_millis(1)),
                    || false,
                    |_| Ok(())
                )
                .is_err()
            );
            assert!(bus.writes.is_empty());
        }
        assert!(validate_ids(&[10, 10]).is_err());
        assert!(validate_ids(&[254]).is_err());
        assert!(validate_ids(&[]).is_err());
    }
    #[test]
    fn endpoint_hold_preloads_exact_feedback_without_inward_step() {
        for position in [0u16, 1, 4094, 4095] {
            let mut bus = Mock::new();
            bus.regs.get_mut(&10).unwrap()[0x38..0x3a].copy_from_slice(&position.to_le_bytes());
            run(
                &mut bus,
                &[10],
                Some(Duration::from_millis(1)),
                || false,
                |_| Ok(()),
            )
            .unwrap();
            let targets: Vec<_> = bus
                .writes
                .iter()
                .filter(|(_, reg, _)| *reg == 0x2a)
                .collect();
            assert_eq!(targets.len(), 1);
            assert_eq!(*targets[0], (10, 0x2a, position.to_le_bytes().to_vec()));
            assert_eq!(bus.regs[&10][0x28], 0);
        }
    }
    #[test]
    fn refreshed_position_must_remain_in_device_limits_even_within_tolerance() {
        let mut bus = Mock::new();
        let target = Target {
            id: 10,
            position: 1000,
            min: 1000,
            max: 4000,
        };
        bus.regs.get_mut(&10).unwrap()[0x38..0x3a].copy_from_slice(&999u16.to_le_bytes());
        assert!(near_target(&mut bus, target, 4).is_err());
        let target = Target {
            position: 4000,
            ..target
        };
        bus.regs.get_mut(&10).unwrap()[0x38..0x3a].copy_from_slice(&4001u16.to_le_bytes());
        assert!(near_target(&mut bus, target, 4).is_err());
        assert!(bus.writes.is_empty());
    }
    #[test]
    fn feedback_crossing_encoder_boundary_after_enable_aborts_and_releases() {
        let mut bus = Mock::new();
        bus.regs.get_mut(&10).unwrap()[0x38..0x3a].copy_from_slice(&1u16.to_le_bytes());
        bus.position_after_on = Some(0x8001);
        assert!(
            run(
                &mut bus,
                &[10],
                Some(Duration::from_millis(1)),
                || false,
                |_| Ok(())
            )
            .is_err()
        );
        assert_eq!(bus.regs[&10][0x28], 0);
        assert!(
            bus.writes
                .iter()
                .filter(|(_, reg, _)| *reg == 0x2a)
                .all(|(_, _, data)| data == &1u16.to_le_bytes())
        );
    }
    #[test]
    fn captures_all_targets_before_arming_and_releases_on_completion() {
        let mut bus = Mock::new();
        run(
            &mut bus,
            &[10, 20],
            Some(Duration::from_millis(1)),
            || false,
            |_| Ok(()),
        )
        .unwrap();
        assert_eq!(bus.writes[0], (10, 0x2a, 1010u16.to_le_bytes().to_vec()));
        assert_eq!(bus.writes[1], (20, 0x2a, 1020u16.to_le_bytes().to_vec()));
        assert_eq!(bus.regs[&10][0x28], 0);
        assert_eq!(bus.regs[&20][0x28], 0);
        assert!(bus.writes.iter().all(|(_, r, _)| [0x2a, 0x28].contains(r)));
    }
    #[test]
    fn slow_scan_exits_at_deadline_without_reading_another_id() {
        let mut bus = Mock::new();
        bus.slow_monitor = true;
        let mut events = Vec::new();
        run(
            &mut bus,
            &[10, 20],
            Some(Duration::from_millis(20)),
            || false,
            |event| {
                events.push(event);
                Ok(())
            },
        )
        .unwrap();
        // One check immediately after each enable, then only the first ID of
        // the scan: its slow read exhausts the duration before ID 20 is read.
        assert_eq!(bus.armed_position_reads, [10, 20, 10]);
        let scan = events.iter().find(|e| e["event"] == "holding").unwrap();
        assert_eq!(scan["round_complete"], false);
        assert_eq!(scan["servos"].as_array().unwrap().len(), 1);
        assert_eq!(bus.regs[&10][0x28], 0);
        assert_eq!(bus.regs[&20][0x28], 0);
    }
    #[test]
    fn lost_enable_ack_still_releases_every_possibly_armed_id() {
        let mut bus = Mock::new();
        bus.fail_on = Some(20);
        assert!(
            run(
                &mut bus,
                &[10, 20],
                Some(Duration::from_millis(1)),
                || false,
                |_| Ok(())
            )
            .is_err()
        );
        assert_eq!(bus.regs[&10][0x28], 0);
        assert_eq!(bus.regs[&20][0x28], 0);
    }
    #[test]
    fn monitor_fault_and_output_failure_release_torque() {
        let mut bus = Mock::new();
        bus.fault_after_on = true;
        assert!(
            run(
                &mut bus,
                &[10],
                Some(Duration::from_millis(1)),
                || false,
                |_| Ok(())
            )
            .is_err()
        );
        assert_eq!(bus.regs[&10][0x28], 0);
        let mut bus = Mock::new();
        assert!(
            run(
                &mut bus,
                &[10],
                Some(Duration::from_millis(1)),
                || false,
                |event| {
                    if event["event"] == "armed" {
                        Err("output failed".into())
                    } else {
                        Ok(())
                    }
                }
            )
            .is_err()
        );
        assert_eq!(bus.regs[&10][0x28], 0);
    }
    #[test]
    fn stop_after_arm_releases_and_release_failure_does_not_skip_other_ids() {
        let mut bus = Mock::new();
        let stop = Cell::new(false);
        assert!(
            run(
                &mut bus,
                &[10],
                Some(Duration::from_millis(1)),
                || stop.get(),
                |event| {
                    if event["event"] == "armed" {
                        stop.set(true);
                    }
                    Ok(())
                }
            )
            .is_err()
        );
        assert_eq!(bus.regs[&10][0x28], 0);
        let mut bus = Mock::new();
        bus.fail_off = Some(20);
        bus.regs.get_mut(&10).unwrap()[0x28] = 1;
        bus.regs.get_mut(&20).unwrap()[0x28] = 1;
        assert!(release(&mut bus, &[10, 20]).is_err());
        assert_eq!(bus.regs[&10][0x28], 0);
        assert_eq!(bus.regs[&20][0x28], 1);
    }
}

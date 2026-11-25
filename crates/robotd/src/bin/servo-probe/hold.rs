//! Bounded raw-position hold for the already verified HD-1910 single-turn path.
//! This deliberately does not interpret wrapped/signed positions or simulation angles.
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

fn packaged_hold_settings() -> &'static HoldSettings {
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
    if current < target.min || current > target.max || current.abs_diff(target.position) > tolerance
    {
        return Err(format!(
            "ID {}: position {current}, captured {}, allowed deviation {tolerance}, limits {}..{}",
            target.id, target.position, target.min, target.max
        )
        .into());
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

pub(super) fn capture_with_settings(
    bus: &mut impl Bus,
    ids: &[u8],
    stop: &impl Fn() -> bool,
    settings: &HoldSettings,
) -> Result<Vec<Target>> {
    validate_ids(ids)?;
    let mut targets = Vec::new();
    for &id in ids {
        check_stop(stop)?;
        if bytes(bus, id, reg::ID, 2)? != [id, servo::BAUD_CODE_1_MBPS]
            || bytes(bus, id, reg::MODE, 1)? != [servo::MODE_POSITION_PD]
        {
            return Err(
                format!("ID {id}: unexpected ID/baud/mode; expected 1 Mbps, mode 4").into(),
            );
        }
        if bytes(bus, id, reg::TORQUE_ENABLE, 1)? != [torque::DISABLED] {
            return Err(format!("ID {id}: torque must initially be off").into());
        }
        check_environment_with_settings(bus, id, settings)?;
        let limits = bytes(bus, id, reg::MIN_POSITION, servo::POSITION_LIMITS_BYTES)?;
        let min = u16::from_le_bytes([limits[0], limits[1]]);
        let max = u16::from_le_bytes([limits[2], limits[3]]);
        let position = word(bus, id, reg::PRESENT_POSITION)?;
        if min >= max
            || max > position::MAX
            || max <= min.saturating_add(settings.min_device_window_counts)
            || position < min
            || position > max
        {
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
    thread::sleep(Duration::from_millis(settings.capture_stability_delay_ms));
    // Two all-ID snapshots must agree before any target write.
    for target in &mut targets {
        check_stop(stop)?;
        target.position = near_target(bus, *target, settings.capture_stability_counts)?;
    }
    Ok(targets)
}

/// Capture all targets before writing any goal. A goal write may itself arm a servo.
/// On exit release every ID whose goal or torque-on write may have been sent.
pub fn run(
    bus: &mut impl Bus,
    ids: &[u8],
    duration: Duration,
    stop: impl Fn() -> bool,
    mut emit: impl FnMut(Value) -> Result<()>,
) -> Result<()> {
    validate_ids(ids)?;
    if duration.is_zero() || duration > Duration::from_secs(60) {
        return Err("hold duration must be positive and at most 60 seconds".into());
    }
    let targets = capture(bus, ids, &stop)?;
    emit(
        json!({"event":"captured", "hold_ms":duration.as_millis(), "targets":targets.iter().map(|t| json!({"id":t.id,"position_raw":t.position})).collect::<Vec<_>>()}),
    )?;
    let mut armed = Vec::new();
    let outcome = (|| -> Result<()> {
        // A target write may have side effects even when its ACK is lost.
        // Include preloading in the release scope, before any write is attempted.
        for target in &targets {
            check_stop(&stop)?;
            near_target(bus, *target, 4)?;
            armed.push(target.id);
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
            near_target(bus, *target, 4)?;
            check_environment(bus, target.id)?;
            emit(
                json!({"event":"target_latched","id":target.id,"target_raw":target.position,"torque":torque}),
            )?;
        }
        for target in &targets {
            check_stop(&stop)?;
            near_target(bus, *target, 4)?;
            check_environment(bus, target.id)?;
            // Already registered for cleanup before the first target write.
            bus.write(target.id, reg::TORQUE_ENABLE, &[torque::ENABLED])?;
            if bytes(bus, target.id, reg::TORQUE_ENABLE, 1)? != [torque::ENABLED] {
                return Err(format!("ID {}: torque-on readback mismatch", target.id).into());
            }
            near_target(bus, *target, 32)?;
            emit(json!({"event":"armed", "id":target.id,"target_raw":target.position}))?;
        }
        let start = Instant::now();
        let mut rounds = 0;
        while start.elapsed() < duration {
            check_stop(&stop)?;
            let mut readings = Vec::new();
            for target in &targets {
                check_stop(&stop)?;
                // Stop a partial scan at the deadline instead of extending a
                // hold by another complete all-ID round on a slow transport.
                if start.elapsed() >= duration {
                    break;
                }
                let position = near_target(bus, *target, 32)?;
                let (voltage, temperature) = check_environment(bus, target.id)?;
                if bytes(bus, target.id, reg::TORQUE_ENABLE, 1)? != [torque::ENABLED] {
                    return Err(format!("ID {}: torque unexpectedly disabled", target.id).into());
                }
                readings.push(json!({"id":target.id,"position_raw":position,"target_raw":target.position,"error_counts":i32::from(position)-i32::from(target.position),"voltage_deci_v":voltage,"temperature_c":temperature,"fault":status::OK,"torque":torque::ENABLED}));
            }
            if !readings.is_empty() {
                rounds += 1;
                emit(
                    json!({"event":"holding","elapsed_ms":start.elapsed().as_millis(),"round":rounds,"round_complete":readings.len()==targets.len(),"servos":readings}),
                )?;
            }
            thread::sleep(Duration::from_millis(100).min(duration.saturating_sub(start.elapsed())));
        }
        Ok(())
    })();
    let cleanup = if armed.is_empty() {
        Ok(())
    } else {
        release(bus, &armed)
    };
    let report = emit(
        json!({"event":"released","ids":armed,"torque_off_confirmed":cleanup.is_ok(),"hold_error":outcome.as_ref().err().map(ToString::to_string),"release_error":cleanup.as_ref().err().map(ToString::to_string)}),
    );
    cleanup?;
    outcome?;
    report
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{cell::Cell, collections::BTreeMap};
    struct Mock {
        regs: BTreeMap<u8, [u8; 128]>,
        writes: Vec<(u8, u8, Vec<u8>)>,
        fail_on: Option<u8>,
        lose_preload_ack: bool,
        auto_enable_on_target: bool,
        fault_after_on: bool,
        fail_off: Option<u8>,
        transient_off_failures: BTreeMap<u8, usize>,
        lose_off_ack: bool,
        position_after_on: Option<u16>,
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
                fault_after_on: false,
                fail_off: None,
                transient_off_failures: BTreeMap::new(),
                lose_off_ack: false,
                position_after_on: None,
                slow_monitor: false,
                armed_position_reads: Vec::new(),
            }
        }
    }
    impl Bus for Mock {
        fn read(&mut self, id: u8, reg: u8, count: u8) -> Result<Vec<u8>> {
            if reg == 0x38 && self.regs[&id][0x28] == 1 {
                let is_monitor = self.armed_position_reads.contains(&id);
                self.armed_position_reads.push(id);
                if self.slow_monitor && is_monitor {
                    thread::sleep(Duration::from_millis(50));
                }
            }
            Ok(self.regs[&id][usize::from(reg)..usize::from(reg) + usize::from(count)].to_vec())
        }
        fn write(&mut self, id: u8, reg: u8, data: &[u8]) -> Result<()> {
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
            if reg == 0x2a && self.auto_enable_on_target {
                self.regs.get_mut(&id).unwrap()[0x28] = 1;
            }
            if reg == 0x2a && self.lose_preload_ack {
                return Err("target applied but ACK lost".into());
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
    fn target_auto_enable_is_observed_and_released_even_on_lost_ack() {
        for lose_ack in [false, true] {
            let mut bus = Mock::new();
            bus.auto_enable_on_target = true;
            bus.lose_preload_ack = lose_ack;
            let mut latched = Vec::new();
            let result = run(
                &mut bus,
                &[10, 20],
                Duration::from_millis(20),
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
            Duration::from_millis(20),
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
                    Duration::from_millis(1),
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
                Duration::from_millis(1),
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
                Duration::from_millis(1),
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
            Duration::from_millis(1),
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
            Duration::from_millis(20),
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
                Duration::from_millis(1),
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
                Duration::from_millis(1),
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
                Duration::from_millis(1),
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
                Duration::from_millis(1),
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

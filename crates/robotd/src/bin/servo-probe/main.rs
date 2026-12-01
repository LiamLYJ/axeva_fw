#[cfg(test)]
use axeva_core::hd1910::checksum;
use axeva_core::hd1910::{
    self as servo, INSPECT_RANGES, config as config_layout, find_reply, lock, ping_packet,
    position, read_packet, rebase_center_packet, reg, reset_turns_packet, status, torque, verified,
    write_packet,
};
use clap::Parser;
use serialport::{ClearBuffer, DataBits, Parity, SerialPort, StopBits};
use std::{
    error::Error,
    num::NonZeroU64,
    thread,
    time::{Duration, Instant},
};

mod cycle;
mod encoder_review;
const POSE_PAIR_REVIEW: &str = "supported pose pair only; body supported and feet clear";
const HOLD_REVIEW: &str = "supported calibration hold; fixed targets and healthy runtime feedback";
mod hold;
mod rebase;
mod smooth;
#[cfg(any(target_os = "linux", test))]
mod supervisor;

/// SCS-family diagnostic. Actuation requires explicit movement/hold options.
#[derive(Debug, Parser)]
#[command(
    about = "Read-only servo probe by default; explicit guarded movement and monitored pose hold"
)]
struct Args {
    /// Serial port, for example /dev/cu.wchusbserial1310 on macOS.
    #[arg(long)]
    port: Option<String>,
    /// Servo ID; the documented factory default is 1.
    #[arg(long, default_value_t = servo::DEFAULT_ID)]
    id: u8,
    /// Baud rate; the documented factory default is 1000000.
    #[arg(long, default_value_t = servo::DEFAULT_BAUD)]
    baud: u32,
    /// Overall receive deadline per request in milliseconds.
    #[arg(long, default_value = "300")]
    timeout_ms: NonZeroU64,
    /// Also read two bytes at candidate position address 0x38.
    #[arg(long)]
    read_position: bool,
    /// Read a small, fixed set of candidate state registers; no writes.
    #[arg(long)]
    inspect: bool,
    /// Ping IDs 0..=253 once each, read-only; ignores --id.
    #[arg(long, conflicts_with_all = ["nudge_steps", "set_id"])]
    scan: bool,
    /// Change the ID of a physically isolated servo; writes persistent EEPROM.
    #[arg(long, value_parser = clap::value_parser!(u8).range(0..=i64::from(servo::MAX_UNICAST_ID)), conflicts_with_all = ["scan", "nudge_steps", "inspect", "read_position"])]
    set_id: Option<u8>,
    /// Move once by 1..=50 counts toward center, then turn torque off.
    #[arg(long, value_parser = clap::value_parser!(u8).range(1..=50))]
    nudge_steps: Option<u8>,
    /// Explicit volatile turn-counter reset (0x0A), only for verified unloaded HD-1910 firmware.
    #[arg(long, conflicts_with_all = ["scan", "set_id", "nudge_steps", "inspect", "read_position", "hold_current", "hold_ms", "release"])]
    reset_turns: bool,
    /// Explicit 0x0B coordinate calibration of the current position to 2048; may persist.
    #[arg(long, requires = "rebase_log", conflicts_with_all = ["scan", "set_id", "nudge_steps", "reset_turns", "inspect", "read_position", "hold_current", "hold_ms", "release", "pose_cycle"])]
    rebase_current_to_center: bool,
    /// New evidence file; each rebase event is fsynced before proceeding. Never overwrite.
    #[arg(long, requires = "rebase_current_to_center")]
    rebase_log: Option<std::path::PathBuf>,
    /// Capture these IDs' current positions; attempt verified release on exit.
    #[arg(long, value_delimiter = ',', requires = "hold_lifetime", conflicts_with_all = ["id", "scan", "set_id", "nudge_steps", "inspect", "read_position", "release"])]
    hold_current: Vec<u8>,
    /// Timed hold duration, 1000..=60000 ms. Not an autonomous standing controller.
    #[arg(long, value_parser = clap::value_parser!(u64).range(1000..=60000), group = "hold_lifetime", requires = "hold_current")]
    hold_ms: Option<u64>,
    /// Keep the captured targets while the workbench sends heartbeat bytes on stdin.
    #[arg(long, group = "hold_lifetime", requires = "hold_current")]
    hold_supervised: bool,
    /// Review an isolated encoder error during a supported, fixed-target calibration hold.
    #[arg(long, requires = "hold_supervised", conflicts_with = "hold_ms")]
    hold_encoder_review: bool,
    /// Workbench calibration: temporarily select signed multi-turn position with EEPROM locked.
    #[arg(long, requires = "hold_encoder_review")]
    hold_calibration_multiturn: bool,
    /// Slowly return to 14 saved position register words and keep holding.
    #[arg(long, value_delimiter = ',', requires = "hold_encoder_review")]
    hold_recall_positions: Vec<u16>,
    /// Explicitly disable torque for these IDs, with readback; does not change targets.
    #[arg(long, value_delimiter = ',', conflicts_with_all = ["id", "scan", "set_id", "nudge_steps", "inspect", "read_position", "hold_current", "hold_ms"])]
    release: Vec<u8>,
    /// Explicit measured-pose rise/hold/return cycle, with live IMU supervision (Linux only).
    #[arg(long, conflicts_with_all = ["id", "scan", "set_id", "nudge_steps", "reset_turns", "inspect", "read_position", "hold_current", "hold_ms", "release"])]
    pose_cycle: Option<std::path::PathBuf>,
    /// Finite chain of <=8 short measured-pose segments; returns and releases (Linux).
    #[arg(long, conflicts_with_all = ["pose_cycle", "id", "scan", "set_id", "nudge_steps", "reset_turns", "rebase_current_to_center", "inspect", "read_position", "hold_current", "hold_ms", "release"])]
    pose_sequence: Option<std::path::PathBuf>,
    /// Supported, feet-clear pose-pair trial: <=14 segments, <=75s, <=1536 counts.
    #[arg(long, requires = "pose_sequence", conflicts_with = "pose_cycle")]
    supported_pose_pair: bool,
    /// Supported smooth movement speed 1..=32; hold and tracking unchanged.
    #[arg(long, requires = "supported_pose_pair", value_parser = parse_supported_speed)]
    supported_speed: Option<f64>,
    /// Experimental bounded review of isolated status-2 feedback; supported fixture only.
    #[arg(
        long,
        requires = "supported_pose_pair",
        conflicts_with = "stay_standing"
    )]
    supported_encoder_review: bool,
    /// Hold the final sequence pose until interrupted; no automatic return (Linux).
    #[arg(long, requires = "pose_sequence", conflicts_with_all = ["pose_cycle", "id", "scan", "set_id", "nudge_steps", "reset_turns", "rebase_current_to_center", "inspect", "read_position", "hold_current", "hold_ms", "release"])]
    stay_standing: bool,
    /// Print request packets without opening a serial port.
    #[arg(long)]
    dry_run: bool,
}

fn inward_target(position: u16, steps: u8, min: u16, max: u16) -> Result<u16, Box<dyn Error>> {
    if steps == 0
        || steps > 50
        || max <= min.saturating_add(32)
        || position < min.saturating_add(16)
        || position > max.saturating_sub(16)
    {
        return Err("position or step size is outside the guarded nudge range".into());
    }
    let target = if position >= position::CENTER {
        position - u16::from(steps)
    } else {
        position + u16::from(steps)
    };
    if !(min..=max).contains(&target) {
        return Err("nudge target is outside device limits".into());
    }
    Ok(target)
}

fn hex(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|byte| format!("{byte:02X}"))
        .collect::<Vec<_>>()
        .join(" ")
}

fn transact(
    port: &mut dyn SerialPort,
    id: u8,
    request: &[u8],
    param_count: usize,
    timeout: Duration,
) -> Result<(u8, Vec<u8>, String), Box<dyn Error>> {
    let deadline = Instant::now() + timeout;
    port.clear(ClearBuffer::Input)?;
    port.write_all(request)?;
    // A validated response proves the request was transmitted. tcdrain() adds
    // about 40 ms per packet on AX UART1; this bus needs no software DE toggle.

    let mut raw = Vec::new();
    while Instant::now() < deadline {
        let mut chunk = [0u8; 32];
        match port.read(&mut chunk) {
            Ok(n) => raw.extend_from_slice(&chunk[..n]),
            Err(error)
                if matches!(
                    error.kind(),
                    std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
                ) => {}
            Err(error) => return Err(error.into()),
        }
        if let Some((status, params)) = find_reply(&raw, id, request, param_count) {
            return Ok((status, params, hex(&raw)));
        }
        if raw.len() > 256 {
            return Err(format!("too many bytes without a valid reply: {}", hex(&raw)).into());
        }
    }
    Err(format!("no valid reply for ID {id}; received: {}", hex(&raw)).into())
}

fn read_checked(
    port: &mut dyn SerialPort,
    id: u8,
    address: u8,
    count: u8,
    timeout: Duration,
) -> Result<Vec<u8>, Box<dyn Error>> {
    let request = read_packet(id, address, count);
    let (status, bytes, raw_rx) = transact(port, id, &request, usize::from(count), timeout)?;
    if status != status::OK {
        return Err(Box::new(encoder_review::ReadStatusError {
            id,
            address,
            status,
            bytes,
            raw_rx,
        }));
    }
    Ok(bytes)
}

fn write_checked(
    port: &mut dyn SerialPort,
    id: u8,
    address: u8,
    data: &[u8],
    timeout: Duration,
) -> Result<(), Box<dyn Error>> {
    let request = write_packet(id, address, data);
    let (status, _, raw_rx) = transact(port, id, &request, 0, timeout)?;
    if status != status::OK {
        return Err(
            format!("ID {id}: WRITE 0x{address:02X} status {status}; raw_rx={raw_rx}").into(),
        );
    }
    Ok(())
}

fn ping_checked(
    port: &mut dyn SerialPort,
    id: u8,
    timeout: Duration,
) -> Result<(), Box<dyn Error>> {
    let request = ping_packet(id);
    let (status, _, raw_rx) = transact(port, id, &request, 0, timeout)?;
    if status != status::OK {
        return Err(format!("PING ID {id} status {status}; raw_rx={raw_rx}").into());
    }
    Ok(())
}

fn change_id(
    port: &mut dyn SerialPort,
    old_id: u8,
    new_id: u8,
    timeout: Duration,
) -> Result<serde_json::Value, Box<dyn Error>> {
    if old_id == new_id {
        return Err("old and new IDs must differ".into());
    }
    ping_checked(port, old_id, timeout)?;
    let current = read_checked(port, old_id, reg::ID, 2, timeout)?;
    if current != [old_id, servo::BAUD_CODE_1_MBPS] {
        return Err(
            format!("unexpected ID/baud registers: {current:?}; expected [{old_id}, 0]").into(),
        );
    }
    if read_checked(port, old_id, reg::TORQUE_ENABLE, 1, timeout)? != [torque::DISABLED] {
        return Err("torque is enabled; ID change refused".into());
    }
    if read_checked(port, old_id, reg::EEPROM_LOCK, 1, timeout)? != [lock::LOCKED] {
        return Err("EEPROM is not locked before ID change".into());
    }
    match ping_checked(port, new_id, timeout.min(Duration::from_millis(100))) {
        Ok(()) => {
            return Err(format!("target ID {new_id} already answers; ID change refused").into());
        }
        Err(error) if error.to_string().starts_with("no valid reply") => {}
        Err(error) => return Err(format!("target ID {new_id} probe failed: {error}").into()),
    }

    // Once unlock may have been sent, attempt to re-lock whichever ID answers on exit.
    let operation = (|| -> Result<(), Box<dyn Error>> {
        write_checked(port, old_id, reg::EEPROM_LOCK, &[lock::UNLOCKED], timeout)?;
        if read_checked(port, old_id, reg::EEPROM_LOCK, 1, timeout)? != [lock::UNLOCKED] {
            return Err("EEPROM unlock readback mismatch".into());
        }
        // An ID-changing WRITE may answer under the new ID or not answer at all.
        // Send it exactly once, then discover the active ID; never retry blindly.
        let request = write_packet(old_id, reg::ID, &[new_id]);
        port.clear(ClearBuffer::Input)?;
        port.write_all(&request)?;
        port.flush()?;
        thread::sleep(Duration::from_millis(80));
        ping_checked(port, new_id, timeout)?;
        if read_checked(port, new_id, reg::ID, 2, timeout)? != [new_id, servo::BAUD_CODE_1_MBPS] {
            return Err("new ID/baud readback mismatch".into());
        }
        Ok(())
    })();
    let active_id = if ping_checked(port, new_id, timeout).is_ok() {
        Some(new_id)
    } else if ping_checked(port, old_id, timeout).is_ok() {
        Some(old_id)
    } else {
        None
    };
    let relock = match active_id {
        Some(id) => {
            write_checked(port, id, reg::EEPROM_LOCK, &[lock::LOCKED], timeout).and_then(|()| {
                if read_checked(port, id, reg::EEPROM_LOCK, 1, timeout)? == [lock::LOCKED] {
                    Ok(())
                } else {
                    Err("EEPROM lock readback mismatch".into())
                }
            })
        }
        _ => Err("neither old nor new ID answers; EEPROM lock state unknown".into()),
    };
    match (operation, relock, active_id) {
        (Ok(()), Ok(()), Some(id)) if id == new_id => Ok(serde_json::json!({
            "old_id": old_id,
            "new_id": new_id,
            "id_readback": new_id,
            "eeprom_locked": true,
            "torque_was_off": true,
            "power_cycle_verification_pending": true,
        })),
        (operation, relock, active_id) => Err(format!(
            "ID change unverified; active ID {active_id:?}; operation: {operation:?}; re-lock: {relock:?}; do not connect other servos until resolved"
        ).into()),
    }
}

fn read_u16(
    port: &mut dyn SerialPort,
    id: u8,
    address: u8,
    timeout: Duration,
) -> Result<u16, Box<dyn Error>> {
    let bytes = read_checked(port, id, address, servo::WORD_BYTES, timeout)?;
    Ok(u16::from_le_bytes([bytes[0], bytes[1]]))
}

fn nudge(
    port: &mut dyn SerialPort,
    id: u8,
    steps: u8,
    timeout: Duration,
) -> Result<serde_json::Value, Box<dyn Error>> {
    let mode = read_checked(port, id, reg::MODE, 1, timeout)?[0];
    if mode != servo::MODE_POSITION_PD {
        return Err(format!("expected HD-1910 position-PD mode 4; found {mode}").into());
    }
    let torque = read_checked(port, id, reg::TORQUE_ENABLE, 1, timeout)?[0];
    if torque != torque::DISABLED {
        return Err(format!("torque is already enabled ({torque}); refusing nudge").into());
    }
    let limits = read_checked(
        port,
        id,
        reg::MIN_POSITION,
        servo::POSITION_LIMITS_BYTES,
        timeout,
    )?;
    let min = u16::from_le_bytes([limits[0], limits[1]]);
    let max = u16::from_le_bytes([limits[2], limits[3]]);
    if min >= max || max > position::MAX {
        return Err(format!("unexpected position limits {min}..{max}").into());
    }
    let fault = read_checked(port, id, reg::FAULT, 1, timeout)?[0];
    if fault != status::OK {
        return Err(format!("servo fault register is nonzero: 0x{fault:02X}").into());
    }
    let environment = read_checked(port, id, reg::VOLTAGE, servo::ENVIRONMENT_BYTES, timeout)?;
    let voltage_deci_v = environment[0];
    let temperature_c = environment[1];
    if !(40..=84).contains(&voltage_deci_v) || temperature_c > 60 {
        return Err(format!(
            "voltage/temperature preflight failed: {voltage_deci_v} dV, {temperature_c} C"
        )
        .into());
    }
    let first = read_u16(port, id, reg::PRESENT_POSITION, timeout)?;
    thread::sleep(Duration::from_millis(60));
    let initial = read_u16(port, id, reg::PRESENT_POSITION, timeout)?;
    if first > position::MAX || initial > position::MAX || first.abs_diff(initial) > 4 {
        return Err(format!("position not stable in single-turn range: {first}, {initial}").into());
    }
    let target = inward_target(initial, steps, min, max)?;
    // Preload a hold target while torque is off, then confirm it before enabling.
    write_checked(
        port,
        id,
        reg::GOAL_POSITION,
        &initial.to_le_bytes(),
        timeout,
    )?;
    let preload = read_u16(port, id, reg::GOAL_POSITION, timeout)?;
    if preload != initial {
        return Err(format!("hold target readback {preload} != {initial}").into());
    }

    // Once torque-on may have been sent, always attempt torque-off on exit.
    let mut may_be_armed = false;
    let motion = (|| -> Result<serde_json::Value, Box<dyn Error>> {
        may_be_armed = true;
        write_checked(port, id, reg::TORQUE_ENABLE, &[torque::ENABLED], timeout)?;
        if read_checked(port, id, reg::TORQUE_ENABLE, 1, timeout)? != [torque::ENABLED] {
            return Err("torque-on readback mismatch".into());
        }
        write_checked(port, id, reg::GOAL_POSITION, &target.to_le_bytes(), timeout)?;
        let commanded = read_u16(port, id, reg::GOAL_POSITION, timeout)?;
        if commanded != target {
            return Err(format!("nudge target readback {commanded} != {target}").into());
        }
        let mut positions = Vec::new();
        for _ in 0..15 {
            thread::sleep(Duration::from_millis(40));
            let current = read_u16(port, id, reg::PRESENT_POSITION, timeout)?;
            positions.push(current);
            if current.abs_diff(target) <= 2 {
                break;
            }
        }
        let final_position = *positions.last().ok_or("no position samples")?;
        Ok(serde_json::json!({
            "initial": initial,
            "target": target,
            "final_position": final_position,
            "moved_counts": i32::from(final_position) - i32::from(initial),
            "reached": final_position.abs_diff(target) <= 2,
            "samples": positions,
            "voltage_deci_v": voltage_deci_v,
            "temperature_c_before": temperature_c,
        }))
    })();
    let stop = if may_be_armed {
        write_checked(port, id, reg::TORQUE_ENABLE, &[torque::DISABLED], timeout).and_then(|()| {
            if read_checked(port, id, reg::TORQUE_ENABLE, 1, timeout)? == [torque::DISABLED] {
                Ok(())
            } else {
                Err("torque-off readback mismatch".into())
            }
        })
    } else {
        Ok(())
    };
    match (motion, stop) {
        (Ok(mut outcome), Ok(())) => {
            outcome["torque_off_confirmed"] = true.into();
            Ok(outcome)
        }
        (Err(problem), Ok(())) => Err(problem),
        (Ok(_), Err(stop)) => {
            Err(format!("movement completed but torque-off failed: {stop}").into())
        }
        (Err(problem), Err(stop)) => {
            Err(format!("{problem}; torque-off also failed: {stop}").into())
        }
    }
}

// For comparing physical phase only; never use this to silently wrap a goal.
fn feedback_phase(raw: u16) -> i32 {
    servo::sign_magnitude(raw, position::SIGN_BIT).rem_euclid(i32::from(position::COUNTS_PER_TURN))
}
fn phase_distance(a: u16, b: u16) -> i32 {
    let difference = (feedback_phase(a) - feedback_phase(b)).abs();
    difference.min(i32::from(position::COUNTS_PER_TURN) - difference)
}
fn read_configuration(
    port: &mut dyn SerialPort,
    id: u8,
    timeout: Duration,
) -> Result<Vec<u8>, Box<dyn Error>> {
    let mut config = Vec::new();
    for address in (config_layout::START..config_layout::PREFIX_BYTES)
        .step_by(usize::from(config_layout::READ_CHUNK_BYTES))
    {
        config.extend(read_checked(
            port,
            id,
            address,
            config_layout::READ_CHUNK_BYTES,
            timeout,
        )?);
    }
    config.extend(read_checked(port, id, reg::EEPROM_LOCK, 1, timeout)?);
    Ok(config)
}
fn reset_turns(
    port: &mut dyn SerialPort,
    id: u8,
    timeout: Duration,
) -> Result<serde_json::Value, Box<dyn Error>> {
    use std::io::Write;
    let before = read_configuration(port, id, timeout)?;
    if before[config_layout::IDENTITY] != verified::IDENTITY
        || before[reg::ID as usize] != id
        || before[reg::BAUD_RATE as usize] != servo::BAUD_CODE_1_MBPS
        || before[reg::MODE as usize] != servo::MODE_POSITION_PD
        || before[config_layout::LOCK_INDEX] != lock::LOCKED
    {
        return Err(
            "turn reset requires verified HD-1910 3.46 identity, 1 Mbps, mode 4 and EEPROM lock 1"
                .into(),
        );
    }
    if read_checked(port, id, reg::TORQUE_ENABLE, 1, timeout)? != [torque::DISABLED]
        || read_checked(port, id, reg::FAULT, 1, timeout)? != [status::OK]
    {
        return Err("turn reset requires torque off and fault status zero".into());
    }
    let first = read_u16(port, id, reg::PRESENT_POSITION, timeout)?;
    thread::sleep(Duration::from_millis(100));
    let original = read_u16(port, id, reg::PRESENT_POSITION, timeout)?;
    if phase_distance(first, original) > 4 {
        return Err("joint moved before turn reset; keep it supported and still".into());
    }
    if original <= position::MAX {
        return Ok(
            serde_json::json!({"event":"turn_reset_skipped","id":id,"position_raw":original,"reason":"already single-turn","torque":torque::DISABLED}),
        );
    }
    let snapshot = serde_json::json!({"event":"before_turn_reset","id":id,"position_raw":original,"configuration_0_to_39_and_lock":before,"torque":torque::DISABLED});
    println!("{snapshot}");
    std::io::stdout().flush()?;
    let packet = reset_turns_packet(id);
    let response = transact(port, id, &packet, 0, timeout);
    // Even with a lost ACK, independently keep this servo unloaded.
    write_checked(port, id, reg::TORQUE_ENABLE, &[torque::DISABLED], timeout)?;
    if read_checked(port, id, reg::TORQUE_ENABLE, 1, timeout)? != [torque::DISABLED] {
        return Err("torque-off readback failed after turn reset".into());
    }
    let (status, _, raw_rx) = response?;
    if status != status::OK {
        return Err(format!("turn reset returned status {status}").into());
    }
    thread::sleep(Duration::from_millis(100));
    let after = read_configuration(port, id, timeout)?;
    let position = read_u16(port, id, reg::PRESENT_POSITION, timeout)?;
    if after != before {
        return Err(
            "configuration changed after turn reset; torque remains off; inspect captured snapshot"
                .into(),
        );
    }
    if position > position::MAX || phase_distance(original, position) > 8 {
        return Err(format!(
            "turn reset not validated: before {original}, after {position}; torque remains off"
        )
        .into());
    }
    if read_checked(port, id, reg::FAULT, 1, timeout)? != [status::OK] {
        return Err("fault after turn reset; torque remains off".into());
    }
    Ok(
        serde_json::json!({"event":"turn_reset_verified","id":id,"before_raw":original,"after_raw":position,"phase_difference_counts":phase_distance(original,position),"configuration_unchanged":true,"torque":torque::DISABLED,"request":hex(&packet),"raw_rx":raw_rx}),
    )
}

struct HoldBus<'a> {
    port: &'a mut dyn SerialPort,
    timeout: Duration,
}
impl hold::Bus for HoldBus<'_> {
    fn read(&mut self, id: u8, address: u8, count: u8) -> Result<Vec<u8>, Box<dyn Error>> {
        read_checked(self.port, id, address, count, self.timeout)
    }
    fn write(&mut self, id: u8, address: u8, bytes: &[u8]) -> Result<(), Box<dyn Error>> {
        write_checked(self.port, id, address, bytes, self.timeout)
    }
}

impl rebase::RebaseBus for HoldBus<'_> {
    fn center_here(&mut self, id: u8) -> Result<String, Box<dyn Error>> {
        let request = rebase_center_packet(id);
        let (status, _, raw_rx) = transact(self.port, id, &request, 0, self.timeout)?;
        if status != status::OK {
            return Err(format!(
                "ID {id}: coordinate calibration status {status}; raw_rx={raw_rx}"
            )
            .into());
        }
        Ok(raw_rx)
    }
}

#[cfg(target_os = "linux")]
static HOLD_STOP: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
#[cfg(target_os = "linux")]
extern "C" fn stop_hold(_: libc::c_int) {
    HOLD_STOP.store(true, std::sync::atomic::Ordering::SeqCst);
}
#[cfg(target_os = "linux")]
fn run_hold(
    port: &mut dyn SerialPort,
    ids: &[u8],
    duration: Option<Duration>,
    review: bool,
    multiturn: bool,
    recall: &[u16],
    timeout: Duration,
) -> Result<(), Box<dyn Error>> {
    use std::io::Write;
    for signal in [libc::SIGINT, libc::SIGTERM, libc::SIGHUP] {
        if unsafe { libc::signal(signal, stop_hold as *const () as libc::sighandler_t) }
            == libc::SIG_ERR
        {
            return Err(std::io::Error::last_os_error().into());
        }
    }
    let supervisor = if duration.is_none() {
        Some(supervisor::Supervisor::connect()?)
    } else {
        None
    };
    let stop = || {
        HOLD_STOP.load(std::sync::atomic::Ordering::SeqCst)
            || supervisor.as_ref().is_some_and(|s| !s.connected())
    };
    let emit = |event| -> Result<(), Box<dyn Error>> {
        let mut output = std::io::stdout().lock();
        writeln!(output, "{event}")?;
        output.flush()?;
        Ok(())
    };
    let next_command = || supervisor.as_ref().and_then(|s| s.take_command());
    let controls = supervisor
        .as_ref()
        .map(|_| &next_command as &dyn Fn() -> Option<hold::AxisCommand>);
    let mut raw = HoldBus { port, timeout };
    if review {
        let mut bus = encoder_review::ReviewBus::new(raw, true, stop, emit);
        emit(encoder_review::hold_policy(true, HOLD_REVIEW))?;
        if multiturn {
            return hold::run_calibration(&mut bus, ids, recall, stop, controls, emit);
        }
        hold::run_to(&mut bus, ids, duration, recall, stop, controls, emit)
    } else {
        hold::run_to(&mut raw, ids, duration, &[], stop, controls, emit)
    }
}
#[cfg(not(target_os = "linux"))]
fn run_hold(
    _: &mut dyn SerialPort,
    _: &[u8],
    _: Option<Duration>,
    _: bool,
    _: bool,
    _: &[u16],
    _: Duration,
) -> Result<(), Box<dyn Error>> {
    Err("current-pose hold currently requires Linux signal handling; run the AX build".into())
}

#[cfg(target_os = "linux")]
fn run_cycle(
    port: &mut dyn SerialPort,
    plan: Option<&cycle::Plan>,
    sequence: Option<&cycle::Sequence>,
    stay_standing: bool,
    profile: cycle::SequenceProfile,
    speed: f64,
    smooth: bool,
    encoder_review_enabled: bool,
    timeout: Duration,
) -> Result<(), Box<dyn Error>> {
    use std::io::Write;
    for signal in [libc::SIGINT, libc::SIGTERM, libc::SIGHUP] {
        if unsafe { libc::signal(signal, stop_hold as *const () as libc::sighandler_t) }
            == libc::SIG_ERR
        {
            return Err(std::io::Error::last_os_error().into());
        }
    }
    if stay_standing {
        // The launcher owns this process. A launcher crash must request the same
        // handled release as Ctrl+C; this is not a hardware watchdog.
        let parent = unsafe { libc::getppid() };
        if unsafe { libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM) } != 0 {
            return Err(std::io::Error::last_os_error().into());
        }
        if parent == 1 || unsafe { libc::getppid() } != parent {
            HOLD_STOP.store(true, std::sync::atomic::Ordering::SeqCst);
        }
    }
    let bus = robotd::linux_i2c::I2cDevice::open(std::path::Path::new("/dev/i2c-0"), 0x6a)?;
    let mut imu = axeva_core::qmi8658::Qmi8658::new(bus);
    imu.configure()?;
    let output = std::cell::RefCell::new(std::io::stdout().lock());
    let raw_bus = HoldBus {
        port,
        timeout: timeout.min(Duration::from_millis(50)),
    };
    let sense = || Ok(imu.sample(Duration::from_millis(30))?);
    let stop = || HOLD_STOP.load(std::sync::atomic::Ordering::SeqCst);
    let write_event = |event| -> Result<(), Box<dyn Error>> {
        let mut output = output.borrow_mut();
        writeln!(output, "{event}")?;
        output.flush()?;
        Ok(())
    };
    let mut emit = write_event;
    let mut bus =
        encoder_review::ReviewBus::new(raw_bus, encoder_review_enabled, stop, write_event);
    emit(encoder_review::policy(
        encoder_review_enabled,
        POSE_PAIR_REVIEW,
    ))?;
    if let Some(sequence) = sequence {
        if profile == cycle::SequenceProfile::Default {
            if stay_standing {
                cycle::run_standing_sequence(&mut bus, sequence, sense, stop, emit)
            } else {
                cycle::run_sequence(&mut bus, sequence, sense, stop, emit)
            }
        } else {
            cycle::run_profiled_sequence_with_motion(
                &mut bus,
                sequence,
                profile,
                speed,
                smooth,
                stay_standing,
                sense,
                stop,
                emit,
            )
        }
    } else {
        cycle::run(
            &mut bus,
            plan.ok_or("missing cycle plan")?,
            sense,
            stop,
            emit,
        )
    }
}
#[cfg(not(target_os = "linux"))]
fn run_cycle(
    _: &mut dyn SerialPort,
    _: Option<&cycle::Plan>,
    _: Option<&cycle::Sequence>,
    _: bool,
    _: cycle::SequenceProfile,
    _: f64,
    _: bool,
    _: bool,
    _: Duration,
) -> Result<(), Box<dyn Error>> {
    Err("pose cycle requires Linux I2C and signal handling; run the AX build".into())
}

fn parse_supported_speed(value: &str) -> Result<f64, String> {
    let speed = value
        .parse::<f64>()
        .map_err(|_| "speed must be a number".to_owned())?;
    cycle::validate_motion(cycle::SequenceProfile::SupportedPosePair, speed, true)
        .map_err(|e| e.to_string())?;
    Ok(speed)
}

fn run(args: Args) -> Result<(), Box<dyn Error>> {
    let profile = if args.supported_pose_pair {
        if args.pose_sequence.is_none() {
            return Err("--supported-pose-pair requires --pose-sequence".into());
        }
        cycle::SequenceProfile::SupportedPosePair
    } else {
        cycle::SequenceProfile::Default
    };
    let speed = args.supported_speed.unwrap_or(1.0);
    let smooth = profile == cycle::SequenceProfile::SupportedPosePair;
    cycle::validate_motion(profile, speed, smooth)?;
    if args.stay_standing && args.pose_sequence.is_none() {
        return Err("--stay-standing requires --pose-sequence".into());
    }
    let cycle_plan = args
        .pose_cycle
        .as_ref()
        .map(|path| -> Result<cycle::Plan, Box<dyn Error>> {
            let plan: cycle::Plan = serde_json::from_str(&std::fs::read_to_string(path)?)?;
            plan.validate()?;
            Ok(plan)
        })
        .transpose()?;
    let sequence = args
        .pose_sequence
        .as_ref()
        .map(|path| -> Result<cycle::Sequence, Box<dyn Error>> {
            let sequence: cycle::Sequence = serde_json::from_str(&std::fs::read_to_string(path)?)?;
            if profile == cycle::SequenceProfile::Default {
                sequence.plans()?;
            } else {
                sequence.plans_with_profile(profile)?;
            }
            if args.stay_standing && sequence.return_path.is_some() {
                return Err("pinned return path requires a finite cycle".into());
            }
            Ok(sequence)
        })
        .transpose()?;
    if !args.hold_current.is_empty() {
        hold::validate_ids(&args.hold_current)?;
        hold::validate_recall(
            &args.hold_current,
            &args.hold_recall_positions,
            args.hold_calibration_multiturn,
        )?;
    }
    if !args.release.is_empty() {
        hold::validate_ids(&args.release)?;
    }
    if args.id > servo::MAX_UNICAST_ID {
        return Err("servo ID must be in 0..=253; broadcast is not supported".into());
    }
    if args.set_id == Some(args.id) {
        return Err("old and new IDs must differ".into());
    }
    let ping = ping_packet(args.id);
    let position = read_packet(args.id, reg::PRESENT_POSITION, servo::WORD_BYTES);
    if args.dry_run {
        if let Some(sequence) = &sequence {
            println!(
                "{}",
                serde_json::json!({"dry_run":true,"profile":cycle::motion_description(profile,speed,smooth),"pose_sequence":sequence, "stay_standing":args.stay_standing, "encoder_review":encoder_review::policy(args.supported_encoder_review, POSE_PAIR_REVIEW),
                "finish":if args.stay_standing {"hold until signal or fault; release without return"} else {"timed dwell, return, release"},
                "policy":"explicit profile bounds; continuous feedback and IMU guards; see profile and finish"})
            );
            return Ok(());
        }
        if args.rebase_current_to_center {
            println!(
                "{}",
                serde_json::json!({"dry_run":true,"id":args.id,"packet":hex(&rebase_center_packet(args.id)),"policy":"explicit offset calibration to current position=2048; may persist; never enables torque; backup and verified coordinate translation required"})
            );
            return Ok(());
        }
        if let Some(plan) = &cycle_plan {
            println!(
                "{}",
                serde_json::json!({"dry_run":true,"pose_cycle":plan,
                "policy":"capture exact start; max 128 counts total, 2 per step, 50 counts/s; feedback and IMU guarded; return then release"})
            );
            return Ok(());
        }
        if args.reset_turns {
            println!(
                "{}",
                serde_json::json!({"id":args.id,"reset_turns_packet":hex(&reset_turns_packet(args.id)),"dry_run":true,"policy":"torque remains off; snapshot configuration; verify unchanged parameters and physical phase"})
            );
            return Ok(());
        }
        if !args.hold_current.is_empty() || !args.release.is_empty() {
            println!(
                "{}",
                serde_json::json!({"hold_current_ids":args.hold_current,"hold_ms":args.hold_ms,"hold_supervised":args.hold_supervised,"recall_positions":args.hold_recall_positions,"calibration_multiturn":args.hold_calibration_multiturn,"encoder_review":encoder_review::hold_policy(args.hold_encoder_review, HOLD_REVIEW),"release_ids":args.release,"dry_run":true,"policy":"preload captured positions; supervised holds require live stdin heartbeat; release on completion/error/signal"})
            );
            return Ok(());
        }
        if args.scan {
            println!("read-only PING scan: IDs 0..=253, 40 ms maximum per ID");
            return Ok(());
        }
        println!("candidate SCS PING: {}", hex(&ping));
        if args.read_position {
            println!("candidate SCS READ position: {}", hex(&position));
        }
        if args.inspect {
            for &(address, count, name) in INSPECT_RANGES {
                println!("{name}: {}", hex(&read_packet(args.id, address, count)));
            }
        }
        if let Some(new_id) = args.set_id {
            println!(
                "isolated-servo ID change: {} -> {new_id}; unlock, write ID once, re-lock, then power-cycle verify",
                args.id
            );
        }
        if let Some(steps) = args.nudge_steps {
            println!(
                "guarded nudge: {steps} counts toward 2048 after live preflight; then torque off"
            );
        }
        return Ok(());
    }

    let mut rebase_log = args
        .rebase_log
        .as_ref()
        .map(|path| {
            let file = std::fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(path)?;
            // Persist the new filename as well as each event before calibration.
            let parent = path
                .parent()
                .filter(|p| !p.as_os_str().is_empty())
                .unwrap_or_else(|| std::path::Path::new("."));
            std::fs::File::open(parent)?.sync_all()?;
            Ok::<_, std::io::Error>(file)
        })
        .transpose()?;
    let path = args
        .port
        .ok_or("--port is required unless --dry-run is set")?;
    #[cfg(target_os = "linux")]
    if let Some(index) = path
        .strip_prefix("/dev/ttyS")
        .and_then(|s| s.parse::<u16>().ok())
    {
        if let Ok(state) = std::fs::read_to_string("/proc/tty/driver/serial") {
            let prefix = format!("{index}:");
            if state
                .lines()
                .any(|line| line.starts_with(&prefix) && line.contains("uart:unknown"))
            {
                return Err(format!("{path} has no registered UART controller; check the live device-tree status and pinmux before probing").into());
            }
        }
    }
    let mut port = serialport::new(&path, args.baud)
        .data_bits(DataBits::Eight)
        .parity(Parity::None)
        .stop_bits(StopBits::One)
        .timeout(Duration::from_millis(20))
        .open()?;
    let timeout = Duration::from_millis(args.timeout_ms.get());
    if args.rebase_current_to_center {
        use std::io::Write;
        let mut output = std::io::stdout().lock();
        return rebase::run(
            &mut HoldBus {
                port: &mut *port,
                timeout: timeout.min(Duration::from_millis(100)),
            },
            args.id,
            |event| {
                let file = rebase_log.as_mut().ok_or("--rebase-log is required")?;
                writeln!(file, "{event}")?;
                file.sync_all()?;
                writeln!(output, "{event}")?;
                output.flush()?;
                Ok(())
            },
        );
    }
    if cycle_plan.is_some() || sequence.is_some() {
        return run_cycle(
            &mut *port,
            cycle_plan.as_ref(),
            sequence.as_ref(),
            args.stay_standing,
            profile,
            speed,
            smooth,
            args.supported_encoder_review,
            timeout,
        );
    }
    if args.reset_turns {
        println!(
            "{}",
            reset_turns(&mut *port, args.id, timeout.min(Duration::from_millis(300)))?
        );
        return Ok(());
    }
    if !args.release.is_empty() {
        hold::release(
            &mut HoldBus {
                port: &mut *port,
                timeout: timeout.min(Duration::from_millis(300)),
            },
            &args.release,
        )?;
        println!(
            "{}",
            serde_json::json!({"event":"released","ids":args.release,"torque_off_confirmed":true})
        );
        return Ok(());
    }
    if !args.hold_current.is_empty() {
        return run_hold(
            &mut *port,
            &args.hold_current,
            args.hold_ms.map(Duration::from_millis),
            args.hold_encoder_review,
            args.hold_calibration_multiturn,
            &args.hold_recall_positions,
            timeout.min(Duration::from_millis(300)),
        );
    }
    if args.scan {
        let per_id = timeout.min(Duration::from_millis(40));
        let mut found = Vec::new();
        let mut missing = 0;
        for id in 0..=servo::MAX_UNICAST_ID {
            let request = ping_packet(id);
            match transact(&mut *port, id, &request, 0, per_id) {
                Ok((status, _, raw_rx)) => found.push(serde_json::json!({
                    "id": id, "status": status, "raw_rx": raw_rx,
                })),
                Err(error) if error.to_string().starts_with("no valid reply") => missing += 1,
                Err(error) => return Err(format!("PING ID {id} failed: {error}").into()),
            }
        }
        println!(
            "{}",
            serde_json::json!({
                "port": path, "baud": args.baud, "scanned": u16::from(servo::MAX_UNICAST_ID) + 1,
                "missing": missing, "found": found,
            })
        );
        return Ok(());
    }
    let (ping_status, _, ping_raw) = transact(&mut *port, args.id, &ping, 0, timeout)?;
    let mut result = serde_json::json!({
        "port": path,
        "baud": args.baud,
        "id": args.id,
        "ping_status": ping_status,
        "ping_raw_rx": ping_raw,
    });
    if args.read_position {
        if ping_status != 0 {
            return Err(format!(
                "PING returned nonzero status {ping_status}; not reading position"
            )
            .into());
        }
        let (read_status, params, read_raw) = transact(&mut *port, args.id, &position, 2, timeout)?;
        if read_status != 0 {
            return Err(format!("position READ returned nonzero status {read_status}").into());
        }
        let position_raw = u16::from_le_bytes([params[0], params[1]]);
        result["read_status"] = read_status.into();
        result["position_raw"] = position_raw.into();
        result["read_raw_rx"] = read_raw.into();
    }
    if args.inspect {
        if ping_status != 0 {
            return Err(
                format!("PING returned nonzero status {ping_status}; not inspecting").into(),
            );
        }
        let mut inspected = Vec::new();
        for &(address, count, name) in INSPECT_RANGES {
            let request = read_packet(args.id, address, count);
            let (status, bytes, raw_rx) =
                transact(&mut *port, args.id, &request, usize::from(count), timeout)?;
            if status != status::OK {
                return Err(format!("READ at 0x{address:02X} returned status {status}").into());
            }
            inspected.push(serde_json::json!({
                "name": name,
                "address": format!("0x{address:02X}"),
                "bytes": bytes,
                "raw_rx": raw_rx,
            }));
        }
        result["inspect"] = inspected.into();
    }
    if let Some(new_id) = args.set_id {
        if ping_status != 0 {
            return Err(format!("PING returned status {ping_status}; ID change refused").into());
        }
        result["id_change"] = change_id(&mut *port, args.id, new_id, timeout)?;
    }
    if let Some(steps) = args.nudge_steps {
        if ping_status != 0 {
            return Err(format!("PING returned status {ping_status}; nudge refused").into());
        }
        result["nudge"] = nudge(&mut *port, args.id, steps, timeout)?;
    }
    println!("{result}");
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    run(Args::parse())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn encoder_review_is_default_off_and_supported_finite_only() {
        assert!(
            !Args::try_parse_from(["servo-probe"])
                .unwrap()
                .supported_encoder_review
        );
        for extra in [
            vec![],
            vec!["--pose-sequence", "a.json"],
            vec![
                "--pose-sequence",
                "a.json",
                "--supported-pose-pair",
                "--stay-standing",
            ],
        ] {
            let mut args = vec!["servo-probe", "--supported-encoder-review"];
            args.extend(extra);
            assert!(Args::try_parse_from(args).is_err());
        }
        let args = Args::try_parse_from([
            "servo-probe",
            "--pose-sequence",
            "a.json",
            "--supported-pose-pair",
            "--supported-encoder-review",
            "--dry-run",
        ])
        .unwrap();
        assert!(args.supported_encoder_review);
    }
    #[test]
    fn supported_profile_is_explicit_and_sequence_only() {
        assert!(Args::try_parse_from(["servo-probe", "--supported-pose-pair"]).is_err());
        assert!(
            Args::try_parse_from([
                "servo-probe",
                "--pose-cycle",
                "a.json",
                "--supported-pose-pair"
            ])
            .is_err()
        );
        let args = Args::try_parse_from(["servo-probe", "--pose-sequence", "a.json"]).unwrap();
        assert!(!args.supported_pose_pair);
        for flag in ["--dry-run", "--stay-standing"] {
            let args = Args::try_parse_from([
                "servo-probe",
                "--pose-sequence",
                "a.json",
                "--supported-pose-pair",
                flag,
            ])
            .unwrap();
            assert!(args.supported_pose_pair);
        }
        assert!(
            Args::try_parse_from([
                "servo-probe",
                "--pose-sequence",
                "a.json",
                "--supported-pose-pair",
                "--release",
                "10"
            ])
            .is_err()
        );
    }
    #[test]
    fn pose_cycle_cannot_be_combined_with_other_hardware_operations() {
        for extra in ["--scan", "--read-position", "--inspect", "--reset-turns"] {
            assert!(
                Args::try_parse_from(["servo-probe", "--pose-cycle", "pose.json", extra]).is_err()
            );
        }
        assert!(
            Args::try_parse_from([
                "servo-probe",
                "--pose-cycle",
                "pose.json",
                "--hold-current",
                "10",
                "--hold-ms",
                "1000"
            ])
            .is_err()
        );
        assert!(
            Args::try_parse_from(["servo-probe", "--pose-cycle", "pose.json", "--dry-run"]).is_ok()
        );
    }

    #[test]
    fn speed_option_is_bounded_finite_and_supported_only() {
        assert!(Args::try_parse_from(["servo-probe", "--supported-speed", "1.25"]).is_err());
        for speed in [
            "1", "1.25", "1.5", "2", "2.5", "3", "4", "5", "6", "7", "7.5", "8", "10", "12",
            "15.5", "16",
        ] {
            let args = Args::try_parse_from([
                "servo-probe",
                "--pose-sequence",
                "x",
                "--supported-pose-pair",
                "--supported-speed",
                speed,
            ])
            .unwrap();
            assert_eq!(args.supported_speed, Some(speed.parse::<f64>().unwrap()));
        }
        for speed in ["0", "-1", "0.99", "32.01", "NaN", "inf", "-inf", "fast"] {
            assert!(
                Args::try_parse_from([
                    "servo-probe",
                    "--pose-sequence",
                    "x",
                    "--supported-pose-pair",
                    "--supported-speed",
                    speed
                ])
                .is_err()
            );
        }
        let args = Args::try_parse_from([
            "servo-probe",
            "--pose-sequence",
            "x",
            "--supported-pose-pair",
        ])
        .unwrap();
        assert_eq!(args.supported_speed, None);
    }

    #[test]
    fn supported_cli_always_smooth_and_removed_flag_is_rejected() {
        assert!(
            Args::try_parse_from([
                "servo-probe",
                "--pose-sequence",
                "x",
                "--supported-pose-pair",
                "--supported-smooth"
            ])
            .is_err()
        );
        for speed in ["1", "16", "32"] {
            let args = Args::try_parse_from([
                "servo-probe",
                "--pose-sequence",
                "absent",
                "--supported-pose-pair",
                "--supported-speed",
                speed,
            ])
            .unwrap();
            let profile = cycle::SequenceProfile::SupportedPosePair;
            let value = cycle::motion_description(profile, args.supported_speed.unwrap(), true);
            assert_eq!(value["smooth"], true);
            assert_eq!(value["max_step_counts"], 8);
            assert_eq!(value["minimum_segment_ms"], 0);
            // Speed32 is accepted and gets as far as reading the missing plan, never hardware.
            assert!(!run(args).unwrap_err().to_string().contains("speed"));
        }
    }

    #[test]
    fn removed_gain_options_are_rejected_before_hardware_access() {
        for flag in [
            "--supported-hip-kp",
            "--left-hip-kp",
            "--right-hip-kp",
            "--left-knee-kp",
            "--right-knee-kp",
            "--ankle-kp",
        ] {
            for hold in [false, true] {
                let mut args = vec![
                    "servo-probe",
                    "--pose-sequence",
                    "missing",
                    "--supported-pose-pair",
                    flag,
                    "36",
                ];
                if hold {
                    args.push("--stay-standing");
                }
                let error = Args::try_parse_from(args).unwrap_err();
                assert_eq!(error.kind(), clap::error::ErrorKind::UnknownArgument);
            }
        }
    }

    #[test]
    fn persistent_standing_requires_explicit_sequence() {
        assert!(Args::try_parse_from(["servo-probe", "--stay-standing"]).is_err());
        assert!(
            Args::try_parse_from(["servo-probe", "--pose-cycle", "x", "--stay-standing"]).is_err()
        );
        assert!(
            Args::try_parse_from([
                "servo-probe",
                "--pose-sequence",
                "x",
                "--stay-standing",
                "--release",
                "10"
            ])
            .is_err()
        );
        let args = Args::try_parse_from([
            "servo-probe",
            "--pose-sequence",
            "x",
            "--stay-standing",
            "--dry-run",
        ])
        .unwrap();
        assert!(args.stay_standing);
        assert!(
            !Args::try_parse_from(["servo-probe", "--pose-sequence", "x"])
                .unwrap()
                .stay_standing
        );
    }
    #[test]
    fn sequence_cli_is_explicit_and_exclusive() {
        for extra in ["--scan", "--inspect", "--reset-turns", "--read-position"] {
            assert!(
                Args::try_parse_from(["servo-probe", "--pose-sequence", "path.json", extra])
                    .is_err()
            );
        }
        assert!(
            Args::try_parse_from([
                "servo-probe",
                "--pose-sequence",
                "path.json",
                "--pose-cycle",
                "cycle.json"
            ])
            .is_err()
        );
        assert!(
            Args::try_parse_from([
                "servo-probe",
                "--pose-sequence",
                "path.json",
                "--rebase-current-to-center",
                "--rebase-log",
                "backup.json"
            ])
            .is_err()
        );
        assert!(
            Args::try_parse_from(["servo-probe", "--pose-sequence", "path.json", "--dry-run"])
                .is_ok()
        );
    }

    #[test]
    fn turn_reset_is_distinct_from_factory_reset_and_phase_check_is_circular() {
        assert_eq!(reset_turns_packet(1), [0xff, 0xff, 1, 2, 0x0a, 0xf2]);
        assert_eq!(reset_turns_packet(14), [0xff, 0xff, 14, 2, 0x0a, 0xe5]);
        assert_eq!(feedback_phase(0x8002), 4094);
        assert_eq!(phase_distance(0x8002, 4094), 0);
        assert_eq!(phase_distance(4252, 156), 0);
        assert_eq!(phase_distance(4095, 0), 1);
        assert!(
            Args::try_parse_from(["servo-probe", "--reset-turns", "--nudge-steps", "8"]).is_err()
        );
        assert!(
            Args::try_parse_from([
                "servo-probe",
                "--reset-turns",
                "--hold-current",
                "10",
                "--hold-ms",
                "1000"
            ])
            .is_err()
        );
        assert!(
            run(
                Args::try_parse_from(["servo-probe", "--dry-run", "--id", "14", "--reset-turns"])
                    .unwrap()
            )
            .is_ok()
        );
    }

    #[test]
    fn calibration_dry_run_rejects_wrong_axis_set_and_noncanonical_saved_goals() {
        let ids = "10,11,12,13,14,30,31,32,33,20,21,22,23,24";
        for (axes, goals) in [("10", None), (ids, Some("32768,0,0,0,0,0,0,0,0,0,0,0,0,0"))] {
            let mut argv = vec![
                "servo-probe",
                "--dry-run",
                "--hold-current",
                axes,
                "--hold-supervised",
                "--hold-encoder-review",
                "--hold-calibration-multiturn",
            ];
            if let Some(words) = goals {
                argv.extend(["--hold-recall-positions", words]);
            }
            assert!(run(Args::try_parse_from(argv).unwrap()).is_err());
        }
    }

    #[test]
    fn hold_cli_is_explicit_bounded_and_exclusive() {
        let supervised = Args::try_parse_from([
            "servo-probe",
            "--hold-current",
            "10",
            "--hold-supervised",
            "--dry-run",
        ])
        .unwrap();
        assert!(supervised.hold_supervised && supervised.hold_ms.is_none());
        assert!(run(supervised).is_ok());
        for args in [
            vec!["servo-probe", "--hold-current", "10,20"],
            vec!["servo-probe", "--hold-supervised"],
            vec![
                "servo-probe",
                "--hold-current",
                "10",
                "--hold-ms",
                "1000",
                "--hold-supervised",
            ],
            vec!["servo-probe", "--hold-encoder-review"],
            vec![
                "servo-probe",
                "--hold-current",
                "10",
                "--hold-ms",
                "1000",
                "--hold-encoder-review",
            ],
            vec!["servo-probe", "--hold-ms", "20000"],
            vec!["servo-probe", "--hold-current", "10", "--hold-ms", "60001"],
            vec![
                "servo-probe",
                "--hold-current",
                "10",
                "--hold-ms",
                "20000",
                "--nudge-steps",
                "8",
            ],
            vec!["servo-probe", "--release", "10", "--scan"],
        ] {
            assert!(Args::try_parse_from(args).is_err());
        }
        let args = Args::try_parse_from([
            "servo-probe",
            "--dry-run",
            "--hold-current",
            "10,20",
            "--hold-ms",
            "20000",
        ])
        .unwrap();
        assert!(run(args).is_ok());
        let args =
            Args::try_parse_from(["servo-probe", "--dry-run", "--release", "10,20"]).unwrap();
        assert!(run(args).is_ok());
    }

    #[test]
    fn coordinate_calibration_is_distinct_and_exclusive() {
        assert_eq!(rebase_center_packet(1), [0xff, 0xff, 1, 2, 0x0b, 0xf1]);
        assert_ne!(rebase_center_packet(1), reset_turns_packet(1));
        for flag in ["--scan", "--reset-turns", "--read-position"] {
            assert!(
                Args::try_parse_from([
                    "servo-probe",
                    "--rebase-current-to-center",
                    "--rebase-log",
                    "not-created-in-dry-run.jsonl",
                    flag,
                ])
                .is_err()
            );
        }
        assert!(
            run(Args::try_parse_from([
                "servo-probe",
                "--dry-run",
                "--rebase-current-to-center",
                "--rebase-log",
                "not-created-in-dry-run.jsonl",
                "--id",
                "13"
            ])
            .unwrap())
            .is_ok()
        );
    }

    #[test]
    fn documented_id_one_packets_and_replies() {
        let ping = ping_packet(1);
        assert_eq!(ping, [0xff, 0xff, 1, 2, 1, 0xfb]);
        assert_eq!(
            find_reply(&[0xff, 0xff, 1, 2, 0, 0xfc], 1, &ping, 0),
            Some((0, vec![]))
        );
        let read = read_packet(1, 0x38, 2);
        assert_eq!(read, [0xff, 0xff, 1, 4, 2, 0x38, 2, 0xbe]);
        assert_eq!(
            find_reply(&[0xff, 0xff, 1, 4, 0, 0x18, 0x05, 0xdd], 1, &read, 2),
            Some((0, vec![0x18, 0x05]))
        );
    }

    #[test]
    fn candidate_inspection_packets_are_read_only() {
        for &(address, count, _) in INSPECT_RANGES {
            let packet = read_packet(1, address, count);
            assert_eq!(packet[4], 2);
            assert_eq!(packet[5], address);
            assert_eq!(packet[6], count);
            assert_eq!(packet[7], checksum(&packet[2..7]));
        }
    }

    #[test]
    fn echo_noise_and_corrupt_frames_are_not_accepted() {
        let ping = ping_packet(1);
        let mut raw = vec![0x12];
        raw.extend_from_slice(&ping);
        raw.extend_from_slice(&[0xff, 0xff, 2, 2, 0, 0xfb]);
        raw.extend_from_slice(&[0xff, 0xff, 1, 2, 0, 0]);
        assert_eq!(find_reply(&raw, 1, &ping, 0), None);
        raw.extend_from_slice(&[0xff, 0xff, 1, 2, 0, 0xfc]);
        assert_eq!(find_reply(&raw, 1, &ping, 0), Some((0, vec![])));
    }

    #[test]
    fn nudge_is_small_and_inward_and_write_packet_is_exact() {
        assert_eq!(inward_target(3368, 8, 0, 4095).unwrap(), 3360);
        assert_eq!(inward_target(1000, 8, 0, 4095).unwrap(), 1008);
        assert!(inward_target(4090, 8, 0, 4095).is_err());
        assert!(inward_target(3005, 8, 3000, 3010).is_err());
        assert_eq!(inward_target(3356, 40, 0, 4095).unwrap(), 3316);
        assert!(inward_target(3368, 51, 0, 4095).is_err());
        assert_eq!(
            write_packet(1, 0x28, &[0]),
            [0xff, 0xff, 1, 4, 3, 0x28, 0, 0xcf]
        );
    }

    #[test]
    fn scan_cannot_be_combined_with_motion() {
        assert!(Args::try_parse_from(["servo-probe", "--scan", "--nudge-steps", "8"]).is_err());
        assert!(Args::try_parse_from(["servo-probe", "--dry-run", "--scan"]).is_ok());
    }

    #[test]
    fn id_change_packets_and_cli_are_bounded() {
        assert_eq!(
            write_packet(1, 0x37, &[0]),
            [0xff, 0xff, 1, 4, 3, 0x37, 0, 0xc0]
        );
        assert_eq!(
            write_packet(1, 0x05, &[30]),
            [0xff, 0xff, 1, 4, 3, 5, 30, 0xd4]
        );
        assert_eq!(
            write_packet(30, 0x37, &[1]),
            [0xff, 0xff, 30, 4, 3, 0x37, 1, 0xa2]
        );
        assert!(Args::try_parse_from(["servo-probe", "--set-id", "254"]).is_err());
        let same = Args::try_parse_from(["servo-probe", "--dry-run", "--set-id", "1"]).unwrap();
        assert!(run(same).is_err());
        assert!(Args::try_parse_from(["servo-probe", "--set-id", "30", "--scan"]).is_err());
        assert!(
            Args::try_parse_from(["servo-probe", "--set-id", "30", "--nudge-steps", "8"]).is_err()
        );
    }

    #[test]
    fn invalid_id_and_missing_port_are_rejected_without_opening_hardware() {
        let args = Args::try_parse_from(["servo-probe", "--dry-run", "--id", "254"]).unwrap();
        assert!(run(args).is_err());
        let args = Args::try_parse_from(["servo-probe"]).unwrap();
        assert!(run(args).is_err());
    }
}

use clap::Parser;
use serialport::{ClearBuffer, DataBits, Parity, SerialPort, StopBits};
use std::{
    error::Error,
    num::NonZeroU64,
    thread,
    time::{Duration, Instant},
};

/// Single-servo SCS-family diagnostic. Motion requires an explicit --nudge-steps flag.
#[derive(Debug, Parser)]
#[command(about = "Read-only servo probe by default; explicit guarded one-shot nudge")]
struct Args {
    /// Serial port, for example /dev/cu.wchusbserial1310 on macOS.
    #[arg(long)]
    port: Option<String>,
    /// Servo ID; the documented factory default is 1.
    #[arg(long, default_value_t = 1)]
    id: u8,
    /// Baud rate; the documented factory default is 1000000.
    #[arg(long, default_value_t = 1_000_000)]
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
    #[arg(long, value_parser = clap::value_parser!(u8).range(0..=253), conflicts_with_all = ["scan", "nudge_steps", "inspect", "read_position"])]
    set_id: Option<u8>,
    /// Move once by 1..=50 counts toward center, then turn torque off.
    #[arg(long, value_parser = clap::value_parser!(u8).range(1..=50))]
    nudge_steps: Option<u8>,
    /// Print request packets without opening a serial port.
    #[arg(long)]
    dry_run: bool,
}

fn checksum(bytes: &[u8]) -> u8 {
    !bytes.iter().fold(0u8, |sum, byte| sum.wrapping_add(*byte))
}

fn ping_packet(id: u8) -> [u8; 6] {
    let mut packet = [0xff, 0xff, id, 2, 1, 0];
    packet[5] = checksum(&packet[2..5]);
    packet
}

fn read_packet(id: u8, address: u8, count: u8) -> [u8; 8] {
    let mut packet = [0xff, 0xff, id, 4, 2, address, count, 0];
    packet[7] = checksum(&packet[2..7]);
    packet
}

// These addresses come from the STS family table. Physical responses are
// evidence for further investigation, not proof of HD-1910 write semantics.
const INSPECT_RANGES: &[(u8, u8, &str)] = &[
    (0x00, 5, "candidate_firmware_identity"),
    (0x05, 4, "candidate_id_baud_reply"),
    (0x09, 4, "candidate_position_limits"),
    (0x21, 1, "candidate_mode"),
    (0x28, 1, "candidate_torque_enable"),
    (0x2a, 6, "candidate_target_block"),
    (0x30, 2, "candidate_torque_limit"),
    (0x37, 1, "candidate_eeprom_lock"),
    (0x38, 4, "candidate_position_speed"),
    (0x3e, 2, "candidate_voltage_temperature"),
    (0x41, 4, "candidate_status_moving_target"),
];

fn write_packet(id: u8, address: u8, data: &[u8]) -> Vec<u8> {
    let mut packet = vec![0xff, 0xff, id, (data.len() + 3) as u8, 3, address];
    packet.extend_from_slice(data);
    packet.push(checksum(&packet[2..]));
    packet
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
    let target = if position >= 2048 {
        position - u16::from(steps)
    } else {
        position + u16::from(steps)
    };
    if !(min..=max).contains(&target) {
        return Err("nudge target is outside device limits".into());
    }
    Ok(target)
}

fn find_reply(raw: &[u8], id: u8, sent: &[u8], param_count: usize) -> Option<(u8, Vec<u8>)> {
    let frame_size = param_count + 6;
    raw.windows(frame_size).find_map(|frame| {
        if frame[0..2] != [0xff, 0xff]
            || frame[2] != id
            || usize::from(frame[3]) != param_count + 2
            || frame == sent
            || frame[frame_size - 1] != checksum(&frame[2..frame_size - 1])
        {
            return None;
        }
        Some((frame[4], frame[5..frame_size - 1].to_vec()))
    })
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
    port.clear(ClearBuffer::Input)?;
    port.write_all(request)?;
    port.flush()?;

    let deadline = Instant::now() + timeout;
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
    let (status, bytes, _) = transact(port, id, &request, usize::from(count), timeout)?;
    if status != 0 {
        return Err(format!("READ 0x{address:02X} status {status}").into());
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
    let (status, _, _) = transact(port, id, &request, 0, timeout)?;
    if status != 0 {
        return Err(format!("WRITE 0x{address:02X} status {status}").into());
    }
    Ok(())
}

fn ping_checked(
    port: &mut dyn SerialPort,
    id: u8,
    timeout: Duration,
) -> Result<(), Box<dyn Error>> {
    let request = ping_packet(id);
    let (status, _, _) = transact(port, id, &request, 0, timeout)?;
    if status != 0 {
        return Err(format!("PING ID {id} status {status}").into());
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
    let current = read_checked(port, old_id, 0x05, 2, timeout)?;
    if current != [old_id, 0] {
        return Err(
            format!("unexpected ID/baud registers: {current:?}; expected [{old_id}, 0]").into(),
        );
    }
    if read_checked(port, old_id, 0x28, 1, timeout)? != [0] {
        return Err("torque is enabled; ID change refused".into());
    }
    if read_checked(port, old_id, 0x37, 1, timeout)? != [1] {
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
        write_checked(port, old_id, 0x37, &[0], timeout)?;
        if read_checked(port, old_id, 0x37, 1, timeout)? != [0] {
            return Err("EEPROM unlock readback mismatch".into());
        }
        // An ID-changing WRITE may answer under the new ID or not answer at all.
        // Send it exactly once, then discover the active ID; never retry blindly.
        let request = write_packet(old_id, 0x05, &[new_id]);
        port.clear(ClearBuffer::Input)?;
        port.write_all(&request)?;
        port.flush()?;
        thread::sleep(Duration::from_millis(80));
        ping_checked(port, new_id, timeout)?;
        if read_checked(port, new_id, 0x05, 2, timeout)? != [new_id, 0] {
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
        Some(id) => write_checked(port, id, 0x37, &[1], timeout).and_then(|()| {
            if read_checked(port, id, 0x37, 1, timeout)? == [1] {
                Ok(())
            } else {
                Err("EEPROM lock readback mismatch".into())
            }
        }),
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
    let bytes = read_checked(port, id, address, 2, timeout)?;
    Ok(u16::from_le_bytes([bytes[0], bytes[1]]))
}

fn nudge(
    port: &mut dyn SerialPort,
    id: u8,
    steps: u8,
    timeout: Duration,
) -> Result<serde_json::Value, Box<dyn Error>> {
    let mode = read_checked(port, id, 0x21, 1, timeout)?[0];
    if mode != 4 {
        return Err(format!("expected HD-1910 position-PD mode 4; found {mode}").into());
    }
    let torque = read_checked(port, id, 0x28, 1, timeout)?[0];
    if torque != 0 {
        return Err(format!("torque is already enabled ({torque}); refusing nudge").into());
    }
    let limits = read_checked(port, id, 0x09, 4, timeout)?;
    let min = u16::from_le_bytes([limits[0], limits[1]]);
    let max = u16::from_le_bytes([limits[2], limits[3]]);
    if min >= max || max > 4095 {
        return Err(format!("unexpected position limits {min}..{max}").into());
    }
    let fault = read_checked(port, id, 0x41, 1, timeout)?[0];
    if fault != 0 {
        return Err(format!("servo fault register is nonzero: 0x{fault:02X}").into());
    }
    let environment = read_checked(port, id, 0x3e, 2, timeout)?;
    let voltage_deci_v = environment[0];
    let temperature_c = environment[1];
    if !(40..=84).contains(&voltage_deci_v) || temperature_c > 60 {
        return Err(format!(
            "voltage/temperature preflight failed: {voltage_deci_v} dV, {temperature_c} C"
        )
        .into());
    }
    let first = read_u16(port, id, 0x38, timeout)?;
    thread::sleep(Duration::from_millis(60));
    let initial = read_u16(port, id, 0x38, timeout)?;
    if first > 4095 || initial > 4095 || first.abs_diff(initial) > 4 {
        return Err(format!("position not stable in single-turn range: {first}, {initial}").into());
    }
    let target = inward_target(initial, steps, min, max)?;
    // Preload a hold target while torque is off, then confirm it before enabling.
    write_checked(port, id, 0x2a, &initial.to_le_bytes(), timeout)?;
    let preload = read_u16(port, id, 0x2a, timeout)?;
    if preload != initial {
        return Err(format!("hold target readback {preload} != {initial}").into());
    }

    // Once torque-on may have been sent, always attempt torque-off on exit.
    let mut may_be_armed = false;
    let motion = (|| -> Result<serde_json::Value, Box<dyn Error>> {
        may_be_armed = true;
        write_checked(port, id, 0x28, &[1], timeout)?;
        if read_checked(port, id, 0x28, 1, timeout)? != [1] {
            return Err("torque-on readback mismatch".into());
        }
        write_checked(port, id, 0x2a, &target.to_le_bytes(), timeout)?;
        let commanded = read_u16(port, id, 0x2a, timeout)?;
        if commanded != target {
            return Err(format!("nudge target readback {commanded} != {target}").into());
        }
        let mut positions = Vec::new();
        for _ in 0..15 {
            thread::sleep(Duration::from_millis(40));
            let current = read_u16(port, id, 0x38, timeout)?;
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
        write_checked(port, id, 0x28, &[0], timeout).and_then(|()| {
            if read_checked(port, id, 0x28, 1, timeout)? == [0] {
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

fn run(args: Args) -> Result<(), Box<dyn Error>> {
    if args.id > 253 {
        return Err("servo ID must be in 0..=253; broadcast is not supported".into());
    }
    if args.set_id == Some(args.id) {
        return Err("old and new IDs must differ".into());
    }
    let ping = ping_packet(args.id);
    let position = read_packet(args.id, 0x38, 2);
    if args.dry_run {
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
    if args.scan {
        let per_id = timeout.min(Duration::from_millis(40));
        let mut found = Vec::new();
        let mut missing = 0;
        for id in 0..=253 {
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
                "port": path, "baud": args.baud, "scanned": 254,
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
            if status != 0 {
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

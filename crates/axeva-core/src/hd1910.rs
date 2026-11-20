//! HD-1910 wire definitions shared by the diagnostic/control tools.
//!
//! Addresses and encodings preserve the existing verified 3.46 diagnostic path;
//! they do not imply that every STS-family register is safe to write on HD-1910.
//! Transport, motion policy and safety thresholds belong to the caller. All
//! multi-byte register values used here are little-endian; signed telemetry uses
//! sign-magnitude, not two's complement. See docs/servo-protocol.md.

/// Absolute addresses on the servo bus (not offsets within a read response).
pub mod reg {
    pub const IDENTITY: u8 = 0x00;
    pub const ID: u8 = 0x05;
    pub const BAUD_RATE: u8 = 0x06;
    pub const MIN_POSITION: u8 = 0x09;
    pub const MAX_POSITION: u8 = 0x0b;
    pub const EEPROM_KP: u8 = 0x15;
    pub const EEPROM_KD: u8 = 0x16;
    pub const EEPROM_KI: u8 = 0x17;
    pub const POSITION_OFFSET: u8 = 0x1f;
    pub const MODE: u8 = 0x21;
    pub const TORQUE_ENABLE: u8 = 0x28;
    pub const GOAL_POSITION: u8 = 0x2a;
    pub const CURRENT_LIMIT: u8 = 0x2c;
    pub const TORQUE_LIMIT: u8 = 0x30;
    pub const RUNTIME_KP: u8 = 0x32;
    pub const RUNTIME_KD: u8 = 0x33;
    pub const RUNTIME_KI: u8 = 0x34;
    pub const EEPROM_LOCK: u8 = 0x37;
    pub const PRESENT_POSITION: u8 = 0x38;
    pub const PRESENT_SPEED: u8 = 0x3a;
    pub const PRESENT_LOAD: u8 = 0x3c;
    pub const VOLTAGE: u8 = 0x3e;
    pub const TEMPERATURE: u8 = 0x3f;
    pub const FAULT: u8 = 0x41;
    pub const PHASE_CURRENT: u8 = 0x45;
}

pub mod instruction {
    pub const PING: u8 = 0x01;
    pub const READ: u8 = 0x02;
    pub const WRITE: u8 = 0x03;
    pub const RESET_TURNS: u8 = 0x0a;
    pub const REBASE_CURRENT_TO_CENTER: u8 = 0x0b;
}
pub mod torque {
    pub const DISABLED: u8 = 0;
    pub const ENABLED: u8 = 1;
}
pub mod lock {
    pub const UNLOCKED: u8 = 0;
    pub const LOCKED: u8 = 1;
}
pub mod status {
    pub const OK: u8 = 0;
    /// Keep this as an exact status match, not a mask that accepts other faults.
    pub const MAGNETIC_ENCODER_ERROR: u8 = 0x02;
}
pub mod position {
    pub const MIN: u16 = 0;
    pub const CENTER: u16 = 2048;
    pub const MAX: u16 = 4095;
    pub const COUNTS_PER_TURN: u16 = 4096;
    pub const SIGN_BIT: u8 = 15;
}
pub const LOAD_SIGN_BIT: u8 = 10;
pub const CURRENT_SIGN_BIT: u8 = 15;
pub const DEFAULT_ID: u8 = 1;
pub const MAX_UNICAST_ID: u8 = 253;
pub const DEFAULT_BAUD: u32 = 1_000_000;
pub const BAUD_CODE_1_MBPS: u8 = 0;
pub const MODE_POSITION_PD: u8 = 4;
pub const WORD_BYTES: u8 = 2;
pub const PID_BYTES: u8 = 3;
pub const POSITION_LIMITS_BYTES: u8 = 4;
pub const ENVIRONMENT_BYTES: u8 = 2;

/// Observed identity/baseline required by the existing guarded write paths.
/// These are not universal defaults for other firmware versions or models.
pub mod verified {
    pub const IDENTITY: [u8; 5] = [3, 46, 0, 10, 31];
    pub const BASELINE_KP: u8 = 32;
    pub const BASELINE_KD: u8 = 40;
    pub const BASELINE_KI: u8 = 0;
    pub const BASELINE_PID: [u8; 3] = [BASELINE_KP, BASELINE_KD, BASELINE_KI];
}

/// Prefix read plus appended lock byte. LOCK_INDEX is an array index, NOT 0x28.
pub mod config {
    use super::reg;
    use std::ops::Range;
    pub const START: u8 = reg::IDENTITY;
    pub const PREFIX_BYTES: u8 = reg::TORQUE_ENABLE - START;
    pub const READ_CHUNK_BYTES: u8 = 8;
    pub const LOCK_INDEX: usize = PREFIX_BYTES as usize;
    pub const SNAPSHOT_BYTES: usize = LOCK_INDEX + 1;
    pub const IDENTITY: Range<usize> = reg::IDENTITY as usize..reg::ID as usize;
    pub const ID_BAUD: Range<usize> = reg::ID as usize..reg::BAUD_RATE as usize + 1;
    pub const EEPROM_PID: Range<usize> = reg::EEPROM_KP as usize..reg::EEPROM_KI as usize + 1;
    pub const POSITION_OFFSET: Range<usize> = reg::POSITION_OFFSET as usize..reg::MODE as usize;
    pub const MIN_POSITION: Range<usize> = reg::MIN_POSITION as usize..reg::MAX_POSITION as usize;
    pub const MAX_POSITION: Range<usize> =
        reg::MAX_POSITION as usize..reg::MAX_POSITION as usize + 2;
}

/// Indices within the contiguous runtime read starting at TORQUE_ENABLE.
/// Derive every index from its absolute address to avoid two independent maps.
pub mod feedback {
    use super::{WORD_BYTES, reg};
    use std::ops::Range;
    pub const START: u8 = reg::TORQUE_ENABLE;
    pub const BYTES: u8 = reg::PHASE_CURRENT + WORD_BYTES - START;
    const fn index(address: u8) -> usize {
        (address - START) as usize
    }
    pub const TORQUE: usize = index(reg::TORQUE_ENABLE);
    pub const GOAL_POSITION: usize = index(reg::GOAL_POSITION);
    pub const CURRENT_LIMIT: usize = index(reg::CURRENT_LIMIT);
    pub const TORQUE_LIMIT: usize = index(reg::TORQUE_LIMIT);
    pub const KP: usize = index(reg::RUNTIME_KP);
    pub const KD: usize = index(reg::RUNTIME_KD);
    pub const POSITION: usize = index(reg::PRESENT_POSITION);
    pub const LOAD: usize = index(reg::PRESENT_LOAD);
    pub const VOLTAGE: usize = index(reg::VOLTAGE);
    pub const TEMPERATURE: usize = index(reg::TEMPERATURE);
    pub const FAULT: usize = index(reg::FAULT);
    pub const PHASE_CURRENT: usize = index(reg::PHASE_CURRENT);
    pub const TORQUE_AND_ACCELERATION: Range<usize> = TORQUE..GOAL_POSITION;
    /// Includes current/speed/torque limits, PID, reserved bytes and EEPROM lock.
    pub const RUNTIME_CONFIGURATION: Range<usize> = CURRENT_LIMIT..POSITION;
}

/// Packet layout: header, ID, length, instruction/status, parameters, checksum.
mod frame {
    pub const HEADER: [u8; 2] = [0xff, 0xff];
    pub const ID: usize = HEADER.len();
    pub const LENGTH: usize = ID + 1;
    pub const CODE: usize = LENGTH + 1;
    pub const PARAMETERS: usize = CODE + 1;
    pub const CHECKSUM_BYTES: usize = 1;
    pub const OVERHEAD: usize = PARAMETERS + CHECKSUM_BYTES;
    /// Length counts instruction/status plus parameters plus checksum.
    pub const LENGTH_OVERHEAD: usize = 2;
    pub const READ_PARAMETERS: usize = 2; // Address and byte count.
    pub const WRITE_ADDRESS_BYTES: usize = 1;
}

pub fn checksum(bytes: &[u8]) -> u8 {
    !bytes.iter().fold(0u8, |sum, byte| sum.wrapping_add(*byte))
}
fn command_packet(id: u8, instruction: u8) -> [u8; frame::OVERHEAD] {
    let mut packet = [
        frame::HEADER[0],
        frame::HEADER[1],
        id,
        frame::LENGTH_OVERHEAD as u8,
        instruction,
        0,
    ];
    packet[frame::PARAMETERS] = checksum(&packet[frame::ID..frame::PARAMETERS]);
    packet
}
pub fn ping_packet(id: u8) -> [u8; frame::OVERHEAD] {
    command_packet(id, instruction::PING)
}
pub fn reset_turns_packet(id: u8) -> [u8; frame::OVERHEAD] {
    command_packet(id, instruction::RESET_TURNS)
}
pub fn rebase_center_packet(id: u8) -> [u8; frame::OVERHEAD] {
    command_packet(id, instruction::REBASE_CURRENT_TO_CENTER)
}
pub fn read_packet(
    id: u8,
    address: u8,
    count: u8,
) -> [u8; frame::OVERHEAD + frame::READ_PARAMETERS] {
    let mut packet = [
        frame::HEADER[0],
        frame::HEADER[1],
        id,
        (frame::LENGTH_OVERHEAD + frame::READ_PARAMETERS) as u8,
        instruction::READ,
        address,
        count,
        0,
    ];
    let checksum_index = packet.len() - frame::CHECKSUM_BYTES;
    packet[checksum_index] = checksum(&packet[frame::ID..checksum_index]);
    packet
}
pub fn write_packet(id: u8, address: u8, data: &[u8]) -> Vec<u8> {
    let mut packet = vec![
        frame::HEADER[0],
        frame::HEADER[1],
        id,
        (data.len() + frame::LENGTH_OVERHEAD + frame::WRITE_ADDRESS_BYTES) as u8,
        instruction::WRITE,
        address,
    ];
    packet.extend_from_slice(data);
    packet.push(checksum(&packet[frame::ID..]));
    packet
}
/// Skip echo/invalid frames; return the first matching, checksummed status frame.
pub fn find_reply(raw: &[u8], id: u8, sent: &[u8], param_count: usize) -> Option<(u8, Vec<u8>)> {
    let frame_size = param_count + frame::OVERHEAD;
    raw.windows(frame_size).find_map(|packet| {
        let checksum_index = frame_size - frame::CHECKSUM_BYTES;
        if packet[..frame::HEADER.len()] != frame::HEADER
            || packet[frame::ID] != id
            || usize::from(packet[frame::LENGTH]) != param_count + frame::LENGTH_OVERHEAD
            || packet == sent
            || packet[checksum_index] != checksum(&packet[frame::ID..checksum_index])
        {
            return None;
        }
        Some((
            packet[frame::CODE],
            packet[frame::PARAMETERS..checksum_index].to_vec(),
        ))
    })
}

/// Decode only; never use signed/wrapped telemetry to silently rewrite a goal.
pub fn sign_magnitude(raw: u16, sign_bit: u8) -> i32 {
    let sign = 1u16 << sign_bit;
    let value = i32::from(raw & (sign - 1));
    if raw & sign == 0 { value } else { -value }
}

// Read-only candidate ranges preserve the diagnostic labels/output contract.
pub const INSPECT_RANGES: &[(u8, u8, &str)] = &[
    (
        reg::IDENTITY,
        verified::IDENTITY.len() as u8,
        "candidate_firmware_identity",
    ),
    (reg::ID, 4, "candidate_id_baud_reply"),
    (
        reg::MIN_POSITION,
        POSITION_LIMITS_BYTES,
        "candidate_position_limits",
    ),
    (
        reg::POSITION_OFFSET,
        WORD_BYTES,
        "candidate_position_offset",
    ),
    (reg::MODE, 1, "candidate_mode"),
    (reg::TORQUE_ENABLE, 1, "candidate_torque_enable"),
    (reg::GOAL_POSITION, 6, "candidate_target_block"),
    (reg::TORQUE_LIMIT, WORD_BYTES, "candidate_torque_limit"),
    (reg::EEPROM_LOCK, 1, "candidate_eeprom_lock"),
    (reg::PRESENT_POSITION, 4, "candidate_position_speed"),
    (
        reg::VOLTAGE,
        ENVIRONMENT_BYTES,
        "candidate_voltage_temperature",
    ),
    (reg::FAULT, 4, "candidate_status_moving_target"),
];

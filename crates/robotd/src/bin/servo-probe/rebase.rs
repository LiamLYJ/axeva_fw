//! Explicit encoder-coordinate calibration. Never enables torque or moves to 2048.
//! This changes the offset and may persist; it is not mechanical joint-zero calibration.
use super::hold::{self, Bus};
use axeva_core::hd1910::{
    self as servo, config as config_layout, lock, position, reg, torque, verified,
};
use serde_json::{Value, json};
use std::{error::Error, thread, time::Duration};
type Result<T> = std::result::Result<T, Box<dyn Error>>;

pub trait RebaseBus: Bus {
    /// One unicast 0x0B instruction; never retry an ambiguous acknowledgement.
    fn center_here(&mut self, id: u8) -> Result<String>;
}
fn signed(raw: u16) -> i32 {
    servo::sign_magnitude(raw, position::SIGN_BIT)
}
fn config(bus: &mut impl Bus, id: u8) -> Result<Vec<u8>> {
    let mut bytes = Vec::new();
    for start in (config_layout::START..config_layout::PREFIX_BYTES)
        .step_by(usize::from(config_layout::READ_CHUNK_BYTES))
    {
        bytes.extend(hold::bytes(
            bus,
            id,
            start,
            config_layout::READ_CHUNK_BYTES,
        )?);
    }
    bytes.extend(hold::bytes(bus, id, reg::EEPROM_LOCK, 1)?);
    Ok(bytes)
}

pub fn run(
    bus: &mut impl RebaseBus,
    id: u8,
    mut emit: impl FnMut(Value) -> Result<()>,
) -> Result<()> {
    hold::validate_ids(&[id])?;
    let before = config(bus, id)?;
    if before[config_layout::IDENTITY] != verified::IDENTITY
        || before[reg::ID as usize] != id
        || before[reg::BAUD_RATE as usize] != servo::BAUD_CODE_1_MBPS
        || before[reg::MODE as usize] != servo::MODE_POSITION_PD
        || before[config_layout::LOCK_INDEX] != lock::LOCKED
        || before[config_layout::MIN_POSITION] != position::MIN.to_le_bytes()
        || before[config_layout::MAX_POSITION] != position::MAX.to_le_bytes()
    {
        return Err("coordinate rebase requires verified HD-1910 3.46, 1 Mbps, mode 4, locked configuration and limits 0..4095".into());
    }
    if hold::bytes(bus, id, reg::TORQUE_ENABLE, 1)? != [torque::DISABLED] {
        return Err("coordinate rebase requires torque already off".into());
    }
    hold::check_environment(bus, id)?;
    let first = hold::word(bus, id, reg::PRESENT_POSITION)?;
    thread::sleep(Duration::from_millis(100));
    let original = hold::word(bus, id, reg::PRESENT_POSITION)?;
    if signed(first).abs_diff(signed(original)) > 4 {
        return Err("coordinate changed before rebase; no calibration sent".into());
    }
    // This must be durably recorded by the caller before the command is sent.
    emit(
        json!({"event":"before_coordinate_rebase", "id":id, "position_raw":original,
        "signed_position_counts":signed(original), "configuration_0_to_39_and_lock":before,
        "torque":torque::DISABLED, "may_persist":true, "mechanical_zero_calibration":false}),
    )?;
    if config(bus, id)? != before
        || hold::bytes(bus, id, reg::TORQUE_ENABLE, 1)? != [torque::DISABLED]
        || signed(hold::word(bus, id, reg::PRESENT_POSITION)?).abs_diff(signed(original)) > 4
    {
        return Err("state changed after backup; no calibration sent".into());
    }
    hold::check_environment(bus, id)?;
    let reply = bus.center_here(id);
    // ACK loss must not cause a second calibration; read and record the actual state.
    let cleanup = hold::release(bus, &[id]);
    thread::sleep(Duration::from_millis(100));
    let verification = (|| -> Result<Value> {
        let after = config(bus, id)?;
        let position = hold::word(bus, id, reg::PRESENT_POSITION)?;
        hold::check_environment(bus, id)?;
        if hold::bytes(bus, id, reg::TORQUE_ENABLE, 1)? != [torque::DISABLED] {
            return Err("torque off not confirmed after coordinate rebase".into());
        }
        // Only the documented position-offset bytes may change.
        if before
            .iter()
            .zip(&after)
            .enumerate()
            .any(|(i, (a, b))| !config_layout::POSITION_OFFSET.contains(&i) && a != b)
        {
            return Err(
                format!("configuration changed outside position offset; after={after:?}").into(),
            );
        }
        if position.abs_diff(position::CENTER) > 4 {
            return Err(format!(
                "coordinate rebase did not return near 2048; position={position}, after={after:?}"
            )
            .into());
        }
        thread::sleep(Duration::from_millis(100));
        let next = hold::word(bus, id, reg::PRESENT_POSITION)?;
        if next.abs_diff(position::CENTER) > 4 || next.abs_diff(position) > 4 {
            return Err(
                format!("unstable feedback after coordinate rebase: {position}, {next}").into(),
            );
        }
        Ok(
            json!({"after_raw":position,"configuration_0_to_39_and_lock":after,
            "measured_coordinate_shift_counts":i32::from(position)-signed(original),
            "torque":torque::DISABLED,"offset_persistence":"not power-cycle verified"}),
        )
    })();
    emit(json!({"event":"coordinate_rebase_result","id":id,
        "raw_rx":reply.as_ref().ok(),"ack_error":reply.as_ref().err().map(ToString::to_string),
        "torque_off_confirmed":cleanup.is_ok(),"release_error":cleanup.as_ref().err().map(ToString::to_string),
        "verification":verification.as_ref().ok(),"verification_error":verification.as_ref().err().map(ToString::to_string)}))?;
    cleanup?;
    verification?;
    reply?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    struct Mock {
        regs: [u8; 128],
        calls: usize,
        lost_ack: bool,
        bad_gain: bool,
        writes: Vec<(u8, Vec<u8>)>,
    }
    impl Mock {
        fn new() -> Self {
            let mut r = [0; 128];
            r[..5].copy_from_slice(&[3, 46, 0, 10, 31]);
            r[5] = 13;
            r[11] = 255;
            r[12] = 15;
            r[33] = 4;
            r[55] = 1;
            r[62] = 83;
            r[63] = 28;
            r[56..58].copy_from_slice(&32770u16.to_le_bytes());
            Self {
                regs: r,
                calls: 0,
                lost_ack: false,
                bad_gain: false,
                writes: vec![],
            }
        }
    }
    impl Bus for Mock {
        fn read(&mut self, _: u8, r: u8, n: u8) -> Result<Vec<u8>> {
            Ok(self.regs[r as usize..r as usize + n as usize].to_vec())
        }
        fn write(&mut self, _: u8, r: u8, b: &[u8]) -> Result<()> {
            self.writes.push((r, b.to_vec()));
            self.regs[r as usize..r as usize + b.len()].copy_from_slice(b);
            Ok(())
        }
    }
    impl RebaseBus for Mock {
        fn center_here(&mut self, _: u8) -> Result<String> {
            self.calls += 1;
            self.regs[56..58].copy_from_slice(&2048u16.to_le_bytes());
            self.regs[31] = 7;
            if self.bad_gain {
                self.regs[21] = 99;
            }
            if self.lost_ack {
                Err("ACK lost".into())
            } else {
                Ok("mock ACK".into())
            }
        }
    }
    #[test]
    fn rebase_records_signed_shift_and_never_enables_or_unlocks() {
        let mut b = Mock::new();
        let mut events = vec![];
        run(&mut b, 13, |e| {
            events.push(e);
            Ok(())
        })
        .unwrap();
        assert_eq!(b.calls, 1);
        assert_eq!(events[0]["signed_position_counts"], -2);
        assert_eq!(
            events[1]["verification"]["measured_coordinate_shift_counts"],
            2050
        );
        assert!(b.writes.iter().all(|(r, d)| *r == 0x28 && d == &[0]));
    }
    #[test]
    fn invalid_state_and_failed_backup_do_not_calibrate() {
        for reg in [1, 33, 40, 55] {
            let mut b = Mock::new();
            b.regs[reg] ^= 1;
            assert!(run(&mut b, 13, |_| Ok(())).is_err());
            assert_eq!(b.calls, 0);
            assert!(b.writes.is_empty());
        }
        let mut b = Mock::new();
        assert!(run(&mut b, 13, |_| Err("disk failed".into())).is_err());
        assert_eq!(b.calls, 0);
    }
    #[test]
    fn lost_ack_never_retries_and_unexpected_config_change_fails() {
        for lost in [true, false] {
            let mut b = Mock::new();
            b.lost_ack = lost;
            b.bad_gain = !lost;
            let mut events = vec![];
            assert!(
                run(&mut b, 13, |e| {
                    events.push(e);
                    Ok(())
                })
                .is_err()
            );
            assert_eq!(b.calls, 1);
            assert_eq!(b.regs[40], 0);
            assert_eq!(events.len(), 2);
        }
    }
    #[test]
    fn every_required_profile_byte_is_checked_before_calibration() {
        // Literal register indices deliberately stay independent of the named map.
        // Include both bytes of each limit and the non-contiguous lock register.
        for register in [0, 1, 2, 3, 4, 5, 6, 9, 10, 11, 12, 33, 55] {
            let mut bus = Mock::new();
            bus.regs[register] ^= 1;
            assert!(
                run(&mut bus, 13, |_| Ok(())).is_err(),
                "register {register}"
            );
            assert_eq!(bus.calls, 0, "register {register}");
            assert!(bus.writes.is_empty(), "register {register}");
        }
    }
}

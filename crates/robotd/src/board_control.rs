//! Guarded whole-body position writes on the HD-1910 bus.
use crate::{
    config::{JointTuning, ServoControlConfig},
    hold::{self, Bus, Target},
};
use axeva_core::{
    hd1910::{self, feedback, position, reg, torque, verified},
    model::NUM_JOINTS,
};
use std::{
    f64::consts::TAU,
    io,
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, Instant},
};

static STOP: AtomicBool = AtomicBool::new(false);

pub fn stopped() -> bool {
    STOP.load(Ordering::Relaxed)
}

#[cfg(target_os = "linux")]
pub fn install_stop_handlers() -> io::Result<()> {
    extern "C" fn stop(_: libc::c_int) {
        STOP.store(true, Ordering::Relaxed);
    }
    for signal in [libc::SIGINT, libc::SIGTERM, libc::SIGHUP] {
        if unsafe { libc::signal(signal, stop as *const () as libc::sighandler_t) } == libc::SIG_ERR
        {
            return Err(io::Error::last_os_error());
        }
    }
    Ok(())
}

#[derive(Clone, Copy)]
pub struct ServoRange {
    min: u16,
    max: u16,
    goal_min: u16,
    goal_max: u16,
    origin: i32,
    counts_per_rad: f64,
}

impl ServoRange {
    pub fn from_angles(zero: i32, sign: i8, measured: [f64; 2], model: [f64; 2]) -> Option<Self> {
        if !matches!(sign, -1 | 1) || !measured.into_iter().chain(model).all(f64::is_finite) {
            return None;
        }
        let goals = [measured[0].max(model[0]), measured[1].min(model[1])];
        if goals[0] >= goals[1] {
            return None;
        }
        let counts_per_rad = f64::from(sign) * f64::from(position::COUNTS_PER_TURN) / TAU;
        let encoder_bounds = |limits: [f64; 2]| {
            let mut counts = limits.map(|angle| f64::from(zero) + counts_per_rad * angle);
            // A radian endpoint derived from an integer count may return a few ulps off.
            for count in &mut counts {
                if (*count - count.round()).abs()
                    <= 8.0 * f64::EPSILON * f64::from(position::COUNTS_PER_TURN)
                {
                    *count = count.round();
                }
            }
            counts.sort_by(f64::total_cmp);
            [counts[0].ceil() as i32, counts[1].floor() as i32]
        };
        let [lo, hi] = encoder_bounds(measured);
        let [goal_lo, goal_hi] = encoder_bounds(goals);
        // The measured A may be outside the commandable turn. Only goals and
        // operating bounds must fit the actual position register without wrapping.
        if lo < 0 || hi > i32::from(position::MAX) || lo >= hi || goal_lo >= goal_hi {
            return None;
        }
        Some(Self {
            min: lo as u16,
            max: hi as u16,
            goal_min: goal_lo as u16,
            goal_max: goal_hi as u16,
            origin: zero,
            counts_per_rad,
        })
    }

    fn angle(self, raw: u16) -> f64 {
        let count = hd1910::sign_magnitude(raw, position::SIGN_BIT);
        f64::from(count - self.origin) / self.counts_per_rad
    }

    fn goal(self, angle: f64, previous: u16, max_step: u16, margin_counts: u16) -> u16 {
        // Leave room for the measured position to settle without crossing the guard.
        let margin = margin_counts.min((self.goal_max - self.goal_min) / 2);
        let count = (f64::from(self.origin) + self.counts_per_rad * angle)
            .round()
            .clamp(
                f64::from(self.goal_min + margin),
                f64::from(self.goal_max - margin),
            ) as u16;
        count.clamp(
            previous.saturating_sub(max_step),
            previous.saturating_add(max_step),
        )
    }
}

#[derive(Clone, Copy)]
struct Unsettled {
    since: Instant,
    position: u16,
}

pub struct BoardControl {
    ids: [u8; NUM_JOINTS],
    ranges: [ServoRange; NUM_JOINTS],
    tuning: [JointTuning; NUM_JOINTS],
    settings: ServoControlConfig,
    possibly_enabled: Vec<u8>,
    goals: Option<[u16; NUM_JOINTS]>,
    unsettled: [Option<Unsettled>; NUM_JOINTS],
}

impl BoardControl {
    pub fn new(
        ids: [u8; NUM_JOINTS],
        ranges: [ServoRange; NUM_JOINTS],
        settings: ServoControlConfig,
    ) -> io::Result<Self> {
        let mut tuning = Vec::with_capacity(NUM_JOINTS);
        for id in ids {
            let joint = settings.joint_tuning.get(&id).copied().ok_or_else(|| {
                io::Error::new(
                    io::ErrorKind::InvalidInput,
                    format!("ID {id}: missing servo_control.joint_tuning entry"),
                )
            })?;
            if joint.settled_error_counts > settings.hard_tracking_error_counts.get() {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    format!(
                        "ID {id}: settled_error_counts must not exceed {}",
                        settings.hard_tracking_error_counts
                    ),
                ));
            }
            tuning.push(joint);
        }
        Ok(Self {
            ids,
            ranges,
            tuning: tuning
                .try_into()
                .unwrap_or_else(|_| unreachable!("one tuning entry per servo ID")),
            settings,
            possibly_enabled: Vec::new(),
            goals: None,
            unsettled: [None; NUM_JOINTS],
        })
    }

    pub fn feedback_angle(&self, index: usize, raw: u16) -> f64 {
        self.ranges[index].angle(raw)
    }

    pub fn armed(&self) -> bool {
        self.goals.is_some()
    }

    pub fn arm(&mut self, bus: &mut impl Bus) -> io::Result<()> {
        if !self.possibly_enabled.is_empty() {
            return Err(io::Error::other(
                "servo session already armed or awaiting release",
            ));
        }
        let result = (|| -> Result<(), Box<dyn std::error::Error>> {
            let mut targets =
                hold::capture_with_settings(bus, &self.ids, &stopped, &self.settings.hold)?;
            for (target, range) in targets.iter_mut().zip(self.ranges) {
                hold::check_stop(&stopped)?;
                if hold::bytes(
                    bus,
                    target.id,
                    reg::IDENTITY,
                    verified::IDENTITY.len() as u8,
                )? != verified::IDENTITY
                    || !(range.min..=range.max).contains(&target.position)
                    || target.min > range.min
                    || target.max < range.max
                {
                    return Err(format!(
                        "ID {}: identity, start {} or device limits disagree with calibrated interval {}..{}",
                        target.id, target.position, range.min, range.max
                    )
                    .into());
                }
                target.min = range.min;
                target.max = range.max;
            }
            for target in &targets {
                hold::check_stop(&stopped)?;
                hold::near_target(bus, *target, self.settings.preload_tolerance_counts)?;
                // Goal writes can enable torque even if no acknowledgment arrives.
                self.possibly_enabled.push(target.id);
                bus.write(
                    target.id,
                    reg::GOAL_POSITION,
                    &target.position.to_le_bytes(),
                )?;
                if hold::word(bus, target.id, reg::GOAL_POSITION)? != target.position {
                    return Err(format!("ID {}: goal preload was not verified", target.id).into());
                }
                hold::near_target(bus, *target, self.settings.preload_tolerance_counts)?;
                hold::check_environment_with_settings(bus, target.id, &self.settings.hold)?;
            }
            let mut goals = [0; NUM_JOINTS];
            for (index, target) in targets.into_iter().enumerate() {
                hold::check_stop(&stopped)?;
                hold::near_target(bus, target, self.settings.preload_tolerance_counts)?;
                bus.write(target.id, reg::TORQUE_ENABLE, &[torque::ENABLED])?;
                let bytes = hold::bytes(bus, target.id, feedback::START, feedback::BYTES)?;
                let feedback = hold::decode_feedback_with_settings(
                    &bytes,
                    target,
                    self.settings.arm_tracking_error_counts,
                    &self.settings.hold,
                )?;
                if feedback.goal_position != target.position {
                    return Err(
                        format!("ID {}: armed goal changed after preload", target.id).into(),
                    );
                }
                goals[index] = target.position;
            }
            self.goals = Some(goals);
            self.unsettled.fill(None);
            Ok(())
        })();
        result.map_err(|error| io::Error::other(error.to_string()))
    }

    pub fn read_position(&mut self, index: usize, bytes: &[u8]) -> io::Result<u16> {
        let goal = self
            .goals
            .ok_or_else(|| io::Error::other("servos are not armed"))?[index];
        let id = self.ids[index];
        let range = self.ranges[index];
        let target = Target {
            id,
            position: goal,
            min: range.min,
            max: range.max,
        };
        let feedback = hold::decode_feedback_with_settings(
            bytes,
            target,
            self.settings.hard_tracking_error_counts.get(),
            &self.settings.hold,
        )
        .map_err(|error| io::Error::other(error.to_string()))?;
        if feedback.goal_position != goal {
            return Err(io::Error::other(format!("ID {id}: goal readback mismatch")));
        }
        let error = feedback.position.abs_diff(goal);
        if error > self.tuning[index].settled_error_counts {
            let now = Instant::now();
            let lag = self.unsettled[index].get_or_insert(Unsettled {
                since: now,
                position: feedback.position,
            });
            lag.position = feedback.position;
            if now.duration_since(lag.since)
                >= Duration::from_millis(self.settings.settle_timeout_ms.get())
            {
                return Err(io::Error::other(format!(
                    "ID {id}: servo did not settle (position {}, goal {goal}, error {error} counts, load {} deci-percent, phase current raw {})",
                    feedback.position, feedback.load_deci_percent, feedback.phase_current_raw,
                )));
            }
        } else {
            self.unsettled[index] = None;
        }
        Ok(feedback.position)
    }

    pub fn write_positions(
        &mut self,
        bus: &mut impl Bus,
        targets_rad: &[f64; NUM_JOINTS],
    ) -> io::Result<()> {
        let goals = self
            .goals
            .as_mut()
            .ok_or_else(|| io::Error::other("servos are not armed"))?;
        if !targets_rad.iter().all(|value| value.is_finite()) {
            return Err(io::Error::other("non-finite servo target"));
        }
        for (index, goal) in goals.iter_mut().enumerate() {
            if stopped() {
                return Err(io::Error::new(
                    io::ErrorKind::Interrupted,
                    "servo stop requested",
                ));
            }
            let id = self.ids[index];
            let max_step = self.tuning[index].max_goal_step_counts.get();
            let mut next = self.ranges[index].goal(
                targets_rad[index],
                *goal,
                max_step,
                self.settings.goal_margin_counts,
            );
            // Follow policy reversals that reduce lag while waiting for the joint to settle.
            if let Some(lag) = self.unsettled[index] {
                next = next.clamp((*goal).min(lag.position), (*goal).max(lag.position));
            }
            bus.write(id, reg::GOAL_POSITION, &next.to_le_bytes())
                .map_err(|error| io::Error::other(error.to_string()))?;
            *goal = next;
        }
        Ok(())
    }

    pub fn release(&mut self, bus: &mut impl Bus) -> io::Result<()> {
        self.goals = None;
        if self.possibly_enabled.is_empty() {
            return Ok(());
        }
        hold::release_with_settings(bus, &self.possibly_enabled, &self.settings.hold)
            .map_err(|error| io::Error::other(error.to_string()))?;
        let ids = std::mem::take(&mut self.possibly_enabled);
        eprintln!(
            "{}",
            serde_json::json!({"event": "board_control_released", "ids": ids, "torque_off_confirmed": true})
        );
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::RuntimeConfig;
    use axeva_core::hd1910::{MODE_POSITION_PD, feedback};

    type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

    const IDS: [u8; NUM_JOINTS] = [10, 11, 12, 13, 14, 30, 31, 32, 33, 20, 21, 22, 23, 24];

    struct TestBus {
        registers: [[u8; 0x47]; NUM_JOINTS],
        writes: Vec<(u8, u8, Vec<u8>)>,
        lose_preload_ack: Option<u8>,
    }

    impl TestBus {
        fn new() -> Self {
            let registers = std::array::from_fn(|i| {
                let mut bytes = [0; 0x47];
                bytes[..verified::IDENTITY.len()].copy_from_slice(&verified::IDENTITY);
                bytes[usize::from(reg::ID)] = IDS[i];
                bytes[usize::from(reg::MODE)] = MODE_POSITION_PD;
                bytes[usize::from(reg::VOLTAGE)] = 75;
                bytes[usize::from(reg::TEMPERATURE)] = 25;
                for (address, word) in [
                    (reg::MAX_POSITION, position::MAX),
                    (reg::PRESENT_POSITION, position::CENTER),
                ] {
                    let offset = usize::from(address);
                    bytes[offset..offset + 2].copy_from_slice(&word.to_le_bytes());
                }
                bytes
            });
            Self {
                registers,
                writes: Vec::new(),
                lose_preload_ack: None,
            }
        }

        fn torque_is_off(&self) -> bool {
            self.registers.iter().all(|bytes| {
                bytes[usize::from(feedback::START) + feedback::TORQUE] == torque::DISABLED
            })
        }
    }

    impl Bus for TestBus {
        fn read(&mut self, id: u8, register: u8, count: u8) -> Result<Vec<u8>> {
            let i = IDS.iter().position(|&known| known == id).unwrap();
            let offset = usize::from(register);
            Ok(self.registers[i][offset..offset + usize::from(count)].to_vec())
        }

        fn write(&mut self, id: u8, register: u8, data: &[u8]) -> Result<()> {
            let i = IDS.iter().position(|&known| known == id).unwrap();
            let offset = usize::from(register);
            self.registers[i][offset..offset + data.len()].copy_from_slice(data);
            self.writes.push((id, register, data.to_vec()));
            if register == reg::GOAL_POSITION {
                self.registers[i][usize::from(reg::TORQUE_ENABLE)] = torque::ENABLED;
                if self.lose_preload_ack == Some(id) {
                    return Err("lost preload acknowledgment".into());
                }
            }
            Ok(())
        }
    }

    fn ranges() -> [ServoRange; NUM_JOINTS] {
        std::array::from_fn(|index| {
            let sign = if index % 2 == 0 { 1 } else { -1 };
            ServoRange::from_angles(i32::from(position::CENTER), sign, [-0.1, 0.1], [-0.1, 0.1])
                .unwrap()
        })
    }

    fn control() -> BoardControl {
        BoardControl::new(IDS, ranges(), RuntimeConfig::test_config().servo_control).unwrap()
    }

    #[test]
    fn writes_every_servo_in_model_order_and_limits_the_first_step() {
        let mut bus = TestBus::new();
        let mut control = control();
        assert!(
            control
                .write_positions(&mut bus, &[0.0; NUM_JOINTS])
                .is_err()
        );
        assert!(bus.writes.is_empty());
        control.arm(&mut bus).unwrap();
        bus.writes.clear();
        let mut targets = [1.0; NUM_JOINTS];
        targets[NUM_JOINTS - 1] = f64::NAN;
        assert!(control.write_positions(&mut bus, &targets).is_err());
        assert!(bus.writes.is_empty());
        targets[NUM_JOINTS - 1] = 0.0;
        control.write_positions(&mut bus, &targets).unwrap();
        assert_eq!(bus.writes.len(), NUM_JOINTS);
        for (index, (id, register, data)) in bus.writes.iter().enumerate() {
            let max_step = control.settings.joint_tuning[id].max_goal_step_counts.get();
            let expected = if index == NUM_JOINTS - 1 {
                position::CENTER
            } else if index % 2 == 0 {
                position::CENTER + max_step
            } else {
                position::CENTER - max_step
            };
            assert_eq!(
                (*id, *register, data.as_slice()),
                (
                    IDS[index],
                    reg::GOAL_POSITION,
                    expected.to_le_bytes().as_slice()
                )
            );
        }
        control.release(&mut bus).unwrap();
        assert!(bus.torque_is_off());
    }

    #[test]
    fn allows_policy_backoff_but_preserves_the_settle_timeout() {
        let mut bus = TestBus::new();
        let mut control = control();
        control.tuning[0].settled_error_counts = 16;
        control
            .settings
            .joint_tuning
            .get_mut(&IDS[0])
            .unwrap()
            .settled_error_counts = 16;
        control.arm(&mut bus).unwrap();
        let goal = position::CENTER;
        let tuning = control.settings.joint_tuning[&IDS[0]];
        let measured = goal + tuning.settled_error_counts + 2;
        let position_offset = usize::from(reg::PRESENT_POSITION);
        bus.registers[0][position_offset..position_offset + 2]
            .copy_from_slice(&measured.to_le_bytes());
        let feedback = bus.read(IDS[0], feedback::START, feedback::BYTES).unwrap();
        assert_eq!(control.read_position(0, &feedback).unwrap(), measured);
        control
            .write_positions(&mut bus, &[-1.0; NUM_JOINTS])
            .unwrap();
        assert_eq!(control.goals.unwrap()[0], goal);

        control.unsettled[0].as_mut().unwrap().since =
            Instant::now() - Duration::from_millis(control.settings.settle_timeout_ms.get());
        assert!(
            control
                .read_position(0, &feedback)
                .unwrap_err()
                .to_string()
                .contains("servo did not settle")
        );
        control.unsettled[0].as_mut().unwrap().since = Instant::now();

        control
            .write_positions(&mut bus, &[1.0; NUM_JOINTS])
            .unwrap();
        assert_eq!(
            control.goals.unwrap()[0],
            goal + tuning.max_goal_step_counts.get()
        );
        let feedback = bus.read(IDS[0], feedback::START, feedback::BYTES).unwrap();
        assert_eq!(control.read_position(0, &feedback).unwrap(), measured);
        assert!(control.unsettled[0].is_none());
    }

    #[test]
    fn per_joint_tuning_sets_the_step_and_preserves_the_hard_error_limit() {
        let mut bus = TestBus::new();
        let index = 0;
        let id = IDS[index];
        let mut settings = RuntimeConfig::test_config().servo_control;
        let hard_limit = settings.hard_tracking_error_counts.get();
        let tuning =
            serde_json::from_str(r#"{"max_goal_step_counts": 1, "settled_error_counts": 20}"#)
                .unwrap();
        settings.joint_tuning.insert(id, tuning);
        let mut control = BoardControl::new(IDS, ranges(), settings).unwrap();
        control.arm(&mut bus).unwrap();
        control
            .write_positions(&mut bus, &[1.0; NUM_JOINTS])
            .unwrap();
        let goal = control.goals.unwrap()[index];
        assert_eq!(goal, position::CENTER + 1);
        let position_offset = usize::from(reg::PRESENT_POSITION);
        for (error, unsettled) in [(20, false), (21, true)] {
            let measured = goal + error;
            bus.registers[index][position_offset..position_offset + 2]
                .copy_from_slice(&measured.to_le_bytes());
            let feedback = bus.read(id, feedback::START, feedback::BYTES).unwrap();
            assert_eq!(control.read_position(index, &feedback).unwrap(), measured);
            assert_eq!(control.unsettled[index].is_some(), unsettled);
        }
        let invalid = goal + hard_limit + 1;
        bus.registers[index][position_offset..position_offset + 2]
            .copy_from_slice(&invalid.to_le_bytes());
        let feedback = bus.read(id, feedback::START, feedback::BYTES).unwrap();
        assert!(control.read_position(index, &feedback).is_err());
    }

    #[test]
    fn joint_tuning_requires_an_entry_and_preserves_the_hard_error_limit() {
        let mut settings = RuntimeConfig::test_config().servo_control;
        assert!(
            serde_json::from_str::<JointTuning>(
                r#"{"max_goal_step_counts": 0, "settled_error_counts": 16}"#
            )
            .is_err()
        );

        let mut tuning = settings.joint_tuning[&IDS[0]];
        tuning.max_goal_step_counts = std::num::NonZeroU16::new(5).unwrap();
        settings.joint_tuning.insert(IDS[0], tuning);
        assert!(BoardControl::new(IDS, ranges(), settings.clone()).is_ok());

        tuning.settled_error_counts = settings.hard_tracking_error_counts.get();
        settings.joint_tuning.insert(IDS[0], tuning);
        assert!(BoardControl::new(IDS, ranges(), settings.clone()).is_ok());
        tuning.settled_error_counts += 1;
        settings.joint_tuning.insert(IDS[0], tuning);
        assert!(BoardControl::new(IDS, ranges(), settings.clone()).is_err());

        settings.joint_tuning.remove(&IDS[0]);
        let error = BoardControl::new(IDS, ranges(), settings).err().unwrap();
        assert!(
            error
                .to_string()
                .contains("ID 10: missing servo_control.joint_tuning entry")
        );
    }

    #[test]
    fn releases_preloaded_servos_after_a_partial_arm_failure() {
        let mut bus = TestBus::new();
        let mut control = control();
        bus.lose_preload_ack = Some(IDS[2]);
        assert!(control.arm(&mut bus).is_err());
        assert!(!bus.torque_is_off());
        assert!(!control.armed());
        assert!(
            control
                .write_positions(&mut bus, &[0.0; NUM_JOINTS])
                .is_err()
        );
        control.release(&mut bus).unwrap();
        assert!(bus.torque_is_off());
        assert_eq!(
            bus.writes
                .iter()
                .filter(|(_, reg, _)| *reg == reg::TORQUE_ENABLE)
                .map(|(id, _, _)| *id)
                .collect::<Vec<_>>(),
            [IDS[2], IDS[1], IDS[0]]
        );
    }

    #[test]
    fn shipped_board_ranges_apply_operator_limits_in_model_coordinates() {
        #[derive(serde::Deserialize)]
        struct Endpoints {
            a_count: u16,
            b_count: i32,
            c_count: i32,
            sign: i8,
        }
        #[derive(serde::Deserialize)]
        struct Joint {
            id: u8,
            zero_count: i32,
            sign: i8,
            safe_range_rad: [f64; 2],
            policy_goal_range_rad: Option<[f64; 2]>,
            workbench: Endpoints,
        }
        #[derive(serde::Deserialize)]
        struct Profile {
            joints: [Joint; NUM_JOINTS],
        }
        let profile: Profile =
            serde_json::from_str(include_str!("../../../calibration/robot-calibration.json"))
                .unwrap();
        #[derive(serde::Deserialize)]
        struct Pose {
            joints: Vec<Sample>,
        }
        #[derive(serde::Deserialize)]
        struct Sample {
            id: u8,
            position_raw: u16,
        }
        let poses: [Pose; 2] = [
            include_str!("../../../calibration/init.json"),
            include_str!("../../../calibration/stand.json"),
        ]
        .map(|json| serde_json::from_str(json).unwrap());

        for (index, joint) in profile.joints.iter().enumerate() {
            assert_eq!(joint.id, IDS[index]);
            let range = ServoRange::from_angles(
                joint.zero_count,
                joint.sign,
                joint.safe_range_rad,
                joint
                    .policy_goal_range_rad
                    .unwrap_or(axeva_core::model::JOINT_LIMITS[index]),
            )
            .unwrap();
            assert_eq!(range.angle(joint.workbench.a_count), 0.0);
            for pose in &poses {
                let sample = pose.joints.iter().find(|s| s.id == joint.id).unwrap();
                let expected = f64::from(joint.workbench.sign)
                    * (f64::from(sample.position_raw) - f64::from(joint.workbench.a_count))
                    * TAU
                    / 4096.0;
                let angle = range.angle(sample.position_raw);
                assert!((angle - expected).abs() < 1e-12, "ID {}", joint.id);
                assert_eq!(
                    range.goal(angle, sample.position_raw, u16::MAX, 0),
                    sample.position_raw
                );
            }
            if joint.id == 22 {
                assert_eq!((range.goal_min, range.goal_max), (1324, 3400));
            }
            let mut counts = [joint.workbench.b_count, joint.workbench.c_count];
            counts.sort();
            // The probe records signed travel; the policy writer uses one encoder turn.
            let mut lo = counts[0].max(0);
            let mut hi = counts[1].min(i32::from(position::MAX));
            match joint.id {
                12 => lo = 1800,
                13 => lo = 2000,
                22 => hi = 3400,
                23 => hi = 2500,
                30 => lo = 1500,
                _ => (),
            }
            assert_eq!(i32::from(range.min), lo, "ID {}", joint.id);
            assert_eq!(i32::from(range.max), hi, "ID {}", joint.id);
        }
    }

    #[test]
    fn keeps_one_encoder_turn_and_respects_inward_rounded_limits() {
        assert!(ServoRange::from_angles(0, 1, [-0.1, 0.1], [-0.1, 0.1]).is_none());
        assert!(ServoRange::from_angles(4090, 1, [0.1, 0.2], [0.1, 0.2]).is_none());
        let range = ServoRange::from_angles(-6, 1, [0.1, 0.2], [0.1, 0.2]).unwrap();
        assert_eq!(range.min, 60);
        assert_eq!(range.max, 124);
        assert!((range.angle(0x8006)).abs() < 1e-12);
        let settings = RuntimeConfig::test_config().servo_control;
        let step = settings.joint_tuning[&IDS[0]].max_goal_step_counts.get();
        let margin = settings.goal_margin_counts;
        assert_eq!(range.goal(0.2, 123, step, margin), range.max - margin);
        assert_eq!(range.goal(-1.0, 61, step, margin), range.min + margin);
    }

    #[test]
    fn accepts_a_measured_start_and_slews_toward_the_model_envelope() {
        let mut bus = TestBus::new();
        let mut control = control();
        let index = 0;
        let range = ServoRange::from_angles(2048, -1, [-0.25, 0.25], [-0.125, 0.125]).unwrap();
        assert_eq!(range.min, 1886);
        assert_eq!(range.goal_min, 1967);
        control.ranges[index] = range;
        let position_offset = usize::from(reg::PRESENT_POSITION);
        bus.registers[index][position_offset..position_offset + 2]
            .copy_from_slice(&range.min.to_le_bytes());
        control.arm(&mut bus).unwrap();
        control
            .write_positions(&mut bus, &[1.0; NUM_JOINTS])
            .unwrap();
        assert_eq!(control.goals.unwrap()[index], 1890);
        let settings = control.settings;
        assert_eq!(
            range.goal(
                1.0,
                1972,
                settings.joint_tuning[&IDS[index]]
                    .max_goal_step_counts
                    .get(),
                settings.goal_margin_counts
            ),
            1971
        );
    }
}

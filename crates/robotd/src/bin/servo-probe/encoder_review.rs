//! Default-off supported-fixture experiment. A faulted frame is never feedback.
//! No target/torque writes occur during review; two healthy settled reads are required.
use super::hold::{self, Bus, Feedback, Target};
use axeva_core::hd1910::{feedback, reg, status, torque};
use serde_json::{Value, json};
use std::{
    collections::BTreeMap,
    error::Error,
    fmt, thread,
    time::{Duration, Instant},
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;
const REVIEW_MS: u64 = 100;
const SPACING_MS: u64 = 20;
const MAX_REVIEWS: u8 = 3;
const SETTLED_COUNTS: u16 = 16;
const STABLE_COUNTS: u16 = 4;

#[derive(Debug)]
pub struct ReadStatusError {
    pub id: u8,
    pub address: u8,
    pub status: u8,
    pub bytes: Vec<u8>,
    pub raw_rx: String,
}
impl fmt::Display for ReadStatusError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "ID {}: READ 0x{:02X} status {}; raw_rx={}",
            self.id, self.address, self.status, self.raw_rx
        )
    }
}
impl Error for ReadStatusError {}

pub trait Clock {
    fn now(&self) -> Duration;
    fn wait(&mut self, duration: Duration);
}
pub struct WallClock(Instant);
impl Default for WallClock {
    fn default() -> Self {
        Self(Instant::now())
    }
}
impl Clock for WallClock {
    fn now(&self) -> Duration {
        self.0.elapsed()
    }
    fn wait(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

pub struct ReviewBus<B, S, E, C = WallClock> {
    inner: B,
    enabled: bool,
    stop: S,
    emit: E,
    clock: C,
    healthy: BTreeMap<u8, Vec<u8>>,
    reviewed: u8,
}
impl<B, S, E> ReviewBus<B, S, E> {
    pub fn new(inner: B, enabled: bool, stop: S, emit: E) -> Self {
        Self {
            inner,
            enabled,
            stop,
            emit,
            clock: WallClock::default(),
            healthy: BTreeMap::new(),
            reviewed: 0,
        }
    }
}
pub fn policy(enabled: bool) -> Value {
    json!({"event":"encoder_review_policy", "enabled":enabled,
        "scope":"supported pose pair only; body supported and feet clear",
        "status":status::MAGNETIC_ENCODER_ERROR,"register":feedback::START,"read_count":feedback::BYTES,"review_deadline_ms":REVIEW_MS,
        "healthy_read_spacing_ms":SPACING_MS,"required_healthy_reads":2,
        "max_reviews_per_process":MAX_REVIEWS,"review_settled_counts":SETTLED_COUNTS,
        "review_stable_counts":STABLE_COUNTS,
        "targets_frozen_during_review":true,"faulted_feedback_accepted":false})
}
fn word(bytes: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([bytes[at], bytes[at + 1]])
}
fn same_configuration(a: &[u8], b: &[u8]) -> bool {
    a.len() == usize::from(feedback::BYTES)
        && b.len() == usize::from(feedback::BYTES)
        && a[feedback::TORQUE_AND_ACCELERATION] == b[feedback::TORQUE_AND_ACCELERATION]
        && a[feedback::RUNTIME_CONFIGURATION] == b[feedback::RUNTIME_CONFIGURATION]
}
fn candidate_valid(bytes: &[u8], target: Target, tolerance: u16) -> bool {
    if bytes.len() != usize::from(feedback::BYTES) {
        return false;
    }
    let position = word(bytes, feedback::POSITION);
    bytes[feedback::TORQUE] == torque::ENABLED
        && word(bytes, feedback::GOAL_POSITION) == target.position
        && (target.min..=target.max).contains(&position)
        && position.abs_diff(target.position) <= tolerance
        && (40..=85).contains(&bytes[feedback::VOLTAGE])
        && bytes[feedback::TEMPERATURE] <= 60
}
impl<B: Bus, S: Fn() -> bool, E: FnMut(Value) -> Result<()>, C: Clock> ReviewBus<B, S, E, C> {
    fn review(
        &mut self,
        target: Target,
        tolerance: u16,
        fault: &ReadStatusError,
    ) -> Result<Feedback> {
        let last = self
            .healthy
            .get(&target.id)
            .ok_or("no prior healthy runtime feedback")?;
        if self.reviewed >= MAX_REVIEWS {
            return Err("encoder review budget exhausted".into());
        }
        if !candidate_valid(&fault.bytes, target, tolerance)
            || !same_configuration(last, &fault.bytes)
        {
            return Err(
                "encoder fault frame has inconsistent position/target/configuration/environment"
                    .into(),
            );
        }
        self.reviewed += 1;
        let start = self.clock.now();
        let mut first_position = None;
        let mut last_feedback = None;
        let mut last_bytes = Vec::new();
        for sample_index in 1..=2 {
            hold::check_stop(&self.stop)?;
            self.clock.wait(Duration::from_millis(SPACING_MS));
            hold::check_stop(&self.stop)?;
            if self.clock.now() - start >= Duration::from_millis(REVIEW_MS) {
                return Err("encoder review deadline exceeded before read".into());
            }
            // Normal checked read: any repeated status, malformed packet or timeout is fatal.
            let bytes = self
                .inner
                .read(target.id, feedback::START, feedback::BYTES)?;
            hold::check_stop(&self.stop)?;
            if self.clock.now() - start > Duration::from_millis(REVIEW_MS) {
                return Err("encoder review deadline exceeded after read".into());
            }
            if !candidate_valid(&bytes, target, tolerance)
                || !same_configuration(&fault.bytes, &bytes)
            {
                return Err("encoder review target/configuration/environment changed".into());
            }
            let feedback = hold::decode_feedback(&bytes, target, tolerance.min(SETTLED_COUNTS))?;
            if first_position.is_some_and(|p: u16| p.abs_diff(feedback.position) > STABLE_COUNTS) {
                return Err("encoder review position did not stabilize".into());
            }
            first_position = Some(feedback.position);
            (self.emit)(json!({"event":"encoder_review_sample","id":target.id,
                "sample_index":sample_index,"elapsed_ms":(self.clock.now()-start).as_millis(),
                "position_raw":feedback.position,"target_raw":target.position,"bytes":bytes}))?;
            last_bytes = bytes;
            last_feedback = Some(feedback);
        }
        (self.emit)(json!({"event":"encoder_review_recovered","id":target.id,
            "elapsed_ms":(self.clock.now()-start).as_millis(),"review_index":self.reviewed,
            "target_raw":target.position,"position_raw":word(&last_bytes,feedback::POSITION)}))?;
        self.healthy.insert(target.id, last_bytes);
        last_feedback.ok_or_else(|| "encoder review missing feedback".into())
    }
}
impl<B: Bus, S: Fn() -> bool, E: FnMut(Value) -> Result<()>, C: Clock> Bus
    for ReviewBus<B, S, E, C>
{
    fn read(&mut self, id: u8, register: u8, count: u8) -> Result<Vec<u8>> {
        self.inner.read(id, register, count)
    }
    fn write(&mut self, id: u8, register: u8, bytes: &[u8]) -> Result<()> {
        // Cleanup is never delayed, retried or intercepted by this review policy.
        if register == reg::TORQUE_ENABLE && bytes == [torque::DISABLED] {
            self.healthy.remove(&id);
        }
        self.inner.write(id, register, bytes)
    }
    fn feedback(&mut self, target: Target, tolerance: u16) -> Result<Feedback> {
        match self.inner.read(target.id, feedback::START, feedback::BYTES) {
            Ok(bytes) => {
                let feedback = hold::decode_feedback(&bytes, target, tolerance)?;
                if self.enabled {
                    self.healthy.insert(target.id, bytes);
                }
                Ok(feedback)
            }
            Err(error) => {
                if !self.enabled {
                    return Err(error);
                }
                let Some(fault) = error.downcast_ref::<ReadStatusError>() else {
                    return Err(error);
                };
                if fault.id != target.id
                    || fault.address != reg::TORQUE_ENABLE
                    || fault.status != status::MAGNETIC_ENCODER_ERROR
                    || fault.bytes.len() != usize::from(feedback::BYTES)
                    || fault.bytes[feedback::FAULT] != status::MAGNETIC_ENCODER_ERROR
                {
                    return Err(error);
                }
                (self.emit)(json!({"event":"encoder_review_started","id":target.id,
                    "target_raw":target.position,"status":fault.status,"raw_rx":fault.raw_rx,
                    "bytes":fault.bytes,"target_writes_during_review":0}))?;
                match self.review(target, tolerance, fault) {
                    Ok(feedback) => Ok(feedback),
                    Err(reason) => {
                        (self.emit)(json!({"event":"encoder_review_rejected","id":target.id,
                            "reason":reason.to_string(),"original_error":error.to_string()}))?;
                        if reason.is::<hold::StopRequested>() {
                            return Err(reason);
                        }
                        Err(format!("{error}; supported encoder review rejected: {reason}").into())
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        cell::{Cell, RefCell},
        collections::VecDeque,
        rc::Rc,
    };
    #[derive(Clone, Default)]
    struct TestClock {
        time: Rc<Cell<Duration>>,
        extra: Duration,
        cancel: Option<Rc<Cell<bool>>>,
    }
    impl Clock for TestClock {
        fn now(&self) -> Duration {
            self.time.get()
        }
        fn wait(&mut self, d: Duration) {
            self.time.set(self.time.get() + d + self.extra);
            if let Some(c) = &self.cancel {
                c.set(true);
            }
        }
    }
    #[derive(Default)]
    struct FakeBus {
        reads: VecDeque<Result<Vec<u8>>>,
        writes: Vec<(u8, u8, Vec<u8>)>,
        read_count: usize,
        advance_after_read: Option<(usize, TestClock, Duration)>,
    }
    impl Bus for FakeBus {
        fn read(&mut self, _id: u8, reg: u8, count: u8) -> Result<Vec<u8>> {
            if reg == 0x28 && count == 1 {
                return Ok(vec![0]);
            }
            self.read_count += 1;
            if let Some((index, clock, d)) = &self.advance_after_read {
                if self.read_count == *index {
                    clock.time.set(clock.time.get() + *d);
                }
            }
            self.reads.pop_front().expect("unexpected additional read")
        }
        fn write(&mut self, id: u8, reg: u8, data: &[u8]) -> Result<()> {
            self.writes.push((id, reg, data.to_vec()));
            Ok(())
        }
    }
    fn target() -> Target {
        Target {
            id: 14,
            position: 1990,
            min: 0,
            max: 4095,
        }
    }
    fn healthy() -> Vec<u8> {
        let mut b = vec![0; 31];
        b[0] = 1;
        b[2..4].copy_from_slice(&1990u16.to_le_bytes());
        b[16..18].copy_from_slice(&1990u16.to_le_bytes());
        b[22] = 81;
        b[23] = 36;
        b
    }
    fn status_error(status: u8, mut b: Vec<u8>) -> Result<Vec<u8>> {
        if b.len() > 25 {
            b[25] = status;
        }
        Err(Box::new(ReadStatusError {
            id: 14,
            address: 0x28,
            status,
            bytes: b,
            raw_rx: "original fault bytes".into(),
        }))
    }
    type TestBus =
        ReviewBus<FakeBus, Box<dyn Fn() -> bool>, Box<dyn FnMut(Value) -> Result<()>>, TestClock>;
    fn bus(
        queue: Vec<Result<Vec<u8>>>,
        enabled: bool,
    ) -> (TestBus, Rc<RefCell<Vec<Value>>>, Rc<Cell<bool>>) {
        let events = Rc::new(RefCell::new(Vec::new()));
        let log = events.clone();
        let stop = Rc::new(Cell::new(false));
        let stop_read = stop.clone();
        let b = ReviewBus {
            inner: FakeBus {
                reads: queue.into(),
                ..Default::default()
            },
            enabled,
            stop: Box::new(move || stop_read.get()) as Box<dyn Fn() -> bool>,
            emit: Box::new(move |e| {
                log.borrow_mut().push(e);
                Ok(())
            }) as Box<dyn FnMut(Value) -> Result<()>>,
            clock: TestClock::default(),
            healthy: BTreeMap::new(),
            reviewed: 0,
        };
        (b, events, stop)
    }
    fn consume_good(b: &mut TestBus) {
        assert_eq!(b.feedback(target(), 32).unwrap().position, 1990);
    }

    #[test]
    fn disabled_is_fail_fast_without_extra_read_wait_or_write() {
        let (mut b, e, _) = bus(vec![Ok(healthy()), status_error(2, healthy())], false);
        consume_good(&mut b);
        assert!(b.feedback(target(), 32).is_err());
        assert_eq!(b.inner.read_count, 2);
        assert!(b.inner.writes.is_empty());
        assert_eq!(b.clock.now(), Duration::ZERO);
        assert!(e.borrow().is_empty());
    }
    #[test]
    fn isolated_fault_requires_two_healthy_reads_and_preserves_evidence() {
        let (mut b, e, _) = bus(
            vec![
                Ok(healthy()),
                status_error(2, healthy()),
                Ok(healthy()),
                Ok(healthy()),
            ],
            true,
        );
        consume_good(&mut b);
        consume_good(&mut b);
        assert_eq!(b.inner.read_count, 4);
        assert!(b.inner.writes.is_empty());
        assert_eq!(b.reviewed, 1);
        assert_eq!(b.clock.now(), Duration::from_millis(40));
        let events = e.borrow();
        assert_eq!(events[0]["raw_rx"], "original fault bytes");
        assert_eq!(
            events
                .iter()
                .filter(|e| e["event"] == "encoder_review_sample")
                .count(),
            2
        );
        assert_eq!(events.last().unwrap()["event"], "encoder_review_recovered");
    }
    #[test]
    fn prior_valid_feedback_is_required() {
        let (mut b, _, _) = bus(vec![status_error(2, healthy())], true);
        assert!(
            b.feedback(target(), 32)
                .err()
                .unwrap()
                .to_string()
                .contains("no prior healthy")
        );
        assert_eq!(b.inner.read_count, 1);
    }
    #[test]
    fn persistent_status_and_second_read_timeout_abort() {
        for second in [false, true] {
            let mut q = vec![Ok(healthy()), status_error(2, healthy())];
            if second {
                q.push(Ok(healthy()));
                q.push(Err("read timeout".into()));
            } else {
                q.push(status_error(2, healthy()));
            }
            let (mut b, e, _) = bus(q, true);
            consume_good(&mut b);
            assert!(b.feedback(target(), 32).is_err());
            assert!(
                !e.borrow()
                    .iter()
                    .any(|e| e["event"] == "encoder_review_recovered")
            );
            assert_eq!(b.inner.read_count, if second { 4 } else { 3 });
            hold::release(&mut b, &[10, 14, 24]).unwrap();
            assert_eq!(
                b.inner.writes,
                vec![
                    (24, 0x28, vec![0]),
                    (14, 0x28, vec![0]),
                    (10, 0x28, vec![0])
                ]
            );
        }
    }
    #[test]
    fn unrelated_errors_and_short_frames_never_enter_review() {
        for result in [
            status_error(4, healthy()),
            status_error(2, vec![0; 4]),
            Err("CRC/timeout".into()),
            Ok({
                let mut b = healthy();
                b[25] = 2;
                b
            }),
        ] {
            let (mut b, e, _) = bus(vec![Ok(healthy()), result], true);
            consume_good(&mut b);
            assert!(b.feedback(target(), 32).is_err());
            assert_eq!(b.inner.read_count, 2);
            assert!(e.borrow().is_empty());
        }
    }
    #[test]
    fn fault_frame_with_changed_goal_configuration_or_invalid_position_is_fatal() {
        for field in [0, 2, 4, 10, 15, 16, 22, 23] {
            let mut bad = healthy();
            match field {
                0 => bad[0] = 0,
                16 => bad[16..18].copy_from_slice(&32782u16.to_le_bytes()),
                22 => bad[22] = 86,
                23 => bad[23] = 61,
                _ => bad[field] += 1,
            }
            let (mut b, _, _) = bus(vec![Ok(healthy()), status_error(2, bad)], true);
            consume_good(&mut b);
            assert!(b.feedback(target(), 32).is_err(), "field {field}");
            assert_eq!(b.inner.read_count, 2);
        }
    }
    #[test]
    fn confirmation_requires_healthy_settled_unchanged_feedback() {
        for field in [0, 2, 10, 16, 22, 23, 25, 30] {
            let mut bad = healthy();
            match field {
                0 => bad[0] = 0,
                16 => bad[16..18].copy_from_slice(&2007u16.to_le_bytes()),
                22 => bad[22] = 86,
                23 => bad[23] = 61,
                25 => bad[25] = 2,
                30 => {
                    bad.pop();
                }
                _ => bad[field] += 1,
            }
            let (mut b, _, _) = bus(
                vec![Ok(healthy()), status_error(2, healthy()), Ok(bad)],
                true,
            );
            consume_good(&mut b);
            assert!(b.feedback(target(), 32).is_err(), "field {field}");
            assert_eq!(b.inner.read_count, 3);
        }
    }
    #[test]
    fn two_confirmations_must_be_stable_even_inside_settled_band() {
        let mut moved = healthy();
        moved[16..18].copy_from_slice(&1995u16.to_le_bytes());
        let (mut b, _, _) = bus(
            vec![
                Ok(healthy()),
                status_error(2, healthy()),
                Ok(healthy()),
                Ok(moved),
            ],
            true,
        );
        consume_good(&mut b);
        assert!(
            b.feedback(target(), 32)
                .err()
                .unwrap()
                .to_string()
                .contains("stabilize")
        );
    }
    #[test]
    fn fourth_incident_is_fatal_without_another_confirmation_read() {
        let mut q = vec![Ok(healthy())];
        for _ in 0..3 {
            q.extend([status_error(2, healthy()), Ok(healthy()), Ok(healthy())]);
        }
        q.push(status_error(2, healthy()));
        let (mut b, _, _) = bus(q, true);
        consume_good(&mut b);
        for _ in 0..3 {
            consume_good(&mut b);
        }
        assert!(
            b.feedback(target(), 32)
                .err()
                .unwrap()
                .to_string()
                .contains("budget")
        );
        assert_eq!(b.reviewed, 3);
        assert_eq!(b.inner.read_count, 11);
    }
    #[test]
    fn stop_before_or_during_wait_aborts_and_cleanup_is_not_delayed() {
        for before in [true, false] {
            let (mut b, _, stop) = bus(vec![Ok(healthy()), status_error(2, healthy())], true);
            consume_good(&mut b);
            if before {
                stop.set(true);
            } else {
                b.clock.cancel = Some(stop);
            }
            assert!(
                b.feedback(target(), 32)
                    .err()
                    .unwrap()
                    .is::<hold::StopRequested>()
            );
            assert_eq!(b.inner.read_count, 2);
            let clock = b.clock.now();
            hold::release(&mut b, &[14]).unwrap();
            assert_eq!(b.clock.now(), clock);
            assert_eq!(b.inner.writes, vec![(14, 0x28, vec![0])]);
        }
    }
    #[test]
    fn deadline_checked_before_and_after_read() {
        for after_read in [false, true] {
            let (mut b, _, _) = bus(
                vec![Ok(healthy()), status_error(2, healthy()), Ok(healthy())],
                true,
            );
            if after_read {
                b.inner.advance_after_read = Some((3, b.clock.clone(), Duration::from_millis(81)));
            } else {
                b.clock.extra = Duration::from_millis(80);
            }
            consume_good(&mut b);
            assert!(
                b.feedback(target(), 32)
                    .err()
                    .unwrap()
                    .to_string()
                    .contains("deadline")
            );
            assert_eq!(b.inner.read_count, if after_read { 3 } else { 2 });
        }
    }
    #[test]
    fn direct_read_write_and_release_never_use_review() {
        let (mut b, e, _) = bus(vec![status_error(2, healthy())], true);
        assert!(b.read(14, 0x28, 31).is_err());
        assert!(e.borrow().is_empty());
        b.write(14, 0x2a, &[0, 8]).unwrap();
        hold::release(&mut b, &[14]).unwrap();
        assert_eq!(b.clock.now(), Duration::ZERO);
        assert_eq!(
            b.inner.writes,
            vec![(14, 0x2a, vec![0, 8]), (14, 0x28, vec![0])]
        );
    }
    #[test]
    fn event_output_failure_does_not_return_feedback() {
        let (mut b, _, _) = bus(
            vec![
                Ok(healthy()),
                status_error(2, healthy()),
                Ok(healthy()),
                Ok(healthy()),
            ],
            true,
        );
        consume_good(&mut b);
        b.emit = Box::new(|e| {
            if e["event"] == "encoder_review_recovered" {
                Err("disk full".into())
            } else {
                Ok(())
            }
        });
        assert!(
            b.feedback(target(), 32)
                .err()
                .unwrap()
                .to_string()
                .contains("disk full")
        );
        hold::release(&mut b, &[14]).unwrap();
        assert_eq!(b.inner.writes, vec![(14, 0x28, vec![0])]);
    }
}

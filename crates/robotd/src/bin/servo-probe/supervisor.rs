use super::hold::{AxisCommand, SavedPose};
#[cfg(target_os = "linux")]
use std::{
    cell::{Cell, RefCell},
    fs::{File, OpenOptions},
    io::Read,
    os::unix::fs::OpenOptionsExt,
    thread,
    time::{Duration, Instant},
};
use std::{collections::VecDeque, io};

#[derive(Default)]
struct ControlInput {
    frame: Vec<u8>,
    commands: VecDeque<AxisCommand>,
}

impl ControlInput {
    // The SSH pipe can split or combine frames. Only '.' renews the lease.
    fn feed(&mut self, bytes: &[u8]) -> io::Result<bool> {
        let mut heartbeat = false;
        for &byte in bytes {
            let op = self.frame.first().copied();
            match (op, byte) {
                (None, b'.') => heartbeat = true,
                (None, b'R' | b'F' | b'H' | b'P') => self.frame.push(byte),
                (Some(_), b'\n') => {
                    let command = parse_command(&self.frame)?;
                    if self.commands.len() >= 15 {
                        return Err(invalid_frame());
                    }
                    self.commands.push_back(command);
                    self.frame.clear();
                }
                (Some(b'P'), _)
                    if byte.is_ascii_hexdigit() && self.frame.len() <= SavedPose::HEX_DIGITS =>
                {
                    self.frame.push(byte)
                }
                (Some(b'R' | b'F' | b'H'), b'0'..=b'9') if self.frame.len() < 4 => {
                    self.frame.push(byte)
                }
                _ => return Err(invalid_frame()),
            }
        }
        Ok(heartbeat)
    }
}

fn invalid_frame() -> io::Error {
    io::Error::new(
        io::ErrorKind::InvalidData,
        "invalid workbench control frame",
    )
}

fn parse_command(frame: &[u8]) -> io::Result<AxisCommand> {
    let payload = std::str::from_utf8(&frame[1..]).map_err(|_| invalid_frame())?;
    if frame[0] == b'P' {
        // 14 wire positions followed by 14 expected offset-register words.
        if payload.len() != SavedPose::HEX_DIGITS {
            return Err(invalid_frame());
        }
        let mut pose = SavedPose::default();
        for (word, field) in payload
            .as_bytes()
            .chunks_exact(4)
            .zip(pose.positions.iter_mut().chain(&mut pose.offsets))
        {
            let hex = std::str::from_utf8(word).map_err(|_| invalid_frame())?;
            *field = u16::from_str_radix(hex, 16).map_err(|_| invalid_frame())?;
        }
        return Ok(AxisCommand::Recall(pose));
    }
    let id = payload.parse::<u8>().map_err(|_| invalid_frame())?;
    if id > axeva_core::hd1910::MAX_UNICAST_ID {
        return Err(invalid_frame());
    }
    match frame[0] {
        b'R' => Ok(AxisCommand::Release(id)),
        b'F' => Ok(AxisCommand::Free(id)),
        b'H' => Ok(AxisCommand::Rehold(id)),
        _ => Err(invalid_frame()),
    }
}

#[cfg(target_os = "linux")]
const TIMEOUT: Duration = Duration::from_secs(3);

#[cfg(target_os = "linux")]
pub(super) struct Supervisor {
    input: File,
    control: RefCell<ControlInput>,
    last_seen: Cell<Instant>,
}

#[cfg(target_os = "linux")]
impl Supervisor {
    pub(super) fn connect() -> io::Result<Self> {
        let input = OpenOptions::new()
            .read(true)
            .custom_flags(libc::O_NONBLOCK)
            .open("/dev/stdin")?;
        // A stalled feedback reader must not block the loop that checks the lease
        // and releases the servos. The owner supplies a dedicated stdout pipe.
        let flags = unsafe { libc::fcntl(libc::STDOUT_FILENO, libc::F_GETFL) };
        if flags < 0
            || unsafe { libc::fcntl(libc::STDOUT_FILENO, libc::F_SETFL, flags | libc::O_NONBLOCK) }
                < 0
        {
            return Err(io::Error::last_os_error());
        }
        let start = Instant::now();
        let supervisor = Self {
            input,
            control: RefCell::default(),
            last_seen: Cell::new(start),
        };
        while start.elapsed() < TIMEOUT {
            if supervisor.read_pulse()? {
                return Ok(supervisor);
            }
            thread::sleep(Duration::from_millis(20));
        }
        Err(io::Error::new(
            io::ErrorKind::TimedOut,
            "no workbench heartbeat before arming",
        ))
    }

    fn read_pulse(&self) -> io::Result<bool> {
        let mut bytes = [0_u8; 256];
        match (&self.input).read(&mut bytes) {
            Ok(0) => Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                "workbench disconnected",
            )),
            Ok(n) => {
                let heartbeat = self.control.borrow_mut().feed(&bytes[..n])?;
                if heartbeat {
                    self.last_seen.set(Instant::now());
                }
                Ok(heartbeat)
            }
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
                ) =>
            {
                Ok(false)
            }
            Err(e) => Err(e),
        }
    }

    pub(super) fn take_command(&self) -> Option<AxisCommand> {
        self.control.borrow_mut().commands.pop_front()
    }

    pub(super) fn connected(&self) -> bool {
        self.last_seen.get().elapsed() < TIMEOUT && self.read_pulse().is_ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn commands_survive_fragmentation_and_do_not_renew_lease() {
        let mut input = ControlInput::default();
        assert!(input.feed(b"...R1").unwrap());
        assert!(input.commands.is_empty());
        assert!(!input.feed(b"1\nH2").unwrap());
        assert!(!input.feed(b"0\n").unwrap());
        assert!(input.feed(b"F2\n.").unwrap());
        assert_eq!(
            input.commands.into_iter().collect::<Vec<_>>(),
            vec![
                AxisCommand::Release(11),
                AxisCommand::Rehold(20),
                AxisCommand::Free(2)
            ]
        );
    }

    #[test]
    fn saved_pose_frame_is_bounded_exact_and_little_endian_offset_words_are_preserved() {
        let pose = SavedPose {
            positions: std::array::from_fn(|i| 0x8001 + i as u16),
            offsets: std::array::from_fn(|i| 0x1234 + i as u16),
        };
        let mut frame = b"P".to_vec();
        for word in pose.positions.into_iter().chain(pose.offsets) {
            frame.extend(format!("{word:04x}").as_bytes());
        }
        let mut input = ControlInput::default();
        for part in frame.chunks(7) {
            assert!(!input.feed(part).unwrap());
            assert!(input.commands.is_empty());
        }
        assert!(input.feed(b"\n.").unwrap());
        assert_eq!(input.commands.pop_front(), Some(AxisCommand::Recall(pose)));
        for bad in [b"P0000\n".as_slice(), b"P1z", b"P."] {
            assert!(ControlInput::default().feed(bad).is_err());
        }
        frame.push(b'0');
        assert!(ControlInput::default().feed(&frame).is_err());
    }
    #[test]
    fn malformed_and_excess_frames_are_rejected() {
        for frame in [b"R\n".as_slice(), b"R254\n", b"R1000", b"R1.", b"x"] {
            assert!(ControlInput::default().feed(frame).is_err());
        }
        assert!(ControlInput::default().feed(&b"R1\n".repeat(16)).is_err());
    }
}

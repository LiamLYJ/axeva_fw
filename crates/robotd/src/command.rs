use crate::config::CommandConfig;
use serde::{Deserialize, Serialize};
use std::{
    fs, io,
    os::unix::{fs::MetadataExt, net::UnixDatagram},
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Twist {
    pub vx: f32,
    pub vy: f32,
    pub wz: f32,
}

impl Twist {
    pub fn values(self) -> [f32; 3] {
        [self.vx, self.vy, self.wz]
    }

    fn decode(packet: &[u8], speed_limits: [f32; 3]) -> Option<Self> {
        let value = serde_json::from_slice::<Self>(packet).ok()?;
        // Keep requests within the flat-ground Axeva task's trained command domain.
        let within_range = value
            .values()
            .into_iter()
            .zip(speed_limits)
            .all(|(component, limit)| component.is_finite() && component.abs() <= limit);
        within_range.then_some(value)
    }
}

fn fresh_command(
    latest: Option<(Twist, Instant)>,
    now: Instant,
    timeout: Duration,
) -> (Twist, bool) {
    match latest {
        Some((command, received_at)) if now.duration_since(received_at) < timeout => {
            (command, false)
        }
        _ => (Twist::default(), true),
    }
}

pub struct CommandReceiver {
    socket: UnixDatagram,
    path: PathBuf,
    file_id: (u64, u64),
    latest: Option<(Twist, Instant)>,
    settings: CommandConfig,
    packet: Vec<u8>,
}

impl CommandReceiver {
    pub fn bind(path: &Path, settings: CommandConfig) -> io::Result<Self> {
        let socket = UnixDatagram::bind(path)?;
        let metadata = fs::symlink_metadata(path)?;
        let receiver = Self {
            socket,
            path: path.to_owned(),
            file_id: (metadata.dev(), metadata.ino()),
            latest: None,
            settings,
            packet: vec![0; settings.max_datagram_bytes.get()],
        };
        receiver.socket.set_nonblocking(true)?;
        Ok(receiver)
    }

    pub fn read(&mut self) -> io::Result<(Twist, bool)> {
        for _ in 0..self.settings.max_datagrams_per_tick.get() {
            match self.socket.recv(&mut self.packet) {
                Ok(size) if size < self.packet.len() => {
                    if let Some(command) =
                        Twist::decode(&self.packet[..size], self.settings.speed_limits)
                    {
                        self.latest = Some((command, Instant::now()));
                    }
                }
                Ok(_) => {} // A full receive buffer can be a truncated message.
                Err(error) if error.kind() == io::ErrorKind::WouldBlock => break,
                Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
                Err(error) => return Err(error),
            }
        }
        Ok(fresh_command(
            self.latest,
            Instant::now(),
            Duration::from_millis(self.settings.timeout_ms.get()),
        ))
    }
}

impl Drop for CommandReceiver {
    fn drop(&mut self) {
        if let Ok(metadata) = fs::symlink_metadata(&self.path)
            && (metadata.dev(), metadata.ino()) == self.file_id
        {
            let _ = fs::remove_file(&self.path);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::RuntimeConfig;

    #[test]
    fn velocity_command_is_bounded_and_expires() {
        let settings = RuntimeConfig::test_config().command;
        let timeout = Duration::from_millis(settings.timeout_ms.get());
        let command =
            Twist::decode(br#"{"vx":0.2,"vy":-0.1,"wz":0.3}"#, settings.speed_limits).unwrap();
        for packet in [
            &br#"{"vx":0.31,"vy":0,"wz":0}"#[..],
            br#"{"vx":0,"vy":0,"wz":1e99}"#,
            br#"{"vx":0,"vy":0}"#,
            br#"{"vx":0,"vy":0,"wz":0,"torque":true}"#,
        ] {
            assert!(Twist::decode(packet, settings.speed_limits).is_none());
        }
        let start = Instant::now();
        assert_eq!(
            fresh_command(None, start, timeout),
            (Twist::default(), true)
        );
        assert_eq!(
            fresh_command(
                Some((command, start)),
                start + timeout - Duration::from_millis(1),
                timeout
            ),
            (command, false)
        );
        assert_eq!(
            fresh_command(Some((command, start)), start + timeout, timeout),
            (Twist::default(), true)
        );
    }
}

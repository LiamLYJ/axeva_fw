#[cfg(any(target_os = "linux", test))]
#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
mod board_control;
#[cfg(any(target_os = "linux", test))]
mod board_io;
mod command;
#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
mod config;
mod control;
#[allow(dead_code)]
#[path = "bin/servo-probe/hold.rs"]
mod hold;
mod policy;

use axeva_core::{
    fake::fake_io,
    io::RobotIo,
    model::{JOINT_NAMES, SERVO_MODEL},
};
use clap::Parser;
use command::{CommandReceiver, Twist};
use config::RuntimeConfig;
use control::PolicyState;
use policy::OnnxPolicy;
use std::{
    error::Error,
    io::{self, Write},
    num::{NonZeroU16, NonZeroU64},
    path::PathBuf,
    thread,
    time::{Duration, Instant},
};

#[derive(Parser, Debug)]
#[command(
    version,
    about = "Axeva policy sampling, shadow runs, and board control"
)]
#[command(group(clap::ArgGroup::new("backend").required(true).args(["fake", "board_shadow", "board_control"])))]
#[command(group(clap::ArgGroup::new("board").args(["board_shadow", "board_control"])))]
struct Args {
    /// Use the deterministic fake backend.
    #[arg(long)]
    fake: bool,
    /// Run a finite policy test using real sensors, with servo reads only.
    #[arg(long, requires_all = ["onnx", "ticks"])]
    board_shadow: bool,
    /// Use the policy to command all 14 calibrated servos on the board.
    #[arg(long, requires_all = ["onnx", "command_socket"])]
    board_control: bool,
    /// Runtime settings file.
    #[arg(long)]
    config: Option<PathBuf>,
    /// Override the configured servo UART for board modes.
    #[arg(long, requires = "board")]
    servo_port: Option<String>,
    /// Override the configured IMU I2C device for board modes.
    #[arg(long, requires = "board")]
    imu_bus: Option<PathBuf>,
    /// Joint and IMU mapping for board modes.
    #[arg(long, requires = "board")]
    calibration: Option<PathBuf>,
    /// In board shadow mode, log and discard ticks with an encoder status 0x02.
    #[arg(long, requires = "board_shadow")]
    skip_encoder_fault_samples: bool,
    /// Override the configured sampling rate.
    #[arg(long)]
    hz: Option<NonZeroU16>,
    /// Exit after this many samples; omitted means keep sampling.
    #[arg(long)]
    ticks: Option<NonZeroU64>,
    /// Override the configured logging interval in ticks.
    #[arg(long)]
    print_every: Option<NonZeroU64>,
    /// Axeva feed-forward policy, at the configured training rate.
    #[arg(long)]
    onnx: Option<PathBuf>,
    /// Listen for local JSON velocity commands on this Unix datagram socket.
    #[arg(long, requires = "onnx")]
    command_socket: Option<PathBuf>,
    /// Path to the ONNX Runtime shared library (or use ORT_DYLIB_PATH).
    #[arg(long, requires = "onnx")]
    ort_library: Option<PathBuf>,
}

fn run(
    args: &Args,
    config: &RuntimeConfig,
    io: &mut impl RobotIo,
    mut out: impl Write,
    mut policy: Option<OnnxPolicy>,
    mut commands: Option<CommandReceiver>,
) -> Result<(), Box<dyn Error>> {
    let hz = args.hz.unwrap_or(config.sampling.hz).get();
    let print_every = args
        .print_every
        .unwrap_or(config.sampling.print_every)
        .get();
    let period = Duration::from_secs_f64(1.0 / f64::from(hz));
    let start = Instant::now();
    let mut next = start;
    let mut tick = 0u64;
    let mut overruns = 0u64;
    let mut state = PolicyState::new(config.policy.action_scale);
    let mut armed = false;
    loop {
        #[cfg(target_os = "linux")]
        if args.board_control && board_control::stopped() {
            break;
        }
        tick += 1;
        let last = args.ticks.is_some_and(|n| tick >= n.get());
        let read_start = Instant::now();
        let record = match io.read() {
            Ok(sensors) => {
                let sampled_at = Instant::now();
                let control = if let Some(policy) = &mut policy {
                    let command = commands
                        .as_mut()
                        .map(CommandReceiver::read)
                        .transpose()?
                        .unwrap_or((Twist::default(), true));
                    if args.board_control && armed && command.1 {
                        return Err("velocity command expired while servos were armed".into());
                    }
                    let servo_output = (args.fake || armed).then_some(&mut *io as &mut dyn RobotIo);
                    let sample = state.step(servo_output, &sensors, sampled_at, command, |obs| {
                        policy.infer(obs)
                    });
                    #[cfg(target_os = "linux")]
                    if args.board_control
                        && board_control::stopped()
                        && matches!(
                            sample.as_ref().err().and_then(|error| error.downcast_ref::<axeva_core::io::IoError>()),
                            Some(axeva_core::io::IoError::Device(error))
                                if error.kind() == io::ErrorKind::Interrupted
                        )
                    {
                        break;
                    }
                    let sample = sample?;
                    if args.board_control
                        && !armed
                        && !last
                        && !command.1
                        && command.0.values().iter().any(|&value| value != 0.0)
                    {
                        // The first valid inference precedes torque. Position writes
                        // then start with the next sample taken while armed.
                        io.set_torque(true)?;
                        armed = true;
                    }
                    Some(sample)
                } else {
                    None
                };
                if tick == 1 || tick.is_multiple_of(print_every) || last {
                    let backend = if args.fake {
                        "fake"
                    } else if args.board_control {
                        "board-control"
                    } else {
                        "board-shadow"
                    };
                    let mut record = serde_json::json!({"backend":backend, "servo_model":SERVO_MODEL,
                        "joint_names":JOINT_NAMES,"tick":tick,"elapsed_us":start.elapsed().as_micros(),
                        "requested_hz":hz,"overruns":overruns,"sensors":sensors});
                    if let Some(control) = control {
                        record["control"] = serde_json::to_value(control)?;
                        record["read_us"] = serde_json::to_value(
                            sampled_at.duration_since(read_start).as_micros(),
                        )?;
                    }
                    Some(record)
                } else {
                    None
                }
            }
            Err(axeva_core::io::IoError::Device(error))
                if args.skip_encoder_fault_samples
                    && error.kind() == io::ErrorKind::InvalidData =>
            {
                // No inference, action-history update, or output from a discarded sample.
                Some(serde_json::json!({
                    "backend": "board-shadow", "tick": tick, "discarded_sensor_sample": true,
                    "elapsed_us": start.elapsed().as_micros(), "overruns": overruns,
                    "reason": error.to_string(),
                }))
            }
            Err(error) => return Err(error.into()),
        };
        if let Some(record) = record {
            serde_json::to_writer(&mut out, &record)?;
            writeln!(out)?;
            out.flush()?;
        }
        if last {
            break;
        }
        next += period;
        let now = Instant::now();
        if now > next {
            overruns += 1;
            // Resume from the current time instead of replaying missed ticks.
            next = now + period;
        }
        thread::sleep(next.saturating_duration_since(now));
    }
    Ok(())
}
fn main() -> Result<(), Box<dyn Error>> {
    let args = Args::parse();
    let config = RuntimeConfig::load(args.config.as_deref(), args.fake)?;
    let hz = args.hz.unwrap_or(config.sampling.hz);
    if hz > config.sampling.max_hz {
        return Err(format!(
            "sampling rate exceeds the configured maximum of {} Hz",
            config.sampling.max_hz
        )
        .into());
    }
    let Some(model) = &args.onnx else {
        return run(
            &args,
            &config,
            &mut fake_io(),
            io::stdout().lock(),
            None,
            None,
        );
    };
    if hz != config.policy.trained_hz {
        return Err(format!(
            "Axeva policy control requires {} Hz",
            config.policy.trained_hz
        )
        .into());
    }
    let policy = OnnxPolicy::load(model, args.ort_library.as_deref(), &config.policy)?;
    let commands = args
        .command_socket
        .as_deref()
        .map(|path| CommandReceiver::bind(path, config.command))
        .transpose()?;
    if args.board_shadow || args.board_control {
        #[cfg(target_os = "linux")]
        {
            if args.board_control {
                board_control::install_stop_handlers()?;
            }
            let mut board = board_io::BoardIo::open(
                args.servo_port
                    .as_deref()
                    .unwrap_or(&config.board.servo_port),
                args.imu_bus.as_deref().unwrap_or(&config.board.imu_bus),
                args.calibration
                    .as_deref()
                    .unwrap_or(&config.board.calibration),
                args.board_control,
                &config.board,
                config.servo_control.clone(),
            )?;
            let result = run(
                &args,
                &config,
                &mut board,
                io::stdout().lock(),
                Some(policy),
                commands,
            );
            if args.board_control
                && let Err(release) = board.set_torque(false)
            {
                return match result {
                    Ok(()) => Err(release.into()),
                    Err(run) => Err(format!("{run}; servo release failed: {release}").into()),
                };
            }
            return result;
        }
        #[cfg(not(target_os = "linux"))]
        return Err("board modes require Linux UART and i2c-dev".into());
    }
    let mut devices = fake_io();
    // FakeServos follows targets only with its simulated torque enabled.
    devices.set_torque(true)?;
    let result = run(
        &args,
        &config,
        &mut devices,
        io::stdout().lock(),
        Some(policy),
        commands,
    );
    let released = devices.set_torque(false);
    result?;
    released?;
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn explicit_backend_and_positive_rates_are_required() {
        for args in [
            vec!["robotd"],
            vec!["robotd", "--fake", "--hz", "0"],
            vec!["robotd", "--fake", "--ticks", "0"],
            vec!["robotd", "--fake", "--print-every", "0"],
            vec!["robotd", "--board-shadow", "--onnx", "policy.onnx"],
            vec!["robotd", "--board-control", "--onnx", "policy.onnx"],
            vec![
                "robotd",
                "--board-control",
                "--board-shadow",
                "--onnx",
                "policy.onnx",
                "--command-socket",
                "cmd.sock",
                "--ticks",
                "5",
            ],
            vec![
                "robotd",
                "--board-control",
                "--onnx",
                "policy.onnx",
                "--command-socket",
                "cmd.sock",
                "--skip-encoder-fault-samples",
            ],
            vec!["robotd", "--fake", "--servo-port", "/dev/ttyS1"],
            vec!["robotd", "--fake", "--skip-encoder-fault-samples"],
        ] {
            assert!(Args::try_parse_from(args).is_err());
        }
    }

    #[test]
    fn board_control_accepts_board_options_and_needs_no_tick_limit() {
        let args = Args::try_parse_from([
            "robotd",
            "--board-control",
            "--onnx",
            "policy.onnx",
            "--command-socket",
            "cmd.sock",
            "--calibration",
            "calibration.json",
            "--servo-port",
            "/dev/ttyS1",
            "--imu-bus",
            "/dev/i2c-0",
        ])
        .unwrap();
        assert!(args.board_control);
        assert!(args.ticks.is_none());
    }
    #[test]
    fn finite_run_reports_fourteen_joints_and_imu() {
        let args = Args::try_parse_from(["robotd", "--fake", "--ticks", "1"]).unwrap();
        let mut out = Vec::new();
        run(
            &args,
            &RuntimeConfig::test_config(),
            &mut fake_io(),
            &mut out,
            None,
            None,
        )
        .unwrap();
        let v: serde_json::Value = serde_json::from_slice(&out).unwrap();
        assert_eq!(v["tick"], 1);
        assert_eq!(v["backend"], "fake");
        assert_eq!(
            v["sensors"]["joints"]["positions_rad"]
                .as_array()
                .unwrap()
                .len(),
            14
        );
        assert_eq!(
            v["sensors"]["imu"]["orientation_wxyz"],
            serde_json::json!([1., 0., 0., 0.])
        );
    }
}

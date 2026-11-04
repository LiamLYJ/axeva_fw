use clap::Parser;
use rescuer_core::{
    fake::fake_io,
    io::RobotIo,
    model::{JOINT_NAMES, SERVO_MODEL},
};
use std::{
    error::Error,
    io::{self, Write},
    num::NonZeroU64,
    thread,
    time::{Duration, Instant},
};

#[derive(Parser, Debug)]
#[command(version, about = "Rescuer IMU and servo sampling bring-up")]
struct Args {
    /// Explicit fake backend. Physical HD-1910 and AX IMU drivers are not connected yet.
    #[arg(long, required = true)]
    fake: bool,
    #[arg(long, default_value_t=50, value_parser=clap::value_parser!(u16).range(1..=1000))]
    hz: u16,
    /// Exit after this many samples; omitted means keep sampling.
    #[arg(long)]
    ticks: Option<NonZeroU64>,
    #[arg(long, default_value = "50")]
    print_every: NonZeroU64,
}
fn run(args: &Args, mut io: impl RobotIo, mut out: impl Write) -> Result<(), Box<dyn Error>> {
    let period = Duration::from_secs_f64(1.0 / f64::from(args.hz));
    let start = Instant::now();
    let mut next = start;
    let mut tick = 0u64;
    let mut overruns = 0u64;
    loop {
        tick += 1;
        let sensors = io.read()?;
        let last = args.ticks.is_some_and(|n| tick >= n.get());
        if tick == 1 || tick.is_multiple_of(args.print_every.get()) || last {
            let record = serde_json::json!({"backend":"fake", "servo_model":SERVO_MODEL,
                "joint_names":JOINT_NAMES,"tick":tick,"elapsed_us":start.elapsed().as_micros(),
                "requested_hz":args.hz,"overruns":overruns,"sensors":sensors});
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
            next = now + period;
        }
        thread::sleep(next.saturating_duration_since(now));
    }
    Ok(())
}
fn main() -> Result<(), Box<dyn Error>> {
    let args = Args::parse();
    run(&args, fake_io(), io::stdout().lock())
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
        ] {
            assert!(Args::try_parse_from(args).is_err());
        }
    }
    #[test]
    fn finite_run_reports_fourteen_joints_and_imu() {
        let args = Args::try_parse_from(["robotd", "--fake", "--ticks", "1"]).unwrap();
        let mut out = Vec::new();
        run(&args, fake_io(), &mut out).unwrap();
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

use clap::Parser;
use std::{num::NonZeroU64, path::PathBuf};

#[derive(Debug, Parser)]
#[command(about = "QMI8658A on Linux i2c-dev; identity only unless --samples is specified")]
struct Args {
    #[arg(long, default_value = "/dev/i2c-0")]
    bus: PathBuf,
    #[arg(long,default_value="0x6a",value_parser=parse_address)]
    address: u16,
    /// Configure the volatile sensor registers and read this many fresh samples.
    #[arg(long)]
    samples: Option<NonZeroU64>,
    #[arg(long,default_value_t=50,value_parser=clap::value_parser!(u16).range(1..=100))]
    hz: u16,
}
fn parse_address(s: &str) -> Result<u16, String> {
    let v = if let Some(h) = s.strip_prefix("0x") {
        u16::from_str_radix(h, 16)
    } else {
        s.parse()
    }
    .map_err(|e| format!("invalid address: {e}"))?;
    if ![0x6a, 0x6b].contains(&v) {
        return Err("QMI8658A address must be 0x6a or 0x6b".into());
    }
    Ok(v)
}

#[cfg(target_os = "linux")]
fn run(args: Args) -> Result<(), Box<dyn std::error::Error>> {
    use rescuer_core::qmi8658::Qmi8658;
    use std::{
        io::{self, Write},
        thread,
        time::{Duration, Instant},
    };
    let bus = robotd::linux_i2c::I2cDevice::open(&args.bus, args.address)?;
    let mut sensor = Qmi8658::new(bus);
    let (who, revision) = sensor.identity()?;
    let mut out = io::stdout().lock();
    writeln!(
        out,
        "{}",
        serde_json::json!({"event":"identity","bus":args.bus,
        "address":args.address,"who_am_i":who,"revision":revision})
    )?;
    let Some(samples) = args.samples else {
        return Ok(());
    };
    sensor.configure()?;
    let period = Duration::from_secs_f64(1. / f64::from(args.hz));
    let start = Instant::now();
    let mut next = start;
    let mut overruns = 0;
    for tick in 1..=samples.get() {
        let sample = sensor.sample(Duration::from_millis(200))?;
        writeln!(
            out,
            "{}",
            serde_json::json!({"event":"sample","tick":tick,
            "elapsed_us":start.elapsed().as_micros(),"requested_hz":args.hz,
            "frame":"sensor","orientation_wxyz":null,"sample":sample})
        )?;
        out.flush()?;
        if tick == samples.get() {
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
    writeln!(
        out,
        "{}",
        serde_json::json!({"event":"complete","samples":samples.get(),
        "elapsed_us":start.elapsed().as_micros(),"overruns":overruns})
    )?;
    Ok(())
}
#[cfg(not(target_os = "linux"))]
fn run(_: Args) -> Result<(), Box<dyn std::error::Error>> {
    Err(
        "IMU access requires Linux i2c-dev; cross-build with scripts/build-ax.sh and run on AX"
            .into(),
    )
}
fn main() -> Result<(), Box<dyn std::error::Error>> {
    run(Args::parse())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn validates_probe_arguments() {
        for a in [
            ["imu-probe", "--address", "0x68"],
            ["imu-probe", "--samples", "0"],
            ["imu-probe", "--hz", "0"],
            ["imu-probe", "--hz", "101"],
        ] {
            assert!(Args::try_parse_from(a).is_err());
        }
        assert!(
            Args::try_parse_from(["imu-probe"])
                .unwrap()
                .samples
                .is_none()
        );
    }
}

//! Read an initial ChSystemNSC flywheel archive on standard input, optionally
//! change a constant by object ID, and write ChArchiveInJSON-compatible JSON.
//! Use `--resume` alone to restore the motor offsets in a mid-run checkpoint.
use chrono_rs::chrono_archive::SystemArchive;
use std::io::{self, Read};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut input = String::new();
    io::stdin().take((4 << 20) + 1).read_to_string(&mut input)?;
    let mut args = std::env::args().skip(1);
    let first = args.next();
    let model = if first.as_deref() == Some("--resume") {
        if args.next().is_some() {
            return Err("--resume does not accept speed edits".into());
        }
        SystemArchive::from_checkpoint(&input).ok_or("unsupported Chrono checkpoint")?
    } else {
        let mut model = SystemArchive::parse(&input).ok_or("unsupported Chrono archive")?;
        if let Some(id) = first {
            let value = args
                .next()
                .ok_or("expected a function ID and a speed in radians per second")?;
            if args.next().is_some() || !model.set_constant(id.parse()?, value.parse()?) {
                return Err("expected a constant motor function ID and a finite speed".into());
            }
        }
        model
    };
    println!("{}", model.to_json().ok_or("failed to encode archive")?);
    Ok(())
}

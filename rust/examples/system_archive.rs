//! Read a ChSystemNSC flywheel archive on standard input and write ChArchiveInJSON-compatible JSON.
//! An initial model accepts a constant function ID and replacement speed.
//! Use `--resume` for a mid-run checkpoint and `--save STEPS DT` after either
//! input mode to advance the simulation and write its new checkpoint.
use chrono_rs::chrono_archive::SystemArchive;
use std::io::{self, Read};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut input = String::new();
    io::stdin().take((4 << 20) + 1).read_to_string(&mut input)?;
    let mut args = std::env::args().skip(1).peekable();
    let resume = args.next_if(|arg| arg == "--resume").is_some();
    let mut model = if resume {
        SystemArchive::from_checkpoint(&input).ok_or("unsupported Chrono checkpoint")?
    } else {
        SystemArchive::parse(&input).ok_or("unsupported Chrono archive")?
    };
    let args = args.collect::<Vec<_>>();
    let json = match args.as_slice() {
        [flag, steps, dt] if flag == "--save" => {
            let steps = steps.parse::<std::num::NonZeroU32>()?;
            let dt = dt.parse::<f64>()?;
            if !dt.is_finite() || dt <= 0. {
                return Err("expected a positive finite timestep".into());
            }
            let mut simulation = model.simulation().ok_or("unsupported simulation")?;
            for _ in 0..steps.get() {
                simulation.step(dt).ok_or("simulation step failed")?;
            }
            simulation
                .checkpoint_json()
                .ok_or("failed to encode checkpoint")?
        }
        [] => model.to_json().ok_or("failed to encode archive")?,
        [id, speed] if !resume && id != "--save" => {
            if !model.set_constant(id.parse()?, speed.parse()?) {
                return Err("expected a constant motor function ID and a finite speed".into());
            }
            model.to_json().ok_or("failed to encode archive")?
        }
        _ => return Err("expected [--resume] [--save STEPS DT] or ID SPEED".into()),
    };
    println!("{json}");
    Ok(())
}

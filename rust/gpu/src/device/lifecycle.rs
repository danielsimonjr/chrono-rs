//! Process-isolated Vulkan lifecycle check. Each transfer moves the only
//! application handle. No resource or queue clones escape the producer.
use super::{lock, Error, Gpu, Options, OPEN};
use std::{
    cell::Cell,
    sync::{mpsc, Barrier},
    thread,
    time::{Duration, Instant},
};

type Span = (Instant, Instant);
thread_local! {
    static OPENED: Cell<Option<Span>> = const { Cell::new(None) };
}

// Both timestamps are taken inside OPEN. Time queued on the mutex cannot
// cause an apparent overlap with a consumer's final release.
pub(super) fn opened(start: Instant) {
    OPENED.set(Some((start, Instant::now())));
}

#[test]
#[ignore = "run in a fresh process with lifecycle.py on lavapipe"]
fn transfer_and_release() {
    let options = Options::from_env().unwrap();
    let serial = std::env::var_os("CHRONO_SERIAL_RELEASE").is_some();
    let run: usize = std::env::var("CHRONO_RUN")
        .unwrap_or_default()
        .parse()
        .unwrap_or_default();
    let start = Barrier::new(3);
    let mut opens = Vec::new();
    let mut drops = Vec::new();
    let mut missing = false;
    thread::scope(|scope| {
        let mut producers = Vec::new();
        let mut consumers = Vec::new();
        for lane in 0..3 {
            let (tx, rx) = mpsc::sync_channel::<Gpu>(1);
            let barrier = &start;
            producers.push(scope.spawn(move || {
                let mut spans = Vec::new();
                barrier.wait();
                for round in 0..20 {
                    thread::sleep(Duration::from_micros(
                        ((run + 11 * lane + 23 * round) % 193) as u64,
                    ));
                    let gpu = match Gpu::new(options) {
                        Ok(gpu) => gpu,
                        Err(Error::NoAdapter(reason)) => {
                            eprintln!("No adapter: {reason}");
                            return (spans, true);
                        }
                        Err(error) => panic!("device open failed: {error}"),
                    };
                    assert!(gpu.is_software());
                    assert_eq!(gpu.info().backend, wgpu::Backend::Vulkan);
                    if round == 0 && lane == 0 {
                        println!("adapter: {:?}", gpu.info());
                    }
                    spans.push(OPENED.take().unwrap());
                    tx.send(gpu).unwrap();
                }
                (spans, false)
            }));
            consumers.push(scope.spawn(move || {
                let mut spans = Vec::new();
                for (round, gpu) in rx.into_iter().enumerate() {
                    thread::sleep(Duration::from_micros(
                        ((run + 41 * round + 37 * lane) % 311) as u64,
                    ));
                    let guard = serial.then(|| lock(&OPEN));
                    let before = Instant::now();
                    drop(gpu);
                    spans.push((before, Instant::now()));
                    drop(guard);
                }
                spans
            }));
        }
        for p in producers {
            let (batch, absent) = p.join().unwrap();
            opens.extend(batch);
            missing |= absent;
        }
        for c in consumers {
            drops.extend(c.join().unwrap());
        }
    });
    assert_eq!(opens.len(), drops.len());
    if missing {
        println!("LIFECYCLE unavailable {}", opens.len());
        return;
    }
    assert_eq!(opens.len(), 60);
    let overlaps = drops
        .iter()
        .filter(|&&(a, b)| opens.iter().any(|&(x, y)| x < b && a < y))
        .count();
    if serial {
        assert_eq!(overlaps, 0);
    }
    println!(
        "LIFECYCLE completed {} {} {overlaps}",
        opens.len(),
        drops.len()
    );
}

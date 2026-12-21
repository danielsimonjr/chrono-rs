use chrono_rs::timer::{Reading, Timer, WallTimer};

#[test]
fn replay_cpp_intervals_and_spin_deadlines() {
    let mut timer = Timer::default();
    timer.start_at(0, false);
    let mut rows = 0;
    for line in include_str!("core-timer.csv").lines() {
        let fields: Vec<_> = line.split(',').collect();
        let [op, ns, step, after, seconds, ms, us, alias] = fields[..] else {
            panic!("bad fixture row {line}");
        };
        let mut now = ns.parse().unwrap();
        match op {
            "0" => (),
            "1" | "2" => timer.start_at(now, op == "2"),
            "3" => timer.stop_at(now).unwrap(),
            "4" => timer.reset(),
            "5" => timer
                .spin_with(
                    step.parse().unwrap(),
                    || {
                        let instant = now;
                        now += 1_000_000;
                        instant
                    },
                    |_| {},
                )
                .unwrap(),
            _ => panic!("bad operation {op}"),
        }
        assert_eq!(now, after.parse::<u64>().unwrap());
        let actual = timer.read_at(now).unwrap();
        assert_eq!(
            actual,
            Reading {
                seconds: seconds.parse().unwrap(),
                milliseconds: ms.parse().unwrap(),
                microseconds: us.parse().unwrap(),
            },
            "{line}"
        );
        assert_eq!(actual.seconds, alias.parse::<f64>().unwrap());
        rows += 1;
    }
    assert_eq!(rows, 22);
}

#[test]
fn invalid_readings_do_not_finish_an_interval() {
    let mut timer = Timer::default();
    assert_eq!(timer.read_at(0), Some(Reading::default()));
    assert_eq!(timer.spin_with(1., || 10, |_| unreachable!()), None);
    timer.start_at(100, false);
    assert_eq!(timer.read_at(99), None);
    assert_eq!(timer.stop_at(99), None);
    for step in [-1., f64::INFINITY, f64::NAN] {
        assert_eq!(timer.remaining_at(101, step), None);
    }
    assert!(timer.running());
    timer.stop_at(1100).unwrap();
    assert_eq!(timer.read_at(1100).unwrap().microseconds, 1);
}

#[test]
fn native_monotonic_timer() {
    let mut timer = WallTimer::realtime();
    timer.spin(0.).unwrap();
    let running = timer.read();
    timer.stop();
    assert!(timer.read().seconds >= running.seconds);
    assert_eq!(timer.spin(0.), None);
    timer.reset();
    assert_eq!(timer.read(), Reading::default());
}

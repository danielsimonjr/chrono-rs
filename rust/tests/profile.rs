use chrono_rs::profiler::Profiler;

fn snapshot(p: &Profiler, phase: usize, now: u64, result: &mut Vec<[f64; 7]>) {
    let names = ["Root", "Step", "Contact", "Solver", "Jacobian", "Export"];
    let elapsed = p.elapsed_ms(now).unwrap();
    for entry in p.entries() {
        let name = names.iter().position(|&name| name == entry.name).unwrap();
        result.push([
            phase as f64,
            entry.depth as f64,
            name as f64,
            entry.calls as f64,
            entry.milliseconds as f64,
            p.frames() as f64,
            elapsed as f64,
        ]);
    }
}

#[test]
fn hierarchical_samples_follow_chrono_order_and_float_timing() {
    let mut p = Profiler::new(100);
    let mut actual = Vec::new();
    snapshot(&p, 0, 100, &mut actual);
    p.start("Step", 110).unwrap();
    p.start("Contact", 135).unwrap();
    p.stop(196).unwrap();
    p.start("Solver", 200).unwrap();
    p.start("Solver", 220).unwrap();
    p.start("Jacobian", 230).unwrap();
    p.stop(245).unwrap();
    p.stop(250).unwrap();
    snapshot(&p, 1, 255, &mut actual);
    p.stop(271).unwrap();
    p.stop(300).unwrap();
    p.increment_frame().unwrap();
    p.start("Export", 320).unwrap();
    p.stop(347).unwrap();
    snapshot(&p, 2, 360, &mut actual);
    p.start("Step", 400).unwrap();
    p.start("Solver", 425).unwrap();
    p.stop(500).unwrap();
    p.start("Jacobian", 510).unwrap();
    p.stop(515).unwrap();
    p.stop(550).unwrap();
    p.increment_frame().unwrap();
    snapshot(&p, 3, 590, &mut actual);
    p.reset(600).unwrap();
    snapshot(&p, 4, 605, &mut actual);
    p.start("Step", 611).unwrap();
    p.start("Contact", 634).unwrap();
    p.stop(103040).unwrap();
    p.stop(103550).unwrap();
    p.increment_frame().unwrap();
    snapshot(&p, 5, 103802, &mut actual);
    p.clear_nodes().unwrap();
    snapshot(&p, 6, 103912, &mut actual);
    let reference = include_str!("profile.csv");
    assert_eq!(actual.len(), reference.lines().count());
    for (entry, line) in actual.iter().zip(reference.lines()) {
        let values = line
            .split(',')
            .map(|v| v.parse::<f64>().unwrap())
            .collect::<Vec<_>>();
        assert_eq!(entry.as_slice(), values);
    }
}

#[test]
fn invalid_transitions_do_not_damage_open_samples() {
    let mut tree = Profiler::new(100);
    assert!(tree.stop(101).is_none());
    assert!(tree.start("", 120).is_none());
    tree.start("Piston α", 130).unwrap();
    assert!(tree.stop(129).is_none());
    assert!(tree.start("Invalid", 99).is_none());
    assert!(tree.reset(200).is_none());
    assert!(tree.clear_nodes().is_none());
    tree.stop(1130).unwrap();
    assert_eq!(tree.entries().last().unwrap().milliseconds, 1.);
}

#[test]
fn cursor_and_reports_match_chrono() {
    let mut p = Profiler::new(104100);
    assert_eq!(p.dump(104100).unwrap(), "");
    let names = ["Root", "Step", "Contact", "Solver", "Jacobian", "Export"];
    let mut ticks = [
        104120, 104140, 104210, 104270, 104300, 104320, 104395, 104410, 104520, 104620, 104670,
        104810,
    ]
    .into_iter();
    let mut clock = || ticks.next().unwrap();
    {
        let mut step = p.sample("Step", &mut clock).unwrap();
        drop(step.sample("Contact").unwrap());
        let mut solver = step.sample("Solver").unwrap();
        let mut recurse = solver.sample("Solver").unwrap();
        drop(recurse.sample("Jacobian").unwrap());
    }
    drop(p.sample("Export", &mut clock).unwrap());
    p.increment_frame().unwrap();
    p.increment_frame().unwrap();
    let mut c = p.cursor();
    let independent = c;
    for line in include_str!("profile-cursor.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|n| n.parse().unwrap()).collect();
        match row[0] as usize {
            0 => {}
            1 => c.first(),
            2 => c.advance(),
            3 => {
                c.enter_child(row[1] as usize);
            }
            4 => c.enter_parent(),
            _ => unreachable!(),
        }
        assert_eq!(c.is_root(), row[2] == 1.);
        assert_eq!(c.is_done(), row[3] == 1.);
        for (entry, i) in [(Some(c.parent()), 4), (c.current(), 7)] {
            if let Some(e) = entry {
                assert_eq!(e.name, names[row[i] as usize]);
                assert_eq!(e.calls, row[i + 1] as u32);
                assert_eq!(e.milliseconds as f64, row[i + 2]);
            } else {
                assert_eq!(row[i], -1.);
            }
        }
    }
    assert!(independent.is_root());
    assert_eq!(independent.current().unwrap().name, "Export");
    assert!(c.dump(104000, 0).is_none());
    assert!(c.dump(105100, 4097).is_none());
    let mut report = p.dump(105100).unwrap() + &c.dump(105100, 2).unwrap();
    p.reset(105110).unwrap();
    p.start("Export", 105150).unwrap();
    p.stop(105210).unwrap();
    report += &p.dump(105210).unwrap();
    assert_eq!(report, include_str!("profile-report.txt"));
}

#[test]
fn scope_ends_on_early_return_and_decreasing_end_tick() {
    let mut p = Profiler::new(0);
    let mut ticks = [50, 5, 100, 105].into_iter();
    let mut clock = || ticks.next().unwrap();
    let attempt = |p: &mut Profiler, clock: &mut dyn FnMut() -> u64| -> Option<()> {
        let _guard = p.sample("Attempt", clock)?;
        None
    };
    assert_eq!(attempt(&mut p, &mut clock), None);
    drop(p.sample("Retry", &mut clock).unwrap());
    assert_eq!(p.cursor().current().unwrap().milliseconds, 0.005);
    assert!(p.clear_nodes().is_some());
}

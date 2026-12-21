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

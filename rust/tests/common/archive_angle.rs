use chrono_rs::chrono_archive::Simulation;

pub const DT: f64 = 1. / 128.;
pub const MODELS: [&str; 4] = [
    include_str!("../archive-angle-0.json"),
    include_str!("../archive-angle-1.json"),
    include_str!("../archive-angle-2.json"),
    include_str!("../archive-angle-3.json"),
];

pub fn check_step(sim: &Simulation, case: usize, step: i32, rows: &mut std::str::Lines<'_>) {
    assert_eq!(sim.time(), f64::from(step) * DT);
    for (id, body) in sim.bodies().iter().enumerate() {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|x| x.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 19);
        assert_eq!(
            row[..4],
            [case as f64, f64::from(step), id as f64, sim.time()]
        );
        let (p, q, v, w) = (
            body.position,
            body.orientation,
            body.velocity,
            body.angular_velocity,
        );
        let actual = [
            p.x,
            p.y,
            p.z,
            q.w,
            q.x,
            q.y,
            q.z,
            v.x,
            v.y,
            v.z,
            w.x,
            w.y,
            w.z,
            sim.torque(0).unwrap(),
            sim.torque(1).unwrap_or_default(),
        ];
        for (field, (&a, &b)) in actual.iter().zip(&row[4..]).enumerate() {
            assert!(
                (a - b).abs() < 1e-10,
                "case {case} step {step} body {id} field {field}: {a} vs {b}"
            );
        }
    }
}

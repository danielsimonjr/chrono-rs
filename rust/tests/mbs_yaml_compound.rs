//! Compound SMC contacts built by ChParserMbsYAML::CreateSystem and Populate.
//! Probe the centered box, offset sphere, transverse cylinder, then all three.
use chrono_rs::{mbs_yaml::Model, physics::Smc};
use std::collections::BTreeMap;

const SCENE: &str = include_str!("mbs-yaml-compound.yaml");
const BLOCK: &str = include_str!("mbs-build-compound-model.yaml");
const PROBES: &str = include_str!("mbs-yaml-compound-probes.yaml");
const SOLVER: &str = include_str!("../../data/yaml/mbs/solver_nonstiff.yaml");
const REFERENCE: &str = include_str!("mbs-yaml-compound.csv");

fn build(case: usize) -> Model {
    let mut groups = PROBES.split("# probe\n");
    let mut model = format!("{BLOCK}{}", groups.next().unwrap());
    for (index, shape) in groups.enumerate() {
        if case >= 3 || case == index {
            model.push_str(shape);
        }
    }
    if case == 4 {
        model = model.replacen("material: steel", "material: rubber", 1);
    }
    let files = BTreeMap::from([("model.yaml", model.as_str()), ("solver.yaml", SOLVER)]);
    Model::parse(SCENE, &files).unwrap()
}

#[test]
fn compound_contacts_follow_the_compiled_parser() {
    let mut rows = REFERENCE.lines();
    for case in 0..5 {
        let mut model = build(case);
        assert_eq!(model.system().smc().unwrap().effective_radius, Some(0.2));
        let bodies = model.system().bodies();
        assert_eq!(bodies.len(), 2);
        assert_eq!(bodies[0].collision_shape_count(), 3);
        assert_eq!(
            bodies[1].collision_shape_count(),
            if case >= 3 { 3 } else { 1 }
        );
        for step in 0..=100 {
            if step != 0 {
                model.step().unwrap();
            }
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 17);
            assert_eq!(row[..2], [case as f64, f64::from(step)]);
            let world = model.system();
            assert_eq!(
                world.contact_reports().len() as f64,
                row[2],
                "case {case}, step {step}"
            );
            let b = &world.bodies()[0];
            let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
            let actual = [
                world.time(),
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
            ];
            for (column, (value, expected)) in actual.iter().zip(&row[3..]).enumerate() {
                // The first impulse agrees to roundoff. Later, the single-precision
                // Bullet witnesses diverge slightly. Measured peak errors in pose
                // and velocity were 1.41e-10 and 1.60e-8 for box/sphere contacts,
                // 1.94e-9 and 7.82e-7 when the cylinder also touches a probe.
                let bound = match (step, column, case) {
                    (0 | 1, _, _) | (_, 0, _) => 1e-12,
                    (_, 1..=7, 0 | 1) => 3e-10,
                    (_, 1..=7, _) => 4e-9,
                    (_, _, 0 | 1) => 4e-8,
                    _ => 1.5e-6,
                };
                assert!(
                    (value - expected).abs() <= bound,
                    "case {case}, step {step}, column {column}: {value} vs {expected}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
    assert_eq!(Smc::default().effective_radius, None);
}

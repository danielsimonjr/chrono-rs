//! Compound SMC and NSC contacts built by ChParserMbsYAML::CreateSystem and Populate.
//! Probe the centered box, offset sphere, transverse cylinder, then all three.
use chrono_rs::{
    joints::Solver,
    mbs_yaml::{Model, Part},
    physics::Smc,
};
use std::collections::BTreeMap;

const SCENE: &str = include_str!("mbs-yaml-compound.yaml");
const BLOCK: &str = include_str!("mbs-build-compound-model.yaml");
const PROBES: &str = include_str!("mbs-yaml-compound-probes.yaml");
const SOLVER: &str = include_str!("../../data/yaml/mbs/solver_nonstiff.yaml");
const REFERENCE: &str = include_str!("mbs-yaml-compound.csv");

fn input(case: usize) -> (String, String) {
    let nsc = case >= 5;
    let i = case % 5;
    let mut groups = PROBES.split("# probe\n");
    let head = groups.next().unwrap();
    let mut solver = SOLVER.to_owned();
    let mut model = if nsc {
        solver = solver.replace("SMC", "NSC");
        if case < 10 {
            solver = solver.replace("Barzilai_Borwein", "PSOR");
        } else if case >= 15 {
            solver = solver.replace("Barzilai_Borwein", "APGD");
        }
        let (block, _) = BLOCK.split_once("          - type: cylinder").unwrap();
        let mut text = block.to_owned();
        if i >= 3 {
            text = text.replace(
                "mass: 2",
                "initial_linear_velocity: [2, 0, 0]\n      mass: 2",
            );
        }
        text + &head.replace("friction: 0.5", "friction: 0.9")
    } else {
        format!("{BLOCK}{head}")
    };
    for (index, shape) in groups.enumerate() {
        let include = if nsc {
            (index == 0 && i != 1) || (index == 1 && matches!(i, 1 | 2))
        } else {
            i >= 3 || i == index
        };
        if include {
            model.push_str(shape);
        }
    }
    if i == 4 {
        model = model.replacen("material: steel", "material: rubber", 1);
    }
    (model, solver)
}

fn build(model: &str, solver: &str) -> Result<Model, chrono_rs::mbs_yaml::BuildError> {
    let files = BTreeMap::from([("model.yaml", model), ("solver.yaml", solver)]);
    Model::parse(SCENE, &files)
}

#[test]
fn nsc_rejects_unverified_shapes_and_solvers() {
    let (block, solver) = input(5);
    assert_eq!(build(BLOCK, &solver).unwrap_err().part, Part::Contact);
    let err = build(&block, &solver.replace("PSOR", "SPARSE_LU")).unwrap_err();
    assert_eq!(err.part, Part::Solver);
    assert_eq!(err.name, "SPARSE_LU");
    let apgd = solver.replace("PSOR", "APGD");
    assert_eq!(build(BLOCK, &apgd).unwrap_err().part, Part::Contact);
    let err = build(&block, &solver.replace("Euler_implicit_linearized", "HHT")).unwrap_err();
    assert_eq!(err.part, Part::Integrator);
    assert_eq!(err.name, "HHT");
}

#[test]
fn compound_contacts_follow_the_compiled_parser() {
    let mut rows = REFERENCE.lines();
    for case in 0..20 {
        let (text, solver) = input(case);
        let mut model = build(&text, &solver).unwrap();
        let nsc = case >= 5;
        if nsc {
            assert!(model.system().nsc().is_some());
            assert_eq!(
                model.system().joint_solver,
                match case {
                    5..=9 => Solver::ChronoPsor,
                    10..=14 => Solver::ChronoBb,
                    _ => Solver::Apgd,
                }
            );
        } else {
            assert_eq!(model.system().smc().unwrap().effective_radius, Some(0.2));
        }
        let bodies = model.system().bodies();
        assert_eq!(bodies.len(), 2);
        assert_eq!(bodies[0].collision_shape_count(), if nsc { 2 } else { 3 });
        assert_eq!(
            bodies[1].collision_shape_count(),
            match case {
                3 | 4 => 3,
                7 | 12 | 17 => 2,
                _ => 1,
            }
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
                // The first SMC impulse agrees to roundoff. Later, the single-precision
                // Bullet witnesses diverge slightly. Measured peak errors in pose
                // and velocity were 1.41e-10 and 1.60e-8 for box/sphere contacts,
                // 1.94e-9 and 7.82e-7 when the cylinder also touches a probe.
                let bound = if nsc {
                    nsc_bound(case % 5, step, column)
                } else {
                    match (step, column, case) {
                        (0 | 1, _, _) | (_, 0, _) => 1e-12,
                        (_, 1..=7, 0 | 1) => 3e-10,
                        (_, 1..=7, _) => 4e-9,
                        (_, _, 0 | 1) => 4e-8,
                        _ => 1.5e-6,
                    }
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

// The offset sphere's first NSC impulse differs by 5.52e-9 in velocity:
// Bullet's witnesses are single precision. Over 100 steps the pose and
// velocity errors reach 5.78e-11 and 3.34e-8. Sliding at mu=0.9 reaches
// 4.22e-9 and 3.37e-6. Keep tighter limits on all other impulses.
fn nsc_bound(probe: usize, step: i32, column: usize) -> f64 {
    match (step, column, probe) {
        (0, _, _) | (_, 0, _) | (1, 1..=7, _) => 1e-12,
        (1, _, 1) => 6e-9,
        (1, _, _) => 1e-12,
        (_, 1..=7, 4) => 5e-9,
        (_, 1..=7, _) => 1e-10,
        (_, _, 4) => 4e-6,
        _ => 4e-8,
    }
}

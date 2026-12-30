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
fn nsc_rejects_unsupported_solvers_and_integrators() {
    let (block, solver) = input(5);
    let err = build(&block, &solver.replace("PSOR", "SPARSE_LU")).unwrap_err();
    assert_eq!(err.part, Part::Solver);
    assert_eq!(err.name, "SPARSE_LU");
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

// Isolate the cylinder, then touch all three shapes. Reverse the two YAML
// bodies for PSOR. Cases 8-10 stop after one iteration, then cases 11-13 use single shapes.
fn binding_input(case: usize) -> (String, String) {
    let solver = match case {
        2 | 3 | 12 => "Barzilai_Borwein",
        4 | 5 | 10 | 13 => "APGD",
        _ => "PSOR",
    };
    let mut settings = SOLVER
        .replace("SMC", "NSC")
        .replace("Barzilai_Borwein", solver);
    let groups: Vec<_> = PROBES.split("# probe\n").collect();
    let mut text = if case >= 11 {
        let (head, _) = BLOCK.split_once("          - type: box").unwrap();
        let (_, cylinder) = BLOCK.split_once("          - type: cylinder").unwrap();
        head.to_owned()
            + "          - type: cylinder"
            + &cylinder.replace("location: [-1, 0, 0]", "location: [0, 0, 0]")
            + &groups[0].replace("location: [0, 0, 0]", "location: [0, 0, -0.297]")
            + &groups[3].replace("location: [-1, 0, -0.297]", "location: [0, 0, 0]")
    } else if case >= 8 {
        settings = settings.replace("max_iterations: 100", "max_iterations: 1");
        let block = BLOCK.split_once("          - type: cylinder").unwrap().0;
        let (first, second) = if case == 9 { (2, 1) } else { (1, 2) };
        block.to_owned()
            + &groups[0].replace("friction: 0.5", "friction: 0.9")
            + groups[first]
            + groups[second]
    } else if case.is_multiple_of(2) {
        BLOCK.to_owned() + groups[0] + groups[3]
    } else {
        BLOCK.to_owned() + &groups.concat()
    };
    if matches!(case, 6 | 7) {
        let a = text.find("    - name: block").unwrap();
        let b = text.find("    - name: probe").unwrap();
        text = format!("{}{}{}", &text[..a], &text[b..], &text[a..b]);
    }
    (text, settings)
}

fn proxy_input(case: usize) -> (String, String, usize) {
    let count = [3, 4, 13, 14, 29, 30][case % 6];
    let (mut text, solver) = binding_input(2 * (case / 6));
    let probe = text[text.find("    - name: probe").unwrap()..].to_owned();
    for i in 2..count {
        let (name, x) = if i == 2 {
            ("other".to_owned(), 1)
        } else {
            (format!("fixed_{i}"), 2 * i)
        };
        text += &probe
            .replace("name: probe", &format!("name: {name}"))
            .replace(
                "location: [-1, 0, -0.297]",
                &format!("location: [{x}, 0, -0.297]"),
            );
    }
    if count == 4 {
        text = text
            .replace("name: probe", "name: near")
            .replace("name: other", "name: probe");
    }
    (text, solver, count)
}

fn compare_binding(mut model: Model, block: usize, case: usize, rows: &mut std::str::Lines<'_>) {
    for step in 0..=100 {
        if step > 0 {
            model.step().unwrap();
        }
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 17);
        let world = model.system();
        assert_eq!(
            row[..4],
            [
                case as f64,
                step as f64,
                world.contact_reports().len() as f64,
                world.time()
            ]
        );
        let b = &world.bodies()[block];
        let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
        for (j, value) in [
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ]
        .into_iter()
        .enumerate()
        {
            let expected = row[j + 4];
            assert!(
                (value - expected).abs() <= 1e-12,
                "case {case} step {step} field {j}: {value} vs {expected}"
            );
        }
    }
}

#[test]
fn compound_binding_preserves_body_ids_and_cpp_contact_order() {
    let mut rows = include_str!("mbs-yaml-binding.csv").lines();
    for case in 0..14 {
        let (text, solver) = binding_input(case);
        let model = build(&text, &solver).unwrap();
        let block = usize::from(matches!(case, 6 | 7));
        assert_eq!(model.system().bodies()[block].name(), "block");
        assert_eq!(model.system().bodies()[1 - block].name(), "probe");
        compare_binding(model, block, case, &mut rows);
    }
    assert!(rows.next().is_none());
}

#[test]
fn proxy_order_includes_bucket_collisions_and_rehashes() {
    let mut rows = include_str!("mbs-yaml-proxies.csv").lines();
    for case in 0..18 {
        let (text, solver, count) = proxy_input(case);
        let model = build(&text, &solver).unwrap();
        assert_eq!(model.system().bodies().len(), count);
        assert_eq!(model.find_bodies("block"), [0]);
        assert_eq!(model.find_bodies("probe"), [if count == 4 { 2 } else { 1 }]);
        compare_binding(model, 0, case, &mut rows);
    }
    assert!(rows.next().is_none());
}

#[test]
fn instance_prefixes_do_not_participate_in_hashing() {
    use chrono_rs::math::{Frame, Quat, Vec3};
    let (text, solver, _) = proxy_input(2);
    let mut model = build(&text, &solver).unwrap();
    let shift = Frame::new(Vec3::new(0., 4., 0.), Quat::IDENTITY);
    model.populate(shift, "second_").unwrap();
    assert_eq!(model.find_bodies("block"), [0, 13]);
    model.step().unwrap();
    let world = model.system();
    assert_eq!(world.contact_reports().len(), 4);
    let mut pairs: Vec<_> = world
        .contact_reports()
        .iter()
        .map(|r| (r.hit.a, r.hit.b))
        .collect();
    pairs.sort_unstable();
    assert_eq!(pairs, [(1, 0), (2, 0), (14, 13), (15, 13)]);
}

#[test]
fn fresh_pair_after_depopulation_uses_new_proxies() {
    let (text, solver) = binding_input(8);
    let mut model = build(&text, &solver).unwrap();
    model.step().unwrap();
    let expected = model.system().bodies()[0].angular_velocity;
    assert!(model.system().checkpoint().is_none());
    model.depopulate(0).unwrap();
    model
        .populate(chrono_rs::math::Frame::IDENTITY, "again_")
        .unwrap();
    assert_eq!(model.find_bodies("block"), [2]);
    assert_eq!(model.find_bodies("probe"), [3]);
    model.step().unwrap();
    assert_eq!(model.system().bodies()[2].angular_velocity, expected);
}

#[test]
fn centered_primitive_checkpoints_keep_the_next_contact() {
    use chrono_rs::physics::System;
    let block = BLOCK.split_once("          - type: sphere").unwrap().0;
    let groups: Vec<_> = PROBES.split("# probe\n").collect();
    let fixed = groups[0].replace("location: [0, 0, 0]", "location: [0, 0, -0.297]");
    let probe = groups[1].replace("location: [0, 0, -0.297]", "location: [0, 0, 0]");
    let (_, solver) = binding_input(8);
    let model = build(&format!("{block}{fixed}{probe}"), &solver).unwrap();
    let mut system = model.system().clone();
    for _ in 0..2 {
        let mut resumed = System::from_checkpoint(&system.checkpoint().unwrap()).unwrap();
        system.step(model.timestep()).unwrap();
        resumed.step(model.timestep()).unwrap();
        assert_eq!(system.contact_reports().len(), 1);
        assert_eq!(system.contact_reports(), resumed.contact_reports());
        assert_eq!(system.bodies()[0].velocity, resumed.bodies()[0].velocity);
    }
}

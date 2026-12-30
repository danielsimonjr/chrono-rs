//! ChParserMbsYAML collision OBJ replay. The last case of each group
//! touches only the second hull of a two-object file.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    mbs_yaml::{description::MbsDescription, Model, Part},
};
use std::collections::BTreeMap;

const SCENE: &str = include_str!("mbs-yaml-compound.yaml");
const MODEL: &str = include_str!("mbs-yaml-obj-model.yaml");
const SOLVER: &str = include_str!("../../data/yaml/mbs/solver_nonstiff.yaml");
const SLAB: &str = include_str!("mbs-yaml-slab.obj");
const GROUPS: &str = include_str!("mbs-yaml-hulls.obj");
const REFERENCE: &str = include_str!("mbs-yaml-obj.csv");

fn input(case: usize) -> (String, String) {
    let mut solver = SOLVER.to_owned();
    if case >= 4 {
        solver = solver.replace("SMC", "NSC");
    }
    if case >= 12 {
        solver = solver.replace("Barzilai_Borwein", "APGD");
    } else if case >= 8 {
        solver = solver.replace("Barzilai_Borwein", "PSOR");
    }
    let model = match case % 4 {
        0 => MODEL.to_owned(),
        1 => MODEL.replace("type: MESH", "type: HULL"),
        2 => MODEL.replace(
            "filename: slab.obj",
            "filename: slab.obj
            scale: 0.5
            location: [0.05, 0.03, 0.049]
            orientation: [0.7071067811865476, 0, 0, 0.7071067811865476]
            contact_radius: 0.001",
        ),
        _ => MODEL
            .replace("type: MESH", "type: HULL")
            .replace("slab.obj", "groups.obj"),
    };
    (model, solver)
}

#[test]
fn obj_contacts_follow_cpp() {
    let mut rows = REFERENCE.lines();
    for case in 0..16 {
        let (model, solver) = input(case);
        let files = BTreeMap::from([
            ("model.yaml", model.as_str()),
            ("solver.yaml", solver.as_str()),
            ("./shapes/slab.obj", SLAB),
            ("./shapes/groups.obj", GROUPS),
        ]);
        let mut loaded = Model::parse(SCENE, &files).unwrap();
        assert_eq!(
            loaded.system().bodies()[1].collision_shape_count(),
            [12, 1, 12, 2][case % 4] // Triangle meshes contribute one shape per face.
        );
        for step in 0..=100 {
            if step > 0 {
                loaded.try_step().unwrap();
            }
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            let world = loaded.system();
            assert_eq!(row.len(), 17);
            assert_eq!(
                row[..4],
                [
                    case as f64,
                    step as f64,
                    world.contact_reports().len() as f64,
                    world.time()
                ]
            );
            let b = &world.bodies()[0];
            let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
            for (j, actual) in [
                p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
            ]
            .into_iter()
            .enumerate()
            {
                // A single hull uses Bullet's single-precision convex witness.
                // Measured errors: 6.94e-10 pose, 4.88e-7 velocity. Mesh and
                // grouped hull contacts agree to roundoff across all steps.
                let eps = if case % 4 != 1 || step == 0 {
                    1e-12
                } else if j < 7 {
                    1e-9
                } else {
                    6e-7
                };
                assert!(
                    (actual - row[j + 4]).abs() <= eps,
                    "case {case}, step {step}, component {j}: {actual} vs {}",
                    row[j + 4]
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn file_errors_do_not_publish_partial_instances() {
    for case in [0, 1] {
        let (model, solver) = input(case);
        let files = BTreeMap::from([
            ("model.yaml", model.as_str()),
            ("solver.yaml", solver.as_str()),
        ]);
        assert!(Model::parse(SCENE, &files).is_err());
        for invalid in ["invalid OBJ", "v 0 0 0\nf 1 2 99\n"] {
            let mut bad = files.clone();
            bad.insert("./shapes/slab.obj", invalid);
            let error = Model::parse(SCENE, &bad).unwrap_err();
            assert_eq!(error.part, Part::Contact);
            assert_eq!(error.name, "floor");
        }
    }
    let mut description = MbsDescription::default();
    description.read_settings("simulation", SCENE).unwrap();
    description.read_solver("solver", SOLVER).unwrap();
    description
        .read_model("model", MODEL, ".", &|_| true)
        .unwrap();
    let assets = BTreeMap::from([("./shapes/slab.obj", SLAB)]);
    let mut loaded = Model::new_with_assets(description, false, &assets).unwrap();
    loaded.populate(Frame::IDENTITY, "a_").unwrap();
    let second = Frame::new(Vec3::new(2., 0., 0.), Quat::IDENTITY);
    loaded.populate(second, "b_").unwrap();
    assert_eq!(
        loaded.body_names,
        ["a_block", "a_floor", "b_block", "b_floor"]
    );
    loaded.try_step().unwrap();
    assert_eq!(loaded.system().contact_reports().len(), 2);
    let before = loaded.system().state_gather().unwrap();
    loaded.description.bodies[1].1.geometry.coll_meshes[0].filename = "missing.obj".into();
    let error = loaded.populate(Frame::IDENTITY, "bad_").unwrap_err();
    assert_eq!(error.part, Part::Contact);
    assert_eq!(loaded.num_instances(), 2);
    assert_eq!(loaded.system().state_gather().unwrap(), before);
}

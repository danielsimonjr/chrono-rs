//! ChParserMbsYAML cable topology and first implicit gravity step.
use chrono_rs::mbs_yaml::cable::Model;
use std::collections::BTreeMap;

const SCENE: &str = include_str!("../../data/yaml/fea/mbs.yaml");
const CABLES: &str = include_str!("../../data/yaml/fea/model_cables.yaml");
const SOLVER: &str = include_str!("../../data/yaml/fea/solver.yaml");

fn read(wrapper: &str, model: &str, solver: &str) -> Option<Model> {
    Model::parse(
        wrapper,
        &BTreeMap::from([("model_cables.yaml", model), ("solver.yaml", solver)]),
    )
}

#[test]
fn original_cables() {
    let model = read(SCENE, CABLES, SOLVER).unwrap();
    assert_eq!(model.name, "Cables");
    assert_eq!(model.nodes.len(), 10);
    assert_eq!(model.cables.len(), 2);
    assert_eq!(model.cables[0].elements, 5);
    assert_eq!(model.cables[1].first_node, 6);
    assert_eq!(model.cables[1].elements, 3);
    assert_eq!(model.bodies[1].name, "mid_body");
    assert_eq!(model.bodies[2].name, "end_body");
    assert!(model.bodies[0].fixed);
    assert_eq!(model.nodes[0].position_body, Some(0));
    assert_eq!(model.nodes[0].slope_body, None);
    for (i, b) in [(5, 1), (6, 1), (9, 2)] {
        let node = &model.nodes[i];
        assert_eq!(node.position_body, Some(b));
        assert_eq!(node.slope_body, Some(b));
        assert_eq!(node.slope_rate_z, -model.bodies[b].omega_y);
    }
    let mut rows = include_str!("parser-cable.csv").lines();
    for step in [0., 1.] {
        for (id, cable) in model.cables.iter().enumerate() {
            for i in 0..=cable.elements {
                let node = &model.nodes[cable.first_node + i];
                let p = node.position;
                let t = step * model.timestep;
                let mut got = vec![
                    step,
                    id as f64,
                    i as f64,
                    t,
                    model.gravity_z,
                    p.x,
                    p.y,
                    p.z + t * node.velocity_z,
                    1.,
                    0.,
                    t * node.slope_rate_z,
                    0.,
                    0.,
                    step * node.velocity_z,
                    0.,
                    0.,
                    step * node.slope_rate_z,
                ];
                for b in &model.bodies {
                    got.extend([
                        b.position.z + t * b.velocity_z,
                        step * b.velocity_z,
                        step * b.omega_y,
                    ]);
                }
                let row = rows.next().unwrap();
                assert_eq!(row.split(',').count(), got.len());
                for (j, (x, y)) in got.iter().zip(row.split(',')).enumerate() {
                    // C++ uses a one-sided finite-difference Jacobian and MINRES.
                    // The analytic straight-beam tangent has no axial drift.
                    let tol = match j {
                        11 => 1e-9,
                        14 => 2e-8,
                        8 | 16 => 3e-11,
                        _ => 3e-12,
                    };
                    assert!(
                        (x - y.parse::<f64>().unwrap()).abs() < tol,
                        "step {step} cable {id} node {i} col {j}: {x} vs {y}"
                    );
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn changed_boundary_and_invalid_documents() {
    // Move the position constraint off the ground and release the chain.
    let free = read(
        SCENE,
        &CABLES.replace("body: ground", "body: mid_body"),
        SOLVER,
    )
    .unwrap();
    for n in free.nodes {
        assert!((n.velocity_z + 0.0098).abs() < 1e-13);
        assert!(n.slope_rate_z.abs() < 1e-12);
    }
    for (old, new) in [
        ("index: 1", "index: 0"),
        ("index: 6", "index: 7"),
        ("index: 4", "index: 4.0"),
        ("body: ground", "body: absent"),
        ("mesh: beam2", "mesh: absent"),
        ("body_direction: [1, 0, 0]", "body_direction: [0, 1, 0]"),
        ("num_elements: 5", "num_elements: 999999999"),
        ("diameter: 0.015", "diameter: 0"),
        ("Rayleigh_damping: 0", "Rayleigh_damping: 1"),
        ("name: beam2", "name: beam1"),
        ("end_point: [0.5, 0, 0]", "end_point: [0.5, 0, 1]"),
        ("type: ANCF_CABLE", "type: EULER"),
    ] {
        assert!(
            read(SCENE, &CABLES.replace(old, new), SOLVER).is_none(),
            "{new}"
        );
    }
    // ChParserMbsYAML keeps the first of two constraints with the same name; the schema
    // asks for unique names, so the cable model refuses the file.
    assert!(read(
        SCENE,
        &CABLES.replace("name: start_pos", "name: mid_pos1"),
        SOLVER
    )
    .is_none());
    assert!(read(
        SCENE,
        CABLES,
        &SOLVER.replace("time_step: 1e-3", "time_step: 0")
    )
    .is_none());
    assert!(read(
        &SCENE.replace("end_time: 100", "end_time: 100\n  gravity: [1,0,0]"),
        CABLES,
        SOLVER
    )
    .is_none());
}

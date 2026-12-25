//! The mixed mesh of src/tests/rust/fea-mixed-step.sh without its links, from the initial-state records of its table.
use chrono_rs::{
    ancf_core::solid::Method,
    fea::step::{CorotTetra, Element, Mesh, ReissnerShell},
    math::{Quat, Vec3},
    shell_ancf, shell_ancf_3833, shell_reissner,
    tetra::Rayleigh,
};

/// Position-level and velocity-level sizes of a node kind (0 xyz, 1 xyzD, 2 xyzDD, 3 xyzrot, 4 body).
pub fn sizes(kind: f64) -> (usize, usize) {
    match kind as u8 {
        0 => (3, 3),
        1 => (6, 6),
        2 => (9, 9),
        _ => (7, 6),
    }
}

/// Inertia tensor (kg m²) of the rigid body of 1 kg, which is node 0, in its axes.
pub const INERTIA: [[f64; 3]; 3] = [
    [0.02, 0.002, -0.001],
    [0.002, 0.03, 0.0015],
    [-0.001, 0.0015, 0.04],
];

/// Nodes and elements of the scene. With `body` node 0 is the rigid body; without it node 0 is a fixed node without mass.
pub fn elements(rows: &[Vec<f64>], compiled_quirks: bool, body: bool) -> Mesh {
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    mesh.set_compiled_quirks(true);
    for r in rows.iter().filter(|r| r[0] == 1.) {
        let (np, nv) = sizes(r[2]);
        let (x, v) = (&r[4..4 + np], &r[4 + np..4 + np + nv]);
        let fixed = r[3] == 1. || (r[1] == 0. && !body);
        let id = if np == 7 {
            mesh.add_rotation_node(
                [x[0], x[1], x[2]],
                [x[3], x[4], x[5], x[6]],
                [v[0], v[1], v[2]],
                [v[3], v[4], v[5]],
                fixed,
            )
        } else {
            mesh.add_node(x, v, fixed)
        }
        .unwrap();
        assert_eq!(id, r[1] as usize);
    }
    if body {
        mesh.set_node_mass(0, 1., INERTIA).unwrap();
    }
    mesh.set_force(19, [0., 0., -0.5]).unwrap();
    mesh.set_torque(19, [0.01, 0., 0.]).unwrap();

    let position = |mesh: &Mesh, id: usize| {
        let x = mesh.node(id).unwrap().0;
        Vec3::new(x[0], x[1], x[2])
    };
    let tet: [Vec3; 4] = std::array::from_fn(|i| position(&mesh, 1 + i));
    let damping = Rayleigh {
        alpha: 0.1,
        beta: 0.001,
    };
    let tetra = CorotTetra::new(tet, 1000., 2e6, 0.3, damping).unwrap();
    mesh.add_element(&[1, 2, 3, 4], Element::Tetra(Box::new(tetra)))
        .unwrap();

    let ids3423 = [5, 6, 7, 8];
    let reference: [f64; 24] = mesh.gather(&ids3423).unwrap().try_into().unwrap();
    let layer = shell_ancf::Layer {
        thickness: 0.01,
        angle: 0.,
        material: shell_ancf::Material::isotropic(500., 1e6, 0.3).unwrap(),
    };
    let shell = shell_ancf::Element::new(&reference, 0.3, 0.3, &[layer], 0.01).unwrap();
    mesh.add_element(&ids3423, Element::ShellAncf(Box::new(shell)))
        .unwrap();

    let ids3833: Vec<usize> = (9..17).collect();
    let reference = mesh.gather(&ids3833).unwrap();
    let layer = shell_ancf::Layer {
        thickness: 0.02,
        angle: 0.,
        material: shell_ancf::Material::isotropic(500., 5e7, 0.3).unwrap(),
    };
    let quad = shell_ancf_3833::new(&reference, &[layer], 0.01, 0., Method::ContInt).unwrap();
    mesh.add_element(&ids3833, Element::Solid(Box::new(quad)))
        .unwrap();

    let nodes: [shell_reissner::Node; 4] = std::array::from_fn(|i| {
        let x = mesh.node(17 + i).unwrap().0;
        shell_reissner::Node::new(
            Vec3::new(x[0], x[1], x[2]),
            Quat::new(x[3], x[4], x[5], x[6]),
        )
    });
    let elasticity = shell_reissner::Elasticity::isotropic(1e6, 0.3, 1., 0.1).unwrap();
    let layer = shell_reissner::Layer {
        thickness: 0.01,
        angle: 0.,
        material: shell_reissner::Material::new(500., elasticity, Some(0.01)).unwrap(),
    };
    let reissner = shell_reissner::Element::new(&nodes, vec![layer], None).unwrap();
    let reissner = ReissnerShell::new(reissner).with_compiled_quirks(compiled_quirks);
    mesh.add_element(&[17, 18, 19, 20], Element::Reissner(Box::new(reissner)))
        .unwrap();
    mesh
}

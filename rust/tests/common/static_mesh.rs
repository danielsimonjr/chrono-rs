use chrono_rs::{fea::Mesh, math::Vec3};

pub fn setup(tied: bool) -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    for (i, p) in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]
        .into_iter()
        .enumerate()
    {
        mesh.add_node(p, i != 3).unwrap();
    }
    mesh.add_tetra([0, 1, 2, 3], 16., 400., 0.25).unwrap();
    mesh.set_positions(&[
        (1, Vec3::new(0.8, 0.6, 0.)),
        (2, Vec3::new(-0.6, 0.8, 0.)),
        (3, Vec3::new(0.035, -0.025, 0.95)),
    ])
    .unwrap();
    if tied {
        mesh.add_node_with_mass(Vec3::Z, false, 2.).unwrap();
        mesh.set_position(4, Vec3::new(-0.01, 0.01, 1.02)).unwrap();
    }
    mesh
}

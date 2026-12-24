//! Per-face coefficients must be valid even when filtering prevents contact.
use chrono_rs::{
    fea::{
        Error, Mesh, Projection, RigidMesh, RigidTriangleHistory, StackContacts, SurfaceMaterial,
    },
    math::{Quat, Vec3},
};

const DT: f64 = 1. / 128.;
const FACES: [[usize; 3]; 2] = [[0, 1, 2], [3, 4, 5]];
const MARGINS: [[f64; 2]; 3] = [
    [3. / 32., 1. / 64.],
    [3. / 32., 1. / 64.],
    [1. / 32., 1. / 128.],
];
const FILTERS: [(u8, u16); 4] = [(0, 0x7fff), (1, 0x7fff), (2, 0x7fff), (3, 0)];

const fn law(friction: f64, restitution: f64) -> SurfaceMaterial {
    SurfaceMaterial {
        friction,
        restitution,
    }
}
const LAWS: [SurfaceMaterial; 4] = [law(0.2, 0.), law(0.4, 0.1), law(0.3, 0.), law(0.8, 1.)];

#[derive(Clone)]
struct Stack {
    mesh: Mesh,
    bodies: [RigidMesh; 2],
    history: RigidTriangleHistory,
}

impl Stack {
    fn new() -> Self {
        let mut mesh = Mesh::new(Vec3::ZERO);
        for x in [0., -0.5] {
            let origin = Vec3::new(x, 0., 0.125);
            for delta in [Vec3::ZERO, Vec3::X * 0.25, Vec3::Y * 0.25] {
                mesh.add_node(origin + delta, false).unwrap();
            }
        }
        for i in 0..6 {
            let point = mesh.node(i).unwrap().position;
            let fixed = mesh.add_node(point + Vec3::Z, true).unwrap();
            mesh.add_bar(i, fixed, 0.25, 16., 400., 1. / 64.).unwrap();
            mesh.set_load(i, Vec3::new(1., 0., -8.)).unwrap();
        }
        let support = |scale: f64, z: f64| RigidMesh {
            vertices: vec![
                Vec3::new(-1., -1., 0.) * scale,
                Vec3::new(2., -1., 0.) * scale,
                Vec3::new(-1., 2., 0.) * scale,
            ],
            faces: vec![[0, 1, 2]],
            mass: 8.,
            inertia: Vec3::new(2., 2., 2.),
            position: Vec3::Z * z,
            rotation: Quat::IDENTITY,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
        };
        Self {
            mesh,
            bodies: [support(2., -3. / 16.), support(1., 0.)],
            history: RigidTriangleHistory::default(),
        }
    }

    fn step(
        &mut self,
        faces: &[[usize; 3]],
        materials: &[SurfaceMaterial],
        filters: &[(u8, u16)],
    ) -> Result<StackContacts, Error> {
        self.mesh.step_rigid_stack_face_materials(
            DT,
            &mut self.bodies,
            faces,
            &MARGINS,
            materials,
            filters,
            1. / 256.,
            Projection::default(),
            &mut self.history,
        )
    }

    fn assert_same_state(&self, other: &Self) {
        assert_eq!(self.bodies, other.bodies);
        assert_eq!(self.mesh.time(), other.mesh.time());
        for i in 0..12 {
            let a = self.mesh.node(i).unwrap();
            let b = other.mesh.node(i).unwrap();
            assert_eq!(
                (a.position, a.velocity, a.load),
                (b.position, b.velocity, b.load)
            );
        }
    }
}

#[test]
fn invalid_materials_on_active_or_filtered_faces_preserve_the_live_stack() {
    let mut stack = Stack::new();
    let first = stack.step(&FACES, &LAWS, &FILTERS).unwrap();
    assert_eq!(first.surface.rigid.len(), 3);
    assert!(first.surface.internal.is_empty());
    let mut reference = stack.clone();

    let mut reject = |laws: &[SurfaceMaterial], filters: &[(u8, u16)]| {
        assert_eq!(
            stack.step(&FACES, laws, filters),
            Err(Error::InvalidProjection)
        );
        stack.assert_same_state(&reference);
    };
    reject(&LAWS[..3], &FILTERS);
    reject(&[LAWS[0]; 5], &FILTERS);
    reject(&LAWS, &FILTERS[..3]);
    reject(&LAWS, &[FILTERS[0]; 5]);
    for i in 0..4 {
        for invalid in [
            law(-0.01, 0.),
            law(f64::NAN, 0.),
            law(f64::INFINITY, 0.),
            law(f64::MAX, 0.),
            law(0., -0.01),
            law(0., 1.01),
            law(0., f64::NAN),
        ] {
            let mut laws = LAWS;
            laws[i] = invalid;
            reject(&laws, &FILTERS);
        }
    }
    // A failed rebind must not change the dispatcher order on retry.
    let mut edited = FILTERS;
    edited[2].1 = 0;
    reject(&[LAWS[0], LAWS[1], LAWS[2], law(-1., 0.)], &edited);
    for filters in [FILTERS, [(0, 0x7fff); 4]] {
        let expected = reference.step(&FACES, &LAWS, &filters).unwrap();
        assert_eq!(stack.step(&FACES, &LAWS, &filters).unwrap(), expected);
        stack.assert_same_state(&reference);
    }
}

#[test]
fn empty_skin_needs_only_body_materials_and_matches_shared_skin_solver() {
    let mut stack = Stack::new();
    stack.bodies[1].velocity = Vec3::new(0.25, 0., -0.125);
    let mut reference = stack.clone();
    let filters = &FILTERS[..2];
    assert_eq!(
        stack.step(&[], &LAWS[..3], filters),
        Err(Error::InvalidProjection)
    );
    stack.assert_same_state(&reference);
    for step in 0..4 {
        let expected = reference
            .mesh
            .step_rigid_stack_face_filtered(
                DT,
                &mut reference.bodies,
                &[],
                &MARGINS,
                &LAWS[..3],
                filters,
                1. / 256.,
                Projection::default(),
                &mut reference.history,
            )
            .unwrap();
        let actual = stack.step(&[], &LAWS[..2], filters).unwrap();
        if step == 0 {
            assert!(actual.pairs.iter().any(|pair| pair.force.z > 0.));
        }
        assert_eq!(actual, expected);
        stack.assert_same_state(&reference);
    }
}

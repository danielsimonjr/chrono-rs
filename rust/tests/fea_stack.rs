//! Rigid contact and deformable contact in the same projected step.
//! Reference from src/tests/rust/fea-bullet-stack.sh.
use chrono_rs::{
    fea::{
        Error, Mesh, Projection, RigidMesh, RigidTriangleHistory, StackContacts, SurfaceCompliance,
        SurfaceMaterial, SurfaceResistance,
    },
    math::{Quat, Vec3},
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const FACES: [[usize; 3]; 1] = [[0, 1, 2]];
const PATCHES: [[usize; 3]; 2] = [FACES[0], [3, 4, 5]];
const SEAM: [[usize; 3]; 2] = [FACES[0], [1, 3, 2]];
const RADII: [f64; 2] = [3. / 32., 1. / 32.];
const ENVELOPES: [f64; 2] = [1. / 64., 1. / 128.];
const ALL_FAMILIES: u16 = 0x7fff;
const RESISTANCE: SurfaceResistance = SurfaceResistance {
    rolling: 1. / 32.,
    spinning: 1. / 64.,
    rolling_compliance: 0.,
    spinning_compliance: 0.,
};
// [sweep radius, envelope] for the lower support, upper support and XYZ skin.
const MARGINS: [[f64; 2]; 3] = [
    [1. / 8., 1. / 128.],
    [1. / 16., 1. / 64.],
    [3. / 64., 1. / 256.],
];
const FACE_MARGINS: [[f64; 2]; 4] = [
    [RADII[0], ENVELOPES[0]],
    [RADII[0], ENVELOPES[0]],
    [3. / 128., 1. / 256.],
    [5. / 128., 1. / 128.],
];

fn support(scale: f64, z: f64, mass: f64, moment: f64) -> RigidMesh {
    RigidMesh {
        vertices: vec![
            Vec3::new(-1., -1., 0.) * scale,
            Vec3::new(2., -1., 0.) * scale,
            Vec3::new(-1., 2., 0.) * scale,
        ],
        faces: vec![[0, 1, 2]],
        mass,
        inertia: Vec3::new(moment, moment, moment),
        position: Vec3::Z * z,
        rotation: Quat::IDENTITY,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    }
}

fn square(body: &mut RigidMesh, max: f64) {
    body.vertices = vec![
        Vec3::new(-3., -3., 0.),
        Vec3::new(max, -3., 0.),
        Vec3::new(-3., max, 0.),
        Vec3::new(max, max, 0.),
    ];
    body.faces = vec![[0, 1, 2], [1, 3, 2]];
}

fn upper_square(body: &mut RigidMesh) {
    body.vertices = vec![
        Vec3::new(-1., -1.125, 0.),
        Vec3::new(1.125, -1.125, 0.),
        Vec3::new(-1., 1., 0.),
        Vec3::new(1.125, 1., 0.),
    ];
    body.faces = vec![[0, 1, 3], [0, 3, 2]];
}

fn configure_compounds(bodies: &mut [RigidMesh], margins: bool) {
    square(&mut bodies[0], 2.5);
    upper_square(&mut bodies[1]);
    if margins {
        // Keep both interfaces tangent at t=0.
        bodies[0].position.z = -11. / 64.;
        bodies[1].position.z = 1. / 64.;
    }
}

fn local_witness(body: &RigidMesh, xyz: &[f64]) -> Vec3 {
    let point = Vec3::new(xyz[0], xyz[1], xyz[2]);
    body.rotation.conjugate().rotate(point - body.position)
}

fn scene() -> (Mesh, [RigidMesh; 2]) {
    suspended_patches(false)
}

fn suspended_patches(stacked: bool) -> (Mesh, [RigidMesh; 2]) {
    suspended_patches_at(stacked, 0.125)
}

fn suspended_patches_at(stacked: bool, z: f64) -> (Mesh, [RigidMesh; 2]) {
    let tips = [
        Vec3::new(0., 0., z),
        Vec3::new(0.25, 0., z),
        Vec3::new(0., 0.25, z),
    ];
    let mut points = tips.to_vec();
    if stacked {
        let offset = Vec3::new(1. / 32., 1. / 32., 1. / 16.);
        points.extend(tips.map(|point| point + offset));
    }
    suspended_nodes(&points, tips.len())
}

fn suspended_nodes(points: &[Vec3], lower_count: usize) -> (Mesh, [RigidMesh; 2]) {
    (
        suspended_mesh(points, lower_count),
        [support(2., -3. / 16., 8., 2.), support(1., 0., 12., 4.)],
    )
}

fn suspended_mesh(points: &[Vec3], lower_count: usize) -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    for &point in points {
        mesh.add_node(point, false).unwrap();
    }
    for (id, &point) in points.iter().enumerate() {
        let fixed = mesh.add_node(point + Vec3::Z, true).unwrap();
        mesh.add_bar(id, fixed, 0.25, 16., 400., 1. / 64.).unwrap();
        mesh.set_load(
            id,
            Vec3::new(1., 0., if id < lower_count { -8. } else { -16. }),
        )
        .unwrap();
    }
    mesh
}

fn material(friction: f64, restitution: f64) -> SurfaceMaterial {
    SurfaceMaterial {
        friction,
        restitution,
    }
}

fn projection() -> Projection {
    Projection {
        stabilization: 0.75,
        max_recovery_speed: 1. / 256.,
        solver: ChronoPsor {
            max_iterations: 4,
            ..ChronoPsor::default()
        },
    }
}

fn advance(
    mesh: &mut Mesh,
    bodies: &mut [RigidMesh],
    materials: &[SurfaceMaterial],
    history: &mut RigidTriangleHistory,
) -> Result<StackContacts, Error> {
    advance_faces(mesh, bodies, &FACES, materials, history)
}

fn advance_faces(
    mesh: &mut Mesh,
    bodies: &mut [RigidMesh],
    faces: &[[usize; 3]],
    materials: &[SurfaceMaterial],
    history: &mut RigidTriangleHistory,
) -> Result<StackContacts, Error> {
    mesh.step_rigid_stack(
        DT,
        bodies,
        faces,
        RADII,
        ENVELOPES,
        materials,
        1. / 256.,
        projection(),
        history,
    )
}

fn advance_margins(
    mesh: &mut Mesh,
    bodies: &mut [RigidMesh],
    margins: &[[f64; 2]],
    materials: &[SurfaceMaterial],
    history: &mut RigidTriangleHistory,
) -> Result<StackContacts, Error> {
    mesh.step_rigid_stack_with_margins(
        DT,
        bodies,
        &FACES,
        margins,
        materials,
        1. / 256.,
        projection(),
        history,
    )
}

fn advance_filtered(
    mesh: &mut Mesh,
    bodies: &mut [RigidMesh],
    faces: &[[usize; 3]],
    materials: &[SurfaceMaterial],
    filters: &[(u8, u16)],
    history: &mut RigidTriangleHistory,
) -> Result<StackContacts, Error> {
    let mut margins = vec![[RADII[0], ENVELOPES[0]]; bodies.len()];
    margins.push([RADII[1], ENVELOPES[1]]);
    mesh.step_rigid_stack_filtered(
        DT,
        bodies,
        faces,
        &margins,
        materials,
        filters,
        1. / 256.,
        projection(),
        history,
    )
}

fn advance_face_filtered(
    mesh: &mut Mesh,
    bodies: &mut [RigidMesh],
    materials: &[SurfaceMaterial],
    filters: &[(u8, u16)],
    history: &mut RigidTriangleHistory,
) -> Result<StackContacts, Error> {
    let rigid = [RADII[0], ENVELOPES[0]];
    mesh.step_rigid_stack_face_filtered(
        DT,
        bodies,
        &PATCHES,
        &[rigid, rigid, [RADII[1], ENVELOPES[1]]],
        materials,
        filters,
        1. / 256.,
        projection(),
        history,
    )
}

fn advance_face_margins(
    mesh: &mut Mesh,
    bodies: &mut [RigidMesh],
    faces: &[[usize; 3]],
    margins: &[[f64; 2]],
    materials: &[SurfaceMaterial],
    history: &mut RigidTriangleHistory,
) -> Result<StackContacts, Error> {
    mesh.step_rigid_stack_face_margins(
        DT,
        bodies,
        faces,
        margins,
        materials,
        &[(0, ALL_FAMILIES); 4],
        1. / 256.,
        projection(),
        history,
    )
}

enum Case {
    Pair,
    Three,
    Filtered,
    Live,
    Stacked,
    FaceFiltered,
    FaceLive,
    FaceMaterials,
    FaceMargins,
    Seam,
    SeamMargins,
    Compound,
    Fixed,
    Compliance,
    Cohesion,
    Resistance,
    Kinematic,
    Rotating,
    Compounds,
    Margins,
}

#[test]
fn support_stack_matches_chrono_motion_order_and_reactions() {
    replay(include_str!("fea-bullet-stack.csv"), Case::Pair);
}

#[test]
fn three_supports_match_chrono_motion_order_and_reactions() {
    replay(include_str!("fea-bullet-stack-three.csv"), Case::Three);
}

#[test]
fn filtered_supports_match_chrono_motion_order_and_reactions() {
    replay(
        include_str!("fea-bullet-stack-filtered.csv"),
        Case::Filtered,
    );
}

#[test]
fn changing_the_bottom_mask_matches_chrono_motion_order_and_reactions() {
    replay(include_str!("fea-bullet-stack-live.csv"), Case::Live);
}

#[test]
fn rigid_and_internal_contacts_match_chrono_in_one_solve() {
    replay(include_str!("fea-bullet-stack-self.csv"), Case::Stacked);
}

#[test]
fn per_face_exclusions_match_chrono_motion_order_and_reactions() {
    replay(
        include_str!("fea-bullet-stack-faces.csv"),
        Case::FaceFiltered,
    );
}

#[test]
fn changing_the_upper_patch_mask_matches_chrono_motion_order_and_reactions() {
    replay(
        include_str!("fea-bullet-stack-face-live.csv"),
        Case::FaceLive,
    );
}

#[test]
fn separate_patch_materials_match_chrono_motion_order_and_reactions() {
    replay(
        include_str!("fea-bullet-stack-face-materials.csv"),
        Case::FaceMaterials,
    );
}

#[test]
fn separate_patch_margins_match_chrono_motion_order_and_reactions() {
    replay(
        include_str!("fea-bullet-stack-face-margins.csv"),
        Case::FaceMargins,
    );
}

#[test]
fn shared_edge_contacts_match_chrono_motion_order_and_reactions() {
    replay(include_str!("fea-bullet-stack-seam.csv"), Case::Seam);
}

#[test]
fn shared_edge_with_unequal_face_margins_matches_chrono() {
    replay(
        include_str!("fea-bullet-stack-seam-margins.csv"),
        Case::SeamMargins,
    );
}

// Project each witness by signed area in the incoming face. Contributions
// from both triangles accumulate on the two nodes along the shared edge.
fn check_seam_impulses(points: [Vec3; 4], result: &StackContacts, free: &Mesh, mesh: &Mesh) {
    let mut forces = [Vec3::ZERO; 4];
    for (_, hit) in &result.surface.rigid {
        let [a, b, c] = hit.face.map(|id| points[id]);
        let area = (b - a).cross(c - a);
        let p = hit.point_b;
        let parts = [
            (b - p).cross(c - p),
            (c - p).cross(a - p),
            (a - p).cross(b - p),
        ];
        for (id, part) in hit.face.into_iter().zip(parts) {
            forces[id] += hit.force * (area.dot(part) / area.norm_squared());
        }
    }
    for (id, force) in forces.into_iter().enumerate() {
        let node = mesh.node(id).unwrap();
        let impulse = (node.velocity - free.node(id).unwrap().velocity) * node.mass;
        assert!((impulse - force * DT).norm() < 1e-13, "node {id}");
    }
}

#[test]
fn compound_support_matches_chrono_child_contacts_and_reactions() {
    replay(
        include_str!("fea-bullet-stack-compound.csv"),
        Case::Compound,
    );
}

#[test]
fn fixed_compound_support_matches_chrono_motion_order_and_reactions() {
    replay(include_str!("fea-bullet-stack-fixed.csv"), Case::Fixed);
}

#[test]
fn compliant_rigid_and_deformable_interfaces_match_chrono() {
    replay(
        include_str!("fea-bullet-stack-compliance.csv"),
        Case::Compliance,
    );
}

#[test]
fn cohesive_rigid_and_deformable_interfaces_match_chrono_under_lift() {
    replay(
        include_str!("fea-bullet-stack-cohesion.csv"),
        Case::Cohesion,
    );
}

#[test]
fn rolling_and_spinning_supports_match_chrono_under_a_deformable_patch() {
    replay(
        include_str!("fea-bullet-stack-resistance.csv"),
        Case::Resistance,
    );
}

#[test]
fn moving_compound_support_matches_chrono_with_large_mass_and_inertia() {
    replay(
        include_str!("fea-bullet-stack-kinematic.csv"),
        Case::Kinematic,
    );
}

#[test]
fn rotating_compound_support_matches_chrono_pose_and_torque() {
    replay(
        include_str!("fea-bullet-stack-rotating.csv"),
        Case::Rotating,
    );
}

#[test]
fn two_compound_supports_match_chrono_child_contacts_and_reactions() {
    replay(
        include_str!("fea-bullet-stack-compounds.csv"),
        Case::Compounds,
    );
}

#[test]
fn per_body_sweep_radii_and_envelopes_match_chrono() {
    replay(include_str!("fea-bullet-stack-margins.csv"), Case::Margins);
}

// The angular constraint projection can increase the reported normal
// multiplier after PSOR has already updated the velocity. On this horizontal
// floor those revisions act along +Z. Resolve their total and moment back
// onto the three contact arms to check each implied increment separately.
fn check_normal_revisions([a, b, c]: [Vec3; 3], excess: Vec3, moment: Vec3) {
    assert!(excess.x.hypot(excess.y) < 1e-13);
    assert!(moment.z.abs() < 1e-13);
    let weighted = Vec3::Z.cross(moment) - a * excess.z;
    let area = (b - a).cross(c - a).z;
    let at_b = weighted.cross(c - a).z / area;
    let at_c = (b - a).cross(weighted).z / area;
    let at_a = excess.z - at_b - at_c;
    for increment in [at_a, at_b, at_c] {
        assert!(increment >= -1e-13, "normal impulse increment {increment}");
    }
}

fn replay(csv: &str, case: Case) {
    let seam_margins = matches!(case, Case::SeamMargins);
    let seam = matches!(case, Case::Seam) || seam_margins;
    let face_live = matches!(case, Case::FaceLive);
    let face_filtered = matches!(case, Case::FaceFiltered) || face_live;
    let face_margins = matches!(case, Case::FaceMargins) || seam_margins;
    let face_materials = matches!(case, Case::FaceMaterials) || face_margins;
    let stacked = !seam && (matches!(case, Case::Stacked) || face_filtered || face_materials);
    let filtered = matches!(case, Case::Filtered);
    let live = matches!(case, Case::Live);
    let rotating = matches!(case, Case::Rotating);
    let kinematic = matches!(case, Case::Kinematic) || rotating;
    let compliant = matches!(case, Case::Compliance);
    let cohesive = matches!(case, Case::Cohesion);
    let resistant = matches!(case, Case::Resistance);
    let cohesion = if cohesive { 1. / 8. } else { 0. };
    let prescribed = matches!(case, Case::Fixed) || compliant || cohesive || resistant || kinematic;
    let compound = matches!(case, Case::Compound) || prescribed;
    let compounds = matches!(case, Case::Compounds | Case::Margins);
    let margins = matches!(case, Case::Margins);
    let faces: &[[usize; 3]] = if seam {
        &SEAM
    } else if stacked {
        &PATCHES
    } else {
        &FACES
    };
    let nodes = if seam { 4 } else { 3 * faces.len() };
    let start = 4 + 6 * nodes;
    let has_face_id = faces.len() == 2;
    let stride = 14 + usize::from(has_face_id) + 3 * usize::from(resistant);
    let mut rows = csv.lines();
    let coefficients: &[f64] = if face_materials { &[0.35] } else { &[0., 0.5] };
    for &mu in coefficients {
        let (mut mesh, upper) = if seam {
            // Face 012 owns the shared vertices. Only vertex 3 is offset
            // by the second face's radius to start tangent to the support.
            let (z, z3) = if seam_margins {
                (15. / 128., 17. / 128.)
            } else {
                (0.125, 0.125)
            };
            let points = [
                Vec3::new(0., 0., z),
                Vec3::new(0.25, 0., z),
                Vec3::new(0., 0.25, z),
                Vec3::new(0.25, 0.25, z3),
            ];
            suspended_nodes(&points, points.len())
        } else if face_margins {
            // Unequal patch radii still add to the 1/16 vertical spacing.
            // Shift both patches and their anchors to keep initial tangency.
            suspended_patches_at(true, 15. / 128.)
        } else {
            suspended_patches(stacked)
        };
        let mut bodies = upper.to_vec();
        if matches!(case, Case::Three | Case::Filtered | Case::Live) {
            bodies.insert(0, support(3., -3. / 8., 16., 8.));
        } else if compound {
            square(&mut bodies[0], 3.);
            if kinematic {
                // C++ approximates prescribed motion with mass and principal
                // moments of 1e24. Rust keeps the ordinary support properties.
                if rotating {
                    bodies[0].angular_velocity.z = 1. / 8.;
                } else {
                    bodies[0].velocity.x = 1. / 8.;
                }
            }
        } else if compounds {
            configure_compounds(&mut bodies, margins);
        }
        let size = bodies.len();
        let laws = if face_materials {
            vec![
                material(mu, 0.25),
                material(mu, 0.25),
                material(0.05, 0.6),
                material(0.5, 0.1),
            ]
        } else {
            vec![material(mu, 0.); size + 1]
        };
        let lower_friction = f64::from(laws[size].friction as f32);
        let mut history = RigidTriangleHistory::default();
        let mut contacts = vec![0; size + faces.len()];
        let mut loaded = vec![0; size + faces.len()];
        let mut max_revision = 0_f64;
        let mut spin_excess = 0_f64;
        for step in 1..=64 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row[..3], [mu, step as f64, step as f64 * DT]);
            let check = |column: usize, value: f64, tolerance| {
                let expected = row[column];
                assert!(
                    (value - expected).abs() < tolerance,
                    "friction {mu}, step {step}, column {column}, {value} vs {expected}"
                );
            };
            let vector = |column: usize, v: Vec3, tolerance| {
                for (i, x) in [v.x, v.y, v.z].into_iter().enumerate() {
                    check(column + i, x, tolerance);
                }
            };
            if step == 33 || (cohesive && step == 49) {
                let lift = if step == 33 { 8. } else { 32. };
                for id in 0..nodes {
                    mesh.set_load(id, Vec3::Z * lift).unwrap();
                }
            }
            let incoming = bodies.clone();
            let seam_points =
                seam.then(|| std::array::from_fn(|id| mesh.node(id).unwrap().position));
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            let exclude_bottom = filtered || (live && matches!(step, 9..=12 | 25..=28));
            let admit_upper = face_live && (17..=26).contains(&step);
            let result = if resistant {
                let rigid = [RADII[0], ENVELOPES[0]];
                mesh.step_rigid_stack_resistance(
                    DT,
                    &mut bodies,
                    faces,
                    &[rigid, rigid, [RADII[1], ENVELOPES[1]]],
                    &laws,
                    &[SurfaceCompliance::default(); 3],
                    &[0.; 3],
                    &[RESISTANCE; 3],
                    &[(0, ALL_FAMILIES); 3],
                    &[true, false],
                    1. / 256.,
                    projection(),
                    &mut history,
                )
            } else if cohesive {
                let rigid = [RADII[0], ENVELOPES[0]];
                mesh.step_rigid_stack_cohesive(
                    DT,
                    &mut bodies,
                    faces,
                    &[rigid, rigid, [RADII[1], ENVELOPES[1]]],
                    &laws,
                    &[SurfaceCompliance::default(); 3],
                    &[cohesion; 3],
                    &[(0, ALL_FAMILIES); 3],
                    &[true, false],
                    1. / 256.,
                    projection(),
                    &mut history,
                )
            } else if compliant {
                let rigid = [RADII[0], ENVELOPES[0]];
                let compliance = SurfaceCompliance {
                    normal: 1. / 32768.,
                    tangent: 1. / 65536.,
                    damping: 1. / 64.,
                };
                mesh.step_rigid_stack_compliant(
                    DT,
                    &mut bodies,
                    faces,
                    &[rigid, rigid, [RADII[1], ENVELOPES[1]]],
                    &laws,
                    &[compliance; 3],
                    &[(0, ALL_FAMILIES); 3],
                    &[true, false],
                    1. / 256.,
                    projection(),
                    &mut history,
                )
            } else if prescribed {
                let rigid = [RADII[0], ENVELOPES[0]];
                let advance = if kinematic {
                    Mesh::step_rigid_stack_kinematic
                } else {
                    Mesh::step_rigid_stack_fixed
                };
                advance(
                    &mut mesh,
                    DT,
                    &mut bodies,
                    faces,
                    &[rigid, rigid, [RADII[1], ENVELOPES[1]]],
                    &laws,
                    &[(0, ALL_FAMILIES); 3],
                    &[true, false],
                    1. / 256.,
                    projection(),
                    &mut history,
                )
            } else if face_margins {
                advance_face_margins(
                    &mut mesh,
                    &mut bodies,
                    faces,
                    &FACE_MARGINS,
                    &laws,
                    &mut history,
                )
            } else if face_materials {
                let rigid = [RADII[0], ENVELOPES[0]];
                mesh.step_rigid_stack_face_materials(
                    DT,
                    &mut bodies,
                    faces,
                    &[rigid, rigid, [RADII[1], ENVELOPES[1]]],
                    &laws,
                    &[(0, ALL_FAMILIES); 4],
                    1. / 256.,
                    projection(),
                    &mut history,
                )
            } else if face_filtered {
                // Change only the upper patch's admission of the top rigid
                // support. Contact between the two patches remains enabled.
                let upper_mask = if admit_upper {
                    ALL_FAMILIES
                } else {
                    ALL_FAMILIES & !(1 << 1)
                };
                let filters = [
                    (0, ALL_FAMILIES),
                    (1, ALL_FAMILIES),
                    (0, ALL_FAMILIES),
                    (2, upper_mask),
                ];
                advance_face_filtered(&mut mesh, &mut bodies, &laws, &filters, &mut history)
            } else if filtered || live {
                // Only the bottom support toggles the middle one's family.
                let bottom_mask = if exclude_bottom {
                    ALL_FAMILIES & !(1 << 2)
                } else {
                    ALL_FAMILIES
                };
                let filters = [
                    (1, bottom_mask),
                    (2, ALL_FAMILIES),
                    (0, ALL_FAMILIES),
                    (0, ALL_FAMILIES),
                ];
                advance_filtered(&mut mesh, &mut bodies, faces, &laws, &filters, &mut history)
            } else if margins {
                advance_margins(&mut mesh, &mut bodies, &MARGINS, &laws, &mut history)
            } else {
                advance_faces(&mut mesh, &mut bodies, faces, &laws, &mut history)
            }
            .unwrap();
            assert_eq!(mesh.time(), row[2]);
            if exclude_bottom {
                if filtered {
                    assert_eq!(bodies[0], incoming[0]);
                } else {
                    // The moving support coasts while its pair is blocked.
                    assert_eq!(bodies[0].velocity, incoming[0].velocity);
                    assert!(
                        (bodies[0].angular_velocity - incoming[0].angular_velocity).norm() < 1e-13
                    );
                }
                assert_eq!(result.pairs.len(), 3);
                assert!(result.pairs.iter().all(|hit| hit.bodies == [1, 2]));
            } else {
                assert_eq!(
                    result.pairs.len(),
                    if compounds { 4 } else { 3 * (size - 1) }
                );
            }
            let last_full_lower = match case {
                Case::Stacked | Case::FaceLive | Case::FaceMaterials | Case::SeamMargins => 42,
                Case::FaceMargins => 41,
                Case::Seam => 43,
                Case::FaceFiltered if mu == 0. => 43,
                Case::FaceFiltered => 39,
                Case::Pair | Case::Compound | Case::Filtered => 44,
                Case::Three | Case::Live => 45,
                Case::Fixed | Case::Resistance | Case::Kinematic | Case::Rotating => 46,
                Case::Compliance => 47,
                Case::Cohesion => 55,
                Case::Compounds => 51,
                Case::Margins => 50 + usize::from(mu > 0.),
            };
            let lower_hits = if step <= last_full_lower {
                if seam {
                    4
                } else {
                    3
                }
            } else if seam_margins {
                // One contact per face survives after both shared corners lift.
                if step == 43 {
                    2
                } else {
                    0
                }
            } else if seam {
                usize::from(step == 44 && mu > 0.)
            } else if face_filtered && step <= 42 {
                2
            } else {
                usize::from(matches!(case, Case::Compounds) && step == 52 && mu > 0.)
            };
            let upper_hits = match case {
                Case::Stacked | Case::FaceMaterials if (16..=41).contains(&step) => 2,
                Case::FaceMargins if (12..=41).contains(&step) => 2,
                Case::FaceLive if admit_upper => 2,
                _ => 0,
            };
            if stacked {
                assert_eq!(result.surface.rigid.len(), lower_hits + upper_hits);
                let double = mu > 0.
                    && match case {
                        Case::FaceFiltered => (21..=53).contains(&step),
                        Case::FaceLive => step >= 44,
                        _ => false,
                    };
                assert_eq!(result.surface.internal.len(), if double { 2 } else { 1 });
                if face_filtered && !admit_upper {
                    assert!(result
                        .surface
                        .rigid
                        .iter()
                        .all(|(_, hit)| hit.face == PATCHES[0]));
                }
            } else {
                assert!(result.surface.internal.is_empty());
                assert_eq!(result.surface.rigid.len(), lower_hits);
            }
            if let Some(points) = seam_points {
                check_seam_impulses(points, &result, &free, &mesh);
            }
            let count =
                result.pairs.len() + result.surface.rigid.len() + result.surface.internal.len();
            assert_eq!(count as f64, row[start - 1], "friction {mu}, step {step}");
            let end = start + stride * count;
            assert_eq!(row.len(), end + size * 19);
            let mut patch_impulse = [Vec3::ZERO; 2];
            for id in 0..nodes {
                let node = mesh.node(id).unwrap();
                vector(3 + 6 * id, node.position, 1e-13);
                vector(6 + 6 * id, node.velocity, 1e-13);
                let group = if seam { 0 } else { id / 3 };
                patch_impulse[group] +=
                    (node.velocity - free.node(id).unwrap().velocity) * node.mass;
            }
            let mut force = vec![Vec3::ZERO; size];
            let mut torque = vec![Vec3::ZERO; size];
            let mut incoming_torque = vec![Vec3::ZERO; size];
            let mut arms = [Vec3::ZERO; 3];
            let mut couple = Vec3::ZERO;
            // The velocity solve uses the incoming COM. Chrono reports
            // torque about the updated COM at the same witness.
            let mut apply = |id: usize, point: Vec3, load: Vec3| {
                force[id] += load;
                torque[id] += (point - bodies[id].position).cross(load);
                incoming_torque[id] += (point - incoming[id].position).cross(load);
            };
            // Removing the bottom pair at step 9 moves the skin contacts
            // ahead of the remaining rigid pair in Chrono's callback order.
            // A restored bottom pair is appended after the middle pair.
            // ChContactContainerNSC reports the sliding XYZ contacts before
            // rigid pairs that carry rolling and spinning constraints.
            let pair_start = if resistant || (live && step >= 9) {
                lower_hits
            } else {
                0
            };
            let pair_end = pair_start + result.pairs.len();
            // Rebinding the upper patch puts its support contacts ahead
            // of the self-contact block during steps 17 through 26.
            let internal_start = pair_end + lower_hits + if face_live { upper_hits } else { 0 };
            let internal_end = internal_start + result.surface.internal.len();
            let mut pair = result.pairs.into_iter();
            let mut surface = result.surface.rigid.into_iter();
            let mut internal = result.surface.internal.into_iter();
            let mut patch_force = [Vec3::ZERO; 2];
            for i in 0..count {
                let record = start + stride * i;
                let base = record + usize::from(has_face_id);
                let (id, patch, load, gap, normal, a, b) = if (pair_start..pair_end).contains(&i) {
                    let hit = pair.next().unwrap();
                    let [lower, upper] = hit.bodies;
                    assert_eq!(upper, lower + 1);
                    if resistant {
                        vector(base + 14, hit.torque, 2e-12);
                        assert_eq!(hit.normal, Vec3::Z);
                        let roll = hit.torque.x.hypot(hit.torque.y);
                        assert!(roll <= RESISTANCE.rolling * hit.force.z + 1e-12);
                        // Spin and roll each project using the original normal.
                        // Roll can overwrite the normal assigned by spin.
                        spin_excess =
                            spin_excess.max(hit.torque.z.abs() - RESISTANCE.spinning * hit.force.z);
                        arms[i - pair_start] = hit.point_b - incoming[upper].position;
                        couple += hit.torque;
                    }
                    if compound || compounds {
                        // Infer both child IDs from Chrono's incoming witnesses.
                        // The lower square's diagonal shifts between fixtures.
                        let a = local_witness(&incoming[lower], &row[base + 8..]);
                        let diagonal = if compounds { -0.5 } else { 0. };
                        let lower_face = usize::from(a.x + a.y > diagonal);
                        let upper_face = if compounds {
                            // Face 013 owns both vertices on the diagonal.
                            // Only vertex 2 is first visited by face 032.
                            let b = local_witness(&incoming[upper], &row[base + 11..]);
                            assert_eq!(hit.faces, [[1, 1], [1, 0], [1, 0], [0, 0]][i]);
                            usize::from(b.x < 0. && b.y > 0.)
                        } else {
                            assert_eq!(lower_face, [1, 1, 0][i - pair_start]);
                            0
                        };
                        assert_eq!(hit.faces, [lower_face, upper_face]);
                    } else {
                        assert_eq!(hit.faces, [0, 0]);
                    }
                    apply(lower, hit.point_a, -hit.force);
                    apply(upper, hit.point_b, hit.force);
                    (
                        size - lower,
                        0,
                        hit.force,
                        hit.distance,
                        hit.normal,
                        hit.point_a,
                        hit.point_b,
                    )
                } else if (internal_start..internal_end).contains(&i) {
                    let (hit, load) = internal.next().unwrap();
                    assert_eq!([hit.first, hit.second], PATCHES);
                    assert_eq!(hit.friction, lower_friction);
                    patch_force[0] -= load;
                    patch_force[1] += load;
                    (
                        3,
                        1,
                        load,
                        hit.distance,
                        hit.normal,
                        hit.point_a,
                        hit.point_b,
                    )
                } else {
                    let (id, hit) = surface.next().unwrap();
                    assert_eq!(id, size - 1);
                    if resistant {
                        // XYZ nodes have no angular degrees of freedom.
                        vector(base + 14, Vec3::ZERO, 1e-13);
                    }
                    if compounds {
                        let local = local_witness(&incoming[id], &row[base + 8..]);
                        assert_eq!(hit.rigid_face, usize::from(local.x - local.y < 0.125));
                        // Cached child contacts survive the envelope cutoff.
                        let (cutoff, last_fresh) = if margins {
                            (MARGINS[id][1] + MARGINS[2][1], 43)
                        } else {
                            (ENVELOPES[0] + ENVELOPES[1], 44)
                        };
                        assert_eq!(hit.distance > cutoff, step > last_fresh);
                    } else {
                        assert_eq!(hit.rigid_face, 0);
                    }
                    let patch = faces.iter().position(|&f| f == hit.face).unwrap();
                    apply(id, hit.point_a, -hit.force);
                    patch_force[if seam { 0 } else { patch }] += hit.force;
                    (
                        1,
                        patch,
                        hit.force,
                        hit.distance,
                        hit.normal,
                        hit.point_a,
                        hit.point_b,
                    )
                };
                assert_eq!(
                    id as f64, row[record],
                    "friction {mu}, step {step}, hit {i}"
                );
                if has_face_id {
                    assert_eq!(
                        patch as f64, row[base],
                        "friction {mu}, step {step}, hit {i}"
                    );
                }
                vector(base + 1, load, 2e-12);
                check(base + 4, gap, 1e-13);
                vector(base + 5, normal, 1e-13);
                vector(base + 8, a, 1e-13);
                vector(base + 11, b, 1e-13);
                let n = load.dot(normal);
                // Cohesion shifts the friction cone by an impulse, whereas
                // the reported contact reaction is a force.
                let capacity = n + cohesion / DT;
                assert!(capacity >= 0.);
                if matches!(case, Case::Stacked) && (29..=32).contains(&step) {
                    assert!(n > 0.);
                }
                if compliant {
                    // The rigid interface stays loaded after the patch lifts.
                    assert_eq!(n > 0., id == 2 || step <= 32);
                }
                let active = if cohesive {
                    // All six contacts pass from compression to tension.
                    // At 32 N per node the patch separates, with unloaded
                    // contacts still inside the envelope through step 55.
                    match step {
                        1..=32 => assert!(n > 0.),
                        33..=48 => assert!(n < 0.),
                        _ if id == 1 => assert_eq!(load, Vec3::ZERO),
                        _ => {}
                    }
                    load != Vec3::ZERO
                } else {
                    n > 0.
                };
                assert_eq!(active, row[base + 1..base + 4].iter().any(|&v| v != 0.));
                // The lower patch limits friction for its rigid contact and
                // self-contact. Other pairs use the rigid coefficient.
                let friction = if face_materials && (id == 3 || (id == 1 && patch == 0)) {
                    lower_friction
                } else {
                    f64::from(mu as f32)
                };
                assert!((load - normal * n).norm() <= friction * capacity + 1e-12);
                contacts[id] += 1;
                loaded[id] += usize::from(active);
            }
            for (dp, load) in patch_impulse.into_iter().zip(patch_force) {
                assert!((dp - load * DT).norm() < 1e-13);
            }
            let mut impulse = patch_impulse[0] + patch_impulse[1];
            for (id, body) in bodies.iter().enumerate() {
                let base = end + 19 * id;
                vector(base, force[id], 2e-12);
                vector(base + 3, torque[id], 2e-12);
                // For rotation allow the roundoff in C++ quaternion updates.
                let tol = if kinematic && !rotating && id == 0 {
                    1e-22
                } else {
                    1e-13
                };
                vector(base + 6, body.position, tol);
                check(base + 9, body.rotation.w, tol);
                vector(base + 10, body.rotation.vector(), tol);
                vector(base + 13, body.velocity, tol);
                vector(base + 16, body.angular_velocity, tol);
                if prescribed && id == 0 {
                    // Compare the C++ approximation above, then require the
                    // exact Rust trajectory and balance the support reaction.
                    let mut expected = incoming[id].clone();
                    expected.position += expected.velocity * DT;
                    if rotating {
                        let pose = Quat::from_axis_angle(Vec3::Z, step as f64 * DT / 8.);
                        assert!((body.rotation.w - pose.w).abs() < 1e-14);
                        assert!((body.rotation.vector() - pose.vector()).norm() < 1e-14);
                        if step == 1 {
                            // Friction opposes the imposed spin even though
                            // the prescribed angular speed cannot change.
                            assert_eq!(torque[id].z < 0., mu > 0.);
                        }
                        expected.rotation =
                            expected.rotation * Quat::from_axis_angle(Vec3::Z, DT / 8.);
                    }
                    assert_eq!(body, &expected);
                    impulse += force[id] * DT;
                    continue;
                }
                let dp = (body.velocity - incoming[id].velocity) * body.mass;
                let dl = (body.angular_velocity - incoming[id].angular_velocity) * body.inertia.x;
                let local = incoming[id]
                    .rotation
                    .conjugate()
                    .rotate(incoming_torque[id]);
                if resistant {
                    assert_eq!(id, 1);
                    // GetContactTorque omits the direct couple. Include it
                    // in the angular impulse about the incoming center.
                    let excess = force[id] * DT - dp;
                    let moment =
                        (incoming_torque[id] + couple) * DT - incoming[id].rotation.rotate(dl);
                    check_normal_revisions(arms, excess, moment);
                    max_revision = max_revision.max(excess.z);
                    impulse += Vec3::Z * excess.z;
                } else {
                    assert!((dp - force[id] * DT).norm() < 1e-13);
                    assert!((dl - local * DT).norm() < 1e-13);
                }
                impulse += dp;
            }
            assert!(impulse.norm() < 1e-13);
        }
        if seam_margins {
            assert_eq!(contacts, [0, 170, 192, 0]);
            assert_eq!(loaded, [0, 115, 100, 0]);
        } else if seam {
            assert_eq!(contacts, [0, if mu == 0. { 172 } else { 173 }, 192, 0]);
            assert_eq!(loaded, [0, 128, if mu == 0. { 172 } else { 101 }, 0]);
        } else if face_margins {
            assert_eq!(contacts, [0, 183, 192, 64]);
            assert_eq!(loaded, [0, 109, 104, 32]);
        } else if face_materials {
            assert_eq!(contacts, [0, 178, 192, 64]);
            assert_eq!(loaded, [0, 105, 105, 32]);
        } else if face_live {
            if mu == 0. {
                assert_eq!(contacts, [0, 146, 192, 64]);
                assert_eq!(loaded, [0, 90, 140, 32]);
            } else {
                assert_eq!(contacts, [0, 146, 192, 85]);
                assert_eq!(loaded, [0, 91, 105, 32]);
            }
        } else if face_filtered {
            if mu == 0. {
                assert_eq!(contacts, [0, 129, 192, 64]);
                assert_eq!(loaded, [0, 96, 147, 32]);
            } else {
                assert_eq!(contacts, [0, 123, 192, 97]);
                assert_eq!(loaded, [0, 84, 106, 49]);
            }
        } else if stacked {
            assert_eq!(contacts, [0, 178, 192, 64]);
            assert_eq!(
                loaded,
                if mu == 0. {
                    [0, 102, 142, 32]
                } else {
                    [0, 103, 105, 33]
                }
            );
        } else if compounds {
            let skin_hits = match (margins, mu == 0.) {
                (true, true) => 150,
                (true, false) | (false, true) => 153,
                (false, false) => 154,
            };
            assert_eq!(contacts, [0, skin_hits, 256]);
            assert_eq!(loaded, [0, 96, if mu == 0. { 179 } else { 133 }]);
        } else if filtered {
            assert_eq!(contacts, [0, 132, 192, 0]);
            assert_eq!(loaded, [0, 96, if mu == 0. { 160 } else { 102 }, 0]);
        } else if live {
            assert_eq!(contacts, [0, 135, 192, 168]);
            assert_eq!(
                loaded,
                if mu == 0. {
                    [0, 96, 174, 167]
                } else {
                    [0, 96, 151, 139]
                }
            );
        } else if resistant {
            assert_eq!(contacts, [0, 138, 192]);
            assert_eq!(loaded, [0, 96, if mu == 0. { 111 } else { 161 }]);
            let (revision, spin) = if mu == 0. {
                (0.006990327408006848, 0.)
            } else {
                (0.0069846562198041615, 2.364826424219868e-5)
            };
            assert!((max_revision - revision).abs() < 1e-13);
            assert!((spin_excess - spin).abs() < 1e-12);
        } else if cohesive {
            assert_eq!(contacts, [0, 165, 192]);
            assert_eq!(loaded, [0, 144, 192]);
        } else if compliant {
            assert_eq!(contacts, [0, 141, 192]);
            assert_eq!(loaded, [0, 96, 192]);
        } else if prescribed {
            assert_eq!(contacts, [0, 138, 192]);
            let pair_loads = match (&case, mu == 0.) {
                (_, true) => 123,
                (Case::Kinematic, false) => 109,
                (Case::Rotating, false) => 137,
                _ => 132,
            };
            assert_eq!(loaded, [0, 96, pair_loads]);
        } else if size == 2 {
            assert_eq!(contacts, [0, 132, 192]);
            let pair_loads = match (compound, mu == 0.) {
                (false, true) => 160,
                (false, false) => 102,
                (true, true) => 169,
                (true, false) => 105,
            };
            assert_eq!(loaded, [0, 96, pair_loads]);
        } else {
            assert_eq!(contacts, [0, 135, 192, 192]);
            assert_eq!(
                loaded,
                if mu == 0. {
                    [0, 96, 170, 191]
                } else {
                    [0, 96, 158, 168]
                }
            );
        }
    }
    assert!(rows.next().is_none());
}

fn assert_same_mesh(actual: &Mesh, expected: &Mesh) {
    assert_eq!(actual.time(), expected.time());
    for id in 0..6 {
        let a = actual.node(id).unwrap();
        let b = expected.node(id).unwrap();
        assert_eq!(
            (a.position, a.velocity, a.load),
            (b.position, b.velocity, b.load)
        );
    }
}

#[test]
fn linked_nodes_and_the_rigid_support_share_the_load_in_one_solve() {
    let tip = Vec3::Z * 0.125;
    let points = [tip, tip + Vec3::X * 0.25, tip + Vec3::Y * 0.25, tip];
    let mut initial = suspended_mesh(&points, points.len());
    for id in 0..3 {
        initial.set_load(id, Vec3::ZERO).unwrap();
    }
    // Only node 3 is loaded. It has no contact of its own and transfers
    // its load to the center of the support through the link to node 0.
    initial.set_load(3, Vec3::new(2., -4., -8.)).unwrap();
    for (link, sign) in [([0, 3], 1.), ([3, 0], -1.)] {
        let mut mesh = initial.clone();
        let mut bodies = [support(1., 0., 4., 2.)];
        let (contacts, reactions) = mesh
            .step_rigid_stack_linked(
                DT,
                &mut bodies,
                &FACES,
                &[link],
                RADII,
                ENVELOPES,
                &[material(0., 0.); 2],
                0.,
                Projection::default(),
                &mut RigidTriangleHistory::default(),
            )
            .unwrap();

        // The two 2 kg nodes share the lateral load. In Z they also
        // accelerate the 4 kg support, giving -8 N / 8 kg = -1 m/s².
        let velocity = Vec3::new(0.5, -1., -1.) * DT;
        for id in [0, 3] {
            let node = mesh.node(id).unwrap();
            assert!((node.velocity - velocity).norm() < 1e-13);
            assert!((node.position - tip - velocity * DT).norm() < 1e-13);
        }
        assert!((bodies[0].velocity + Vec3::Z * DT).norm() < 1e-13);
        assert!(bodies[0].angular_velocity.norm() < 1e-13);
        assert_eq!(reactions.len(), 1);
        assert!((reactions[0] - Vec3::new(1., -2., -6.) * sign).norm() < 1e-12);
        assert!(contacts.pairs.is_empty() && contacts.surface.internal.is_empty());
        assert_eq!(contacts.surface.rigid.len(), 3);
        for (i, (body, hit)) in contacts.surface.rigid.iter().enumerate() {
            assert_eq!((*body, hit.face), (0, FACES[0]));
            assert_eq!(hit.point_a, points[i] - Vec3::Z * RADII[1]);
            let force = if i == 0 { Vec3::Z * 4. } else { Vec3::ZERO };
            assert!((hit.force - force).norm() < 1e-12);
        }
    }
}

#[test]
fn linked_patches_follow_a_filtered_plate_while_the_rigid_tip_spins_up() {
    // The patches meet at coincident nodes 0 and 3. Only one patch can
    // contact the driven plate, and neither patch can contact the tip.
    let p = Vec3::Z * 0.125;
    let x = Vec3::X * 0.25;
    let y = Vec3::Y * 0.25;
    let initial = suspended_mesh(&[p, p + x, p + y, p, p - x, p - y], 3);
    let mut plate = support(1., 0., 8., 2.);
    plate.velocity = Vec3::Z * 0.125;
    plate.angular_velocity = Vec3::Z / 256.;
    let tip = RigidMesh {
        vertices: vec![Vec3::ZERO, Vec3::X + Vec3::Z, Vec3::Y + Vec3::Z],
        ..support(1., 2. * RADII[0], 8., 2.)
    };
    let rigid = [RADII[0], ENVELOPES[0]];
    let skin = [RADII[1], ENVELOPES[1]];
    for (enabled, reaction) in [(0, -48.), (1, 40.)] {
        let mut filters = [(0, ALL_FAMILIES), (1, 1), (2, 0), (3, 0)];
        filters[2 + enabled].1 = 1;
        let step =
            |mesh: &mut Mesh, bodies: &mut [RigidMesh], history: &mut RigidTriangleHistory| {
                mesh.step_rigid_stack_resistance_linked(
                    DT,
                    bodies,
                    &PATCHES,
                    &[[0, 3]],
                    &[rigid, rigid, skin, skin],
                    &[material(0., 0.); 4],
                    &[SurfaceCompliance::default(); 4],
                    &[0.; 4],
                    &[RESISTANCE; 4],
                    &filters,
                    &[true, false],
                    0.,
                    Projection::default(),
                    history,
                )
            };
        let original = [plate.clone(), tip.clone()];
        let mut bodies = original.clone();
        let mut history = RigidTriangleHistory::default();

        // The link halves node 3's free displacement of 2 m, collapsing
        // both bars after the prescribed pose and impulses were computed.
        let mut trial = initial.clone();
        trial.set_load(0, Vec3::ZERO).unwrap();
        trial.set_load(3, Vec3::Z * (4. / (DT * DT))).unwrap();
        let before = trial.clone();
        assert_eq!(
            step(&mut trial, &mut bodies, &mut history),
            Err(Error::DegenerateBar)
        );
        assert_same_mesh(&trial, &before);
        assert_eq!(bodies, original);

        let mut mesh = initial.clone();
        let (hits, forces) = step(&mut mesh, &mut bodies, &mut history).unwrap();
        assert_eq!(mesh.time(), DT);
        assert_eq!(bodies[0].position, plate.velocity * DT);
        let angle = plate.angular_velocity.z * DT;
        let axis = Vec3::new(angle.cos(), angle.sin(), 0.);
        assert!((bodies[0].rotation.rotate(Vec3::X) - axis).norm() < 1e-13);

        // At the center the rigid tip sticks in spin. The required
        // 1 N m is below the 128 N × 1/64 m spin limit.
        assert_eq!(hits.pairs.len(), 1);
        let pair = hits.pairs[0];
        assert_eq!(pair.bodies, [0, 1]);
        assert!((pair.force - Vec3::Z * 128.).norm() < 1e-12);
        assert!((pair.torque - Vec3::Z).norm() < 1e-12);
        assert!((bodies[1].velocity - plate.velocity).norm() < 1e-13);
        assert!((bodies[1].angular_velocity - plate.angular_velocity).norm() < 1e-13);

        // Each linked node needs 32 N for acceleration plus 8 or 16 N
        // to offset its load. The masked corner receives only link force.
        assert_eq!(forces.len(), 1);
        assert!((forces[0] - Vec3::Z * reaction).norm() < 1e-12);
        for id in [0, 3] {
            assert!((mesh.node(id).unwrap().velocity.z - plate.velocity.z).abs() < 1e-13);
        }
        assert!(hits.surface.internal.is_empty());
        assert_eq!(hits.surface.rigid.len(), 3);
        for (body, hit) in hits.surface.rigid {
            assert_eq!((body, hit.face), (0, PATCHES[enabled]));
            let load = if hit.point_a == Vec3::Z * RADII[0] {
                88.
            } else {
                [40., 48.][enabled]
            };
            assert!((hit.force - Vec3::Z * load).norm() < 1e-12);
        }
    }
}

#[test]
fn sparse_compounds_keep_the_single_centered_impact() {
    let radius = 1. / 16.;
    let floor = support(1., 0., 8., 2.);
    let tip = RigidMesh {
        vertices: vec![Vec3::ZERO, Vec3::X + Vec3::Z, Vec3::Y + Vec3::Z],
        position: Vec3::Z * (2. * radius),
        velocity: Vec3::Z * -0.25,
        ..floor.clone()
    };
    let impact = |bodies: &mut [RigidMesh; 2]| {
        let contacts = Mesh::new(Vec3::ZERO)
            .step_rigid_stack(
                DT,
                bodies,
                &[],
                [radius; 2],
                [1. / 128.; 2],
                &[material(0., 0.); 3],
                0.,
                Projection::default(),
                &mut RigidTriangleHistory::default(),
            )
            .unwrap();
        assert!(contacts.surface.rigid.is_empty());
        assert!(contacts.surface.internal.is_empty());
        assert_eq!(contacts.pairs.len(), 1);
        contacts.pairs[0]
    };

    let mut simple = [floor, tip];
    let mut sparse = simple.clone();
    // Only one of 128 × 128 candidate face pairs can meet. Put the
    // two active triangles at distinct high indices in their meshes.
    let faces = [109, 127];
    for (id, body) in sparse.iter_mut().enumerate() {
        let side = if id == 0 { -1. } else { 1. };
        for i in 1..128 {
            let x = Vec3::X * (side * (4. + 4. * f64::from(i)));
            let first = body.vertices.len();
            body.vertices.extend([x, x + Vec3::X, x + Vec3::Y]);
            body.faces.push([first, first + 1, first + 2]);
        }
        body.faces.swap(0, faces[id]);
    }

    // The two equal masses leave this inelastic collision at their mean
    // velocity. Each changes momentum by 8 kg × 0.125 m/s along Z.
    let mut expected = impact(&mut simple);
    assert_eq!(expected.bodies, [0, 1]);
    assert_eq!(expected.faces, [0, 0]);
    assert_eq!(expected.point_a, Vec3::Z * radius);
    assert_eq!(expected.point_b, expected.point_a);
    assert_eq!(expected.distance, 0.);
    assert_eq!(expected.normal, Vec3::Z);
    assert!((expected.force * DT - Vec3::Z).norm() < 1e-13);
    expected.faces = faces;
    assert_eq!(impact(&mut sparse), expected);
    for (actual, reference) in sparse.iter().zip(&simple) {
        assert!((actual.velocity + Vec3::Z * 0.125).norm() < 1e-13);
        assert_eq!(actual.velocity, reference.velocity);
        assert_eq!(actual.position, reference.position);
        assert_eq!(actual.angular_velocity, Vec3::ZERO);
        assert_eq!(actual.rotation, Quat::IDENTITY);
    }
}

#[test]
fn sparse_stack_composes_materials_independently_at_high_body_indices() {
    let (mut mesh, [mut lower, mut upper]) = scene();
    let mut bodies = vec![upper.clone(); 256];
    for (id, body) in bodies.iter_mut().enumerate() {
        body.position.x = 8. * (id + 1) as f64;
    }
    let neutral = material(0., 0.);
    let mut laws = [neutral; 257];
    lower.velocity.z = 0.25;
    upper.velocity.x = 2.;
    // Each pair chooses friction and restitution from different bodies.
    // Only the second pair is under the frictionless deformable triangle.
    // The skin must not affect either rigid pair's coefficients.
    let pairs = [
        (
            [17, 200],
            -16.,
            material(0.05, 0.6),
            material(0.35, 0.4),
            material(0.05, 0.4),
        ),
        (
            [249, 255],
            0.,
            material(0.5, 0.25),
            material(0.35, 0.4),
            material(0.35, 0.25),
        ),
    ];
    for ([i, j], x, a, b, _) in pairs {
        lower.position.x = x;
        upper.position.x = x;
        bodies[i] = lower.clone();
        bodies[j] = upper.clone();
        laws[i] = a;
        laws[j] = b;
    }
    let incoming = bodies.clone();
    let (initial, _) = scene();
    let result = advance(
        &mut mesh,
        &mut bodies,
        &laws,
        &mut RigidTriangleHistory::default(),
    )
    .unwrap();
    assert_eq!(result.pairs.len(), 6);
    assert_eq!(result.surface.rigid.len(), 3);
    assert!(result.surface.rigid.iter().all(|(id, _)| *id == 255));
    for (ids @ [i, j], _, _, _, mixed) in pairs {
        let mut isolated = [incoming[i].clone(), incoming[j].clone()];
        let mut trial = initial.clone();
        let expected = advance(
            &mut trial,
            &mut isolated,
            &[mixed, mixed, neutral],
            &mut RigidTriangleHistory::default(),
        )
        .unwrap();
        let hits = result
            .pairs
            .iter()
            .filter(|hit| hit.bodies == ids)
            .collect::<Vec<_>>();
        assert_eq!(hits.len(), 3);
        assert_eq!(expected.pairs.len(), 3);
        for (actual, mut contact) in hits.into_iter().zip(expected.pairs) {
            // Fast slip saturates both cones at Chrono's float coefficients.
            let n = actual.force.dot(actual.normal);
            assert!(actual.force.x < 0. && n > 0.);
            let ratio = (actual.force - actual.normal * n).norm() / n;
            assert!((ratio - f64::from(mixed.friction as f32)).abs() < 1e-14);
            contact.bodies = ids;
            assert_eq!(*actual, contact);
        }
        assert_eq!(bodies[i], isolated[0]);
        assert_eq!(bodies[j], isolated[1]);
        if j == 255 {
            assert_same_mesh(&mesh, &trial);
        }
    }
    for (id, body) in bodies.iter().enumerate() {
        if !pairs.iter().any(|(ids, ..)| ids.contains(&id)) {
            assert_eq!(*body, incoming[id]);
        }
    }
}

#[test]
fn invalid_stack_inputs_preserve_every_participant() {
    let (mut mesh, mut bodies) = scene();
    bodies[0].velocity = Vec3::X;
    let initial = mesh.clone();
    let mut history = RigidTriangleHistory::default();
    let mut reject = |mut trial: Vec<RigidMesh>, laws: &[SurfaceMaterial]| {
        let before = trial.clone();
        assert!(matches!(
            advance(&mut mesh, &mut trial, laws, &mut history),
            Err(Error::InvalidProjection)
        ));
        assert_eq!(trial, before);
        assert_same_mesh(&mesh, &initial);
    };
    let laws = [material(0.5, 0.); 3];
    reject(Vec::new(), &laws[..1]);
    reject(vec![bodies[1].clone(); 257], &[laws[0]; 258]);
    reject(bodies.to_vec(), &laws[..2]);
    reject(bodies.to_vec(), &[laws[0]; 4]);
    for i in 0..3 {
        let mut invalid = laws;
        invalid[i].friction = f64::NAN;
        reject(bodies.to_vec(), &invalid);
        let mut invalid = laws;
        invalid[i].restitution = 1.01;
        reject(bodies.to_vec(), &invalid);
    }
    for i in 0..2 {
        let mut invalid = bodies.to_vec();
        invalid[i].inertia.y = 0.;
        reject(invalid, &laws);
        let mut empty = bodies.to_vec();
        empty[i].faces.clear();
        reject(empty, &laws);
        let mut duplicate = bodies.to_vec();
        duplicate[i].faces.push([2, 1, 0]);
        reject(duplicate, &laws);
    }
    let mut both = bodies.to_vec();
    configure_compounds(&mut both, false);
    for i in 0..2 {
        let mut invalid = both.clone();
        invalid[i].faces[1][2] = 4;
        reject(invalid, &laws);
    }
}

#[test]
fn either_side_can_exclude_a_family_including_the_skin_itself() {
    // Families 0 and 1 are the supports. Family 14 is the XYZ skin.
    let laws = [material(0.5, 0.); 3];
    let all = ALL_FAMILIES;
    for ([lower, upper, skin], expected) in [
        ([all, all, all], [3, 3, 1]),
        ([all & !(1 << 1), all, all], [0, 3, 1]),
        ([all, all & !1, all], [0, 3, 1]),
        ([all, all & !(1 << 14), all], [3, 0, 1]),
        ([all, all, all & !(1 << 1)], [3, 0, 1]),
        ([all, all, all & !(1 << 14)], [3, 3, 0]),
        ([all, 0, all], [0, 0, 1]),
        ([all, all, 0], [3, 0, 0]),
    ] {
        let (mut mesh, mut bodies) = suspended_patches(true);
        let contacts = advance_filtered(
            &mut mesh,
            &mut bodies,
            &PATCHES,
            &laws,
            &[(0, lower), (1, upper), (14, skin)],
            &mut RigidTriangleHistory::default(),
        )
        .unwrap();
        assert_eq!(
            [
                contacts.pairs.len(),
                contacts.surface.rigid.len(),
                contacts.surface.internal.len()
            ],
            expected,
            "masks {lower:x}, {upper:x}, {skin:x}"
        );
    }
}

#[test]
fn face_filters_require_one_valid_entry_per_body_and_face() {
    let (mut mesh, mut bodies) = suspended_patches(true);
    let mut reference_mesh = mesh.clone();
    let mut reference_bodies = bodies.clone();
    let laws = [material(0.5, 0.); 3];
    let mut history = RigidTriangleHistory::default();
    let all = (0, ALL_FAMILIES);
    let mut reject = |filters: &[(u8, u16)]| {
        assert!(matches!(
            advance_face_filtered(&mut mesh, &mut bodies, &laws, filters, &mut history),
            Err(Error::InvalidProjection)
        ));
        assert_same_mesh(&mesh, &reference_mesh);
        assert_eq!(bodies, reference_bodies);
    };
    reject(&[]);
    reject(&[all; 3]);
    reject(&[all; 5]);
    for i in 0..4 {
        for bad in [(15, ALL_FAMILIES), (0, 0x8000)] {
            let mut invalid = [all; 4];
            invalid[i] = bad;
            reject(&invalid);
        }
    }
    let actual =
        advance_face_filtered(&mut mesh, &mut bodies, &laws, &[all; 4], &mut history).unwrap();
    let expected = advance_faces(
        &mut reference_mesh,
        &mut reference_bodies,
        &PATCHES,
        &laws,
        &mut RigidTriangleHistory::default(),
    )
    .unwrap();
    assert_eq!(actual, expected);
    assert_same_mesh(&mesh, &reference_mesh);
    assert_eq!(bodies, reference_bodies);
}

#[test]
fn face_margins_require_one_valid_entry_per_body_and_face() {
    let (mut mesh, mut bodies) = suspended_patches(true);
    let mut reference_mesh = mesh.clone();
    let mut reference_bodies = bodies.clone();
    let laws = [material(0.5, 0.); 4];
    let mut history = RigidTriangleHistory::default();
    let mut reject = |margins: &[[f64; 2]]| {
        assert!(matches!(
            advance_face_margins(
                &mut mesh,
                &mut bodies,
                &PATCHES,
                margins,
                &laws,
                &mut history
            ),
            Err(Error::InvalidProjection)
        ));
        assert_same_mesh(&mesh, &reference_mesh);
        assert_eq!(bodies, reference_bodies);
    };
    reject(&[]);
    reject(&FACE_MARGINS[..3]);
    reject(&[FACE_MARGINS[0]; 5]);
    for i in 0..4 {
        for j in 0..2 {
            for bad in [-0.01, f64::NAN, f64::INFINITY, f64::MAX] {
                let mut invalid = FACE_MARGINS;
                invalid[i][j] = bad;
                reject(&invalid);
            }
        }
    }
    for rigid in 0..2 {
        for patch in 2..4 {
            let mut invalid = FACE_MARGINS;
            invalid[rigid][0] = 0.;
            invalid[patch][0] = 0.;
            reject(&invalid);
        }
    }

    // An accepted step after rejection must match the shared-margin API.
    let mut shared = FACE_MARGINS;
    shared[2..].fill([RADII[1], ENVELOPES[1]]);
    let actual = advance_face_margins(
        &mut mesh,
        &mut bodies,
        &PATCHES,
        &shared,
        &laws,
        &mut history,
    )
    .unwrap();
    let expected = advance_faces(
        &mut reference_mesh,
        &mut reference_bodies,
        &PATCHES,
        &laws[..3],
        &mut RigidTriangleHistory::default(),
    )
    .unwrap();
    assert_eq!(actual, expected);
    assert_same_mesh(&mesh, &reference_mesh);
    assert_eq!(bodies, reference_bodies);
}

#[test]
fn zero_patch_radii_skip_self_contact_within_the_search_envelopes() {
    let (mut mesh, mut bodies) = suspended_patches_at(true, RADII[0]);
    let mut margins = FACE_MARGINS;
    margins[2..].fill([0., 1. / 16.]);
    let contacts = advance_face_margins(
        &mut mesh,
        &mut bodies,
        &PATCHES,
        &margins,
        &[material(0., 0.); 4],
        &mut RigidTriangleHistory::default(),
    )
    .unwrap();
    assert!(contacts.surface.internal.is_empty());
    assert!(contacts
        .surface
        .rigid
        .iter()
        .any(|(_, hit)| hit.force.z > 0.));
}

#[test]
fn filter_changes_only_reset_incident_pairs_after_validation() {
    let (mut mesh, mut bodies) = scene();
    configure_compounds(&mut bodies, false);
    let laws = [material(0.5, 0.); 3];
    let filters = [(0, ALL_FAMILIES), (1, ALL_FAMILIES), (14, ALL_FAMILIES)];
    let run = |mesh: &mut Mesh,
               bodies: &mut [RigidMesh],
               masks: &[(u8, u16)],
               history: &mut RigidTriangleHistory| {
        advance_filtered(mesh, bodies, &FACES, &laws, masks, history)
    };
    let mut history = RigidTriangleHistory::default();
    for step in 1..=44 {
        if step == 33 {
            for id in 0..3 {
                mesh.set_load(id, Vec3::Z * 8.).unwrap();
            }
        }
        run(&mut mesh, &mut bodies, &filters, &mut history).unwrap();
    }
    let mut expected_mesh = mesh.clone();
    let mut expected_bodies = bodies.clone();
    let mut reference = history.clone();
    let mut reject = |candidate: &[(u8, u16)]| {
        assert!(matches!(
            run(&mut mesh, &mut bodies, candidate, &mut history),
            Err(Error::InvalidProjection)
        ));
        assert_eq!(bodies, expected_bodies);
        assert_same_mesh(&mesh, &expected_mesh);
    };
    reject(&[]);
    reject(&filters[..2]);
    reject(&[filters[0]; 4]);
    for i in 0..filters.len() {
        for invalid in [(15, 0), (u8::MAX, ALL_FAMILIES), (0, 0x8000)] {
            let mut changed = filters;
            changed[i] = invalid;
            reject(&changed);
        }
    }
    let expected = run(
        &mut expected_mesh,
        &mut expected_bodies,
        &filters,
        &mut reference,
    )
    .unwrap();
    assert_eq!(expected.surface.rigid.len(), 3);
    // At step 45 cached XYZ contacts touch only body 1. Rebinding body 0
    // preserves them. Rebinding body 1 or the skin discards them, even
    // when the new family or mask still allows that pair.
    for (i, &(family, _)) in filters.iter().enumerate() {
        for replacement in [(3, ALL_FAMILIES), (family, ALL_FAMILIES & !(1 << 3))] {
            let mut changed = filters;
            changed[i] = replacement;
            let rebound = run(
                &mut mesh.clone(),
                &mut bodies.clone(),
                &changed,
                &mut history.clone(),
            )
            .unwrap();
            assert_eq!(rebound.pairs.len(), 4);
            if i == 0 {
                // Removing the bottom pair fills a dispatcher vacancy
                // with the last skin manifold. Its witnesses survive.
                let mut retained = expected.surface.clone();
                retained.rigid.rotate_right(1);
                assert_eq!(rebound.surface, retained);
            } else {
                assert!(rebound.surface.rigid.is_empty());
            }
        }
    }
    let actual = run(&mut mesh, &mut bodies, &filters, &mut history).unwrap();
    assert_eq!(actual, expected);
    assert_eq!(bodies, expected_bodies);
    assert_same_mesh(&mesh, &expected_mesh);
}

#[test]
fn a_single_swept_side_suffices_at_each_rigid_skin_interface() {
    for (radii, pair_count) in [([0., 0., 0.125], 0), ([0.0625, 0.125, 0.], 3)] {
        let (mut mesh, mut bodies) = scene();
        let contacts = advance_margins(
            &mut mesh,
            &mut bodies,
            &radii.map(|radius| [radius, 1. / 128.]),
            &[material(0., 0.); 3],
            &mut RigidTriangleHistory::default(),
        )
        .unwrap();
        assert_eq!(contacts.pairs.len(), pair_count);
        assert_eq!(contacts.surface.rigid.len(), 3);
        assert!(contacts
            .surface
            .rigid
            .iter()
            .all(|(id, contact)| { *id == 1 && contact.distance == 0. && contact.force.z > 0. }));
    }
}

#[test]
fn invalid_margins_and_links_preserve_the_stack_and_cached_skin_contacts() {
    let (mut mesh, mut bodies) = scene();
    configure_compounds(&mut bodies, true);
    let laws = [material(0.5, 0.); 3];
    let mut history = RigidTriangleHistory::default();
    for step in 1..=43 {
        if step == 33 {
            for id in 0..3 {
                mesh.set_load(id, Vec3::Z * 8.).unwrap();
            }
        }
        advance_margins(&mut mesh, &mut bodies, &MARGINS, &laws, &mut history).unwrap();
    }
    let mut reference = history.clone();
    let mut expected_mesh = mesh.clone();
    let mut expected_bodies = bodies.clone();
    let mut reject = |margins: &[[f64; 2]]| {
        assert!(matches!(
            advance_margins(&mut mesh, &mut bodies, margins, &laws, &mut history),
            Err(Error::InvalidProjection)
        ));
        assert_eq!(bodies, expected_bodies);
        assert_same_mesh(&mesh, &expected_mesh);
    };
    reject(&[]);
    reject(&MARGINS[..2]);
    reject(&[MARGINS[0]; 4]);
    for i in 0..3 {
        for j in 0..2 {
            for x in [-0.01, f64::NAN, f64::INFINITY, f64::MAX] {
                let mut invalid = MARGINS;
                invalid[i][j] = x;
                reject(&invalid);
            }
        }
    }
    for rigid in 0..2 {
        let mut invalid = MARGINS;
        invalid[rigid][0] = 0.;
        invalid[2][0] = 0.;
        reject(&invalid);
    }

    // The linked API uses shared margins, which would invalidate this
    // cache if it committed the trial before checking the second link.
    for (bad, error) in [
        ([0, 0], Error::InvalidProjection),
        ([3, 4], Error::InvalidProjection),
        ([1, 6], Error::InvalidNode),
    ] {
        let result = mesh.step_rigid_stack_linked(
            DT,
            &mut bodies,
            &FACES,
            &[[0, 3], bad],
            RADII,
            ENVELOPES,
            &laws,
            1. / 256.,
            projection(),
            &mut history,
        );
        assert_eq!(result.unwrap_err(), error);
        assert_eq!(bodies, expected_bodies);
        assert_same_mesh(&mesh, &expected_mesh);
    }

    // At step 44 the three XYZ contacts survive only in the cache.
    // Changing an envelope must discard that cache before the next solve.
    for i in 0..3 {
        let mut changed = MARGINS;
        changed[i][1] *= 0.5;
        let restarted = advance_margins(
            &mut mesh.clone(),
            &mut bodies.clone(),
            &changed,
            &laws,
            &mut history.clone(),
        )
        .unwrap();
        assert!(restarted.surface.rigid.is_empty());
    }
    let expected = advance_margins(
        &mut expected_mesh,
        &mut expected_bodies,
        &MARGINS,
        &laws,
        &mut reference,
    )
    .unwrap();
    assert_eq!(expected.surface.rigid.len(), 3);
    let actual = advance_margins(&mut mesh, &mut bodies, &MARGINS, &laws, &mut history).unwrap();
    assert_eq!(actual, expected);
    assert_eq!(bodies, expected_bodies);
    assert_same_mesh(&mesh, &expected_mesh);
}

#[test]
fn failed_projection_rolls_back_motion_and_the_next_solve() {
    let (mut mesh, mut bodies) = scene();
    let mut history = RigidTriangleHistory::default();
    let laws = [material(0.5, 0.); 3];
    advance(&mut mesh, &mut bodies, &laws, &mut history).unwrap();
    let mut reference = history.clone();
    // Evict the support pair in the trial collision pass, then make
    // the first bar collapse as positions are integrated.
    let (mut trial, mut far) = scene();
    far[0].position.z = -4.;
    far[1].position.z = -2.;
    far[1].velocity.x = 0.25;
    trial.set_load(0, Vec3::Z * (2. / (DT * DT))).unwrap();
    let before = trial.clone();
    let original = far.clone();
    assert!(matches!(
        advance(&mut trial, &mut far, &laws, &mut history),
        Err(Error::DegenerateBar)
    ));
    assert_same_mesh(&trial, &before);
    assert_eq!(far, original);
    let mut expected_mesh = mesh.clone();
    let mut expected_bodies = bodies.clone();
    let expected = advance(
        &mut expected_mesh,
        &mut expected_bodies,
        &laws,
        &mut reference,
    )
    .unwrap();
    let actual = advance(&mut mesh, &mut bodies, &laws, &mut history).unwrap();
    assert_eq!(actual, expected);
    assert_eq!(bodies, expected_bodies);
    assert_same_mesh(&mesh, &expected_mesh);
}

#[test]
fn stack_tracks_wide_face_ids_and_restarts_after_topology_edits() {
    let (mut mesh, mut bodies) = scene();
    // Keep only the original triangle of each body near the load. The
    // distant faces make both active indices wider than a byte.
    for (id, body) in bodies.iter_mut().enumerate() {
        let active = body.faces.pop().unwrap();
        for k in 0..(256 + id) {
            let x = (10. + 2. * (k % 17) as f64) * if id == 0 { -1. } else { 1. };
            let p = Vec3::new(x, 2. * (k / 17) as f64, 0.);
            let i = body.vertices.len();
            body.vertices.extend([p, p + Vec3::X, p + Vec3::Y]);
            body.faces.push([i, i + 1, i + 2]);
        }
        body.faces.push(active);
    }
    let laws = [material(0.5, 0.); 3];
    let mut history = RigidTriangleHistory::default();
    for _ in 0..2 {
        let step = advance(&mut mesh, &mut bodies, &laws, &mut history).unwrap();
        assert_eq!(step.pairs.len(), 3);
        assert!(step.pairs.iter().all(|p| p.faces == [256, 257]));
        assert_eq!(step.surface.rigid.len(), 3);
        assert!(step
            .surface
            .rigid
            .iter()
            .all(|(id, p)| *id == 1 && p.rigid_face == 257));
    }

    // Renumber without changing geometry or the number of faces.
    bodies[1].faces.swap(1, 257);
    let mut reference = mesh.clone();
    let mut fresh = bodies.clone();
    let expected = advance(
        &mut reference,
        &mut fresh,
        &laws,
        &mut RigidTriangleHistory::default(),
    )
    .unwrap();
    let actual = advance(&mut mesh, &mut bodies, &laws, &mut history).unwrap();
    assert_eq!(actual.pairs.len(), 3);
    assert!(actual.pairs.iter().all(|p| p.faces == [256, 1]));
    assert_eq!(actual, expected);
    assert_eq!(bodies, fresh);
    assert_same_mesh(&mesh, &reference);
}

#[test]
fn single_prescribed_plate_respects_per_face_margins_and_filters() {
    // Patch 0 touches the plate. Patch 1 has a positive gap inside its
    // envelope. Both triangles have free nodes of mass 2 kg.
    let gap = 1. / 1024.;
    let points = [(-0.375, 15. / 128.), (0.375, 17. / 128. + gap)]
        .into_iter()
        .flat_map(|(x, z)| {
            let p = Vec3::new(x, 0., z);
            [p, p + Vec3::X * 0.25, p + Vec3::Y * 0.25]
        })
        .collect::<Vec<_>>();
    let scene = suspended_mesh(&points, 3);
    let mut plate = support(1., 0., 8., 2.);
    plate.velocity = Vec3::Z * 0.25;
    for mask in [0, 2, 4, 6] {
        let mut mesh = scene.clone();
        let mut bodies = [plate.clone()];
        let hits = mesh
            .step_rigid_stack_kinematic(
                DT,
                &mut bodies,
                &PATCHES,
                &FACE_MARGINS[1..],
                &[material(0., 0.); 3],
                &[(0, mask), (1, 1), (2, 1)],
                &[true],
                1. / 256.,
                projection(),
                &mut RigidTriangleHistory::default(),
            )
            .unwrap();
        assert!(hits.pairs.is_empty() && hits.surface.internal.is_empty());
        assert_eq!(bodies[0].position, plate.velocity * DT);
        assert_eq!(bodies[0].velocity, plate.velocity);
        for (index, face) in PATCHES.into_iter().enumerate() {
            let enabled = mask & (2 << index) != 0;
            let distance = if index == 0 { 0. } else { gap };
            let contacts = hits
                .surface
                .rigid
                .iter()
                .filter(|(_, hit)| hit.face == face);
            assert_eq!(contacts.clone().count(), if enabled { 3 } else { 0 });
            // An enabled node follows the plate less the allowed gap
            // closure. A masked node accelerates under its applied load.
            let free = if index == 0 { -8. } else { -16. } * DT / 2.;
            let speed = if enabled {
                plate.velocity.z - 0.75 * distance / DT
            } else {
                free
            };
            for (body, hit) in contacts {
                assert_eq!(*body, 0);
                assert_eq!(hit.distance, distance);
                assert_eq!(hit.force, Vec3::Z * ((speed - free) * 2. / DT));
            }
            for id in face {
                assert_eq!(mesh.node(id).unwrap().velocity.z, speed);
            }
        }
    }
}

#[test]
fn lone_prescribed_body_advances_with_no_xyz_nodes_or_faces() {
    let mut mesh = Mesh::new(-8. * Vec3::Z);
    let mut body = support(1., 0., 8., 2.);
    body.velocity = Vec3::new(0.25, 0., -0.125);
    body.angular_velocity = Vec3::Z;
    let mut bodies = [body.clone()];
    let mut history = RigidTriangleHistory::default();
    for step in 1..=4 {
        let hits = mesh
            .step_rigid_stack_kinematic(
                DT,
                &mut bodies,
                &[],
                &FACE_MARGINS[..1],
                &[material(0., 0.)],
                &[(0, ALL_FAMILIES)],
                &[true],
                0.,
                projection(),
                &mut history,
            )
            .unwrap();
        assert_eq!(hits, StackContacts::default());
        let time = f64::from(step) * DT;
        assert_eq!(mesh.time(), time);
        assert_eq!(bodies[0].velocity, body.velocity);
        assert_eq!(bodies[0].angular_velocity, body.angular_velocity);
        assert_eq!(bodies[0].position, time * body.velocity);
        let expected = Vec3::new(time.cos(), time.sin(), 0.);
        assert!((bodies[0].rotation.rotate(Vec3::X) - expected).norm() < 1e-13);
    }
}

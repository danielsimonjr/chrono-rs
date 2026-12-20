//! A loaded node crossing the seam of two moving triangles (src/tests/rust/fea-seam.sh).
use chrono_rs::{
    fea::{ExplicitMethod, Mesh, NodeFace, Projection},
    math::Vec3,
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const RADIUS: f64 = 1. / 8.;
const FACES: [[usize; 3]; 2] = [[1, 2, 3], [2, 1, 4]];

fn bars() -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    let positions = [
        Vec3::new(-1. / 32., 0., RADIUS),
        -Vec3::Y,
        Vec3::Y,
        -Vec3::X,
        Vec3::X,
    ];
    for p in positions {
        mesh.add_node(p, false).unwrap();
    }
    for (id, p) in positions.into_iter().enumerate() {
        let axis = if id == 0 { Vec3::Z } else { -Vec3::Z };
        mesh.add_node(p + axis, true).unwrap();
        mesh.add_bar(id, id + 5, 0.25, 16., 400., 1. / 64.).unwrap();
    }
    mesh.set_load(0, Vec3::new(4., 0., -8.)).unwrap();
    mesh
}

// Use signed areas on the incoming configuration to resolve each force
// onto the support nodes independently of the solver Jacobian.
fn distribute(points: &[Vec3; 5], hit: NodeFace, force: Vec3, reactions: &mut [Vec3; 5]) {
    let p = points[hit.node];
    let [a, b, c] = hit.face.map(|id| points[id]);
    let area = (b - a).cross(c - a);
    let normal = area.normalized();
    let height = (p - a).dot(normal);
    assert!(height > 0. && height <= RADIUS + 1e-14);
    let load = force.dot(normal);
    assert!(load >= 0.);
    assert!((force - normal * load).norm() <= hit.friction * load + 1e-13);
    reactions[hit.node] += force;
    let areas = [
        (b - p).cross(c - p),
        (c - p).cross(a - p),
        (a - p).cross(b - p),
    ];
    for (id, part) in hit.face.into_iter().zip(areas) {
        let weight = area.dot(part) / area.norm_squared();
        assert!(weight > 0.);
        reactions[id] -= force * weight;
    }
}

#[test]
fn automatic_selection_tracks_contact_across_the_moving_seam() {
    let projection = Projection {
        stabilization: 0.75,
        max_recovery_speed: 1. / 256.,
        solver: ChronoPsor {
            max_iterations: 4,
            ..ChronoPsor::default()
        },
    };
    let mut rows = include_str!("fea-seam.csv").lines();
    for mu in [0., 0.125] {
        let mut mesh = bars();
        let mut first_right = None;
        let mut last_left = None;
        let mut masks = [0; 4];
        let mut loaded = [0; 2];
        for index in 1..=96 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 40);
            assert_eq!(row[..3], [mu, index as f64, index as f64 * DT]);
            if index == 65 {
                mesh.set_load(0, Vec3::Z * 8.).unwrap();
            }
            let points = std::array::from_fn(|id| mesh.node(id).unwrap().position);
            let hits = mesh.node_face_contacts(&[0], &FACES, RADIUS, mu).unwrap();
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            let forces = mesh
                .step_projected_faces(DT, ExplicitMethod::SemiImplicit, &[], &hits, projection)
                .unwrap();
            assert_eq!(forces.len(), hits.len());
            assert_eq!(mesh.time(), row[2]);
            let compare = |column: usize, v: Vec3, tolerance: f64| {
                for (i, component) in [v.x, v.y, v.z].into_iter().enumerate() {
                    let expected = row[column + i];
                    assert!(
                        (component - expected).abs() < tolerance,
                        "friction {mu}, step {index}, field {}, {component} vs {expected}",
                        column + i
                    );
                }
            };
            let mut reactions = [Vec3::ZERO; 5];
            let mut by_face = [Vec3::ZERO; 2];
            let mut mask = 0;
            for (hit, force) in hits.into_iter().zip(forces) {
                let side = FACES.iter().position(|&face| face == hit.face).unwrap();
                assert!(mask < (1 << side), "duplicate or out-of-order hit");
                mask |= 1 << side;
                by_face[side] = force;
                loaded[side] += usize::from(force != Vec3::ZERO);
                distribute(&points, hit, force, &mut reactions);
            }
            masks[mask] += 1;
            assert_eq!(row[33], mask as f64, "friction {mu}, step {index}");
            compare(34, by_face[0], 1e-12);
            compare(37, by_face[1], 1e-12);
            if mask & 1 != 0 {
                last_left = Some(index);
            }
            if mask & 2 != 0 {
                first_right.get_or_insert(index);
            }
            let mut total = Vec3::ZERO;
            for (id, reaction) in reactions.into_iter().enumerate() {
                let node = mesh.node(id).unwrap();
                compare(3 + 6 * id, node.position, 1e-13);
                compare(6 + 6 * id, node.velocity, 1e-13);
                let predicted = free.node(id).unwrap();
                let dv = node.velocity - predicted.velocity;
                let impulse = dv * node.mass;
                total += impulse;
                assert!((impulse - reaction * DT).norm() < 1e-13);
                assert!((node.position - predicted.position - dv * DT).norm() < 1e-13);
            }
            assert!(total.norm() < 1e-13);
        }
        let crossover = (last_left.unwrap(), first_right.unwrap());
        if mu == 0. {
            // Simultaneous interior contacts on both sides of the bent seam.
            assert_eq!(crossover, (23, 23));
            assert_eq!(masks, [36, 19, 40, 1]);
            assert_eq!(loaded, [20, 40]);
        } else {
            assert_eq!(crossover, (25, 29));
            assert_eq!(masks, [74, 13, 9, 0]);
            assert_eq!(loaded, [13, 9]);
        }
    }
    assert!(rows.next().is_none());
}

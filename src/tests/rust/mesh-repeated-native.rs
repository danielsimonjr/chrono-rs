// Run beside steps.csv from mesh-repeated.sh, or pass the CSV path.
// Each scene uses one world for all 80 placements. Verify each contact
// against both Chrono_core and a newly constructed Rust scene.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};

const STEPS: usize = 80;
const DT: f64 = 1. / 256.;

fn xyz(r: &[f64], start: usize) -> Vec3 {
    Vec3::new(r[start], r[start + 1], r[start + 2])
}

fn scene(r: &[f64]) -> (System, usize) {
    let mut world = System::new(Vec3::ZERO);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 8.,
        ..Nsc::default()
    })));
    let mut floor = Body::new(1., Vec3::ZERO).unwrap();
    floor.fixed = true;
    let surface = TriangleMesh::new(
        vec![Vec3::ZERO, 2. * Vec3::X, 2. * Vec3::Y],
        vec![[0, 1, 2]],
    )
    .unwrap();
    floor.mesh = Some(CollisionMesh::new(surface).unwrap());
    floor.mesh_sweep_radius = 1. / 32.;
    let mut body = if r[0] == 1. {
        Body::cylinder(2., xyz(r, 6), 0.1875, 0.5).unwrap()
    } else {
        Body::cuboid(2., xyz(r, 6), Vec3::new(0.5, 0.25, 0.375)).unwrap()
    };
    body.inertia = Vec3::new(1., 1., 1.);
    body.collision_envelope = r[2];
    let id = if r[1] == 1. {
        let id = world.add_body(body);
        world.add_body(floor);
        id
    } else {
        world.add_body(floor);
        world.add_body(body)
    };
    (world, id)
}

#[derive(Default, Debug)]
struct Stats {
    starts: usize,
    clears: usize,
    drops: usize,
    hits: usize,
    max_age: usize,
    max_witness: f64,
    max_impulse: f64,
}

fn main() {
    let path = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "steps.csv".into());
    let input = std::fs::read_to_string(path).unwrap();
    let rows: Vec<Vec<f64>> = input
        .lines()
        .skip(1)
        .map(|line| {
            let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
            assert!(r.len() == 27 && r.iter().all(|v| v.is_finite()));
            r
        })
        .collect();
    assert_eq!(rows.len(), 16 * STEPS);
    let mut stats: [Stats; 4] = Default::default();
    for (trial, sequence) in rows.chunks_exact(STEPS).enumerate() {
        let (mut world, id) = scene(&sequence[0]);
        let mut previous = 0;
        for (step, r) in sequence.iter().enumerate() {
            let label = format!("trial {} step {step}", trial + 1);
            assert_eq!(r[..4], sequence[0][..4], "{label}");
            assert_eq!(r[4], step as f64, "{label}");
            let body = world.body_mut(id).unwrap();
            body.set_reference_to_world(Frame::new(xyz(r, 6), Quat::IDENTITY))
                .unwrap();
            body.velocity = r[5] * Vec3::X;
            body.angular_velocity = Vec3::ZERO;
            let hits = world.contacts().unwrap();
            let (mut fresh, _) = scene(r);
            let current = fresh.contacts().unwrap();
            assert_eq!(hits.len(), current.len(), "{label}");
            for (a, b) in hits.iter().zip(current) {
                assert_eq!((a.a, a.b, a.contact), (b.a, b.b, b.contact), "{label}");
            }
            assert_eq!(hits.len() as f64, r[15], "{label}");
            assert!(hits.len() <= 1);
            // The C++ callbacks record a clear before each new detection if
            // the preceding witness survived, and two refreshes per survivor.
            let count = hits.len();
            let age = 2 * count;
            assert_eq!(
                r[10..15],
                [
                    1.,
                    previous as f64,
                    (1 - count) as f64,
                    age as f64,
                    age as f64
                ],
                "{label}"
            );
            let s = &mut stats[2 * (r[0] as usize) + usize::from(r[9] > 0.)];
            s.starts += 1;
            s.clears += previous;
            s.drops += 1 - count;
            s.hits += count;
            s.max_age = s.max_age.max(age);
            previous = count;
            if let Some(h) = hits.first() {
                let c = h.contact;
                let (p, q, n) = if h.b == id {
                    (c.point_a, c.point_b, c.normal)
                } else {
                    (c.point_b, c.point_a, -c.normal)
                };
                let actual = [c.depth, p.x, p.y, p.z, q.x, q.y, q.z, n.x, n.y, n.z];
                for (value, expected) in actual.into_iter().zip(&r[16..26]) {
                    let error = (value - expected).abs();
                    assert!(error <= 1e-12, "{label} witness error {error}");
                    s.max_witness = s.max_witness.max(error);
                }
            }
            world.step(DT).unwrap();
            let impulse = DT * world.contact_load(id).unwrap().force.z;
            let error = (impulse - r[26]).abs();
            assert!(error <= 1e-9, "{label} impulse error {error}");
            s.max_impulse = s.max_impulse.max(error);
        }
    }
    for (name, s) in ["box T=0", "box T>0", "cylinder T=0", "cylinder T>0"]
        .into_iter()
        .zip(stats)
    {
        assert_eq!(s.starts, 4 * STEPS);
        println!("{name} {s:?}");
    }
}

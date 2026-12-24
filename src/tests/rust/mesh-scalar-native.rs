// Replay the one-step mesh-box and mesh-cylinder Chrono_core simulations.
// Run beside box/ and cylinder/ from mesh-refresh.sh, or supply both directories.
use chrono_rs::{
    geometry::{CollisionMesh, Contact},
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};
use std::{fs::read_to_string, path::Path};

const DT: f64 = 1. / 64.;
const GEOMETRY_TOL: f64 = 1e-12;
const DYNAMICS_TOL: f64 = 1e-9;

fn xyz(row: &[f64], i: usize) -> Vec3 {
    Vec3::new(row[i], row[i + 1], row[i + 2])
}

fn scene(r: &[f64], cylinder: bool) -> (System, usize) {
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

    let x = 2. * Vec3::X;
    let y = 2. * Vec3::Y;
    let mut triangles = vec![[0, 1, 2]];
    if r[5] == 1. {
        triangles.push([1, 3, 2]);
    }
    let surface = TriangleMesh::new(vec![Vec3::ZERO, x, y, x + y], triangles).unwrap();
    let mut floor = Body::new(1., Vec3::ZERO).unwrap();
    floor.fixed = true;
    floor.mesh = Some(CollisionMesh::new(surface).unwrap());
    floor.mesh_sweep_radius = r[1];
    floor.collision_envelope = r[2];

    let center = xyz(r, 7);
    let mut body = if cylinder {
        let mut b = Body::cylinder(2., center, 0.1875, 0.5).unwrap();
        b.mesh_cylinder_margin = r[6];
        b
    } else {
        let mut b = Body::cuboid(2., center, Vec3::new(0.5, 0.25, 0.375)).unwrap();
        b.mesh_box_margin = r[6];
        b
    };
    body.collision_envelope = r[3];
    body.orientation = Quat::new(r[13], r[14], r[15], r[16]);
    body.inertia = Vec3::new(1., 1., 1.);
    body.velocity = -2. * xyz(r, 10);
    let id = if r[0] == 1. {
        let id = world.add_body(body);
        world.add_body(floor);
        id
    } else {
        world.add_body(floor);
        world.add_body(body)
    };
    (world, id)
}

fn max_component(v: Vec3) -> f64 {
    assert!(v.is_finite());
    v.x.abs().max(v.y.abs()).max(v.z.abs())
}

// The two seam contacts are unordered. Compare both permutations, keeping
// the pairing that minimizes the largest error across all witness fields.
fn geometry_errors(hits: &[Contact], expected: &[f64]) -> [f64; 5] {
    let mut best = [f64::INFINITY; 5];
    for order in [[0, 1], [1, 0]] {
        let mut errors = [0f64; 5];
        for (h, r) in expected.chunks_exact(11).enumerate() {
            let i = if hits.len() < 2 { h } else { order[h] };
            let c = hits[i];
            let differences = [
                (c.depth - r[0]).abs(),
                (c.effective_radius - r[1]).abs(),
                max_component(c.point_a - xyz(r, 2)),
                max_component(c.point_b - xyz(r, 5)),
                max_component(c.normal - xyz(r, 8)),
            ];
            for (peak, delta) in errors.iter_mut().zip(differences) {
                assert!(delta.is_finite());
                *peak = peak.max(delta);
            }
        }
        let largest = |v: [f64; 5]| v.into_iter().fold(0., f64::max);
        if largest(errors) < largest(best) {
            best = errors;
        }
    }
    best
}

fn check(dir: &str, cylinder: bool) -> bool {
    let input = read_to_string(Path::new(dir).join("raw.csv")).unwrap();
    let mut peaks = [0f64; 8];
    let mut worst = [0usize; 8];
    let mut failed = 0;
    let mut contacts = 0;
    let mut trials = 0;
    for line in input.lines().skip(1) {
        trials += 1;
        let (pose, numbers) = line.split_once(',').unwrap();
        let r: Vec<f64> = numbers.split(',').map(|s| s.parse().unwrap()).collect();
        assert!(r.iter().all(|v| v.is_finite()));
        let expected = r[22] as usize;
        assert!(expected <= 2 && r[22] == expected as f64);
        assert_eq!(r.len(), 23 + 11 * expected);
        let (mut world, id) = scene(&r, cylinder);
        let mut hits = Vec::new();
        for hit in world.contacts().unwrap() {
            let mut c = hit.contact;
            // Like Report::OnReportContact, express every normal mesh to primitive.
            if hit.a == id {
                std::mem::swap(&mut c.point_a, &mut c.point_b);
                c.normal = -c.normal;
            } else {
                assert_eq!(hit.b, id);
            }
            hits.push(c);
        }
        contacts += hits.len();
        let mut delta = [0.; 8];
        if hits.len() == expected {
            delta[..5].copy_from_slice(&geometry_errors(&hits, &r[23..]));
        }
        if hits.len() != expected || delta[..5].iter().any(|&v| v > GEOMETRY_TOL) {
            if failed < 5 {
                eprintln!("{dir} trial {trials} {pose}: expected {expected}, got {}, geometry errors {:?}", hits.len(), &delta[..5]);
            }
            failed += 1;
        }

        world
            .step(DT)
            .unwrap_or_else(|err| panic!("{dir} trial {trials} {pose}: {err}"));
        let normal = xyz(&r, 10);
        let body = world.body(id).unwrap();
        let impulse = DT * world.contact_load(id).unwrap().force.dot(normal);
        let speed = body.velocity.dot(normal);
        // The contact impulse is the only source of momentum in zero gravity.
        assert!(
            (speed + 2. - impulse / 2.).abs() <= DYNAMICS_TOL,
            "{dir} trial {trials}"
        );
        delta[5] = (impulse - r[17]).abs();
        delta[6] = (speed - r[18]).abs();
        delta[7] = max_component(body.angular_velocity - xyz(&r, 19));
        for (i, value) in delta.into_iter().enumerate() {
            assert!(value.is_finite());
            if trials == 1 || value > peaks[i] {
                peaks[i] = value;
                worst[i] = trials;
            }
        }
    }
    println!("{dir}: {trials} trials, {contacts} contacts, {failed} geometry mismatches");
    for (i, name) in [
        "gap",
        "effective radius",
        "mesh point",
        "primitive point",
        "normal",
        "impulse",
        "normal speed",
        "angular speed",
    ]
    .into_iter()
    .enumerate()
    {
        println!("  {name} max error {:e} at trial {}", peaks[i], worst[i]);
    }
    trials == 2880
        && contacts == (if cylinder { 2019 } else { 2048 })
        && failed == 0
        && peaks[5..].iter().all(|&v| v <= DYNAMICS_TOL)
}

fn main() {
    let dirs: Vec<_> = std::env::args().skip(1).collect();
    let (a, b) = match dirs.as_slice() {
        [] => ("box", "cylinder"),
        [a, b] => (a.as_str(), b.as_str()),
        _ => panic!("expected box and cylinder trace directories"),
    };
    let boxes = check(a, false);
    let cylinders = check(b, true);
    assert!(boxes && cylinders, "scalar mesh replay failed");
}

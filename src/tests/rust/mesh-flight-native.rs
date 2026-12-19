// Run beside flight.csv from mesh-flight.sh, or pass the CSV path.
// Append --slide for mu=1/32 or --friction for mu=0.5 on the single triangle.
// For the two-triangle floor use --seam (mu=0), --seam-slide or --seam-friction.
// Write native-free.csv and native-step.csv with the same schema as the input.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};
use std::{
    fs::{read_to_string, File},
    io::{BufWriter, Write},
};

const STEPS: usize = 256;
const DT: f64 = 1. / 256.;

fn xyz(row: &[f64], i: usize) -> Vec3 {
    Vec3::new(row[i], row[i + 1], row[i + 2])
}

fn scene(r: &[f64], friction: f64, seam: bool) -> (System, usize) {
    let mut world = System::new(-9.81 * Vec3::Z);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 8.,
        ..Nsc::default()
    })));
    let mut floor = Body::new(1., Vec3::ZERO).unwrap();
    floor.fixed = true;
    let mut vertices = vec![Vec3::ZERO, 2. * Vec3::X, 2. * Vec3::Y];
    let mut faces = vec![[0, 1, 2]];
    if seam {
        vertices.push(Vec3::new(2., 2., 0.));
        faces.push([1, 3, 2]);
    }
    let mesh = TriangleMesh::new(vertices, faces).unwrap();
    floor.mesh = Some(CollisionMesh::new(mesh).unwrap());
    floor.mesh_sweep_radius = 1. / 32.;

    let mut body = if r[0] == 1. {
        Body::cylinder(2., xyz(r, 4), 0.1875, 0.5).unwrap()
    } else {
        Body::cuboid(2., xyz(r, 4), Vec3::new(0.5, 0.25, 0.375)).unwrap()
    };
    body.inertia = Vec3::new(1., 1., 1.);
    body.collision_envelope = r[2];
    // Match the WebAssembly orientation setter.
    let q = Quat::new(r[7], r[8], r[9], r[10]);
    assert!((q.norm() - 1.).abs() < 1e-9);
    body.orientation = q.normalized();
    body.velocity = xyz(r, 11);
    body.angular_velocity = xyz(r, 14);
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

fn state(body: &Body) -> [f64; 13] {
    let p = body.position;
    let q = body.orientation;
    let v = body.velocity;
    let w = body.angular_velocity;
    [
        p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
    ]
}

fn predict(world: &mut System, id: usize, source: &[f64], seam: bool) -> Vec<f64> {
    let mut row = vec![0.; source.len()];
    row[..4].copy_from_slice(&source[..4]);
    row[4..17].copy_from_slice(&state(world.body(id).unwrap()));
    // The C++ report refers to the witnesses before integration.
    let hits = world.contacts().unwrap();
    assert!(hits.len() <= if seam { 2 } else { 1 });
    row[30] = hits.len() as f64;
    // Keep native hit order. Unused ten-field groups remain zero.
    for (i, hit) in hits.iter().enumerate() {
        let c = hit.contact;
        let (a, b, n) = if hit.b == id {
            (c.point_a, c.point_b, c.normal)
        } else {
            (c.point_b, c.point_a, -c.normal)
        };
        let k = 31 + 10 * i;
        row[k..k + 10].copy_from_slice(&[c.depth, a.x, a.y, a.z, b.x, b.y, b.z, n.x, n.y, n.z]);
    }
    world
        .step(DT)
        .unwrap_or_else(|e| panic!("scene and step {:?}: {e}", &source[..4]));
    row[17..30].copy_from_slice(&state(world.body(id).unwrap()));
    let impulse = DT * world.contact_load(id).unwrap().force;
    // The only other force is gravity. Check both tangential components
    // as well as the vertical component, including steps without contact.
    let expected = 2. * (xyz(&row, 24) - xyz(&row, 11) + (9.81 * DT) * Vec3::Z);
    assert!(
        (impulse - expected).norm() <= 1e-10,
        "scene and step {:?}: impulse {impulse:?}, expected {expected:?}",
        &source[..4]
    );
    let j = row.len() - 2;
    row[j] = if seam {
        impulse.norm()
    } else {
        impulse.dot(xyz(&row, 38))
    };
    row[j + 1] = impulse.z;
    assert!(row.iter().all(|x| x.is_finite()));
    row
}

fn write_row(out: &mut impl Write, row: Vec<f64>) -> std::io::Result<()> {
    write!(out, "{}", row[0])?;
    for value in &row[1..] {
        write!(out, ",{value}")?;
    }
    writeln!(out)
}

fn main() -> std::io::Result<()> {
    let mut args: Vec<_> = std::env::args().skip(1).collect();
    let (friction, seam) = match args.last().map(String::as_str) {
        Some("--friction") => (0.5, false),
        Some("--slide") => (1. / 32., false),
        Some("--seam") => (0., true),
        Some("--seam-slide") => (1. / 32., true),
        Some("--seam-friction") => (0.5, true),
        _ => (0., false),
    };
    if friction > 0. || seam {
        args.pop();
    }
    let path = match args.as_slice() {
        [] => "flight.csv",
        [path] if !path.starts_with("--") => path,
        _ => panic!("usage: mesh-flight-native [flight.csv] [--friction|--slide|--seam|--seam-slide|--seam-friction]"),
    };
    let text = read_to_string(path)?;
    let mut lines = text.lines();
    let header = lines.next().unwrap();
    let width = if seam { 53 } else { 43 };
    assert_eq!(header.split(',').count(), width);
    let rows: Vec<Vec<f64>> = lines
        .map(|line| {
            let values: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
            assert!(values.iter().all(|x| x.is_finite()));
            assert_eq!(values.len(), width);
            values
        })
        .collect();
    assert_eq!(rows.len(), 8 * STEPS);
    let mut free = BufWriter::new(File::create("native-free.csv")?);
    let mut step = BufWriter::new(File::create("native-step.csv")?);
    let mut iterations = if seam && friction > 0. {
        let mut out = BufWriter::new(File::create("native-iterations.csv")?);
        writeln!(out, "scene,step,count,iterations,continuous_iterations")?;
        Some(out)
    } else {
        None
    };
    writeln!(free, "{header}")?;
    writeln!(step, "{header}")?;
    for (index, sequence) in rows.chunks_exact(STEPS).enumerate() {
        let (mut free_limit, mut step_limit) = (0, 0);
        let (mut world, id) = scene(&sequence[0], friction, seam);
        for (i, r) in sequence.iter().enumerate() {
            assert_eq!(r[..3], sequence[0][..3]);
            assert_eq!(r[3], i as f64);
            write_row(&mut free, predict(&mut world, id, r, seam))?;
            // New world for each one-step prediction, including solver history.
            let (mut fresh, id) = scene(r, friction, seam);
            let prediction = predict(&mut fresh, id, r, seam);
            if let Some(out) = &mut iterations {
                let count = prediction[30] as usize;
                let n = fresh.contact_solve_stats().map_or(0, |s| s.iterations);
                let continuous = world.contact_solve_stats().map_or(0, |s| s.iterations);
                writeln!(out, "{index},{i},{count},{n},{continuous}")?;
            }
            write_row(&mut step, prediction)?;
            if seam && friction > 0. {
                let at_limit = |sys: &System| {
                    sys.contact_solve_stats()
                        .is_some_and(|s| s.iterations == 300)
                };
                free_limit += usize::from(at_limit(&world));
                step_limit += usize::from(at_limit(&fresh));
            }
        }
        if seam && friction > 0. {
            eprintln!("Native scene {index} steps at iteration limit: free={free_limit} restarted={step_limit}");
        }
    }
    if let Some(out) = &mut iterations {
        out.flush()?;
    }
    free.flush()?;
    step.flush()
}

//! Text files of Chrono::DEM against the functions of dem-files.sh:
//! `WriteMesh`, `WriteMeshes`, `WriteContactInfoFile`,
//! `WriteContactHistoryFile`, `ReadContactHistoryFile` and `ShowJSONUsage`.
//! Every text must be equal, byte for byte.
use chrono_rs::{
    dem::{
        files::contact_info, json::JSON_USAGE, output::OutputMode, record::ContactPartner,
        record::ContactRecord, Dem, Friction, Material, Mesh,
    },
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};
use std::sync::Arc;

fn section(name: &str) -> &'static str {
    let text = include_str!("dem-files.txt");
    let start = format!("== {name}\n");
    let from = text.find(&start).unwrap() + start.len();
    let rest = &text[from..];
    &rest[..rest.find("== ").unwrap_or(rest.len())]
}

fn mesh(points: &[[f64; 3]], faces: &[[usize; 3]], frame: Frame) -> Mesh {
    let vertices = points.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect();
    Mesh {
        surface: Arc::new(TriangleMesh::new(vertices, faces.to_vec()).unwrap()),
        mass: 1.,
        frame,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    }
}

fn system() -> Dem {
    let corner = Vec3::new(5., 5., 5.);
    let mut d = Dem::new(0.5, 2., 1e4, 1., Vec3::new(0., 0., -9.81), -corner, corner).unwrap();
    for i in 0..4 {
        d.add_particle(Vec3::new(f64::from(i), 0., 0.), Vec3::ZERO)
            .unwrap();
    }
    d
}

const FRICTION: Friction = Friction {
    coefficient: 0.5,
    stiffness: 1e3,
    damping: 1.,
};

#[test]
fn usage_and_meshes_equal_the_compiled_writers() {
    assert_eq!(JSON_USAGE, section("usage"));
    let mut d = system();
    assert_eq!((d.meshes_file(), d.mesh_file(0)), (None, None));
    let points = [
        [-1.5, -1., 0.],
        [1.25, -1., 1. / 3.],
        [0., 2.000001, 1e-7],
        [123456.75, 1., 2.],
    ];
    d.add_mesh(mesh(&points, &[[0, 1, 2], [1, 3, 2]], Frame::IDENTITY))
        .unwrap();
    let pose = Frame::new(Vec3::new(0.1, -2.7, 3.3), Quat::new(0.5, 0.1, -0.7, 0.5));
    let points = [[0., 0., 0.], [0.1, 0., 0.], [0., 0.2, 0.]];
    d.add_mesh(mesh(&points, &[[2, 0, 1]], pose)).unwrap();
    let pose = Frame::new(Vec3::new(1., 1., 1.), Quat::IDENTITY);
    d.add_mesh(mesh(&points, &[[2, 0, 1]], pose)).unwrap();
    assert_eq!(d.mesh_file(0).unwrap(), section("mesh 0"));
    assert_eq!(d.mesh_file(1).unwrap(), section("mesh 1"));
    assert_eq!(d.meshes_file().unwrap(), section("meshes"));
    assert_eq!(d.mesh_file(3), None);
    d.set_output_mode(OutputMode::None);
    assert_eq!(d.mesh_file(0).unwrap(), "");
    assert_eq!(d.meshes_file().unwrap(), "");
    assert_eq!(d.mesh_file(3), None);
}

#[test]
fn contact_info_equals_the_compiled_writer() {
    let record = |particle, partner, boundary, s: f32| {
        let v = |x: f32, y: f32, z: f32| Vec3::new((s * x).into(), (s * y).into(), (s * z).into());
        ContactRecord {
            particle,
            partner,
            boundary,
            normal_force: v(1.5, -2.25, 1234567.),
            tangential_force: v(0.1, 1e-9, 3.),
            tangential_displacement: Vec3::ZERO,
            rolling_torque: v(0.01, 0., -7.),
            rolling_velocity: Vec3::ZERO,
            collision_time: 0.,
        }
    };
    let records = [
        record(1, 2, false, 3.),
        record(2, 4, true, 0.5),
        record(0, 3, false, 0.7),
        record(0, 1, false, 1.),
    ];
    assert_eq!(contact_info(&records, false), section("info"));
    assert_eq!(contact_info(&records, true), section("info rolling"));
}

#[test]
fn contact_info_file_needs_recording_and_friction() {
    let mut d = system();
    assert_eq!(d.contact_info_file(), None);
    d.set_recording_contact_info(true);
    assert_eq!(d.contact_info_file(), None);
    assert!(d.set_friction(FRICTION));
    assert_eq!(
        d.contact_info_file().unwrap(),
        "bi, bj, n_mag, fx, fy, fz\n"
    );
    // Two grains with an overlap of 0.1 m: Hertz force 1e4 * 0.1 * sqrt(0.1
    // / 0.5) = 447.214 N, no slip.
    assert!(d.set_particle_position(1, Vec3::new(0.9, 0., 0.)));
    assert!(d.set_rolling_resistance(0.1, 0.));
    d.step(1e-5).unwrap();
    assert_eq!(
        d.contact_info_file().unwrap(),
        "bi, bj, n_mag, fx, fy, fz, mx, my, mz\n0, 1, 447.214, 0, 0, 0, 0, 0, 0\n"
    );
}

#[test]
fn contact_history_round_trips_the_compiled_texts() {
    let multi = section("history multi");
    // The compiled reader and writer give the same text again.
    assert_eq!(multi, section("history again"));
    let mut d = system();
    assert_eq!(d.contact_history_file().unwrap(), "");
    assert_eq!(d.read_contact_history(multi), None);
    assert!(d.set_multi_step_friction(FRICTION));
    // Grain 2 touches boundary 4: four contacts with three grain pairs.
    assert_eq!(d.read_contact_history(multi), Some(4));
    assert_eq!(d.contact_history_file().unwrap(), multi);
    assert_eq!(
        d.neighbors(2).unwrap(),
        [ContactPartner::Particle(1), ContactPartner::Boundary(4)]
    );
    // A pair that only its larger grain lists has the opposite sign there.
    let one_sided = multi.replacen("\n1 3 ", "\n4294967295 3 ", 1);
    let mut half = d.clone();
    assert_eq!(half.read_contact_history(&one_sided), Some(4));
    assert_eq!(half.contact_history_file().unwrap(), multi);
    // Before the first step the checkpoint holds the history of the file.
    let bytes = d.checkpoint().unwrap();
    let restored = Dem::from_checkpoint(&bytes).unwrap();
    assert_eq!(restored.contact_history_file().unwrap(), multi);
    assert_eq!(restored.checkpoint().unwrap(), bytes);
    // Single-step friction with the material law gives boundaries a slot;
    // the coefficient-based law gives them none.
    let mut single = system();
    assert!(single.set_friction(FRICTION));
    assert_eq!(single.read_contact_history(multi), Some(4));
    let text = single.contact_history_file().unwrap();
    let empty = "4294967295 ".repeat(11);
    let expected: Vec<_> = section("history single").lines().collect();
    let lines: Vec<_> = text.lines().collect();
    assert_eq!(lines[..3], expected[..3]);
    assert_eq!(lines[3], format!("1 {empty}"));
    assert_eq!(lines[4], expected[4]);
    // Without displacements they start at zero.
    let mut zero = system();
    assert!(zero.set_multi_step_friction(FRICTION));
    assert_eq!(
        zero.read_contact_history(section("history single")),
        Some(4)
    );
    assert!(zero
        .contact_history_file()
        .unwrap()
        .starts_with("partners 12 history 12\n1 3 "));
}

#[test]
fn a_restart_from_the_files_continues_the_shear_springs() {
    let material = Material {
        young: 1e6,
        poisson: 0.3,
        restitution: 0.5,
    };
    let start = |d: &mut Dem| {
        assert!(d.set_materials(material, material, 0.5));
        let floor = mesh(
            &[[-4., -4., 0.], [4., -4., 0.], [0., 4., 0.]],
            &[[0, 1, 2]],
            Frame::IDENTITY,
        );
        d.add_mesh(floor).unwrap();
    };
    let corner = Vec3::new(5., 5., 5.);
    let empty = || Dem::new(0.5, 2., 1e4, 1., Vec3::new(0., 0., -9.81), -corner, corner).unwrap();
    let mut a = empty();
    start(&mut a);
    // Two grains against each other, one on the mesh and one at a wall.
    for (p, v) in [
        ([0., 0., 0.4999], [0.5, 0., 0.]),
        ([0.9999, 0., 0.5], [0., 0.3, 0.]),
        ([4.5001, 0., 2.], [0., 0., 1.]),
    ] {
        let vec = |v: [f64; 3]| Vec3::new(v[0], v[1], v[2]);
        a.add_particle(vec(p), vec(v)).unwrap();
    }
    for _ in 0..20 {
        a.step(1e-5).unwrap();
    }
    let text = a.contact_history_file().unwrap();
    // Mesh 0 has label 3 + 1 + 6 + 1, wall 1 has label 3 + 1 + 1.
    let rows: Vec<Vec<&str>> = text
        .lines()
        .skip(1)
        .map(|l| l.split(' ').collect())
        .collect();
    assert_eq!(rows[0][..2], ["1", "11"]);
    assert_eq!(rows[2][..2], ["5", "4294967295"]);
    let mut b = empty();
    start(&mut b);
    for p in a.particles() {
        b.add_particle(p.position, p.velocity).unwrap();
    }
    for i in 0..3 {
        assert!(b.set_angular_velocity(i, a.angular_velocity(i).unwrap()));
    }
    assert_eq!(b.read_contact_history(&text), Some(4));
    let mut without = b.clone();
    assert!(without.set_materials(material, material, 0.5));
    a.step(1e-5).unwrap();
    b.step(1e-5).unwrap();
    without.step(1e-5).unwrap();
    // Six digits of the springs give the velocities of the next step to 1e-10
    // m/s; a start without the springs misses them by more than 1e-7 m/s.
    let error = |x: &Dem| {
        let pairs = x.particles().iter().zip(a.particles());
        pairs
            .map(|(p, q)| (p.velocity - q.velocity).norm())
            .fold(0., f64::max)
    };
    assert!(error(&b) < 1e-10, "{:e}", error(&b));
    assert!(error(&without) > 1e-7, "{:e}", error(&without));
}

#[test]
fn malformed_history_files_change_nothing() {
    let mut d = system();
    assert!(d.set_multi_step_friction(FRICTION));
    let multi = section("history multi");
    d.read_contact_history(multi).unwrap();
    let before = d.checkpoint().unwrap();
    let lines: Vec<&str> = multi.lines().collect();
    let edit = |line: usize, from: &str, to: &str| {
        let mut lines: Vec<String> = lines.iter().map(|l| l.to_string()).collect();
        assert!(lines[line].contains(from));
        lines[line] = lines[line].replacen(from, to, 1);
        lines.join("\n")
    };
    let bad = [
        String::new(),
        "   \n\n".into(),
        edit(0, "partners", "slots"),
        lines[..4].join("\n"),
        format!("{multi}{}\n", lines[4]),
        // Itself, a repeated partner, the unused label 4, a boundary ID
        // without a boundary, a mesh that does not exist.
        edit(1, "1 3 ", "0 3 "),
        edit(1, "1 3 ", "3 3 "),
        edit(3, "1 9 ", "1 4 "),
        edit(3, "1 9 ", "1 11 "),
        edit(3, "1 9 ", "1 12 "),
        edit(3, "1 9 ", "1 -9 "),
        edit(3, "1 9 ", "1 x "),
        edit(1, "0.001", "nan"),
        edit(1, "0.001", "1e99"),
        edit(4, " 0 0 0 0 0", ""),
    ];
    for text in bad {
        assert_eq!(d.read_contact_history(&text), None, "{text}");
        assert_eq!(d.checkpoint().unwrap(), before);
    }
}

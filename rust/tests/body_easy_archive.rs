//! Replay of src/tests/rust/body-easy-archive.sh: ChSystemNSC archives with bodies of the ChBodyEasy classes, whose
//! ArchiveOutConstructor and ArchiveInConstructor write and read the version of the class and the mesh of a hull.
use chrono_rs::chrono_archive::{inspect_archive, Simulation, SystemArchive};

const INITIAL: [&str; 3] = [
    include_str!("body-easy-archive-0.json"),
    include_str!("body-easy-archive-1.json"),
    include_str!("body-easy-archive-2.json"),
];
const RESUME: [&str; 3] = [
    include_str!("body-easy-archive-resume-0.json"),
    include_str!("body-easy-archive-resume-1.json"),
    include_str!("body-easy-archive-resume-2.json"),
];
const CLASSES: [&[&str]; 3] = [
    &[
        "ChBodyEasySphere",
        "ChBodyEasyEllipsoid",
        "ChBodyEasyCylinder",
        "ChBodyEasyMesh",
        "ChBodyEasyBox",
        "ChBodyEasyClusterOfSpheres",
    ],
    &[
        "ChBodyEasyConvexHull",
        "ChBodyEasyConvexHullAuxRef",
        "ChBodyEasyConvexHull",
    ],
    &[
        "ChBodyEasyBox",
        "ChBodyEasyConvexHullAuxRef",
        "ChBodyEasyConvexHull",
    ],
];
const DT: f64 = 1. / 128.;
/// Relative to the larger of 1 and the value. Measured: 1.6e-14.
const TOL: f64 = 1.5e-13;

/// Advance to `step` and compare with its row: the number of samples and the largest error.
fn advance(
    sim: &mut Simulation,
    rows: &[Vec<f64>],
    id: usize,
    resume: bool,
    step: usize,
) -> (usize, f64) {
    sim.step(DT).unwrap();
    let key = [id as f64, f64::from(u8::from(resume)), step as f64];
    let row = rows.iter().find(|r| r[..3] == key).unwrap();
    let mut got = key.to_vec();
    got.push(sim.time());
    for b in sim.bodies() {
        let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
        got.extend([
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ]);
        let (i, frame) = (b.inertia, b.reference_moving_frame().frame);
        let (p, q) = (frame.position, frame.rotation);
        got.extend([b.mass(), i.x, i.y, i.z, p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
    }
    assert_eq!(got.len(), row.len());
    let error = |(g, r): (&f64, &f64)| (g - r).abs() / r.abs().max(1.);
    let worst = got.iter().zip(row).map(error).fold(0., f64::max);
    assert!(
        worst <= TOL,
        "system {id}, restart {resume}, step {step}: {worst:e}"
    );
    (got.len() - 3, worst)
}

#[test]
fn bodies_of_every_class_move_and_restart_as_in_chrono() {
    let rows: Vec<Vec<f64>> = include_str!("body-easy-archive.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 56);
    let (mut samples, mut worst) = (0, 0_f64);
    let mut add = |(n, error): (usize, f64)| {
        samples += n;
        worst = worst.max(error);
    };
    for id in 0..3 {
        let archive = SystemArchive::parse(INITIAL[id]).unwrap();
        assert!(archive.body_classes().eq(CLASSES[id].iter().copied()));
        // The archive written again, before any step.
        let written = SystemArchive::parse(&archive.to_json().unwrap()).unwrap();
        assert!(written.body_classes().eq(CLASSES[id].iter().copied()));
        let mut sim = written.simulation().unwrap();
        for step in 1..=16 {
            add(advance(&mut sim, &rows, id, false, step));
            if step != 8 {
                continue;
            }
            let saved = sim.checkpoint_json().unwrap();
            if let Some(dir) = std::env::var_os("BODY_EASY_ARCHIVE_OUT") {
                let name = format!("body-easy-archive-resume-{id}.json");
                std::fs::write(std::path::PathBuf::from(dir).join(name), &saved).unwrap();
            }
            for text in [RESUME[id], &saved] {
                let restart = SystemArchive::from_checkpoint(text).unwrap();
                assert!(restart.body_classes().eq(CLASSES[id].iter().copied()));
                let mut restored = restart.simulation().unwrap();
                for step in 9..=16 {
                    // The compiled reader fails on a hull, so those rows are of the system that went on.
                    add(advance(&mut restored, &rows, id, id == 0, step));
                }
            }
        }
    }
    println!("{samples} samples, largest error {worst:e}");
}

#[test]
fn the_registry_lists_the_classes() {
    for (text, classes) in INITIAL.iter().zip(CLASSES) {
        let uses = inspect_archive(text).unwrap();
        for class in classes {
            let count = classes.iter().filter(|c| c == &class).count();
            let entry = uses.iter().find(|u| u.class.name == *class).unwrap();
            assert_eq!((entry.definitions, entry.references), (count, 0));
        }
    }
}

#[test]
fn nsc_bounce_speed_survives_versioned_archives() {
    let legacy = INITIAL[0].split_whitespace().collect::<String>();
    let tag = r#""_version_ChSystemNSC":0"#;
    let speed = r#""min_bounce_speed":0.375"#;
    let input = legacy.replacen(tag, &format!(r#""_version_ChSystemNSC":1,{speed}"#), 1);
    let system = SystemArchive::parse(&input).unwrap();
    assert!(system.to_json().unwrap().contains(speed));
    let mut sim = system.simulation().unwrap();
    sim.step(DT).unwrap();
    let saved = sim.checkpoint_json().unwrap();
    assert!(saved.contains(speed));
    assert!(SystemArchive::from_checkpoint(&saved).is_some());
    for bad in [
        input.replace("ChSystemNSC\":1", "ChSystemNSC\":2"),
        input.replace("ChSystemNSC\":1", "ChSystemNSC\":0"),
        input.replace(speed, r#""min_bounce_speed":-1"#),
    ] {
        assert!(SystemArchive::parse(&bad).is_none());
    }
}

#[test]
fn damaged_records_are_refused() {
    let refused = |id: usize, from: &str, to: &str| {
        let text = INITIAL[id].split_whitespace().collect::<String>();
        assert!(SystemArchive::parse(&text).is_some());
        let bad = text.replacen(from, to, 1);
        assert_ne!(bad, text, "{from}");
        assert!(SystemArchive::parse(&bad).is_none(), "{from}");
    };
    // The version of a class is in its first record, and only there.
    refused(0, r#""_version_ChBodyEasySphere":0,"#, "");
    refused(
        0,
        r#""_version_ChBodyEasySphere":0"#,
        r#""_version_ChBodyEasySphere":1"#,
    );
    refused(0, r#""_version_ChBodyAuxRef":0,"#, "");
    refused(
        0,
        r#""_version_ChSystemNSC":0"#,
        r#""_version_ChSystemNSC":1"#,
    );
    refused(1, r#""_version_ChTriangleMeshConnected":0,"#, "");
    refused(
        0,
        r#""_type":"ChBodyEasySphere""#,
        r#""_type":"ChBodyEasyBox""#,
    );
    refused(
        0,
        r#""_type":"ChBodyEasySphere""#,
        r#""_type":"ChBodyEasyCone""#,
    );
    // A sphere has no mesh, and a hull has one with faces between its vertices.
    refused(
        0,
        r#""_version_ChBodyEasySphere":0,"#,
        r#""_version_ChBodyEasySphere":0,"m_mesh":{"_reference_ID":0},"#,
    );
    refused(1, r#""m_mesh":"#, r#""mesh":"#);
    let sphere = INITIAL[1].replace("ChBodyEasyConvexHull\"", "ChBodyEasySphere\"");
    assert_ne!(sphere, INITIAL[1]);
    assert!(
        SystemArchive::parse(&sphere).is_none(),
        "a sphere with a mesh"
    );
    refused(
        1,
        r#""m_face_v_indices":[{"x":"#,
        r#""m_face_v_indices":[{"x":9"#,
    );
    refused(1, r#""m_normals":[]"#, r#""m_normals":[1]"#);
    refused(1, "TRIANGLEMESH_CONNECTED", "SPHERE");
    // At time 0 the reference frame has the centripetal acceleration of the turning body.
    refused(
        0,
        r#""x":0.05154794045462265"#,
        r#""x":0.05154894045462265"#,
    );
}

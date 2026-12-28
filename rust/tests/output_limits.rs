//! Limits of `chrono_io::output`: for each, the largest accepted write and one above
//! it, refused with `OutputError::Size` and the database unchanged.
use chrono_rs::chrono_io::output::*;
use chrono_rs::chrono_io::output_ascii::{self, OutputAscii};
use chrono_rs::chrono_io::output_hdf5::{self, OutputHdf5};
use chrono_rs::math::{Quat, Vec3};

fn channels(n: usize, name: &str) -> Vec<Channel> {
    (0..n)
        .map(|i| Channel {
            name: format!("{name}{i}"),
            units: String::new(),
            value: 0.,
        })
        .collect()
}

fn joint(violations: usize) -> Components {
    Components {
        joints: vec![JointState {
            source: None,
            id: 1,
            name: "j".into(),
            force1: Vec3::default(),
            torque1: Vec3::default(),
            force2: Vec3::default(),
            torque2: Vec3::default(),
            violations: vec![-0.; violations],
        }],
        ..Components::default()
    }
}

#[test]
fn items_per_write() {
    for mode in [OutputMode::Frames, OutputMode::Series] {
        let mut a = OutputAscii::new(mode);
        let mut h = OutputHdf5::new(mode);
        let empty = Components::default();
        // Sets count as items: one set and MAX_ITEMS - 1 channels.
        let ok = channels(MAX_ITEMS - 1, "c");
        assert_eq!(a.write(0, 0., &[&empty], &ok), Ok(()));
        assert_eq!(h.write(0, 0., &[&empty], &ok), Ok(()));
        let (a0, h0) = (a.clone(), h.clone());
        let over = channels(MAX_ITEMS, "c");
        assert_eq!(a.write(1, 0., &[&empty], &over), Err(OutputError::Size));
        assert_eq!(h.write(1, 0., &[&empty], &over), Err(OutputError::Size));
        let sets = vec![&empty; MAX_ITEMS + 1];
        assert_eq!(a.write(1, 0., &sets, &[]), Err(OutputError::Size));
        assert_eq!((&a, &h), (&a0, &h0));
    }
}

#[test]
fn violations_per_write() {
    let mut a = OutputAscii::new(OutputMode::Frames);
    assert_eq!(a.write(0, 0., &[&joint(MAX_VIOLATIONS)], &[]), Ok(()));
    let before = a.clone();
    assert_eq!(
        a.write(1, 0., &[&joint(MAX_VIOLATIONS + 1)], &[]),
        Err(OutputError::Size)
    );
    assert_eq!(a, before);
    assert_eq!(a.finish().matches("-0 ").count(), MAX_VIOLATIONS);
}

#[test]
fn series_values() {
    // 1023 channels and the time: 1024 numbers per record.
    let c = channels(1023, "c");
    let records = MAX_SERIES_VALUES / 1024;
    let mut a = OutputAscii::new(OutputMode::Series);
    let mut h = OutputHdf5::new(OutputMode::Series);
    for i in 0..records {
        assert_eq!(a.write(0, i as f64, &[], &c), Ok(()));
        assert_eq!(h.write(0, i as f64, &[], &c), Ok(()));
    }
    let (a0, h0) = (a.clone(), h.clone());
    assert_eq!(a.write(0, 0., &[], &c), Err(OutputError::Size));
    assert_eq!(h.write(0, 0., &[], &c), Err(OutputError::Size));
    assert_eq!((&a, &h), (&a0, &h0));
    let text = a.finish();
    assert!(text.contains(&format!("Num time frames {records}\n")));
    let file = h.finish().unwrap();
    assert!(file.len() < 3 * MAX_SERIES_VALUES * 8, "{}", file.len());
    // A first record above the limit leaves no buffers.
    let mut fresh = OutputAscii::new(OutputMode::Series);
    let body = BodyState {
        id: 0,
        name: "b".into(),
        com: FrameState {
            pos: Vec3::default(),
            rot: Quat::new(1., 0., 0., 0.),
            lin_vel: Vec3::default(),
            ang_vel: Vec3::default(),
            lin_acc: Vec3::default(),
            ang_acc: Vec3::default(),
        },
        reference: FrameState {
            pos: Vec3::default(),
            rot: Quat::new(1., 0., 0., 0.),
            lin_vel: Vec3::default(),
            ang_vel: Vec3::default(),
            lin_acc: Vec3::default(),
            ang_acc: Vec3::default(),
        },
    };
    let big = Components {
        bodies: vec![body; MAX_ITEMS - 1],
        ..Components::default()
    };
    // 1 + 12 * 4095 numbers per record: 21 records fit.
    for _ in 0..MAX_SERIES_VALUES / (1 + 12 * (MAX_ITEMS - 1)) {
        assert_eq!(fresh.write(0, 0., &[&big], &[]), Ok(()));
    }
    assert_eq!(fresh.write(0, 0., &[&big], &[]), Err(OutputError::Size));
}

#[test]
fn ascii_frames_text() {
    // One frame of exactly MAX_BYTES: head, then "Channel <name> []: 0\n".
    let head = "=====================================\nTime: 0\n".len();
    let line = "Channel  []: 0\n".len();
    let name = "n".repeat(output_ascii::MAX_BYTES - head - line);
    let at = [Channel {
        name,
        units: String::new(),
        value: 0.,
    }];
    let mut a = OutputAscii::new(OutputMode::Frames);
    assert_eq!(a.write(0, 0., &[], &at), Ok(()));
    assert_eq!(a.finish().len(), output_ascii::MAX_BYTES);
    let before = a.clone();
    assert_eq!(a.write(1, 0., &[], &[]), Err(OutputError::Size));
    assert_eq!(a, before);
    let mut over = at.clone();
    over[0].name.push('n');
    let mut fresh = OutputAscii::new(OutputMode::Frames);
    assert_eq!(fresh.write(0, 0., &[], &over), Err(OutputError::Size));
    assert_eq!(fresh.finish(), "");
}

fn mesh_nodes(meshes: usize) -> Components {
    Components {
        mesh_nodes: (0..meshes)
            .map(|m| MeshNodes {
                mesh_id: None,
                mesh: format!("m{m}"),
                nodes: vec![NodeState {
                    id: 0,
                    pos: Vec3::default(),
                    lin_vel: Vec3::default(),
                    rot: None,
                    slope: None,
                }],
            })
            .collect(),
        ..Components::default()
    }
}

#[test]
fn hdf5_frames_file() {
    // The count is an upper bound of the file for many small objects: channels
    // (data set and attribute) and FEA meshes (a 17-member record type each).
    // Empty frames and frames of one record and one channel: group overhead.
    let shaft = Components {
        shafts: vec![ShaftState {
            id: 1,
            name: "s".into(),
            pos: 0.,
            vel: 0.,
            acc: 0.,
            load: 0.,
        }],
        ..Components::default()
    };
    let shapes: [(Components, Vec<Channel>); 4] = [
        // 4095 channels and 2047 meshes, so that several frames fit: the count is
        // about twice the bytes of a channel and 3.5 times those of a mesh data set.
        (Components::default(), channels(4095, "channel_")),
        (mesh_nodes(2047), Vec::new()),
        (Components::default(), Vec::new()),
        (shaft, channels(1, "c")),
    ];
    for (set, c) in shapes {
        let mut h = OutputHdf5::new(OutputMode::Frames);
        let mut frame = 0;
        while h.write(frame, 0., &[&set], &c).is_ok() {
            frame += 1;
        }
        assert!(frame > 0);
        let before = h.clone();
        assert_eq!(h.write(frame, 0., &[&set], &c), Err(OutputError::Size));
        assert_eq!(h, before);
        let file = h.finish().unwrap();
        assert!(file.len() <= output_hdf5::MAX_BYTES, "{}", file.len());
        // Every frame counts at least the objects written.
        assert!(
            file.len() > output_hdf5::MAX_BYTES / 4,
            "{} bytes in {frame} frames",
            file.len()
        );
    }
}

#[test]
fn large_mesh_in_one_write() {
    // A mesh of 16000 nodes (a 126 x 126 grid) is written in each format and mode;
    // MAX_ITEMS bounds the text of one write near 12 MiB (bodies of 13-byte numbers).
    let mesh = Components {
        mesh_nodes: vec![MeshNodes {
            mesh_id: None,
            mesh: "grid".into(),
            nodes: (0..16_000)
                .map(|i| NodeState {
                    id: i,
                    pos: Vec3::new(-1.2345678901234567e-300, 1., 2.),
                    lin_vel: Vec3::default(),
                    rot: None,
                    slope: None,
                })
                .collect(),
        }],
        ..Components::default()
    };
    assert_eq!(MAX_ITEMS, 16_384);
    for mode in [OutputMode::Frames, OutputMode::Series] {
        let mut a = OutputAscii::new(mode);
        let mut h = OutputHdf5::new(mode);
        for frame in 0..2 {
            assert_eq!(a.write(frame, 0., &[&mesh], &[]), Ok(()));
            assert_eq!(h.write(frame, 0., &[&mesh], &[]), Ok(()));
        }
        let text = a.finish();
        match mode {
            OutputMode::Frames => assert_eq!(text.matches("'grid'").count(), 32_000),
            OutputMode::Series => assert!(text.contains("Num FEA nodes:  16000\n")),
        }
        assert!(h.finish().is_ok());
    }
}

#[test]
fn series_values_of_each_kind() {
    // 100 items of one kind fill the SERIES buffers after MAX_SERIES_VALUES / (1 + c *
    // 100) records, c being the numbers a record keeps for one item: 2 per shaft
    // (angle, speed), 12 per joint (two forces, two torques), 9 per TSDA, 3 per RSDA and
    // 6, 9, 12 or 15 per FEA node. Couples, bushings and motors keep none.
    let zero = Vec3::default();
    let node = |rot: bool, slope: bool| NodeState {
        id: 0,
        pos: zero,
        lin_vel: zero,
        rot: rot.then(|| (Quat::new(1., 0., 0., 0.), zero)),
        slope: slope.then_some(zero),
    };
    let nodes = |rot, slope| Components {
        mesh_nodes: vec![MeshNodes {
            mesh_id: None,
            mesh: "m".into(),
            nodes: vec![node(rot, slope); 100],
        }],
        ..Components::default()
    };
    let motor = MotorState {
        id: 0,
        name: "m".into(),
        pos: 0.,
        vel: 0.,
        load: 0.,
    };
    let kinds: [(Components, usize); 9] = [
        (
            Components {
                shafts: vec![
                    ShaftState {
                        id: 0,
                        name: "s".into(),
                        pos: 0.,
                        vel: 0.,
                        acc: 0.,
                        load: 0.,
                    };
                    100
                ],
                ..Components::default()
            },
            2,
        ),
        (
            Components {
                joints: vec![joint(0).joints[0].clone(); 100],
                ..Components::default()
            },
            12,
        ),
        (
            Components {
                tsdas: vec![
                    TsdaState {
                        id: 0,
                        name: "t".into(),
                        point1: zero,
                        point2: zero,
                        length: 0.,
                        velocity: 0.,
                        force: 0.,
                    };
                    100
                ],
                ..Components::default()
            },
            9,
        ),
        (
            Components {
                rsdas: vec![
                    RsdaState {
                        id: 0,
                        name: "r".into(),
                        angle: 0.,
                        velocity: 0.,
                        torque: 0.,
                    };
                    100
                ],
                ..Components::default()
            },
            3,
        ),
        (nodes(false, false), 6),
        (nodes(false, true), 9),
        (nodes(true, false), 12),
        (nodes(true, true), 15),
        (
            Components {
                lin_motors: vec![motor.clone(); 100],
                rot_motors: vec![motor; 100],
                ..Components::default()
            },
            0,
        ),
    ];
    for (set, c) in kinds {
        let records = MAX_SERIES_VALUES / (1 + c * 100);
        let mut a = OutputAscii::new(OutputMode::Series);
        let mut n = 0;
        while n <= records && a.write(0, 0., &[&set], &[]).is_ok() {
            n += 1;
        }
        assert_eq!(n, records, "{c} numbers per item");
    }
}

#[test]
fn hdf5_count_covers_the_file() {
    // One frame with one channel whose count is exactly MAX_BYTES: two groups, three
    // objects (the group attribute, the data set and its units) and the channel bytes,
    // on top of the empty file. The file must not pass MAX_BYTES.
    let empty = OutputHdf5::new(OutputMode::Frames).finish().unwrap().len();
    let fixed = 2 * output_hdf5::GROUP_BYTES + 3 * output_hdf5::OBJECT_BYTES + 1 + 8;
    let c = [Channel {
        name: "c".into(),
        units: "u".repeat(output_hdf5::MAX_BYTES - empty - fixed),
        value: 0.,
    }];
    let mut h = OutputHdf5::new(OutputMode::Frames);
    assert_eq!(h.write(0, 0., &[], &c), Ok(()));
    let file = h.finish().unwrap();
    assert!(file.len() <= output_hdf5::MAX_BYTES, "{}", file.len());
    let mut over = c.clone();
    over[0].units.push('u');
    let mut fresh = OutputHdf5::new(OutputMode::Frames);
    assert_eq!(fresh.write(0, 0., &[], &over), Err(OutputError::Size));
}

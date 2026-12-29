//! Replay rust/tests/output-hdf5.csv, the inputs that the real ChOutputASCII and
//! ChOutputHDF5 wrote for 5 frames (src/tests/rust/output-hdf5.sh). The text must
//! equal the C++ files byte for byte. The HDF5 files written here must hold the
//! same objects, attributes and values as the C++ files, read back with the
//! library-free reader (tolerance 0, NaN equal to NaN), and equal the committed
//! Rust files that the generator checks with h5diff and h5py.
use chrono_rs::chrono_io::output::*;
use chrono_rs::chrono_io::output_ascii::OutputAscii;
use chrono_rs::chrono_io::output_database::OutputDatabase;
use chrono_rs::chrono_io::output_hdf5::OutputHdf5;
use chrono_rs::hdf5::{Datatype, File, Object, Value};
use chrono_rs::math::{Quat, Vec3};

pub struct Frame {
    pub frame: i32,
    pub time: f64,
    pub sets: [Components; 2],
    pub channels: Vec<Channel>,
}

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn q4(r: &[f64]) -> Quat {
    Quat::new(r[0], r[1], r[2], r[3])
}

fn kin(r: &[f64]) -> FrameState {
    FrameState {
        pos: v3(&r[0..]),
        rot: q4(&r[3..]),
        lin_vel: v3(&r[7..]),
        ang_vel: v3(&r[10..]),
        lin_acc: v3(&r[13..]),
        ang_acc: v3(&r[16..]),
    }
}

pub fn frames() -> Vec<Frame> {
    parse_frames(include_str!("output-hdf5.csv"))
}

fn parse_frames(csv: &str) -> Vec<Frame> {
    // ChObj names an unnamed object _obj_<identifier>, so GetMeshOutputName keeps it.
    let mut meshes = [String::from("beam"), String::from("_obj_")];
    let mut out: Vec<Frame> = Vec::new();
    for line in csv.lines() {
        let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let kind = r[1] as i32;
        if kind == 12 {
            let m = &mut meshes[r[2] as usize];
            if m == "_obj_" {
                m.push_str(&(r[3] as i32).to_string());
            }
            *m = mesh_output_name(m, r[3] as i32);
            continue;
        }
        if kind == 0 {
            out.push(Frame {
                frame: r[0] as i32,
                time: r[2],
                sets: Default::default(),
                channels: Vec::new(),
            });
            continue;
        }
        let f = out.last_mut().unwrap();
        let c = &mut f.sets[0];
        let id = r[2] as i32;
        let name = |s: &str| s.to_owned();
        match kind {
            1 => {
                let (set, index) = (r[2] as usize, r[3] as usize);
                let body = BodyState {
                    id: r[4] as i32,
                    name: name(["pendulum", "slider", "wheel"][set + index]),
                    com: kin(&r[5..]),
                    reference: kin(&r[24..]),
                };
                f.sets[set].bodies.push(body);
            }
            2 => c.shafts.push(ShaftState {
                id,
                name: name(["input", "output"][c.shafts.len()]),
                pos: r[3],
                vel: r[4],
                acc: r[5],
                load: r[6],
            }),
            3 => c.joints.push(JointState {
                source: None,
                id,
                name: name("hinge"),
                force1: v3(&r[3..]),
                torque1: v3(&r[6..]),
                force2: v3(&r[9..]),
                torque2: v3(&r[12..]),
                violations: r[16..16 + r[15] as usize].to_vec(),
            }),
            4 => c.couples.push(CoupleState {
                id,
                name: name("gear"),
                shaft1: name("input"),
                shaft2: name("output"),
                pos: r[3],
                vel: r[4],
                acc: r[5],
                reaction1: r[6],
                reaction2: r[7],
            }),
            5 => c.tsdas.push(TsdaState {
                id,
                name: name("spring"),
                point1: v3(&r[3..]),
                point2: v3(&r[6..]),
                length: r[9],
                velocity: r[10],
                force: r[11],
            }),
            6 => c.rsdas.push(RsdaState {
                id,
                name: name("torsion"),
                angle: r[3],
                velocity: r[4],
                torque: r[5],
            }),
            7 => c.bushings.push(BushingState {
                id,
                name: name("bushing"),
                force: v3(&r[3..]),
                torque: v3(&r[6..]),
            }),
            8 => c.lin_motors.push(MotorState {
                id,
                name: name("pusher"),
                pos: r[3],
                vel: r[4],
                load: r[5],
            }),
            9 => c.rot_motors.push(MotorState {
                id,
                name: name("spinner"),
                pos: r[3],
                vel: r[4],
                load: r[5],
            }),
            10 => {
                let m = r[2] as usize;
                if c.mesh_nodes.len() <= m {
                    c.mesh_nodes.push(MeshNodes {
                        mesh_id: None,
                        mesh: meshes[m].clone(),
                        nodes: Vec::new(),
                    });
                }
                c.mesh_nodes[m].nodes.push(NodeState {
                    id: r[4] as u32,
                    pos: v3(&r[5..]),
                    lin_vel: v3(&r[8..]),
                    rot: (r[11] == 1.).then(|| (q4(&r[12..]), v3(&r[16..]))),
                    slope: (r[19] == 1.).then(|| v3(&r[20..])),
                });
            }
            11 => f.channels.push(Channel {
                name: name(["energy", "stroke"][r[2] as usize]),
                units: name(["J", "m"][r[2] as usize]),
                value: r[3],
            }),
            _ => unreachable!(),
        }
    }
    assert_eq!(out.len(), 5);
    out
}

/// Every object below the root as (path, attributes, data), sorted by path.
type Entry = (String, Vec<(String, Value)>, Option<Value>);

fn objects(bytes: &[u8]) -> Vec<Entry> {
    let f = File::parse(bytes).unwrap();
    let mut out: Vec<Entry> = Vec::new();
    let mut stack = vec![String::new()];
    while let Some(path) = stack.pop() {
        match f.get(&path).unwrap() {
            Object::Group(g) => {
                for (name, _) in &g.links {
                    stack.push(format!("{path}/{name}"));
                }
                out.push((
                    path,
                    g.attributes
                        .into_iter()
                        .map(|a| (a.name, a.value))
                        .collect(),
                    None,
                ));
            }
            Object::Dataset(d) => {
                let value = f.read(&d).unwrap();
                out.push((
                    path,
                    d.attributes
                        .into_iter()
                        .map(|a| (a.name, a.value))
                        .collect(),
                    Some(value),
                ));
            }
        }
    }
    out.sort_by(|a, b| a.0.cmp(&b.0));
    // Resolve strings so that heap addresses do not take part in the comparison.
    for (_, attrs, _) in &mut out {
        for (_, v) in attrs.iter_mut() {
            if let Ok(s) = f.strings(v) {
                v.bytes = s.concat().into_bytes();
            }
        }
    }
    out
}

/// Equal types, shapes and element bits. Compound records compare member by member:
/// The legacy C++ fixture contains four uninitialized padding bytes after `int id` of each struct.
fn same_bits(a: &Value, b: &Value) -> bool {
    if let Datatype::Compound { members, .. } = &a.datatype {
        return a.datatype == b.datatype
            && members
                .iter()
                .all(|m| same_bits(&a.field(&m.name).unwrap(), &b.field(&m.name).unwrap()));
    }
    a.datatype == b.datatype && a.shape == b.shape && a.bytes == b.bytes
}

fn write_all(frames: Vec<Frame>, quirks: bool) -> (String, String, Vec<u8>, Vec<u8>) {
    let mut ascii = [
        OutputAscii::new(OutputMode::Frames),
        OutputAscii::new(OutputMode::Series),
    ];
    let mut hdf5 = [
        OutputHdf5::new(OutputMode::Frames).compiled_quirks(quirks),
        OutputHdf5::new(OutputMode::Series).compiled_quirks(quirks),
    ];
    for f in frames {
        let sets = [&f.sets[0], &f.sets[1]];
        for a in &mut ascii {
            a.write(f.frame, f.time, &sets, &f.channels).unwrap();
        }
        for h in &mut hdf5 {
            h.write(f.frame, f.time, &sets, &f.channels).unwrap();
        }
    }
    (
        ascii[0].finish(),
        ascii[1].finish(),
        hdf5[0].finish().unwrap(),
        hdf5[1].finish().unwrap(),
    )
}

// Keep byte-for-byte comparisons. If an implementation of atan2 or asin changes
// a SERIES rotation, identify that member separately from changes to HDF5 metadata.
fn check_serialization(actual: &[u8], committed: &[u8]) {
    if actual == committed {
        return;
    }
    let offset = actual
        .iter()
        .zip(committed)
        .position(|(a, b)| a != b)
        .unwrap_or(actual.len().min(committed.len()));
    let (a, b) = (objects(actual), objects(committed));
    assert_eq!(a.len(), b.len(), "byte {offset}, object count");
    for ((path, _, left), (other, _, right)) in a.iter().zip(&b) {
        assert_eq!(path, other, "byte {offset}, object path");
        if let (Some(x), Some(y)) = (left, right) {
            if !same_bits(x, y) {
                if let (Ok(xs), Ok(ys)) = (x.to_f64(), y.to_f64()) {
                    for (i, (u, v)) in xs.iter().zip(ys).enumerate() {
                        assert_eq!(
                            u.to_bits(),
                            v.to_bits(),
                            "byte {offset}, {path}[{i}] {u} vs {v}"
                        );
                    }
                }
                panic!("byte {offset}, dataset {path} differs");
            }
        }
    }
    panic!("byte {offset}, HDF5 serialization differs with matching dataset values");
}

#[test]
fn ascii_and_hdf5_output_match_cpp() {
    let (frames_txt, series_txt, frames_h5, series_h5) = write_all(frames(), true);
    assert_eq!(frames_txt, include_str!("output-hdf5.FRAMES.txt"));
    assert_eq!(series_txt, include_str!("output-hdf5.SERIES.txt"));
    for (rust, cpp, committed) in [
        (
            &frames_h5,
            &include_bytes!("output-hdf5-cpp.FRAMES.h5")[..],
            &include_bytes!("output-hdf5-rust.FRAMES.h5")[..],
        ),
        (
            &series_h5,
            &include_bytes!("output-hdf5-cpp.SERIES.h5")[..],
            &include_bytes!("output-hdf5-rust.SERIES.h5")[..],
        ),
    ] {
        check_serialization(rust, committed);
        let (a, b) = (objects(rust), objects(cpp));
        assert_eq!(a.len(), b.len());
        for ((pa, aa, da), (pb, ab, db)) in a.iter().zip(&b) {
            assert_eq!(pa, pb);
            assert_eq!(aa.len(), ab.len(), "{pa}");
            for ((na, va), (nb, vb)) in aa.iter().zip(ab) {
                assert_eq!(na, nb, "{pa}");
                assert!(same_bits(va, vb), "{pa} {na}");
            }
            match (da, db) {
                (Some(x), Some(y)) => assert!(same_bits(x, y), "{pa}"),
                (None, None) => {}
                _ => panic!("{pa}"),
            }
        }
    }
    let cpp = File::parse(include_bytes!("output-hdf5-cpp.FRAMES.h5")).unwrap();
    // The legacy C++ writer reuses the first set's one-record "Bodies" data set for the slider.
    let bodies = cpp
        .read(&cpp.dataset("Frames/Frame_000004/Bodies").unwrap())
        .unwrap();
    assert_eq!(
        bodies.field("id").unwrap().to_i64().unwrap(),
        [i64::from(frames()[4].sets[1].bodies[0].id)]
    );
}

#[test]
fn documented_frames_keep_every_component_set() {
    let (frames_txt, _, frames_h5, series_h5) = write_all(frames(), false);
    assert_eq!(frames_txt, include_str!("output-hdf5.FRAMES.txt"));
    check_serialization(&series_h5, include_bytes!("output-hdf5-rust.SERIES.h5"));
    let f = File::parse(&frames_h5).unwrap();
    let all = frames();
    for (k, frame) in all.iter().enumerate() {
        let path = format!("Frames/Frame_{k:06}");
        let g = f.group(&path).unwrap();
        assert_eq!(
            g.attribute("Timestamp").unwrap().to_f64().unwrap(),
            [frame.time]
        );
        let bodies = f
            .read(&f.dataset(&format!("{path}/Bodies")).unwrap())
            .unwrap();
        let ids: Vec<i64> = frame
            .sets
            .iter()
            .flat_map(|c| &c.bodies)
            .map(|b| i64::from(b.id))
            .collect();
        assert_eq!(bodies.field("id").unwrap().to_i64().unwrap(), ids);
        let e3: Vec<f64> = frame
            .sets
            .iter()
            .flat_map(|c| &c.bodies)
            .map(|b| b.com.rot.z)
            .collect();
        assert_eq!(bodies.field("e3").unwrap().to_f64().unwrap(), e3);
    }

    // The live probe compares a normal-mode replay with C++ using h5diff and h5py.
    // Its CSV reflects local compiler flags, which can affect simulation results.
    if let Some(dir) = std::env::var_os("CHRONO_OUTPUT_PROBE") {
        let dir = std::path::PathBuf::from(dir);
        let csv = std::fs::read_to_string(dir.join("cpp.csv")).unwrap();
        let (_, _, frames, series) = write_all(parse_frames(&csv), false);
        let native = dir.join("native");
        std::fs::create_dir_all(&native).unwrap();
        std::fs::write(native.join("output.FRAMES.h5"), frames).unwrap();
        std::fs::write(native.join("output.SERIES.h5"), series).unwrap();
    }
}

#[test]
fn series_rejects_a_changed_schema_before_appending() {
    let all = frames();
    let f = &all[0];
    let sets = [&f.sets[0], &f.sets[1]];
    for format in [OutputFormat::Ascii, OutputFormat::Hdf5] {
        let mut empty = OutputDatabase::new(format, OutputMode::Series, false).unwrap();
        empty.write(0, 0., &[], &[]).unwrap();
        let before = empty.clone();
        assert_eq!(
            empty.write(1, -1., &sets, &[]),
            Err(OutputError::Components)
        );
        assert_eq!(empty, before);
        empty.write(1, 1., &[], &[]).unwrap();

        let mut db = OutputDatabase::new(format, OutputMode::Series, false).unwrap();
        db.write(0, 0., &sets, &f.channels).unwrap();
        let mut sample = 1;
        let mut reject = |bad: &[&Components], channels: &[Channel], error| {
            let before = db.clone();
            assert_eq!(db.write(sample, -1., bad, channels), Err(error));
            assert_eq!(db, before);
            db.write(sample, f64::from(sample), &sets, &f.channels)
                .unwrap();
            sample += 1;
        };
        reject(&sets[..1], &f.channels, OutputError::Components);
        reject(
            &[sets[0], sets[1], sets[0]],
            &f.channels,
            OutputError::Components,
        );
        reject(&[sets[1], sets[0]], &f.channels, OutputError::Components);
        for change in [
            (|c: &mut Components| c.bodies[0].id += 1) as fn(&mut Components),
            |c| c.shafts.swap(0, 1),
            |c| c.joints[0].name.push('!'),
            |c| c.tsdas[0].id += 1,
            |c| c.rsdas[0].id += 1,
            |c| c.mesh_nodes[0].mesh.push('!'),
            |c| c.mesh_nodes[0].mesh_id = Some(18),
            |c| c.mesh_nodes[0].nodes[0].id += 1,
            |c| c.mesh_nodes[0].nodes[1].rot = None,
            |c| c.mesh_nodes[1].nodes[0].slope = None,
        ] {
            let mut bad = f.sets[0].clone();
            change(&mut bad);
            reject(&[&bad, sets[1]], &f.channels, OutputError::Components);
        }
        reject(&sets, &[], OutputError::Channels);
        let mut changed = f.channels.clone();
        changed[1].units.push('!');
        reject(&sets, &changed, OutputError::Channels);
        changed = f.channels.clone();
        changed[0].name.push('!');
        reject(&sets, &changed, OutputError::Channels);
        db.finish().unwrap();
    }
}

#[test]
fn invalid_writes_leave_the_database_unchanged() {
    let all = frames();
    let f = &all[1];
    let sets = [&f.sets[0], &f.sets[1]];
    let mut series = OutputAscii::new(OutputMode::Series);
    series.write(0, 0., &sets, &f.channels).unwrap();
    let before = series.clone();
    assert_eq!(
        series.write(1, 0.1, &sets, &f.channels[..1]),
        Err(OutputError::Channels)
    );
    assert_eq!(
        series.write(1, 0.1, &sets[..1], &f.channels),
        Err(OutputError::Components)
    );
    let mut bad = f.sets[1].clone();
    bad.bodies[0].reference.rot = Quat::new(2., 0., 0., 0.);
    assert_eq!(
        series.write(1, 0.1, &[&f.sets[0], &bad], &f.channels),
        Err(OutputError::Rotation)
    );
    assert_eq!(series, before);

    let mut h = OutputHdf5::new(OutputMode::Frames).compiled_quirks(true);
    h.write(3, 0., &sets, &f.channels).unwrap();
    let before = h.clone();
    assert!(h.write(3, 0.5, &sets, &[]).is_err());
    // A shorter second set would be read past its end by the legacy C++ writer.
    assert_eq!(
        h.write(4, 0., &[&f.sets[1], &f.sets[0]], &[]),
        Err(OutputError::Components)
    );
    let slash = Channel {
        name: "a/b".into(),
        units: String::new(),
        value: 0.,
    };
    assert!(h.write(5, 0., &sets, &[slash]).is_err());
    // A link name longer than the writer accepts (4096 bytes) is refused before the
    // frame group is created, for a channel and for the data set of a mesh.
    let long = Channel {
        name: "c".repeat(4097),
        units: String::new(),
        value: 0.,
    };
    assert!(h.write(6, 0., &sets, &[long]).is_err());
    let mut mesh = f
        .sets
        .iter()
        .find(|c| c.mesh_nodes.iter().any(|m| !m.nodes.is_empty()))
        .expect("a set with FEA nodes")
        .clone();
    let with_nodes = mesh.mesh_nodes.iter_mut().find(|m| !m.nodes.is_empty());
    with_nodes.expect("a mesh with nodes").mesh = "m".repeat(4090);
    assert!(h.write(7, 0., &[&mesh], &[]).is_err());
    assert_eq!(h, before);

    let mut s = OutputHdf5::new(OutputMode::Series);
    let mut twin = f.sets[1].clone();
    twin.bodies[1].name = twin.bodies[0].name.clone();
    let empty = s.clone();
    assert_eq!(s.write(0, 0., &[&twin], &[]), Err(OutputError::Components));
    assert_eq!(s, empty);
    assert_eq!(
        file_name("run", OutputMode::Series, OutputFormat::Hdf5).unwrap(),
        "run.SERIES.h5"
    );
    assert_eq!(
        file_name("run", OutputMode::Frames, OutputFormat::Ascii).unwrap(),
        "run.FRAMES.txt"
    );
    assert_eq!(
        file_name("run", OutputMode::Frames, OutputFormat::None),
        None
    );
    assert_eq!(mesh_output_name("", 20), "mesh_20");
}

#[test]
fn series_rejects_duplicate_paths_before_buffering() {
    let all = frames();
    let set = &all[0].sets[0];
    let mut db = OutputHdf5::new(OutputMode::Series);
    let before = db.clone();
    let mut bad = set.clone();
    bad.mesh_nodes.push(set.mesh_nodes[0].clone());
    assert_eq!(db.write(0, 0., &[&bad], &[]), Err(OutputError::Components));
    let mut replaced = set.clone();
    replaced.mesh_nodes[0].mesh_id = Some(7);
    replaced.mesh_nodes[0].nodes[0].id += 100;
    let mut other = set.mesh_nodes[0].clone();
    other.mesh_id = Some(8);
    replaced.mesh_nodes.push(other);
    assert_eq!(
        db.write(0, 0., &[&replaced], &[]),
        Err(OutputError::Components)
    );
    let mut ascii = OutputAscii::new(OutputMode::Frames);
    ascii.write(0, 0., &[&replaced], &[]).unwrap();
    let mut bad = set.clone();
    bad.bodies.push(set.bodies[0].clone());
    assert_eq!(db.write(0, 0., &[&bad], &[]), Err(OutputError::Components));
    let channel = &all[0].channels[0];
    assert_eq!(
        db.write(0, 0., &[set], &[channel.clone(), channel.clone()]),
        Err(OutputError::Channels)
    );
    assert_eq!(db, before);
    db.write(0, 0., &[set], &all[0].channels).unwrap();
    db.finish().unwrap();
}

#[test]
fn selected_markers_preserve_absolute_state_and_component_order() {
    let rows: Vec<Vec<f64>> = include_str!("output-markers.csv")
        .lines()
        .map(|line| line.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 3);
    assert!(rows.iter().all(|r| r.len() == 11));
    let selected = |r: &[f64], name: &str| Components {
        markers: vec![MarkerState {
            id: r[1] as i32,
            name: name.into(),
            pos: v3(&r[2..]),
            vel: v3(&r[5..]),
            acc: v3(&r[8..]),
        }],
        ..Default::default()
    };
    let empty = Components::default();
    let first = selected(&rows[0], "front");
    let second = selected(&rows[1], "rear");
    let over = Components {
        markers: vec![first.markers[0].clone(); MAX_ITEMS],
        ..Default::default()
    };
    for format in [OutputFormat::Ascii, OutputFormat::Hdf5] {
        let mut db = OutputDatabase::new(format, OutputMode::Frames, false).unwrap();
        db.write(0, 0., &[&empty], &[]).unwrap();
        assert_eq!(db.write(1, 0.125, &[&over], &[]), Err(OutputError::Size));
        db.write(1, 0.125, &[&first], &[]).unwrap();
        db.write(2, 0.25, &[&second, &empty, &first], &[]).unwrap();
        let bytes = db.finish().unwrap();
        if format == OutputFormat::Ascii {
            assert_eq!(
                bytes,
                include_bytes!("output-markers.FRAMES.txt").as_slice()
            );
            continue;
        }
        let f = File::parse(&bytes).unwrap();
        assert!(f.dataset("Frames/Frame_000000/Markers").is_err());
        for frame in [1, 2] {
            let path = format!("Frames/Frame_{frame:06}/Markers");
            let values = f.read(&f.dataset(&path).unwrap()).unwrap();
            assert_eq!(values.shape, [frame]);
            let Datatype::Compound { size, members } = &values.datatype else {
                panic!("expected marker records");
            };
            assert_eq!(*size, 80);
            let names = ["id", "x", "y", "z", "xd", "yd", "zd", "xdd", "ydd", "zdd"];
            assert_eq!(members.len(), names.len());
            for (i, member) in members.iter().enumerate() {
                assert_eq!(member.name, names[i]);
                assert_eq!(member.offset, 8 * i);
                let ty = if i == 0 {
                    Datatype::Integer {
                        size: 4,
                        signed: true,
                        big_endian: false,
                    }
                } else {
                    Datatype::Float {
                        size: 8,
                        big_endian: false,
                    }
                };
                assert_eq!(member.datatype, ty);
            }
            for (record, r) in values
                .bytes
                .as_chunks::<80>()
                .0
                .iter()
                .zip(rows.iter().filter(|r| r[0] == frame as f64))
            {
                assert_eq!(&record[..4], &(r[1] as i32).to_le_bytes());
                assert_eq!(&record[4..8], &[0; 4]);
                for (field, value) in record[8..].as_chunks::<8>().0.iter().zip(&r[2..]) {
                    assert_eq!(field, &value.to_le_bytes());
                }
            }
        }
        check_serialization(&bytes, include_bytes!("output-markers.FRAMES.h5"));
    }
}

//! Replay rust/tests/exchange-output-program.csv, the 17-digit state that the real
//! ChOutputASCII wrote in three frames (src/tests/rust/exchange-output.sh), through
//! `chrono_io::output_ascii::OutputAscii`. The FRAMES and SERIES text must equal the
//! C++ files byte for byte (tolerance 0).
//!
//! Program rows: `assembly` starts a component set of the current frame; `body,id,name,`
//! then 19 COM and 19 REF values (position, rotation WXYZ, velocity, angular velocity,
//! acceleration, angular acceleration); `shaft,id,name,pos,vel,acc,load`;
//! `joint,id,name,` force 1, torque 1, force 2, torque 2, then the violations;
//! `couple,id,name,shaft1,shaft2,pos,vel,acc,r1,r2`; `bushing,id,name,` force, torque;
//! `tsda,id,name,` point 1, point 2, length, velocity, force;
//! `rsda,id,name,angle,velocity,torque`; `lin_motor|rot_motor,id,name,pos,vel,force`;
//! `mesh,id,name`; `node,id,kind,values` with kind `unsupported` (a node type that
//! `ChOutput::GetMeshNodeState` does not support: C++ skips it, so the replay leaves it
//! out), `xyz` (6 values), `xyzd` (9) or `xyzrot` (13, rotation WXYZ after the
//! velocity); `channel,name,units,value`; `write,frame,time`.
use chrono_rs::chrono_io::output::*;
use chrono_rs::chrono_io::output_ascii::{OutputAscii, MAX_BYTES};
use chrono_rs::math::{Quat, Vec3};

const PROGRAM: &str = include_str!("exchange-output-program.csv");
const FRAMES: &str = include_str!("exchange-output-frames.txt");
const SERIES: &str = include_str!("exchange-output-series.txt");

fn v3(a: &[f64]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn q4(a: &[f64]) -> Quat {
    Quat::new(a[0], a[1], a[2], a[3])
}

fn kin(a: &[f64]) -> FrameState {
    FrameState {
        pos: v3(a),
        rot: q4(&a[3..]),
        lin_vel: v3(&a[7..]),
        ang_vel: v3(&a[10..]),
        lin_acc: v3(&a[13..]),
        ang_acc: v3(&a[16..]),
    }
}

/// One `write` row: frame number, time, component sets and channels.
type Write = (i32, f64, Vec<Components>, Vec<Channel>);

fn parse(program: &str) -> Vec<Write> {
    let mut out = Vec::new();
    let (mut sets, mut channels): (Vec<Components>, Vec<Channel>) = (vec![], vec![]);
    for line in program.lines() {
        let f: Vec<&str> = line.split(',').collect();
        let num = |i: usize| -> Vec<f64> { f[i..].iter().map(|x| x.parse().unwrap()).collect() };
        let (id, name) = (|| f[1].parse::<i32>().unwrap(), || f[2].to_owned());
        match f[0] {
            "assembly" => sets.push(Components::default()),
            "channel" => channels.push(Channel {
                name: f[1].into(),
                units: f[2].into(),
                value: f[3].parse().unwrap(),
            }),
            "write" => out.push((
                f[1].parse().unwrap(),
                f[2].parse().unwrap(),
                std::mem::take(&mut sets),
                std::mem::take(&mut channels),
            )),
            kind => {
                let c = sets.last_mut().unwrap();
                match kind {
                    "body" => {
                        let a = num(3);
                        assert_eq!(a.len(), 38);
                        c.bodies.push(BodyState {
                            id: id(),
                            name: name(),
                            com: kin(&a),
                            reference: kin(&a[19..]),
                        });
                    }
                    "shaft" => {
                        let a = num(3);
                        assert_eq!(a.len(), 4);
                        c.shafts.push(ShaftState {
                            id: id(),
                            name: name(),
                            pos: a[0],
                            vel: a[1],
                            acc: a[2],
                            load: a[3],
                        });
                    }
                    "joint" => {
                        let a = num(3);
                        c.joints.push(JointState {
                            source: None,
                            id: id(),
                            name: name(),
                            force1: v3(&a),
                            torque1: v3(&a[3..]),
                            force2: v3(&a[6..]),
                            torque2: v3(&a[9..]),
                            violations: a[12..].to_vec(),
                        });
                    }
                    "couple" => {
                        let a = num(5);
                        assert_eq!(a.len(), 5);
                        c.couples.push(CoupleState {
                            id: id(),
                            name: name(),
                            shaft1: f[3].into(),
                            shaft2: f[4].into(),
                            pos: a[0],
                            vel: a[1],
                            acc: a[2],
                            reaction1: a[3],
                            reaction2: a[4],
                        });
                    }
                    "bushing" => {
                        let a = num(3);
                        assert_eq!(a.len(), 6);
                        c.bushings.push(BushingState {
                            id: id(),
                            name: name(),
                            force: v3(&a),
                            torque: v3(&a[3..]),
                        });
                    }
                    "tsda" => {
                        let a = num(3);
                        assert_eq!(a.len(), 9);
                        c.tsdas.push(TsdaState {
                            id: id(),
                            name: name(),
                            point1: v3(&a),
                            point2: v3(&a[3..]),
                            length: a[6],
                            velocity: a[7],
                            force: a[8],
                        });
                    }
                    "rsda" => {
                        let a = num(3);
                        assert_eq!(a.len(), 3);
                        c.rsdas.push(RsdaState {
                            id: id(),
                            name: name(),
                            angle: a[0],
                            velocity: a[1],
                            torque: a[2],
                        });
                    }
                    "lin_motor" | "rot_motor" => {
                        let a = num(3);
                        assert_eq!(a.len(), 3);
                        let m = MotorState {
                            id: id(),
                            name: name(),
                            pos: a[0],
                            vel: a[1],
                            load: a[2],
                        };
                        if kind == "lin_motor" {
                            c.lin_motors.push(m);
                        } else {
                            c.rot_motors.push(m);
                        }
                    }
                    "mesh" => c.mesh_nodes.push(MeshNodes {
                        mesh_id: None,
                        mesh: mesh_output_name(&name(), id()),
                        nodes: Vec::new(),
                    }),
                    "node" => {
                        let a = num(3);
                        let (rot, slope) = match (f[2], a.len()) {
                            ("unsupported", 0) => continue,
                            ("xyz", 6) => (None, None),
                            ("xyzd", 9) => (None, Some(v3(&a[6..]))),
                            ("xyzrot", 13) => (Some((q4(&a[6..]), v3(&a[10..]))), None),
                            other => panic!("node {other:?}"),
                        };
                        c.mesh_nodes.last_mut().unwrap().nodes.push(NodeState {
                            id: f[1].parse().unwrap(),
                            pos: v3(&a),
                            lin_vel: v3(&a[3..]),
                            rot,
                            slope,
                        });
                    }
                    other => panic!("row {other}"),
                }
            }
        }
    }
    out
}

fn run(mode: OutputMode, writes: &[Write]) -> Result<String, OutputError> {
    let mut out = OutputAscii::new(mode);
    for (frame, time, sets, channels) in writes {
        let refs: Vec<&Components> = sets.iter().collect();
        out.write(*frame, *time, &refs, channels)?;
    }
    Ok(out.finish())
}

#[test]
fn program_covers_every_kind() {
    let writes = parse(PROGRAM);
    assert_eq!(writes.len(), 3);
    assert_eq!(PROGRAM.lines().count(), 75);
    // Every kind of item, the unnamed mesh, the unsupported node and `-0`.
    for row in [
        "\nnode,7,unsupported\n",
        "\nmesh,19,\n",
        ",-0,",
        "\nchannel,",
    ] {
        assert!(PROGRAM.contains(row), "{row}");
    }
    let c = &writes[0].2;
    assert_eq!(c.len(), 2);
    assert_eq!(c.iter().map(|c| c.mesh_nodes.len()).sum::<usize>(), 2);
}

#[test]
fn frames_text_equals_cpp() {
    let text = run(OutputMode::Frames, &parse(PROGRAM)).unwrap();
    assert_eq!(text, FRAMES);
    for item in [
        "Body ",
        "Shaft ",
        "Joint ",
        "Couple ",
        "Body-body load ",
        "TSDA ",
        "RSDA ",
        "Lin motor ",
        "Rot motor ",
        "FEA node ",
        "Channel ",
        "'mesh_19'",
        "  SLOPE:",
        "  ROT/ANG VEL:",
        " -0 ",
    ] {
        assert!(text.contains(item), "{item}");
    }
}

#[test]
fn series_text_equals_cpp() {
    let text = run(OutputMode::Series, &parse(PROGRAM)).unwrap();
    assert_eq!(text, SERIES);
    assert!(text.contains("\nJointhinge\n") && text.contains("Num FEA nodes:  4\n"));
}

#[test]
fn changed_series_counts_are_rejected_without_change() {
    // A frame with one more body than the first is written in FRAMES mode only.
    let mut writes = parse(PROGRAM);
    let extra = writes[0].2[0].bodies[0].clone();
    writes[1].2[0].bodies.push(extra);
    assert!(run(OutputMode::Frames, &writes).is_ok());
    assert_eq!(
        run(OutputMode::Series, &writes),
        Err(OutputError::Components)
    );
    // The refused write leaves the buffers as they were.
    let mut out = OutputAscii::new(OutputMode::Series);
    let first: Vec<&Components> = writes[0].2.iter().collect();
    out.write(0, 0., &first, &writes[0].3).unwrap();
    let before = out.clone();
    let grown: Vec<&Components> = writes[1].2.iter().collect();
    assert_eq!(
        out.write(1, 1., &grown, &writes[1].3),
        Err(OutputError::Components)
    );
    assert_eq!(out, before);
    assert_eq!(out.write(1, 1., &first, &[]), Err(OutputError::Channels));
    assert_eq!(out, before);
}

#[test]
fn empty_writers() {
    assert_eq!(OutputAscii::new(OutputMode::Frames).finish(), "");
    assert_eq!(
        OutputAscii::new(OutputMode::Series).finish(),
        "Num time frames 0\nNum bodies:     0\nNum shafts:     0\nNum joints:     0\nNum TSDAs:      0\nNum RSDAs:      0\nNum FEA nodes:  0\nNum channels:   0\nTime \n"
    );
    assert!(MAX_BYTES > FRAMES.len());
}

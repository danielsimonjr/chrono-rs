//! Replays sph-output.csv, the text and the numbers of the real ChFsiDataTypesSPH.h, ChFsiPrintUtilsSPH.h,
//! ChFsiDefinitionsSPH.h, SphUtilsPrint.cu and the marker getters of SphDataManager.cu
//! (src/tests/rust/sph-output.sh).
//!
//! Tolerance, declared before the comparison: texts, enumerators and numbers are equal bit for bit (the getters
//! only copy or do one multiplication).
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    mbs_yaml::sph::{BcType, IntegrationScheme},
    sph::{
        boundary::Problem,
        output::{
            accelerations, body_row, find_in_box, forces, marker_file, marker_files, node_row,
            particle_file_csv, Counts, Markers, BODY_HEADER, MAX_MARKERS, NODE_HEADER,
        },
        run::{Arrays, BodyState},
        types::{
            boundary_conditions, periodic_side, print_struct, stream_fields, MarkerGroup,
            OutputLevel, Real, Real2, Rheology, SolverType, Uint, BC_ALL_PERIODIC, BC_NONE,
            REAL_MAX,
        },
    },
};

fn rows() -> Vec<(i32, Vec<f64>)> {
    include_str!("sph-output.csv")
        .lines()
        .map(|l| {
            let mut v: Vec<f64> = l
                .split(',')
                .filter(|x| !x.is_empty())
                .map(|x| x.parse().unwrap())
                .collect();
            (v.remove(0) as i32, v)
        })
        .collect()
}

fn text(v: &[f64]) -> String {
    String::from_utf8(v.iter().map(|&b| b as u8).collect()).unwrap()
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

#[derive(Default)]
struct Data {
    state: Arrays,
    acceleration: Vec<Vec3>,
    strain: Vec<[f64; 4]>,
    h: f64,
}

fn data(rows: &[(i32, Vec<f64>)]) -> Data {
    let mut d = Data::default();
    for (_, v) in rows.iter().filter(|r| r.0 == 6) {
        d.h = v[3];
        d.state.position.push(vec3(v));
        d.state.velocity.push(vec3(&v[4..]));
        d.acceleration.push(vec3(&v[7..]));
        d.state.rho_pres_mu.push(v[11..15].try_into().unwrap());
        d.state.tau_diag.push(vec3(&v[15..]));
        d.state.tau_off.push(vec3(&v[18..]));
        d.state.pc_ev_sv.push(vec3(&v[21..]));
        d.strain.push(v[24..28].try_into().unwrap());
    }
    assert_eq!(d.state.position.len(), 14);
    d
}

#[test]
fn definitions_match_the_headers() {
    let bc = |b: &[BcType; 3]| b.map(|x| f64::from(x as i32));
    let mut seen = [0; 3];
    for (tag, v) in rows() {
        // An empty file is a row without values.
        match (tag, v.first().map_or(0, |&x| x as i32)) {
            (1, group) => {
                let mine: Vec<f64> = match group {
                    0 => Rheology::ALL.map(|x| f64::from(x as i32)).to_vec(),
                    1 => SolverType::ALL.map(|x| f64::from(x as i32)).to_vec(),
                    2 => [
                        periodic_side::NONE,
                        periodic_side::X,
                        periodic_side::Y,
                        periodic_side::Z,
                        periodic_side::ALL,
                    ]
                    .map(f64::from)
                    .to_vec(),
                    3 => OutputLevel::ALL.map(|x| f64::from(x as i32)).to_vec(),
                    4 => MarkerGroup::ALL.map(|x| f64::from(x as i32)).to_vec(),
                    5 => [BcType::None, BcType::Periodic, BcType::InletOutlet]
                        .map(|x| f64::from(x as i32))
                        .to_vec(),
                    _ => vec![size_of::<Real>() as f64, REAL_MAX, f64::from(Uint::MAX)],
                };
                assert_eq!(mine, v[1..], "group {group}");
                seen[0] += 1;
            }
            (2, sides) => {
                let got = boundary_conditions(sides as u32).unwrap();
                assert_eq!(bc(&got)[..], v[1..], "sides {sides}");
                seen[1] += 1;
                if sides == 0 {
                    assert_eq!(got, BC_NONE);
                }
                if sides as u32 == periodic_side::ALL {
                    assert_eq!(got, BC_ALL_PERIODIC);
                    seen[2] += 1;
                }
            }
            _ => {}
        }
    }
    assert_eq!(seen, [7, 5, 1]);
    assert_eq!(boundary_conditions(3).unwrap()[2], BcType::None);
    for bad in [8, 0xfffe, u32::MAX] {
        assert_eq!(boundary_conditions(bad), None);
    }
    let names = |v: &[&str]| v.join(" ");
    assert_eq!(
        names(&SolverType::ALL.map(SolverType::name)),
        "JACOBI BICGSTAB GMRES CR CG SAP"
    );
    assert_eq!(
        names(&OutputLevel::ALL.map(OutputLevel::name)),
        "STATE STATE_PRESSURE CFD_FULL CRM_FULL"
    );
    assert_eq!(
        names(&MarkerGroup::ALL.map(MarkerGroup::name)),
        "FLUID SOLID ALL"
    );
    assert_eq!(
        names(&Rheology::ALL.map(Rheology::name)),
        "INERTIA_RHEOLOGY NONLOCAL_FLUIDITY"
    );
}

#[test]
fn vector_texts_match_the_stream_operators() {
    let (mut fields, mut kind) = (Vec::new(), 0.);
    let (mut streams, mut prints) = (0, 0);
    for (tag, v) in rows() {
        match tag {
            3 => (kind, fields) = (v[0], v[1..].to_vec()),
            4 => {
                assert_eq!(stream_fields(&fields).unwrap(), text(&v));
                if let [x, y] = fields[..] {
                    let pair: [Real; 2] = Real2 { x, y }.into();
                    assert_eq!(stream_fields(&pair).unwrap(), text(&v));
                }
                streams += 1;
            }
            5 => {
                let got = if kind == 0. {
                    print_struct(&fields)
                } else {
                    print_struct(&fields.iter().map(|&x| x as i32).collect::<Vec<_>>())
                };
                assert_eq!(got.unwrap(), text(&v));
                prints += 1;
            }
            _ => {}
        }
    }
    assert_eq!((streams, prints), (6, 9));
    assert_eq!(stream_fields(&[1.]), None);
    assert_eq!(print_struct(&[1; 5]), None);
}

fn level_has_header(lines: &[&str]) -> bool {
    lines.first().is_some_and(|l| l.starts_with('x'))
}

/// The files of SaveAllCFD and SaveAllCRM for every level, with and without solids, at frames 0 and 7.
#[test]
fn marker_files_match_the_writers() {
    let rows = rows();
    let d = data(&rows);
    let (mut files, mut at) = (0, 0);
    while at < rows.len() {
        let (7, v) = &rows[at] else {
            at += 1;
            continue;
        };
        let n = |i: usize| v[i] as usize;
        let problem = [Problem::Cfd, Problem::Crm][n(0)];
        let level = OutputLevel::ALL[n(1)];
        let m = Markers {
            state: &d.state,
            acceleration: &d.acceleration,
            h: d.h,
            strain: (v[2] != 0.).then_some(&d.strain),
        };
        let counts = Counts {
            fluid: n(4),
            walls: n(5),
            bodies: n(6),
            meshes: n(7),
        };
        let run =
            |level, quirks| marker_files(problem, level, &m, counts, n(3) as u32, quirks).unwrap();
        let mut reference = Vec::new();
        at += 1;
        while at < rows.len() && rows[at].0 == 8 {
            reference.push((text(&rows[at].1), text(&rows[at + 1].1)));
            at += 2;
        }
        assert_eq!(run(level, true), reference, "{problem:?} {level:?} {v:?}");
        files += reference.len();
        // The C++ writes the markers of the meshes also to the file of the rigid bodies.
        let bodies_alone = |mut files: Vec<(String, String)>| {
            for (name, text) in &mut files {
                // The CFD_FULL files are empty.
                if name.starts_with("rigidBCE") && n(7) > 0 && !text.is_empty() {
                    let lines: Vec<&str> = text.lines().collect();
                    assert_eq!(
                        lines.len() - usize::from(level_has_header(&lines)),
                        n(6) + n(7)
                    );
                    *text = lines[..lines.len() - n(7)].join("\n") + "\n";
                }
            }
            files
        };
        let run = |level, quirks| {
            let files = run(level, quirks);
            if quirks {
                bodies_alone(files)
            } else {
                files
            }
        };
        let reference = bodies_alone(reference);
        // The documented files: as compiled, or for the full levels a header that names each value.
        let documented = run(level, false);
        match (problem, level) {
            (Problem::Cfd, OutputLevel::CfdFull | OutputLevel::CrmFull) => {
                let full = run(OutputLevel::CrmFull, true);
                for (mine, compiled) in documented.iter().zip(&full) {
                    let mut lines = mine.1.lines();
                    let header = lines.next().unwrap();
                    let columns = header.split(',').count();
                    assert_eq!(columns, if v[2] != 0. { 17 } else { 12 });
                    assert!(header.starts_with("x,y,z,h,v_x,v_y,v_z,|U|,acc,rho,pressure,mu"));
                    for (line, theirs) in lines.zip(compiled.1.lines().skip(1)) {
                        assert_eq!(line, theirs.trim_end_matches(", "));
                        assert_eq!(line.split(", ").count(), columns);
                    }
                    assert_eq!(mine.1.lines().count(), compiled.1.lines().count());
                }
                assert_eq!(documented.len(), full.len());
            }
            (Problem::Crm, OutputLevel::CfdFull) => {
                assert_eq!(documented, run(OutputLevel::StatePressure, true));
            }
            _ => assert_eq!(documented, reference),
        }
    }
    // Twelve configurations with two files without solids, two at frame 7 with bodies, four with all.
    assert_eq!(files, 12 * (2 + 2 + 4));
}

#[test]
fn particle_file_and_solid_rows_match_the_writers() {
    let rows = rows();
    let d = data(&rows);
    let mut seen = [0; 4];
    let mut row = Vec::new();
    for (tag, v) in &rows {
        let kind = row.first().copied().unwrap_or(0.) as usize;
        match tag {
            10 => {
                assert_eq!(particle_file_csv(&d.state, 0..5).unwrap(), text(v));
                seen[3] += 1;
            }
            13 => row.clone_from(v),
            14 => {
                let header = if kind == 0 { BODY_HEADER } else { NODE_HEADER };
                assert_eq!(header, text(v));
            }
            15 => {
                let (t, x) = (row[1], &row[2..]);
                let got = if kind == 0 {
                    let body = BodyState {
                        position: vec3(x),
                        orientation: Quat::new(x[3], x[4], x[5], x[6]),
                        velocity: vec3(&x[7..]),
                        ..BodyState::default()
                    };
                    body_row(t, &body, vec3(&x[10..]), vec3(&x[13..]))
                } else {
                    node_row(t, vec3(x), vec3(&x[3..]), vec3(&x[6..]))
                };
                assert_eq!(got, text(v));
                seen[kind] += 1;
            }
            _ => {}
        }
    }
    assert_eq!(seen, [3, 3, 3, 1]);
}

/// GetMarkerRange and the getters of every MarkerGroup, for an explicit and the implicit scheme.
#[test]
fn group_getters_match_the_data_manager() {
    let rows = rows();
    let d = data(&rows);
    let mut seen = 0;
    let mut head = Vec::new();
    for (tag, v) in &rows {
        if *tag == 11 {
            head.clone_from(v);
        }
        if *tag != 12 {
            continue;
        }
        let group = MarkerGroup::ALL[head[0] as usize];
        let counts = Counts {
            fluid: head[1] as usize,
            walls: head[2] as usize,
            bodies: 4,
            meshes: 2,
        };
        let range = counts.range(group).unwrap();
        assert_eq!([range.start as f64, range.end as f64], head[5..7]);
        let (mass, implicit) = (head[3], head[4] != 0.);
        let first3 = |a: &[f64; 4]| Vec3::new(a[0], a[1], a[2]);
        let s = &d.state;
        let got: Vec<Vec3> = match v[0] as i32 {
            0 => s.position[range].to_vec(),
            1 => s.velocity[range].to_vec(),
            2 => accelerations(&d.acceleration, group, counts, mass, implicit).unwrap(),
            3 => forces(&d.acceleration, group, counts, mass, implicit).unwrap(),
            4 => s.rho_pres_mu[range].iter().map(first3).collect(),
            5 => s.tau_diag[range].to_vec(),
            _ => s.tau_off[range].to_vec(),
        };
        let flat: Vec<f64> = got.iter().flat_map(|p| [p.x, p.y, p.z]).collect();
        assert_eq!(flat, v[1..], "{group:?} {}", v[0]);
        seen += 1;
    }
    assert_eq!(seen, 42);
}

/// FindParticlesInBox for turned boxes, a box of zero size and markers on a corner of the box.
#[test]
fn box_search_matches_the_data_manager() {
    let rows = rows();
    let d = data(&rows);
    let counts = Counts {
        fluid: 5,
        walls: 3,
        bodies: 4,
        meshes: 2,
    };
    let (mut boxes, mut found) = (0, 0);
    for pair in rows.windows(2).filter(|p| p[0].0 == 16) {
        let v = &pair[0].1;
        let frame = Frame::new(vec3(&v[1..]), Quat::new(v[4], v[5], v[6], v[7]));
        let range = counts.range(MarkerGroup::ALL[v[0] as usize]).unwrap();
        let got = find_in_box(&d.state.position, range, frame, vec3(&v[8..])).unwrap();
        assert_eq!(pair[1].0, 17);
        let got: Vec<f64> = got.iter().map(|&i| i as f64).collect();
        assert_eq!(got, pair[1].1, "box {boxes}");
        boxes += 1;
        found += got.len();
    }
    assert_eq!(boxes, 72);
    assert!(found > 72, "{found}");
    let at = |frame, size| find_in_box(&d.state.position, 0..14, frame, size);
    let one = Vec3::new(1., 1., 1.);
    assert!(at(Frame::IDENTITY, one).is_some());
    for bad in [-1., f64::NAN, f64::INFINITY] {
        assert_eq!(at(Frame::IDENTITY, Vec3::new(1., bad, 1.)), None);
    }
    let nan = Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY);
    assert_eq!(at(nan, one), None);
    assert_eq!(
        find_in_box(&d.state.position, 0..15, Frame::IDENTITY, one),
        None
    );
}

/// GetPhysicsProblemString and GetSphIntegrationSchemeString.
#[test]
fn labels_match_the_fluid_system() {
    let schemes = [
        IntegrationScheme::Euler,
        IntegrationScheme::Rk2,
        IntegrationScheme::Verlet,
        IntegrationScheme::Symplectic,
        IntegrationScheme::ImplicitSph,
    ];
    let rows = rows();
    let labels: Vec<(f64, String)> = (rows.iter().filter(|r| r.0 == 18))
        .map(|(_, v)| (v[0], text(&v[2..])))
        .collect();
    let problems = [Problem::Cfd, Problem::Crm].map(|p| (0., p.name().to_owned()));
    let schemes = schemes.map(|s| (1., s.label().to_owned()));
    assert_eq!(labels, [&problems[..], &schemes[..]].concat());
}

#[test]
fn rejected_inputs() {
    let d = data(&rows());
    let m = Markers {
        state: &d.state,
        acceleration: &d.acceleration,
        h: d.h,
        strain: None,
    };
    let file = |m: &Markers, range| marker_file(Problem::Cfd, OutputLevel::State, m, range, false);
    assert!(file(&m, 0..14).is_some());
    assert_eq!(file(&m, 0..15), None);
    #[allow(clippy::reversed_empty_ranges)]
    let inverted = 3..2;
    assert_eq!(file(&m, inverted), None);
    let short = Markers {
        acceleration: &d.acceleration[1..],
        ..m
    };
    assert_eq!(file(&short, 0..2), None);
    let short = Markers {
        strain: Some(&d.strain[1..]),
        ..m
    };
    assert_eq!(file(&short, 0..2), None);
    assert_eq!(particle_file_csv(&d.state, 0..15), None);
    let counts = Counts {
        fluid: 14,
        ..Counts::default()
    };
    let more = Counts { walls: 1, ..counts };
    let huge = Counts {
        walls: usize::MAX,
        ..counts
    };
    for bad in [more, huge] {
        let files = marker_files(Problem::Cfd, OutputLevel::State, &m, bad, 0, false);
        assert_eq!(files, None);
        assert_eq!(
            forces(&d.acceleration, MarkerGroup::All, bad, 1., false),
            None
        );
    }
    assert_eq!(huge.range(MarkerGroup::All), None);
    for mass in [0., -1., f64::NAN, f64::INFINITY] {
        assert_eq!(
            accelerations(&d.acceleration, MarkerGroup::All, counts, mass, true),
            None
        );
    }
    const { assert!(MAX_MARKERS >= 1 << 15) };
}

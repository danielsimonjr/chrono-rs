//! `ChVehicleCosimTireNodeFlexible` against the compiled node: the messages of
//! its initialization and of six exchanges, and its output files. The table is
//! made by src/tests/rust/vehicle-cosim-flexible-tire.sh.
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::vehicle_cosim::replay::{OpenLoopReplay, Trace, Traffic};
use chrono_rs::vehicle_cosim::{BodyState, FlexibleTire, MeshContact, Tire, TireNode};

const TABLE: &str = include_str!("vehicle-cosim-flexible-tire.csv");

struct Case {
    exchanges: usize,
    step: f64,
    json: String,
    trace: String,
    properties: [f64; 4],
    /// The files by row kind and number.
    files: Vec<(String, String)>,
}

impl Case {
    fn file(&self, name: &str) -> &str {
        &self.files.iter().find(|(n, _)| n == name).unwrap().1
    }
}

fn text(hex: &str) -> String {
    let digit = |b: u8| (b as char).to_digit(16).unwrap() as u8;
    let bytes = hex.as_bytes().chunks(2);
    String::from_utf8(bytes.map(|b| 16 * digit(b[0]) + digit(b[1])).collect()).unwrap()
}

fn cases() -> Vec<Case> {
    let mut cases = Vec::new();
    for line in TABLE.lines() {
        let f: Vec<&str> = line.split(',').collect();
        if f[0] == "C" {
            cases.push(Case {
                exchanges: f[2].parse().unwrap(),
                step: f[3].parse().unwrap(),
                json: String::new(),
                trace: String::new(),
                properties: [0.; 4],
                files: Vec::new(),
            });
            continue;
        }
        let case: &mut Case = cases.last_mut().unwrap();
        match f[0] {
            "J" => case.json = text(f[2]),
            "M" => case.trace += &format!("{line}\n"),
            "T" => case.properties = std::array::from_fn(|i| f[i + 1].parse().unwrap()),
            kind => case.files.push((format!("{kind}{}", f[1]), text(f[2]))),
        }
    }
    cases
}

/// Bounds of [Errors] for each case, at most ten times the measured errors
/// beside them. The compiled iteration stops at a relative correction of 1e-4;
/// what remains are the rounding differences of its solutions.
const BOUNDS: [Errors; 5] = [
    // 0, 1.1e-15, 2.1e-12, 3.5e-13, 3.2e-11, 4.4e-16
    [1e-15, 1e-14, 2e-11, 3e-12, 3e-10, 4e-15],
    // 0, 5.9e-13, 1.2e-9, 1.2e-12, 2.5e-8, 4.4e-15
    [1e-15, 5e-12, 1e-8, 1e-11, 2e-7, 4e-14],
    // 0, 1.5e-10, 2.0e-7, 1.5e-8, 3.8e-6, 0
    [1e-15, 1e-9, 2e-6, 1e-7, 3e-5, 1e-15],
    // 0, 1.3e-9, 1.0e-6, 1.5e-7, 8.5e-6, 0
    [1e-15, 1e-8, 1e-5, 1e-6, 8e-5, 1e-15],
    // 0, 1.5e-10, 2.0e-7, 1.5e-8, 3.8e-6, 0
    [1e-15, 1e-9, 2e-6, 1e-7, 3e-5, 1e-15],
];

/// Largest differences of the numbers in mesh_state, terrain_force and
/// results.dat, m, m/s, rad/s, N and N m (3.0e-5, 0.10 and
/// 2.2e-14 at most, in case 3).
/// The files print six digits, so a number may also differ by one unit of the sixth digit.
const FILES: [f64; 3] = [6e-5, 0.2, 1e-9];

/// Largest differences: undeformed vertices (m), positions (m) and velocities
/// (m/s) of the mesh states, spindle force (relative to the largest component
/// of the case), spindle moment (likewise), masses (kg).
type Errors = [f64; 6];

fn compare(got: &[Traffic], want: &[Traffic]) -> Errors {
    assert_eq!(got.len(), want.len());
    let mut e = [0.; 6];
    let largest = |range: std::ops::Range<usize>| {
        let forces = want.iter().filter_map(|t| match t {
            Traffic::Sent(m) if m.dest == 0 => m.as_doubles().filter(|d| d.len() == 6),
            _ => None,
        });
        forces
            .flat_map(|d| d[range.clone()].to_vec())
            .fold(1e-300, |a: f64, b| a.max(b.abs()))
    };
    let scale = [largest(0..3), largest(3..6)];
    let mut geometry = true;
    for (k, (g, w)) in got.iter().zip(want).enumerate() {
        let (Traffic::Sent(g), Traffic::Sent(w)) = (g, w) else {
            assert_eq!(g, w, "call {k}");
            continue;
        };
        assert_eq!(
            (g.dest, g.tag, g.datatype, g.count()),
            (w.dest, w.tag, w.datatype, w.count()),
            "call {k}"
        );
        let (Some(x), Some(y)) = (g.as_doubles(), w.as_doubles()) else {
            assert_eq!(g, w, "call {k}");
            continue;
        };
        let n = x.len();
        for (i, (a, b)) in x.iter().zip(&y).enumerate() {
            let d = (a - b).abs();
            let (slot, d) = match (w.dest, n) {
                (0, 6) => (3 + i / 3, d / scale[i / 3]),
                (_, 1) => {
                    geometry = false;
                    (5, d)
                }
                (0, _) => (5, d),
                _ if geometry => (0, d),
                _ => (1 + usize::from(i >= n / 2), d),
            };
            e[slot] = if d.is_nan() { f64::NAN } else { d.max(e[slot]) };
        }
    }
    e
}

/// Compare two texts word by word: equal words, or numbers within `absolute`
/// or one unit of the sixth digit of each other.
fn same_text(got: &str, want: &str, absolute: f64) {
    assert_eq!(got.lines().count(), want.lines().count());
    for (g, w) in got.lines().zip(want.lines()) {
        let (a, b) = (g.split_whitespace(), w.split_whitespace());
        assert_eq!(a.clone().count(), b.clone().count(), "{g} | {w}");
        for (a, b) in a.zip(b).filter(|(a, b)| a != b) {
            let (x, y): (f64, f64) = (a.parse().unwrap(), b.parse().unwrap());
            let bound = absolute.max(1.001e-5 * y.abs());
            assert!((x - y).abs() <= bound, "{g} | {w}");
        }
    }
}

fn open(case: &Case, pressure: bool) -> OpenLoopReplay<TireNode<FlexibleTire>> {
    let mut tire = FlexibleTire::from_json(&case.json, case.step, true).unwrap();
    tire.enable_pressure(pressure).unwrap();
    let node = TireNode::new(tire, 0).unwrap();
    let trace = Trace::parse(&case.trace).unwrap();
    OpenLoopReplay::new(node, trace.ranks[2].clone(), 1).unwrap()
}

#[test]
fn the_exchanges_and_files_match_the_compiled_node() {
    for (k, case) in cases().iter().enumerate() {
        let mut replay = open(case, k != 4);
        replay.initialize().unwrap();
        let tire = &replay.node.node.physics;
        let [mass, radius, width, kind] = case.properties;
        // 1.4e-15 of the mass at most; the compiled Reissner tires have none.
        assert!((tire.mass() - mass).abs() <= 1e-14 * mass, "case {k}");
        assert_eq!((tire.radius(), tire.width(), kind), (radius, width, 1.));
        // The node appends a block to results.dat with every output.
        let mut results = String::new();
        let mut force = [0.; 6];
        // The spindle state that the node receives in the last exchange.
        let want = Trace::parse(&case.trace).unwrap().ranks[2].clone();
        let state = want.iter().rev().find_map(|t| match t {
            Traffic::Received(m) => m.as_doubles().filter(|d| d.len() == 13),
            _ => None,
        });
        let state = BodyState::from_slice(&state.unwrap()).unwrap();
        for exchange in 1..=case.exchanges {
            if exchange == case.exchanges {
                let tire = &mut replay.node.node.physics;
                tire.apply_spindle_state(&state).unwrap();
                force = tire.load_spindle_force().to_array();
            }
            replay.advance(1, 1e-3).unwrap();
            let frame = match exchange {
                1 => 1,
                n if n == case.exchanges => 2,
                _ => continue,
            };
            let out = replay.node.node.physics.output().unwrap();
            assert_eq!(out.mesh_info, case.file("K0"), "case {k}");
            same_text(&out.mesh_state, case.file(&format!("L{frame}")), FILES[0]);
            same_text(
                &out.terrain_force,
                case.file(&format!("V{frame}")),
                FILES[1],
            );
            results += &out.results;
        }
        same_text(&results, case.file("K1"), FILES[2]);
        let tire = &mut replay.node.node.physics;
        same_text(&tire.lowest_node_text().unwrap(), case.file("K2"), 0.);
        let e = compare(&replay.node.traffic, &want);
        println!("case {k}: {e:?}");
        for (e, bound) in e.iter().zip(BOUNDS[k]) {
            assert!(*e <= bound, "case {k}: {e:e} {bound:e}");
        }
        // The last message is the spindle force before the last step, at the state received.
        let Some(Traffic::Sent(last)) = replay.node.traffic.last() else {
            panic!("the node sends the spindle force last");
        };
        assert_eq!(last.as_doubles().unwrap(), force);
        // The lugs press on the tread, and the shells of the others touch nothing.
        assert_eq!(tire.system().unwrap().skin_contacts() > 0, k == 3);
        let contact = MeshContact {
            vidx: vec![4, 17],
            vforce: vec![Vec3::new(1.5, -2., 1e-9), Vec3::new(123456.789, 0., 3.)],
        };
        tire.apply_mesh_forces(&contact).unwrap();
        assert_eq!(tire.contact_text(), case.file("K3"));
    }
}

/// The Reissner tire of case 2 at rest, 1 mm in the floor.
fn resting(compiled_quirks: bool) -> FlexibleTire {
    let json = &cases()[2].json;
    let mut tire = FlexibleTire::from_json(json, 0.4e-3, compiled_quirks).unwrap();
    tire.initialize_tire(Vec3::new(0.4, 0.2, 0.4963)).unwrap();
    tire.set_spindle_mass(150.).unwrap();
    tire
}

#[test]
fn the_documented_tire_has_its_mass_and_sends_vertices_in_its_frame() {
    let (documented, compiled) = (resting(false), resting(true));
    let mesh = |t: &FlexibleTire| t.geometry().meshes[0].vertices.clone();
    let origin = Vec3::new(0.4, 0.2, 0.4963);
    for (a, b) in mesh(&documented).iter().zip(&mesh(&compiled)) {
        assert!((*a + origin - *b).norm() < 1e-15);
        assert!((a.norm() - 0.4973).abs() < 0.3);
    }
    assert_eq!(compiled.mass(), 0.);
    // The mass that the elements of the mesh carry.
    assert!(
        (5. ..60.).contains(&documented.mass()),
        "{}",
        documented.mass()
    );
}

/// The runs of the table turn the spindle about its own axle only. The angular velocity of the message is in world axes
/// (`ChVehicleCosimTireNodeFlexible.cpp:214`), that of the node in its own: a tilted spindle turns about the axis of the message.
#[test]
fn a_tilted_spindle_turns_about_the_axis_of_the_message() {
    let mut tire = resting(false);
    let mut state = tire.spindle().unwrap();
    state.rot = Quat::new(0.8, 0.6, 0., 0.);
    state.ang_vel = Vec3::new(0.3, -2., 5.);
    tire.apply_spindle_state(&state).unwrap();
    let got = tire.spindle().unwrap();
    assert!((got.ang_vel - state.ang_vel).norm() < 1e-14, "{got:?}");
}

#[test]
fn rejections_leave_the_tire_unchanged() {
    let cases = cases();
    let json = &cases[2].json;
    let refused = |json: &str, step| FlexibleTire::from_json(json, step, false).is_err();
    for step in [0., -1e-3, 0.99e-8, f64::NAN, f64::INFINITY] {
        assert!(refused(json, step));
    }
    assert!(refused("{}", 1e-3));
    assert!(refused(&json.replace("ReissnerTire", "RigidTire"), 1e-3));
    assert!(refused(&json.replace("Coefficient of Friction", "x"), 1e-3));

    // Nothing but the set-up works before the initialization.
    let mut tire = FlexibleTire::from_json(json, 1e-3, false).unwrap();
    assert!(tire.advance(1e-3).is_err() && tire.set_spindle_mass(1.).is_err());
    assert!(tire.apply_mesh_forces(&MeshContact::default()).is_err());
    assert!(tire.output().is_none() && tire.lowest_node().is_none());
    assert!(tire.initialize_tire(Vec3::new(f64::NAN, 0., 0.)).is_err());
    assert!(tire.system().is_none());

    let mut tire = resting(false);
    assert!(tire.initialize_tire(Vec3::ZERO).is_err() && tire.enable_pressure(false).is_err());
    let push = |vidx: Vec<i32>, z: f64| MeshContact {
        vforce: vec![Vec3::new(0., 0., z); vidx.len()],
        vidx,
    };
    tire.apply_mesh_forces(&push(vec![3, 3, 9], 50.)).unwrap();
    tire.advance(1e-3).unwrap();
    let before = (tire.output(), tire.contact_text());
    let count = tire.load_mesh_state().vpos.len() as i32;
    for bad in [
        push(vec![0, count], 1.),
        push(vec![-1], 1.),
        push(vec![0], f64::NAN),
    ] {
        assert!(tire.apply_mesh_forces(&bad).is_err());
    }
    let mut short = push(vec![0, 1], 1.);
    short.vforce.pop();
    assert!(tire.apply_mesh_forces(&short).is_err());
    for mass in [-1., f64::NAN, f64::INFINITY] {
        assert!(tire.set_spindle_mass(mass).is_err());
    }
    let mut state = tire.spindle().unwrap();
    state.lin_vel.x = f64::INFINITY;
    assert!(tire.apply_spindle_state(&state).is_err());
    for step in [0., -1., 0.99e-8, 1.7, f64::NAN, 1e9] {
        assert!(tire.advance(step).is_err());
    }
    assert_eq!((tire.output(), tire.contact_text()), before);

    // A step that fails gives the state before it back.
    tire.apply_mesh_forces(&push(vec![3], 1e300)).unwrap();
    let before = tire.output().unwrap();
    assert!(tire.advance(1e-3).is_err());
    assert_eq!(tire.output().unwrap(), before);
    tire.apply_mesh_forces(&push(vec![3, 3, 9], 50.)).unwrap();
    tire.advance(1e-3).unwrap();
}

/// A tire whose step failed goes on as one that never took the step, bit for bit: nothing of the failed iterations stays in
/// its elements, its links, its contacts or its integrator.
#[test]
fn a_failed_step_leaves_no_trace() {
    let mut tire = resting(false);
    let push = |z: f64| MeshContact {
        vidx: vec![3, 9],
        vforce: vec![Vec3::new(0.1 * z, 0., z); 2],
    };
    tire.apply_mesh_forces(&push(50.)).unwrap();
    tire.advance(1e-3).unwrap();
    let bits = |t: &FlexibleTire| {
        let state = t.load_mesh_state();
        (state.vpos, state.vvel, t.load_spindle_force(), t.output())
    };
    // The first substep of 1e10 N ends, a later one fails.
    for force in [1e10, 1e300] {
        let (mut failed, mut never) = (tire.clone(), tire.clone());
        failed.apply_mesh_forces(&push(force)).unwrap();
        assert!(failed.advance(1e-3).is_err(), "{force:e}");
        for t in [&mut failed, &mut never] {
            t.apply_mesh_forces(&push(60.)).unwrap();
            t.advance(1e-3).unwrap();
        }
        assert!(bits(&failed) == bits(&never), "{force:e}");
    }
}

#[test]
fn tire_component_checkpoint() {
    for (k, case) in cases().into_iter().enumerate() {
        let mut tire = FlexibleTire::from_json(&case.json, case.step, true).unwrap();
        tire.enable_pressure(k != 4).unwrap();
        assert!(tire.write_checkpoint().is_none());
        tire.initialize_tire(Vec3::new(0.4, 0.2, 0.4963)).unwrap();
        tire.set_spindle_mass(150.).unwrap();
        let initial = tire.write_checkpoint().unwrap();
        assert!(initial.starts_with("COMPONENT\n"));
        assert_eq!(initial.lines().nth(3), Some("1 0"));
        let start = tire.output().unwrap().mesh_state;
        tire.advance(1e-3).unwrap();
        let spindle = tire.spindle();
        let saved = tire.write_checkpoint().unwrap();
        let stepped = tire.output().unwrap().mesh_state;
        assert_ne!(saved, initial);
        for bad in [
            &saved[..saved.len() - 1],
            &format!("{saved}extra\n"),
            &saved.replacen("COMPONENT", "SYSTEM", 1),
            &saved.replacen("\n1 0\n", "\n", 1),
        ] {
            assert!(tire.read_checkpoint(bad).is_err());
            assert_eq!(tire.write_checkpoint().unwrap(), saved);
        }
        tire.read_checkpoint(&initial).unwrap();
        assert_eq!(tire.spindle(), spindle);
        assert_eq!(tire.time(), 0.);
        assert_eq!(tire.output().unwrap().mesh_state, start);
        tire.read_checkpoint(&saved).unwrap();
        assert_eq!(tire.spindle(), spindle);
        assert!((tire.time() - 1e-3).abs() < 1e-15);
        // The file holds rotation rates as quaternions, so an angular velocity returns
        // with a rounding error, which can change the sixth digit of a small value.
        same_text(&tire.output().unwrap().mesh_state, &stepped, 1e-14);
    }
}

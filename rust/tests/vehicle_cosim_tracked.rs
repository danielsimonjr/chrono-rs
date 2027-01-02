//! ChVehicleCosimTrackedVehicleNode against the compiled run of
//! src/tests/rust/vehicle-cosim-tracked.sh (vehicle-cosim-tracked.csv): the
//! M113 single-pin vehicle of data/vehicle/M113 at (-5, 0, 0.5) beside the
//! rigid terrain node. The node does not step the vehicle, so the run
//! covers the node's initialization (census, 127 shoe locations, interface,
//! the ground contact geometry and mass of a shoe) and the exchange of step 0
//! (the states of all shoes, the forces received for them and the chassis
//! position); the step after it is refused. The terrain rank
//! replays the recorded rigid node.
use chrono_rs::math::Vec3;
use chrono_rs::vehicle_cosim::replay::{Trace, TraceTerrain, Traffic};
use chrono_rs::vehicle_cosim::tracked_vehicle::{
    tracked_frame_file, tracked_results_line, InitialTrackedVehicle, TrackedReplay,
    TrackedVehicleModel, TrackedVehicleNode,
};
use chrono_rs::vehicle_cosim::{
    serial, DbpRig, DbpRigKind, ImposedSlipActuation, TerrainNode, TrackedMbs, TrackedMbsNode,
};

const TABLE: &str = include_str!("vehicle-cosim-tracked.csv");

/// Tolerance, declared before the comparison: the shoes are placed by
/// composing the chassis frame with the frame of each shoe, in another order
/// of operations than the C++ (models_tracked.rs bounds that layout by
/// 1e-12); integers, characters and the single-precision materials are equal.
const POSE: f64 = 1e-12; // m and quaternion units

fn data(path: &str) -> Option<String> {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{path}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .ok()
}

/// The message rows of the table.
fn messages() -> String {
    let rows = TABLE.lines().filter(|l| l.starts_with("M,"));
    rows.map(|l| format!("{l}\n")).collect()
}

/// The fields of the single row of `kind`.
fn fields(kind: &str) -> Vec<&'static str> {
    let mut rows = TABLE.lines().filter_map(|l| l.strip_prefix(kind));
    let row = rows.next().unwrap();
    assert!(rows.next().is_none());
    row.split(',').collect()
}

fn vehicle() -> InitialTrackedVehicle {
    let json = data("M113/vehicle/M113_Vehicle_SinglePin.json").unwrap();
    InitialTrackedVehicle::from_files(&json, data).unwrap()
}

#[test]
fn initialization_and_step_zero_match_the_compiled_node() {
    let trace = Trace::parse(&messages()).unwrap();
    let loc = Vec3::new(-5., 0., 0.5);
    // Three steps asked; step 0 exchanges, then the vehicle refuses to step.
    let run = TrackedReplay::run(&trace, vehicle(), loc, 0., 1e-3, 3).unwrap();
    assert!(run.stopped.is_some());
    // Everything of step 0 on the vehicle rank, up to the chassis position
    // sent for the moving patch: 18 calls on each rank.
    assert_eq!(run.traffic[0].len(), 18);
    assert_eq!(run.traffic[1].len(), 18);
    let e = run.error(&trace).unwrap();
    println!("measured: {e:?}");
    assert!(e.iter().all(|&x| x <= POSE), "{e:?}");
    let shoes = |t: &[Traffic]| match &t[4] {
        Traffic::Sent(m) => m.as_ints().map(|v| v[0]),
        _ => None,
    };
    assert_eq!(shoes(&run.traffic[0]), Some(127));
    let v = &run.vehicle;
    assert_eq!((v.num_shoes(0), v.num_shoes(1)), (63, 64));
    // No driver: throttle 0.5 reaches the vehicle before the refused step.
    assert_eq!(v.inputs().throttle, 0.5);
    // GetNumTracks and GetNumTrackShoes: initialize_mbs returns the shoes of
    // two tracks, 127 in all, as the census of the trace.
    let mut node = TrackedVehicleNode::new(vehicle());
    node.init_loc = loc;
    let counts = node.initialize_mbs([10., 4.], 0., &[]).unwrap();
    assert_eq!(counts, vec![63, 64]);
    assert_eq!(counts.iter().sum::<usize>(), 127);
}

#[test]
fn band_pads_and_first_exchange_match_both_ranks() {
    for (csv, vehicle, web_mass) in [
        (
            include_str!("vehicle-cosim-tracked-band.csv"),
            "BandBushing",
            0.33,
        ),
        (
            include_str!("vehicle-cosim-tracked-ancf.csv"),
            "BandANCF",
            2.0,
        ),
    ] {
        let trace = Trace::parse(csv).unwrap();
        let json = data(&format!("M113/vehicle/M113_Vehicle_{vehicle}.json")).unwrap();
        let model = InitialTrackedVehicle::from_files(&json, data).unwrap();
        assert_eq!(model.shoe_mass(), 1.8 + web_mass);
        let geometry = model.shoe_geometry();
        assert_eq!(geometry.boxes.len(), 1);
        assert_eq!(geometry.materials.len(), 1);
        let pad = &geometry.boxes[0];
        assert_eq!(pad.material, 0);
        assert!((pad.pos.z + 0.01794).abs() <= POSE);
        assert!((pad.dims.z - 0.016328).abs() <= POSE);

        let loc = Vec3::new(-5., 0., 0.5);
        let run = TrackedReplay::run(&trace, model, loc, 0., 1e-3, 1).unwrap();
        assert!(run.stopped.is_some());
        assert_eq!(
            (run.vehicle.num_shoes(0), run.vehicle.num_shoes(1)),
            (105, 106)
        );
        for calls in &run.traffic {
            assert_eq!(calls.len(), 14);
        }
        let error = run.error(&trace).unwrap();
        println!("{vehicle}: {error:?}");
        assert!(error.iter().all(|&x| x <= POSE), "{error:?}");
    }
}

#[test]
fn a_moved_vehicle_or_a_bad_trace_fails() {
    let trace = Trace::parse(&messages()).unwrap();
    // The replay can fail: a vehicle 1 mm off sends other shoe locations.
    let loc = Vec3::new(-5.001, 0., 0.5);
    let run = TrackedReplay::run(&trace, vehicle(), loc, 0., 1e-3, 3).unwrap();
    let e = run.error(&trace).unwrap();
    assert!(e[3] > 9e-4, "{e:?}");
    // A yaw changes the shoe states.
    let run =
        TrackedReplay::run(&trace, vehicle(), Vec3::new(-5., 0., 0.5), 1e-3, 1e-3, 3).unwrap();
    assert!(run.error(&trace).unwrap()[3] > 1e-6);
    // Rejected: a trace of one rank, a nonfinite location, a bad step.
    let one = Trace {
        ranks: vec![trace.ranks[0].clone()],
        ..trace.clone()
    };
    assert!(TrackedReplay::run(&one, vehicle(), Vec3::ZERO, 0., 1e-3, 3).is_err());
    let nan = Vec3::new(f64::NAN, 0., 0.);
    assert!(TrackedReplay::run(&trace, vehicle(), nan, 0., 1e-3, 3).is_err());
    assert!(TrackedReplay::run(&trace, vehicle(), Vec3::ZERO, 0., 0., 3).is_err());
    // Mixing web types on opposite sides and a missing part are refused.
    let band = data("M113/vehicle/M113_Vehicle_BandANCF.json").unwrap();
    let mixed = band.replace("BandANCF_Right", "BandBushing_Right");
    assert_ne!(mixed, band);
    assert!(InitialTrackedVehicle::from_files(&mixed, data).is_err());
    let json = data("M113/vehicle/M113_Vehicle_SinglePin.json").unwrap();
    assert!(InitialTrackedVehicle::from_files(&json, |_| None).is_err());
}

#[test]
fn the_error_covers_both_ranks_and_extra_calls() {
    let trace = Trace::parse(&messages()).unwrap();
    let run = TrackedReplay::run(&trace, vehicle(), Vec3::new(-5., 0., 0.5), 0., 1e-3, 3).unwrap();
    // A recorded shoe location of rank 0 alone moved by 1 mm.
    let mut moved = trace.clone();
    let Traffic::Sent(m) = &mut moved.ranks[0][5] else {
        panic!("shoe locations");
    };
    let x = f64::from_le_bytes(m.bytes[..8].try_into().unwrap()) + 1e-3;
    m.bytes[..8].copy_from_slice(&x.to_le_bytes());
    let e = run.error(&moved).unwrap();
    assert!((e[3] - 1e-3).abs() < 1e-12, "{e:?}");
    // A trace shorter than the run, by one call or more.
    for n in [17, 10] {
        let mut short = trace.clone();
        short.ranks[1].truncate(n);
        assert_eq!(run.error(&short), Err(n));
    }
}

#[test]
fn the_vehicle_records_the_drive_and_a_rig_disconnects_it() {
    let mut v = vehicle();
    assert_eq!(v.sprocket_drive(), (true, None));
    v.set_chassis_fixed(true);
    assert!(v.chassis_fixed());
    v.disconnect_driveline();
    v.set_sprocket_speed(2.);
    assert_eq!(v.sprocket_drive(), (false, Some(2.)));
    // A DBP rig on the MBS node: OnInitializeDBPRig disconnects the
    // driveline and step 0 drives the sprockets at the motor speed.
    let mut node = TrackedVehicleNode::new(vehicle());
    node.init_loc = Vec3::new(-5., 0., 0.5);
    let mut mbs = TrackedMbsNode::new(node, 1e-3).unwrap();
    let rig = DbpRig::new(DbpRigKind::ImposedSlip {
        actuation: ImposedSlipActuation::SetAngVel,
        base_vel: 2.,
        slip: 0.,
    });
    mbs.dbp = Some(rig.unwrap());
    let mut terrain = TerrainNode::new(TraceTerrain::new(0., Vec::new()), 20., 5.).unwrap();
    assert!(serial(&mut [&mut mbs, &mut terrain], 1, 1e-3).is_err());
    let (connected, speed) = mbs.physics.vehicle.sprocket_drive();
    assert!(!connected && speed.is_some());
}

/// The queries of the node that the exchange uses, one by one against the
/// messages that the compiled node sent: GetTrackShoeContactGeometry,
/// GetTrackShoeMass, GetTrackShoeState, GetTrackShoeBody and GetChassisBody.
#[test]
fn shoe_and_chassis_queries_match_the_compiled_messages() {
    let trace = Trace::parse(&messages()).unwrap();
    // The messages of the initialization and of step 0, which have tag 0.
    let sent = || {
        trace.ranks[0].iter().filter_map(|t| match t {
            Traffic::Sent(m) if m.tag == 0 => Some(m),
            _ => None,
        })
    };
    let mut node = TrackedVehicleNode::new(vehicle());
    assert!(node.vehicle.shoe_body(0, 0).is_none());
    node.init_loc = Vec3::new(-5., 0., 0.5);
    let counts = node.initialize_mbs([10., 4.], 0.05, &[]).unwrap();
    let shoes: Vec<(usize, usize)> = (0..2)
        .flat_map(|t| (0..counts[t]).map(move |s| (t, s)))
        .collect();
    let flat = |v: Vec3| [v.x, v.y, v.z];
    // The locations, 3 values for each shoe, and the states, 13 values.
    let doubles: Vec<Vec<f64>> = sent().filter_map(|m| m.as_doubles()).collect();
    let places = doubles.iter().find(|d| d.len() == 3 * 127).unwrap();
    let states = doubles.iter().find(|d| d.len() == 13 * 127).unwrap();
    for (k, &(track, shoe)) in shoes.iter().enumerate() {
        let state = node.shoe_state(track, shoe);
        let body = node.vehicle.shoe_body(track, shoe).unwrap();
        let q = state.rot;
        let got = [&flat(state.pos)[..], &[q.w, q.x, q.y, q.z]].concat();
        for (a, b) in got.iter().zip(&states[13 * k..13 * k + 7]) {
            assert!((a - b).abs() <= POSE, "shoe {track} {shoe}: {a} for {b}");
        }
        assert_eq!(states[13 * k + 7..13 * k + 13], [0.; 6]);
        assert_eq!((state.lin_vel, state.ang_vel), (Vec3::ZERO, Vec3::ZERO));
        for (a, b) in flat(body.frame.position).iter().zip(&places[3 * k..]) {
            assert!((a - b).abs() <= POSE);
        }
        assert_eq!((body.mass, node.shoe_mass()), (18.02, 18.02));
    }
    assert!(node.vehicle.shoe_body(0, 63).is_none());
    assert!(node.vehicle.shoe_body(2, 0).is_none());
    assert!(doubles.contains(&vec![node.shoe_mass()]));
    // The geometry, message by message in the order of the trace.
    let geometry = node.shoe_geometry();
    assert_eq!((geometry.materials.len(), geometry.boxes.len()), (3, 3));
    let mut compiled = sent();
    for message in geometry.encode(0, 1).unwrap() {
        assert!(
            compiled.any(|m| *m == message),
            "a message of the shoe geometry differs"
        );
    }
    // The chassis center of mass is the last send of step 0.
    let last = doubles.iter().rfind(|d| d.len() == 3).unwrap();
    for (a, b) in flat(node.chassis_position()).iter().zip(last) {
        assert!((a - b).abs() <= POSE, "{a} for {b}");
    }
}

/// The node after `OnOutputData(0)`: the line of `results.dat` up to its
/// timers and the frame file, character for character.
#[test]
fn output_files_print_as_the_compiled_node() {
    let mut node = TrackedVehicleNode::new(vehicle());
    // Before the initialization the vehicle has no position to print.
    assert_eq!(node.output([0.; 4]), None);
    node.init_loc = Vec3::new(-5., 0., 0.5);
    let state: Vec<f64> = fields("B,").iter().map(|x| x.parse().unwrap()).collect();
    node.initialize_mbs([10., 4.], 0.05, &[]).unwrap();
    // The reference frame, not the center of mass of the chassis body.
    let p = node.vehicle.position().unwrap();
    assert_eq!([p.x, p.y, p.z], state[1..4]);
    assert_ne!(node.vehicle.chassis_position(), p);
    let compiled = fields("R,").join("  ") + "  ";
    let (results, frame) = node.output([1., 0.5, 0.25, 0.125]).unwrap();
    let timers = "1.0000000e+00  5.0000000e-01  2.5000000e-01  1.2500000e-01  \n";
    assert_eq!(results, compiled + timers);
    // The writer ends each number with its delimiter.
    assert_eq!(frame, fields("F,").join(" ") + " \n");
    // Every value is checked.
    assert_eq!(node.output([0., f64::NAN, 0., 0.]), None);
    assert_eq!(tracked_results_line(f64::INFINITY, p, [0.; 4]), None);
    let nan = Vec3::new(0., 0., f64::NAN);
    assert_eq!(tracked_results_line(0., nan, [0.; 4]), None);
    assert_eq!(tracked_frame_file(f64::NAN), None);
    assert_eq!(tracked_frame_file(0.125).unwrap(), "0.125 \n");
}

#[test]
fn mpi_shoe_count_checks_all_wire_lengths_before_allocating() {
    use chrono_rs::vehicle_cosim::nodes::track_shoe_count;
    let max = i32::MAX as usize / 13;
    assert_eq!(track_shoe_count(&[63, 64]), Ok(127));
    assert_eq!(track_shoe_count(&[max - 1, 1]), Ok(max as i32));
    for counts in [[0, 0], [max, 1], [usize::MAX, 1]] {
        assert!(track_shoe_count(&counts).is_err());
    }
}

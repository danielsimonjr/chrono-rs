//! SynChronoManager of three nodes against the compiled one
//! (synchrono-exchange.csv of src/tests/rust/synchrono-exchange.sh, where the
//! ranks are threads over a stand-in mpi.h): the keys, zombies, heartbeats,
//! every message that every agent processes and the record of the MPI calls with
//! the bytes and lengths of each packet, exact. Also
//! SynWheeledVehicleAgent::Update of a compiled vehicle (1e-12 relative to the
//! largest number of its row), PrintStepStatistics, SynDataPath and the
//! enumerations of the schema (synchrono-exchange.txt), exact.
use chrono_rs::data_path::DataPaths;
use chrono_rs::kinematics::MovingFrame;
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::net::{Config, LocalHub, LocalLink, Runner};
use chrono_rs::synchrono::manager::{
    Agent, Communicator, ManagerError, NodeCommunicator, StepStatistics, SynChronoManager, Zombie,
};
use chrono_rs::synchrono::messages::{
    encode_buffer, AgentKey, CopterDescription, CopterState, Envelope, NodeLevel, Payload, Pose,
    TrackedDescription, TrackedState, WheelMotion, WheeledDescription, WheeledState,
};
use chrono_rs::synchrono::schema::SchemaEnum;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

const TOLERANCE: f64 = 1e-12;
const LIMIT: Duration = Duration::from_secs(30);

fn rows() -> Vec<(usize, u32, Vec<f64>)> {
    include_str!("synchrono-exchange.csv")
        .lines()
        .map(|line| {
            let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
            (v[0] as usize, v[1] as u32, v[2..].to_vec())
        })
        .collect()
}

fn text(kind: &str) -> Vec<Vec<&'static str>> {
    include_str!("synchrono-exchange.txt")
        .lines()
        .map(|line| line.split('\t').collect::<Vec<_>>())
        .filter(|v| v[0] == kind)
        .map(|v| v[1..].to_vec())
        .collect()
}

fn pose(s: f64) -> Pose {
    Pose {
        pos: [3. * s - 1., 0.5 * s * s, 1.25 + 0.1 * s],
        rot: [0.5, 0.5, -0.5, 0.5],
        ..Default::default()
    }
}

fn message(source: AgentKey, payload: Payload) -> Envelope {
    Envelope {
        source,
        destination: AgentKey::default(),
        payload,
    }
}

/// The messages of an agent: 0 wheeled, 1 tracked, 2 copter.
fn description(kind: u8, key: AgentKey, parts: i32) -> Envelope {
    let payload = match kind {
        0 => Payload::WheeledDescription(WheeledDescription {
            chassis_vis_file: "hmmwv/hmmwv_chassis.obj".into(),
            wheel_vis_file: "hmmwv/hmmwv_rim.obj".into(),
            tire_vis_file: "hmmwv/hmmwv_tire_left.obj".into(),
            num_wheels: parts,
            ..Default::default()
        }),
        1 => Payload::TrackedDescription(TrackedDescription {
            chassis_vis_file: "M113/meshes/Chassis.obj".into(),
            track_shoe_vis_file: "M113/meshes/TrackShoeBand.obj".into(),
            left_sprocket_vis_file: "M113/meshes/SprocketBand_L.obj".into(),
            right_sprocket_vis_file: "M113/meshes/SprocketBand_R.obj".into(),
            left_idler_vis_file: "M113/meshes/Idler_L.obj".into(),
            right_idler_vis_file: "M113/meshes/Idler_R.obj".into(),
            left_road_wheel_vis_file: "M113/meshes/Roller_L.obj".into(),
            right_road_wheel_vis_file: "M113/meshes/Roller_R.obj".into(),
            num_track_shoes: 4,
            num_sprockets: 2,
            num_idlers: 2,
            num_road_wheels: 4,
            ..Default::default()
        }),
        _ => Payload::CopterDescription(CopterDescription {
            chassis_vis_file: "robot/copters/hexi_body.obj".into(),
            propeller_vis_file: "robot/copters/prop.obj".into(),
            num_props: parts,
        }),
    };
    message(key, payload)
}

fn state(kind: u8, key: AgentKey, time: f64) -> Envelope {
    let chassis = pose(time);
    let payload = match kind {
        0 => Payload::WheeledState(WheeledState {
            time,
            chassis,
            wheels: vec![pose(time + 1.), pose(time + 2.)],
        }),
        1 => Payload::TrackedState(TrackedState {
            time,
            chassis,
            track_shoes: vec![pose(time + 1.)],
            sprockets: vec![pose(time + 2.)],
            idlers: vec![],
            road_wheels: vec![pose(time + 3.)],
        }),
        _ => Payload::CopterState(CopterState {
            time,
            chassis,
            propellers: vec![pose(time + 1.)],
        }),
    };
    message(key, payload)
}

type Rows = Vec<(usize, u32, Vec<f64>)>;

#[derive(Default)]
struct Log {
    step: usize,
    updates: usize,
    processed: usize,
    rows: Rows,
}

struct Probe {
    rank: usize,
    kind: u8,
    key: AgentKey,
    quirks: bool,
    log: Arc<Mutex<Log>>,
}

impl Agent for Probe {
    fn set_key(&mut self, key: AgentKey) {
        self.key = key;
    }
    fn key(&self) -> AgentKey {
        self.key
    }
    fn update(&mut self) {
        self.log.lock().unwrap().updates += 1;
    }
    fn gather_messages(&mut self, out: &mut Vec<Envelope>) {
        let time = 0.5 * self.log.lock().unwrap().updates as f64;
        let mut message = state(self.kind, self.key, time);
        if let (true, Payload::TrackedState(s)) = (self.quirks, &mut message.payload) {
            // SynTrackedVehicleStateMessage::SetState assigns `time = time`.
            s.time = 0.;
        }
        out.push(message);
    }
    fn gather_description_messages(&mut self, out: &mut Vec<Envelope>) {
        out.push(description(self.kind, self.key, 4));
    }
    fn process_message(&mut self, m: &Envelope) {
        let mut log = self.log.lock().unwrap();
        log.processed += 1;
        let time = match &m.payload {
            Payload::WheeledState(s) => s.time,
            Payload::TrackedState(s) => s.time,
            Payload::CopterState(s) => s.time,
            _ => -1.,
        };
        let row = vec![
            log.step as f64,
            f64::from(self.id()),
            f64::from(m.source.node),
            f64::from(m.source.agent),
            time,
            f64::from(m.payload.message_type()),
        ];
        log.rows.push((self.rank, 5, row));
    }
    fn register_zombie(&mut self, z: AgentKey) {
        let row = vec![f64::from(self.id()), f64::from(z.node), f64::from(z.agent)];
        self.log.lock().unwrap().rows.push((self.rank, 6, row));
    }
}

fn number(b: bool) -> f64 {
    f64::from(u8::from(b))
}

/// The MPI calls that SynMPICommunicator makes for the packets of the port. The
/// constructor of SynFlatBuffersManager finishes an empty buffer
/// (SynFlatBuffersManager.cpp:31), which stays behind the first packet of a node.
struct Recorded {
    inner: NodeCommunicator<LocalLink>,
    rank: usize,
    calls: Arc<Mutex<Vec<Vec<f64>>>>,
}

impl Communicator for Recorded {
    fn initialize(&mut self) -> Result<(), ManagerError> {
        self.inner.initialize()
    }
    fn synchronize(&mut self, packet: &[u8]) -> Result<Vec<Vec<u8>>, ManagerError> {
        let others = self.inner.synchronize(packet)?;
        let mut calls = self.calls.lock().unwrap();
        let mut sent = packet.to_vec();
        let mut lengths: Vec<_> = others.iter().map(|p| p.len() as f64).collect();
        if calls.len() == 6 {
            let empty = encode_buffer(&[]).unwrap();
            sent.extend(&empty);
            let size = sent.len() as u32 - 4;
            sent[..4].copy_from_slice(&size.to_le_bytes());
            lengths.iter_mut().for_each(|n| *n += empty.len() as f64);
        }
        let own = sent.len() as f64;
        lengths.insert(self.rank, own);
        let hash = sent.iter().fold(2166136261u32, |h, b| {
            (h ^ u32::from(*b)).wrapping_mul(16777619)
        });
        let mut call = vec![5., hash.into(), own, 2.];
        call.extend(&lengths);
        call.extend([0., lengths[0], lengths[0] + lengths[1], 2., 0.]);
        calls.extend([vec![4., own, 1., 1., 1., 1., 0.], call]);
        Ok(others)
    }
}

/// The scenario of the reference for one node. Row 2 and the rows 10 and 12
/// differ in form: see the test.
fn node(hub: &LocalHub, rank: usize, arrivals: &AtomicU32, quirks: bool) -> Rows {
    let link = hub.join(rank as u32).unwrap();
    let mut runner = Runner::new(link, Config::new(rank as u32, vec![0, 1, 2])).unwrap();
    let mut out: Rows = Vec::new();
    // SynCommunicator::Barrier: no node passes before the last one arrives.
    std::thread::sleep(Duration::from_millis(20 * rank as u64));
    arrivals.fetch_add(1, Ordering::SeqCst);
    runner.barrier(LIMIT).unwrap();
    let ranks = [
        f64::from(runner.node.rank()),
        runner.node.members().len() as f64,
    ];
    out.push((rank, 9, ranks.to_vec()));
    let arrived = f64::from(arrivals.load(Ordering::SeqCst));
    out.push((rank, 10, vec![arrived]));
    runner.barrier(LIMIT).unwrap();
    // The constructor of SynMPICommunicator, its barrier, and the two barriers above.
    let calls = Arc::new(Mutex::new(vec![vec![0., 0.], vec![1., 0.], vec![2., 0.]]));
    calls.lock().unwrap().resize(6, vec![3., 0.]);
    let communicator = Recorded {
        inner: NodeCommunicator::new(runner, rank as u32, LIMIT),
        rank,
        calls: calls.clone(),
    };

    let mut manager = SynChronoManager::new(rank as i32, 3, None);
    manager.set_compiled_quirks(quirks);
    assert_eq!((manager.node_id(), manager.num_nodes()), (rank as i32, 3));
    let alone = manager.initialize().unwrap();
    assert!(!manager.synchronize(0.).unwrap());
    out.push((rank, 8, vec![number(alone), number(manager.is_ok())]));
    let kinds: &[u8] = [&[0][..], &[1, 2], &[2]][rank];
    let mut logs = Vec::new();
    let probe = |kind: u8, log: &Arc<Mutex<Log>>| {
        Box::new(Probe {
            rank,
            kind,
            key: AgentKey::default(),
            quirks,
            log: log.clone(),
        })
    };
    for &kind in kinds {
        let log = Arc::new(Mutex::new(Log::default()));
        let key = manager.add_agent(probe(kind, &log)).unwrap();
        out.push((rank, 1, vec![1., key.node.into(), key.agent.into()]));
        logs.push(log);
    }
    if rank == 2 {
        let z = Zombie::create(&description(0, AgentKey::new(0, 1), 6)).unwrap();
        out.push((rank, 11, vec![number(manager.add_zombie(z))]));
    }
    let flush = |out: &mut Rows| {
        for log in &logs {
            out.append(&mut log.lock().unwrap().rows);
        }
    };
    assert!(manager.set_communicator(communicator));
    let before = number(manager.is_communicator_initialized());
    let result = manager.initialize().unwrap();
    out.push((
        rank,
        12,
        vec![before, number(manager.is_communicator_initialized())],
    ));
    flush(&mut out);
    let count = |m: &SynChronoManager<_>| m.zombies().len() as f64;
    out.push((
        rank,
        2,
        vec![
            number(result),
            count(&manager),
            manager.agents().len() as f64,
        ],
    ));
    for z in manager.zombies() {
        let bodies = z.bodies.len() as f64;
        out.push((rank, 3, vec![z.key.node.into(), z.key.agent.into(), bodies]));
    }
    let extra = Arc::new(Mutex::new(Log::default()));
    let refused = manager.add_agent(probe(0, &extra)).is_some();
    out.push((rank, 7, vec![0., number(refused)]));
    let z = Zombie::create(&description(0, AgentKey::new(8, 8), 4)).unwrap();
    out.push((rank, 7, vec![1., number(manager.add_zombie(z))]));
    let spare = LocalHub::new(4);
    let other = Runner::new(spare.join(0).unwrap(), Config::new(0, vec![0])).unwrap();
    let refused = manager.set_communicator(Recorded {
        inner: NodeCommunicator::new(other, 0, LIMIT),
        rank: 0,
        calls: Arc::default(),
    });
    out.push((rank, 7, vec![2., number(refused)]));

    let mut step = 0;
    let mut synchronize = |manager: &mut SynChronoManager<_>, t: f64, out: &mut Rows| {
        step += 1;
        for log in &logs {
            let mut log = log.lock().unwrap();
            (log.step, log.processed) = (step, 0);
        }
        manager.synchronize(t).unwrap();
        flush(out);
        let log = logs[0].lock().unwrap();
        out.push((
            rank,
            4,
            vec![
                t,
                log.updates as f64,
                number(manager.is_ok()),
                manager.next_sync(),
                count(manager),
                log.processed as f64,
            ],
        ));
    };
    for t in [0., 0.005, 0.01] {
        synchronize(&mut manager, t, &mut out);
    }
    assert_eq!(manager.heartbeat(), 0.01);
    manager.set_heartbeat(0.02);
    if rank == 1 {
        manager.add_incoming_messages(vec![
            state(0, AgentKey::new(0, 1), 77.),
            state(2, AgentKey::new(9, 9), 78.),
        ]);
        // A second call adds to the first.
        let more = Payload::Simulation { quit: false };
        manager.add_incoming_messages(vec![message(AgentKey::default(), more)]);
    }
    for t in [0.05, 0.051, 0.06] {
        synchronize(&mut manager, t, &mut out);
    }
    if rank == 2 {
        manager.quit_simulation().unwrap();
        manager.quit_simulation().unwrap();
        out.push((
            rank,
            4,
            vec![
                -1.,
                logs[0].lock().unwrap().updates as f64,
                number(manager.is_ok()),
                manager.next_sync(),
                count(&manager),
                0.,
            ],
        ));
    } else {
        synchronize(&mut manager, 0.08, &mut out);
    }
    // The message of the unknown source (9, 9): once for each agent, and no zombie.
    assert_eq!(manager.skipped(), if rank == 1 { 2 } else { 0 });
    let times = manager.statistics();
    assert!(times.last[2] > 0. && times.total[2] >= times.last[2]);
    if quirks {
        // Without them the tracked state holds its time, which makes the packet of node 1 longer.
        calls.lock().unwrap().push(vec![6.]);
        out.extend(calls.lock().unwrap().iter().map(|c| (rank, 13, c.clone())));
    }
    out
}

/// The rows of the reference in the form of [node]. By default an agent gets
/// each description once, so the second copy goes, with its count in row 4.
/// The tracked vehicle is agent (1, 1): its compiled state loses the time
/// (SetState assigns `time = time` and the decoder does not read it), so the
/// reference writes 0. By default the port gives the time that the agent sent,
/// which is that of agent (1, 2) of the same node. With the quirks the agent
/// sends 0 as the C++ class does, and the record of the MPI calls (row 13) holds.
fn expected(rank: usize, quirks: bool) -> Rows {
    let mut out: Rows = Vec::new();
    let mut removed = [0.; 3];
    for (r, kind, mut v) in rows() {
        if r != rank || kind >= 20 || (kind == 13 && !quirks) {
            continue;
        }
        match kind {
            // SynMPICommunicator::Initialize leaves its flag false: row 12 has that of the base class.
            2 => v.truncate(3),
            5 if !quirks && v[5] == 2. && out.iter().any(|(_, k, w)| *k == 5 && *w == v) => {
                removed[v[1] as usize] += 1.;
                continue;
            }
            4 if v[0] == 0. => v[5] -= removed[1],
            _ => {}
        }
        out.push((r, kind, v));
    }
    // Compared by kind, in the order of each kind.
    let states: Rows = (out.iter())
        .filter(|(_, kind, v)| *kind == 5 && v[5] == 1. && v[2..4] == [1., 2.])
        .cloned()
        .collect();
    for (_, kind, v) in &mut out {
        if *kind == 5 && v[5] == 1. && v[2..4] == [1., 1.] {
            assert_eq!(v[4], 0.);
            let twin = states.iter().find(|(_, _, w)| w[..2] == v[..2]).unwrap();
            v[4] = if quirks { 0. } else { twin.2[4] };
        }
    }
    out.sort_by_key(|(_, kind, _)| *kind);
    out
}

#[test]
fn three_nodes_give_the_run_of_the_compiled_manager() {
    for quirks in [true, false] {
        let hub = LocalHub::new(1024);
        let arrivals = AtomicU32::new(0);
        let got: Vec<Rows> = std::thread::scope(|s| {
            let nodes: Vec<_> = (0..3)
                .map(|rank| {
                    s.spawn({
                        let (hub, arrivals) = (&hub, &arrivals);
                        move || node(hub, rank, arrivals, quirks)
                    })
                })
                .collect();
            nodes.into_iter().map(|n| n.join().unwrap()).collect()
        });
        for (rank, mut got) in got.into_iter().enumerate() {
            got.sort_by_key(|(_, kind, _)| *kind);
            let want = expected(rank, quirks);
            assert_eq!(got, want, "rank {rank}, quirks {quirks}");
            assert!(want.len() > 30);
        }
    }
}

/// A communicator that fails: each call reports what the manager keeps.
struct Broken(Vec<Vec<u8>>);
impl Communicator for Broken {
    fn synchronize(&mut self, _packet: &[u8]) -> Result<Vec<Vec<u8>>, ManagerError> {
        Ok(self.0.clone())
    }
}

#[test]
fn a_bad_packet_is_an_error_that_keeps_the_zombies() {
    let mut m = SynChronoManager::new(0, 2, Some(Broken(vec![vec![1, 2, 3]])));
    assert!(m.add_zombie(Zombie::create(&description(2, AgentKey::new(1, 1), 4)).unwrap()));
    assert!(matches!(m.initialize(), Err(ManagerError::Message(_))));
    assert!(!m.is_initialized() && m.is_ok() && m.zombies().len() == 1);
    assert!(m.synchronize(0.).is_err());
    assert_eq!((m.next_sync(), m.skipped()), (0., 0));
    // An empty packet is a node without a message.
    let mut m = SynChronoManager::new(0, 2, Some(Broken(vec![vec![]])));
    assert!(m.initialize().unwrap() && m.synchronize(0.).unwrap());
    assert!(!m.synchronize(f64::NAN).unwrap());
    assert_eq!(m.next_sync(), 0.01);
}

fn motion(v: &[f64]) -> MovingFrame {
    let at = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
    MovingFrame {
        frame: Frame {
            position: at(0),
            rotation: Quat::new(v[3], v[4], v[5], v[6]),
        },
        velocity: at(7),
        angular_velocity: at(10),
        acceleration: at(13),
        angular_acceleration: at(16),
    }
}

fn numbers(p: &Pose) -> Vec<f64> {
    let parts: [&[f64]; 6] = [&p.pos, &p.rot, &p.pos_dt, &p.rot_dt, &p.pos_dt2, &p.rot_dt2];
    parts.concat()
}

#[test]
fn update_reads_the_state_of_a_vehicle() {
    let rows = rows();
    let mut worst: f64 = 0.;
    let mut seen = 0;
    for (_, _, v) in rows.iter().filter(|r| r.1 == 20) {
        let wheels: Vec<_> = (rows.iter())
            .filter(|(_, kind, w)| *kind == 21 && w[0] == v[0])
            .map(|(_, _, w)| w)
            .collect();
        assert_eq!(wheels.len() as f64, v[2]);
        let motions: Vec<_> = wheels
            .iter()
            .map(|w| WheelMotion {
                spindle: motion(&w[3..22]),
                offset: w[2],
            })
            .collect();
        let state = WheeledState::from_vehicle(v[1], &motion(&v[3..22]), &motions).unwrap();
        assert_eq!((state.time, state.wheels.len()), (v[1], wheels.len()));
        let poses = std::iter::once((&state.chassis, &v[22..]))
            .chain(state.wheels.iter().zip(wheels.iter().map(|w| &w[22..])));
        for (got, want) in poses {
            let got = numbers(got);
            assert_eq!(got.len(), want.len());
            let scale = want.iter().fold(1f64, |m, x| m.max(x.abs()));
            for (a, b) in got.iter().zip(want) {
                worst = worst.max((a - b).abs() / scale);
            }
            seen += 1;
        }
    }
    assert_eq!(seen, 17);
    println!("largest error {worst:e}");
    assert!(worst < TOLERANCE, "{worst:e}");

    let good = motion(&rows.iter().find(|r| r.1 == 20).unwrap().2[3..22]);
    let wheel = |spindle, offset| [WheelMotion { spindle, offset }];
    assert!(WheeledState::from_vehicle(0., &good, &wheel(good, 0.)).is_some());
    let mut bad = good;
    bad.frame.rotation = Quat::new(2., 0., 0., 0.);
    let mut endless = good;
    endless.velocity.x = f64::INFINITY;
    for (time, chassis, spindle, offset) in [
        (f64::NAN, good, good, 0.),
        (0., bad, good, 0.),
        (0., good, bad, 0.),
        (0., endless, good, 0.),
        (0., good, good, f64::NAN),
        (0., good, good, f64::INFINITY),
    ] {
        assert!(WheeledState::from_vehicle(time, &chassis, &wheel(spindle, offset)).is_none());
    }
}

#[test]
fn the_step_statistics_print_as_the_compiled_manager() {
    let rows = text("statistics");
    assert_eq!(rows.len(), 2);
    for row in rows {
        let v: Vec<f64> = row[..8].iter().map(|x| x.parse().unwrap()).collect();
        let s = StepStatistics {
            last: std::array::from_fn(|k| v[2 * k]),
            total: std::array::from_fn(|k| v[2 * k + 1]),
        };
        assert_eq!(s.text().replace('\n', "|"), row[8]);
    }
    let mut s = StepStatistics::default();
    assert!(s.record([1., 2., 3., 4.]) && s.record([0.5, 0., 0., 0.25]));
    assert_eq!(
        (s.last, s.total),
        ([0.5, 0., 0., 0.25], [1.5, 2., 3., 4.25])
    );
    let kept = s;
    for bad in [-1., f64::NAN, f64::INFINITY] {
        assert!(!s.record([0., 0., bad, 0.]));
    }
    assert!(s.record([f64::MAX, 0., 0., 0.]) && !s.record([f64::MAX, 0., 0., 0.]));
    assert_eq!(kept.total[1..], s.total[1..]);
}

#[test]
fn the_data_path_is_a_plain_prefix() {
    let mut paths = DataPaths::default();
    let rows = text("path");
    assert_eq!(rows.len(), 3);
    for (k, row) in rows.iter().enumerate() {
        if k > 0 {
            assert!(paths.set_synchrono_data_path(row[0]));
        }
        assert_eq!(paths.synchrono_data_path(), row[0]);
        assert_eq!(paths.synchrono_data_file(row[1]).unwrap(), row[2]);
    }
}

#[test]
fn the_enumerations_have_the_values_and_names_of_the_header() {
    let rows = text("enum");
    assert_eq!(rows.len(), 4);
    for row in rows {
        let e = match row[0] {
            "message" => SchemaEnum::Message,
            "agent" => SchemaEnum::Agent,
            "terrain" => SchemaEnum::Terrain,
            _ => SchemaEnum::Color,
        };
        let (low, high): (i32, i32) = (row[1].parse().unwrap(), row[2].parse().unwrap());
        assert_eq!(e.values(), low..=high);
        let values: Vec<String> = e.values().map(|v| v.to_string()).collect();
        assert_eq!(values.join(","), row[3]);
        assert_eq!(e.names().join(","), row[4]);
        let names: Vec<&str> = e.values().map(|v| e.name(v)).collect();
        assert_eq!(names.join(","), row[5]);
        assert_eq!(format!("[{}{}]", e.name(-1), e.name(high + 1)), row[6]);
    }
}

#[test]
fn each_class_has_its_union_type() {
    let payload = |name: &str| match name {
        "wheeled_state" => Payload::WheeledState(Default::default()),
        "wheeled_description" => Payload::WheeledDescription(Default::default()),
        "tracked_state" => Payload::TrackedState(Default::default()),
        "tracked_description" => Payload::TrackedDescription(Default::default()),
        "copter_state" => Payload::CopterState(Default::default()),
        "copter_description" => Payload::CopterDescription(Default::default()),
        "environment" => Payload::Environment(Default::default()),
        "environment_description" => Payload::EnvironmentDescription,
        "scm" => Payload::Scm(Default::default()),
        "spat" => Payload::Spat(Default::default()),
        "map" => Payload::Map(Default::default()),
        "approach" => Payload::Approach(Default::default()),
        _ => Payload::Simulation { quit: false },
    };
    let rows = text("trait");
    assert_eq!(rows.len(), 13);
    for row in rows {
        let p = payload(row[0]);
        let want: Vec<u8> = row[1..].iter().map(|v| v.parse().unwrap()).collect();
        assert_eq!(p.agent_type(), want[1], "{}", row[0]);
        assert_eq!(p.terrain_type(), want[2], "{}", row[0]);
        // A class of the message union has its own type; the others travel in an Agent or Terrain message.
        if want[0] != 0 {
            assert_eq!(p.message_type(), want[0], "{}", row[0]);
        }
    }
    // The generated structures start as zeros, the C++ AgentKey() as (-1, -1).
    let row = &text("zero")[0];
    let hex = |b: &[u8]| b.iter().map(|b| format!("{b:02x}")).collect::<String>();
    assert_eq!(hex(&AgentKey::new(0, 0).flatbuffers_key()), row[0]);
    let level = NodeLevel::default();
    let bytes = [
        &level.x.to_le_bytes()[..],
        &level.y.to_le_bytes(),
        &level.level.to_le_bytes(),
    ];
    assert_eq!(hex(&bytes.concat()), row[1]);
}

/// A host that moves the packets itself: the halves of Initialize, Synchronize
/// and QuitSimulation give the zombies, the messages and the poses that the
/// whole calls give over a communicator.
#[test]
fn a_host_can_move_the_packets_itself() {
    use chrono_rs::synchrono::agents::StateAgent;
    use std::{cell::RefCell, rc::Rc};
    let kinds = [0u8, 2];
    let mut agents = Vec::new();
    let mut managers: Vec<_> = (0..2)
        .map(|node| {
            let mut m = SynChronoManager::new(node, 2, Some(Broken(Vec::new())));
            let own = description(kinds[node as usize], AgentKey::default(), 2).payload;
            let agent = Rc::new(RefCell::new(StateAgent::new(own).unwrap()));
            assert_eq!(
                m.add_agent(Box::new(agent.clone())),
                Some(AgentKey::new(node, 1))
            );
            agents.push(agent);
            m
        })
        .collect();
    let mut packets: Vec<_> = managers
        .iter_mut()
        .map(|m| m.description_packet().unwrap())
        .collect();
    for (node, m) in managers.iter_mut().enumerate() {
        // A bad packet beside a good one leaves the manager as it was.
        let bad = [packets[1 - node].clone(), vec![9; 40]];
        assert!(m.finish_initialize(&bad).is_err());
        assert!(!m.is_initialized() && m.zombies().is_empty());
        m.finish_initialize(&packets[1 - node..][..1]).unwrap();
        let z = &m.zombies()[0];
        assert_eq!(
            (z.key, z.bodies.len()),
            (AgentKey::new(1 - node as i32, 1), 3)
        );
    }
    let times = [1.5, 2.5];
    for ((agent, kind), time) in agents.iter().zip(kinds).zip(times) {
        let payload = state(kind, AgentKey::default(), time).payload;
        assert!(agent.borrow_mut().set_state(payload));
    }
    packets = (managers.iter_mut())
        .map(|m| {
            assert!(m.is_due(0.) && !m.is_due(-1e-9));
            m.update_agents();
            m.state_packet().unwrap()
        })
        .collect();
    for (node, m) in managers.iter_mut().enumerate() {
        let other = 1 - node;
        assert!(m.finish_synchronize(&[vec![9; 40]]).is_err());
        assert_eq!(m.next_sync(), 0.);
        m.finish_synchronize(&packets[other..][..1]).unwrap();
        assert_eq!(
            (m.next_sync(), m.is_due(0.005), m.is_due(0.01)),
            (0.01, false, true)
        );
        let source = AgentKey::new(other as i32, 1);
        // The description of Initialize, then the state.
        assert_eq!(m.delivered().len(), 2);
        assert_eq!(m.delivered()[1], state(kinds[other], source, times[other]));
        assert_eq!(m.zombies()[0].state, Some(m.delivered()[1].payload.clone()));
        assert!(m.record_times([0.1, 0.2, 0.3, 0.4]) && !m.record_times([-1., 0., 0., 0.]));
        assert_eq!(m.statistics().last, [0.1, 0.2, 0.3, 0.4]);
        // The next exchange forgets the messages of this one.
        m.finish_synchronize(&packets[other..][..1]).unwrap();
        assert_eq!(m.delivered().len(), 1);
    }
    let quit = managers[0].quit_packet().unwrap().unwrap();
    managers[0].finish_quit();
    managers[1].finish_synchronize(&[quit]).unwrap();
    for m in &managers {
        assert!(!m.is_ok() && m.quit_packet().unwrap().is_none());
    }
}

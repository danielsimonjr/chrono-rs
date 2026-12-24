//! The SynChrono agents through SynChronoManager: an SCM terrain agent that
//! registers the SCM zombie of another node and applies its node levels to
//! its terrain (SynSCMTerrainAgent::RegisterZombie, SetTerrain and the
//! zombie's SynchronizeZombie), the state agents of the copter, tracked and
//! wheeled vehicles, and the process-message callback of SynAgent.
use chrono_rs::synchrono::agents::{
    scm_parameters, CallbackAgent, ScmTerrainAgent, StateAgent, TerrainLevels,
};
use chrono_rs::synchrono::manager::{
    Agent, AgentList, Communicator, ManagerError, SynChronoManager,
};
use chrono_rs::synchrono::messages::{
    encode_buffer, AgentKey, CopterDescription, CopterState, Envelope, NodeLevel, Payload,
    ScmState, TrackedDescription, TrackedState, WheeledDescription,
};
use std::cell::RefCell;
use std::rc::Rc;

/// A communicator that answers each exchange with the next scripted packet.
struct Script(Vec<Vec<Envelope>>);

impl Communicator for Script {
    fn synchronize(&mut self, _packet: &[u8]) -> Result<Vec<Vec<u8>>, ManagerError> {
        let next = if self.0.is_empty() {
            Vec::new()
        } else {
            self.0.remove(0)
        };
        Ok(vec![encode_buffer(&next).unwrap()])
    }
}

const REMOTE: AgentKey = AgentKey::new(1, 1);

fn n(x: i32, y: i32, level: f64) -> NodeLevel {
    NodeLevel { x, y, level }
}

fn scm(source: AgentKey, nodes: Vec<NodeLevel>) -> Envelope {
    Envelope {
        source,
        destination: AgentKey::default(),
        payload: Payload::Scm(ScmState { time: 0.5, nodes }),
    }
}

fn run(terrain: Option<TerrainLevels>, state: Vec<NodeLevel>) -> Rc<RefCell<ScmTerrainAgent>> {
    let agent = Rc::new(RefCell::new(ScmTerrainAgent::new()));
    agent.borrow_mut().set_terrain(terrain);
    let script = Script(vec![vec![scm(REMOTE, vec![])], vec![scm(REMOTE, state)]]);
    let mut manager = SynChronoManager::new(0, 2, Some(script));
    let key = manager.add_agent(Box::new(agent.clone())).unwrap();
    assert_eq!(key, AgentKey::new(0, 1));
    let list: &AgentList = manager.agents();
    assert_eq!(list.len(), 1);
    assert_eq!(list[0].1.key(), key);
    assert_eq!(manager.initialize(), Ok(true));
    assert_eq!(manager.synchronize(0.), Ok(true));
    agent
}

#[test]
fn the_scm_agent_applies_the_levels_of_its_zombies_to_its_terrain() {
    // RegisterZombie hands the terrain to the zombie only when the agent has
    // one; SynchronizeZombie then calls SetModifiedNodes with the levels.
    let start: TerrainLevels = [((0, 0), -0.01), ((4, 2), -0.02)].into();
    let agent = run(Some(start), vec![n(4, 2, -0.05), n(-1, 3, 0.03)]);
    let agent = agent.borrow();
    assert_eq!(
        agent.zombies().iter().copied().collect::<Vec<_>>(),
        [REMOTE]
    );
    let expected: TerrainLevels = [((0, 0), -0.01), ((4, 2), -0.05), ((-1, 3), 0.03)].into();
    assert_eq!(agent.terrain(), Some(&expected));
    // The remote levels are not sent again: only recorded changes are.
    assert!(agent.pending().is_empty());
    assert!(agent.message().nodes.is_empty());
}

#[test]
fn without_a_terrain_the_scm_agent_registers_nothing() {
    let agent = run(None, vec![n(4, 2, -0.05)]);
    assert!(agent.borrow().zombies().is_empty());
    assert_eq!(agent.borrow().terrain(), None);
}

#[test]
fn process_message_ignores_other_sources_kinds_and_bad_levels() {
    let mut agent = ScmTerrainAgent::new();
    // A zombie registered before a terrain is set is not kept (C++: `if (m_terrain)`).
    agent.register_zombie(REMOTE);
    assert!(agent.zombies().is_empty());
    agent.set_terrain(Some(TerrainLevels::new()));
    agent.register_zombie(REMOTE);
    agent.process_message(&scm(AgentKey::new(3, 1), vec![n(1, 1, 0.1)]));
    agent.process_message(&scm(REMOTE, vec![n(1, 1, 0.1), n(2, 2, f64::NAN)]));
    agent.process_message(&Envelope {
        source: REMOTE,
        destination: AgentKey::default(),
        payload: Payload::Simulation { quit: false },
    });
    assert_eq!(agent.terrain(), Some(&TerrainLevels::new()));
    agent.process_message(&scm(REMOTE, vec![n(1, 1, 0.1)]));
    assert_eq!(agent.terrain().unwrap()[&(1, 1)], 0.1);
    // SetTerrain(None) detaches the terrain; the registered zombies stay.
    agent.set_terrain(None);
    agent.process_message(&scm(REMOTE, vec![n(1, 1, 0.2)]));
    assert_eq!(agent.terrain(), None);
    assert_eq!(agent.zombies().len(), 1);
}

#[test]
fn the_scm_agent_sends_its_recorded_nodes_with_its_key() {
    // Update, GatherMessages, GatherDescriptionMessages and SetKey.
    let mut agent = ScmTerrainAgent::new();
    assert_eq!(agent.key(), AgentKey::new(0, 0));
    agent.set_key(AgentKey::new(2, 3));
    assert!(agent.record(&[n(5, 1, -0.2), n(-3, 0, -0.1)]));
    agent.update();
    let mut out = Vec::new();
    agent.gather_description_messages(&mut out);
    agent.gather_messages(&mut out);
    assert_eq!(out.len(), 2);
    assert!(out.iter().all(|m| m.source == AgentKey::new(2, 3)));
    assert_eq!(
        out[1].payload,
        Payload::Scm(ScmState {
            time: 0.,
            nodes: vec![n(-3, 0, -0.1), n(5, 1, -0.2)]
        })
    );
    assert!(agent.pending().is_empty());
}

#[test]
fn state_agents_of_the_copter_and_tracked_vehicle_send_their_messages() {
    // SynCopterAgent and SynTrackedVehicleAgent: SetKey, Update (set_state),
    // GatherMessages and GatherDescriptionMessages.
    let mut copter = StateAgent::new(Payload::CopterDescription(CopterDescription {
        num_props: 6,
        ..Default::default()
    }))
    .unwrap();
    let mut tracked = StateAgent::new(Payload::TrackedDescription(TrackedDescription {
        json: "M113.json".into(),
        ..Default::default()
    }))
    .unwrap();
    copter.set_key(AgentKey::new(1, 2));
    tracked.set_key(AgentKey::new(1, 3));
    assert!(!copter.set_state(Payload::TrackedState(TrackedState::default())));
    assert!(copter.set_state(Payload::CopterState(CopterState {
        time: 0.25,
        ..Default::default()
    })));
    tracked.update();
    let mut out = Vec::new();
    for agent in [&mut copter as &mut dyn Agent, &mut tracked] {
        agent.gather_description_messages(&mut out);
        agent.gather_messages(&mut out);
    }
    let sources: Vec<_> = out.iter().map(|m| m.source).collect();
    assert_eq!(
        sources,
        [
            AgentKey::new(1, 2),
            AgentKey::new(1, 2),
            AgentKey::new(1, 3),
            AgentKey::new(1, 3)
        ]
    );
    assert!(matches!(&out[1].payload, Payload::CopterState(s) if s.time == 0.25));
    assert!(matches!(&out[2].payload, Payload::TrackedDescription(d) if d.json == "M113.json"));
    assert_eq!(
        out[3].payload,
        Payload::TrackedState(TrackedState::default())
    );
    assert!(StateAgent::new(Payload::Scm(ScmState::default())).is_none());
}

#[test]
fn the_process_message_callback_runs_after_the_agent() {
    // SynAgent::SetProcessMessageCallback and ProcessMessage.
    let seen = Rc::new(RefCell::new(Vec::new()));
    let mut terrain = ScmTerrainAgent::new();
    terrain.set_terrain(Some(TerrainLevels::new()));
    terrain.register_zombie(REMOTE);
    let mut agent = CallbackAgent::new(terrain);
    agent.process_message(&scm(REMOTE, vec![n(0, 1, 0.5)]));
    let log = seen.clone();
    agent.set_process_message_callback(Some(Box::new(move |m: &Envelope| {
        log.borrow_mut().push(m.source)
    })));
    agent.process_message(&scm(REMOTE, vec![n(0, 1, 0.7)]));
    assert_eq!(*seen.borrow(), [REMOTE]);
    assert_eq!(agent.agent().terrain().unwrap()[&(0, 1)], 0.7);
    agent.set_process_message_callback(None);
    agent.process_message(&scm(REMOTE, vec![]));
    assert_eq!(seen.borrow().len(), 1);
    // The other calls reach the agent.
    agent.set_key(AgentKey::new(0, 4));
    assert_eq!(agent.agent_mut().key(), AgentKey::new(0, 4));
    let wheeled =
        StateAgent::new(Payload::WheeledDescription(WheeledDescription::default())).unwrap();
    assert_eq!(CallbackAgent::new(wheeled).key(), AgentKey::new(0, 0));
}

#[test]
fn scm_parameters_keep_the_elastic_stiffness_above_kphi() {
    // SCMParameters::SetParameters and the presets, SetSoilParametersFromStruct.
    assert_eq!(
        scm_parameters::new(3e6, 1., 1.2, 2., 25., 0.02, 1e6, 5.).elastic,
        3e6
    );
    assert_eq!(
        scm_parameters::new(3e6, 1., 1.2, 2., 25., 0.02, 5e6, 5.).elastic,
        5e6
    );
    assert_eq!(scm_parameters::soft().elastic, 4e7);
    assert_eq!(scm_parameters::mid().k_phi, 2e6);
    assert_eq!(scm_parameters::hard().cohesion, 1.3e3);
}

#[test]
fn set_zombie_visualization_files_from_json_fills_the_description() {
    // SynTrackedVehicleAgent::SetZombieVisualizationFilesFromJSON forwards to
    // its description; a copter agent has none to fill.
    let text = r#"{"Name": "M113", "Type": "Vehicle", "Template": "TrackedVehicle",
      "Zombie": {"Chassis Visualization File": "c.obj", "Track Shoe Visualization File": "s.obj",
        "Left Sprocket Visualization File": "ls.obj", "Right Sprocket Visualization File": "rs.obj",
        "Left Idler Visualization File": "li.obj", "Right Idler Visualization File": "ri.obj",
        "Left Road Wheel Visualization File": "lw.obj", "Right Road Wheel Visualization File": "rw.obj",
        "Number of Track Shoes": 127, "Number of Sprockets": 2, "Number of Idlers": 2, "Number of Road Wheels": 10}}"#;
    let mut tracked =
        StateAgent::new(Payload::TrackedDescription(TrackedDescription::default())).unwrap();
    assert!(tracked.set_zombie_visualization_files_from_json(text));
    let Payload::TrackedDescription(d) = tracked.description() else {
        panic!()
    };
    assert_eq!(
        (d.chassis_vis_file.as_str(), d.num_track_shoes, d.num_idlers),
        ("c.obj", 127, 2)
    );
    let before = tracked.clone();
    assert!(!tracked.set_zombie_visualization_files_from_json("{}"));
    assert_eq!(tracked, before);
    let mut copter =
        StateAgent::new(Payload::CopterDescription(CopterDescription::default())).unwrap();
    assert!(!copter.set_zombie_visualization_files_from_json(text));
}

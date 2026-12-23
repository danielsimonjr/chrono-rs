//! SynChronoManager over the group transport: two nodes, each with one agent.
//! The nodes exchange descriptions, create zombies, follow the heartbeat and
//! stop together on a quit message.
use chrono_rs::net::{Config, LocalHub, Runner};
use chrono_rs::synchrono::manager::{
    Agent, Communicator, ManagerError, NodeCommunicator, SynChronoManager, Zombie, ZombieKind,
};
use chrono_rs::synchrono::messages::{
    AgentKey, Envelope, Payload, WheeledDescription, WheeledState,
};
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

#[derive(Default)]
struct Seen {
    descriptions: usize,
    states: usize,
    registered: Vec<AgentKey>,
    last_x: f64,
}

struct Car {
    key: AgentKey,
    steps: u32,
    seen: Arc<Mutex<Seen>>,
}

impl Agent for Car {
    fn set_key(&mut self, key: AgentKey) {
        self.key = key;
    }
    fn key(&self) -> AgentKey {
        self.key
    }
    fn update(&mut self) {
        self.steps += 1;
    }
    fn gather_messages(&mut self, out: &mut Vec<Envelope>) {
        let mut state = WheeledState {
            time: f64::from(self.steps) * 0.01,
            ..Default::default()
        };
        state.chassis.pos = [
            f64::from(self.key.node) * 100. + f64::from(self.steps),
            0.,
            0.,
        ];
        out.push(Envelope {
            source: self.key,
            destination: AgentKey::default(),
            payload: Payload::WheeledState(state),
        });
    }
    fn gather_description_messages(&mut self, out: &mut Vec<Envelope>) {
        out.push(Envelope {
            source: self.key,
            destination: AgentKey::default(),
            payload: Payload::WheeledDescription(WheeledDescription {
                chassis_vis_file: format!("chassis{}.obj", self.key.node),
                num_wheels: 4,
                ..Default::default()
            }),
        });
    }
    fn process_message(&mut self, message: &Envelope) {
        let mut seen = self.seen.lock().unwrap();
        match &message.payload {
            Payload::WheeledDescription(_) => seen.descriptions += 1,
            Payload::WheeledState(s) => {
                seen.states += 1;
                seen.last_x = s.chassis.pos[0];
            }
            _ => {}
        }
    }
    fn register_zombie(&mut self, zombie: AgentKey) {
        self.seen.lock().unwrap().registered.push(zombie);
    }
}

struct Outcome {
    seen: Seen,
    zombie: Option<Zombie>,
    ok_before_quit: bool,
    ok_after: bool,
    synced: usize,
    skipped: usize,
}

/// The count of nodes that have ended their rounds. A node that waits more than the 20 s timeout of the communicator
/// for the other one fails instead of hanging.
#[derive(Default)]
struct Ended(Mutex<u32>, Condvar);

impl Ended {
    fn arrive(&self) {
        let mut count = self.0.lock().unwrap();
        *count += 1;
        self.1.notify_all();
        let (count, wait) = self
            .1
            .wait_timeout_while(count, Duration::from_secs(20), |c| *c < 2)
            .unwrap();
        assert!(
            !wait.timed_out(),
            "the other node ended {} rounds",
            *count - 1
        );
    }
}

fn node(hub: &LocalHub, rank: u32, quitter: bool, ended: &Ended) -> Outcome {
    let link = hub.join(rank).unwrap();
    let runner = Runner::new(link, Config::new(rank, vec![0, 1])).unwrap();
    let communicator = NodeCommunicator::new(runner, rank, Duration::from_secs(20));
    let seen = Arc::new(Mutex::new(Seen::default()));
    let mut manager = SynChronoManager::new(rank as i32, 2, Some(communicator));
    let key = manager
        .add_agent(Box::new(Car {
            key: AgentKey::default(),
            steps: 0,
            seen: seen.clone(),
        }))
        .unwrap();
    assert_eq!(key, AgentKey::new(rank as i32, 1));
    assert!(manager.initialize().unwrap());
    assert!(manager.is_initialized() && manager.is_ok());
    // No agent or zombie can join after the handshake.
    assert!(manager
        .add_agent(Box::new(Car {
            key,
            steps: 0,
            seen: seen.clone()
        }))
        .is_none());
    let mut synced = 0;
    // 0.0 .. 0.099 in steps of 0.0025: the heartbeat of 0.01 s runs ten exchanges.
    for i in 0..40 {
        if manager.synchronize(f64::from(i) * 0.0025).unwrap() {
            synced += 1;
        }
    }
    let ok_before_quit = manager.is_ok();
    // The quit message is one collective round: the other node joins it with its next synchronize.
    if quitter {
        manager.quit_simulation().unwrap();
        // A second call does nothing: the message goes once.
        manager.quit_simulation().unwrap();
    } else {
        manager.synchronize(10.).unwrap();
    }
    // Keep the link until the other node has ended its last round too, instead of for a fixed time.
    ended.arrive();
    let other = AgentKey::new(1 - rank as i32, 1);
    let outcome = Outcome {
        zombie: manager.zombie(other).cloned(),
        ok_before_quit,
        ok_after: manager.is_ok(),
        synced,
        skipped: manager.skipped(),
        seen: std::mem::take(&mut *seen.lock().unwrap()),
    };
    outcome
}

#[test]
fn two_nodes_create_zombies_follow_the_heartbeat_and_quit_together() {
    let hub = LocalHub::new(1024);
    let ended = Arc::new(Ended::default());
    let handles: Vec<_> = (0..2u32)
        .map(|rank| {
            let hub = hub.clone();
            let ended = ended.clone();
            std::thread::spawn(move || node(&hub, rank, rank == 0, &ended))
        })
        .collect();
    let out: Vec<Outcome> = handles.into_iter().map(|h| h.join().unwrap()).collect();
    for (rank, o) in out.iter().enumerate() {
        let other = 1 - rank as i32;
        // The zombie comes from the description of the other node.
        let zombie = o.zombie.as_ref().expect("zombie");
        assert_eq!(zombie.kind, ZombieKind::Wheeled);
        assert_eq!(zombie.key, AgentKey::new(other, 1));
        match &zombie.description {
            Payload::WheeledDescription(d) => {
                assert_eq!(d.chassis_vis_file, format!("chassis{other}.obj"));
                assert_eq!(d.num_wheels, 4);
            }
            p => panic!("{p:?}"),
        }
        // Ten heartbeats at 0.0025 s steps: times 0, 0.01, ..., 0.09.
        assert_eq!(o.synced, 10);
        // The last state is the one of the tenth update of the other node.
        match &zombie.state {
            Some(Payload::WheeledState(s)) => {
                assert_eq!(s.chassis.pos[0], f64::from(other) * 100. + 10.);
                assert_eq!(s.time.to_bits(), (10.0f64 * 0.01).to_bits());
            }
            p => panic!("{p:?}"),
        }
        // The description stays in the inbox, so the first synchronize delivers it (C++ erases from a copy).
        assert_eq!(o.seen.descriptions, 1);
        assert_eq!(o.seen.states, 10);
        assert_eq!(o.seen.last_x, f64::from(other) * 100. + 10.);
        assert_eq!(o.seen.registered, vec![AgentKey::new(other, 1)]);
        assert_eq!(o.skipped, 0);
        assert!(o.ok_before_quit);
        assert!(!o.ok_after, "node {rank} did not stop");
    }
}

struct Echo(Vec<Vec<u8>>);

impl Communicator for Echo {
    fn synchronize(&mut self, _packet: &[u8]) -> Result<Vec<Vec<u8>>, ManagerError> {
        Ok(self.0.clone())
    }
}

#[test]
fn the_factory_refuses_a_state_and_the_manager_skips_unknown_sources() {
    let state = Envelope {
        source: AgentKey::new(3, 1),
        destination: AgentKey::default(),
        payload: Payload::WheeledState(WheeledState::default()),
    };
    assert_eq!(Zombie::create(&state), Err(ManagerError::Unsupported));
    let packet = chrono_rs::synchrono::messages::encode_buffer(&[state]).unwrap();
    let seen = Arc::new(Mutex::new(Seen::default()));
    let mut manager = SynChronoManager::new(0, 2, Some(Echo(vec![packet.clone(), packet])));
    manager
        .add_agent(Box::new(Car {
            key: AgentKey::default(),
            steps: 0,
            seen,
        }))
        .unwrap();
    // The first exchange carries states only, so no zombie is made.
    assert!(manager.initialize().unwrap());
    assert!(manager.zombies().is_empty());
    // The message of the zombie that does not exist is counted and skipped.
    assert!(manager.synchronize(0.).unwrap());
    assert_eq!(manager.skipped(), 4);
    // Before the next heartbeat nothing happens.
    assert!(!manager.synchronize(0.005).unwrap());
    assert!(manager.synchronize(0.01).unwrap());
    // A manager without a communicator does not initialize.
    let mut bare: SynChronoManager<Echo> = SynChronoManager::new(0, 1, None);
    assert!(!bare.initialize().unwrap());
    assert!(!bare.synchronize(0.).unwrap());
}

//! SynChronoManager over a communicator that gathers packets from every node.
//!
//! The manager keeps the agents of this node, the zombies that stand for the
//! agents of other nodes, and the heartbeat. `initialize` follows
//! SynChronoManager::Initialize (descriptions are exchanged, zombies are
//! created by [Zombie::create], the counterpart of SynAgentFactory::CreateAgent).
//! `synchronize` follows SynChronoManager::Synchronize (update, gather, exchange,
//! distribute). A [Communicator] replaces SynMPICommunicator: it sends one
//! packet and returns the packets of the other nodes in rank order.
//! Two behaviours of the C++ code stay as they are. The descriptions of the
//! first exchange stay in the inbox of each agent, because
//! CreateAgentsFromDescriptions erases from a copy. The first `synchronize`
//! therefore delivers them to `process_message` (`initialize` does not call it).
//! A message from an unknown source is skipped and counted.
use super::messages::{decode_buffer, encode_buffer, AgentKey, Envelope, MessageError, Payload};

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ManagerError {
    /// A received packet is not a valid SynFlatBuffers buffer.
    Message(MessageError),
    /// The messages cannot be written as a buffer.
    Encode,
    /// The manager has no communicator.
    NoCommunicator,
    /// The communicator failed.
    Exchange(String),
    /// SynAgentFactory::CreateAgent does not support the message.
    Unsupported,
}

/// SynAgent: what the manager calls on an agent of this node.
pub trait Agent {
    /// The manager sets the key when it adds the agent.
    fn set_key(&mut self, key: AgentKey);
    /// SynAgent::Update.
    fn update(&mut self) {}
    /// SynAgent::GatherMessages: the state messages of this step.
    fn gather_messages(&mut self, out: &mut Vec<Envelope>);
    /// SynAgent::GatherDescriptionMessages.
    fn gather_description_messages(&mut self, out: &mut Vec<Envelope>);
    /// SynAgent::ProcessMessage, with the message of a zombie.
    fn process_message(&mut self, _message: &Envelope) {}
    /// SynAgent::RegisterZombie.
    fn register_zombie(&mut self, _zombie: AgentKey) {}
}

/// SynMPICommunicator::Synchronize: send one packet to the other nodes and
/// return their packets in rank order.
pub trait Communicator {
    fn synchronize(&mut self, packet: &[u8]) -> Result<Vec<Vec<u8>>, ManagerError>;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ZombieKind {
    Wheeled,
    Tracked,
    Copter,
    Scm,
    Environment,
}

/// The stand-in for an agent of another node, made from its description.
#[derive(Clone, Debug, PartialEq)]
pub struct Zombie {
    pub key: AgentKey,
    pub kind: ZombieKind,
    pub description: Payload,
    /// The last state message of a matching kind (SynchronizeZombie).
    pub state: Option<Payload>,
}

impl Zombie {
    /// SynAgentFactory::CreateAgent.
    pub fn create(description: &Envelope) -> Result<Self, ManagerError> {
        let kind = match &description.payload {
            Payload::WheeledDescription(_) => ZombieKind::Wheeled,
            Payload::TrackedDescription(_) => ZombieKind::Tracked,
            Payload::CopterDescription(_) => ZombieKind::Copter,
            Payload::Scm(_) => ZombieKind::Scm,
            Payload::Environment(_) | Payload::EnvironmentDescription => ZombieKind::Environment,
            _ => return Err(ManagerError::Unsupported),
        };
        Ok(Self {
            key: description.source,
            kind,
            description: description.payload.clone(),
            state: None,
        })
    }

    /// SynchronizeZombie: only a state message of the kind of the zombie
    /// changes it.
    pub fn synchronize(&mut self, message: &Envelope) {
        let matches = matches!(
            (self.kind, &message.payload),
            (ZombieKind::Wheeled, Payload::WheeledState(_))
                | (ZombieKind::Tracked, Payload::TrackedState(_))
                | (ZombieKind::Copter, Payload::CopterState(_))
                | (ZombieKind::Scm, Payload::Scm(_))
                | (ZombieKind::Environment, Payload::Environment(_))
        );
        if matches {
            self.state = Some(message.payload.clone());
        }
    }
}

pub struct SynChronoManager<C: Communicator> {
    node_id: i32,
    num_nodes: i32,
    heartbeat: f64,
    next_sync: f64,
    communicator: Option<C>,
    managed: i32,
    initialized: bool,
    ok: bool,
    agents: Vec<(AgentKey, Box<dyn Agent>)>,
    zombies: Vec<Zombie>,
    inbox: Vec<(AgentKey, Vec<Envelope>)>,
    skipped: usize,
}

impl<C: Communicator> SynChronoManager<C> {
    /// The heartbeat is 0.01 s, as in the C++ constructor.
    pub fn new(node_id: i32, num_nodes: i32, communicator: Option<C>) -> Self {
        Self {
            node_id,
            num_nodes,
            heartbeat: 1e-2,
            next_sync: 0.,
            communicator,
            managed: 0,
            initialized: false,
            ok: true,
            agents: Vec::new(),
            zombies: Vec::new(),
            inbox: Vec::new(),
            skipped: 0,
        }
    }

    pub fn node_id(&self) -> i32 {
        self.node_id
    }

    pub fn num_nodes(&self) -> i32 {
        self.num_nodes
    }

    pub fn heartbeat(&self) -> f64 {
        self.heartbeat
    }

    pub fn set_heartbeat(&mut self, heartbeat: f64) {
        self.heartbeat = heartbeat;
    }

    /// False after a quit message arrived or `quit_simulation` ran.
    pub fn is_ok(&self) -> bool {
        self.ok
    }

    pub fn is_initialized(&self) -> bool {
        self.initialized
    }

    /// The number of messages that named a source without a zombie.
    pub fn skipped(&self) -> usize {
        self.skipped
    }

    pub fn zombie(&self, key: AgentKey) -> Option<&Zombie> {
        self.zombies.iter().find(|z| z.key == key)
    }

    pub fn zombies(&self) -> &[Zombie] {
        &self.zombies
    }

    /// AddAgent: refused after `initialize`. The key is (node id, 1-based count).
    pub fn add_agent(&mut self, mut agent: Box<dyn Agent>) -> Option<AgentKey> {
        if self.initialized {
            return None;
        }
        self.managed += 1;
        let key = AgentKey::new(self.node_id, self.managed);
        agent.set_key(key);
        self.agents.retain(|(k, _)| *k != key);
        self.agents.push((key, agent));
        self.agents.sort_by_key(|(k, _)| k.pairing());
        Some(key)
    }

    /// AddZombie: refused after `initialize`.
    pub fn add_zombie(&mut self, zombie: Zombie) -> bool {
        if self.initialized {
            return false;
        }
        self.insert_zombie(zombie);
        true
    }

    fn insert_zombie(&mut self, zombie: Zombie) {
        match self.zombies.iter_mut().find(|z| z.key == zombie.key) {
            Some(slot) => *slot = zombie,
            None => self.zombies.push(zombie),
        }
        self.zombies.sort_by_key(|z| z.key.pairing());
    }

    /// SetCommunicator: refused after `initialize`.
    pub fn set_communicator(&mut self, communicator: C) -> bool {
        if self.initialized {
            return false;
        }
        self.communicator = Some(communicator);
        true
    }

    fn exchange(&mut self, outgoing: &[Envelope]) -> Result<Vec<Envelope>, ManagerError> {
        let packet = if outgoing.is_empty() {
            Vec::new()
        } else {
            encode_buffer(outgoing).ok_or(ManagerError::Encode)?
        };
        let communicator = self
            .communicator
            .as_mut()
            .ok_or(ManagerError::NoCommunicator)?;
        let mut incoming = Vec::new();
        for data in communicator.synchronize(&packet)? {
            if !data.is_empty() {
                incoming.extend(decode_buffer(&data).map_err(ManagerError::Message)?);
            }
        }
        Ok(incoming)
    }

    /// ProcessReceivedMessages: a simulation message sets `is_ok`, every
    /// other message goes to the inbox of every agent of this node.
    fn receive(&mut self, messages: Vec<Envelope>) {
        for message in messages {
            if let Payload::Simulation { quit } = message.payload {
                self.ok = !quit;
                continue;
            }
            for (key, _) in &self.agents {
                match self.inbox.iter_mut().find(|(k, _)| k == key) {
                    Some((_, list)) => list.push(message.clone()),
                    None => self.inbox.push((*key, vec![message.clone()])),
                }
            }
        }
    }

    /// Initialize: exchange the descriptions and create the zombies. Returns
    /// false when no communicator is set.
    pub fn initialize(&mut self) -> Result<bool, ManagerError> {
        if self.communicator.is_none() {
            return Ok(false);
        }
        let mut descriptions = Vec::new();
        for (_, agent) in &mut self.agents {
            agent.gather_description_messages(&mut descriptions);
        }
        let incoming = self.exchange(&descriptions)?;
        self.receive(incoming);
        // CreateAgentsFromDescriptions: a message that the factory refuses is skipped.
        let work: Vec<(AgentKey, Vec<Envelope>)> = self.inbox.clone();
        for (to, messages) in work {
            for message in messages {
                if self.zombie(message.source).is_none() {
                    match Zombie::create(&message) {
                        Ok(zombie) => self.insert_zombie(zombie),
                        Err(_) => continue,
                    }
                }
                if let Some((_, agent)) = self.agents.iter_mut().find(|(k, _)| *k == to) {
                    agent.register_zombie(message.source);
                }
            }
        }
        self.initialized = true;
        Ok(true)
    }

    /// Synchronize: does nothing before the next heartbeat. Returns true
    /// when it ran an exchange.
    pub fn synchronize(&mut self, time: f64) -> Result<bool, ManagerError> {
        if self.communicator.is_none() || time < self.next_sync {
            return Ok(false);
        }
        let mut outgoing = Vec::new();
        for (_, agent) in &mut self.agents {
            agent.update();
        }
        for (_, agent) in &mut self.agents {
            agent.gather_messages(&mut outgoing);
        }
        let incoming = self.exchange(&outgoing)?;
        self.receive(incoming);
        // DistributeMessages
        for (to, messages) in &self.inbox {
            for message in messages {
                let Some(zombie) = self.zombies.iter_mut().find(|z| z.key == message.source) else {
                    self.skipped += 1;
                    continue;
                };
                zombie.synchronize(message);
                if let Some((_, agent)) = self.agents.iter_mut().find(|(k, _)| k == to) {
                    agent.process_message(message);
                }
            }
        }
        self.inbox.clear();
        self.next_sync += self.heartbeat;
        Ok(true)
    }

    /// QuitSimulation: send the quit message once.
    pub fn quit_simulation(&mut self) -> Result<(), ManagerError> {
        if self.ok && self.communicator.is_some() {
            let quit = Envelope {
                source: AgentKey::default(),
                destination: AgentKey::default(),
                payload: Payload::Simulation { quit: true },
            };
            self.exchange(&[quit])?;
            self.ok = false;
        }
        Ok(())
    }
}

#[cfg(not(target_arch = "wasm32"))]
mod native {
    use super::{Communicator, ManagerError};
    use crate::net::{Link, PeerId, Runner};
    use std::time::Duration;

    /// A [Communicator] over a [Runner]: one all-gather round for each call.
    pub struct NodeCommunicator<L: Link> {
        runner: Runner<L>,
        local: PeerId,
        limit: Duration,
    }

    impl<L: Link> NodeCommunicator<L> {
        pub fn new(runner: Runner<L>, local: PeerId, limit: Duration) -> Self {
            Self {
                runner,
                local,
                limit,
            }
        }
    }

    impl<L: Link> Communicator for NodeCommunicator<L> {
        fn synchronize(&mut self, packet: &[u8]) -> Result<Vec<Vec<u8>>, ManagerError> {
            let round = self
                .runner
                .all_gather(packet, self.limit)
                .map_err(|e| ManagerError::Exchange(format!("{e:?}")))?;
            Ok(round
                .packets
                .into_iter()
                .filter(|(rank, _)| *rank != self.local)
                .map(|(_, data)| data)
                .collect())
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
pub use native::NodeCommunicator;

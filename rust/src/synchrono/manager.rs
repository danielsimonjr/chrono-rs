//! SynChronoManager over a communicator that gathers packets from every node.
//!
//! The manager keeps the agents of this node, the zombies that stand for the
//! agents of other nodes, and the heartbeat. `initialize` follows
//! SynChronoManager::Initialize (descriptions are exchanged, zombies are
//! created by [Zombie::create], the counterpart of SynAgentFactory::CreateAgent).
//! `synchronize` follows SynChronoManager::Synchronize (update, gather, exchange,
//! distribute). A [Communicator] replaces SynMPICommunicator: it sends one
//! packet and returns the packets of the other nodes in rank order.
//! A host that cannot block (a page) runs the same steps itself:
//! [SynChronoManager::description_packet], an exchange of its own, then
//! [SynChronoManager::finish_initialize]; and at a heartbeat
//! [SynChronoManager::update_agents], [SynChronoManager::state_packet], the
//! exchange and [SynChronoManager::finish_synchronize].
//!
//! The descriptions of the first exchange stay for the first `synchronize`,
//! which delivers them to `process_message` (`initialize` does not call it),
//! because CreateAgentsFromDescriptions erases from a copy. The compiled
//! library delivers them twice: `Initialize` does not reset the communicator
//! (SynChronoManager.cpp:128), so the next exchange gives its first messages
//! again; [SynChronoManager::set_compiled_quirks] keeps that. A message from
//! an unknown source is skipped and counted.
use super::gauge::StepClock;
pub use super::gauge::StepStatistics;
use super::messages::{decode_buffer, encode_buffer, AgentKey, Envelope, MessageError, Payload};
pub use super::zombie::{Zombie, ZombieBudget, ZombieKind};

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
    /// A description with a negative or too large count, or one whose zombie
    /// would pass the budget of the zombie set ([ZombieBudget]).
    InvalidDescription,
}

/// SynAgent: what the manager calls on an agent of this node.
/// SynAgentList: the agents of a node with their keys, in the order of the
/// C++ map (unique id).
pub type AgentList = Vec<(AgentKey, Box<dyn Agent>)>;

/// The key of an agent before the manager sets it: SynAgent(AgentKey agent_key
/// = {0, 0}) (SynAgent.h:45). Its messages carry the default key (-1, -1)
/// until SetKey, as the C++ messages are built with AgentKey().
pub const AGENT_START_KEY: AgentKey = AgentKey::new(0, 0);

pub trait Agent {
    /// SynAgent::SetKey: the manager sets the key when it adds the agent; the
    /// messages of the agent carry it from then on.
    fn set_key(&mut self, key: AgentKey);
    /// SynAgent::GetKey: [AGENT_START_KEY] until [Agent::set_key].
    fn key(&self) -> AgentKey;
    /// SynAgent::GetID: the agent number of the key.
    fn id(&self) -> i32 {
        self.key().agent
    }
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
    /// SynCommunicator::Initialize, which [SynChronoManager::initialize]
    /// calls first.
    fn initialize(&mut self) -> Result<(), ManagerError> {
        Ok(())
    }
    fn synchronize(&mut self, packet: &[u8]) -> Result<Vec<Vec<u8>>, ManagerError>;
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
    agents: AgentList,
    zombies: Vec<Zombie>,
    /// SynCommunicator::m_initialized.
    connected: bool,
    /// SynCommunicator::m_incoming_messages: what waits for the next exchange.
    incoming: Vec<Envelope>,
    /// The messages for every agent of this node; C++ keeps a copy per agent.
    inbox: Vec<Envelope>,
    delivered: Vec<Envelope>,
    skipped: usize,
    statistics: StepStatistics,
    compiled_quirks: bool,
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
            connected: false,
            incoming: Vec::new(),
            inbox: Vec::new(),
            delivered: Vec::new(),
            skipped: 0,
            statistics: StepStatistics::default(),
            compiled_quirks: false,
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

    /// Whether [Self::initialize] or [Self::description_packet] has
    /// initialized the communicator.
    pub fn is_communicator_initialized(&self) -> bool {
        self.connected
    }

    /// The simulation time of the next exchange, in seconds.
    pub fn next_sync(&self) -> f64 {
        self.next_sync
    }

    /// Deliver the messages of the first exchange twice, as the compiled
    /// library does. Off by default.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// SynCommunicator::AddIncomingMessages: messages that the next exchange
    /// handles before those of the other nodes.
    pub fn add_incoming_messages(&mut self, messages: Vec<Envelope>) {
        self.incoming.extend(messages);
    }

    /// The messages of the last [Self::synchronize] that each agent of this
    /// node processed, in order.
    pub fn delivered(&self) -> &[Envelope] {
        &self.delivered
    }

    /// The times of the last exchange and their sums.
    pub fn statistics(&self) -> &StepStatistics {
        &self.statistics
    }

    /// Add the times of an exchange that a host ran itself. False and no
    /// change for a time that is negative or not finite.
    pub fn record_times(&mut self, times: [f64; 4]) -> bool {
        self.statistics.record(times)
    }

    pub fn zombie(&self, key: AgentKey) -> Option<&Zombie> {
        self.zombies.iter().find(|z| z.key == key)
    }

    pub fn agents(&self) -> &AgentList {
        &self.agents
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

    fn packet(messages: &[Envelope]) -> Result<Vec<u8>, ManagerError> {
        if messages.is_empty() {
            return Ok(Vec::new());
        }
        encode_buffer(messages).ok_or(ManagerError::Encode)
    }

    fn exchange(&mut self, packet: &[u8]) -> Result<Vec<Vec<u8>>, ManagerError> {
        let communicator = self.communicator.as_mut();
        (communicator.ok_or(ManagerError::NoCommunicator)?).synchronize(packet)
    }

    /// ProcessReceivedMessages: a simulation message sets `is_ok`, every
    /// other message goes to every agent of this node. An error for a packet
    /// that cannot be read changes nothing. `keep` leaves the messages in the
    /// communicator.
    fn receive(&mut self, packets: &[Vec<u8>], keep: bool) -> Result<(), ManagerError> {
        let mut read = Vec::new();
        for data in packets.iter().filter(|data| !data.is_empty()) {
            read.extend(decode_buffer(data).map_err(ManagerError::Message)?);
        }
        self.incoming.extend(read);
        let messages = if keep {
            self.incoming.clone()
        } else {
            std::mem::take(&mut self.incoming)
        };
        for message in messages {
            if let Payload::Simulation { quit } = message.payload {
                self.ok = !quit;
            } else if !self.agents.is_empty() {
                self.inbox.push(message);
            }
        }
        Ok(())
    }

    /// Initialize: exchange the descriptions and create the zombies. Returns
    /// false when no communicator is set.
    pub fn initialize(&mut self) -> Result<bool, ManagerError> {
        let Some(communicator) = self.communicator.as_mut() else {
            return Ok(false);
        };
        communicator.initialize()?;
        let packet = self.description_packet()?;
        let packets = self.exchange(&packet)?;
        self.finish_initialize(&packets)?;
        Ok(true)
    }

    /// The first half of [Self::initialize] for a host that exchanges the
    /// packets itself: the descriptions of the agents of this node.
    pub fn description_packet(&mut self) -> Result<Vec<u8>, ManagerError> {
        self.connected = true;
        let mut descriptions = Vec::new();
        for (_, agent) in &mut self.agents {
            agent.gather_description_messages(&mut descriptions);
        }
        Self::packet(&descriptions)
    }

    /// The second half of [Self::initialize]: the packets of the other nodes
    /// in rank order. CreateAgentsFromDescriptions: a message that the factory
    /// refuses is skipped, and so is a zombie that would pass the budget of
    /// the set.
    pub fn finish_initialize(&mut self, packets: &[Vec<u8>]) -> Result<(), ManagerError> {
        self.receive(packets, self.compiled_quirks)?;
        let messages = std::mem::take(&mut self.inbox);
        let mut used = ZombieBudget::of(&self.zombies);
        for message in &messages {
            if self.zombie(message.source).is_none() {
                match Zombie::create_within(message, &mut used) {
                    Ok(zombie) => self.insert_zombie(zombie),
                    Err(_) => continue,
                }
            }
            for (_, agent) in &mut self.agents {
                agent.register_zombie(message.source);
            }
        }
        self.inbox = messages;
        self.initialized = true;
        Ok(())
    }

    /// Whether `time` (s) has reached the next heartbeat, with a communicator.
    pub fn is_due(&self, time: f64) -> bool {
        self.communicator.is_some() && time >= self.next_sync
    }

    /// Synchronize: does nothing before the next heartbeat. Returns true
    /// when it ran an exchange.
    pub fn synchronize(&mut self, time: f64) -> Result<bool, ManagerError> {
        if !self.is_due(time) {
            return Ok(false);
        }
        let mut clock = StepClock::start();
        self.update_agents();
        let update = clock.lap();
        let packet = self.state_packet()?;
        let gather = clock.lap();
        let packets = self.exchange(&packet)?;
        let communication = clock.lap();
        self.finish_synchronize(&packets)?;
        self.statistics
            .record([update, gather, communication, clock.lap()]);
        Ok(true)
    }

    /// UpdateAgents: `update` of every agent of this node.
    pub fn update_agents(&mut self) {
        for (_, agent) in &mut self.agents {
            agent.update();
        }
    }

    /// GatherMessages: the packet of the states of this node.
    pub fn state_packet(&mut self) -> Result<Vec<u8>, ManagerError> {
        let mut outgoing = Vec::new();
        for (_, agent) in &mut self.agents {
            agent.gather_messages(&mut outgoing);
        }
        Self::packet(&outgoing)
    }

    /// The end of [Self::synchronize]: DistributeMessages of the packets of
    /// the other nodes, in rank order, and the next heartbeat.
    pub fn finish_synchronize(&mut self, packets: &[Vec<u8>]) -> Result<(), ManagerError> {
        self.receive(packets, false)?;
        self.delivered.clear();
        let mut used = ZombieBudget::of(&self.zombies);
        for message in std::mem::take(&mut self.inbox) {
            let Some(zombie) = self.zombies.iter_mut().find(|z| z.key == message.source) else {
                self.skipped += self.agents.len();
                continue;
            };
            // A refused state (more poses than bodies) changes nothing but is still delivered.
            zombie.synchronize_within(&message, &mut used);
            for (_, agent) in &mut self.agents {
                agent.process_message(&message);
            }
            self.delivered.push(message);
        }
        self.next_sync += self.heartbeat;
        Ok(())
    }

    /// QuitSimulation: send the quit message once.
    pub fn quit_simulation(&mut self) -> Result<(), ManagerError> {
        if self.communicator.is_some() {
            if let Some(packet) = self.quit_packet()? {
                self.exchange(&packet)?;
                self.finish_quit();
            }
        }
        Ok(())
    }

    /// The packet of [Self::quit_simulation], or `None` after a quit.
    pub fn quit_packet(&self) -> Result<Option<Vec<u8>>, ManagerError> {
        let quit = Envelope {
            source: AgentKey::default(),
            destination: AgentKey::default(),
            payload: Payload::Simulation { quit: true },
        };
        self.ok.then(|| Self::packet(&[quit])).transpose()
    }

    /// The end of [Self::quit_simulation], after the exchange.
    pub fn finish_quit(&mut self) {
        self.ok = false;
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

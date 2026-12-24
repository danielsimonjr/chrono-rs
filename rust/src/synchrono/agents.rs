//! The owner side of SynWheeledVehicleAgent, SynTrackedVehicleAgent,
//! SynCopterAgent and SynSCMTerrainAgent. The C++ `Update` reads the vehicle,
//! copter or terrain model; here the caller gives what the model would give
//! ([StateAgent::set_state], [ScmTerrainAgent::record]). Keep a handle to an
//! agent that a [SynChronoManager](super::manager::SynChronoManager) owns with
//! `Rc<RefCell<_>>`, which is an [Agent] too.
use super::manager::{Agent, AGENT_START_KEY};
use super::messages::{AgentKey, Envelope, NodeLevel, Payload, ScmState};
use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

/// The node levels of a local SCM terrain, in metres by (x, y) grid index:
/// what SCMTerrain::SetModifiedNodes writes. It replaces the SCMTerrain
/// handle of SynSCMTerrainAgent.
pub type TerrainLevels = BTreeMap<(i32, i32), f64>;

/// A vehicle or copter agent: its description message and its state message.
#[derive(Clone, Debug, PartialEq)]
pub struct StateAgent {
    key: AgentKey,
    source: AgentKey,
    description: Payload,
    state: Payload,
}

fn same_kind(description: &Payload, state: &Payload) -> bool {
    matches!(
        (description, state),
        (Payload::WheeledDescription(_), Payload::WheeledState(_))
            | (Payload::TrackedDescription(_), Payload::TrackedState(_))
            | (Payload::CopterDescription(_), Payload::CopterState(_))
    )
}

impl StateAgent {
    /// A wheeled, tracked or copter description; the state starts at its
    /// default (all poses zero), as the C++ state message before `Update`.
    pub fn new(description: Payload) -> Option<Self> {
        let state = match &description {
            Payload::WheeledDescription(_) => Payload::WheeledState(Default::default()),
            Payload::TrackedDescription(_) => Payload::TrackedState(Default::default()),
            Payload::CopterDescription(_) => Payload::CopterState(Default::default()),
            _ => return None,
        };
        Some(Self {
            key: AGENT_START_KEY,
            source: AgentKey::default(),
            description,
            state,
        })
    }

    /// What `Update` reads from the model: a state of the kind of the
    /// description. Refused (agent unchanged) for another kind.
    pub fn set_state(&mut self, state: Payload) -> bool {
        if !same_kind(&self.description, &state) {
            return false;
        }
        self.state = state;
        true
    }

    /// SynAgent::GetKey.
    pub fn key(&self) -> AgentKey {
        self.key
    }

    /// SetZombieVisualizationFilesFromJSON of SynTrackedVehicleAgent (and of
    /// the wheeled description): fill the description from the Zombie object
    /// of a vehicle JSON text. False and no change for a copter agent or a
    /// text the description refuses.
    pub fn set_zombie_visualization_files_from_json(&mut self, text: &str) -> bool {
        match &mut self.description {
            Payload::WheeledDescription(d) => d.set_zombie_visualization_files_from_json(text),
            Payload::TrackedDescription(d) => d.set_zombie_visualization_files_from_json(text),
            _ => false,
        }
    }

    pub fn description(&self) -> &Payload {
        &self.description
    }

    pub fn state(&self) -> &Payload {
        &self.state
    }

    fn envelope(&self, payload: &Payload) -> Envelope {
        Envelope {
            source: self.source,
            destination: AgentKey::default(),
            payload: payload.clone(),
        }
    }
}

impl Agent for StateAgent {
    /// SetKey: the description and the state carry the key.
    fn set_key(&mut self, key: AgentKey) {
        self.key = key;
        self.source = key;
    }

    fn key(&self) -> AgentKey {
        self.key
    }

    fn gather_messages(&mut self, out: &mut Vec<Envelope>) {
        out.push(self.envelope(&self.state));
    }

    fn gather_description_messages(&mut self, out: &mut Vec<Envelope>) {
        out.push(self.envelope(&self.description));
    }
}

/// SynSCMTerrainAgent: the terrain nodes changed since the last message.
///
/// The C++ `Update` copies SCMTerrain::GetModifiedNodes, and the manager
/// calls it only at the heartbeat, while SCMTerrain clears that list at every
/// step: the changes of the other steps are never sent, although the class
/// comment says the agent saves the changes of every time step. Call
/// [record](Self::record) after every terrain step to keep them all, or only
/// at the heartbeat for the compiled behaviour. The message lists the nodes
/// in (x, y) order; the C++ order is that of an `unordered_map`.
#[derive(Clone, Debug, PartialEq)]
pub struct ScmTerrainAgent {
    key: AgentKey,
    source: AgentKey,
    modified: BTreeMap<(i32, i32), f64>,
    message: ScmState,
    terrain: Option<TerrainLevels>,
    zombies: BTreeSet<AgentKey>,
}

impl Default for ScmTerrainAgent {
    fn default() -> Self {
        Self {
            key: AGENT_START_KEY,
            source: AgentKey::default(),
            modified: BTreeMap::new(),
            message: ScmState::default(),
            terrain: None,
            zombies: BTreeSet::new(),
        }
    }
}

impl ScmTerrainAgent {
    pub fn new() -> Self {
        Self::default()
    }

    /// SynAgent::GetKey.
    pub fn key(&self) -> AgentKey {
        self.key
    }

    /// The nodes that a terrain step changed, with their levels in metres.
    /// A later level of a node replaces an earlier one. Refused (agent
    /// unchanged) when a level is not finite.
    pub fn record(&mut self, nodes: &[NodeLevel]) -> bool {
        if !nodes.iter().all(|n| n.level.is_finite()) {
            return false;
        }
        for n in nodes {
            self.modified.insert((n.x, n.y), n.level);
        }
        true
    }

    /// The changes waiting for the next message.
    pub fn pending(&self) -> &BTreeMap<(i32, i32), f64> {
        &self.modified
    }

    /// The message of the last `update`.
    pub fn message(&self) -> &ScmState {
        &self.message
    }

    /// SetTerrain: the local terrain that the SCM messages of the zombies
    /// change. `None` detaches it; the registered zombies are kept, as the
    /// C++ zombies keep the terrain handed to them.
    pub fn set_terrain(&mut self, terrain: Option<TerrainLevels>) {
        self.terrain = terrain;
    }

    /// The local terrain, with the levels the zombies have sent.
    pub fn terrain(&self) -> Option<&TerrainLevels> {
        self.terrain.as_ref()
    }

    /// The keys of the zombies registered while a terrain was set.
    pub fn zombies(&self) -> &BTreeSet<AgentKey> {
        &self.zombies
    }

    fn envelope(&self) -> Envelope {
        Envelope {
            source: self.source,
            destination: AgentKey::default(),
            payload: Payload::Scm(self.message.clone()),
        }
    }
}

impl Agent for ScmTerrainAgent {
    fn set_key(&mut self, key: AgentKey) {
        self.key = key;
        self.source = key;
    }

    fn key(&self) -> AgentKey {
        self.key
    }

    /// The message takes every pending change.
    fn update(&mut self) {
        self.message.nodes = self
            .modified
            .iter()
            .map(|(&(x, y), &level)| NodeLevel { x, y, level })
            .collect();
    }

    /// Send the message and forget the pending changes, as GatherMessages.
    fn gather_messages(&mut self, out: &mut Vec<Envelope>) {
        out.push(self.envelope());
        self.modified.clear();
    }

    /// The C++ class sends its state message as its description.
    fn gather_description_messages(&mut self, out: &mut Vec<Envelope>) {
        out.push(self.envelope());
    }

    /// RegisterZombie: the C++ agent hands its terrain to the zombie, only
    /// when it has one. Here the agent remembers the zombie key and applies
    /// its messages itself ([process_message](Agent::process_message)). The
    /// C++ cast keeps only SCM zombies; the key alone does not tell the kind,
    /// so any key is kept, and only SCM messages change the terrain.
    fn register_zombie(&mut self, zombie: AgentKey) {
        if self.terrain.is_some() {
            self.zombies.insert(zombie);
        }
    }

    /// The SynchronizeZombie of a registered SCM zombie: SetModifiedNodes of
    /// the terrain with the levels of the message. A message with a level that
    /// is not finite, from another source or of another kind changes nothing.
    fn process_message(&mut self, message: &Envelope) {
        let (Payload::Scm(state), Some(terrain)) = (&message.payload, self.terrain.as_mut()) else {
            return;
        };
        if !self.zombies.contains(&message.source)
            || !state.nodes.iter().all(|n| n.level.is_finite())
        {
            return;
        }
        for n in &state.nodes {
            terrain.insert((n.x, n.y), n.level);
        }
    }
}

/// The function of SetProcessMessageCallback.
pub type ProcessMessageCallback = Box<dyn FnMut(&Envelope)>;

/// SynAgent::SetProcessMessageCallback: an agent with a callback that
/// `process_message` calls after the agent, as SynAgent::ProcessMessage
/// calls the stored function.
pub struct CallbackAgent<A: Agent> {
    agent: A,
    callback: Option<ProcessMessageCallback>,
}

impl<A: Agent> CallbackAgent<A> {
    /// The agent without a callback.
    pub fn new(agent: A) -> Self {
        Self {
            agent,
            callback: None,
        }
    }

    /// SetProcessMessageCallback: `None` removes the callback.
    pub fn set_process_message_callback(&mut self, callback: Option<ProcessMessageCallback>) {
        self.callback = callback;
    }

    pub fn agent(&self) -> &A {
        &self.agent
    }

    pub fn agent_mut(&mut self) -> &mut A {
        &mut self.agent
    }
}

impl<A: Agent> Agent for CallbackAgent<A> {
    fn set_key(&mut self, key: AgentKey) {
        self.agent.set_key(key);
    }
    fn key(&self) -> AgentKey {
        self.agent.key()
    }
    fn update(&mut self) {
        self.agent.update();
    }
    fn gather_messages(&mut self, out: &mut Vec<Envelope>) {
        self.agent.gather_messages(out);
    }
    fn gather_description_messages(&mut self, out: &mut Vec<Envelope>) {
        self.agent.gather_description_messages(out);
    }
    fn process_message(&mut self, message: &Envelope) {
        self.agent.process_message(message);
        if let Some(callback) = self.callback.as_mut() {
            callback(message);
        }
    }
    fn register_zombie(&mut self, zombie: AgentKey) {
        self.agent.register_zombie(zombie);
    }
}

/// SCMParameters of SynSCMTerrainAgent as a [Soil](crate::soil::Soil): moduli in Pa/m^(n+1)
/// (Kphi) and Pa/m^n (Kc), cohesion in Pa, friction angle in degrees, Janosi
/// shear in metres, elastic stiffness in Pa/m and damping in Pa s/m.
pub mod scm_parameters {
    use crate::soil::Soil;

    /// SCMParameters::SetParameters: the elastic stiffness is at least Kphi.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        k_phi: f64,
        k_c: f64,
        n: f64,
        cohesion: f64,
        friction_deg: f64,
        janosi: f64,
        elastic: f64,
        damping: f64,
    ) -> Soil {
        Soil {
            k_phi,
            k_c,
            n,
            cohesion,
            friction_deg,
            janosi,
            elastic: elastic.max(k_phi),
            damping,
        }
    }

    /// InitializeParametersAsSoft.
    pub fn soft() -> Soil {
        Soil {
            k_phi: 0.2e6,
            k_c: 0.,
            n: 1.1,
            cohesion: 0.,
            friction_deg: 30.,
            janosi: 0.01,
            elastic: 4e7,
            damping: 3e4,
        }
    }

    /// InitializeParametersAsMid.
    pub fn mid() -> Soil {
        Soil {
            k_phi: 2e6,
            k_c: 0.,
            n: 1.1,
            cohesion: 0.,
            friction_deg: 30.,
            janosi: 0.01,
            elastic: 2e8,
            damping: 3e4,
        }
    }

    /// InitializeParametersAsHard.
    pub fn hard() -> Soil {
        Soil {
            k_phi: 5301e3,
            k_c: 102e3,
            n: 0.793,
            cohesion: 1.3e3,
            friction_deg: 31.1,
            janosi: 1.2e-2,
            elastic: 4e8,
            damping: 3e4,
        }
    }
}

/// A shared agent: the manager owns one handle and the caller keeps another.
impl<T: Agent> Agent for Rc<RefCell<T>> {
    fn set_key(&mut self, key: AgentKey) {
        self.borrow_mut().set_key(key);
    }
    fn key(&self) -> AgentKey {
        self.borrow().key()
    }
    fn update(&mut self) {
        self.borrow_mut().update();
    }
    fn gather_messages(&mut self, out: &mut Vec<Envelope>) {
        self.borrow_mut().gather_messages(out);
    }
    fn gather_description_messages(&mut self, out: &mut Vec<Envelope>) {
        self.borrow_mut().gather_description_messages(out);
    }
    fn process_message(&mut self, message: &Envelope) {
        self.borrow_mut().process_message(message);
    }
    fn register_zombie(&mut self, zombie: AgentKey) {
        self.borrow_mut().register_zombie(zombie);
    }
}

#[cfg(test)]
mod tests {
    use super::super::messages::{CopterDescription, CopterState, WheeledState};
    use super::*;

    #[test]
    fn state_agents_send_their_messages() {
        assert!(StateAgent::new(Payload::Simulation { quit: false }).is_none());
        let shared = Rc::new(RefCell::new(
            StateAgent::new(Payload::CopterDescription(CopterDescription {
                num_props: 6,
                ..Default::default()
            }))
            .unwrap(),
        ));
        let mut handle = shared.clone();
        handle.set_key(AgentKey::new(2, 1));
        assert!(!shared
            .borrow_mut()
            .set_state(Payload::WheeledState(WheeledState::default())));
        let state = CopterState {
            time: 0.5,
            ..Default::default()
        };
        assert!(shared
            .borrow_mut()
            .set_state(Payload::CopterState(state.clone())));
        let mut out = Vec::new();
        handle.gather_description_messages(&mut out);
        handle.gather_messages(&mut out);
        assert_eq!(out[0].source, AgentKey::new(2, 1));
        assert_eq!(out[1].payload, Payload::CopterState(state));
    }

    #[test]
    fn scm_presets_are_the_cpp_values() {
        let p = scm_parameters::new(3e6, 1., 1.2, 2., 25., 0.02, 1e6, 5.);
        assert_eq!(p.elastic, 3e6);
        assert_eq!(
            (scm_parameters::soft().k_phi, scm_parameters::mid().elastic),
            (0.2e6, 2e8)
        );
        assert_eq!(scm_parameters::hard().n, 0.793);
        // Every value of InitializeParametersAs{Soft,Mid,Hard} in SynSCMTerrainAgent.h.
        let all = |s: crate::soil::Soil| {
            [
                s.k_phi,
                s.k_c,
                s.n,
                s.cohesion,
                s.friction_deg,
                s.janosi,
                s.elastic,
                s.damping,
            ]
        };
        assert_eq!(
            all(scm_parameters::soft()),
            [0.2e6, 0., 1.1, 0., 30., 0.01, 4e7, 3e4]
        );
        assert_eq!(
            all(scm_parameters::mid()),
            [2e6, 0., 1.1, 0., 30., 0.01, 2e8, 3e4]
        );
        assert_eq!(
            all(scm_parameters::hard()),
            [5301e3, 102e3, 0.793, 1.3e3, 31.1, 1.2e-2, 4e8, 3e4]
        );
    }

    #[test]
    fn scm_agent_sends_each_change_once() {
        let mut agent = ScmTerrainAgent::new();
        let n = |x, y, level| NodeLevel { x, y, level };
        assert!(agent.record(&[n(3, 1, -0.1), n(-2, 5, 0.2)]));
        assert!(agent.record(&[n(3, 1, -0.15)]));
        assert!(!agent.record(&[n(0, 0, f64::NAN)]));
        agent.update();
        let mut out = Vec::new();
        agent.gather_messages(&mut out);
        assert_eq!(agent.message().nodes, [n(-2, 5, 0.2), n(3, 1, -0.15)]);
        assert!(agent.pending().is_empty());
        agent.update();
        assert!(agent.message().nodes.is_empty());
    }
}

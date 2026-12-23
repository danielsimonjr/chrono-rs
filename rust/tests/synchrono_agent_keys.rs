//! The keys of the SynChrono agents against synchrono-agent-keys.sh: the agent
//! key starts at (0, 0) as SynAgent.h:45 and the messages at (-1, -1) until
//! SetKey. The base agent and the environment agent run in C++; the state and
//! SCM agents follow the same SetKey of their C++ classes.
use chrono_rs::synchrono::agents::{ScmTerrainAgent, StateAgent};
use chrono_rs::synchrono::environment::EnvironmentAgent;
use chrono_rs::synchrono::manager::{Agent, AGENT_START_KEY};
use chrono_rs::synchrono::messages::{AgentKey, Envelope, Payload, WheeledDescription};

fn rows() -> Vec<Vec<i32>> {
    include_str!("synchrono-agent-keys.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// GetKey, GetID and the sources of the gathered state and description messages.
fn observe(agent: &mut dyn Agent) -> Vec<i32> {
    let (mut state, mut description) = (Vec::new(), Vec::new());
    agent.gather_messages(&mut state);
    agent.gather_description_messages(&mut description);
    let source = |list: &[Envelope]| {
        list.first()
            .map_or([-2, -2], |e| [e.source.node, e.source.agent])
    };
    let key = agent.key();
    [
        vec![key.node, key.agent, agent.id()],
        source(&state).to_vec(),
        source(&description).to_vec(),
    ]
    .concat()
}

/// The base class of the C++ case 0: no messages.
struct Plain(AgentKey);

impl Agent for Plain {
    fn set_key(&mut self, key: AgentKey) {
        self.0 = key;
    }
    fn key(&self) -> AgentKey {
        self.0
    }
    fn gather_messages(&mut self, _: &mut Vec<Envelope>) {}
    fn gather_description_messages(&mut self, _: &mut Vec<Envelope>) {}
}

#[test]
fn agent_keys_match_synagent() {
    let rows = rows();
    assert_eq!(rows.len(), 4);
    let mut agents: Vec<Box<dyn Agent>> = vec![
        Box::new(Plain(AGENT_START_KEY)),
        Box::new(EnvironmentAgent::new()),
    ];
    for (case, agent) in agents.iter_mut().enumerate() {
        for phase in 0..2 {
            if phase == 1 {
                agent.set_key(AgentKey::new(2, 5));
            }
            let row = &rows[2 * case + phase];
            assert_eq!(&row[..2], &[case as i32, phase as i32]);
            assert_eq!(
                observe(agent.as_mut()),
                row[2..],
                "case {case} phase {phase}"
            );
        }
    }
}

#[test]
fn state_and_scm_agents_follow_the_same_keys() {
    let wheeled =
        StateAgent::new(Payload::WheeledDescription(WheeledDescription::default())).unwrap();
    let mut agents: Vec<Box<dyn Agent>> = vec![Box::new(wheeled), Box::new(ScmTerrainAgent::new())];
    for agent in &mut agents {
        // Constructed: (0, 0) agent key, messages from the default key.
        let before = observe(agent.as_mut());
        assert_eq!(&before[..5], &[0, 0, 0, -1, -1]);
        agent.set_key(AgentKey::new(2, 5));
        let after = observe(agent.as_mut());
        assert_eq!(&after[..5], &[2, 5, 5, 2, 5]);
    }
    assert_eq!(ScmTerrainAgent::new().key(), AGENT_START_KEY);
    assert_eq!(EnvironmentAgent::new().key(), AGENT_START_KEY);
}

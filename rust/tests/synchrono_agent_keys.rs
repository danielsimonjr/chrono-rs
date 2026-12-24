//! The keys of the SynChrono agents against synchrono-agent-keys.sh: the agent
//! key starts at (0, 0) as SynAgent.h:45 and the messages at (-1, -1) until
//! SetKey. The base agent and the environment agent run in C++; the state and
//! SCM agents follow the same SetKey of their C++ classes. Cases 2 to 4 hold
//! the AgentKey operators, GetFlatbuffersKey and the SynPose constructor.
use chrono_rs::synchrono::agents::{ScmTerrainAgent, StateAgent};
use chrono_rs::synchrono::environment::EnvironmentAgent;
use chrono_rs::synchrono::manager::{Agent, AGENT_START_KEY};
use chrono_rs::synchrono::messages::{AgentKey, Envelope, Payload, Pose, WheeledDescription};
use std::cmp::Ordering;

fn table(case: i32) -> Vec<Vec<f64>> {
    include_str!("synchrono-agent-keys.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == f64::from(case))
        .collect()
}

/// Cases 0 and 1: integers.
fn rows() -> Vec<Vec<i32>> {
    [table(0), table(1)]
        .concat()
        .iter()
        .map(|r| r.iter().map(|&v| v as i32).collect())
        .collect()
}

fn key(node: f64, agent: f64) -> AgentKey {
    AgentKey::new(node as i32, agent as i32)
}

#[test]
fn agent_key_operators_compare_unique_ids() {
    // operator==, operator<, GetUniqueID and operator() of the C++ AgentKey.
    let rows = table(2);
    assert_eq!(rows.len(), 10);
    for r in &rows {
        let (a, b) = (key(r[1], r[2]), key(r[3], r[4]));
        assert_eq!(a.same_unique_id(&b), r[5] == 1., "{a:?} == {b:?}");
        assert_eq!(
            a.cmp_unique_id(&b) == Ordering::Less,
            r[6] == 1.,
            "{a:?} < {b:?}"
        );
        assert_eq!(a.unique_id(), Some(r[7] as i32));
        assert_eq!(a.unique_hash().map(|h| h as i64), Some(r[8] as i64));
    }
    // The derived operators compare both ids instead.
    assert_ne!(AgentKey::new(-1, -1), AgentKey::new(0, -1));
    assert!(AgentKey::new(2, 0) > AgentKey::new(1, 3));
    assert_eq!(AgentKey::default().key_string(), "-1.-1");
    assert_eq!(AgentKey::new(46341, 0).unique_hash(), None);
}

#[test]
fn flatbuffers_key_is_the_struct_bytes() {
    let rows = table(3);
    assert_eq!(rows.len(), 4);
    for r in &rows {
        let k = key(r[1], r[2]);
        let bytes = k.flatbuffers_key();
        assert_eq!((r[3], r[4], r[5]), (r[1], r[2], 8.));
        let word = |i: usize| u32::from_le_bytes(bytes[4 * i..4 * i + 4].try_into().unwrap());
        assert_eq!(
            [f64::from(word(0)), f64::from(word(1))],
            [r[6], r[7]],
            "{k:?}"
        );
    }
}

#[test]
fn syn_pose_keeps_the_position_and_quaternion() {
    // SynPose(ChVector3d, ChQuaternion): no normalization, zero derivatives.
    let rows = table(4);
    assert_eq!(rows.len(), 4);
    for r in &rows[..3] {
        let pose = Pose::new([r[2], r[3], r[4]], [r[5], r[6], r[7], r[8]]);
        assert_eq!(pose.pos, [r[2], r[3], r[4]]);
        assert_eq!(pose.rot, [r[5], r[6], r[7], r[8]]);
        assert_eq!(
            (pose.pos_dt, pose.rot_dt, pose.pos_dt2, pose.rot_dt2),
            ([0.; 3], [0.; 4], [0.; 3], [0.; 4])
        );
    }
    // The default arguments.
    let d = Pose::default();
    assert_eq!([d.pos.to_vec(), d.rot.to_vec()].concat(), rows[3][2..]);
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

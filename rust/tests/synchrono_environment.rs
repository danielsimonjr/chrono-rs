//! SynEnvironmentAgent against the C++ class (synchrono-environment.csv and
//! .hex, src/tests/rust/synchrono-environment.sh): the same AddLane, SetKey,
//! Update and SetColor calls give the same SPAT colors and the same
//! size-prefixed buffer, byte for byte.
use chrono_rs::synchrono::environment::EnvironmentAgent;
use chrono_rs::synchrono::manager::Agent;
use chrono_rs::synchrono::messages::*;

const CSV: &str = include_str!("synchrono-environment.csv");
const HEX: &str = include_str!("synchrono-environment.hex");

fn lane(width: f64, y: f64) -> ApproachLane {
    ApproachLane {
        width,
        control_points: vec![[20., y, 0.], [0., y, 0.5]],
    }
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// The agent of the generator, before its first Update.
pub fn agent() -> EnvironmentAgent {
    let mut agent = EnvironmentAgent::new();
    assert_eq!(
        agent.add_lane(0, 0, lane(3.5, 0.), RED, vec![2., 1.5, 0.5]),
        Some(0)
    );
    assert_eq!(
        agent.add_lane(0, 0, lane(3.25, 3.5), GREEN, vec![1., 0.25]),
        Some(1)
    );
    assert_eq!(
        agent.add_lane(1, 2, lane(4., -10.), YELLOW, vec![0.75]),
        Some(0)
    );
    assert_eq!(
        agent.add_lane(0, 1, lane(3., 7.), RED, vec![0., 1.]),
        Some(0)
    );
    agent.set_key(AgentKey::new(3, 1));
    agent
}

#[test]
fn traffic_lights_match_the_cpp_agent() {
    let mut agent = agent();
    let hexes: Vec<&str> = HEX.lines().map(|l| l.split_once(' ').unwrap().1).collect();
    let rows: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), hexes.len());
    let mut set_colors = vec![(0, 0, 1, RED), (2, 0, 0, GREEN)].into_iter();
    for (row, expected) in rows.iter().zip(&hexes) {
        let (time, call) = (row[1], row[2]);
        if call == 0. {
            assert!(agent.update_at(time));
        } else {
            let (i, a, l, c) = set_colors.next().unwrap();
            assert!(agent.set_color(i, a, l, c));
        }
        let lanes: Vec<f64> = agent
            .state()
            .spat
            .state
            .lanes
            .iter()
            .flat_map(|l| [l.intersection, l.approach, l.lane, i32::from(l.color)].map(f64::from))
            .collect();
        assert_eq!(row[3] as usize * 4, lanes.len(), "{row:?}");
        assert_eq!(&row[4..], &lanes[..], "step {}", row[0]);
        let mut out = Vec::new();
        agent.gather_messages(&mut out);
        assert_eq!(
            &hex(&encode_buffer(&out).unwrap()),
            expected,
            "step {}",
            row[0]
        );
    }
    assert_eq!(rows.len(), 22);
}

#[test]
fn the_description_is_the_state_message() {
    let mut agent = agent();
    let (mut state, mut description) = (Vec::new(), Vec::new());
    agent.gather_messages(&mut state);
    agent.gather_description_messages(&mut description);
    assert_eq!(state, description);
    let decoded = decode_buffer(&encode_buffer(&state).unwrap()).unwrap();
    assert_eq!(decoded, state);
    assert_eq!(decoded[0].source, AgentKey::new(3, 1));
}

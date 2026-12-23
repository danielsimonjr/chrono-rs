//! SynEnvironmentAgent: the traffic lights of a SynChrono world. Each lane of
//! the MAP has a color in the SPAT and a schedule of durations in seconds; the
//! color follows RED, GREEN, YELLOW, RED.
//!
//! As in the C++ class, [EnvironmentAgent::update] changes a lane at most once
//! per call, when its change time is not after the current time, and measures
//! the next change from the current time, not from the scheduled one. A late
//! update therefore shifts the rest of the cycle.
//!
//! Differences from the C++ class: `add_lane` refuses an empty schedule (C++
//! reads `behaviour[0]`), a negative index (C++ converts it to `size_t` and
//! grows the MAP until memory runs out), a color that is not GREEN, YELLOW or
//! RED and a duration that is not finite. A refused call changes nothing.
//! `add_lane` also refuses a lane that would take the MAP past
//! [MAX_MAP_SLOTS] intersections and approaches, blank ones included: the
//! C++ code adds blank entries up to any index.
use super::manager::{Agent, AGENT_START_KEY};
use super::messages::{
    AgentKey, ApproachLane, Envelope, EnvironmentState, Payload, GREEN, RED, YELLOW,
};

/// The most intersections plus approaches, blank ones included, in the MAP
/// of an [EnvironmentAgent]: 2 MiB of blank approaches at most.
pub const MAX_MAP_SLOTS: usize = 1 << 16;

/// SynEnvironmentAgent::LaneData.
#[derive(Clone, Debug, PartialEq)]
pub struct LaneSchedule {
    pub intersection: i32,
    pub approach: i32,
    /// The index of the lane in its approach.
    pub lane: i32,
    pub color: i8,
    /// Durations in seconds, used in a cycle.
    pub schedule: Vec<f64>,
    /// The current position in the schedule.
    pub current: usize,
    /// The simulation time of the next change, in seconds.
    pub time_to_change: f64,
}

/// SynEnvironmentAgent::FindNextColor.
pub fn next_color(color: i8) -> i8 {
    match color {
        RED => GREEN,
        GREEN => YELLOW,
        _ => RED,
    }
}

/// SynEnvironmentAgent with the simulation time given by [EnvironmentAgent::set_time]
/// in place of the ChSystem.
#[derive(Clone, Debug)]
pub struct EnvironmentAgent {
    key: AgentKey,
    source: AgentKey,
    time: f64,
    lanes: Vec<LaneSchedule>,
    state: EnvironmentState,
}

impl Default for EnvironmentAgent {
    fn default() -> Self {
        Self {
            key: AGENT_START_KEY,
            source: AgentKey::default(),
            time: 0.,
            lanes: Vec::new(),
            state: EnvironmentState::default(),
        }
    }
}

impl EnvironmentAgent {
    pub fn new() -> Self {
        Self::default()
    }

    /// AddLane: add the lane to the MAP and its color to the SPAT, and start
    /// its schedule. Returns the index of the lane in its approach.
    pub fn add_lane(
        &mut self,
        intersection: usize,
        approach: usize,
        lane: ApproachLane,
        color: i8,
        schedule: Vec<f64>,
    ) -> Option<usize> {
        let first = *schedule.first()?;
        if !matches!(color, GREEN | YELLOW | RED)
            || !schedule.iter().all(|d| d.is_finite())
            || i32::try_from(intersection).is_err()
            || i32::try_from(approach).is_err()
        {
            return None;
        }
        let map = &mut self.state.map.state;
        let slots = |intersections: usize, approaches: usize| {
            let others: usize = (map.intersections.iter().enumerate())
                .filter(|&(i, _)| i != intersection)
                .map(|(_, a)| a.len())
                .sum();
            intersections + others + approaches
        };
        let existing = map.intersections.get(intersection).map_or(0, Vec::len);
        let needed = slots(
            map.intersections.len().max(intersection + 1),
            existing.max(approach + 1),
        );
        let lanes = map
            .intersections
            .get(intersection)
            .and_then(|a| a.get(approach))
            .map_or(0, |a| a.lanes.len());
        if needed > MAX_MAP_SLOTS || i32::try_from(lanes).is_err() {
            return None;
        }
        let index = map.add_lane(intersection, approach, lane)?;
        let number = i32::try_from(index).ok()?;
        let (intersection, approach) = (intersection as i32, approach as i32);
        self.lanes.push(LaneSchedule {
            intersection,
            approach,
            lane: number,
            color,
            schedule,
            current: 0,
            time_to_change: first,
        });
        self.state
            .spat
            .state
            .set_color(intersection, approach, number, color);
        Some(index)
    }

    /// SetColor: change the SPAT color of a lane, or append it; the schedules
    /// keep their colors and times. Refuses a color that is not GREEN, YELLOW or RED.
    pub fn set_color(&mut self, intersection: i32, approach: i32, lane: i32, color: i8) -> bool {
        if !matches!(color, GREEN | YELLOW | RED) {
            return false;
        }
        self.state
            .spat
            .state
            .set_color(intersection, approach, lane, color);
        true
    }

    /// The simulation time in seconds that the next [Agent::update] reads.
    pub fn set_time(&mut self, time: f64) -> bool {
        if !time.is_finite() {
            return false;
        }
        self.time = time;
        true
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    pub fn lanes(&self) -> &[LaneSchedule] {
        &self.lanes
    }

    /// The MAP and SPAT that the agent sends.
    pub fn state(&self) -> &EnvironmentState {
        &self.state
    }

    /// SynAgent::GetKey.
    pub fn key(&self) -> AgentKey {
        self.key
    }

    /// The environment message of this agent (GatherMessages).
    pub fn message(&self) -> Envelope {
        Envelope {
            source: self.source,
            destination: AgentKey::default(),
            payload: Payload::Environment(self.state.clone()),
        }
    }

    /// Update at `time` in seconds: [set_time](Self::set_time) and [Agent::update].
    pub fn update_at(&mut self, time: f64) -> bool {
        if !self.set_time(time) {
            return false;
        }
        Agent::update(self);
        true
    }
}

impl Agent for EnvironmentAgent {
    /// SetKey: the agent, its MAP and its SPAT take the key.
    fn set_key(&mut self, key: AgentKey) {
        self.key = key;
        self.source = key;
        self.state.map.source = key;
        self.state.spat.source = key;
    }

    fn key(&self) -> AgentKey {
        self.key
    }

    fn update(&mut self) {
        let time = self.time;
        for lane in &mut self.lanes {
            if lane.time_to_change <= time {
                lane.color = next_color(lane.color);
                self.state.spat.state.set_color(
                    lane.intersection,
                    lane.approach,
                    lane.lane,
                    lane.color,
                );
                lane.current = if lane.current + 1 >= lane.schedule.len() {
                    0
                } else {
                    lane.current + 1
                };
                lane.time_to_change = time + lane.schedule[lane.current];
            }
        }
    }

    fn gather_messages(&mut self, out: &mut Vec<Envelope>) {
        out.push(self.message());
    }

    /// The C++ class sends its state message as its description.
    fn gather_description_messages(&mut self, out: &mut Vec<Envelope>) {
        out.push(self.message());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lane() -> ApproachLane {
        ApproachLane {
            width: 3.,
            control_points: vec![[0.; 3], [10., 0., 0.]],
        }
    }

    #[test]
    fn refused_lanes_change_nothing() {
        let mut agent = EnvironmentAgent::new();
        assert_eq!(agent.add_lane(0, 0, lane(), RED, vec![]), None);
        assert_eq!(agent.add_lane(0, 0, lane(), 3, vec![1.]), None);
        assert_eq!(agent.add_lane(0, 0, lane(), RED, vec![1., f64::NAN]), None);
        assert_eq!(agent.add_lane(usize::MAX, 0, lane(), RED, vec![1.]), None);
        assert!(agent.lanes().is_empty());
        assert_eq!(agent.state(), &EnvironmentState::default());
        assert!(!agent.set_color(0, 0, 0, -1));
        assert!(!agent.set_time(f64::INFINITY));
        assert_eq!(agent.add_lane(0, 2, lane(), GREEN, vec![1.]), Some(0));
        assert_eq!(agent.state().map.state.intersections[0].len(), 3);
    }

    #[test]
    fn blank_approaches_stay_bounded() {
        // Each lane at a new intersection and a far approach asks for 131072
        // blank approaches (4 MiB); repeated calls must stay bounded.
        let mut agent = EnvironmentAgent::new();
        let added = (0..30usize)
            .filter(|&i| agent.add_lane(i, 131_071, lane(), RED, vec![1.]).is_some())
            .count();
        let map = &agent.state().map.state;
        let slots: usize =
            map.intersections.len() + map.intersections.iter().map(Vec::len).sum::<usize>();
        assert!(slots <= MAX_MAP_SLOTS, "{added} lanes, {slots} slots");
        assert_eq!(added, 0);
        let before = agent.state().clone();
        assert_eq!(
            agent.add_lane(1, MAX_MAP_SLOTS - 2, lane(), RED, vec![1.]),
            None
        );
        assert_eq!(agent.state(), &before);
        assert_eq!(
            agent.add_lane(0, MAX_MAP_SLOTS - 2, lane(), RED, vec![1.]),
            Some(0)
        );
        assert_eq!(agent.add_lane(0, 3, lane(), RED, vec![1.]), Some(0));
        assert_eq!(agent.add_lane(1, 0, lane(), RED, vec![1.]), None);
        assert_eq!(agent.lanes().len(), 2);
    }

    #[test]
    fn colors_cycle_red_green_yellow() {
        assert_eq!([RED, GREEN, YELLOW].map(next_color), [GREEN, YELLOW, RED]);
        let mut agent = EnvironmentAgent::new();
        agent.add_lane(0, 0, lane(), RED, vec![1., 2., 3.]).unwrap();
        let mut colors = Vec::new();
        for t in [0., 1., 2.5, 3., 5.9, 6., 7.] {
            agent.update_at(t);
            colors.push(agent.lanes()[0].color);
        }
        assert_eq!(colors, [RED, GREEN, GREEN, YELLOW, YELLOW, RED, GREEN]);
        assert_eq!(agent.lanes()[0].time_to_change, 9.);
    }
}

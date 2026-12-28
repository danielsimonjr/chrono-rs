//! ChParticleProcessor: a trigger tested on each particle and an action for
//! the particles that trip it, with the position cache of
//! ChParticleEventFlowInRectangle.
//!
//! The C++ classes scan the bodies of a ChSystem. Here the caller passes the
//! particles, with an identifier that stays the same between calls.

use super::event::{crossing_from_cached, local, within_margin, MassDistribution, Trigger};
use crate::math::{Frame, Vec3};
use std::collections::BTreeMap;

/// Center of mass and mass of a body to process.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tracked {
    pub id: u64,
    pub position: Vec3,
    pub mass: f64,
}

/// ChParticleEventFlowInRectangle: trips when a center passes from local
/// Z > 0 to Z <= 0 through the rectangle between two calls and lies within
/// the margin in effect at each scan.
#[derive(Clone, Debug)]
pub struct FlowInRectangle {
    /// Center and axes (rectangle_csys).
    pub frame: Frame,
    /// Xsize and Ysize.
    pub size: [f64; 2],
    /// At least the largest speed times the step, or fast bodies are missed.
    pub margin: f64,
    last_uv: Option<[f64; 2]>,
    // Local positions of the bodies close above the rectangle after the last
    // call (_particle_last_pos).
    last_positions: BTreeMap<u64, Vec3>,
}

impl Default for FlowInRectangle {
    fn default() -> Self {
        Self::new(1., 1.)
    }
}

impl FlowInRectangle {
    /// A rectangle at the origin, with a margin of a tenth of its smaller side.
    pub fn new(x_size: f64, y_size: f64) -> Self {
        Self {
            frame: Frame::IDENTITY,
            size: [x_size, y_size],
            margin: 0.1 * x_size.min(y_size),
            last_uv: None,
            last_positions: BTreeMap::new(),
        }
    }

    /// Where the last crossing met the rectangle, from 0 to 1 along local X
    /// and Y. None before the first one, when the C++ member is not set.
    pub fn last_intersection_uv(&self) -> Option<[f64; 2]> {
        self.last_uv
    }

    fn valid(&self) -> bool {
        self.size.iter().all(|s| s.is_finite() && *s > 0.)
            && self.margin.is_finite()
            && self.margin > 0.
    }

    fn trigger(&mut self, body: &Tracked) -> Option<bool> {
        let current = local(self.frame, body.position)?;
        let Some(&previous) = self.last_positions.get(&body.id) else {
            return Some(false);
        };
        let hit = crossing_from_cached(previous, current, self.size, self.margin);
        if hit.is_some() {
            self.last_uv = hit;
        }
        Some(hit.is_some())
    }

    fn setup_post_process(&mut self, bodies: &[Tracked]) -> Option<()> {
        self.last_positions.clear();
        for body in bodies {
            let p = local(self.frame, body.position)?;
            if p.z > 0. && within_margin(p, self.size, self.margin) {
                self.last_positions.insert(body.id, p);
            }
        }
        Some(())
    }
}

/// The classes derived from ChParticleEventTrigger.
#[derive(Clone, Debug, Default)]
pub enum EventTrigger {
    /// ChParticleEventTriggerNever.
    #[default]
    Never,
    /// ChParticleEventTriggerBox: trips on every call while the center is
    /// inside the box, or not inside it with `outside`.
    Box {
        frame: Frame,
        lengths: Vec3,
        outside: bool,
    },
    FlowInRectangle(FlowInRectangle),
}

impl EventTrigger {
    fn valid(&self) -> bool {
        match self {
            Self::Never => true,
            Self::Box { .. } => self.test_box(Vec3::ZERO).is_some(),
            Self::FlowInRectangle(gate) => gate.valid(),
        }
    }

    fn test_box(&self, position: Vec3) -> Option<bool> {
        let &Self::Box {
            frame,
            lengths,
            outside,
        } = self
        else {
            return None;
        };
        let trigger = Trigger::Box {
            frame,
            lengths,
            outside,
        };
        trigger.matches(position, position)
    }

    /// TriggerEvent.
    fn trigger(&mut self, body: &Tracked) -> Option<bool> {
        match self {
            Self::Never => Some(false),
            Self::Box { .. } => self.test_box(body.position),
            Self::FlowInRectangle(gate) => gate.trigger(body),
        }
    }
}

/// The classes derived from ChParticleProcessEvent.
#[derive(Clone, Debug, Default)]
pub enum ProcessEvent {
    /// ChParticleProcessEventDoNothing.
    #[default]
    DoNothing,
    /// ChParticleProcessEventRemove: removed after all bodies are tested.
    Remove,
    /// ChParticleProcessEventCount.
    Count(u64),
    /// ChParticleProcessEventMassCount, in kg.
    MassCount(f64),
    /// ChParticleProcessEventMassDistribution. Without a rectangle trigger
    /// it records nothing.
    MassDistribution(MassDistribution),
}

/// ChParticleProcessor. Never trips and does nothing by default.
#[derive(Clone, Debug, Default)]
pub struct Processor {
    pub trigger: EventTrigger,
    pub event: ProcessEvent,
}

impl Processor {
    /// ChParticleRemoverBox: removes the bodies inside a box, or those not
    /// inside it with `outside`.
    pub fn remover_box(lengths: Vec3, frame: Frame, outside: bool) -> Self {
        Self {
            trigger: EventTrigger::Box {
                frame,
                lengths,
                outside,
            },
            event: ProcessEvent::Remove,
        }
    }

    /// ChParticleRemoverBox::GetBox: the full lengths of the trigger box, or
    /// None for another trigger.
    pub fn box_lengths(&mut self) -> Option<&mut Vec3> {
        match &mut self.trigger {
            EventTrigger::Box { lengths, .. } => Some(lengths),
            _ => None,
        }
    }

    /// ProcessParticles: returns how many bodies tripped the trigger and
    /// takes removed bodies out of the list. The others keep their order.
    /// Returns None, with the processor and the list unchanged, for an
    /// invalid trigger, position or mass.
    pub fn process_particles(&mut self, bodies: &mut Vec<Tracked>) -> Option<usize> {
        if !self.trigger.valid()
            || !bodies
                .iter()
                .all(|b| b.position.is_finite() && b.mass.is_finite() && b.mass > 0.)
        {
            return None;
        }
        let mut next = self.clone();
        let mut hits = vec![false; bodies.len()];
        for (hit, body) in hits.iter_mut().zip(bodies.iter()) {
            *hit = next.trigger.trigger(body)?;
            if !*hit {
                continue;
            }
            match &mut next.event {
                ProcessEvent::DoNothing | ProcessEvent::Remove => {}
                ProcessEvent::Count(n) => *n += 1,
                ProcessEvent::MassCount(m) => *m += body.mass,
                ProcessEvent::MassDistribution(bins) => {
                    if let EventTrigger::FlowInRectangle(gate) = &next.trigger {
                        bins.add(gate.last_uv?, body.mass)?;
                    }
                }
            }
        }
        let remove = matches!(next.event, ProcessEvent::Remove);
        let kept: Vec<_> = bodies
            .iter()
            .zip(&hits)
            .filter(|(_, &hit)| !(remove && hit))
            .map(|(b, _)| *b)
            .collect();
        if let EventTrigger::FlowInRectangle(gate) = &mut next.trigger {
            gate.setup_post_process(&kept)?;
        }
        *self = next;
        *bodies = kept;
        Some(hits.iter().filter(|&&hit| hit).count())
    }
}

//! Persistent rigid-body loads and compliant mounts based on ChLoadsBody.
use crate::math::{Frame, Vec3};

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Modulation {
    Constant(f64),
    Ramp {
        intercept: f64,
        slope: f64,
    },
    Sine {
        amplitude: f64,
        frequency_hz: f64,
        phase: f64,
        shift: f64,
    },
    SineStep {
        start: f64,
        end: f64,
        from: f64,
        to: f64,
    },
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyLoad {
    pub body: usize,
    pub vector: Vec3,
    pub local: bool,
    /// None for torque. Otherwise a force application point.
    pub point: Option<Vec3>,
    pub point_local: bool,
    /// Optional opposite torque on a second body. Only for torques.
    pub reaction: Option<usize>,
    pub modulation: Modulation,
}

pub type Matrix6 = [[f64; 6]; 6];
#[derive(Debug, Clone, PartialEq)]
pub struct Bushing {
    pub a: usize,
    pub b: usize,
    pub local_a: Frame,
    pub local_b: Frame,
    pub stiffness: Matrix6,
    pub damping: Matrix6,
    pub neutral: Frame,
    pub preload: [f64; 6],
    pub yield_force: Option<Vec3>,
    pub plastic: Vec3,
    /// Let the damping matrix act once in a step. ChTimestepperEulerImplicitLinearized solves
    /// `(M + dt R + dt² K) v = M v0 + dt Q(x0, v0)`: the damper acts at the start velocity in `Q` and again at the end velocity
    /// through `dt R`, so it takes twice the momentum at any step size. False (the default) gives that motion of Chrono. True
    /// adds `dt R v0` to the momentum, which is the first Newton iteration of the implicit Euler method.
    pub consistent_damping: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Response {
    pub displacement: [f64; 6],
    pub rate: [f64; 6],
    pub wrench: [f64; 6],
}

mod body;
mod bushing;
pub use bushing::BushingJacobians;
pub(crate) use bushing::ImplicitTerms;
mod checkpoint;
mod link;
mod node;
pub use link::LinkLoad;
pub use node::{node_force, node_pair_loads, NodeBushing, NodeSpring};
mod relative;
use relative::relative;

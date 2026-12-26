//! Persistent rigid-body loads and compliant mounts based on ChLoadsBody.
use crate::math::{Frame, Quat, Vec3};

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

impl Modulation {
    /// The modulation of a flat record: `kind` 0 constant (`a`), 1 ramp (intercept `a`, slope `b`), 2 sine (amplitude
    /// `a`, frequency `b` in Hz, phase `c` in rad, shift `d`) or 3 sine step (from `c` at `a` to `d` at `b`); parameters
    /// that the kind does not use are ignored. None for any other kind, a fraction included. The values are checked
    /// by the users of the modulation.
    pub fn unpack(kind: f64, [a, b, c, d]: [f64; 4]) -> Option<Self> {
        Some(match kind {
            0. => Self::Constant(a),
            1. => Self::Ramp {
                intercept: a,
                slope: b,
            },
            2. => Self::Sine {
                amplitude: a,
                frequency_hz: b,
                phase: c,
                shift: d,
            },
            3. => Self::SineStep {
                start: a,
                end: b,
                from: c,
                to: d,
            },
            _ => return None,
        })
    }

    /// The flat record of [Self::unpack]: the kind, then four parameters, the unused ones zero.
    pub fn pack(self) -> [f64; 5] {
        match self {
            Self::Constant(a) => [0., a, 0., 0., 0.],
            Self::Ramp { intercept, slope } => [1., intercept, slope, 0., 0.],
            Self::Sine {
                amplitude,
                frequency_hz,
                phase,
                shift,
            } => [2., amplitude, frequency_hz, phase, shift],
            Self::SineStep {
                start,
                end,
                from,
                to,
            } => [3., start, end, from, to],
        }
    }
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
    /// ChLoadBodyBodyTorque as compiled (the `compiled_quirks` of [BodyLoad::body_body_torque]): the rotation `R_B0` of the
    /// loaded body (C++ body B) when the load was made. ChLoadBodyBody keeps the frame of B at construction
    /// (ChLoadsBody.cpp:304, :333) and ChLoadBodyBodyTorque takes a world torque into the current axes of B (:385), so the
    /// torque turns with `R_B(t) R_B0^T`: a local torque `v` acts as `R_B R_B0^T v` and a world torque as
    /// `R_B R_B0^T R_B^T v`. None, the default, applies a local torque in the axes of B and a world torque as given. Only
    /// for a torque pair.
    pub compiled_frame: Option<Quat>,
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
    /// adds `dt R v0` of the bodies that are not fixed to the momentum, which is the first Newton iteration of the implicit Euler method.
    pub consistent_damping: bool,
    /// Evaluate the load as the compiled class leaves it. `ChLoadBase::Update` (ChLoad.cpp:45-51) calls `ComputeQ` at the
    /// state and then `ComputeJacobian`, whose last forward difference (ChLoad.cpp:449-457) calls `ComputeQ` at the angular
    /// velocity of B about its own z axis plus 1e-8 rad/s and is not undone: the step applies that `Q`, and
    /// the stored force and torque are those of that evaluation. True applies and reports the wrench there; a plastic
    /// history moves from one evaluation there, which agrees with C++ inside the yield limit only (C++ also moves it in the
    /// other 24 `ComputeQ` calls of the update). [Bushing::jacobians] still differentiates at the state,
    /// with the rounding that the compiled loop leaves in the velocities. False (the default)
    /// evaluates at the state. The change is the damping column of that coordinate times 1e-8.
    pub compiled_quirks: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Response {
    pub displacement: [f64; 6],
    pub rate: [f64; 6],
    pub wrench: [f64; 6],
}

mod body;
pub use body::LoadFunction;
pub(crate) use body::{apply_body_loads, LoadFunctions};
mod body_mesh;
pub use body_mesh::{BodyForceLoad, BodyMeshLoad};
mod bushing;
pub use bushing::BushingJacobians;
/// The step of the forward differences of `ChLoadCustomMultiple::ComputeJacobian` (ChLoad.cpp:419), in the units of each
/// state coordinate. `ChLoadBase::Update` ends at the last of them (the last speed coordinate plus this step).
pub(crate) const JACOBIAN_DELTA: f64 = 1e-8;
pub(crate) use bushing::ImplicitTerms;
mod checkpoint;
mod custom;
pub use custom::{
    BodyInertiaLoad, BodyLoadable, CenterSpringLoad, LoadContainer, LoadCustom, LoadJacobians,
    LoadModel, PairSpringLoad, LOAD_FD_DELTA, MAX_LOADABLES,
};
mod held;
mod hydrodynamics;
pub(crate) use held::HeldLoads;
pub(crate) mod link;
mod loadable;
mod loader;
pub use loadable::{ElementLoadable, Loadable, Nf, MAX_LOAD_COORDS};
pub use loader::{
    FieldForce, ForceOnSurface, Load, Loader, LoaderForce, LoaderRule, MAX_LOADER_POINTS,
};
mod node;
mod node_load;
pub use link::LinkLoad;
pub use node::{node_force, node_pair_loads, NodeBushing, NodeSpring};
pub use node_load::{NodeForceFn, NodeLaw, NodeLoad, NodeLoadable};
mod relative;
mod step;
pub use hydrodynamics::{HydrodynamicLoad, MAX_HYDRODYNAMIC_ENTRIES};
use relative::relative;
pub(crate) use step::{add_custom_load_terms, apply_custom_loads};
pub use step::{SystemLoad, MAX_SYSTEM_LOADS};

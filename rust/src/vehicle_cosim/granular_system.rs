//! The multicore system of `ChVehicleCosimTerrainNodeGranularOMP` for either
//! contact method: `ChSystemMulticoreSMC` ([SystemSmc]) or
//! `ChSystemMulticoreNSC` ([SystemNsc]), behind the calls that the node makes.

use super::{CosimError, GRAVITY};
use crate::collision::system::{CollisionSystem, RigidContact, ShapeInstance};
use crate::math::Vec3;
use crate::multicore_contact::settings::{SolverSettings, SolverType};
use crate::multicore_contact::smc::Settings as SmcSettings;
use crate::multicore_contact::system::{RigidBody, SystemNsc, SystemSmc};
use crate::multicore_contact::Mode;
use crate::physics::contact_material::ContactMaterial;

/// The system of a granular bed.
#[derive(Clone, Debug)]
pub enum GranularSystem {
    /// Penalty contact.
    Smc(Box<SystemSmc>),
    /// Complementarity contact with the sliding APGD solver.
    Nsc(Box<NscSystem>),
}

/// [SystemNsc] with the clock and the contact forces that the node reads.
#[derive(Clone, Debug)]
pub struct NscSystem {
    system: SystemNsc,
    // Time of the system when the node last set its clock to zero, s.
    start: f64,
    // `CalculateContactForces` of the last step: six values per body.
    forces: Vec<f64>,
}

fn failed() -> CosimError {
    CosimError::Invalid("granular terrain step failed")
}

impl GranularSystem {
    /// The SMC system of the node with `smc` for the contact model and the
    /// diagonal of the inverse inertia. None for settings that [SystemSmc]
    /// refuses.
    pub(super) fn smc(collision: CollisionSystem, smc: SmcSettings) -> Option<Self> {
        let mut sys = SystemSmc::new();
        *sys.collision_mut() = collision;
        let mut solver = *sys.solver_settings();
        solver.smc = smc;
        solver.use_full_inertia_tensor = false;
        let gravity = Vec3::new(0., 0., GRAVITY);
        (sys.set_solver_settings(solver) && sys.set_gravity(gravity))
            .then(|| Self::Smc(Box::new(sys)))
    }

    /// The NSC system of the node: 200 sliding iterations of APGD, no
    /// compliance, no limit on the recovery speed, tolerance 0.1, 100
    /// iterations for the bilateral constraints and diagonal inertia.
    pub(super) fn nsc(collision: CollisionSystem) -> Option<Self> {
        let mut system = SystemNsc::new();
        *system.collision_mut() = collision;
        system.set_solver_settings(SolverSettings {
            solver_mode: Mode::Sliding,
            max_iteration_normal: 0,
            max_iteration_sliding: 200,
            max_iteration_spinning: 0,
            max_iteration_bilateral: 100,
            alpha: 0.,
            contact_recovery_speed: -1.,
            use_full_inertia_tensor: false,
            tolerance: 0.1,
            ..*system.solver_settings()
        });
        system.change_solver_type(SolverType::Apgd);
        let gravity = Vec3::new(0., 0., GRAVITY);
        system.set_gravity(gravity).then(|| {
            Self::Nsc(Box::new(NscSystem {
                system,
                start: 0.,
                forces: Vec::new(),
            }))
        })
    }

    /// The SMC system, for its contact history and materials.
    pub fn as_smc(&self) -> Option<&SystemSmc> {
        match self {
            Self::Smc(s) => Some(s),
            Self::Nsc(_) => None,
        }
    }

    /// `AddBody` with the family bits and mask of the collision model. None,
    /// with nothing added, for a body without shapes, a material of the other
    /// contact method or a body that the system refuses.
    pub(super) fn add_body(
        &mut self,
        body: RigidBody,
        (family, mask): (i16, i16),
        shapes: &[(ShapeInstance, ContactMaterial)],
    ) -> Option<usize> {
        if shapes.is_empty() {
            return None;
        }
        let shape = |(s, m): &(ShapeInstance, ContactMaterial)| (s.clone(), *m);
        match self {
            Self::Smc(sys) => {
                let shapes: Option<Vec<_>> = shapes
                    .iter()
                    .map(|e| match shape(e) {
                        (s, ContactMaterial::Smc(m)) => Some((s, m)),
                        _ => None,
                    })
                    .collect();
                sys.add_body_in_family(body, family, mask, &shapes?)
            }
            Self::Nsc(n) => {
                let shapes: Option<Vec<_>> = shapes
                    .iter()
                    .map(|e| match shape(e) {
                        (s, ContactMaterial::Nsc(m)) => Some((s, m)),
                        _ => None,
                    })
                    .collect();
                let id = n.system.add_body(body, &shapes?)?;
                n.system.collision_mut().set_family(id, family, mask);
                n.forces.clear();
                Some(id)
            }
        }
    }

    /// The bodies: the container, the particles, then the proxies.
    pub fn bodies(&self) -> &[RigidBody] {
        match self {
            Self::Smc(s) => s.bodies(),
            Self::Nsc(n) => n.system.bodies(),
        }
    }

    pub(super) fn body_mut(&mut self, index: usize) -> Option<&mut RigidBody> {
        match self {
            Self::Smc(s) => s.body_mut(index),
            Self::Nsc(n) => n.system.body_mut(index),
        }
    }

    /// Move the triangle shapes of body `index`: their vertices relative to
    /// the body. False, unchanged, for a body with another number of triangles
    /// or vertices that the collision system refuses.
    pub(super) fn set_triangles(&mut self, index: usize, triangles: &[[Vec3; 3]]) -> bool {
        match self {
            Self::Smc(s) => s.set_body_triangles(index, triangles),
            Self::Nsc(n) => n.system.set_body_triangles(index, triangles),
        }
    }

    /// `SetNumThreads(count)`: the count that the system keeps.
    pub(super) fn set_num_threads(&mut self, count: i32) {
        match self {
            Self::Smc(s) => s.set_num_threads(count, 0, 0),
            Self::Nsc(n) => n.system.set_num_threads(count, 0, 0),
        }
    }

    /// Refuse a step with more contacts than `limit`. False, unchanged, above
    /// the limit of the system.
    pub(super) fn set_contact_limit(&mut self, limit: usize) -> bool {
        match self {
            Self::Smc(s) => s.set_contact_limit(limit),
            Self::Nsc(n) => n.system.set_contact_limit(limit),
        }
    }

    /// `GetChTime`, s.
    pub fn time(&self) -> f64 {
        match self {
            Self::Smc(s) => s.time(),
            Self::Nsc(n) => n.system.time() - n.start,
        }
    }

    /// `SetChTime(0)`.
    pub(super) fn reset_time(&mut self) {
        match self {
            Self::Smc(s) => {
                s.set_time(0.);
            }
            Self::Nsc(n) => n.start = n.system.time(),
        }
    }

    /// The rigid contacts of the last step.
    pub fn contacts(&self) -> &[RigidContact] {
        match self {
            Self::Smc(s) => s.contacts(),
            Self::Nsc(n) => n.system.contacts(),
        }
    }

    /// `GetBodyContactForce` (world frame, N) and `GetBodyContactTorque`
    /// (body frame, N m) of body `index` from the last step; zero without one.
    pub fn contact_load(&self, index: usize) -> (Vec3, Vec3) {
        match self {
            Self::Smc(s) => s.contact_load(index),
            Self::Nsc(n) => match n.forces.as_chunks::<6>().0.get(index) {
                Some(&[a, b, c, d, e, f]) => (Vec3::new(a, b, c), Vec3::new(d, e, f)),
                None => (Vec3::ZERO, Vec3::ZERO),
            },
        }
    }

    /// `DoStepDynamics(h)`, for NSC followed by `CalculateContactForces`.
    /// Returns the number of contacts.
    pub(super) fn step(&mut self, h: f64) -> Result<usize, CosimError> {
        match self {
            Self::Smc(s) => Ok(s.step(h).ok_or_else(failed)?.contacts),
            Self::Nsc(n) => {
                let report = n.system.step(h).ok_or_else(failed)?;
                n.forces = n.system.contact_forces().ok_or_else(failed)?;
                Ok(report.contacts)
            }
        }
    }
}

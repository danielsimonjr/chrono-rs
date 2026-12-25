// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! Solver settings and measures of Chrono::Multicore: `solver_settings` and
//! `settings_container` of ChSettings.h, `solver_measures` of ChMeasures.h
//! and the enums `SolverType` and `SolverMode` of ChMulticoreDefines.h.
//! The collision part of `collision_settings` lives in
//! [`crate::collision::system::CollisionSystem`].

use super::particles::ParticleNeighbors;
use super::smc;
use super::solver::Outcome;
use super::Mode;
use crate::collision::system::{BodyState, CollisionOutcome, CollisionSystem};
use crate::math::Vec3;

/// `LoggingLevel` of ChMulticoreDefines.h, with its C++ values. Nothing in
/// Chrono::Multicore reads one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[repr(i32)]
pub enum LoggingLevel {
    /// `LOG_NONE`.
    None = 0,
    /// `LOG_INFO`.
    Info = 1,
    /// `LOG_TRACE`.
    Trace = 2,
    /// `LOG_WARNING`.
    Warning = 3,
    /// `LOG_ERROR`.
    Error = 4,
}

impl LoggingLevel {
    /// Every level in the order of its value.
    pub const ALL: [Self; 5] = [
        Self::None,
        Self::Info,
        Self::Trace,
        Self::Warning,
        Self::Error,
    ];
}

/// `SolverType` of ChMulticoreDefines.h: the iterations of the
/// `ChSolverMulticore*` classes, then the values that name no solver class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolverType {
    /// ChSolverMulticoreAPGD.
    Apgd,
    /// ChSolverMulticoreAPGDREF.
    ApgdRef,
    /// ChSolverMulticoreBB.
    Bb,
    /// ChSolverMulticoreSPGQP.
    Spgqp,
    /// ChSolverMulticoreJacobi.
    Jacobi,
    /// ChSolverMulticoreGS.
    GaussSeidel,
    /// ChSolverMulticoreCG (no projection).
    ConjugateGradient,
    /// ChSolverMulticoreMinRes (no projection).
    MinRes,
    /// `STEEPEST_DESCENT`: names no solver (see [`Self::has_solver`]).
    SteepestDescent,
    /// `GRADIENT_DESCENT`: names no solver.
    GradientDescent,
    /// `CONJUGATE_GRADIENT_SQUARED`: names no solver.
    ConjugateGradientSquared,
    /// `BICONJUGATE_GRADIENT`: names no solver.
    BiconjugateGradient,
    /// `BICONJUGATE_GRADIENT_STAB`: names no solver.
    BiconjugateGradientStab,
    /// `QUASI_MINIMUM_RESIDUAL`: names no solver.
    QuasiMinimumResidual,
    /// `PDIP`: names no solver.
    Pdip,
}

impl SolverType {
    /// False for the values of the C++ enum that name no solver class:
    /// `ChangeSolverType` creates no solver for them
    /// (ChIterativeSolverMulticoreNSC.cpp:371-397) and the step would run
    /// the solver it deleted. A system refuses them.
    pub fn has_solver(self) -> bool {
        !matches!(
            self,
            Self::SteepestDescent
                | Self::GradientDescent
                | Self::ConjugateGradientSquared
                | Self::BiconjugateGradient
                | Self::BiconjugateGradientStab
                | Self::QuasiMinimumResidual
                | Self::Pdip
        )
    }
}

/// `solver_settings` of ChSettings.h. Speeds in m/s, the step in s.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SolverSettings {
    pub tolerance: f64,
    /// Exit when the projected residual falls below this value.
    pub tol_speed: f64,
    /// Exit on the objective instead when `test_objective` is set.
    pub tolerance_objective: f64,
    pub update_rhs: bool,
    pub test_objective: bool,
    /// Compliance time constant added to the step for the bias, in s.
    pub alpha: f64,
    pub contact_recovery_speed: f64,
    pub bilateral_clamp_speed: f64,
    pub clamp_bilaterals: bool,
    pub compute_n: bool,
    pub use_full_inertia_tensor: bool,
    pub max_iteration: u32,
    pub max_iteration_normal: u32,
    pub max_iteration_sliding: u32,
    pub max_iteration_spinning: u32,
    pub max_iteration_bilateral: u32,
    pub solver_type: SolverType,
    pub solver_mode: Mode,
    pub local_solver_mode: Mode,
    /// `contact_force_model`, `adhesion_force_model`,
    /// `tangential_displ_mode`, `use_material_properties`,
    /// `characteristic_vel` and the three minimum speeds of the SMC kernel.
    /// Its `step` is the kernel's own copy of the step size.
    pub smc: smc::Settings,
    pub cache_step_length: bool,
    pub precondition: bool,
    pub use_power_iteration: bool,
    pub max_power_iteration: i32,
    pub power_iter_tolerance: f64,
    pub skip_residual: i32,
}

impl Default for SolverSettings {
    /// The values of the `solver_settings` constructor.
    fn default() -> Self {
        Self {
            tolerance: 1e-4,
            tol_speed: 1e-4,
            tolerance_objective: 1e-6,
            update_rhs: false,
            test_objective: false,
            alpha: 0.2,
            contact_recovery_speed: 0.6,
            bilateral_clamp_speed: 0.6,
            clamp_bilaterals: true,
            compute_n: false,
            use_full_inertia_tensor: true,
            max_iteration: 100,
            max_iteration_normal: 0,
            max_iteration_sliding: 100,
            max_iteration_spinning: 0,
            max_iteration_bilateral: 100,
            solver_type: SolverType::Apgd,
            solver_mode: Mode::Sliding,
            local_solver_mode: Mode::Normal,
            smc: smc::Settings::default(),
            cache_step_length: false,
            precondition: false,
            use_power_iteration: false,
            max_power_iteration: 15,
            power_iter_tolerance: 0.1,
            skip_residual: 1,
        }
    }
}

/// `settings_container` of ChSettings.h without the thread bounds, whose
/// maximum is the processor count of the machine (`omp_get_num_procs`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    pub solver: SolverSettings,
    /// Integration step in s, default 0.01.
    pub step_size: f64,
    /// Gravitational acceleration in m/s², left unset (zero) by the C++.
    pub gravity: [f64; 3],
    /// `SystemType::SYSTEM_NSC` when false.
    pub smooth_contact: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            solver: SolverSettings::default(),
            step_size: 0.01,
            gravity: [0.; 3],
            smooth_contact: false,
        }
    }
}

/// `solver_measures` of ChMeasures.h: values that a solve leaves behind.
#[derive(Clone, Debug, PartialEq)]
pub struct SolverMeasures {
    pub total_iteration: i32,
    pub residual: f64,
    pub objective_value: f64,
    pub old_objective_value: f64,
    pub bilateral_apgd_step_length: f64,
    pub normal_apgd_step_length: f64,
    pub sliding_apgd_step_length: f64,
    pub spinning_apgd_step_length: f64,
    pub lambda_max: f64,
    /// Residual after each iteration (`maxd_hist`).
    pub maxd_hist: Vec<f64>,
    /// Second value of `AtIterationEnd`, mostly the objective.
    pub maxdeltalambda_hist: Vec<f64>,
    /// Five lists that C++ declares and never fills; empty here too.
    pub time: Vec<f64>,
    pub apgd_beta: Vec<f64>,
    pub apgd_step: Vec<f64>,
    pub apgd_step_time: Vec<f64>,
    pub violation: Vec<f64>,
}

impl Default for SolverMeasures {
    fn default() -> Self {
        Self {
            total_iteration: 0,
            residual: 0.,
            objective_value: 0.,
            old_objective_value: 0.,
            bilateral_apgd_step_length: 1.,
            normal_apgd_step_length: 1.,
            sliding_apgd_step_length: 1.,
            spinning_apgd_step_length: 1.,
            lambda_max: 0.,
            maxd_hist: Vec::new(),
            maxdeltalambda_hist: Vec::new(),
            time: Vec::new(),
            apgd_beta: Vec::new(),
            apgd_step: Vec::new(),
            apgd_step_time: Vec::new(),
            violation: Vec::new(),
        }
    }
}

impl SolverMeasures {
    // The start of RunTimeStep: the count and the histories are cleared, the
    // other values stay.
    pub(super) fn restarted(&self) -> Self {
        Self {
            total_iteration: 0,
            maxd_hist: Vec::new(),
            maxdeltalambda_hist: Vec::new(),
            ..self.clone()
        }
    }

    // What one solve of a step by `kind` adds. MINRES and CG leave the
    // objective as it was, and CG the residual.
    pub(super) fn add(&mut self, out: &Outcome, kind: SolverType) {
        self.total_iteration += out.iterations as i32;
        if kind != SolverType::ConjugateGradient {
            self.residual = out.residual;
            if kind != SolverType::MinRes {
                self.objective_value = out.objective;
            }
        }
        self.maxd_hist.extend_from_slice(&out.maxd_hist);
        self.maxdeltalambda_hist
            .extend_from_slice(&out.maxdeltalambda_hist);
    }

    /// `ChIterativeSolverMulticore::GetResidual`: the last entry of
    /// `maxd_hist`, 0 for an empty history.
    pub fn last_residual(&self) -> f64 {
        self.maxd_hist.last().copied().unwrap_or(0.)
    }
}

/// `collision_measures` of ChMeasures.h, which `PostProcess` of
/// ChCollisionSystemChronoMulticore copies from the collision data after
/// every step. Lengths in m, points in the world frame. A step without a
/// colliding shape keeps the values, and one without particles those of the
/// particles.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CollisionMeasures {
    /// The grid: the bounds of the shapes and particles, inflated.
    pub min_bounding_point: Vec3,
    pub max_bounding_point: Vec3,
    pub global_origin: Vec3,
    pub bin_size: Vec3,
    pub inv_bin_size: Vec3,
    /// Bins that hold a shape.
    pub number_of_bins_active: usize,
    /// Pairs of a shape and a bin that it touches. Shapes of bodies that do
    /// not collide count in neither, where C++ bins them.
    pub number_of_bin_intersections: usize,
    /// Pairs of shapes that the broadphase passes on.
    pub number_of_contacts_possible: usize,
    /// Bounds of the shapes of colliding bodies.
    pub rigid_min_bounding_point: Vec3,
    pub rigid_max_bounding_point: Vec3,
    /// Grid of the 3-DOF particles.
    pub part_bins_per_axis: [i64; 3],
    pub part_min_bounding_point: Vec3,
    pub part_max_bounding_point: Vec3,
    /// Grid of tetrahedra: declared in C++ and never set after the
    /// constructor, zero here too.
    pub tet_bins_per_axis: [i64; 3],
    pub tet_min_bounding_point: Vec3,
    pub tet_max_bounding_point: Vec3,
}

impl CollisionMeasures {
    // PostProcess after a run of `system` on `bodies`.
    pub(super) fn updated(
        mut self,
        outcome: &CollisionOutcome,
        system: &CollisionSystem,
        bodies: &[BodyState],
        particles: Option<&ParticleNeighbors>,
    ) -> Self {
        if let Some(grid) = &outcome.grid {
            let b = grid.bin_size;
            self.min_bounding_point = grid.origin;
            self.max_bounding_point = grid.top;
            self.global_origin = grid.origin;
            self.bin_size = b;
            self.inv_bin_size = Vec3::new(1.0 / b.x, 1.0 / b.y, 1.0 / b.z);
            self.number_of_bins_active = grid.entries.chunk_by(|a, b| a.0 == b.0).count();
            self.number_of_bin_intersections = grid.entries.len();
            self.number_of_contacts_possible = grid.pairs.len();
            let boxes = outcome.aabb_min.iter().zip(&outcome.aabb_max);
            let bounds = system
                .shapes()
                .iter()
                .zip(boxes)
                .filter(|(s, _)| bodies[s.body].collide)
                .map(|(_, (lo, hi))| (*lo, *hi))
                .reduce(|(a, b), (lo, hi)| {
                    (
                        Vec3::new(a.x.min(lo.x), a.y.min(lo.y), a.z.min(lo.z)),
                        Vec3::new(b.x.max(hi.x), b.y.max(hi.y), b.z.max(hi.z)),
                    )
                });
            if let Some((lo, hi)) = bounds {
                self.rigid_min_bounding_point = lo;
                self.rigid_max_bounding_point = hi;
            }
        }
        if let Some(n) = particles {
            self.part_bins_per_axis = n.bins_per_axis;
            self.part_min_bounding_point = n.min;
            self.part_max_bounding_point = n.max;
        }
        self
    }
}

/// `measures_container` of ChMeasures.h.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeasuresContainer {
    pub collision: CollisionMeasures,
    pub solver: SolverMeasures,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solver_defaults_match_the_constructor() {
        let s = SolverSettings::default();
        assert_eq!(
            (s.tolerance, s.tol_speed, s.tolerance_objective),
            (1e-4, 1e-4, 1e-6)
        );
        assert!(!s.update_rhs && !s.test_objective && !s.compute_n);
        assert_eq!(
            (s.alpha, s.contact_recovery_speed, s.bilateral_clamp_speed),
            (0.2, 0.6, 0.6)
        );
        assert!(s.clamp_bilaterals && s.use_full_inertia_tensor && s.smc.use_material_properties);
        assert_eq!(
            [
                s.max_iteration,
                s.max_iteration_normal,
                s.max_iteration_sliding
            ],
            [100, 0, 100]
        );
        assert_eq!(
            [s.max_iteration_spinning, s.max_iteration_bilateral],
            [0, 100]
        );
        assert_eq!(s.solver_type, SolverType::Apgd);
        assert_eq!(
            (s.solver_mode, s.local_solver_mode),
            (Mode::Sliding, Mode::Normal)
        );
        assert_eq!(s.smc.model, smc::ForceModel::Hertz);
        assert_eq!(s.smc.adhesion, smc::AdhesionModel::Constant);
        assert_eq!(s.smc.displacement, smc::Displacement::OneStep);
        assert_eq!(s.smc.characteristic_velocity, 1.);
        let speeds = [
            s.smc.min_slip_velocity,
            s.smc.min_roll_velocity,
            s.smc.min_spin_velocity,
        ];
        assert_eq!(speeds, [1e-4; 3]);
        assert!(!s.cache_step_length && !s.precondition && !s.use_power_iteration);
        assert_eq!(
            (
                s.max_power_iteration,
                s.power_iter_tolerance,
                s.skip_residual
            ),
            (15, 0.1, 1)
        );
    }

    #[test]
    fn container_and_measure_defaults() {
        let c = Settings::default();
        assert_eq!(c.step_size, 0.01);
        assert_eq!(c.gravity, [0.; 3]);
        assert!(!c.smooth_contact);
        assert_eq!(c.solver, SolverSettings::default());
        let m = SolverMeasures::default();
        assert_eq!(
            (m.total_iteration, m.residual, m.objective_value),
            (0, 0., 0.)
        );
        assert_eq!(
            [
                m.bilateral_apgd_step_length,
                m.normal_apgd_step_length,
                m.sliding_apgd_step_length,
                m.spinning_apgd_step_length
            ],
            [1.; 4]
        );
        assert_eq!((m.old_objective_value, m.lambda_max), (0., 0.));
        assert!(m.maxd_hist.is_empty() && m.maxdeltalambda_hist.is_empty());
    }
}

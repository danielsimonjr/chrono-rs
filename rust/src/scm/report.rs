//! What SCMTerrain reports about its last step and where it computes one
//! (SCMTerrain.h): the back-ends and `GpuSettings`, the step timers and the
//! text of `PrintStepStatistics`.
//!
//! The library reads no clock of its own. [Grid::set_clock] times the steps
//! of a native program; [PhasedStep] does the soil work of one step phase by
//! phase, for a caller such as the page of a Wasm module that reads its own
//! clock between the phases.
use super::{cpu_law, Evaluation, Grid};
use crate::{
    cxx_text::stream,
    physics::{Body, System},
};
use std::fmt::Write;

/// Where SCMTerrain computes a stage of a step (`SCMTerrain::Backend`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Backend {
    /// The GPU for a step of at least [GpuSettings::min_hits] ray hits.
    #[default]
    Auto,
    Cpu,
    /// The GPU for every step that it supports.
    Gpu,
}

impl Backend {
    /// The value of the C++ enumeration: 0 AUTO, 1 CPU, 2 GPU.
    pub fn from_index(index: u32) -> Option<Self> {
        [Self::Auto, Self::Cpu, Self::Gpu]
            .get(index as usize)
            .copied()
    }
}

/// `SCMTerrain::GpuSettings`. Only `min_hits` changes a step here; the others
/// are kept for the caller of a GPU law, as a build without a GPU keeps them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GpuSettings {
    /// Fewest ray hits for GPU contact forces with [Backend::Auto].
    pub min_hits: usize,
    /// Initial capacity of the hit buffers.
    pub reserve_hits: usize,
    /// Asynchronous transfers.
    pub asynchronous: bool,
    /// Print the timings of the first steps.
    pub profile: bool,
    /// Ray casting in double precision.
    pub raycast_fp64: bool,
}

impl Default for GpuSettings {
    fn default() -> Self {
        Self {
            min_hits: 8192,
            reserve_hits: 65536,
            asynchronous: true,
            profile: false,
            raycast_fp64: false,
        }
    }
}

/// Seconds of each part of the last step (`SCMTerrain::GetTimer...`, which
/// give milliseconds).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StepTimers {
    pub active_domains: f64,
    /// The intersections of the rays with the bodies and surfaces.
    pub ray_testing: f64,
    /// `ray_testing` and the list of the nodes that the rays hit.
    pub ray_casting: f64,
    pub contact_patches: f64,
    pub contact_forces: f64,
    /// The sum of the next three.
    pub bulldozing: f64,
    pub bulldozing_boundary: f64,
    pub bulldozing_domain: f64,
    pub bulldozing_erosion: f64,
    /// The commit of the nodes and of the visualization mesh.
    pub visualization: f64,
}

impl StepTimers {
    pub(super) fn add(&mut self, phase: Phase, seconds: f64) {
        match phase {
            Phase::ActiveDomains => self.active_domains += seconds,
            Phase::RayTesting => {
                self.ray_testing += seconds;
                self.ray_casting += seconds;
            }
            Phase::RayHits => self.ray_casting += seconds,
            Phase::ContactPatches => self.contact_patches += seconds,
            Phase::ContactForces => self.contact_forces += seconds,
            Phase::RaiseBoundary => {
                self.bulldozing_boundary += seconds;
                self.bulldozing += seconds;
            }
            Phase::ErosionDomain => {
                self.bulldozing_domain += seconds;
                self.bulldozing += seconds;
            }
            Phase::Erosion => {
                self.bulldozing_erosion += seconds;
                self.bulldozing += seconds;
            }
            Phase::Visualization => self.visualization += seconds,
        }
    }
}

// The parts of a step in the order of SCMLoader::ComputeInternalForces.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Phase {
    ActiveDomains,
    RayTesting,
    RayHits,
    ContactPatches,
    ContactForces,
    RaiseBoundary,
    ErosionDomain,
    Erosion,
    Visualization,
}

impl Phase {
    // The phases that leave the grid unchanged.
    pub(super) const EVALUATION: [Self; 8] = [
        Self::ActiveDomains,
        Self::RayTesting,
        Self::RayHits,
        Self::ContactPatches,
        Self::ContactForces,
        Self::RaiseBoundary,
        Self::ErosionDomain,
        Self::Erosion,
    ];
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Report {
    clock: Option<fn() -> u64>,
    timers: StepTimers,
    ray_cast: Backend,
    contact_force: Backend,
    gpu: GpuSettings,
    pub(super) gpu_steps: usize,
}

impl Report {
    // Nanoseconds from a fixed instant; no clock reads as 0.
    pub(super) fn now(&self) -> u64 {
        self.clock.map_or(0, |read| read())
    }

    pub(super) fn since(&self, start: u64) -> f64 {
        self.now().saturating_sub(start) as f64 * 1e-9
    }

    // The times of an accepted step whose commit began at `start`.
    pub(super) fn accept(&mut self, mut timers: StepTimers, start: u64) {
        if self.clock.is_some() {
            timers.add(Phase::Visualization, self.since(start));
            self.timers = timers;
        }
    }

    pub(super) fn qualifies(&self, hits: usize) -> bool {
        match self.contact_force {
            Backend::Auto => hits >= self.gpu.min_hits,
            Backend::Cpu => false,
            Backend::Gpu => true,
        }
    }
}

impl Grid {
    /// `SCMTerrain::SetBackend`: the back-end of both stages.
    pub fn set_backend(&mut self, backend: Backend) {
        self.set_ray_cast_backend(backend);
        self.set_contact_force_backend(backend);
    }

    /// `SCMTerrain::SetRayCastBackend`. The setting is kept and changes no
    /// step: the rays of every step are cast on the CPU, as in a C++ build
    /// without a GPU.
    pub fn set_ray_cast_backend(&mut self, backend: Backend) {
        self.report.ray_cast = backend;
    }

    /// `SCMTerrain::SetContactForceBackend`: which steps of [Self::step_on]
    /// call the GPU law. A step of a [crate::physics::System] uses the CPU.
    pub fn set_contact_force_backend(&mut self, backend: Backend) {
        self.report.contact_force = backend;
    }

    pub fn ray_cast_backend(&self) -> Backend {
        self.report.ray_cast
    }

    pub fn contact_force_backend(&self) -> Backend {
        self.report.contact_force
    }

    pub fn set_gpu_settings(&mut self, settings: GpuSettings) {
        self.report.gpu = settings;
    }

    pub fn gpu_settings(&self) -> GpuSettings {
        self.report.gpu
    }

    /// `SCMTerrain::GetNumContactForceGpuSteps`: the steps whose stresses the
    /// law of [Self::step_on] gave.
    pub fn contact_force_gpu_steps(&self) -> usize {
        self.report.gpu_steps
    }

    /// `SCMTerrain::GetNumRaycastGpuSteps`: always 0. The rays of a step are
    /// cast on the CPU whatever [Self::ray_cast_backend] asks for, as in a
    /// compiled build without a GPU.
    pub fn ray_cast_gpu_steps(&self) -> usize {
        0
    }

    /// The clock of [Self::step_timers]: nanoseconds from a fixed instant.
    /// None, the default, leaves the timers as they are, at first zero.
    pub fn set_clock(&mut self, clock: Option<fn() -> u64>) {
        self.report.clock = clock;
    }

    /// The times of the last accepted step, or those that
    /// [Self::set_step_timers] gave.
    pub fn step_timers(&self) -> StepTimers {
        self.report.timers
    }

    /// Set the times that [Self::step_statistics] prints, from the clock of a
    /// caller that runs a [PhasedStep]. False, with the times unchanged, for
    /// a time that is negative or not finite.
    pub fn set_step_timers(&mut self, timers: StepTimers) -> bool {
        let t = &timers;
        let ok = [
            t.active_domains,
            t.ray_testing,
            t.ray_casting,
            t.contact_patches,
            t.contact_forces,
            t.bulldozing,
            t.bulldozing_boundary,
            t.bulldozing_domain,
            t.bulldozing_erosion,
            t.visualization,
        ]
        .iter()
        .all(|v| (0.0..f64::INFINITY).contains(v));
        if ok {
            self.report.timers = timers;
        }
        ok
    }

    /// The text of `SCMTerrain::PrintStepStatistics`: the timers in
    /// milliseconds and the counters of the last step.
    pub fn step_statistics(&self) -> String {
        let (t, stats) = (self.report.timers, self.stats());
        let mut out = String::from(" Timers (ms):\n");
        for (label, seconds) in [
            ("  Moving patches:          ", t.active_domains),
            ("  Ray testing:             ", t.ray_testing),
            ("  Ray casting:             ", t.ray_casting),
            ("  Contact patches:         ", t.contact_patches),
            ("  Contact forces:          ", t.contact_forces),
            ("  Bulldozing:              ", t.bulldozing),
            ("     Raise boundary:       ", t.bulldozing_boundary),
            ("     Compute domain:       ", t.bulldozing_domain),
            ("     Apply erosion:        ", t.bulldozing_erosion),
            ("  Visualization:           ", t.visualization),
        ] {
            let _ = writeln!(out, " {label}{}", stream(1e3 * seconds));
        }
        out.push_str(" Counters:\n");
        for (label, count) in [
            ("casts:       ", stats.ray_casts),
            ("hits:        ", stats.hits),
        ] {
            let _ = writeln!(out, "   Number ray {label} {count}");
        }
        let _ = writeln!(out, "   Number contact patches:  {}", stats.patches);
        let _ = writeln!(
            out,
            "   Number erosion nodes:    {}",
            self.erosion_node_count()
        );
        let deformed = self.deformed_node_count();
        let _ = writeln!(
            out,
            "   Number deformed nodes:   {deformed}  (cumulative, never evicted)"
        );
        out
    }
}

/// The soil work that the next step of a system does, one phase at a time
/// and on copies, so that a caller can read its own clock between the phases.
/// The system does not change. The phases are, in order, the active domains,
/// the ray tests, the list of the hits, the contact patches, the contact
/// forces, the raised boundary, the erosion domain, the erosion and the
/// update of the nodes and of the visualization mesh.
pub struct PhasedStep {
    grid: Grid,
    bodies: Vec<Body>,
    work: Option<Evaluation>,
    done: usize,
}

impl PhasedStep {
    /// Number of phases.
    pub const PHASES: usize = Phase::EVALUATION.len() + 1;

    /// Most nodes of a grid, half of the largest one: the copy doubles the
    /// memory of the grid. [Grid::set_clock] times a grid of any size.
    pub const MAX_NODES: usize = 1 << 17;

    /// The work of a step of `dt` seconds from the present state of `sys`.
    /// None without a grid, for a grid above [Self::MAX_NODES] and for a step
    /// that is not positive.
    pub fn new(sys: &System, dt: f64) -> Option<Self> {
        if !(dt > 0. && dt.is_finite()) {
            return None;
        }
        let grid = sys.scm()?;
        let [columns, rows] = grid.dimensions();
        if columns * rows > Self::MAX_NODES {
            return None;
        }
        let grid = grid.clone();
        let bodies: Vec<Body> = sys.bodies().iter().map(Body::snapshot).collect();
        let work = Some(grid.begin(&bodies, dt)?);
        Some(Self {
            grid,
            bodies,
            work,
            done: 0,
        })
    }

    /// Do the next phase. False after the last one, and for work that the
    /// grid rejects, which ends the step.
    pub fn advance(&mut self) -> bool {
        let Some(mut work) = self.work.take() else {
            return false;
        };
        if let Some(&phase) = Phase::EVALUATION.get(self.done) {
            let bodies = &mut self.bodies;
            let mut law = |_, soil: &_, dt, hits: &[_]| cpu_law(soil, dt, hits);
            let done = (self.grid).run(phase, &mut work, bodies, &mut law, None);
            if done.is_none() {
                return false;
            }
            self.work = Some(work);
        } else {
            self.grid.commit(work.trial);
        }
        self.done += 1;
        true
    }

    /// The times of the phases from the seconds of each, in order.
    pub fn timers(seconds: [f64; Self::PHASES]) -> StepTimers {
        let mut timers = StepTimers::default();
        let phases = Phase::EVALUATION.into_iter().chain([Phase::Visualization]);
        for (phase, value) in phases.zip(seconds) {
            timers.add(phase, value);
        }
        timers
    }
}

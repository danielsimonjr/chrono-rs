//! `CRMTerrain` of `src/chrono_vehicle/terrain/CRMTerrain.cpp`: a continuum granular (CRM)
//! patch built by `ChFsiProblemCartesian` and, as a moving patch, relocated ahead of a
//! monitored body.
//!
//! [CrmTerrain::moving_patch] is `ConstructMovingPatch` followed by `Initialize`: a block of
//! particles with its bottom corner at the origin, walls on every side but the top, and the
//! default computational domain. [CrmTerrain::synchronize] is `Synchronize`: when the body is
//! closer than the buffer distance to the front, the walls and the domain move forward by
//! `shift + 1` grid cells and the particles of the rear slab move onto the grid points ahead of
//! the front, with their state reset (`sph::relocator`). Lengths are in m, densities in kg/m³,
//! viscosities in Pa·s. The particle dynamics run elsewhere (`sph::crm`); the markers here are
//! the state that a step reads and writes. [CrmTerrain::system] builds the explicit SPH step
//! (`sph::run::System`) on the same grids, with rigid bodies processed into it, and
//! [CrmTerrain::synchronize_system] moves the patch in that system in place of the markers here.
//!
//! Upstream, `Synchronize` moves the walls, the domain and `shift + 1` columns of particles by
//! `shift + 1` cells but advances the rear and front indices by `shift` only
//! (CRMTerrain.cpp:159-160). From the second move on, the source slab starts one column behind
//! the particles and the destination one column inside them, so particles land on occupied grid
//! points (1 m patch, spacing 0.1 m, shift 0.3 m: 9 coincident particles after the second move),
//! and with a shift below half the spacing the particles stop following the walls. The indices
//! advance by `shift + 1` here; [CrmTerrain::set_compiled_quirks] restores the compiled update.
//! The relocator functors of SphParticleRelocator.cu reset every marker array of a moved particle
//! but its Cam-Clay state (pcEvSv), against their own comment; [CrmTerrain::synchronize_system]
//! resets it too unless the compiled quirks are on.

use crate::geometry::{Aabb, IntAabb};
use crate::math::Vec3;
use crate::sph::dynamics::Marker;
use crate::sph::problem::{box_side, cells, BcType, Error, Grid, Problem, ALL_SIDES};
use crate::sph::relocator::{self, DefaultProperties, Tau};
use crate::sph::run::{self, ProblemBody, System};

/// The moving-patch parameters of `CRMTerrain`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MovingPatch {
    /// Distance (m) from the front at which the patch moves.
    pub buffer: f64,
    /// `m_Ishift`, `m_Irear`, `m_Ifront`: the shift and the rear and front X grid indices.
    pub shift: i32,
    pub rear: i32,
    pub front: i32,
    /// `m_rearAABB` (the source slab), `m_frontAABB` and `m_IfrontAABB` (the destination).
    pub rear_box: Aabb,
    pub front_box: Aabb,
    pub front_grid: IntAabb,
}

/// `CRMTerrain` with a moving patch.
#[derive(Clone, Debug, PartialEq)]
pub struct CrmTerrain {
    spacing: f64,
    props: DefaultProperties,
    sph: Vec<Marker>,
    sph_tau: Vec<Tau>,
    bce: Vec<Marker>,
    bce_tau: Vec<Tau>,
    domain: Aabb,
    bc: [BcType; 3],
    patch: MovingPatch,
    moved: bool,
    compiled_quirks: bool,
    /// The grids of `ConstructMovingPatch`, before `Initialize`, for [CrmTerrain::system].
    problem: Problem,
}

/// One move of the patch: the next rear and front indices and the shift (m) of the walls.
struct Move {
    rear: i32,
    front: i32,
    step: f64,
}

fn markers(points: &[Vec3], code: f64, props: DefaultProperties) -> (Vec<Marker>, Vec<Tau>) {
    let m = points
        .iter()
        .map(|&position| Marker {
            position,
            velocity: Vec3::ZERO,
            rho_pres_mu: [props.rho0, 0., props.mu0, code],
        })
        .collect();
    (m, vec![[Vec3::ZERO; 2]; points.len()])
}

impl CrmTerrain {
    /// Select the marker layout for a body passed to [Self::system].
    /// See [Problem::set_body_grid_bce].
    pub fn set_body_grid_bce(&mut self, body: usize, use_grid: bool) {
        self.problem.set_body_grid_bce(body, use_grid);
    }

    /// `CRMTerrain(sys, spacing)`, `ConstructMovingPatch(box_size, body, buffer_distance,
    /// shift_distance)` and `Initialize()` with `layers` boundary layers, reference density
    /// `rho0` and viscosity `mu0`.
    pub fn moving_patch(
        spacing: f64,
        layers: usize,
        props: DefaultProperties,
        box_size: Vec3,
        buffer_distance: f64,
        shift_distance: f64,
    ) -> Result<Self, Error> {
        let finite = [props.rho0, props.mu0, buffer_distance, shift_distance]
            .iter()
            .all(|x| x.is_finite());
        if !finite || props.rho0 <= 0. || props.mu0 < 0. || shift_distance < 0. {
            return Err(Error::InvalidInput);
        }
        let mut problem =
            Problem::new(Grid::Cartesian, spacing, layers).ok_or(Error::InvalidInput)?;
        let cells = |x: f64| cells(x, spacing);
        let (size_y, size_z) = (cells(box_size.y)?, cells(box_size.z)?);
        let shift = cells(shift_distance)?;
        let front = cells(box_size.x)?;
        problem.construct_box(
            box_size,
            Vec3::new(box_size.x / 2., box_size.y / 2., 0.),
            ALL_SIDES & !box_side::Z_POS,
        )?;
        let m = problem.initialize()?;
        let s = spacing;
        let mut patch = MovingPatch {
            buffer: buffer_distance,
            shift,
            rear: 0,
            front,
            rear_box: Aabb {
                min: Vec3::new(0., -s / 2., -s / 2.),
                max: Vec3::new(
                    0.,
                    s / 2. + s * f64::from(size_y),
                    s / 2. + s * f64::from(size_z),
                ),
            },
            front_box: Aabb {
                min: Vec3::ZERO,
                max: Vec3::new(0., s * f64::from(size_y), s * f64::from(size_z)),
            },
            front_grid: IntAabb {
                min: [0, 0, 0],
                max: [0, size_y, size_z],
            },
        };
        Self::update_boxes(&mut patch, s);
        let (sph, sph_tau) = markers(&m.sph, -1., props);
        let (bce, bce_tau) = markers(&m.bce, 0., props);
        Ok(Self {
            spacing,
            props,
            sph,
            sph_tau,
            bce,
            bce_tau,
            domain: m.domain,
            bc: m.bc,
            patch,
            moved: false,
            compiled_quirks: false,
            problem,
        })
    }

    /// The explicit SPH step on the grids of the patch (`ChFsiProblemSPH::Initialize` with the
    /// rigid bodies of `bodies`, see [System::from_problem]); `config.d0` must be the spacing of
    /// the patch, `props` gives the initial particle state. The relocated particles take the
    /// density and viscosity of `config`.
    pub fn system(
        &self,
        config: run::Config,
        props: &crate::sph::problem::ParticleProperties,
        bodies: &[ProblemBody],
    ) -> Result<(System, Vec<usize>), Error> {
        System::from_problem(&mut self.problem.clone(), config, props, bodies)
    }

    /// `UpdateAABBs`: the source and destination boxes of the next move.
    fn update_boxes(p: &mut MovingPatch, s: f64) {
        let rear = s * f64::from(p.rear);
        let front = s * f64::from(p.front);
        let shift = s * f64::from(p.shift);
        p.rear_box.min.x = rear - s / 2.;
        p.rear_box.max.x = rear + shift + s / 2.;
        p.front_box.min.x = front;
        p.front_box.max.x = front + shift;
        p.front_grid.min[0] = p.front + 1;
        p.front_grid.max[0] = p.front + 1 + p.shift;
    }

    /// `Synchronize(time)` with the X position (m) of the monitored body. Returns whether the
    /// patch moved; a non-finite position moves nothing.
    pub fn synchronize(&mut self, body_x: f64) -> bool {
        self.moved = false;
        let Some(mv) = self.next_move(body_x) else {
            return false;
        };
        let s = self.spacing;
        relocator::shift(
            &mut self.bce,
            &mut self.bce_tau,
            Vec3::new(mv.step, 0., 0.),
            self.props,
        );
        let (lo, hi) = (self.patch.rear_box.min, self.patch.rear_box.max);
        relocator::move_aabb_to_aabb(
            &mut self.sph,
            &mut self.sph_tau,
            lo,
            hi,
            self.patch.front_grid,
            s,
            self.props,
        );
        self.commit(mv);
        true
    }

    /// [Self::synchronize] on the marker state of `system` (built by [Self::system]) instead of
    /// the markers here: the walls, the rear slab of particles and the computational domain of
    /// the system move ([System::move_patch]). Returns whether the patch moved; with the system
    /// rejecting the move (a non-finite position), nothing changes.
    pub fn synchronize_system(&mut self, system: &mut System, body_x: f64) -> bool {
        self.moved = false;
        let Some(mv) = self.next_move(body_x) else {
            return false;
        };
        let p = &self.patch;
        let moved = system.move_patch(
            Vec3::new(mv.step, 0., 0.),
            p.rear_box.min,
            p.rear_box.max,
            p.front_grid,
            self.spacing,
            self.compiled_quirks,
        );
        if moved.is_none() {
            return false;
        }
        self.commit(mv);
        true
    }

    /// The move of `Synchronize` for the body at `body_x` (m), or None when the body is at least
    /// the buffer distance from the front, its position is not finite or the indices overflow.
    fn next_move(&self, body_x: f64) -> Option<Move> {
        let s = self.spacing;
        let dist = s * f64::from(self.patch.front) - body_x;
        if !dist.is_finite() || dist >= self.patch.buffer {
            return None;
        }
        let advance = if self.compiled_quirks {
            self.patch.shift
        } else {
            self.patch.shift + 1
        };
        let rear = self.patch.rear.checked_add(advance)?;
        let front = self.patch.front.checked_add(advance)?;
        front.checked_add(self.patch.shift)?.checked_add(1)?;
        Some(Move {
            rear,
            front,
            step: s * f64::from(self.patch.shift + 1),
        })
    }

    /// The bookkeeping after a move: indices, boxes and domain.
    fn commit(&mut self, mv: Move) {
        self.patch.rear = mv.rear;
        self.patch.front = mv.front;
        Self::update_boxes(&mut self.patch, self.spacing);
        self.domain.min.x += mv.step;
        self.domain.max.x += mv.step;
        self.moved = true;
    }

    /// Advance the rear and front indices by `shift` cells per move, and keep the Cam-Clay state
    /// (pcEvSv) of the particles that [Self::synchronize_system] moves, as compiled (see the
    /// module documentation and [System::move_patch]).
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// `GetHeight` of the ChTerrain interface: the terrain reports 0 m at every location.
    pub fn height(&self, _location: Vec3) -> f64 {
        0.
    }

    /// `GetPoint`: the location projected onto the horizontal plane of the world frame
    /// (`ChWorldFrame::Project`, `v - (vertical . v) vertical`), with Z vertical (the ISO frame).
    pub fn point(&self, location: Vec3) -> Vec3 {
        location - Vec3::Z * Vec3::Z.dot(location)
    }

    /// `GetNormal`: the vertical of the world frame (Z, the ISO frame) at every location.
    pub fn normal(&self, _location: Vec3) -> Vec3 {
        Vec3::Z
    }

    /// `GetCoefficientFriction`: the terrain reports 0 at every location.
    pub fn coefficient_friction(&self, _location: Vec3) -> f32 {
        0.
    }

    /// `Advance`: `DoStepDynamics` of the coupled system by `step` (s), as
    /// [crate::fsi::FsiSystem::step] (the patch moves in [Self::synchronize_system], called before).
    pub fn advance(
        &self,
        fsi: &mut crate::fsi::FsiSystem,
        system: &mut crate::physics::System,
        step: f64,
    ) -> Result<(), crate::fsi::Error> {
        fsi.step(system, step)
    }

    /// `RegisterVehicle`: the vehicle advances the multibody system over each coupling step
    /// (`VehicleAdvance`, an MBDCallback that calls `ChVehicle::Advance`), here the closure
    /// `advance` of [crate::fsi::FsiSystem::set_mbd_callback].
    pub fn register_vehicle(
        &self,
        fsi: &mut crate::fsi::FsiSystem,
        advance: std::rc::Rc<crate::fsi::MbdAdvance>,
    ) {
        fsi.set_mbd_callback(Some(advance));
    }

    /// `SetActiveDomain` and `SetFreeFlowDuration` of the terrain, on its SPH system
    /// ([System::set_active_domain], [System::set_free_flow_duration]). False, unchanged, for a
    /// refused size or duration.
    pub fn set_active_domain(
        &self,
        system: &mut System,
        box_dim: Vec3,
        free_flow_duration: f64,
    ) -> bool {
        let valid = box_dim.is_finite()
            && box_dim.x >= 0.
            && box_dim.y >= 0.
            && box_dim.z >= 0.
            && free_flow_duration.is_finite()
            && free_flow_duration >= 0.;
        valid
            && system.set_active_domain(box_dim)
            && system.set_free_flow_duration(free_flow_duration)
    }

    /// `PatchMoved`: whether the last [Self::synchronize] moved the patch.
    pub fn patch_moved(&self) -> bool {
        self.moved
    }

    pub fn patch(&self) -> &MovingPatch {
        &self.patch
    }

    pub fn spacing(&self) -> f64 {
        self.spacing
    }

    /// SPH particles (code -1) and boundary markers (code 0).
    pub fn particles(&self) -> &[Marker] {
        &self.sph
    }

    pub fn particle_stress(&self) -> &[Tau] {
        &self.sph_tau
    }

    pub fn markers(&self) -> &[Marker] {
        &self.bce
    }

    /// The particle state, as a step leaves it: positions (m), velocities (m/s), density,
    /// pressure and viscosity. The code of each particle is kept. Returns false, with the
    /// particle unchanged, for an index past the end or a non-finite state.
    pub fn set_particle(&mut self, i: usize, m: Marker, tau: Tau) -> bool {
        let finite = m.position.is_finite()
            && m.velocity.is_finite()
            && m.rho_pres_mu.iter().all(|x| x.is_finite())
            && tau.iter().all(|t| t.is_finite());
        match (self.sph.get_mut(i), finite) {
            (Some(p), true) => {
                let code = p.rho_pres_mu[3];
                *p = Marker {
                    rho_pres_mu: [m.rho_pres_mu[0], m.rho_pres_mu[1], m.rho_pres_mu[2], code],
                    ..m
                };
                self.sph_tau[i] = tau;
                true
            }
            _ => false,
        }
    }

    /// `GetComputationalDomain` and the boundary conditions per axis.
    pub fn domain(&self) -> (Aabb, [BcType; 3]) {
        (self.domain, self.bc)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PROPS: DefaultProperties = DefaultProperties {
        rho0: 1700.,
        mu0: 0.2,
    };

    #[test]
    fn patch_moves_ahead_of_the_body() {
        let mut t =
            CrmTerrain::moving_patch(0.1, 2, PROPS, Vec3::new(1., 0.3, 0.2), 0.35, 0.3).unwrap();
        assert_eq!(t.particles().len(), 11 * 4 * 3);
        assert_eq!(
            (t.patch().rear, t.patch().front, t.patch().shift),
            (0, 10, 3)
        );
        let walls = t.markers().to_vec();
        assert!(!t.synchronize(0.6));
        assert!(t.synchronize(0.7));
        assert!(t.patch_moved());
        assert_eq!((t.patch().rear, t.patch().front), (4, 14));
        for (a, b) in t.markers().iter().zip(&walls) {
            assert!((a.position.x - b.position.x - 0.4).abs() < 1e-12);
        }
        // The four rear columns of particles now sit at X indices 11 to 14.
        let max_x = t
            .particles()
            .iter()
            .fold(f64::MIN, |a, m| a.max(m.position.x));
        assert!((max_x - 1.4).abs() < 1e-12);
        assert_eq!(t.particles().len(), 132);
        // Later moves keep every particle on its own grid point.
        for x in [1.1, 1.5, 1.9, 2.3] {
            assert!(t.synchronize(x));
        }
        let mut grid: Vec<[i64; 3]> = t
            .particles()
            .iter()
            .map(|m| [m.position.x, m.position.y, m.position.z].map(|v| (v * 10.).round() as i64))
            .collect();
        grid.sort_unstable();
        grid.dedup();
        assert_eq!(grid.len(), 132);
        assert_eq!(grid[0][0], i64::from(t.patch().rear));
        assert_eq!(grid[131][0], i64::from(t.patch().front));
        assert!(!t.synchronize(f64::NAN));
        assert!(!t.patch_moved());
    }

    #[test]
    fn patch_holds_at_exactly_the_buffer_distance() {
        // Synchronize returns when dist >= m_buffer: 1.0 - 0.75 is exactly 0.25.
        let mut t =
            CrmTerrain::moving_patch(0.1, 2, PROPS, Vec3::new(1., 0.3, 0.2), 0.25, 0.3).unwrap();
        assert!(!t.synchronize(0.75));
        assert!(t.synchronize(0.7500001));
    }

    #[test]
    fn invalid_patches_are_rejected() {
        assert!(
            CrmTerrain::moving_patch(0.1, 2, PROPS, Vec3::new(1., 0.3, 0.2), 0.3, -1.).is_err()
        );
        assert!(CrmTerrain::moving_patch(
            0.1,
            2,
            DefaultProperties { rho0: 0., mu0: 0. },
            Vec3::new(1., 1., 1.),
            0.3,
            0.3
        )
        .is_err());
        // A shift of more cells than a problem can hold is rejected with the error of the
        // problem's cell count, before any marker is made.
        let shift = 1.01 * crate::sph::problem::MAX_POINTS as f64 * 0.1;
        assert_eq!(
            CrmTerrain::moving_patch(0.1, 1, PROPS, Vec3::new(0.3, 0.2, 0.1), 0.1, shift).err(),
            Some(Error::TooLarge)
        );
        let mut t =
            CrmTerrain::moving_patch(0.1, 1, PROPS, Vec3::new(0.3, 0.2, 0.1), 0.1, 0.1).unwrap();
        let before = t.clone();
        assert!(!t.set_particle(10_000, Marker::default(), [Vec3::ZERO; 2]));
        let bad = Marker {
            position: Vec3::new(f64::NAN, 0., 0.),
            ..Marker::default()
        };
        assert!(!t.set_particle(0, bad, [Vec3::ZERO; 2]));
        assert_eq!(t, before);
    }
}

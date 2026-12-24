//! The boundary-condition IDs of `ChSystemDem` and the switches that act on
//! them: `DisableBCbyID`, `EnableBCbyID`, `SetBCOffsetFunction`,
//! `GetBCReactionForces`, `SetBCPlaneRotation`, `SetBCSpherePosition` and
//! `SetBCSphereVelocity`, and the motion of the big domain
//! (`SetBDFixed`, `SetBDCenter`, `setBDWallsMotionFunction`).
//!
//! As in `ChSystemDem_impl`, the six walls of the box hold the IDs 0 to 5
//! (`NUM_RESERVED_BC_IDS`) in the order lower X, upper X, lower Y, upper Y,
//! lower Z and upper Z, and every plane, cylinder, cone and sphere added
//! after them takes the next ID in the order of creation. Meshes are not
//! boundary conditions in C++ and keep their own indices.
//!
//! A position function (`GranPositionFunction`) gives the offset (m) of a
//! boundary from the geometry it had when it was added, at the time of the
//! start of each step. As `ChSystemDem_impl::setBCOffset` does, the step then
//! uses the velocity (new position - old position) / dt.
use super::{Dem, Error, Vec3};
use crate::functions::Interpolator;
use std::fmt;
use std::sync::Arc;

/// `NUM_RESERVED_BC_IDS`: the six box walls hold the boundary IDs 0 to 5.
pub const RESERVED_BOUNDARY_IDS: usize = 6;
/// Samples of one tabulated position function.
pub const MAX_POSITION_SAMPLES: usize = 4096;

/// What a boundary ID names (`BC_type` with the index of the Rust list).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoundaryKind {
    /// A wall of the box, 0 to 5 in the order of [Dem::wall_forces].
    Wall(usize),
    /// Index into [Dem::planes].
    Plane(usize),
    /// Index into [Dem::cylinders].
    Cylinder(usize),
    /// Index into [Dem::cones].
    Cone(usize),
    /// Index into [Dem::spheres].
    Sphere(usize),
}

/// `Plate_BC_params_t` of `CreateCustomizedPlate`: a plate through `center`
/// (m) with unit `normal` and half width `half_width` (m) along Y.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plate {
    /// `plate_center`.
    pub center: Vec3,
    /// `normal`.
    pub normal: Vec3,
    /// `h_dim_y`.
    pub half_width: f64,
}

/// Samples of a tabulated [PositionFunction] and one interpolator per axis.
#[derive(Clone, Debug)]
pub struct PositionTable {
    samples: Vec<(f64, Vec3)>,
    axes: [Interpolator; 3],
}

/// `GranPositionFunction`: offset (m) of a boundary as a function of the
/// simulation time (s). The default is `GranPosFunction_default`, zero.
#[derive(Clone, Default)]
pub enum PositionFunction {
    /// `GranPosFunction_default`.
    #[default]
    Zero,
    /// Piecewise linear samples of (time, offset), constant outside them.
    Table(Arc<PositionTable>),
    /// Any function of time. A checkpoint cannot store it.
    Function(Arc<dyn Fn(f64) -> Vec3 + Send + Sync>),
}

impl fmt::Debug for PositionFunction {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Zero => f.write_str("Zero"),
            Self::Table(_) => f.write_str("Table"),
            Self::Function(_) => f.write_str("Function"),
        }
    }
}

impl PositionFunction {
    /// A table of (time s, offset m) samples with increasing times, from 1
    /// to [MAX_POSITION_SAMPLES] of them. None for an empty, oversized,
    /// unordered or non-finite table.
    pub fn table(samples: &[(f64, Vec3)]) -> Option<Self> {
        if samples.is_empty()
            || samples.len() > MAX_POSITION_SAMPLES
            || samples.windows(2).any(|w| w[1].0 <= w[0].0)
        {
            return None;
        }
        let axis = |k: usize| {
            Interpolator::new(
                samples
                    .iter()
                    .map(|&(t, p)| (t, [p.x, p.y, p.z][k]))
                    .collect(),
                false,
            )
        };
        Some(Self::Table(Arc::new(PositionTable {
            samples: samples.to_vec(),
            axes: [axis(0)?, axis(1)?, axis(2)?],
        })))
    }

    /// The offset (m) at `time` (s).
    pub fn offset(&self, time: f64) -> Vec3 {
        match self {
            Self::Zero => Vec3::ZERO,
            Self::Table(table) => {
                let axis = |k: usize| table.axes[k].value_slope(time).0;
                Vec3::new(axis(0), axis(1), axis(2))
            }
            Self::Function(f) => f(time),
        }
    }

    pub(super) fn is_zero(&self) -> bool {
        matches!(self, Self::Zero)
    }

    // The samples of a table, for the checkpoint.
    pub(super) fn samples(&self) -> Option<Vec<(f64, Vec3)>> {
        match self {
            Self::Zero => Some(Vec::new()),
            Self::Table(table) => Some(table.samples.clone()),
            Self::Function(_) => None,
        }
    }
}

/// One boundary condition after the reserved walls.
#[derive(Clone, Debug)]
pub(super) struct BoundaryEntry {
    pub kind: BoundaryKind,
    pub active: bool,
    pub tracked: bool,
    pub offset: PositionFunction,
    /// Position at creation: plane point, cylinder centre, cone tip or
    /// sphere centre, and for a cone its two heights.
    pub origin: Vec3,
    pub heights: [f64; 2],
    /// `SetBCPlaneRotation`: centre (m) and angular velocity (rad/s).
    pub rotation: Option<(Vec3, Vec3)>,
}

impl BoundaryEntry {
    pub(super) fn new(kind: BoundaryKind, origin: Vec3, heights: [f64; 2]) -> Self {
        Self {
            kind,
            active: true,
            tracked: true,
            offset: PositionFunction::Zero,
            origin,
            heights,
            rotation: None,
        }
    }
}

/// Geometry and velocities before the prescribed motion of one step.
pub(super) struct Prescribed {
    planes: Vec<(usize, Vec3, Vec3)>,
    cylinders: Vec<(usize, Vec3, Vec3)>,
    cones: Vec<(usize, super::Cone)>,
    walls: Option<(Vec3, Vec3, Vec3)>,
    // Positions after the update, which the step keeps.
    after: Vec<(BoundaryKind, Vec3)>,
}

impl Dem {
    pub(super) fn register_boundary(&mut self, kind: BoundaryKind) {
        if let Some(entry) = self.new_entry(kind) {
            self.boundaries.push(entry);
        }
    }

    // A fresh entry at the current geometry of a boundary.
    pub(super) fn new_entry(&self, kind: BoundaryKind) -> Option<BoundaryEntry> {
        let (origin, heights) = match kind {
            BoundaryKind::Plane(k) => (self.planes.get(k)?.position, [0.; 2]),
            BoundaryKind::Cylinder(k) => (self.cylinders.get(k)?.center, [0.; 2]),
            BoundaryKind::Cone(k) => {
                let c = self.cones.get(k)?;
                (c.tip, [c.hmin, c.hmax])
            }
            BoundaryKind::Sphere(k) => (self.spheres.get(k)?.center, [0.; 2]),
            BoundaryKind::Wall(_) => return None,
        };
        Some(BoundaryEntry::new(kind, origin, heights))
    }

    fn entry(&self, id: usize) -> Option<&BoundaryEntry> {
        self.boundaries.get(id.checked_sub(RESERVED_BOUNDARY_IDS)?)
    }

    fn entry_mut(&mut self, id: usize) -> Option<&mut BoundaryEntry> {
        self.boundaries
            .get_mut(id.checked_sub(RESERVED_BOUNDARY_IDS)?)
    }

    /// `CreateCustomizedPlate`. No kernel of `ChDemSMC.cu` acts on a plate
    /// and `ChSystemDem_impl::convertBCUnits` stops the program with
    /// "Unsupported BC Type" for one (`ChSystemDem_impl.cpp:1117-1120`), so
    /// the port refuses every plate and leaves the system unchanged.
    pub fn add_plate(&mut self, plate: Plate) -> Option<usize> {
        let _ = plate;
        None
    }

    /// Number of boundary IDs, the six walls included.
    pub fn boundary_id_count(&self) -> usize {
        RESERVED_BOUNDARY_IDS + self.boundaries.len()
    }

    /// The boundary that an ID names, or None for an unused ID.
    pub fn boundary_kind(&self, id: usize) -> Option<BoundaryKind> {
        if id < RESERVED_BOUNDARY_IDS {
            return Some(BoundaryKind::Wall(id));
        }
        self.entry(id).map(|e| e.kind)
    }

    /// The ID of a boundary, the value that `CreateBC*` returns.
    pub fn boundary_id(&self, kind: BoundaryKind) -> Option<usize> {
        match kind {
            BoundaryKind::Wall(k) => (k < RESERVED_BOUNDARY_IDS).then_some(k),
            _ => self
                .boundaries
                .iter()
                .position(|e| e.kind == kind)
                .map(|i| i + RESERVED_BOUNDARY_IDS),
        }
    }

    // Whether the boundary takes part in the contacts of a step.
    pub(super) fn boundary_active(&self, kind: BoundaryKind) -> bool {
        self.boundary_id(kind)
            .and_then(|id| self.entry(id))
            .is_none_or(|e| e.active)
    }

    pub(super) fn boundary_tracked(&self, kind: BoundaryKind) -> bool {
        self.boundary_id(kind)
            .and_then(|id| self.entry(id))
            .is_none_or(|e| e.tracked)
    }

    pub(super) fn plane_rotation(&self, plane: usize) -> Option<(Vec3, Vec3)> {
        self.boundary_id(BoundaryKind::Plane(plane))
            .and_then(|id| self.entry(id))
            .and_then(|e| e.rotation)
    }

    /// `DisableBCbyID`: the boundary takes no part in later steps and keeps
    /// its position. False for a wall or an unused ID, as in C++.
    pub fn disable_boundary(&mut self, id: usize) -> bool {
        self.entry_mut(id).map(|e| e.active = false).is_some()
    }

    /// `EnableBCbyID`. False for a wall or an unused ID.
    pub fn enable_boundary(&mut self, id: usize) -> bool {
        self.entry_mut(id).map(|e| e.active = true).is_some()
    }

    /// Whether a boundary takes part in the contacts. The walls always do.
    pub fn is_boundary_active(&self, id: usize) -> Option<bool> {
        if id < RESERVED_BOUNDARY_IDS {
            return Some(true);
        }
        self.entry(id).map(|e| e.active)
    }

    /// The `track_forces` flag of `CreateBC*`, true by default. An
    /// untracked boundary collects no reaction, so an untracked free
    /// sphere moves under gravity alone. False for a wall or unused ID.
    pub fn set_boundary_force_tracking(&mut self, id: usize, track: bool) -> bool {
        self.entry_mut(id).map(|e| e.tracked = track).is_some()
    }

    /// Whether a boundary collects its reaction.
    pub fn boundary_force_tracking(&self, id: usize) -> Option<bool> {
        self.entry(id).map(|e| e.tracked)
    }

    /// `SetBCOffsetFunction`. The position function moves a plane point, a
    /// cylinder centre or a cone tip and both cone heights (by the Z
    /// offset) from their geometry at the time of this call, which for a
    /// boundary without a velocity is its geometry at creation. A sphere keeps the function
    /// but ignores it, as in C++: its motion is dynamic. False for a wall or
    /// an unused ID, with nothing changed.
    pub fn set_boundary_offset(&mut self, id: usize, function: PositionFunction) -> bool {
        let Some(kind) = self.boundary_kind(id) else {
            return false;
        };
        let Some(fresh) = self.new_entry(kind) else {
            return false;
        };
        let e = self.entry_mut(id).expect("an entry for each boundary ID");
        // The geometry now is the base of the offsets. In C++ a boundary
        // moves only by its function, so this is the geometry of creation.
        (e.origin, e.heights) = (fresh.origin, fresh.heights);
        e.offset = function;
        true
    }

    /// The offset (m) of a boundary at the current time.
    pub fn boundary_offset(&self, id: usize) -> Option<Vec3> {
        self.entry(id).map(|e| e.offset.offset(self.time))
    }

    /// `GetBCReactionForces`: the force (N) of the grains on a boundary in
    /// the last accepted step. None, as C++ returns false, for a wall, an
    /// unused ID, an untracked or an inactive boundary.
    pub fn boundary_reaction(&self, id: usize) -> Option<Vec3> {
        let e = self.entry(id)?;
        if !e.tracked || !e.active {
            return None;
        }
        Some(match e.kind {
            BoundaryKind::Plane(k) => self.plane_forces[k],
            BoundaryKind::Cylinder(k) => self.cylinder_forces[k],
            BoundaryKind::Cone(k) => self.cone_forces[k],
            BoundaryKind::Sphere(k) => self.sphere_forces[k],
            BoundaryKind::Wall(_) => return None,
        })
    }

    /// `GetBCPlanePosition` and `GetBCSpherePosition`: the plane point,
    /// cylinder centre, cone tip or sphere centre (m). For a wall, the
    /// middle of its face.
    pub fn boundary_position(&self, id: usize) -> Option<Vec3> {
        Some(match self.boundary_kind(id)? {
            BoundaryKind::Wall(k) => {
                let mut p = (self.min + self.max) * 0.5;
                let v = if k % 2 == 0 { self.min } else { self.max };
                match k / 2 {
                    0 => p.x = v.x,
                    1 => p.y = v.y,
                    _ => p.z = v.z,
                }
                p
            }
            BoundaryKind::Plane(k) => self.planes[k].position,
            BoundaryKind::Cylinder(k) => self.cylinders[k].center,
            BoundaryKind::Cone(k) => self.cones[k].tip,
            BoundaryKind::Sphere(k) => self.spheres[k].center,
        })
    }

    /// `SetBCPlaneRotation`: the plane surface turns with angular velocity
    /// `omega` (rad/s) about `center` (m); it adds `omega x (contact point -
    /// center)` to the slip of a grain, with the contact point one grain
    /// radius below its centre. The C++ stores omega in a member named
    /// `angular_acc`. With `compiled_quirks` set by
    /// [Dem::set_compiled_quirks], the centre is first truncated toward zero
    /// to whole user units and its Y and Z take its X, as
    /// `ChSystemDem_impl.cpp` does at lines 994-996 and 1096-1098. False for
    /// an ID that is not a plane or a non-finite input.
    pub fn set_plane_rotation(&mut self, id: usize, center: Vec3, omega: Vec3) -> bool {
        if !center.is_finite() || !omega.is_finite() {
            return false;
        }
        let center = if self.compiled_quirks {
            let x = center.x.trunc();
            Vec3::new(x, x, x)
        } else {
            center
        };
        match self.entry_mut(id) {
            Some(e) if matches!(e.kind, BoundaryKind::Plane(_)) => {
                e.rotation = Some((center, omega));
                true
            }
            _ => false,
        }
    }

    /// `SetBCSpherePosition` (m). False for an ID that is not a sphere or a
    /// non-finite position.
    pub fn set_sphere_position(&mut self, id: usize, position: Vec3) -> bool {
        match self.boundary_kind(id) {
            Some(BoundaryKind::Sphere(k)) if position.is_finite() => {
                self.spheres[k].center = position;
                true
            }
            _ => false,
        }
    }

    /// `SetBCSphereVelocity` (m/s).
    pub fn set_sphere_velocity(&mut self, id: usize, velocity: Vec3) -> bool {
        match self.boundary_kind(id) {
            Some(BoundaryKind::Sphere(k)) if velocity.is_finite() => {
                self.spheres[k].velocity = velocity;
                true
            }
            _ => false,
        }
    }

    /// `GetBCSphereVelocity` (m/s).
    pub fn sphere_velocity(&self, id: usize) -> Option<Vec3> {
        match self.boundary_kind(id)? {
            BoundaryKind::Sphere(k) => Some(self.spheres[k].velocity),
            _ => None,
        }
    }

    /// `SetBDFixed`: a fixed box ignores its motion function. The box is
    /// fixed by default, as in C++.
    pub fn set_box_fixed(&mut self, fixed: bool) {
        self.box_fixed = fixed;
    }

    /// Whether the box ignores its motion function.
    pub fn box_fixed(&self) -> bool {
        self.box_fixed
    }

    /// `setBDWallsMotionFunction`: offset (m) of the box from its rest
    /// position, evaluated at the start of each step while the box is not
    /// fixed. The walls move with the box and their velocity enters the
    /// relative velocity of a wall contact. The C++ shifts only the frame of
    /// its subdomains and leaves the wall planes in place
    /// (`ChDemSMC.cu:583-611`); with `compiled_quirks` the walls stay.
    pub fn set_box_motion(&mut self, function: PositionFunction) {
        self.box_motion = function;
    }

    /// `SetBDCenter`: move the box to a new centre (m), keeping its size,
    /// and make that the rest position of its motion. The C++ changes only
    /// the origin of the coordinates after the walls were made in the
    /// constructor. False for a non-finite centre, with nothing changed.
    pub fn set_box_center(&mut self, center: Vec3) -> bool {
        let half = (self.max - self.min) * 0.5;
        let (min, max) = (center - half, center + half);
        if !min.is_finite() || !max.is_finite() {
            return false;
        }
        self.min = min;
        self.max = max;
        self.box_rest = [min, max];
        true
    }

    /// Centre of the box (m).
    pub fn box_center(&self) -> Vec3 {
        (self.min + self.max) * 0.5
    }

    /// Choose the C++ results where the C++ contradicts its documentation.
    /// Off by default. It affects [Dem::set_plane_rotation] and
    /// [Dem::set_box_motion]. The contact duration of the material-based
    /// law is always reset when a contact ends: the C++ resets it only in
    /// the multi-step friction mode (`ChDemSMC.cuh:1397-1401`), and its
    /// stale value then moves to whichever partner reuses the slot, which
    /// the port does not reproduce.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// Whether the C++ results are chosen.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    // Place the boundaries with a position function at the start of a step.
    pub(super) fn prescribe(&mut self, dt: f64) -> Result<Prescribed, Error> {
        let mut saved = Prescribed {
            planes: Vec::new(),
            cylinders: Vec::new(),
            cones: Vec::new(),
            walls: None,
            after: Vec::new(),
        };
        let time = self.time;
        let velocity = |new: Vec3, old: Vec3| -> Result<Vec3, Error> {
            let v = (new - old) / dt;
            if new.is_finite() && v.is_finite() {
                Ok(v)
            } else {
                Err(Error::NonFinite)
            }
        };
        let mut moves = Vec::new();
        for e in &self.boundaries {
            if e.offset.is_zero() || matches!(e.kind, BoundaryKind::Sphere(_)) {
                continue;
            }
            let shift = e.offset.offset(time);
            moves.push((e.kind, e.origin + shift, shift.z, e.heights));
        }
        for (kind, position, dz, heights) in moves {
            match kind {
                BoundaryKind::Plane(k) => {
                    let p = &mut self.planes[k];
                    let v = velocity(position, p.position)?;
                    saved.planes.push((k, p.position, p.velocity));
                    p.position = position;
                    p.velocity = v;
                }
                BoundaryKind::Cylinder(k) => {
                    let c = &mut self.cylinders[k];
                    let v = velocity(position, c.center)?;
                    saved.cylinders.push((k, c.center, c.velocity));
                    c.center = position;
                    c.velocity = v;
                }
                BoundaryKind::Cone(k) => {
                    let c = &mut self.cones[k];
                    let v = velocity(position, c.tip)?;
                    saved.cones.push((k, *c));
                    c.tip = position;
                    c.hmin = heights[0] + dz;
                    c.hmax = heights[1] + dz;
                    c.velocity = v;
                    if !c.valid() {
                        return Err(Error::NonFinite);
                    }
                }
                _ => continue,
            }
            saved.after.push((kind, position));
        }
        if !self.box_fixed && !self.compiled_quirks && !self.box_motion.is_zero() {
            let shift = self.box_motion.offset(time);
            let (min, max) = (self.box_rest[0] + shift, self.box_rest[1] + shift);
            let v = velocity(min, self.min)?;
            if !max.is_finite() {
                return Err(Error::NonFinite);
            }
            saved.walls = Some((self.min, self.max, self.box_velocity));
            self.min = min;
            self.max = max;
            self.box_velocity = v;
        } else if self.box_velocity != Vec3::ZERO {
            // A box that stops moving has walls at rest.
            saved.walls = Some((self.min, self.max, self.box_velocity));
            self.box_velocity = Vec3::ZERO;
        }
        Ok(saved)
    }

    // Undo a prescription after a failed step.
    pub(super) fn restore_prescribed(&mut self, saved: Prescribed) {
        for (k, p, v) in saved.planes {
            self.planes[k].position = p;
            self.planes[k].velocity = v;
        }
        for (k, p, v) in saved.cylinders {
            self.cylinders[k].center = p;
            self.cylinders[k].velocity = v;
        }
        for (k, c) in saved.cones {
            self.cones[k] = c;
        }
        if let Some((min, max, v)) = saved.walls {
            self.min = min;
            self.max = max;
            self.box_velocity = v;
        }
    }

    // After an accepted step, a prescribed boundary stays where its
    // function put it: undo the translation by its velocity.
    pub(super) fn keep_prescribed(&mut self, saved: &Prescribed) {
        for &(kind, position) in &saved.after {
            match kind {
                BoundaryKind::Plane(k) => self.planes[k].position = position,
                BoundaryKind::Cylinder(k) => self.cylinders[k].center = position,
                BoundaryKind::Cone(k) => {
                    let c = &mut self.cones[k];
                    let back = position - c.tip;
                    c.tip = position;
                    c.hmin += back.z;
                    c.hmax += back.z;
                }
                _ => {}
            }
        }
    }
}

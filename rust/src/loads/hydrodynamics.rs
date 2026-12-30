//! `ChLoadHydrodynamics` in the rigid step: the added mass of the bodies of a [System] in a fluid.
//!
//! [AddedMass] holds the coefficients and gives the matrix `[T_iᵀ A_ij T_j]` and the velocity force of `n` poses. Here the
//! poses are those of bodies of the system. The matrix joins the system matrix of the linearized implicit Euler step and
//! `M w0` its momentum, so the velocity after the step solves `(M_bodies + M) v = (M_bodies + M) v0 + dt (f + f_M)`. The
//! C++ class sets this matrix as a KRM block for the direct solvers and gives the APGD and Barzilai-Borwein solvers the
//! inverse of the whole mass matrix (`ComputeMassInverse`); the factorization of the system matrix does both here.
use super::step::{LoadKind, SystemLoad, MAX_SYSTEM_LOADS};
use super::ImplicitTerms;
use crate::{
    archive::{Reader, Writer},
    joints::implicit::Stiffness,
    math::Vec3,
    physics::{Body, System},
    tdpf::added_mass::{AddedMass, AddedMassFrame, Pose},
};

/// Most coefficients of all hydrodynamic loads of a system: 36 n² for a load on `n` bodies.
pub const MAX_HYDRODYNAMIC_ENTRIES: usize = 1 << 18;

/// The `ChLoadHydrodynamics` of a system: the coefficients of its bodies.
#[derive(Debug, Clone, PartialEq)]
pub struct HydrodynamicLoad {
    /// The blocks and their axes (`SetBodyAddedMassBlocks`, `UpdateBodyAddedMassBlocks`, `SetAddedMassFrame`).
    pub mass: AddedMass,
    /// Off (the default): an inactive body does not move. It has no rows, and neither its velocity nor its centripetal
    /// acceleration loads the other bodies. On: as compiled, `IntLoadResidual_F` and `IntLoadResidual_Mv` read and
    /// load the offset of every body (ChLoadHydrodynamics.cpp:266-311), and an inactive body has offset 0
    /// (ChAssembly.cpp:691-699), the rows of the first active body.
    pub compiled_quirks: bool,
}

impl HydrodynamicLoad {
    /// `ChLoadHydrodynamics(body_blocks)` without the compiled behaviour.
    pub fn new(mass: AddedMass) -> Self {
        Self {
            mass,
            compiled_quirks: false,
        }
    }

    /// `SupportsCheckpoint`: true; the record of the load is a part of `System::checkpoint`.
    pub fn supports_checkpoint(&self) -> bool {
        true
    }

    /// The body whose rows each body of the load reads and loads. None for a body without rows.
    fn rows(&self, ids: &[usize], bodies: &[Body]) -> Vec<Option<usize>> {
        let first = bodies.iter().position(Body::is_active);
        ids.iter()
            .map(|&id| match self.compiled_quirks {
                _ if bodies[id].is_active() => Some(id),
                true => first,
                false => None,
            })
            .collect()
    }

    /// `ComputeAddedMassMatrix` at the states of `bodies`, 6n × 6n row-major.
    fn matrix(&self, ids: &[usize], bodies: &[Body]) -> Option<Vec<f64>> {
        let matrix = self.mass.matrix(&self.poses(ids, bodies)?)?;
        matrix.iter().all(|v| v.is_finite()).then_some(matrix)
    }

    fn poses(&self, ids: &[usize], bodies: &[Body]) -> Option<Vec<Pose>> {
        ids.iter()
            .map(|&id| {
                let body = bodies.get(id).filter(|b| !b.is_removed())?;
                let moving = body.is_active() || self.compiled_quirks;
                Some(Pose {
                    com: body.frame(),
                    reference: body.frame() * body.reference_to_com,
                    angular_velocity: if moving {
                        body.angular_velocity
                    } else {
                        Vec3::ZERO
                    },
                })
            })
            .collect()
    }

    /// `IntLoadResidual_F` with factor 1: the six rows of each loaded body.
    fn force(&self, ids: &[usize], bodies: &[Body]) -> Option<Vec<(usize, [f64; 6])>> {
        let force = self.mass.force(&self.poses(ids, bodies)?)?;
        self.scatter(ids, bodies, &force)
    }

    /// `IntLoadResidual_Mv` with factor 1 for the velocities `w` of a body.
    fn momentum(
        &self,
        ids: &[usize],
        bodies: &[Body],
        w: impl Fn(usize) -> [f64; 6],
    ) -> Option<Vec<(usize, [f64; 6])>> {
        let w: Vec<f64> = self
            .rows(ids, bodies)
            .into_iter()
            .flat_map(|row| row.map_or([0.; 6], &w))
            .collect();
        let product: Vec<f64> = self
            .matrix(ids, bodies)?
            .chunks_exact(w.len())
            .map(|row| row.iter().zip(&w).fold(0., |s, (m, w)| s + m * w))
            .collect();
        self.scatter(ids, bodies, &product)
    }

    fn scatter(&self, ids: &[usize], bodies: &[Body], q: &[f64]) -> Option<Vec<(usize, [f64; 6])>> {
        q.iter().all(|v| v.is_finite()).then(|| {
            self.rows(ids, bodies)
                .into_iter()
                .zip(q.as_chunks::<6>().0)
                .filter_map(|(row, q)| Some((row?, *q)))
                .collect()
        })
    }
}

/// The velocity coordinates of a body: the world velocity and the angular velocity in body axes.
fn velocity(body: &Body) -> [f64; 6] {
    let (v, w) = (
        body.velocity,
        body.direction_to_local(body.angular_velocity),
    );
    [v.x, v.y, v.z, w.x, w.y, w.z]
}

/// Add the velocity force of every hydrodynamic load to its bodies.
pub(super) fn apply_hydrodynamics(loads: &[SystemLoad], bodies: &mut [Body]) -> Option<()> {
    for entry in loads {
        let LoadKind::Hydrodynamic(load) = &entry.kind else {
            continue;
        };
        for (id, q) in load.force(&entry.bodies, bodies)? {
            let body = &mut bodies[id];
            let torque = body.orientation.rotate(Vec3::new(q[3], q[4], q[5]));
            body.apply_force(Vec3::new(q[0], q[1], q[2]));
            body.apply_torque(torque);
        }
    }
    Some(())
}

fn add_hydrodynamic_mass(
    load: &HydrodynamicLoad,
    ids: &[usize],
    bodies: &[Body],
    stiffness: &mut Stiffness,
) -> Option<()> {
    let n = 6 * ids.len();
    let matrix = load.matrix(ids, bodies)?;
    let zero = || ImplicitTerms {
        matrix: [[0.; 12]; 12],
        momentum: [0.; 12],
    };
    for (i, &a) in ids.iter().enumerate() {
        for (j, &b) in ids.iter().enumerate().skip(i) {
            let mut terms = zero();
            for r in 0..6 {
                for c in 0..6 {
                    if i == j {
                        terms.matrix[r][c] = matrix[(6 * i + r) * n + 6 * i + c];
                    } else {
                        terms.matrix[r][6 + c] = matrix[(6 * i + r) * n + 6 * j + c];
                        terms.matrix[6 + r][c] = matrix[(6 * j + r) * n + 6 * i + c];
                    }
                }
            }
            let fixed = [!bodies[a].is_active(), i == j || !bodies[b].is_active()];
            stiffness.add_mass([a, b], fixed, &terms);
        }
    }
    Some(())
}

impl System {
    /// Added mass at the tentative pose without the previous momentum.
    pub(crate) fn projection_added_mass(&self, id: usize) -> Option<Stiffness> {
        let (ids, load) = self.hydrodynamic_entry(id)?;
        let mut terms = Stiffness::default();
        add_hydrodynamic_mass(load, ids, self.bodies(), &mut terms)?;
        Some(terms)
    }
}

/// Add the added mass at the states of `bodies` and its momentum to the system matrix of the step.
pub(super) fn add_hydrodynamic_terms(
    load: &HydrodynamicLoad,
    ids: &[usize],
    bodies: &[Body],
    stiffness: &mut Stiffness,
) -> Option<()> {
    add_hydrodynamic_mass(load, ids, bodies, stiffness)?;
    let zero = || ImplicitTerms {
        matrix: [[0.; 12]; 12],
        momentum: [0.; 12],
    };
    for (id, q) in load.momentum(ids, bodies, |id| velocity(&bodies[id]))? {
        let mut terms = zero();
        terms.momentum[..6].copy_from_slice(&q);
        stiffness.add_mass([id, id], [false, true], &terms);
    }
    Some(())
}

impl System {
    /// Add a `ChLoadHydrodynamics` on `bodies`, one for each block of its added mass. Returns its index in the list of
    /// [System::add_custom_load], or None, with the system unchanged, for another number of bodies, an unknown, removed or
    /// repeated body, [MAX_SYSTEM_LOADS] loads or more than [MAX_HYDRODYNAMIC_ENTRIES] coefficients.
    pub fn add_hydrodynamic_load(
        &mut self,
        bodies: &[usize],
        load: HydrodynamicLoad,
    ) -> Option<usize> {
        let known = bodies.len() == load.mass.bodies()
            && bodies.iter().enumerate().all(|(k, id)| {
                let body = self.bodies().get(*id);
                body.is_some_and(|b| !b.is_removed()) && !bodies[..k].contains(id)
            });
        let held: usize = self
            .custom_loads
            .iter()
            .map(|entry| match &entry.kind {
                LoadKind::Hydrodynamic(load) => load.mass.coefficients().len(),
                LoadKind::Custom(_) => 0,
            })
            .sum();
        if !known
            || self.custom_loads.len() >= MAX_SYSTEM_LOADS
            || held + load.mass.coefficients().len() > MAX_HYDRODYNAMIC_ENTRIES
        {
            return None;
        }
        self.custom_loads.push(SystemLoad {
            bodies: bodies.to_vec(),
            kind: LoadKind::Hydrodynamic(load),
        });
        Some(self.custom_loads.len() - 1)
    }

    fn hydrodynamic_entry(&self, id: usize) -> Option<(&[usize], &HydrodynamicLoad)> {
        let entry = self.custom_loads.get(id)?;
        match &entry.kind {
            LoadKind::Hydrodynamic(load) => Some((&entry.bodies, load)),
            LoadKind::Custom(_) => None,
        }
    }

    /// The hydrodynamic load `id`, or None for another load.
    pub fn hydrodynamic_load(&self, id: usize) -> Option<&HydrodynamicLoad> {
        Some(self.hydrodynamic_entry(id)?.1)
    }

    /// The bodies of the hydrodynamic load `id`, in the order of its blocks.
    pub fn hydrodynamic_bodies(&self, id: usize) -> Option<&[usize]> {
        Some(self.hydrodynamic_entry(id)?.0)
    }

    /// Replace the hydrodynamic load `id`: its next step has the new blocks and axes (`SetBodyAddedMassBlocks`,
    /// `UpdateBodyAddedMassBlocks`, `SetAddedMassFrame`). None, unchanged, for another load or another number of bodies.
    pub fn set_hydrodynamic_load(&mut self, id: usize, load: HydrodynamicLoad) -> Option<()> {
        let old = &mut self.custom_loads.get_mut(id)?.kind;
        match old {
            LoadKind::Hydrodynamic(old) if old.mass.bodies() == load.mass.bodies() => *old = load,
            _ => return None,
        }
        Some(())
    }

    /// `LoadKRMMatrices(_, _, factor)` of the hydrodynamic load `id`: `factor` times its added mass matrix in the
    /// velocity coordinates of its bodies at their current states, 6n × 6n row-major in the order of the load.
    pub fn hydrodynamic_krm(&self, id: usize, factor: f64) -> Option<Vec<f64>> {
        let (ids, load) = self.hydrodynamic_entry(id)?;
        let mut matrix = load.matrix(ids, self.bodies())?;
        matrix.iter_mut().for_each(|m| *m *= factor);
        matrix.iter().all(|m| m.is_finite()).then_some(matrix)
    }

    /// `IntLoadResidual_F` of the hydrodynamic load `id`: `r += c F` at the rows of its bodies. None, with `r`
    /// unchanged, for another load, an `r` of another size than the velocity state or a value that is not finite.
    pub fn hydrodynamic_residual_f(&self, id: usize, r: &mut [f64], c: f64) -> Option<()> {
        let (ids, load) = self.hydrodynamic_entry(id)?;
        self.add_rows(r, c, load.force(ids, self.bodies())?)
    }

    /// `IntLoadResidual_Mv` of the hydrodynamic load `id`: `r += c M w` for `w` in the order of the velocity state.
    /// None, with `r` unchanged, as for [Self::hydrodynamic_residual_f].
    pub fn hydrodynamic_residual_mv(
        &self,
        id: usize,
        r: &mut [f64],
        w: &[f64],
        c: f64,
    ) -> Option<()> {
        let (ids, load) = self.hydrodynamic_entry(id)?;
        let offsets = self.velocity_offsets();
        (w.len() == r.len() && w.len() == 6 * offsets.iter().flatten().count()).then_some(())?;
        let at = |id: usize| {
            let start = offsets[id].unwrap_or(0);
            std::array::from_fn(|k| w[start + k])
        };
        self.add_rows(r, c, load.momentum(ids, self.bodies(), at)?)
    }

    /// `GetOffset_w` of each body; None for an inactive one.
    pub(super) fn velocity_offsets(&self) -> Vec<Option<usize>> {
        let mut next = 0;
        self.bodies()
            .iter()
            .map(|b| {
                b.is_active().then(|| {
                    next += 6;
                    next - 6
                })
            })
            .collect()
    }

    fn add_rows(&self, r: &mut [f64], c: f64, rows: Vec<(usize, [f64; 6])>) -> Option<()> {
        let offsets = self.velocity_offsets();
        (r.len() == 6 * offsets.iter().flatten().count()).then_some(())?;
        let mut out = r.to_vec();
        for (id, q) in rows {
            for (k, q) in q.into_iter().enumerate() {
                out[offsets[id]? + k] += c * q;
            }
        }
        out.iter().all(|v| v.is_finite()).then_some(())?;
        r.copy_from_slice(&out);
        Some(())
    }
}

impl SystemLoad {
    /// The fewest bytes of a record: the count, one body, two flags and 36 coefficients.
    pub(crate) const MIN_BYTES: usize = 4 + 4 + 2 + 36 * 8;

    pub(crate) fn is_hydrodynamic(&self) -> bool {
        matches!(self.kind, LoadKind::Hydrodynamic(_))
    }

    /// The record of a hydrodynamic load or a ChLoadBodyInertia, None for another load.
    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        let load = match &self.kind {
            LoadKind::Hydrodynamic(load) => load,
            LoadKind::Custom(_) => return self.write_inertia(w),
        };
        w.usize(self.bodies.len())?;
        self.bodies.iter().try_for_each(|&id| w.usize(id))?;
        w.bool(load.mass.frame() == AddedMassFrame::Body)?;
        w.bool(load.compiled_quirks)?;
        load.mass.coefficients().iter().try_for_each(|&a| w.f64(a))
    }
}

impl System {
    /// Read a record of [SystemLoad::write] and add its load.
    pub(crate) fn read_hydrodynamic_load(&mut self, r: &mut Reader<'_>) -> Option<()> {
        // Six rows of 6 n coefficients for each body, so the bytes left bound the number of bodies.
        let n = r.count(4 + 288)?;
        let ids = (0..n).map(|_| r.usize()).collect::<Option<Vec<_>>>()?;
        let frame = if r.bool()? {
            AddedMassFrame::Body
        } else {
            AddedMassFrame::Inertial
        };
        let compiled_quirks = r.bool()?;
        let blocks = (0..n)
            .map(|_| (0..36 * n).map(|_| r.f64()).collect())
            .collect::<Option<Vec<Vec<f64>>>>()?;
        let mass = AddedMass::new(&blocks, frame).ok()?;
        let load = HydrodynamicLoad {
            mass,
            compiled_quirks,
        };
        self.add_hydrodynamic_load(&ids, load).map(|_| ())
    }
}

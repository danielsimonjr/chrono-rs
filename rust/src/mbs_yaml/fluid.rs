//! The parsers of the fluid files and of the FSI wrappers as objects: `ChParserCfdYAML` with its two derived classes
//! `ChParserSphYAML` and `ChParserTdpfYAML` ([`FluidParser`]), and `ChParserFsiYAML` ([`FsiParser`]).
//!
//! A parser holds what its files say and the part of ChParserYAML ([`ParserYaml`]: output directory, output database, frames).
//! The systems that it creates belong to the caller, who gives them back to the calls that read them: a created system has no
//! state "not created yet", for which the compiled `GetFsiSystem` and `GetFluidSystem` of ChParserSphYAML use a null pointer
//! (ChParserSphYAML.h:81, :84, :87).
//!
//! Units: m, s, kg, N.
use super::build::{refuse, BuildError, Model, Part};
use super::description::{
    IntegratorSettings, IntegratorType, JointType, SolverSettings, SolverType,
};
use super::fsi::{fluid_refusal, FluidModel, FluidType, FsiDescription, SphFsi};
use super::sph::{ReadOptions, SphDescription};
use super::tdpf::TdpfDescription;
use super::utils::{OutputSettings, Res, VisualSettings};
use super::ParserYaml;
use crate::force_functors::ForceFunctor;
use crate::joints::{Joint, MotorKind};
use crate::loads::{BodyLoad, HydrodynamicLoad, LoadFunction};
use crate::math::{Frame, Quat, Vec3};
use crate::physics::System;
use crate::sph::problem::Problem;
use crate::sph::run;
use crate::tdpf::bemio::BemioData;
use crate::tdpf::constraints::{FloatingLink, LockKind};
use crate::tdpf::floating::{FloatingBody, FloatingSystem};
use crate::tdpf::hydro::{HydroModel, HydroOptions};
use crate::tdpf::waves::parse_eta;

/// The files that a system reads, by the names in the YAML files: the hydrodynamic coefficients (`h5_file`) and the elevation
/// record (`eta_file`) of a potential-flow fluid.
pub type Files<'a> = dyn Fn(&str) -> Option<Vec<u8>> + 'a;

/// The fluid system that `CreateFsiProblemSPH` or `CreateFsiSystemTDPF` makes without a multibody system.
#[derive(Clone, Debug)]
pub enum FluidSystem {
    /// `GetFluidSystemSPH`.
    Sph(Box<run::System>),
    /// `GetFluidSystemTDPF`.
    Tdpf(Box<HydroModel>),
}

impl SphDescription {
    /// `ChParserSphYAML::CreateFsiProblemSPH(true)`: the fluid and its walls without a multibody system.
    pub fn fluid_system(&self) -> Result<run::System, BuildError> {
        if self.depth_based_pressure && self.zero_height.is_none() {
            return fluid_refusal(&self.name, "Missing zero_height");
        }
        let refused = |e: crate::sph::problem::Error| BuildError {
            part: Part::Fluid,
            name: self.name.clone(),
            reason: format!("{e:?}"),
        };
        let (mut problem, props) = Problem::from_description(self).map_err(refused)?;
        let config = run::Config::from_description(self, &props).map_err(refused)?;
        let system = run::System::from_problem(&mut problem, config, &props, &[]);
        system.map(|(s, _)| s).map_err(refused)
    }
}

impl TdpfDescription {
    /// `ChParserTdpfYAML::CreateFsiSystemTDPF`: the potential-flow model of the first `bodies` bodies of the hydrodynamic file,
    /// under the gravity `gravity` (m/s²).
    pub fn fluid_system(
        &self,
        bodies: usize,
        gravity: Vec3,
        files: &Files,
        options: ReadOptions,
    ) -> Result<HydroModel, BuildError> {
        let compiled_quirks = options.compiled_quirks;
        let Some(h5) = files(&self.h5_file) else {
            return fluid_refusal(&self.h5_file, "file not found");
        };
        let data = BemioData::read_with(&h5, bodies, compiled_quirks)
            .or_else(|e| fluid_refusal(&self.h5_file, format!("{e:?}")))?;
        let eta = &self.sea_state.eta_file_path;
        let eta_record = if eta.is_empty() {
            None
        } else {
            let text = files(eta).and_then(|b| String::from_utf8(b).ok());
            let Some(text) = text else {
                return fluid_refusal(eta, "file not found");
            };
            Some(parse_eta(&text).or_else(|e| fluid_refusal(eta, e))?)
        };
        let options = HydroOptions {
            eta_record,
            gravity,
            compiled_quirks,
            ..HydroOptions::from_description(self)
        };
        HydroModel::new(&data, bodies, &options).or_else(|e| fluid_refusal(&self.name, e))
    }
}

/// `ChParserCfdYAML`: the parser of an SPH or a potential-flow fluid file.
#[derive(Clone, Debug, PartialEq)]
pub struct FluidParser {
    model: FluidModel,
    options: ReadOptions,
    base: ParserYaml,
}

impl FluidParser {
    /// `ReadFluidSystemType` and the constructor of ChParserSphYAML or ChParserTdpfYAML for a fluid file with the name `label`
    /// and the contents `text`; `read` gives the model and solver files by the names in the text.
    pub fn load(
        label: &str,
        text: &str,
        read: &dyn Fn(&str) -> Option<String>,
        options: ReadOptions,
    ) -> Res<Self> {
        FluidModel::load(label, text, read, options).map(|m| Self::new(m, options))
    }

    /// The parser that read this description with these options.
    pub fn new(model: FluidModel, options: ReadOptions) -> Self {
        let of = |name: &str, output: &OutputSettings, visual: &VisualSettings| {
            let (output, visual) = (output.clone(), visual.clone());
            ParserYaml::new(name, output, visual, options.compiled_quirks)
        };
        let mut base = match &model {
            FluidModel::Sph(d) => of(&d.name, &d.output, &d.visual),
            FluidModel::Tdpf(d) => of(&d.name, &d.output, &d.visual),
        };
        if let FluidModel::Sph(d) = &model {
            base.frame_acceleration = d.frame_acceleration.clone();
        }
        Self {
            model,
            options,
            base,
        }
    }

    /// `GetType`, see [`FluidModel::kind`].
    pub fn kind(&self) -> FluidType {
        self.model.kind()
    }

    /// What the files say, with `GetSphVisualizationSettings` in [`SphDescription::sph_visual`] and
    /// `GetTdpfVisualizationSettings` in [`TdpfDescription::tdpf_visual`].
    pub fn model(&self) -> &FluidModel {
        &self.model
    }

    /// The part that the class inherits from ChParserYAML.
    pub fn parser(&self) -> &ParserYaml {
        &self.base
    }
    pub fn parser_mut(&mut self) -> &mut ParserYaml {
        &mut self.base
    }

    /// `CreateFsiProblemSPH` or `CreateFsiSystemTDPF` without a multibody system, initialized: `GetFluidSystem`. A
    /// potential-flow model has `bodies` bodies and reads the hydrodynamic data from `files`; an SPH fluid has no body here
    /// and reads no file.
    pub fn create(&self, bodies: usize, files: &Files) -> Result<FluidSystem, BuildError> {
        Ok(match &self.model {
            FluidModel::Sph(d) => {
                if bodies != 0 {
                    return fluid_refusal(&d.name, "an SPH fluid takes its bodies from a wrapper");
                }
                FluidSystem::Sph(Box::new(d.fluid_system()?))
            }
            FluidModel::Tdpf(d) => FluidSystem::Tdpf(Box::new(d.fluid_system(
                bodies,
                d.gravity,
                files,
                self.options,
            )?)),
        })
    }

    /// `WriteOutput(frame, time)` of ChParserSphYAML and ChParserTdpfYAML, which open the output file and write no fluid data to
    /// it ("TODO", ChParserSphYAML.cpp:754, ChParserTdpfYAML.cpp:491). False without output.
    pub fn write_output(&mut self) -> bool {
        self.base.open_output()
    }
}

/// The coupled system of a wrapper with a potential-flow fluid.
#[derive(Clone, Debug)]
pub struct TdpfFsi {
    pub system: FloatingSystem,
    /// Name and multibody index of each floating system slot. The first `system.model().bodies()`
    /// entries follow the hydrodynamic file. Dry bodies follow in multibody order.
    pub bodies: Vec<(String, usize)>,
    /// The co-simulation step (s).
    pub step: f64,
}

impl TdpfFsi {
    /// Set the current command of a YAML motor controller.
    pub fn set_actuation(&mut self, name: &str, value: f64) -> Option<()> {
        self.system.set_actuation(name, value)
    }

    /// Set the force or torque of a named load controller, in the axes selected by `local_load`.
    pub fn set_load(&mut self, controller: &str, value: Vec3) -> Option<()> {
        self.system.set_load(controller, value)
    }
}

// Stage the multibody state alongside the fluid step. Keep the original
// distance anchors and lengths, motor targets, history and reactions here.
// The YAML builder supplies both sets of rows in reaction scatter order.
#[derive(Clone, Debug)]
pub(crate) struct FloatingAssembly {
    system: System,
    motors: Vec<super::BuiltMotor>,
    curves: Vec<(usize, f64, ForceFunctor)>,
    // Floating slots -> mechanical bodies and the current added-mass load
    // for the coupled ANCF solve. Empty for the rigid-only path.
    cable_bodies: Vec<usize>,
    added_load: Option<usize>,
    // Active MBS column block -> floating body index.
    order: Vec<usize>,
    // Rotation from MBS principal axes to the declared COM axes, by floating slot.
    principal_to_com: Vec<Quat>,
    // Floating blocks of the two ends in each load's own order. None is fixed.
    bushing_blocks: Vec<[Option<usize>; 2]>,
    compiled_quirks: bool,
}

// MBS diagonalizes inertia in its internal body frame P. Its local transform
// is REF -> P, while the YAML COM frame is C -> REF. Invert their product.
fn principal_to_com(body: &crate::physics::Body, spec: &super::description::Body) -> Quat {
    if spec.inertia_products == Vec3::ZERO {
        Quat::IDENTITY
    } else {
        (body.reference_to_com.rotation * spec.com.rotation)
            .normalized()
            .conjugate()
    }
}

fn rotate_triplet(q: Quat, values: &mut [f64]) {
    let v = q.rotate(Vec3::new(values[0], values[1], values[2]));
    values[..3].copy_from_slice(&[v.x, v.y, v.z]);
}

impl FloatingAssembly {
    pub(crate) fn has_cables(&self) -> bool {
        !self.cable_bodies.is_empty()
    }

    /// Cable nodes carry Cartesian position and slope. Neither needs
    /// the quaternion increment used by the rigid part of the state.
    pub(crate) fn cable_state(&self) -> Option<(Vec<f64>, Vec<f64>)> {
        let mut x = Vec::new();
        let mut v = Vec::new();
        for id in self.system.mesh_ids() {
            let (q, u) = self.system.mesh(id)?.state();
            if q.len() != u.len() {
                return None;
            }
            x.extend(q);
            v.extend(u);
        }
        Some((x, v))
    }

    pub(crate) fn cable_trial(
        &mut self,
        mut x: &[f64],
        mut v: &[f64],
        rows: &mut Vec<Vec<f64>>,
        gaps: &mut Vec<f64>,
    ) -> Option<crate::joints::implicit::Block> {
        use crate::ancf_core::MAX_MATRIX_ENTRIES;
        let n = 6 * self.cable_bodies.len();
        let width = n + v.len();
        for id in self.system.mesh_ids() {
            let mesh = self.system.mesh_mut(id)?;
            let (nx, nv) = mesh.coordinate_counts();
            let (q, x_tail) = x.split_at_checked(nx)?;
            let (u, v_tail) = v.split_at_checked(nv)?;
            mesh.set_state(q, u).ok()?;
            (x, v) = (x_tail, v_tail);
        }
        let mut block = self.system.floating_mesh_block()?;
        if !x.is_empty()
            || !v.is_empty()
            || n + block.rhs.len() != width
            || width.checked_mul(rows.len() + block.rows.len())? > MAX_MATRIX_ENTRIES
        {
            return None;
        }
        for row in rows.iter_mut() {
            row.resize(width, 0.);
        }
        for link in block.rows.drain(..) {
            let mut row = vec![0.; width];
            for (j, a) in link.world {
                let id = j / 6;
                if !self.system.body(id)?.fixed {
                    let i = self.cable_bodies.iter().position(|&b| b == id)?;
                    row[6 * i + j % 6] += a;
                }
            }
            for (slot, &axes) in row[..n]
                .as_chunks_mut::<6>()
                .0
                .iter_mut()
                .zip(&self.principal_to_com)
            {
                rotate_triplet(axes, &mut slot[3..]);
            }
            for (j, a) in link.block {
                *row.get_mut(n + j)? += a;
            }
            rows.push(row);
            gaps.push(-link.bias);
        }
        Some(block)
    }

    pub(crate) fn cable_tangent(
        &self,
        block: &mut crate::joints::implicit::Block,
        factors: [f64; 3],
    ) -> Option<()> {
        for ((_, matrix), id) in block.matrices.iter_mut().zip(self.system.mesh_ids()) {
            *matrix = self.system.mesh(id)?.joined_tangent(factors).ok()?;
        }
        Some(())
    }

    pub(crate) fn finish_cables(&mut self, mut acc: &[f64], lambda: &[f64]) -> Option<()> {
        for id in self.system.mesh_ids() {
            let mesh = self.system.mesh_mut(id)?;
            let (a, tail) = acc.split_at_checked(mesh.coordinate_counts().1)?;
            mesh.set_accelerations(a).ok()?;
            acc = tail;
        }
        self.system.scatter_floating_mesh_reactions(lambda)
    }

    // Use the existing joined rigid/FEA solve, including the off-diagonal
    // added mass and the cable's reactions on the moving bodies. The caller
    // stages both the fluid history and this mechanical state until success.
    pub(crate) fn step_cables(
        &mut self,
        h: f64,
        added: &crate::tdpf::added_mass::AddedMass,
        projected: bool,
        loads: &[crate::tdpf::hydro::BodyForce],
        commands: &FloatingLoads,
        bodies: &mut [FloatingBody],
    ) -> Option<()> {
        // The mechanical clone already owns the prescribed loads and TSDA
        // laws. Drive only the time-dependent commands and torque curves
        // here, leaving the reported fluid wrench independent of them.
        for (_, _, controller) in &commands.controlled {
            controller.drive(&mut self.system, self.compiled_quirks)?;
        }
        for motor in &self.motors {
            motor.drive(&mut self.system, self.compiled_quirks)?;
        }
        Model::apply_rsda_curves(&mut self.system, &self.curves)?;
        let ids = &self.cable_bodies;
        let load = HydrodynamicLoad::new(added.clone());
        if let Some(id) = self.added_load {
            self.system.set_hydrodynamic_load(id, load)?;
        } else {
            self.added_load = Some(
                self.system
                    .add_hydrodynamic_load(ids.get(..added.bodies())?, load)?,
            );
        }
        self.system
            .step_with_loads(h, |trial| {
                for (&id, wrench) in ids.iter().zip(loads) {
                    trial[id].apply_force(wrench.force);
                    trial[id].apply_torque(wrench.torque);
                }
            })
            .ok()?;
        if projected {
            self.system.project_floating_cables(self.added_load?)?;
        }
        // The multibody step has advanced each speed motor. Only command
        // history and the unwrapped rotation remain on the YAML side.
        for motor in &mut self.motors {
            motor.remember();
            motor.track_angle(self.system.bodies());
        }
        for (i, (&id, body)) in ids.iter().zip(bodies).enumerate() {
            let b = self.system.body(id)?;
            if !b.fixed {
                body.position = b.position;
                body.rotation = b.orientation * self.principal_to_com[i].conjugate();
                body.velocity = b.velocity;
                body.angular_velocity = body.rotation.conjugate().rotate(b.angular_velocity);
            }
        }
        Some(())
    }

    pub(crate) fn set_actuation(&mut self, name: &str, value: f64) -> Option<()> {
        let motor = self.motors.iter_mut().find(|m| m.name == name)?;
        motor.set_actuation(value, self.system.time())
    }

    pub(crate) fn apply_forces(&mut self, applied: &mut [f64]) -> Option<()> {
        let t = self.system.time();
        for m in &self.motors {
            m.drive(&mut self.system, self.compiled_quirks)?;
        }
        Model::apply_rsda_curves(&mut self.system, &self.curves)?;
        let mut bodies = self.system.bodies().to_vec();
        for b in &mut bodies {
            b.clear_loads();
        }
        for m in &self.motors {
            if let Some(i) = m.load {
                self.system
                    .link_loads
                    .get(i)?
                    .apply(&self.system.joints, &mut bodies, t)?;
            }
        }
        for i in 0..self.system.torsion_count() {
            for (id, _, torque) in self.system.torsion(i)?.loads(&bodies)? {
                bodies[id].apply_torque(torque);
            }
        }
        // ChJoint builds generic, elastic bushings with no plastic history.
        for mount in &self.system.bushings {
            mount.apply(&mut bodies)?;
        }
        let active = bodies.iter().filter(|b| !b.fixed);
        for (&i, b) in self.order.iter().zip(active) {
            let (f, twist) = b.accumulated_loads();
            let w = self.principal_to_com[i].rotate(b.orientation.conjugate().rotate(twist));
            for (dst, x) in applied[6 * i..6 * i + 6]
                .iter_mut()
                .zip([f.x, f.y, f.z, w.x, w.y, w.z])
            {
                *dst += x;
            }
        }
        Some(())
    }

    // At the tentative pose the position projection uses only C, with
    // motor targets sampled at the end of the step. The velocity solve
    // also uses the prescribed rate and scales the gap by 1/h.
    pub(crate) fn projection_rows(
        &mut self,
        width: usize,
        cq: &mut Vec<Vec<f64>>,
        qc: &mut Vec<f64>,
    ) -> Option<()> {
        for motor in &self.motors {
            motor.drive(&mut self.system, self.compiled_quirks)?;
        }
        self.append_rows(width, None, cq, qc)
    }

    pub(crate) fn append_rows(
        &self,
        width: usize,
        velocity: Option<(f64, f64)>,
        cq: &mut Vec<Vec<f64>>,
        qc: &mut Vec<f64>,
    ) -> Option<()> {
        // Ordinary joint rows already precede these in the floating solve.
        // Append the rod rows, then the motor rows, in System order.
        for row in self.system.load_constraint_jacobians().ok()? {
            if row.distance.is_none() && !self.motors.iter().any(|m| m.joint == Some(row.joint)) {
                continue;
            }
            let mut packed = vec![0.; width];
            for (column, value) in row.jacobian {
                let i = self.order.get(column / 6)?;
                packed[6 * i + column % 6] += value;
            }
            // The row multiplies a body-local rate. Convert its angular
            // covector to COM axes before packing it with the floating rows.
            for (block, &q) in packed
                .as_chunks_mut::<6>()
                .0
                .iter_mut()
                .zip(&self.principal_to_com)
            {
                if q != Quat::IDENTITY {
                    rotate_triplet(q, &mut block[3..]);
                }
            }
            cq.push(packed);
            qc.push(match velocity {
                Some((h, recovery)) => -(row.gap / h).clamp(-recovery, recovery) - row.rate,
                None => -row.gap,
            });
        }
        Some(())
    }

    // Keep both off-diagonal blocks, without symmetrizing. Euler uses
    // h R + h² K and HHT uses gamma h R + beta h² K.
    pub(crate) fn add_bushing_blocks(
        &self,
        [r, k]: [f64; 2],
        n: usize,
        matrix: &mut [f64],
    ) -> Option<()> {
        for (mount, ends) in self.system.bushings.iter().zip(&self.bushing_blocks) {
            let jac = mount.jacobians(self.system.bodies())?;
            let mut block: [[f64; 12]; 12] = std::array::from_fn(|i| {
                std::array::from_fn(|j| k * jac.stiffness[i][j] + r * jac.damping[i][j])
            });
            // Each pair block maps velocities to wrenches. Rotate its
            // angular rows and columns, including mixed-body terms.
            for (end, &slot) in ends.iter().enumerate() {
                let Some(slot) = slot else { continue };
                let q = self.principal_to_com[slot];
                if q == Quat::IDENTITY {
                    continue;
                }
                let k = end * 6 + 3;
                for row in &mut block {
                    rotate_triplet(q, &mut row[k..]);
                }
                for col in 0..12 {
                    let mut v = std::array::from_fn::<_, 3, _>(|i| block[k + i][col]);
                    rotate_triplet(q, &mut v);
                    for (i, x) in v.into_iter().enumerate() {
                        block[k + i][col] = x;
                    }
                }
            }
            for (i, row) in block.iter().enumerate() {
                let Some(a) = ends[i / 6] else { continue };
                let start = (6 * a + i % 6) * n;
                for (j, value) in row.iter().enumerate() {
                    if let Some(b) = ends[j / 6] {
                        matrix[start + 6 * b + j % 6] += value;
                    }
                }
            }
        }
        Some(())
    }

    pub(crate) fn advance(
        &mut self,
        bodies: &[FloatingBody],
        h: f64,
        lambda: &[f64],
    ) -> Option<()> {
        self.scatter_trial(bodies, h)?;
        self.finish_trial(lambda)
    }

    pub(crate) fn speed_count(&self) -> usize {
        self.motors
            .iter()
            .filter(|m| matches!(m.kind, MotorKind::LinearSpeed | MotorKind::RotationSpeed))
            .count()
    }

    // ChLinkMotor{Linear,Rotation}Speed contributes an auxiliary unit mass.
    // Its velocity holds the integrated command. Set the trial target using
    // its increment since the last exchange and return the prescribed rates.
    pub(crate) fn scatter_implicit(
        &mut self,
        bodies: &[FloatingBody],
        elapsed: f64,
        increments: &[f64],
    ) -> Option<Vec<f64>> {
        let mut commands = Vec::with_capacity(increments.len());
        for m in &self.motors {
            if matches!(m.kind, MotorKind::LinearSpeed | MotorKind::RotationSpeed) {
                let delta = *increments.get(commands.len())?;
                if elapsed > 0. {
                    m.set_trial_speed(&mut self.system, delta / elapsed)?;
                }
                commands.push(m.sample(self.system.time() + elapsed)?[0]);
            }
        }
        if elapsed > 0. {
            self.scatter_trial(bodies, elapsed)?;
        }
        Some(commands)
    }

    pub(crate) fn scatter_trial(&mut self, bodies: &[FloatingBody], h: f64) -> Option<()> {
        let mut x = Vec::with_capacity(7 * bodies.len());
        let mut v = Vec::with_capacity(6 * bodies.len());
        for &i in &self.order {
            let b = bodies.get(i)?;
            let axes = self.principal_to_com[i];
            let (p, u) = (b.position, b.velocity);
            let q = b.rotation * axes;
            let w = axes.conjugate().rotate(b.angular_velocity);
            x.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            v.extend([u.x, u.y, u.z, w.x, w.y, w.z]);
        }
        self.system
            .state_scatter(&x, &v, self.system.time() + h)
            .ok()?;
        for m in &mut self.motors {
            m.remember();
            m.track_angle(self.system.bodies());
            if let Some(i) = m.joint {
                let mut joint = *self.system.joints.get(i)?;
                joint.advance_rotation_speed(h, self.system.bodies());
                self.system.joints[i] = joint;
            }
        }
        Some(())
    }

    pub(crate) fn finish_trial(&mut self, lambda: &[f64]) -> Option<()> {
        self.system.state_scatter_reactions(lambda).ok()?;
        self.system.track_torsion();
        Some(())
    }
}

// Retain only the installed load laws and the mapping from model order to
// moving-body order. A load on a fixed support has no equation to update.
#[derive(Clone, Debug, Default)]
pub(crate) struct FloatingLoads {
    prescribed: Vec<(usize, BodyLoad, Option<LoadFunction>)>,
    controlled: Vec<(Option<usize>, BodyLoad, super::BuiltController)>,
    compiled_quirks: bool,
}

impl FloatingLoads {
    fn new(model: &Model, place: impl Fn(usize) -> Option<usize>) -> Self {
        let mut out = Self {
            compiled_quirks: model.compiled_quirks,
            ..Default::default()
        };
        for &id in &model.loads {
            let load = model.system.loads[id];
            if let Some(index) = place(load.body) {
                out.prescribed
                    .push((index, load, model.system.body_load_function(id).cloned()));
            }
        }
        for c in &model.controllers {
            let load = model.system.loads[c.load];
            out.controlled.push((place(load.body), load, c.clone()));
        }
        out
    }

    pub(crate) fn set_load(&mut self, name: &str, value: Vec3) -> Option<()> {
        value.is_finite().then_some(())?;
        let (_, _, c) = self
            .controlled
            .iter_mut()
            .find(|(_, _, c)| c.name == name)?;
        c.value = value;
        Some(())
    }

    pub(crate) fn reset(&mut self) {
        for (_, _, c) in &mut self.controlled {
            c.reset_command();
        }
    }

    pub(crate) fn commit(&mut self) {
        for (_, _, c) in &mut self.controlled {
            c.remember();
        }
    }

    // Add the world force and body-local moment to the mechanical RHS.
    // Leave the hydrodynamic output untouched, including on dry payloads.
    pub(crate) fn add_to(
        &self,
        bodies: &[FloatingBody],
        time: f64,
        at_step_start: bool,
        rhs: &mut [f64],
    ) -> Option<()> {
        let mut add = |i: usize, load: BodyLoad, scale: f64| {
            let b = &bodies[i];
            let (f, torque) = load.wrench_at(b.position, b.rotation, scale)?;
            let t = b.rotation.conjugate().rotate(torque);
            for (r, v) in rhs[6 * i..6 * i + 6]
                .iter_mut()
                .zip([f.x, f.y, f.z, t.x, t.y, t.z])
            {
                *r += v;
            }
            Some(())
        };
        for (i, load, law) in &self.prescribed {
            let scale = match law {
                Some(function) => function.value(time)?,
                None => load.modulation.value(time)?,
            };
            add(*i, *load, scale)?;
        }
        for (i, load, c) in &self.controlled {
            if let Some(i) = i {
                let mut command = *load;
                // The compiled parser still has the last command in the
                // assembled load at step start. A Newton trial refreshes it.
                c.drive_load(&mut command, self.compiled_quirks && at_step_start);
                add(*i, command, 1.)?;
            }
        }
        Some(())
    }
}

/// The system of `CreateFsiSystem`: `GetFsiSystem`.
#[derive(Clone, Debug)]
pub enum CoupledSystem {
    Sph(Box<SphFsi>),
    Tdpf(Box<TdpfFsi>),
}

/// A [`CoupledSystem`] whose parts the caller keeps elsewhere.
#[derive(Clone, Copy, Debug)]
pub enum CoupledRef<'a> {
    Sph(&'a SphFsi),
    Tdpf(&'a FloatingSystem),
}

/// `GetFluidSystem` of a coupled system.
#[derive(Clone, Copy, Debug)]
pub enum FluidRef<'a> {
    Sph(&'a run::System),
    Tdpf(&'a HydroModel),
}

impl CoupledSystem {
    /// The argument of [`FsiParser::output`] and [`FsiParser::multibody_system`].
    pub fn get(&self) -> CoupledRef<'_> {
        match self {
            Self::Sph(s) => CoupledRef::Sph(s),
            Self::Tdpf(s) => CoupledRef::Tdpf(&s.system),
        }
    }

    /// `GetFluidSystem`.
    pub fn fluid_system(&self) -> FluidRef<'_> {
        match self {
            Self::Sph(s) => FluidRef::Sph(s.fsi.fluid()),
            Self::Tdpf(s) => FluidRef::Tdpf(s.system.model()),
        }
    }

    /// The simulation time (s).
    pub fn time(&self) -> f64 {
        match self {
            Self::Sph(s) => s.system.time(),
            Self::Tdpf(s) => s.system.time(),
        }
    }

    /// One co-simulation step of `h` seconds. An error leaves the system unchanged.
    pub fn step(&mut self, h: f64) -> Result<(), BuildError> {
        match self {
            Self::Sph(s) => {
                let stepped = s.fsi.step(&mut s.system, h);
                stepped.or_else(|e| fluid_refusal("step", format!("{e:?}")))
            }
            Self::Tdpf(s) => match s.system.step(h) {
                Some(_) => Ok(()),
                None => fluid_refusal("step", "the step is not valid or has no solution"),
            },
        }
    }
}

/// What [`FsiParser::set_output_dir`] did.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FsiOutputDir {
    /// The terminal text of the three parsers, empty unless verbose.
    pub text: String,
    /// The directories to create, in this order, with their missing parents.
    pub create: Vec<String>,
}

/// `ChParserFsiYAML`: the parser of an FSI wrapper, with those of its multibody and fluid files.
#[derive(Debug)]
pub struct FsiParser {
    description: FsiDescription,
    options: ReadOptions,
    base: ParserYaml,
    mbs: ParserYaml,
    fluid: FluidParser,
    /// The multibody model of the system that [`FsiParser::create_fsi_system`] made last.
    model: Option<Model>,
    /// The FSI bodies of that system, in the order of its fluid.
    bodies: Vec<(String, usize)>,
}

impl FsiParser {
    /// The constructor of ChParserFsiYAML, with the arguments of [`FsiDescription::load_with`].
    pub fn load(
        text: &str,
        read: &dyn Fn(&str) -> Option<String>,
        reference: &str,
        exists: &dyn Fn(&str) -> bool,
        options: ReadOptions,
    ) -> Res<Self> {
        let d = FsiDescription::load_with(text, read, reference, exists, options)?;
        Ok(Self::new(d, options))
    }

    /// The parser that read this description with these options.
    pub fn new(description: FsiDescription, options: ReadOptions) -> Self {
        let d = &description;
        let quirks = options.compiled_quirks;
        let mbs = ParserYaml::of(&d.mbs, quirks);
        let fluid = FluidParser::new(d.fluid_model.clone(), options);
        let (output, visual) = (d.output.clone(), d.visual.clone());
        let mut base = ParserYaml::new(&d.name, output, visual, quirks);
        base.frame_acceleration = d.frame_acceleration.clone();
        // The base class asks the overridden VisualizationEnabled.
        base.visual.render = mbs.visual.render || fluid.base.visual.render;
        Self {
            base,
            mbs,
            fluid,
            model: None,
            bodies: Vec::new(),
            options,
            description,
        }
    }

    pub fn description(&self) -> &FsiDescription {
        &self.description
    }

    /// The part that the class inherits from ChParserYAML.
    pub fn parser(&self) -> &ParserYaml {
        &self.base
    }
    pub fn parser_mut(&mut self) -> &mut ParserYaml {
        &mut self.base
    }

    /// `GetMbsParser`: the settings, the output and the frames of the multibody parser.
    pub fn mbs_parser(&self) -> &ParserYaml {
        &self.mbs
    }

    /// `GetCfdParser`, whose [`FluidParser::kind`] is `GetFluidSystemType`.
    pub fn cfd_parser(&self) -> &FluidParser {
        &self.fluid
    }

    /// The parser that writes the output of a phase: 0 the wrapper, 1 the multibody file, 2 the fluid file.
    pub fn output_parser(&self, phase: usize) -> Option<&ParserYaml> {
        [&self.base, &self.mbs, &self.fluid.base]
            .get(phase)
            .copied()
    }

    /// `OutputEnabled`: whether at least one of the two phases has output.
    pub fn output_enabled(&self) -> bool {
        self.mbs.output_enabled() || self.fluid.base.output_enabled()
    }

    /// `VisualizationEnabled`: whether at least one of the two phases is drawn.
    pub fn visualization_enabled(&self) -> bool {
        self.base.visual.render
    }

    /// The argument `verbose` of the constructor, which all three parsers take.
    pub fn set_verbose(&mut self, verbose: bool) {
        for parser in [&mut self.base, &mut self.mbs, &mut self.fluid.base] {
            parser.set_verbose(verbose);
        }
    }

    /// `SetOutputDir`: the root directory `dir`, with the subdirectories `mbs` and `fluid` for the phases that have output.
    /// `is_directory` answers whether `dir` exists, which only the output of the wrapper itself needs. A refusal changes
    /// nothing.
    pub fn set_output_dir(
        &mut self,
        dir: &str,
        is_directory: impl FnOnce(&str) -> bool,
    ) -> Res<FsiOutputDir> {
        let mut parsers = [self.base.clone(), self.mbs.clone(), self.fluid.base.clone()];
        let mut done = FsiOutputDir::default();
        let first = parsers[0].set_output_dir(dir, is_directory)?;
        done.create.extend(first.create);
        done.text = first.text;
        for (parser, name) in parsers[1..].iter_mut().zip(["mbs", "fluid"]) {
            if parser.output_enabled() {
                let folder = format!("{dir}/{name}");
                let set = parser.set_output_dir(&folder, |_| true)?;
                done.create.push(folder);
                done.create.extend(set.create);
                done.text.push_str(&set.text);
            }
        }
        [self.base, self.mbs, self.fluid.base] = parsers;
        Ok(done)
    }

    /// `CreateFsiSystem`: the multibody model of the wrapper coupled to its fluid. For an SPH fluid this is
    /// [`FsiDescription::sph_system`]; for a potential-flow fluid the free bodies and links of the model float in the
    /// hydrodynamic model of `files` ([`FloatingSystem`]), under the gravity of the wrapper.
    ///
    /// Dry moving bodies participate in the multibody solve without direct fluid loading.
    /// Both wet and dry bodies may use an offset or rotated COM frame, with a positive-definite inertia tensor in its axes.
    /// Fixed wet bodies retain their state and receive fluid loads without a mechanical equation.
    /// Dry ANCF cables may connect to the bodies through FEA constraints with SPARSE_LU or SPARSE_QR
    /// and one of the three Euler steppers or HHT. Dry cables support rigid joints, distance constraints, motors,
    /// elastic bushings, translational and rotational springs and body loads.
    /// Refused for a potential-flow fluid: FSI meshes, frame acceleration,
    /// and any part but the eight rigid joint types, lock, spherical, revolute or universal bushings, distance constraints, validated TSDA and RSDA
    /// laws, body loads and linear or rotary motors. Loads and motors can be prescribed or controlled.
    /// The floating step uses a direct solve. Rigid models requesting projected Euler also
    /// apply a position correction. Fully implicit Euler and HHT iterate the mechanical
    /// solve at a fixed fluid exchange. Projected cables use the coupled mass matrix at the trial pose.
    /// Models with bushings require a solver that accepts stiffness and damping matrices.
    pub fn create_fsi_system(&mut self, files: &Files) -> Result<CoupledSystem, BuildError> {
        let mut d = self.description.coupled_mbs();
        let quirks = self.options.compiled_quirks;
        let (model, system) = match &self.description.fluid_model {
            FluidModel::Sph(_) => {
                let model = Model::build_with(d, Frame::IDENTITY, "", quirks)?;
                let system = self.description.sph_system_of(Some(&model), self.options)?;
                (model, CoupledSystem::Sph(Box::new(system)))
            }
            FluidModel::Tdpf(t) => {
                d.sim.integrator = IntegratorSettings {
                    time_step: d.sim.integrator.time_step,
                    ..Default::default()
                };
                // Bushings and ANCF cables require stiffness blocks.
                if d.fea_beams.is_empty() && !d.joints.iter().any(|(_, j)| j.bushing.is_some()) {
                    d.sim.solver = SolverSettings::default();
                }
                let mut model = Model::new(d, quirks)?;
                model.populate_for(Frame::IDENTITY, "", true)?;
                let system = self.floating(&mut model, t, files)?;
                (model, CoupledSystem::Tdpf(Box::new(system)))
            }
        };
        self.bodies = match &system {
            CoupledSystem::Sph(s) => s.bodies.clone(),
            CoupledSystem::Tdpf(s) => s.bodies.clone(),
        };
        self.model = Some(model);
        Ok(system)
    }

    fn floating(
        &self,
        model: &mut Model,
        t: &TdpfDescription,
        files: &Files,
    ) -> Result<TdpfFsi, BuildError> {
        let d = &self.description;
        let f = &d.fluid_file;
        if !d.meshes.is_empty() {
            return fluid_refusal(f, "FSI FEA meshes need an SPH fluid");
        }
        if d.frame_acceleration.is_some() {
            return fluid_refusal(f, "a frame acceleration needs an SPH fluid");
        }
        if !(d.step.is_finite() && d.step > 0.) {
            return fluid_refusal(f, "the co-simulation step must be positive");
        }
        let m = &d.mbs;
        let cables = !m.fea_beams.is_empty();
        if cables
            && (!matches!(
                m.sim.solver.kind,
                SolverType::SparseLu | SolverType::SparseQr
            ) || !matches!(
                m.sim.integrator.kind,
                IntegratorType::EulerImplicitLinearized
                    | IntegratorType::EulerImplicitProjected
                    | IntegratorType::EulerImplicit
                    | IntegratorType::Hht
            ))
        {
            return fluid_refusal(
                f,
                "dry cables require an Euler stepper or HHT with SPARSE_LU or SPARSE_QR",
            );
        }
        // The hydrodynamic bodies are those of `fsi_bodies`, in this order.
        let mut bodies = Vec::new();
        for (name, _) in &d.bodies {
            for (id, n) in model.body_names.iter().enumerate() {
                if n == name {
                    bodies.push((name.clone(), id));
                }
            }
        }
        // The file and the added-mass blocks describe only this prefix.
        let wet = bodies.len();
        for (id, name) in model.body_names.iter().enumerate() {
            if model.system.body(id).is_some_and(|b| !b.fixed)
                && !bodies[..wet].iter().any(|b| b.1 == id)
            {
                bodies.push((name.clone(), id));
            }
        }
        if bodies.len() > crate::tdpf::added_mass::MAX_BODIES {
            return fluid_refusal(f, "too many bodies for a floating system");
        }
        let mut fixed = Vec::new();
        let mut states = Vec::new();
        let mut reference_to_com = Vec::with_capacity(wet);
        let mut axes = Vec::with_capacity(bodies.len());
        for (slot, (name, id)) in bodies.iter().enumerate() {
            let refuse = |reason: &str| refuse(Part::Body, name, reason);
            let Some(b) = model.system.body_mut(*id) else {
                return refuse("no such body");
            };
            if bodies.iter().filter(|other| other.1 == *id).count() > 1 {
                return refuse("an FSI body must be named once");
            }
            let spec = &m.bodies[*id].1;
            if b.fixed {
                // Fixed supports have no MBS velocity coordinates. SEA-Stack
                // still reads the rates set by ChParserMbsYAML::Populate.
                fixed.push(slot);
                b.velocity = spec.lin_vel;
                b.angular_velocity = b.orientation.rotate(spec.ang_vel);
            }
            axes.push(principal_to_com(b, spec));
            if slot < wet {
                reference_to_com.push(spec.com.inverse());
            }
            // ChBody::SetInertiaXY takes signed (xy, xz, yz). Both the
            // coupling and the floating solve use the declared COM axes.
            let Vec3 {
                x: xy,
                y: xz,
                z: yz,
            } = spec.inertia_products;
            let (i, rotation) = if spec.inertia_products == Vec3::ZERO {
                (b.inertia, b.orientation)
            } else {
                (
                    spec.inertia_moments,
                    (spec.rot * spec.com.rotation).normalized(),
                )
            };
            states.push(FloatingBody {
                mass: if b.fixed { spec.mass } else { b.mass() },
                inertia: [[i.x, xy, xz], [xy, i.y, yz], [xz, yz, i.z]],
                position: b.position,
                rotation,
                velocity: b.velocity,
                angular_velocity: rotation.conjugate().rotate(b.angular_velocity),
            });
        }
        // An end on a free body is its index; an end on a fixed body is the ground.
        let place = |id: usize| {
            bodies
                .iter()
                .position(|b| b.1 == id)
                .filter(|_| model.system.body(id).is_some_and(|body| !body.fixed))
        };
        let mut ids = Vec::new();
        for (id, name) in model.body_names.iter().enumerate() {
            ids.push((name.as_str(), place(id)));
        }
        let end = |part: Part, link: &str, body: &str| match ids.iter().find(|b| b.0 == body) {
            Some(b) => Ok(b.1),
            None => refuse(part, link, format!("no body named '{body}'")),
        };
        let mut links = Vec::new();
        for (name, j) in &m.joints {
            if j.bushing.is_some() {
                // The bushing supplies a wrench and a matrix block through the assembly.
                continue;
            }
            let body1 = end(Part::Joint, name, &j.body1)?;
            let body2 = end(Part::Joint, name, &j.body2)?;
            let kind = match j.kind {
                JointType::Lock => LockKind::Lock,
                JointType::Revolute => LockKind::Revolute,
                JointType::Prismatic => LockKind::Prismatic,
                JointType::Spherical => LockKind::Spherical,
                JointType::Cylindrical => LockKind::Cylindrical,
                JointType::PointLine => LockKind::PointLine,
                JointType::PointPlane => LockKind::PointPlane,
                JointType::Universal => {
                    links.push(FloatingLink::Universal {
                        body1,
                        body2,
                        frame1: j.frame,
                        frame2: j.frame,
                    });
                    continue;
                }
            };
            links.push(FloatingLink::Lock {
                kind,
                body1,
                body2,
                frame1: j.frame,
                frame2: j.frame,
            });
        }
        // A spring reads the rates of its ends, so a fixed wet body keeps its slot.
        // The solve holds that slot and gives it no mechanical equation.
        let spring_end = |link: &str, body: &str| {
            let id = model.body_names.iter().position(|n| n == body);
            match id.and_then(|id| bodies[..wet].iter().position(|b| b.1 == id)) {
                Some(slot) => Ok(Some(slot)),
                None => end(Part::Tsda, link, body),
            }
        };
        let mut springs = Vec::new();
        for (i, (name, s)) in m.tsdas.iter().enumerate() {
            // The model was built from this description, in declaration order and without a prefix.
            let Some(law) = model
                .tsdas
                .get(i)
                .filter(|(installed, _)| installed == name)
                .and_then(|(_, id)| model.system.spring_force_law(*id))
            else {
                return refuse(Part::Tsda, name, "missing multibody force law");
            };
            springs.push(law);
            links.push(FloatingLink::Spring {
                body1: spring_end(name, &s.body1)?,
                body2: spring_end(name, &s.body2)?,
                point1: s.point1,
                point2: s.point2,
                // The registered law replaces both linear coefficients.
                stiffness: 0.,
                damping: 0.,
            });
        }
        let fluid = t.fluid_system(wet, d.gravity, files, self.options)?;
        let mut system = FloatingSystem::with_dry_bodies(
            fluid,
            states,
            d.gravity,
            &t.h5_reference_points,
            reference_to_com,
            fixed,
        )
        .or_else(|e| fluid_refusal(f, e))?;
        // ChSystem::SetMaxPenetrationRecoverySpeed of a new system (ChSystem.cpp:56), which the parser keeps.
        system
            .set_links_with_springs(&links, 0.6, Some(&springs))
            .or_else(|e| fluid_refusal(f, e))?;
        system.projected = m.sim.integrator.kind == IntegratorType::EulerImplicitProjected;
        if matches!(
            m.sim.integrator.kind,
            IntegratorType::EulerImplicit | IntegratorType::Hht
        ) {
            let mut controls = crate::timestepper::ImplicitControls::default();
            m.sim
                .integrator
                .configure_newton(&mut controls)
                .or_else(|e| fluid_refusal(f, e.to_string()))?;
            system.implicit = Some(controls);
            if m.sim.integrator.kind == IntegratorType::Hht {
                system.enable_hht();
            }
        }
        system.yaml_loads = FloatingLoads::new(model, place);
        if cables
            || !model.constraints.is_empty()
            || !model.motors.is_empty()
            || !model.rsdas.is_empty()
            || !model.bushings.is_empty()
        {
            let count = links.len()
                + model.constraints.len()
                + model.motors.len()
                + model.rsdas.len()
                + model.bushings.len();
            if count > crate::tdpf::constraints::MAX_LINKS {
                return fluid_refusal(f, "too many joints, bushings, rods, springs and motors");
            }
            let mut mechanical = model.system.clone();
            let mut cable_bodies = Vec::new();
            if cables {
                mechanical.gravity = d.gravity;
                if system.projected {
                    // The projected step uses C/h without the linearized recovery cap.
                    mechanical.set_max_penetration_recovery_speed(Some(f64::MAX));
                }
                // Model keeps elastic mounts separately. The mechanical step
                // assembles their forces and tangent blocks alongside the
                // cable, so only kinematic joints consume a joint index.
                let kinematic = m.joints.iter().filter(|(_, j)| j.bushing.is_none());
                for ((name, j), (_, id)) in kinematic.zip(&model.joints) {
                    // Expose the five slide rows in the YAML marker axes.
                    if j.kind == JointType::Prismatic {
                        let [a, b] = mechanical.joints[*id].bodies();
                        let mask = [true, true, false, true, true, true];
                        let Some(slide) =
                            Joint::mate(a, b, j.frame, j.frame, mask, mechanical.bodies())
                        else {
                            return refuse(Part::Joint, name, "invalid slide markers");
                        };
                        mechanical.joints[*id] = slide;
                    }
                }
                cable_bodies.extend(bodies.iter().map(|(_, id)| *id));
            }
            system.install_assembly(FloatingAssembly {
                system: mechanical,
                cable_bodies,
                added_load: None,
                motors: model.motors.clone(),
                curves: model.curves.clone(),
                order: (0..model.body_names.len()).filter_map(place).collect(),
                principal_to_com: axes,
                bushing_blocks: model
                    .system
                    .bushings
                    .iter()
                    .map(|m| [place(m.a), place(m.b)])
                    .collect(),
                compiled_quirks: model.compiled_quirks,
            });
        }
        Ok(TdpfFsi {
            system,
            bodies,
            step: d.step,
        })
    }

    /// `GetMultibodySystem`: the multibody system with the state of `coupled`, a system of the last
    /// [`FsiParser::create_fsi_system`]. None before that call or for a system of another file.
    pub fn multibody_system(&mut self, coupled: CoupledRef) -> Option<&System> {
        self.model_of(coupled).map(|m| &m.system)
    }

    fn model_of(&mut self, coupled: CoupledRef) -> Option<&mut Model> {
        let sph = matches!(coupled, CoupledRef::Sph(_));
        if sph != (self.fluid.kind() == FluidType::Sph) {
            return None;
        }
        let model = self.model.as_mut()?;
        let time = match coupled {
            CoupledRef::Sph(s) => {
                // The coupling adds one body, the ground of the wall markers, after those of the model.
                if s.ground != model.body_names.len() || s.bodies != self.bodies {
                    return None;
                }
                model.system = s.system.clone();
                s.system.time()
            }
            CoupledRef::Tdpf(s) => {
                if s.bodies().len() != self.bodies.len() {
                    return None;
                }
                if let Some(state) = s.assembly.as_deref() {
                    model.system.clone_from(&state.system);
                    model.motors.clone_from(&state.motors);
                }
                let mut system = model.system.clone();
                for ((_, id), b) in self.bodies.iter().zip(s.bodies()) {
                    let body = system.body_mut(*id)?;
                    body.position = b.position;
                    let axes = principal_to_com(body, &model.description.bodies[*id].1);
                    body.orientation = b.rotation * axes;
                    body.velocity = b.velocity;
                    body.angular_velocity = b.rotation.rotate(b.angular_velocity);
                }
                model.system = system;
                s.time()
            }
        };
        if time > 0. {
            model.stepped = model.starts.len();
        }
        Some(model)
    }

    /// `Output(time)`: write the frame of each phase that has output and is due, with the state of `coupled`. Returns the
    /// frames that were written, of the multibody and of the fluid phase; one call writes at most one frame of each, also
    /// after a jump over several. Potential-flow joint reactions come from the last successful step.
    ///
    /// Each child owns its frame counter and rate, including when other wrappers run concurrently.
    pub fn output(
        &mut self,
        time: f64,
        coupled: CoupledRef,
    ) -> Result<[Option<i32>; 2], BuildError> {
        let frames = [self.mbs.output_due(time), self.fluid.base.output_due(time)];
        if let Some(frame) = frames[0] {
            let (rows, cable_links) = match coupled {
                CoupledRef::Tdpf(s)
                    if s.assembly
                        .as_deref()
                        .is_some_and(FloatingAssembly::has_cables) =>
                {
                    if s.implicit.is_some() {
                        (s.joint_multipliers(), false)
                    } else {
                        (None, true)
                    }
                }
                CoupledRef::Tdpf(s) => (s.joint_multipliers(), false),
                CoupledRef::Sph(_) => (None, false),
            };
            let Some(model) = self.model_of(coupled) else {
                return refuse(Part::Input, "output", "not a system of this parser");
            };
            let Some(mut components) = model.output_with_multipliers(rows, cable_links) else {
                return refuse(Part::Input, "output", "the state is not finite");
            };
            match coupled {
                // ChBodyAuxRef reports the COM orientation in the axes of the
                // original tensor. The multibody view keeps its principal axes.
                CoupledRef::Tdpf(s) => {
                    for ((_, id), b) in self.bodies.iter().zip(s.bodies()) {
                        components.bodies[*id].com.rot = b.rotation;
                    }
                }
                CoupledRef::Sph(s) => {
                    for (id, body) in components.bodies.iter_mut().enumerate() {
                        let Some(rotation) = s.com_rotation(id) else {
                            return refuse(Part::Input, "output", "missing SPH multibody state");
                        };
                        body.com.rot = rotation;
                    }
                }
            }
            self.mbs
                .write_output(frame, time, &[&components], &[])
                .or_else(|e| refuse(Part::Input, "output", format!("{e:?}")))?;
            self.mbs.output_done();
        }
        if frames[1].is_some() {
            self.fluid.write_output();
            self.fluid.base.output_done();
        }
        Ok(frames)
    }

    /// The next output frames of the multibody and of the fluid phase.
    pub fn frames(&self) -> [i32; 2] {
        [self.mbs.frames()[0], self.fluid.base.frames()[0]]
    }

    /// Go on from the output frames of another parser, see [`FsiParser::output`]. Negative counts are refused.
    pub fn set_frames(&mut self, frames: [i32; 2]) -> bool {
        let valid = frames.iter().all(|f| *f >= 0);
        if valid {
            for (parser, frame) in [&mut self.mbs, &mut self.fluid.base]
                .into_iter()
                .zip(frames)
            {
                let render = parser.frames()[1];
                parser.set_frames([frame, render]);
            }
        }
        valid
    }
}

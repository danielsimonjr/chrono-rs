//! The instances of the model of a [`Model`] and its external controllers: `Depopulate`, the `Find` functions, the
//! `Attach` and `Apply` functions, the output and the visual shapes of the meshes of `ChParserMbsYAML`.
//!
//! A name without a prefix is that of the model file. An instance of None is the current one, the last that
//! [`Model::populate`] made.
use super::build::{refuse, BuildError, Model, Part};
use super::description::{FeaBeam, JointType, OutputNodes};
use super::output::{body_state, joint_state};
use super::utils::FunctionSpec;
use super::ParserYaml;
use crate::assets::record::{FeaGlyph, FeaShape};
use crate::chrono_io::output::{
    BushingState, Components, MeshNodes, MotorState, NodeState, RsdaState, TsdaState,
};
use crate::color::{Color, Colormap};
use crate::math::Vec3;
use crate::physics::System;
use crate::render::fea::DataType;
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::fmt;
use std::rc::Rc;

/// A `ChLinkNodeNode` in a populated YAML model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NodePair {
    /// Zero-based mesh and local node indices in the order specified by the link.
    pub nodes: [(usize, usize); 2],
    /// Position of node 1 minus that of node 2 in world coordinates, in m.
    pub violation: Vec3,
    /// World-space reactions on nodes 1 and 2 in N.
    pub forces: [Vec3; 2],
}

/// Most instances of a model at one time.
pub const MAX_INSTANCES: usize = 256;
/// Most elements (bodies, links, loads, motors, FEA nodes) that several instances may add to a system, those of removed
/// instances included: a system keeps the index of a removed element.
pub const MAX_PARTS: usize = 8192;
/// Largest distance of a model frame from the origin, in metres; the position of a body keeps 1e-7 m there.
pub const MAX_OFFSET: f64 = 1e9;
/// Longest prefix, in bytes.
pub const MAX_PREFIX: usize = 256;

/// `ChLoadController`: an external controller of the load on a body.
pub trait LoadController {
    /// Called when the controller is attached to an instance.
    fn initialize(&mut self, _model: &Model, _instance: usize) {}
    /// Called at the start of each step with the time (s).
    fn synchronize(&mut self, _time: f64) {}
    /// Advance the state of the controller by the step size (s).
    fn advance(&mut self, _step: f64) {}
    /// The force (N) or torque (N·m), in the axes that the file chose with `local_load`.
    fn load(&self) -> Vec3;
    /// Restore state saved in synchronize after a rejected implicit step.
    fn rollback(&mut self) {}
}

/// `ChMotorController`: an external controller of a motor.
pub trait MotorController {
    /// Called when the controller is attached to an instance.
    fn initialize(&mut self, _model: &Model, _instance: usize) {}
    /// Called at the start of each step with the time (s).
    fn synchronize(&mut self, _time: f64) {}
    /// Advance the state of the controller by the step size (s).
    fn advance(&mut self, _step: f64) {}
    /// The position, speed or force that the motor takes.
    fn actuation(&self) -> f64;
    /// Undo one synchronize/advance pair after a rejected implicit step. Stateful controllers
    /// should save their state in synchronize and restore it here. Stateless ones need no hook.
    fn rollback(&mut self) {}
}

/// `LoadControllerLoads`: load controller names of the model file with their loads (N or N·m).
pub type LoadControllerLoads = BTreeMap<String, Vec3>;
/// `MotorControllerActuations`: motor names of the model file with their actuations.
pub type MotorControllerActuations = BTreeMap<String, f64>;

/// One attached controller: the index of its base name in the file and its instance.
pub(super) struct Entry<T: ?Sized> {
    item: usize,
    instance: usize,
    controller: Rc<RefCell<T>>,
}

/// Attached controllers. The copies of a model share them, as the pointers of C++ do.
pub(super) struct Attached<T: ?Sized>(Vec<Entry<T>>);

impl<T: ?Sized> Default for Attached<T> {
    fn default() -> Self {
        Self(Vec::new())
    }
}

impl<T: ?Sized> Clone for Attached<T> {
    fn clone(&self) -> Self {
        let copy = |e: &Entry<T>| Entry {
            controller: Rc::clone(&e.controller),
            ..*e
        };
        Self(self.0.iter().map(copy).collect())
    }
}

impl<T: ?Sized> fmt::Debug for Attached<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let list = self.0.iter().map(|e| (e.item, e.instance));
        f.debug_list().entries(list).finish()
    }
}

impl<T: ?Sized> Attached<T> {
    /// Drop the controllers of a removed instance and renumber those of the later ones.
    fn remove(&mut self, instance: usize) {
        self.0.retain(|e| e.instance != instance);
        for e in &mut self.0 {
            e.instance -= usize::from(e.instance > instance);
        }
    }
}

/// The nodes of a beam with `nodes` nodes that the file selects for output (from one). None for one outside.
pub(super) fn output_ids(beam: &FeaBeam, nodes: usize) -> Option<Vec<usize>> {
    match &beam.output_nodes {
        OutputNodes::None => Some(Vec::new()),
        OutputNodes::All => Some((1..=nodes).collect()),
        OutputNodes::List(list) => list
            .iter()
            .map(|&i| usize::try_from(i).ok().filter(|i| (1..=nodes).contains(i)))
            .collect(),
    }
}

/// Remove the items of `list` at the places of an instance and return them.
fn take<T>(list: &mut Vec<T>, instance: usize, instances: usize) -> Vec<T> {
    let n = list.len() / instances;
    list.drain(instance * n..(instance + 1) * n).collect()
}

/// Remove the elements `gone` of `list` and renumber the indexes that `held` gives.
fn erase<'a, T>(
    list: &mut Vec<T>,
    mut gone: Vec<usize>,
    held: impl Iterator<Item = &'a mut usize>,
) {
    gone.sort_unstable();
    for &i in gone.iter().rev() {
        list.remove(i);
    }
    for i in held {
        *i -= gone.partition_point(|g| *g < *i);
    }
}

impl Model {
    /// `GetNumInstances`: the instances of the model in the system. The legacy count also includes removals and the
    /// calls of `Populate` that failed (ChParserMbsYAML.cpp:1238, :1629).
    pub fn num_instances(&self) -> usize {
        if self.compiled_quirks {
            self.created
        } else {
            self.starts.len()
        }
    }

    /// `HasModelData`.
    pub fn has_model_data(&self) -> bool {
        self.description.has_model
    }

    /// `HasSolverData`.
    pub fn has_solver_data(&self) -> bool {
        self.description.has_solver
    }

    /// The index of the first body of instance `instance` in the system.
    pub fn first_body(&self, instance: usize) -> Option<usize> {
        self.starts.get(instance).copied()
    }

    pub(super) fn check_limits(&self, prefix: &str) -> Result<(), BuildError> {
        let d = &self.description;
        let nodes = |b: &(String, FeaBeam)| usize::try_from(b.1.num_elements).unwrap_or(0) + 1;
        let parts = d.bodies.len()
            + d.joints.len()
            + d.constraints.len()
            + d.tsdas.len()
            + d.rsdas.len()
            + d.body_loads.len()
            + d.load_controllers.len()
            + d.motors.len()
            + d.fea_constraints.len()
            + d.fea_beams.iter().map(nodes).fold(0, usize::saturating_add);
        // Every instance adds the same bodies, and the slots of all of them stay.
        let slots = self.system.bodies().len() / d.bodies.len().max(1);
        let total = slots.saturating_add(1).saturating_mul(parts);
        if prefix.len() > MAX_PREFIX || prefix.contains(['\0', '\n']) {
            return refuse(Part::Input, "model_prefix", "invalid prefix");
        }
        if self.starts.len() >= MAX_INSTANCES || (slots > 0 && total > MAX_PARTS) {
            return refuse(Part::Input, "", "too many instances");
        }
        Ok(())
    }

    /// `Depopulate(sys, instance)`: remove an instance; the later ones move down by one index. Refused, with the model
    /// unchanged, for a missing instance.
    ///
    /// All elements of the instance leave the system, as ChParserMbsYAML.h:149 documents, with its attached controllers.
    /// The legacy C++ class leaves the motors, loads, bushings and meshes in the system (ChParserMbsYAML.cpp:1629), where
    /// they write to the rows of the bodies that take the places of the removed ones. The motors of two instances then
    /// hold the same bodies: the LU fails and every later step only moves the bodies with their velocities, which
    /// [`Model::compiled_quirks`] replays. It refuses the removal of a model that leaves other elements behind, and that
    /// of motors of the last instance, whose rows are outside of the matrix.
    pub fn depopulate(&mut self, instance: usize) -> Result<(), BuildError> {
        let count = self.starts.len();
        if instance >= count {
            return refuse(Part::Input, "", "Incorrect model instance number");
        }
        let d = &self.description;
        let motors = self.motors.iter().any(|m| m.joint.is_some()) && instance + 1 < count;
        let left = self.motors.len()
            + d.body_loads.len()
            + d.load_controllers.len()
            + self.bushings.len()
            + d.fea_beams.len();
        if self.compiled_quirks && left > 0 && !motors {
            return refuse(
                Part::Input,
                "",
                "the compiled parser leaves loads, motors or meshes of the instance in the system",
            );
        }
        // The items of a clone, so that a refusal changes nothing.
        let mut next = self.clone();
        if next.remove_instance(instance, count).is_none() {
            return refuse(Part::Input, "", "the instance was changed in the system");
        }
        next.singular |= self.compiled_quirks && motors;
        *self = next;
        Ok(())
    }

    fn remove_instance(&mut self, instance: usize, count: usize) -> Option<()> {
        let start = self.starts.remove(instance);
        let motors = take(&mut self.motors, instance, count);
        let controllers = take(&mut self.controllers, instance, count);
        let mut loads = take(&mut self.loads, instance, count);
        loads.extend(controllers.iter().map(|c| c.load));
        let bushings = take(&mut self.bushings, instance, count);
        let mesh_links = take(&mut self.mesh_links, instance, count);
        let meshes = take(&mut self.meshes, instance, count);
        let joints = take(&mut self.joints, instance, count);
        take(&mut self.mounts, instance, count);
        let constraints = take(&mut self.constraints, instance, count);
        let tsdas = take(&mut self.tsdas, instance, count);
        let rsdas = take(&mut self.rsdas, instance, count);
        self.curves.retain(|c| rsdas.iter().all(|r| r.1 != c.0));

        let s = &mut self.system;
        let forces = motors.iter().filter_map(|m| m.load).collect();
        let held = self.motors.iter_mut().filter_map(|m| m.load.as_mut());
        erase(&mut s.link_loads, forces, held);
        let functions = std::mem::take(&mut s.load_functions);
        for (id, function) in functions {
            if !loads.contains(&id) {
                let below = loads.iter().filter(|g| **g < id).count();
                s.load_functions.insert(id - below, function);
            }
        }
        let held = self.controllers.iter_mut().map(|c| &mut c.load);
        erase(&mut s.loads, loads, self.loads.iter_mut().chain(held));
        let gone = bushings.iter().map(|b| b.1).collect();
        let held = self.bushings.iter_mut().map(|b| &mut b.1);
        erase(&mut s.bushings, gone, held);

        let ok = mesh_links.iter().all(|&id| s.remove_mesh_link(id))
            && meshes.iter().all(|m| s.remove_mesh(m.1))
            && motors
                .iter()
                .filter_map(|m| m.joint)
                .all(|id| s.remove_joint(id))
            && joints
                .iter()
                .chain(&constraints)
                .all(|j| s.remove_joint(j.1))
            && tsdas.iter().all(|t| s.remove_spring(t.1))
            && rsdas.iter().all(|r| s.remove_torsion(r.1))
            && (start..start + self.description.bodies.len()).all(|id| s.remove_body(id));
        s.force_update();
        self.load_controllers.remove(instance);
        self.motor_controllers.remove(instance);
        if !self.compiled_quirks {
            self.created = self.starts.len();
        }
        self.stepped -= usize::from(instance < self.stepped);
        self.stale.clear();
        ok.then_some(())
    }

    /// The instance that a lookup means. The order of the checks and the messages are those of the compiled functions.
    fn instance(&self, instance: Option<usize>) -> Result<usize, BuildError> {
        let last = self.num_instances().checked_sub(1);
        match instance.or(last) {
            Some(i) if i < self.num_instances() => Ok(i),
            _ => refuse(Part::Input, "", "Incorrect model instance number"),
        }
    }

    /// The legacy C++ class reads outside of its lists for an instance above the number of those left.
    fn present(&self, instance: usize) -> Result<usize, BuildError> {
        match instance < self.starts.len() {
            true => Ok(instance),
            false => refuse(Part::Input, "", "Incorrect model instance number"),
        }
    }

    /// `FindBodyByName(name, instance)`: the index of the body in the system.
    pub fn find_body(&self, name: &str, instance: Option<usize>) -> Result<usize, BuildError> {
        let instance = self.instance(instance)?;
        match self.description.bodies.iter().position(|b| b.0 == name) {
            Some(i) => Ok(self.starts[self.present(instance)?] + i),
            None => refuse(Part::Body, name, "Invalid body name"),
        }
    }

    /// `FindBodiesByName`: the body of that name of each instance; empty for an unknown name.
    pub fn find_bodies(&self, name: &str) -> Vec<usize> {
        let place = self.description.bodies.iter().position(|b| b.0 == name);
        place.map_or_else(Vec::new, |i| self.starts.iter().map(|s| s + i).collect())
    }

    fn motor_place(&self, name: &str) -> Option<usize> {
        self.description.motors.iter().position(|m| m.0 == name)
    }

    /// `FindMotorByName(name, instance)`: the index in [`Model::motors`].
    pub fn find_motor(&self, name: &str, instance: Option<usize>) -> Result<usize, BuildError> {
        let instance = self.instance(instance)?;
        match self.motor_place(name) {
            Some(i) => Ok(self.present(instance)? * self.description.motors.len() + i),
            None => refuse(Part::Motor, name, "Invalid motor name"),
        }
    }

    /// `FindMotorsByName`: the motor of that name of each instance; empty for an unknown name.
    pub fn find_motors(&self, name: &str) -> Vec<usize> {
        let n = self.description.motors.len();
        let all = |i: usize| (0..self.starts.len()).map(|k| k * n + i).collect();
        self.motor_place(name).map_or_else(Vec::new, all)
    }

    fn mesh_place(&self, name: &str) -> Result<usize, BuildError> {
        match self.description.fea_beams.iter().position(|b| b.0 == name) {
            Some(i) => Ok(i),
            None => refuse(Part::FeaBeam, name, "Invalid body name"),
        }
    }

    /// `FindMeshByName(name, instance)`: the index of the mesh in the system.
    pub fn find_mesh(&self, name: &str, instance: Option<usize>) -> Result<usize, BuildError> {
        let instance = self.instance(instance)?;
        let i = self.mesh_place(name)?;
        Ok(self.meshes[self.present(instance)? * self.description.fea_beams.len() + i].1)
    }

    /// `FindMeshesByName`: the mesh of that name of each instance; empty for an unknown name.
    pub fn find_meshes(&self, name: &str) -> Vec<usize> {
        let n = self.description.fea_beams.len();
        self.mesh_place(name).map_or_else(
            |_| Vec::new(),
            |i| self.meshes.iter().skip(i).step_by(n).map(|m| m.1).collect(),
        )
    }

    /// Endpoints, violation and reactions of a named `NODE_NODE` constraint.
    pub fn node_pair(&self, name: &str, instance: Option<usize>) -> Result<NodePair, BuildError> {
        let instance = self.present(self.instance(instance)?)?;
        let constraints = &self.description.fea_constraints;
        let pair = || {
            let at = constraints.iter().position(|c| c.0 == name)?;
            let id = *self.mesh_links.get(instance * constraints.len() + at)?;
            let nodes = self.system.mesh_node_link(id)?;
            let position = |(mesh, node)| {
                let (x, _) = self.system.mesh(mesh)?.node(node)?;
                Some(Vec3::new(x[0], x[1], x[2]))
            };
            let violation = position(nodes[0])? - position(nodes[1])?;
            let force = self.system.mesh_link_reaction(id)?;
            let force = Vec3::new(force[0], force[1], force[2]);
            Some(NodePair {
                nodes,
                violation,
                forces: [force, -force],
            })
        };
        match pair() {
            Some(link) => Ok(link),
            None => refuse(Part::FeaConstraint, name, "unknown NODE_NODE constraint"),
        }
    }

    /// `FindNodeXYZ(mesh, node, instance)`: the mesh in the system and the index of its node, counted from zero. The
    /// legacy C++ function only checks the instance and counts through the nodes of all of them
    /// (ChParserMbsYAML.cpp:1213). Invalid indices are rejected in both current implementations.
    pub fn find_node_xyz(
        &self,
        mesh: &str,
        node: usize,
        instance: Option<usize>,
    ) -> Result<(usize, usize), BuildError> {
        let at = self.instance(instance)?;
        let place = self.mesh_place(mesh)?;
        let nodes = |id: usize| self.system.mesh(id).map_or(0, |m| m.node_count());
        if self.compiled_quirks {
            let mut rest = node;
            for id in self.find_meshes(mesh) {
                if rest < nodes(id) {
                    return Ok((id, rest));
                }
                rest -= nodes(id);
            }
        } else {
            let id = self.meshes[self.present(at)? * self.description.fea_beams.len() + place].1;
            if node < nodes(id) {
                return Ok((id, node));
            }
        }
        refuse(Part::FeaBeam, mesh, "Invalid node index")
    }

    /// `FindNodeXYZrot(mesh, node, instance)`. Only the EULER beams have such nodes, and the parser refuses their sections
    /// (`NOT YET IMPLEMENTED`), so no loaded model has one: every index is refused.
    pub fn find_node_xyzrot(
        &self,
        mesh: &str,
        _node: usize,
        instance: Option<usize>,
    ) -> Result<(usize, usize), BuildError> {
        self.instance(instance)?;
        self.mesh_place(mesh)?;
        refuse(Part::FeaBeam, mesh, "Invalid node index")
    }

    /// `CreateFEAVisualizationAssets`: the shapes of a mesh, one for the data and one for the glyphs of the file. The
    /// legacy C++ function runs at each `Populate` over the meshes of all instances (ChParserMbsYAML.cpp:2731), so the mesh
    /// of an instance has the shapes once more for each later one.
    pub fn mesh_shapes(
        &self,
        name: &str,
        instance: Option<usize>,
    ) -> Result<Vec<FeaShape>, BuildError> {
        let at = self.instance(instance)?;
        let place = self.mesh_place(name)?;
        let at = self.present(at)?;
        let v = &self.description.fea_beams[place].1.visualization;
        let [r, g, b] = v.glyph_color;
        let base = FeaShape {
            data: DataType::None,
            ..FeaShape::default()
        };
        let mut shapes = Vec::new();
        if v.data_type != 0 {
            shapes.push(FeaShape {
                data: DataType::ALL[v.data_type],
                colormap: Colormap::ALL[v.colormap],
                range: v.data_range,
                smooth_faces: v.smooth_faces,
                wireframe: v.wireframe,
                ..base.clone()
            });
        }
        if v.glyph_type != 0 {
            shapes.push(FeaShape {
                glyph: FeaGlyph::ALL[v.glyph_type],
                symbols_thickness: v.glyph_size,
                symbols_color: Color::new(r, g, b),
                ..base
            });
        }
        let times = match self.compiled_quirks {
            true => self.starts.len() - at,
            false => 1,
        };
        let count = shapes.len() * times;
        Ok(shapes.into_iter().cycle().take(count).collect())
    }

    fn loaded(&self) -> Result<(), BuildError> {
        match self.has_model_data() {
            true => Ok(()),
            false => refuse(Part::Input, "", "No MBS model loaded"),
        }
    }

    fn load_place(&self, name: &str) -> Result<usize, BuildError> {
        let controllers = &self.description.load_controllers;
        match controllers.iter().position(|c| c.0 == name) {
            Some(i) => Ok(i),
            None => refuse(Part::LoadController, name, "Invalid controller name"),
        }
    }

    fn controlled_place(&self, name: &str) -> Result<usize, BuildError> {
        let Some(i) = self.motor_place(name) else {
            return refuse(Part::Motor, name, "Invalid motor name");
        };
        match self.description.motors[i].1.function == FunctionSpec::Controller {
            true => Ok(i),
            false => refuse(Part::Motor, name, "Invalid motor"),
        }
    }

    /// `AttachLoadController(controller, name, instance)`: initialize the controller and let it set the load controller
    /// `name` of the instance at each step. A second controller for the same load is refused. The legacy C++ class keeps
    /// one controller for a name and ignores a later one, also for another instance (ChParserMbsYAML.cpp:1689), against
    /// "can be attached for any given instance" (ChParserMbsYAML.h:59).
    pub fn attach_load_controller(
        &mut self,
        controller: Rc<RefCell<dyn LoadController>>,
        name: &str,
        instance: usize,
    ) -> Result<(), BuildError> {
        self.loaded()?;
        let item = self.load_place(name)?;
        let instance = self.present(self.instance(Some(instance))?)?;
        let list = &self.load_controllers.0;
        let known =
            |e: &&Entry<_>| e.item == item && (self.compiled_quirks || e.instance == instance);
        let ignored = list.iter().find(known).is_some();
        if ignored && !self.compiled_quirks {
            return refuse(Part::LoadController, name, "a controller is attached");
        }
        controller.borrow_mut().initialize(self, instance);
        if !ignored {
            self.load_controllers.0.push(Entry {
                item,
                instance,
                controller,
            });
        }
        Ok(())
    }

    /// `AttachMotorController(controller, name, instance)`; see [`Model::attach_load_controller`]. The legacy
    /// `Populate` gives the motors of all instances one function object (ChParserMbsYAML.cpp:1422 and :1446), so a
    /// controller drives all of them.
    pub fn attach_motor_controller(
        &mut self,
        controller: Rc<RefCell<dyn MotorController>>,
        name: &str,
        instance: usize,
    ) -> Result<(), BuildError> {
        self.loaded()?;
        let item = self.controlled_place(name)?;
        let instance = self.present(self.instance(Some(instance))?)?;
        let list = &self.motor_controllers.0;
        let known =
            |e: &&Entry<_>| e.item == item && (self.compiled_quirks || e.instance == instance);
        let ignored = list.iter().find(known).is_some();
        if ignored && !self.compiled_quirks {
            return refuse(Part::Motor, name, "a controller is attached");
        }
        controller.borrow_mut().initialize(self, instance);
        if !ignored {
            self.motor_controllers.0.push(Entry {
                item,
                instance,
                controller,
            });
        }
        Ok(())
    }

    /// The controller part of `DoStepDynamics`. None if a controller gives a value that is not finite.
    pub(super) fn with_controllers(
        &mut self,
        time: f64,
        solve: fn(&mut Self) -> Option<()>,
    ) -> Option<()> {
        let mut advanced = [0; 2];
        let implicit = self.system().implicit_stepper().is_some();
        let loads = (implicit && !self.load_controllers.0.is_empty())
            .then(|| self.controllers.iter().map(|c| c.value).collect::<Vec<_>>());
        // One motor controller can write to all instances in compiled mode.
        let histories = (implicit && !self.motor_controllers.0.is_empty())
            .then(|| self.motors.iter().map(|m| m.history).collect::<Vec<_>>());
        let result = self
            .run_controllers(time, &mut advanced)
            .and_then(|()| solve(self));
        if result.is_none() {
            if let Some(saved) = histories {
                for (motor, history) in self.motors.iter_mut().zip(saved) {
                    motor.history = history;
                }
                for entry in self.motor_controllers.0[..advanced[1]].iter().rev() {
                    entry.controller.borrow_mut().rollback();
                }
            }
            if let Some(saved) = loads {
                for (controller, value) in self.controllers.iter_mut().zip(saved) {
                    controller.value = value;
                }
                for entry in self.load_controllers.0[..advanced[0]].iter().rev() {
                    entry.controller.borrow_mut().rollback();
                }
            }
        }
        result
    }

    fn run_controllers(&mut self, time: f64, advanced: &mut [usize; 2]) -> Option<()> {
        let step = self.timestep();
        let n = self.description.load_controllers.len();
        for e in &self.load_controllers.0 {
            let mut controller = e.controller.borrow_mut();
            controller.synchronize(time);
            controller.advance(step);
            advanced[0] += 1;
            let load = controller.load();
            load.is_finite().then_some(())?;
            self.controllers[e.instance * n + e.item].value = load;
        }
        let n = self.description.motors.len();
        for e in &self.motor_controllers.0 {
            let mut controller = e.controller.borrow_mut();
            controller.synchronize(time);
            controller.advance(step);
            advanced[1] += 1;
            let actuation = controller.actuation();
            let (first, count) = match self.compiled_quirks {
                true => (e.item, usize::MAX),
                false => (e.instance * n + e.item, 1),
            };
            for motor in self.motors.iter_mut().skip(first).step_by(n).take(count) {
                motor.history.set(actuation, time).then_some(())?;
            }
        }
        Some(())
    }

    /// `ApplyLoadControllerLoads`: set the load of each named load controller in all instances. Refused as a whole, with
    /// the model unchanged, for an unknown name or a value that is not finite.
    pub fn apply_loads(&mut self, loads: &LoadControllerLoads) -> Result<(), BuildError> {
        let mut items = Vec::new();
        for (name, &load) in loads {
            let item = self.load_place(name)?;
            if !load.is_finite() {
                return refuse(Part::LoadController, name, "the load is not finite");
            }
            items.push((item, load));
        }
        let n = self.description.load_controllers.len();
        for (item, load) in items {
            for c in self.controllers.iter_mut().skip(item).step_by(n) {
                c.value = load;
            }
        }
        Ok(())
    }

    /// `ApplyMotorControllerActuations`: set the actuation of each named motor in all instances for the present time.
    /// Refused as a whole, with the model unchanged, for an unknown name, a motor without a controller or a value that is
    /// not finite. The legacy C++ parser swaps the arguments of `SetSetpoint(setpoint, x)`: the motor takes the time as
    /// its setpoint (ChParserMbsYAML.cpp:1784; ChFunctionSetpoint.h).
    pub fn apply_actuations(
        &mut self,
        actuations: &MotorControllerActuations,
    ) -> Result<(), BuildError> {
        let time = self.system.time();
        let n = self.description.motors.len();
        let mut set = Vec::new();
        for (name, &value) in actuations {
            let item = self.controlled_place(name)?;
            let (value, x) = match self.compiled_quirks {
                true => (time, value),
                false => (value, time),
            };
            for (i, m) in self.motors.iter().enumerate().skip(item).step_by(n) {
                let mut history = m.history;
                if !history.set(value, x) {
                    return refuse(Part::Motor, name, "the actuation is not finite");
                }
                set.push((i, history));
            }
        }
        for (i, history) in set {
            self.motors[i].history = history;
        }
        Ok(())
    }

    /// `GetOutputComponents`: what the output holds of all instances, in file order within each list. Bodies, meshes
    /// and their nodes have the identifiers of their objects or files; the others count from one. The force of a spring or
    /// a bushing is that of the present state; the compiled objects hold zero before the first step of their instance.
    pub fn output_components(&self) -> Option<Components> {
        self.output_with_multipliers(None, false)
    }

    // The TDPF parser builds the same joint list in the same order as this model.
    pub(super) fn output_with_multipliers(
        &self,
        mut multipliers: Option<&[f64]>,
        cable_links: bool,
    ) -> Option<Components> {
        let system = &self.system;
        let id = |i: usize| i32::try_from(i + 1).ok();
        let d = &self.description;
        let mut out = Components::default();
        // Whether element `k` of a list with `len` elements has the force of its state.
        let evaluated = |k: usize, len: usize| {
            !self.compiled_quirks || k < len / self.starts.len().max(1) * self.stepped
        };
        for &start in &self.starts {
            for i in start..start + d.bodies.len() {
                let stale = self.stale.get(i).copied();
                out.bodies.push(body_state(system.body(i)?, stale));
            }
        }
        for (k, ((_, joint), mount)) in self.joints.iter().zip(&self.mounts).enumerate() {
            let ends = system.joints.get(*joint)?.bodies();
            let bodies = [system.body(ends[0])?, system.body(ends[1])?];
            // Reconstruct ChLinkLockPrismatic at the scatter pose. For projected
            // Euler the stored loads already include the subsequent projection.
            let mate;
            let (loads, rows) = if let Some(all) = multipliers {
                let (rows, rest) = all.split_at_checked(mount.constraint_violation().len())?;
                multipliers = Some(rest);
                (None, Some(rows))
            } else if (cable_links
                && matches!(
                    system.joints[*joint],
                    crate::joints::Joint::MotionImposed(_)
                ))
                || (!cable_links
                    && mount.kind() == JointType::Prismatic
                    && system.timestepper_type()
                        != crate::timestepper::Type::EulerImplicitProjected)
            {
                // The cable solve uses mate rows for the sliding guides.
                // Scatter them at the output pose so the torque on marker 2
                // includes the current moment arm between the two markers.
                mate = system.link_reaction(*joint);
                (None, mate.as_ref().map(|r| r.multipliers.as_slice()))
            } else {
                (reactions(system, *joint), None)
            };
            out.joints
                .push(joint_state(id(k)?, mount.clone(), bodies, loads, rows)?);
        }
        if multipliers.is_some_and(|rest| !rest.is_empty()) {
            return None;
        }
        for (k, (name, bushing)) in self.bushings.iter().enumerate() {
            let w = match evaluated(k, self.bushings.len()) {
                true => system.bushing(*bushing)?.response(system.bodies())?.wrench,
                false => [0.; 6],
            };
            out.bushings.push(BushingState {
                id: id(k)?,
                name: name.clone(),
                force: Vec3::new(w[0], w[1], w[2]),
                torque: Vec3::new(w[3], w[4], w[5]),
            });
        }
        for (k, (name, spring)) in self.tsdas.iter().enumerate() {
            let state = system.spring_state(*spring)?;
            let ends = system.spring(*spring)?;
            let at = |body: usize, local: Vec3| Some(system.body(body)?.point_to_world(local));
            let point1 = at(ends.a, ends.local_a)?;
            let point2 = at(ends.b, ends.local_b)?;
            out.tsdas.push(TsdaState {
                id: id(k)?,
                name: name.clone(),
                point1,
                point2,
                length: state.length,
                velocity: state.velocity,
                force: match evaluated(k, self.tsdas.len()) {
                    true => state.force,
                    false => 0.,
                },
            });
        }
        for (k, (name, torsion)) in self.rsdas.iter().enumerate() {
            let [torque, angle, velocity] = system.torsion(*torsion)?.state(system.bodies())?;
            out.rsdas.push(RsdaState {
                id: id(k)?,
                name: name.clone(),
                angle,
                velocity,
                torque: match evaluated(k, self.rsdas.len()) {
                    true => torque,
                    false => 0.,
                },
            });
        }
        for (k, m) in self.motors.iter().enumerate() {
            let state = MotorState {
                id: id(k)?,
                name: m.name.clone(),
                pos: self.motor_position(m),
                vel: self.motor_speed(m),
                load: self.motor_reaction(m),
            };
            match m.linear {
                true => out.lin_motors.push(state),
                false => out.rot_motors.push(state),
            }
        }
        let beams = d.fea_beams.iter().cycle();
        for ((name, mesh), (_, beam)) in self.meshes.iter().zip(beams) {
            let mesh_id = Some(system.mesh_info(*mesh)?.identifier());
            let mesh = system.mesh(*mesh)?;
            let ids = output_ids(beam, mesh.node_count())?;
            if ids.is_empty() {
                continue;
            }
            let node = |id: usize| {
                let (x, v) = mesh.node(id - 1)?;
                Some(NodeState {
                    id: u32::try_from(id).ok()?,
                    pos: Vec3::new(x[0], x[1], x[2]),
                    lin_vel: Vec3::new(v[0], v[1], v[2]),
                    rot: None,
                    slope: Some(Vec3::new(x[3], x[4], x[5])),
                })
            };
            out.mesh_nodes.push(MeshNodes {
                mesh_id,
                mesh: name.clone(),
                nodes: ids.into_iter().map(node).collect::<Option<_>>()?,
            });
        }
        Some(out)
    }

    /// `WriteOutput(frame, time)`: write the present state to the output database of [`Model::parser`]. False without
    /// output, for which the compiled function uses a null pointer (ChParserMbsYAML.cpp:1847).
    pub fn write_output(&mut self, frame: i32, time: f64) -> Result<bool, BuildError> {
        let Some(components) = self.output_components() else {
            return refuse(Part::Input, "output", "the state is not finite");
        };
        self.parser
            .write_output(frame, time, &[&components], &[])
            .or_else(|e| refuse(Part::Input, "output", format!("{e:?}")))
    }

    /// The part that ChParserMbsYAML inherits from ChParserYAML: settings, output directory and frames.
    pub fn parser(&self) -> &ParserYaml {
        &self.parser
    }
    pub fn parser_mut(&mut self) -> &mut ParserYaml {
        &mut self.parser
    }
}

/// The loads of a joint on body 1 and body 2 at its anchors, None before the first step.
fn reactions(system: &System, joint: usize) -> Option<[crate::joints::AnchorReaction; 2]> {
    system
        .link_reaction(joint)
        .map(|r| r.loads)
        .or_else(|| system.prismatic_reactions(joint))
        .or_else(|| system.universal_reactions(joint))
}

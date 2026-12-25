//! Part properties, meshes, contacts and soil of the Curiosity and Viper rovers.
//!
//! [`RoverModel`] holds what the two C++ classes share: the names, the
//! visualization and collision switches of `CuriosityPart` and `ViperPart`,
//! the wheel contact material, the fixed chassis, a plane drive and a drive on a
//! Soil Contact Model grid. In C++ the switches of a part act when `Initialize`
//! constructs the body. Here they act at once, so that a call after the
//! construction gives the rover that C++ builds from the same call before
//! `Initialize`. Only the wheels collide at first. In a system with smooth
//! contacts (`ChSystemSMC`) the shapes have no envelope and the elastic constants of
//! `DefaultContactMaterial`, as the C++ constructors choose them. Units are meters, kilograms,
//! seconds and radians.

use super::{
    contact::{self, ContactPair},
    rover_step::RoverSystem,
    shapes::{PartShape, ShapeForm},
};
use crate::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    mbd_matrix::Matrix33,
    physics::{Body, HertzMaterial, Material, Smc},
    scm::{Grid, Mesh},
    surface::ConnectedAsset,
};
use std::f64::consts::PI;

/// `ChCollisionModel::GetDefaultSuggestedMargin` in a system with smooth contacts.
const SMOOTH_MARGIN: f64 = 0.01;
/// Longest part name in bytes.
pub const MAX_NAME: usize = 256;
/// Largest number of triangles of the collision meshes of one rover, each wheel counted. The
/// real meshes of a Curiosity have 90 thousand; a step takes about 70 bytes for each.
pub const MAX_TRIANGLES: usize = 1 << 18;

/// Young's modulus in Pa and Poisson's ratio of `DefaultContactMaterial` for
/// smooth contacts, in single precision.
pub const ELASTICITY: HertzMaterial = HertzMaterial {
    young: 2e7,
    poisson: 0.3_f32 as f64,
};

/// Ray test between the soil nodes and the collision meshes of the wheels.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SoilRays {
    /// The Bullet collision system: moved faces, cylinders around the edges and spheres
    /// at the vertices.
    #[default]
    Bullet,
    /// `SCMTerrain::EnableRaycastGpuReference(true)`: the faces, with the hit moved by the
    /// swept-sphere radius along their normal.
    Reference,
}

/// Wheel of `CuriosityWheelType` and `ViperWheelType`. It selects the mesh files.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum WheelType {
    /// `RealWheel`, the actual geometry of the wheel.
    #[default]
    RealWheel,
    /// `SimpleWheel`, a simplified geometry.
    SimpleWheel,
    /// `CylWheel`, a cylindrical geometry.
    CylWheel,
}

impl WheelType {
    fn mesh(self) -> &'static str {
        match self {
            WheelType::RealWheel => "wheel",
            WheelType::SimpleWheel => "simplewheel",
            WheelType::CylWheel => "cylwheel",
        }
    }
}

/// Function of a part, for the visualization switches of the rover.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Role {
    Chassis,
    Wheel,
    Suspension,
}

#[derive(Clone, Debug)]
struct Item {
    name: String,
    // Mesh name without the folder, the prefix of the rover and the extension.
    file: &'static str,
    role: Role,
    // `m_mesh_xform`: the mesh is turned by pi about Z.
    turned: bool,
    visualize: bool,
    mesh: Option<CollisionMesh>,
}

/// The parts of a rover with the properties that no step changes.
#[derive(Clone, Debug)]
pub(crate) struct RoverParts {
    folder: &'static str,
    items: Vec<Item>,
    wheel_type: WheelType,
    wheel_material: Material,
    floor: bool,
}

impl RoverParts {
    /// Parts of the rover with its meshes in `robot/FOLDER`.
    pub fn new(folder: &'static str) -> RoverParts {
        RoverParts {
            folder,
            items: Vec::new(),
            wheel_type: WheelType::default(),
            wheel_material: contact::default_material(),
            floor: false,
        }
    }

    /// Adds the next part in body order.
    pub fn push(&mut self, name: &str, file: &'static str, role: Role, turned: bool) {
        self.items.push(Item {
            name: name.into(),
            file,
            role,
            turned,
            visualize: true,
            mesh: None,
        });
    }

    // Whether the parts `indices` can take `mesh` within [`MAX_TRIANGLES`].
    fn takes(&self, indices: &[usize], mesh: &CollisionMesh) -> bool {
        let others = self.items.iter().enumerate();
        let kept: usize = others
            .filter(|(index, _)| !indices.contains(index))
            .filter_map(|(_, item)| Some(item.mesh.as_ref()?.faces().len()))
            .sum();
        kept + indices.len() * mesh.faces().len() <= MAX_TRIANGLES
    }

    fn item(&self, index: usize) -> Option<&Item> {
        self.items.get(index)
    }

    // Path of the mesh of a part below the folder `kind` (obj or col).
    fn path(&self, item: &Item, kind: &str) -> String {
        let folder = self.folder;
        match item.role {
            Role::Wheel => {
                let wheel = self.wheel_type.mesh();
                format!("robot/{folder}/{kind}/{folder}_{wheel}.obj")
            }
            _ => format!("robot/{folder}/{kind}/{}.obj", item.file),
        }
    }
}

// Shape settings under a ChSystemSMC: no envelope, the default margin of
// `ChCollisionModel` (10 mm) on a box, and the elasticity.
fn smooth_shape(body: &mut Body) {
    body.collision_envelope = 0.;
    body.hertz_material = ELASTICITY;
    if body.cuboid.is_some() {
        body.mesh_box_margin = SMOOTH_MARGIN;
    }
}

// Rotation of a turned mesh.
fn turn(turned: bool) -> Quat {
    if turned {
        Quat::from_axis_angle(Vec3::Z, PI)
    } else {
        Quat::IDENTITY
    }
}

// Collision mesh of `Construct`: the turned mesh, then `RepairDuplicateVertices(1e-9)`.
fn part_mesh(text: &str, turned: bool) -> Option<CollisionMesh> {
    let mesh = ConnectedAsset::from_obj(text, false, false).ok()?.mesh;
    let mesh = if turned {
        mesh.transformed(Vec3::ZERO, Matrix33::from_quaternion(turn(true))?)?
    } else {
        mesh
    };
    contact::collision_surface(&mesh.welded(1e-9)?.mesh)
}

/// Operations that the Curiosity and Viper rovers share. A part index counts in
/// C++ body order from the chassis.
pub trait RoverModel {
    #[doc(hidden)]
    fn state(&self) -> &RoverSystem;
    #[doc(hidden)]
    fn state_mut(&mut self) -> &mut RoverSystem;

    /// Name of part `index` (`GetName`). The body is `NAME_body` in C++.
    fn name(&self, index: usize) -> Option<&str> {
        self.state()
            .shapes
            .item(index)
            .map(|item| item.name.as_str())
    }

    /// `SetName` of part `index`. False, with nothing changed, for an index that
    /// is not a part or a name longer than [`MAX_NAME`].
    fn set_name(&mut self, index: usize, name: &str) -> bool {
        match self.state_mut().shapes.items.get_mut(index) {
            Some(item) if name.len() <= MAX_NAME => {
                item.name = name.into();
                true
            }
            _ => false,
        }
    }

    /// `SetVisualize` of part `index`, on at first. False for an index that is not a part.
    fn set_visualize(&mut self, index: usize, state: bool) -> bool {
        let item = self.state_mut().shapes.items.get_mut(index);
        item.map(|item| item.visualize = state).is_some()
    }

    /// `SetChassisVisualization`.
    fn set_chassis_visualization(&mut self, state: bool) {
        self.state_mut().visualize(Role::Chassis, state);
    }

    /// `SetWheelVisualization`.
    fn set_wheel_visualization(&mut self, state: bool) {
        self.state_mut().visualize(Role::Wheel, state);
    }

    /// `SetSuspensionVisualization`: every part but the chassis and the wheels.
    fn set_suspension_visualization(&mut self, state: bool) {
        self.state_mut().visualize(Role::Suspension, state);
    }

    /// Wheel type of the constructor. It selects the files that
    /// [`Self::visual_shapes`] and [`Self::collision_shapes`] name; the mesh of
    /// that file goes to the constructor of a Viper and to [`Self::set_wheel_mesh`].
    fn wheel_type(&self) -> WheelType {
        self.state().shapes.wheel_type
    }

    /// Sets the wheel type, see [`Self::wheel_type`].
    fn set_wheel_type(&mut self, wheel: WheelType) {
        self.state_mut().shapes.wheel_type = wheel;
    }

    /// Collision mesh of all wheels from the OBJ text of the wheel type. False,
    /// with nothing changed, for text that is not a usable mesh or above [`MAX_TRIANGLES`].
    fn set_wheel_mesh(&mut self, text: &str) -> bool {
        let meshes = [part_mesh(text, false), part_mesh(text, true)];
        let [Some(straight), Some(turned)] = meshes else {
            return false;
        };
        let rover = self.state_mut();
        let wheels = rover.wheels();
        if !rover.shapes.takes(&wheels, &straight) {
            return false;
        }
        for index in wheels {
            let item = &mut rover.shapes.items[index];
            item.mesh = Some(if item.turned { &turned } else { &straight }.clone());
            rover.collide(index, true);
        }
        true
    }

    /// Collision mesh of part `index` from its OBJ text, for
    /// [`Self::enable_collision`]. False, with nothing changed, for an index that
    /// is not a part, text that is not a usable mesh or a rover above [`MAX_TRIANGLES`].
    fn set_part_mesh(&mut self, index: usize, text: &str) -> bool {
        let rover = self.state_mut();
        let Some(turned) = rover.shapes.item(index).map(|item| item.turned) else {
            return false;
        };
        let Some(mesh) = part_mesh(text, turned) else {
            return false;
        };
        if !rover.shapes.takes(&[index], &mesh) {
            return false;
        }
        rover.shapes.items[index].mesh = Some(mesh);
        if rover.body(index).is_some_and(|body| body.mesh.is_some()) {
            rover.collide(index, true);
        }
        true
    }

    /// `EnableCollision` of part `index`; only the wheels collide at first. False,
    /// with nothing changed, for an index that is not a part or for a part without a
    /// mesh, see [`Self::set_part_mesh`].
    fn enable_collision(&mut self, index: usize, state: bool) -> bool {
        self.state_mut().collide(index, state)
    }

    /// Whether part `index` has its collision shape.
    fn collides(&self, index: usize) -> bool {
        self.state()
            .body(index)
            .is_some_and(|b| b.mesh.is_some() && b.collide)
    }

    /// `SetWheelContactMaterial` with friction and restitution. False, with nothing changed, for an invalid material.
    fn set_wheel_contact_material(&mut self, material: Material) -> bool {
        if !material.valid() {
            return false;
        }
        let rover = self.state_mut();
        rover.shapes.wheel_material = material;
        for index in rover.wheels() {
            if let Some(body) = rover.body_mut(index) {
                body.material = material;
            }
        }
        true
    }

    /// Fixes the chassis to the ground or releases it (`SetChassisFixed` of a
    /// Viper, `FixChassis` of a Curiosity).
    fn fix_chassis(&mut self, fixed: bool) {
        if let Some(body) = self.state_mut().body_mut(0) {
            body.fixed = fixed;
        }
    }

    /// The visual shapes of `Construct`: the mesh of each visible part, turned
    /// where the C++ turns it, without a color, and the box of each steering rod of a Viper.
    fn visual_shapes(&self) -> Vec<PartShape> {
        let rover = self.state();
        let parts = &rover.shapes;
        let mut shapes: Vec<_> = parts
            .items
            .iter()
            .enumerate()
            .filter(|(_, item)| item.visualize)
            .map(|(index, item)| {
                let form = ShapeForm::Mesh {
                    file: parts.path(item, "obj"),
                    sweep_radius: 0.,
                };
                PartShape::new(index, form, Frame::new(Vec3::ZERO, turn(item.turned)))
            })
            .collect();
        let rod = ShapeForm::Cuboid(Vec3::new(0.1, 0.1, 0.1));
        shapes.extend(
            rover
                .rods()
                .map(|index| PartShape::new(index, rod.clone(), Frame::IDENTITY)),
        );
        shapes
    }

    /// The collision shapes of `Construct`: the mesh of each part that collides.
    fn collision_shapes(&self) -> Vec<PartShape> {
        let parts = &self.state().shapes;
        parts
            .items
            .iter()
            .enumerate()
            .filter(|&(index, _)| self.collides(index))
            .map(|(index, item)| {
                let form = ShapeForm::Mesh {
                    file: parts.path(item, "col"),
                    sweep_radius: contact::SWEEP_RADIUS,
                };
                PartShape::new(index, form, Frame::new(Vec3::ZERO, turn(item.turned)))
            })
            .collect()
    }

    /// Replaces the contact model by the smooth contacts of a default `ChSystemSMC`, as
    /// a rover that is built in such a system has. The shapes lose their envelope and take
    /// [`ELASTICITY`]. False, with nothing changed, when the system does not take it.
    fn use_smooth_contacts(&mut self) -> bool {
        let rover = self.state_mut();
        if !rover.system.set_smc(Some(Smc::default())) {
            return false;
        }
        for index in 0..rover.system.bodies().len() {
            if let Some(body) = rover.system.body_mut(index) {
                smooth_shape(body);
            }
        }
        true
    }

    /// Adds a fixed floor, a box of 20 m x 20 m x 1 m under the chassis, whose top
    /// is at the world height `height`. The body follows those of the system. With
    /// non-smooth contacts the solver becomes `ChSolverBB` on the joint and contact rows,
    /// which takes the best iterate of a fixed number of iterations, see [`Self::set_solver_iterations`].
    /// False, with nothing added, for a second floor, a height that is not finite or an invalid material.
    fn add_floor(&mut self, height: f64, material: Material) -> bool {
        let rover = self.state_mut();
        if rover.shapes.floor {
            return false;
        }
        let Some(under) = rover.body(0).map(|body| body.position) else {
            return false;
        };
        let Some(mut floor) = contact::robot_floor(Vec3::Z, under, height, material) else {
            return false;
        };
        rover.adapt(&mut floor);
        rover.system.add_body(floor);
        rover.shapes.floor = true;
        if rover.system.smc().is_none() {
            rover.system.joint_solver = Solver::ChronoBb;
        }
        true
    }

    /// Iterations of `ChSolverBB` with non-smooth contacts, 1 to 4096. False, with nothing
    /// changed, for another number.
    fn set_solver_iterations(&mut self, iterations: usize) -> bool {
        let system = &mut self.state_mut().system;
        let mut settings = system.bb_contact_settings();
        settings.max_iterations = iterations;
        system.set_bb_contact_settings(settings)
    }

    /// Contacts at the current state, grouped by body pair. `None` when the detection fails.
    fn contacts(&mut self) -> Option<Vec<ContactPair>> {
        self.state_mut().system.contacts().ok().map(contact::pairs)
    }

    /// Places the wheels on a Soil Contact Model grid, as an `SCMTerrain` in the
    /// system of the rover. The soil loads act from the next step on, and
    /// [`Self::soil`] reads the grid. The other parts do not meet the soil. The active domains of the grid name the wheels by
    /// their part index. `rays` selects the ray test of the collision meshes, which
    /// have the envelope of the system: 10 mm, and none after
    /// [`Self::use_smooth_contacts`]. The grid takes the meshes as they are now. False, with nothing changed, when a
    /// wheel has no mesh or the grid does not take the meshes.
    fn set_soil(&mut self, mut grid: Grid, rays: SoilRays) -> bool {
        let rover = self.state_mut();
        for index in rover.wheels() {
            let Some(body) = rover.body(index) else {
                return false;
            };
            let Some(mesh) = &body.mesh else {
                return false;
            };
            let to_com = body.frame().inverse() * body.collision_frame();
            let vertices: Vec<_> = mesh
                .vertices()
                .iter()
                .map(|&p| to_com.transform_point(p))
                .collect();
            let (faces, sweep) = (mesh.faces().to_vec(), body.mesh_sweep_radius);
            let envelope = body.collision_envelope;
            let swept = match rays {
                SoilRays::Bullet => Mesh::rounded(vertices, faces, sweep, envelope),
                SoilRays::Reference => Mesh::new(vertices, faces, sweep + envelope),
            };
            let id = rover.first + index;
            if swept
                .and_then(|m| grid.add_body(id, Some(m), None))
                .is_none()
            {
                return false;
            }
        }
        rover.system.set_scm(Some(grid))
    }

    /// The soil grid of [`Self::set_soil`] after the last step.
    fn soil(&self) -> Option<&Grid> {
        self.state().system.scm()
    }

    /// `SCMTerrain::GetContactForceBody`: force in N and torque in N m about the center of
    /// mass that the soil gave part `index` in the last step, in world axes. `None` without
    /// a soil or for an index that is not a part.
    fn soil_load(&self, index: usize) -> Option<(Vec3, Vec3)> {
        let rover = self.state();
        rover.shapes.items.get(index)?;
        let load = rover.system.scm_load(rover.first + index)?;
        Some((load.force, load.torque))
    }

    /// Applies `force` in N at the world point `point` and `torque` in N m in world
    /// axes on part `index` for the next step, as `ChLoadBodyForce` and
    /// `ChLoadBodyTorque` with absolute vectors do. False, with nothing changed, for
    /// an index that is not a part or a value that is not finite.
    fn apply_load(&mut self, index: usize, force: Vec3, point: Vec3, torque: Vec3) -> bool {
        let rover = self.state_mut();
        if index >= rover.shapes.items.len() {
            return false;
        }
        let Some(body) = rover.body_mut(index) else {
            return false;
        };
        let moment = (point - body.position).cross(force) + torque;
        if !force.is_finite() || !moment.is_finite() {
            return false;
        }
        body.apply_force(force);
        body.apply_torque(moment);
        true
    }
}

impl RoverSystem {
    pub(crate) fn body(&self, index: usize) -> Option<&Body> {
        self.system.body(self.first + index)
    }

    fn body_mut(&mut self, index: usize) -> Option<&mut Body> {
        self.system.body_mut(self.first + index)
    }

    // Shape settings of the contact method: smooth contacts have no envelope and need the elasticity.
    fn adapt(&self, body: &mut Body) {
        if self.system.smc().is_some() {
            smooth_shape(body);
        }
    }

    fn wheels(&self) -> Vec<usize> {
        let items = self.shapes.items.iter().enumerate();
        items
            .filter(|(_, item)| item.role == Role::Wheel)
            .map(|(index, _)| index)
            .collect()
    }

    fn visualize(&mut self, role: Role, state: bool) {
        for item in &mut self.shapes.items {
            if item.role == role {
                item.visualize = state;
            }
        }
    }

    fn collide(&mut self, index: usize, state: bool) -> bool {
        let Some(item) = self.shapes.item(index) else {
            return false;
        };
        let mesh = item.mesh.clone();
        if state && mesh.is_none() {
            return false;
        }
        let material = match item.role {
            Role::Wheel => self.shapes.wheel_material,
            _ => contact::default_material(),
        };
        let Some(mut body) = self.body(index).cloned() else {
            return false;
        };
        match mesh.filter(|_| state) {
            Some(mesh) => {
                contact::attach_mesh(&mut body, &mesh, 0, &[], material);
                self.adapt(&mut body);
            }
            None => {
                body.mesh = None;
                body.collide = false;
            }
        }
        self.body_mut(index).map(|slot| *slot = body).is_some()
    }
}

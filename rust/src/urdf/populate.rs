//! `ChParserURDF::PopulateSystem`: the bodies, joints and motors of a URDF model in a [System].
//!
//! The root link becomes a free body, or a fixed one of mass 1 kg when it has no inertial element. Every other link with
//! inertia becomes a body, and the joint to its parent a joint of the system at the frame of the link. A link without
//! inertia must be welded to its parent; its shapes and its child joints go to the nearest link with a body.
//!
//! The parser reads no file: [Parser::add_mesh] gives the contents of the mesh files. A new body does not collide, like
//! a new ChBody; [crate::physics::Body::collide] enables it. The stepping body holds one shape centred on the link, so
//! only a sole sphere, box, cylinder or triangle mesh at the link frame reaches the contacts of [System]; the
//! [PopulatedBody::collision] model holds every shape.
//!
//! The defaults follow the documentation of ChParserURDF.h and of the URDF elements. [Parser::set_compiled_quirks]
//! selects what the class builds instead (ChParserURDF.cpp):
//! * :490 the collision geometry of a body is that of the last link merged into it;
//! * :462 a triangle mesh or convex hull is placed twice by its frame, because the constructor of TrimeshShape moves the
//!   vertices of the shared mesh; :451 the scale of a collision mesh is ignored, and an ASCII STL file is not read;
//! * :275 the bounding boxes are placed by the centre of mass although the shapes are placed by the link frame, and a
//!   visual mesh counts without its scale;
//! * :575 parent and child are found by name in the whole system, so a second robot with the same names is joined to
//!   the bodies of the first, which also take the shapes of its links without inertia (:520), see [Population::merged];
//! * :634 a linear motor moves along the third axis of the joint frame, not along the joint axis;
//! * :645 the limits of a revolute joint act on the turn of the parent in the child, with the wrong sign;
//! * :658 a passive prismatic joint gets its limits on the locked rotation, so its travel is free;
//! * :676 a planar joint leaves all three rotations free.
//!
//! One difference has no quirk: GetChLink, GetChMotor and SetMotorFunction (:732, :746, :765) find a joint by its name in
//! the whole system, so the parser of a second robot with the same names gets the joints of the first. [Parser::link],
//! [Parser::motor] and [Parser::set_motor_function] use the joints that the parser has made.
use super::{ActuationType, JointType, MeshCollisionType, Model, Parser, Result, Shape};
use crate::{
    assets::shape::ModelFileShape,
    collision::{
        model::{CollisionModel, ModelDefaults},
        shape::{CollisionShape, ShapeGeometry},
    },
    drive::Drive,
    geometry::{Aabb, CollisionMesh, Cuboid, Cylinder},
    joints::Joint,
    loads::Modulation,
    math::{Frame, Quat, Vec3},
    physics::{
        contact_material::{ContactMaterialData, ContactMethod},
        Body, System,
    },
    rotation::AngleSequence,
    shaft::MotorFunction,
    surface::ConnectedAsset,
    utils::body_geometry::{BodyGeometry, BoxShape, CylinderShape, SphereShape, TrimeshShape},
};
use std::{collections::BTreeMap, f64::consts::PI, ops::Range};

/// Largest size in bytes of all the mesh files of a parser together.
pub const MAX_MESH_BYTES: usize = 8 * 1024 * 1024;
/// Largest number of vertices, and of triangles, in all the collision meshes of a model, counted for each use.
pub const MAX_MESH_ELEMENTS: usize = 100_000;
/// Largest number of visual and collision shapes of a model, with the spheres that [MeshCollisionType::NodeCloud] makes.
pub const MAX_SHAPES: usize = 10_000;
/// Largest size in bytes of the resolved file names and warnings of a model.
const MAX_NAMES: usize = 1024 * 1024;
/// Sweep radius in m of a collision mesh and radius of the spheres of a node cloud.
pub const MESH_RADIUS: f64 = 0.002;

/// Properties of the model that [Parser::populate] builds.
#[derive(Clone, Debug, Default)]
pub(super) struct Settings {
    pose: Frame,
    default_material: ContactMaterialData,
    materials: BTreeMap<usize, ContactMaterialData>,
    mesh_types: BTreeMap<usize, MeshCollisionType>,
    show_collision: bool,
    compiled_quirks: bool,
    meshes: BTreeMap<String, Vec<u8>>,
}

/// A visual shape of a body.
#[derive(Clone, Debug, PartialEq)]
pub struct BodyVisual {
    /// Pose in the link frame of the body.
    pub frame: Frame,
    /// Geometry. The file name of a mesh is resolved by [Parser::resolve_filename].
    pub shape: Shape,
    /// Color of the material; None for a shape without one.
    pub color: Option<[f32; 3]>,
    /// Resolved file name of the texture.
    pub texture: Option<String>,
}

/// A body that [Parser::populate] made. Its tag is its place in [Population::bodies].
#[derive(Clone, Debug)]
pub struct PopulatedBody {
    /// Index of the body in the system.
    pub id: usize,
    /// Index of the link in [Model::links].
    pub link: usize,
    /// Shapes in the order in which they were attached.
    pub visuals: Vec<BodyVisual>,
    /// The collision shapes in the link frame; None without one.
    pub collision: Option<CollisionModel>,
    /// `GetCollisionGeometry`.
    pub geometry: BodyGeometry,
}

/// A joint or motor that [Parser::populate] made. Its tag is its place in [Population::joints].
#[derive(Clone, Debug)]
pub struct PopulatedJoint {
    /// Index of the joint in [Model::joints].
    pub joint: usize,
    /// Bodies of the parent and of the child link, C++ body 1 and body 2.
    pub bodies: [usize; 2],
    /// World frame at which the joint was made. Z is the axis of the joint, or of the motor.
    pub frame: Frame,
    /// Actuation of a motor.
    pub actuation: Option<ActuationType>,
    /// Indices of its joints in the system: none for a floating joint, and the stops after the joint itself.
    pub rows: Range<usize>,
    /// Index of the motor load in the system; None for a passive joint and a linear position motor.
    pub load: Option<usize>,
}

/// What [Parser::populate] made.
#[derive(Clone, Debug, Default)]
pub struct Population {
    pub bodies: Vec<PopulatedBody>,
    pub joints: Vec<PopulatedJoint>,
    /// Shapes that the links without inertia have given to bodies which another parser has made, only with the compiled
    /// quirks. They come after the shapes that these bodies had; the geometry is empty.
    pub merged: Vec<PopulatedBody>,
    /// `GetVisualizationBoundingBox`, in world axes at the time of the call.
    pub visualization_box: Aabb,
    /// `GetCollisionBoundingBox`, likewise.
    pub collision_box: Aabb,
    /// The warnings that C++ prints on the standard output for the collision meshes without a shape.
    pub warnings: Vec<String>,
    /// Vertices and triangles of the collision meshes, shapes and bytes of file names.
    pub(crate) used: [usize; 4],
}

fn is_frame(f: Frame) -> bool {
    f.position.is_finite() && f.rotation.is_finite() && f.rotation.norm().is_normal()
}

fn scaled(p: Vec3, s: Vec3) -> Vec3 {
    Vec3::new(p.x * s.x, p.y * s.y, p.z * s.z)
}

/// Settings, which C++ ignores with a warning once the system is populated.
impl Parser {
    pub(super) fn before_populate(&self) -> Result<()> {
        if self.population.is_some() {
            return Err("the settings must be made before the system is populated".into());
        }
        Ok(())
    }

    fn body_link(&self, name: &str) -> Result<usize> {
        let link = self.model().link(name);
        link.ok_or_else(|| format!("no body named {name}"))
    }

    /// `SetRootInitPose`: the world frame of the root link, the identity by default.
    pub fn set_root_init_pose(&mut self, pose: Frame) -> Result<()> {
        self.before_populate()?;
        if !is_frame(pose) {
            return Err("the root pose must be finite".into());
        }
        self.settings.pose = Frame::new(pose.position, pose.rotation.normalized());
        Ok(())
    }

    /// `SetBodyMeshCollisionType`: how the collision meshes of one body become shapes. The shapes that a body takes from
    /// a link without inertia follow the setting of the body.
    pub fn set_body_mesh_collision_type(
        &mut self,
        body: &str,
        kind: MeshCollisionType,
    ) -> Result<()> {
        self.before_populate()?;
        let link = self.body_link(body)?;
        self.settings.mesh_types.insert(link, kind);
        Ok(())
    }

    /// `SetAllBodiesMeshCollisionType`.
    pub fn set_all_bodies_mesh_collision_type(&mut self, kind: MeshCollisionType) -> Result<()> {
        self.before_populate()?;
        let links = 0..self.model().links.len();
        self.settings.mesh_types = links.map(|link| (link, kind)).collect();
        Ok(())
    }

    /// `SetDefaultContactMaterial`. Data that makes no valid material is refused.
    pub fn set_default_contact_material(&mut self, data: ContactMaterialData) -> Result<()> {
        self.before_populate()?;
        self.settings.default_material = checked_material(data)?;
        Ok(())
    }

    /// `SetBodyContactMaterial`: the material of all the collision shapes of one body.
    pub fn set_body_contact_material(
        &mut self,
        body: &str,
        data: ContactMaterialData,
    ) -> Result<()> {
        self.before_populate()?;
        let link = self.body_link(body)?;
        self.settings
            .materials
            .insert(link, checked_material(data)?);
        Ok(())
    }

    /// `EnableCollisionVisualization`: show the collision shapes in place of the visual ones, without color.
    pub fn enable_collision_visualization(&mut self) -> Result<()> {
        self.before_populate()?;
        self.settings.show_collision = true;
        Ok(())
    }

    /// Build what the C++ class builds where it differs from its documentation; see the module.
    pub fn set_compiled_quirks(&mut self, on: bool) -> Result<()> {
        self.before_populate()?;
        self.settings.compiled_quirks = on;
        Ok(())
    }

    /// Give the contents of a mesh file, under the file name that the URDF text uses. A name that the model does not
    /// use and more than [MAX_MESH_BYTES] in all are refused.
    pub fn add_mesh(&mut self, filename: &str, contents: &[u8]) -> Result<()> {
        self.before_populate()?;
        let used =
            |shape: &Shape| matches!(shape, Shape::Mesh { filename: f, .. } if f == filename);
        if !self.model().links.iter().any(|link| {
            link.collisions.iter().any(|c| used(&c.shape))
                || link.visuals.iter().any(|v| used(&v.shape))
        }) {
            return Err(format!("no mesh file named {filename} in the model"));
        }
        if contents.len() > MAX_MESH_BYTES - self.mesh_bytes(filename) {
            return Err(format!("the mesh files exceed {MAX_MESH_BYTES} bytes"));
        }
        self.settings
            .meshes
            .insert(filename.to_owned(), contents.to_vec());
        Ok(())
    }

    /// Bytes of the mesh files other than `filename` that wait for [Self::populate].
    pub(crate) fn mesh_bytes(&self, filename: &str) -> usize {
        let others = self.settings.meshes.iter();
        others
            .filter(|(name, _)| *name != filename)
            .map(|(_, bytes)| bytes.len())
            .sum()
    }

    /// `resolveFilename`: a relative name, or one after `file://`, follows the folder of the URDF file. A name with
    /// another scheme stays as it is, as in a build without ROS. C++ also puts the current folder of the process before
    /// a name that is still relative; here there is none.
    pub fn resolve_filename(&self, name: &str) -> String {
        let path = match name.split_once("://") {
            Some(("file", path)) => path,
            Some(_) => return name.to_owned(),
            None => name,
        };
        match self.filename().rsplit_once('/') {
            Some((folder, _)) if !path.starts_with('/') => format!("{folder}/{path}"),
            _ => path.to_owned(),
        }
    }
}

fn checked_material(data: ContactMaterialData) -> Result<ContactMaterialData> {
    for method in [ContactMethod::Nsc, ContactMethod::Smc] {
        data.create_material(method)
            .ok_or("invalid contact material")?;
    }
    Ok(data)
}

fn count_shapes(used: &mut [usize; 4], more: usize) -> Result<()> {
    used[2] += more;
    if used[2] > MAX_SHAPES {
        return Err(format!("more than {MAX_SHAPES} shapes"));
    }
    Ok(())
}

/// The state of one [Parser::populate].
struct Builder<'a> {
    parser: &'a Parser,
    model: &'a Model,
    system: System,
    method: ContactMethod,
    /// Contents of the collision mesh files, read once; None for a file that gives no shape.
    assets: BTreeMap<&'a str, Option<ConnectedAsset>>,
    /// [Population::used] so far.
    used: [usize; 4],
    out: Population,
}

impl<'a> Builder<'a> {
    fn quirks(&self) -> bool {
        self.parser.settings.compiled_quirks
    }

    /// Make the body of a link at the world pose `pose`.
    fn body(&self, link: usize, pose: Frame) -> Result<Body> {
        let l = &self.model.links[link];
        let invalid = || format!("invalid mass, inertia or pose of body {}", l.name);
        let mut body = if let Some(inertial) = l.inertial {
            let [[xx, xy, xz], [_, yy, yz], [_, _, zz]] = inertial.inertia;
            let mut body = Body::from_local_inertia(
                inertial.mass,
                pose * inertial.origin,
                Vec3::new(xx, yy, zz),
                Vec3::new(xy, xz, yz),
            )
            .map_err(|_| invalid())?;
            body.set_reference_to_com(body.frame().inverse() * pose)
                .map_err(|_| invalid())?;
            body
        } else {
            let mut body = Body::new(1., pose.position).map_err(|_| invalid())?;
            body.orientation = pose.rotation;
            body.fixed = true;
            body
        };
        body.collide = false;
        body.set_tag(self.out.bodies.len() as i32);
        if !body.set_name(&l.name) {
            return Err(format!("invalid body name {}", l.name));
        }
        Ok(body)
    }

    /// [Parser::resolve_filename] within the limit of all the names.
    fn filename(&mut self, name: &str) -> Result<String> {
        self.used[3] += self.parser.filename().len() + name.len();
        if self.used[3] > MAX_NAMES {
            return Err(format!("the file names exceed {MAX_NAMES} bytes"));
        }
        Ok(self.parser.resolve_filename(name))
    }

    fn visual(&mut self, frame: Frame, shape: &Shape) -> Result<BodyVisual> {
        let shape = match shape {
            Shape::Mesh {
                filename, scale, ..
            } => Shape::Mesh {
                filename: self.filename(filename)?,
                scale: *scale,
                vertices: Vec::new(),
            },
            other => other.clone(),
        };
        Ok(BodyVisual {
            frame,
            shape,
            color: None,
            texture: None,
        })
    }

    /// Attach the shapes of `link`, whose frame is `frame` in the body `body` of [Population::bodies].
    fn attach(&mut self, body: usize, link: usize, frame: Frame) -> Result<()> {
        let l = &self.model.links[link];
        count_shapes(&mut self.used, l.visuals.len() + l.collisions.len())?;
        let mut visuals = Vec::new();
        if self.parser.settings.show_collision {
            for c in &l.collisions {
                visuals.push(self.visual(frame * c.origin, &c.shape)?);
            }
        } else {
            for v in &l.visuals {
                let mut visual = self.visual(frame * v.origin, &v.shape)?;
                if let Some(id) = v.material {
                    let material = &self.model.materials[id];
                    let [r, g, b, _] = material.color;
                    visual.color = Some([r, g, b]);
                    let texture = &material.texture;
                    if !texture.is_empty() {
                        visual.texture = Some(self.filename(texture)?);
                    }
                }
                visuals.push(visual);
            }
        }
        let (owner, id) = (self.out.bodies[body].link, self.out.bodies[body].id);
        let target = if link == owner {
            id
        } else {
            self.find(owner, id)
        };
        let merged = (target != id).then(|| {
            let merged = &mut self.out.merged;
            merged
                .iter()
                .position(|b| b.id == target)
                .unwrap_or_else(|| {
                    merged.push(PopulatedBody {
                        id: target,
                        link: owner,
                        visuals: Vec::new(),
                        collision: None,
                        geometry: BodyGeometry::default(),
                    });
                    merged.len() - 1
                })
        });
        let holder = match merged {
            Some(i) => &mut self.out.merged[i],
            None => &mut self.out.bodies[body],
        };
        holder.visuals.extend(visuals);
        let settings = &self.parser.settings;
        let data = settings.materials.get(&owner);
        let data = *data.unwrap_or(&settings.default_material);
        if self.quirks() || self.out.bodies[body].geometry.materials.is_empty() {
            self.out.bodies[body].geometry = BodyGeometry {
                materials: vec![data],
                ..BodyGeometry::default()
            };
        }
        for c in &l.collisions {
            self.collide(body, frame * c.origin, &c.shape, data, merged)?;
        }
        Ok(())
    }

    fn collide(
        &mut self,
        body: usize,
        frame: Frame,
        shape: &'a Shape,
        data: ContactMaterialData,
        merged: Option<usize>,
    ) -> Result<()> {
        let name = &self.model.links[self.out.bodies[body].link].name;
        let invalid = || format!("invalid collision shape of body {name}");
        let material = Some(data.create_material(self.method).ok_or_else(invalid)?);
        let mut made = Vec::new();
        match shape {
            Shape::Box { size } => {
                made.push((CollisionShape::cuboid(material, *size), frame));
                let shape = BoxShape::new(frame.position, frame.rotation, *size, 0);
                self.out.bodies[body].geometry.coll_boxes.push(shape);
            }
            Shape::Cylinder { radius, length } => {
                made.push((CollisionShape::cylinder(material, *radius, *length), frame));
                let shape = CylinderShape::new(frame.position, frame.rotation, *radius, *length, 0);
                self.out.bodies[body].geometry.coll_cylinders.push(shape);
            }
            Shape::Sphere { radius } => {
                made.push((CollisionShape::sphere(material, *radius), frame));
                let shape = SphereShape::new(frame.position, *radius, 0);
                self.out.bodies[body].geometry.coll_spheres.push(shape);
            }
            Shape::Mesh {
                filename, scale, ..
            } => {
                let Some(mesh) = self.mesh(filename, *scale)? else {
                    let file = self.filename(filename)?;
                    self.out.warnings.push(format!(
                        "Warning: Unsupported format for collision mesh file <{file}>.\n\
                         Warning: No collision shape was generated for body <{name}>.\n\n"
                    ));
                    return Ok(());
                };
                let placed = TrimeshShape::new(
                    frame.position,
                    frame.rotation,
                    &mesh,
                    Vec3::ZERO,
                    1.,
                    MESH_RADIUS,
                    0,
                )
                .ok_or_else(invalid)?;
                let source = if self.quirks() {
                    &placed.mesh.mesh
                } else {
                    &mesh.mesh
                };
                let owner = self.out.bodies[body].link;
                let kind = self.parser.settings.mesh_types.get(&owner);
                let geometry = match kind.copied().unwrap_or_default() {
                    MeshCollisionType::TriangleMesh => Some(ShapeGeometry::TriangleMesh {
                        mesh: Some(source.clone()),
                        is_static: false,
                        is_convex: false,
                        radius: MESH_RADIUS,
                    }),
                    MeshCollisionType::ConvexHull => {
                        Some(ShapeGeometry::ConvexHull(source.vertices().to_vec()))
                    }
                    MeshCollisionType::NodeCloud => None,
                };
                if let Some(geometry) = geometry {
                    let mut shape = CollisionShape::new(geometry, material);
                    if self.quirks() {
                        shape = shape.map(CollisionShape::with_legacy_mesh_bounds);
                    }
                    made.push((shape, frame));
                } else {
                    let vertices = placed.mesh.mesh.vertices();
                    count_shapes(&mut self.used, vertices.len())?;
                    made.extend(vertices.iter().map(|&v| {
                        let sphere = CollisionShape::sphere(material, MESH_RADIUS);
                        (sphere, Frame::new(v, Quat::IDENTITY))
                    }));
                }
                self.out.bodies[body].geometry.coll_meshes.push(placed);
            }
            Shape::Unsupported => return Ok(()),
        }
        let defaults = ModelDefaults::for_system(self.method);
        let holder = match merged {
            Some(i) => &mut self.out.merged[i],
            None => &mut self.out.bodies[body],
        };
        let model = holder.collision.get_or_insert_with(|| defaults.model());
        for (shape, frame) in made {
            if !model.add_shape(shape.ok_or_else(invalid)?, frame) {
                return Err(invalid());
            }
        }
        Ok(())
    }

    /// The vertices and triangles of a collision mesh file. None for a file that was not given or has another format
    /// than OBJ and STL.
    fn mesh(&mut self, filename: &'a str, scale: Vec3) -> Result<Option<ConnectedAsset>> {
        let quirks = self.quirks();
        if !self.assets.contains_key(filename) {
            let mut asset = None;
            if let Some(contents) = self.parser.settings.meshes.get(filename) {
                let file = ModelFileShape::new(filename).ok_or("invalid mesh file name")?;
                asset = file.read_mesh(contents, quirks);
                let extension = filename.rsplit('.').next().unwrap_or_default();
                if asset.is_none() && !quirks && ["obj", "OBJ", "stl", "STL"].contains(&extension) {
                    return Err(format!("cannot read the mesh file {filename}"));
                }
            }
            self.assets.insert(filename, asset);
        }
        let Some(asset) = &self.assets[filename] else {
            return Ok(None);
        };
        self.used[0] += asset.mesh.vertices().len();
        self.used[1] += asset.mesh.faces().len();
        if self.used[0].max(self.used[1]) > MAX_MESH_ELEMENTS {
            return Err(format!(
                "the collision meshes exceed {MAX_MESH_ELEMENTS} vertices or triangles"
            ));
        }
        let mut asset = asset.clone();
        if !quirks {
            let vertices = asset.mesh.vertices().iter().map(|&v| scaled(v, scale));
            let vertices = vertices.collect();
            asset
                .mesh
                .replace_vertices(vertices)
                .map_err(|_| format!("invalid scale of the mesh file {filename}"))?;
        }
        Ok(Some(asset))
    }

    /// The system index of the body for the link `link`, whose own body is `own`.
    fn find(&self, link: usize, own: usize) -> usize {
        if !self.quirks() {
            return own;
        }
        let name = &self.model.links[link].name;
        self.system.search_body(name).unwrap_or(own)
    }

    /// Make the joint `id` between the system bodies `parent` and `child`.
    fn joint(&mut self, id: usize, parent: usize, child: usize) -> Result<()> {
        let joint = &self.model.joints[id];
        let quirks = self.quirks();
        let failed = || format!("cannot make joint {}", joint.name);
        let actuation = self.parser.actuated.get(&id).copied();
        let link = self
            .system
            .bodies()
            .get(child)
            .map(|b| b.reference_moving_frame().frame)
            .ok_or_else(failed)?;
        let mut frame = link;
        if !matches!(joint.kind, JointType::Fixed | JointType::Floating) {
            let [d1, d2, d3] = joint.axis.direction_axes_as_x(None).ok_or_else(failed)?;
            let linear_motor = joint.kind == JointType::Prismatic && actuation.is_some();
            // Z is the joint axis, except for the linear motors of the C++ class.
            let axes = if quirks && linear_motor {
                Quat::from_axes(d1, d2, d3)
            } else {
                Quat::from_axes(d2, d3, d1)
            };
            frame.rotation = (frame.rotation * axes).normalized();
        }
        let [lower, upper] = joint.limits.map_or([0.; 2], |limits| limits.range());
        // Only the stops of a passive joint read the limits.
        let stopped = matches!(joint.kind, JointType::Revolute | JointType::Prismatic);
        if stopped && actuation.is_none() && lower > upper {
            return Err(format!("the limits of joint {} are reversed", joint.name));
        }
        let (point, axis) = (frame.position, frame.rotation.rotate(Vec3::Z));
        let start = self.system.joints.len();
        let bodies = self.system.bodies();
        let rest = [MotorFunction::Constant(0.); 3];
        let motion = || {
            let order = AngleSequence::CardanXyz;
            Joint::motion_imposed(parent, child, frame, frame, rest, rest, order, bodies)
        };
        let mate = |mask| Joint::mate(parent, child, frame, frame, mask, bodies);
        let turns = matches!(joint.kind, JointType::Revolute | JointType::Continuous);
        let made = match (joint.kind, actuation) {
            (JointType::Floating, _) => None,
            (JointType::Fixed, _) => Some(mate([true; 6])),
            (JointType::Planar, _) if quirks => {
                Some(Joint::point_plane(child, parent, point, axis, bodies))
            }
            (JointType::Planar, _) => Some(Joint::planar(child, parent, point, axis, bodies)),
            (_, None) if turns => Some(Joint::lock_revolute(parent, child, frame, bodies)),
            (_, None) => Some(Joint::prismatic(child, parent, point, axis, bodies)),
            (_, Some(ActuationType::Speed | ActuationType::Position)) if turns => {
                Some(Joint::rotation_speed(parent, child, frame, 0., 0., bodies))
            }
            (_, Some(ActuationType::Force)) if turns => {
                Some(mate([true, true, true, true, true, false]))
            }
            (_, Some(ActuationType::Force)) => Some(mate([true, true, false, true, true, true])),
            (_, Some(_)) => Some(motion()),
        };
        let mut rows = Vec::new();
        if let Some(made) = made {
            rows.push(made.ok_or_else(failed)?);
        }
        if actuation.is_none() {
            // The coordinate of the parent in the child is the opposite of the joint coordinate.
            let stops = match joint.kind {
                JointType::Revolute if quirks => Some([lower, upper]),
                JointType::Prismatic if quirks => Some([lower, upper]),
                JointType::Revolute => Some([-upper, -lower]),
                _ => None,
            };
            for (angle, last) in stops.into_iter().flat_map(|[a, b]| [(a, false), (b, true)]) {
                // The turn is known up to whole turns, so a stop at half a turn or beyond cannot act.
                if !quirks && angle.abs() >= PI {
                    continue;
                }
                let stop = Drive::angular_stop(parent, child, frame.rotation, angle, last, bodies);
                rows.push(Joint::Drive(stop.ok_or_else(failed)?));
            }
        }
        self.system.joints.extend(rows);
        if joint.kind == JointType::Prismatic
            && actuation.is_none()
            && !quirks
            && !self
                .system
                .set_prismatic_limits(start, Some(-upper), Some(-lower))
        {
            return Err(failed());
        }
        let zero = Modulation::Constant(0.);
        let load = match actuation {
            Some(ActuationType::Speed) => Some(self.system.add_motor_speed(start, zero)),
            Some(ActuationType::Position) if turns => {
                Some(self.system.add_motor_angle(start, zero))
            }
            Some(ActuationType::Force) if turns => Some(
                self.system
                    .add_rotation_motor_torque(parent, child, axis, zero),
            ),
            Some(ActuationType::Force) => Some(
                self.system
                    .add_linear_motor_force(child, parent, point, axis, zero),
            ),
            _ => None,
        };
        let load = load.map(|id| id.ok_or_else(failed)).transpose()?;
        self.out.joints.push(PopulatedJoint {
            joint: id,
            bodies: [parent, child],
            frame,
            actuation,
            rows: start..self.system.joints.len(),
            load,
        });
        Ok(())
    }

    /// Give the stepping body its sole collision shape at the link frame and the contact material.
    fn stepping_shape(&mut self, body: usize) {
        let built = &self.out.bodies[body];
        let Some([instance]) = built.collision.as_ref().map(|m| m.shape_instances()) else {
            return;
        };
        let data = built.geometry.materials[0];
        let Some(b) = self.system.body_mut(built.id) else {
            return;
        };
        let centred = instance.frame.position == Vec3::ZERO;
        let aligned = centred && instance.frame.rotation == Quat::IDENTITY;
        match instance.shape.geometry() {
            ShapeGeometry::Sphere(Some(sphere)) if centred => b.radius = sphere.radius(),
            ShapeGeometry::Box(Some(cuboid)) if aligned => b.cuboid = Cuboid::new(cuboid.lengths()),
            ShapeGeometry::Cylinder(Some(c)) if aligned => {
                b.cylinder = Cylinder::new(c.radius(), c.height());
            }
            ShapeGeometry::TriangleMesh {
                mesh: Some(mesh), ..
            } if aligned => {
                b.mesh = CollisionMesh::new(mesh.clone());
                if b.mesh.is_some() {
                    b.mesh_sweep_radius = MESH_RADIUS;
                }
            }
            _ => return,
        }
        b.set_safe_margin(Body::SAFE_MARGIN);
        b.material.friction = Some(f64::from(data.mu));
        b.material.restitution = Some(f64::from(data.cr));
        b.hertz_material.young = f64::from(data.young);
        b.hertz_material.poisson = f64::from(data.poisson);
        b.smc_material.kn = f64::from(data.kn);
        b.smc_material.kt = f64::from(data.kt);
        b.smc_material.gn = f64::from(data.gn);
        b.smc_material.gt = f64::from(data.gt);
    }

    fn visual_box(&self, visual: &BodyVisual) -> Result<Aabb> {
        let half = |x, y, z| {
            let half = Vec3::new(x, y, z);
            Aabb {
                min: -half,
                max: half,
            }
        };
        let quirks = self.quirks();
        let local = match &visual.shape {
            Shape::Box { size } => half(size.x / 2., size.y / 2., size.z / 2.),
            Shape::Sphere { radius } => half(*radius, *radius, *radius),
            Shape::Cylinder { radius, length } => half(*radius, *radius, length / 2.),
            Shape::Mesh {
                filename, scale, ..
            } => {
                let given = self.parser.settings.meshes.iter();
                let mut given =
                    given.filter(|(name, _)| self.parser.resolve_filename(name) == *filename);
                let Some((_, contents)) = given.next() else {
                    return Ok(Aabb::default());
                };
                let file = ModelFileShape::new(filename).ok_or("invalid mesh file name")?;
                if quirks {
                    file.bounding_box_compiled(contents)
                } else {
                    let bounds = file.bounding_box(contents);
                    if bounds.is_inverted() {
                        return Ok(bounds);
                    }
                    let (a, b) = (scaled(bounds.min, *scale), scaled(bounds.max, *scale));
                    Aabb {
                        min: a.min(b),
                        max: a.max(b),
                    }
                }
            }
            Shape::Unsupported => Aabb::default(),
        };
        Ok(local.transform_as_compiled(visual.frame))
    }

    fn bounds(&mut self) -> Result<()> {
        let mut files = BTreeMap::new();
        for i in 0..self.out.bodies.len() {
            let built = &self.out.bodies[i];
            let body = &self.system.bodies()[built.id];
            let frame = if self.quirks() {
                // The axes of the centre of mass are those of the inertial element.
                let inertial = self.model.links[built.link].inertial;
                let link = body.reference_moving_frame().frame;
                inertial.map_or(link, |inertial| link * inertial.origin)
            } else {
                body.reference_moving_frame().frame
            };
            let mut visual = Aabb::default();
            for v in &built.visuals {
                // A mesh file is read once for each scale and pose of its uses.
                let local = match &v.shape {
                    Shape::Mesh {
                        filename, scale, ..
                    } => {
                        let bits = [scale.x, scale.y, scale.z].map(f64::to_bits);
                        let key = (filename.clone(), bits);
                        let base = match files.get(&key) {
                            Some(&base) => base,
                            None => {
                                let mut unplaced = v.clone();
                                unplaced.frame = Frame::IDENTITY;
                                let base = self.visual_box(&unplaced)?;
                                files.insert(key, base);
                                base
                            }
                        };
                        base.transform_as_compiled(v.frame)
                    }
                    _ => self.visual_box(v)?,
                };
                visual = visual.union(local);
            }
            let visual = visual.transform_as_compiled(frame);
            let collision = built.collision.as_ref().map(|m| m.bounding_box(true));
            let out = &mut self.out;
            out.visualization_box = out.visualization_box.union(visual);
            if let Some(local) = collision {
                out.collision_box = out.collision_box.union(local.transform_as_compiled(frame));
            }
        }
        Ok(())
    }
}

impl Parser {
    /// `PopulateSystem`: add the bodies, joints and motors to `system`. On an error the system and the parser stay as
    /// they were. A parser populates one system once; the indices in [Population] count on it that no body or joint is
    /// removed.
    pub fn populate(&mut self, system: &mut System) -> Result<&Population> {
        self.populate_after([0; 4], system)
    }

    /// [Self::populate] for a system in which other parsers have made `used`, which counts for the limits.
    pub(crate) fn populate_after(
        &mut self,
        used: [usize; 4],
        system: &mut System,
    ) -> Result<&Population> {
        if self.population.is_some() {
            return Err("the parser has populated a system".into());
        }
        let model = self.model();
        let root = &model.links[model.root];
        if root.inertial.is_some() && root.is_discarded() {
            return Err(format!("the root body {} has no inertia", root.name));
        }
        let mut build = Builder {
            parser: self,
            model,
            system: system.clone(),
            method: system.contact_method().unwrap_or(ContactMethod::Nsc),
            assets: BTreeMap::new(),
            used,
            out: Population::default(),
        };
        // World pose, place of the body in the population and pose in that body of every link on the way.
        let mut placed: Vec<Option<(Frame, usize, Frame)>> = vec![None; model.links.len()];
        for (link, _) in model.walk() {
            let l = &model.links[link];
            let parent = l.parent_joint.map(|id| &model.joints[id]);
            let up = parent.and_then(|joint| Some((joint, placed[joint.parent]?)));
            let pose = up.map_or(self.settings.pose, |(joint, (pose, ..))| {
                pose * joint.origin
            });
            if !is_frame(pose) {
                return Err(format!("the pose of link {} is not finite", l.name));
            }
            if let Some((joint, (_, body, frame))) = up.filter(|_| l.is_discarded()) {
                if joint.kind != JointType::Fixed {
                    return Err(format!(
                        "body {} without inertia is not welded to its parent",
                        l.name
                    ));
                }
                let frame = frame * joint.origin;
                build.attach(body, link, frame)?;
                placed[link] = Some((pose, body, frame));
                continue;
            }
            let body = build.body(link, pose)?;
            let id = build.system.add_body(body);
            let own = build.out.bodies.len();
            build.out.bodies.push(PopulatedBody {
                id,
                link,
                visuals: Vec::new(),
                collision: None,
                geometry: BodyGeometry::default(),
            });
            build.attach(own, link, Frame::IDENTITY)?;
            placed[link] = Some((pose, own, Frame::IDENTITY));
            if let Some((_, (_, parent, _))) = up {
                let above = &build.out.bodies[parent];
                let (a, b) = (build.find(above.link, above.id), build.find(link, id));
                if let Some(joint) = l.parent_joint {
                    build.joint(joint, a, b)?;
                }
            }
        }
        for body in 0..build.out.bodies.len() {
            build.stepping_shape(body);
        }
        build.bounds()?;
        let Builder {
            system: next,
            mut out,
            used: total,
            ..
        } = build;
        out.used = std::array::from_fn(|i| total[i] - used[i]);
        *system = next;
        self.settings.meshes.clear();
        Ok(self.population.insert(out))
    }

    /// What [Self::populate] made; None before.
    pub fn population(&self) -> Option<&Population> {
        self.population.as_ref()
    }

    /// `GetRootChBody`: the index of the root body in the system.
    pub fn root_body(&self) -> Option<usize> {
        Some(self.population()?.bodies.first()?.id)
    }

    /// The body of the link `name`; None before [Self::populate] and for a link without a body of its own.
    pub fn populated_body(&self, name: &str) -> Option<&PopulatedBody> {
        let link = self.model().link(name)?;
        self.population()?.bodies.iter().find(|b| b.link == link)
    }

    /// `GetChBody`: the index in the system of the body `name`. With the compiled quirks the first body of that name in
    /// `system`, whoever made it.
    pub fn body(&self, name: &str, system: &System) -> Option<usize> {
        self.population()?;
        if self.settings.compiled_quirks {
            return system.search_body(name);
        }
        let id = self.populated_body(name)?.id;
        system.body(id).map(|_| id)
    }

    /// `GetCollisionGeometry`: the collision shapes of the body `name` in its link frame.
    pub fn collision_geometry(&self, name: &str) -> Option<&BodyGeometry> {
        self.populated_body(name).map(|b| &b.geometry)
    }

    /// `GetChLink`: the joint `name`; None before [Self::populate] and for a joint of a link without a body.
    pub fn link(&self, name: &str) -> Option<&PopulatedJoint> {
        let id = self.model().joint(name)?;
        self.population()?.joints.iter().find(|j| j.joint == id)
    }

    /// `GetChMotor`: [Self::link] of an actuated joint.
    pub fn motor(&self, name: &str) -> Option<&PopulatedJoint> {
        self.link(name).filter(|j| j.actuation.is_some())
    }

    /// `SetMotorFunction`: the position in m or rad, speed or force of a motor as a function of the time in s. It acts on
    /// the parent in the axes of the child, so a positive value moves the child against the joint axis. A position motor
    /// takes a constant, a ramp or a sine. On an error the system stays as it was.
    pub fn set_motor_function(
        &self,
        name: &str,
        law: Modulation,
        system: &mut System,
    ) -> Result<()> {
        if self.population.is_none() {
            return Err("the system is not populated".into());
        }
        let id = self.model().joint(name);
        id.ok_or_else(|| format!("no joint named {name}"))?;
        let motor = self
            .motor(name)
            .ok_or_else(|| format!("joint {name} is not actuated"))?;
        let turns = self.model().joints[motor.joint].kind != JointType::Prismatic;
        let done = match (motor.actuation, motor.load) {
            (Some(ActuationType::Position), None) => law.motor_function().is_some_and(|law| {
                let joint = system.joints.get_mut(motor.rows.start);
                joint.is_some_and(|joint| joint.set_z_position(law))
            }),
            (Some(ActuationType::Force), Some(load)) if !turns => {
                system.set_linear_motor_force(load, law)
            }
            (_, Some(load)) => system.set_motor_load(load, law),
            _ => false,
        };
        done.then_some(())
            .ok_or_else(|| format!("invalid function for the motor {name}"))
    }

    /// `PrintChronoBodies`; the header alone before [Self::populate]. C++ sets the first name to the right unless an
    /// earlier output of the process has set the stream to the left. Here it is to the left as the other names, and to the
    /// right with the compiled quirks.
    pub fn print_chrono_bodies(&self, system: &System) -> String {
        let mut out = String::from("Body list in Chrono system\n");
        let made = self.population().into_iter().flat_map(|p| &p.bodies);
        for (i, built) in made.enumerate() {
            let Some(body) = system.body(built.id) else {
                continue;
            };
            out.push_str("  ");
            let name = &self.model().links[built.link].name;
            if i == 0 && self.settings.compiled_quirks {
                out.extend(std::iter::repeat_n(' ', 25usize.saturating_sub(name.len())));
                out.push_str(name);
            } else {
                super::parser::left(&mut out, name);
            }
            let fixed = if body.fixed { "Y" } else { "N" };
            let [x, y, z] =
                [body.position.x, body.position.y, body.position.z].map(crate::cxx_text::stream);
            out.push_str(&format!("Fixed? {fixed}   Pos: {x}  {y}  {z}\n"));
        }
        out.push('\n');
        out
    }

    /// `PrintChronoJoints`; the header alone before [Self::populate].
    pub fn print_chrono_joints(&self) -> String {
        let mut out = String::from("Joint list in Chrono system\n");
        for made in self.population().into_iter().flat_map(|p| &p.joints) {
            out.push_str("  ");
            super::parser::left(&mut out, &self.model().joints[made.joint].name);
            let motor = if made.actuation.is_some() { "Y" } else { "N" };
            out.push_str(&format!("Actuated? {motor}\n"));
        }
        out.push('\n');
        out
    }
}

//! Shapes, collision settings, contacts and output of the RoboSimian parts
//! (`RS_Part`, `RS_Chassis`, `RS_Sled`, `RS_WheelDD`, `RS_Limb`).
//!
//! The chassis carries six boxes and five cylinders, a link up to three
//! cylinders, a wheel one cylinder and the sled the convex hull of a mesh
//! file. A [`Body`] holds one shape, so the robot keeps one body per shape in
//! a system that only detects contacts. Each step moves these bodies with
//! their parts and hands the contacts to the parts
//! ([`System::set_custom_contacts`]).

use super::{
    joint_frame, rpy_to_quat, v, DriverCallback, Joint, JointKind, Limb, RoboSimian,
    RoboSimianError, LINK_NAMES,
};
use crate::{
    color::Color,
    cxx_text::scientific_point,
    geometry::{CachedContact, Contact, ContactManifold, ManifoldPoint},
    joints::{Joint as SystemJoint, Solver},
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
    physics::{Body, HertzMaterial, Hit, Material, Smc, System},
    robot::{
        actuation::Phase,
        contact::{self, ContactPair},
        part,
        shapes::{PartShape, ShapeForm},
    },
    surface::{ConnectedAsset, HullPoints, TriangleMesh},
};
use std::f64::consts::FRAC_PI_2;

/// Longest part name, output directory or output prefix in bytes.
pub const MAX_NAME: usize = 4096;
/// Sweep radius of a triangle soup and radius of the spheres of a node cloud in m.
const MESH_RADIUS: f64 = 0.002;
/// Part of the margin of a shape that breaks a contact
/// (`cbtCollisionShape::getContactBreakingThreshold`).
const BREAKING: f64 = 0.3;
/// Default margin of `ChCollisionModel` under smooth contacts in m.
const SMOOTH_MARGIN: f64 = 0.01;
/// Elasticity of the SMC material of `DefaultContactMaterial`.
pub(super) const ELASTICITY: HertzMaterial = HertzMaterial {
    young: 2e7,
    poisson: 0.3_f32 as f64,
};

/// Collision families of `CollisionFamily`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CollisionFamily {
    /// `LIMB_FR`, the front right limb.
    LimbFr = 1,
    /// `LIMB_RR`, the rear right limb.
    LimbRr = 2,
    /// `LIMB_RL`, the rear left limb.
    LimbRl = 3,
    /// `LIMB_FL`, the front left limb.
    LimbFl = 4,
    /// `CHASSIS`, the torso.
    Chassis = 5,
    /// `SLED`, the sled.
    Sled = 6,
    /// `WHEEL_DD`, the direct-drive wheels.
    WheelDd = 7,
}

impl CollisionFamily {
    const LIMBS: [CollisionFamily; 4] = [
        CollisionFamily::LimbFr,
        CollisionFamily::LimbRr,
        CollisionFamily::LimbRl,
        CollisionFamily::LimbFl,
    ];
}

/// Part groups of `CollisionFlags`, the argument of
/// [`RoboSimian::enable_collision`]. Combine them with `|`.
pub struct CollisionFlags;

impl CollisionFlags {
    /// `NONE`: no part collides.
    pub const NONE: u32 = 0;
    /// `CHASSIS`: the torso.
    pub const CHASSIS: u32 = 1;
    /// `SLED`: the sled.
    pub const SLED: u32 = 1 << 1;
    /// `LIMBS`: all limb bodies but the wheels.
    pub const LIMBS: u32 = 1 << 2;
    /// `WHEELS`: the four wheels.
    pub const WHEELS: u32 = 1 << 3;
    /// `ALL`: every part.
    pub const ALL: u32 = 0xffff;
}

/// Locomotion modes of `LocomotionMode`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LocomotionMode {
    /// `WALK`, walking.
    Walk,
    /// `SCULL`, sliding on the sled.
    Scull,
    /// `INCHWORM`, inchworm movement.
    Inchworm,
    /// `DRIVE`, driving, the default of `RoboSimianURDF`.
    #[default]
    Drive,
}

impl LocomotionMode {
    /// The four modes in C++ order.
    pub const ALL: [LocomotionMode; 4] = [
        LocomotionMode::Walk,
        LocomotionMode::Scull,
        LocomotionMode::Inchworm,
        LocomotionMode::Drive,
    ];

    /// `LocomotionModeAsString`.
    pub fn as_str(self) -> &'static str {
        match self {
            LocomotionMode::Walk => "Walk",
            LocomotionMode::Scull => "Scull",
            LocomotionMode::Inchworm => "Inchworm",
            LocomotionMode::Drive => "Drive",
        }
    }

    /// Start, cycle and stop table of the mode in `robot/robosimian/actuation`
    /// of the data directory, as `RoboSimianURDF::Construct` selects them.
    /// Walking has a cycle table only.
    pub fn tables(self) -> [Option<&'static str>; 3] {
        match self {
            LocomotionMode::Walk => [None, Some("walking_cycle.txt"), None],
            LocomotionMode::Scull => [
                Some("sculling_start.txt"),
                Some("sculling_cycle2.txt"),
                Some("sculling_stop.txt"),
            ],
            LocomotionMode::Inchworm => [
                Some("inchworming_start.txt"),
                Some("inchworming_cycle.txt"),
                Some("inchworming_stop.txt"),
            ],
            LocomotionMode::Drive => [
                Some("driving_start.txt"),
                Some("driving_cycle.txt"),
                Some("driving_stop.txt"),
            ],
        }
    }
}

/// Collision types of `MeshShape::Type`. The sled is a hull; no part uses the other two.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MeshShapeType {
    /// `CONVEX_HULL`: the hull of the vertices.
    ConvexHull,
    /// `TRIANGLE_SOUP`: the triangles with a sweep radius of 2 mm.
    TriangleSoup,
    /// `NODE_CLOUD`: a sphere of 2 mm at each vertex.
    NodeCloud,
}

impl MeshShapeType {
    /// The collision shapes of mesh `file` at `frame` in the part, as `AddCollisionShapes`
    /// makes them. `vertices` are those of the file. With `compiled_quirks` the spheres
    /// of a node cloud stay at the vertices whatever `frame` is, as compiled (`RoboSimian.cpp:780`).
    pub fn forms(
        self,
        file: &str,
        vertices: &[Vec3],
        frame: Frame,
        compiled_quirks: bool,
    ) -> Vec<(ShapeForm, Frame)> {
        let file = file.to_string();
        match self {
            MeshShapeType::ConvexHull => vec![(ShapeForm::Hull { file }, frame)],
            MeshShapeType::TriangleSoup => {
                let sweep_radius = MESH_RADIUS;
                vec![(ShapeForm::Mesh { file, sweep_radius }, frame)]
            }
            MeshShapeType::NodeCloud => vertices
                .iter()
                .map(|&at| {
                    let place = if compiled_quirks {
                        Frame::new(at, Quat::IDENTITY)
                    } else {
                        Frame::new(frame.transform_point(at), frame.rotation)
                    };
                    (ShapeForm::Sphere(MESH_RADIUS), place)
                })
                .collect(),
        }
    }
}

// Part of the robot in body order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Role {
    /// The root of the URDF tree, a body without shapes.
    Base,
    Chassis,
    Sled,
    Link(Limb, usize),
    DirectDrive,
}

// Name, visualization type and surface of one part.
#[derive(Clone, Debug)]
pub(super) struct Item {
    name: String,
    visual: VisualizationType,
    role: Role,
}

// Visual mesh, its offset along x and its color.
struct Look(&'static str, f64, [f32; 3]);

const GREEN: [f32; 3] = [0.4, 0.7, 0.4];
const RED: [f32; 3] = [0.7, 0.4, 0.4];
const GRAY: [f32; 3] = [0.4, 0.4, 0.4];

fn cylinder(at: [f64; 3], rotation: Quat, radius: f64, height: f64) -> (ShapeForm, Frame) {
    let form = ShapeForm::Cylinder { radius, height };
    (form, Frame::new(v(at), rotation))
}

impl Role {
    fn look(self) -> Look {
        match self {
            Role::Base => Look("", 0., GRAY),
            Role::Chassis => Look("robosim_chassis", 0., [0.4, 0.4, 0.7]),
            Role::Sled => Look("robosim_sled", 0., [0.7, 0.7, 0.7]),
            Role::DirectDrive => Look("robosim_dd_wheel", 0., [0.3, 0.3, 0.3]),
            Role::Link(limb, link) => match link {
                0 | 2 | 4 => Look("robosim_pitch_link", 0., GREEN),
                5 if matches!(limb, Limb::RearRight | Limb::RearLeft) => {
                    Look("robosim_roll_link_w_wheel", 0., RED)
                }
                1 | 3 | 5 => Look("robosim_roll_link", 0., RED),
                6 => Look("robosim_ft_adapter", 0., GRAY),
                7 => Look("robosim_force_torque_sensor", 0., GRAY),
                8 => Look("robosim_wheel_mount", 0.12024, GREEN),
                _ => Look("robosim_wheel", 0., [0.6, 0.6, 0.6]),
            },
        }
    }

    // Boxes, then cylinders, then the hull of the part, in its reference frame.
    fn shapes(self) -> Vec<(ShapeForm, Frame)> {
        let about = Quat::from_axis_angle;
        let along_x = about(Vec3::Y, FRAC_PI_2);
        let along_y = about(Vec3::X, FRAC_PI_2);
        match self {
            Role::Chassis => {
                let side = Vec3::new(0.36257, 0.23, 0.238);
                let mut shapes = vec![
                    (Vec3::new(0.257, 0.5, 0.238), [0., 0., 0.], 0.),
                    (Vec3::new(0.93, 0.23, 0.238), [0., 0., 0.], 0.),
                    (side, [0.25393, 0.075769, 0.], -0.38153),
                    (side, [-0.25393, 0.075769, 0.], 0.38153),
                    (side, [0.25393, -0.075769, 0.], 0.38153),
                    (side, [-0.25393, -0.075769, 0.], -0.38153),
                ]
                .into_iter()
                .map(|(lengths, at, yaw)| {
                    let frame = Frame::new(v(at), about(Vec3::Z, yaw));
                    (ShapeForm::Cuboid(lengths), frame)
                })
                .collect::<Vec<_>>();
                let nose = about(Vec3::Z, FRAC_PI_2) * about(Vec3::X, FRAC_PI_2 - 0.383972);
                shapes.push(cylinder([0.41705, 0., -0.15864], nose, 0.05, 0.144));
                // link0 of each limb is fixed to the chassis.
                for (x, y) in [
                    (0.29326, 0.2094),
                    (-0.29326, 0.2094),
                    (-0.29326, -0.2094),
                    (0.29326, -0.2094),
                ] {
                    shapes.push(cylinder([x, y, 0.0365 - 0.025], along_y, 0.05, 0.145));
                }
                shapes
            }
            Role::Base => Vec::new(),
            Role::Sled => {
                let file = "robot/robosimian/obj/robosim_sled_coll.obj";
                MeshShapeType::ConvexHull.forms(file, &[], Frame::IDENTITY, false)
            }
            Role::DirectDrive => vec![cylinder([0.; 3], along_y, 0.074, 0.038)],
            Role::Link(limb, link) => match link {
                0 | 2 | 4 => vec![cylinder([-0.07, 0., 0.], along_x, 0.055, 0.07)],
                1 | 3 => vec![
                    cylinder([0.065, -0.12, 0.], along_x, 0.055, 0.24),
                    cylinder([0., -0.035, 0.], Quat::IDENTITY, 0.055, 0.075),
                ],
                5 if matches!(limb, Limb::RearRight | Limb::RearLeft) => vec![
                    cylinder([0.105, -0.12, 0.], along_x, 0.055, 0.32),
                    cylinder([0., -0.035, 0.], along_y, 0.055, 0.075),
                    cylinder([0., -0.19, 0.], along_y, 0.08, 0.0375),
                ],
                5 => vec![
                    cylinder([0.105, -0.12, 0.], along_x, 0.055, 0.32),
                    cylinder([0., -0.035, 0.], Quat::IDENTITY, 0.055, 0.075),
                ],
                8 => vec![cylinder([0.12024, 0.02, 0.], along_y, 0.0545, 0.175)],
                9 => vec![cylinder([0.; 3], Quat::IDENTITY, 0.12, 0.123)],
                _ => Vec::new(),
            },
        }
    }

    // Family and the families that it does not meet.
    fn filter(self) -> (CollisionFamily, Vec<u8>) {
        use CollisionFamily::{Chassis, Sled, WheelDd};
        let limbs = CollisionFamily::LIMBS.map(|f| f as u8);
        match self {
            Role::Base => (Chassis, Vec::new()),
            Role::Chassis => (Chassis, [&limbs[..], &[Sled as u8]].concat()),
            Role::Sled => (Sled, limbs.to_vec()),
            Role::DirectDrive => (WheelDd, vec![Chassis as u8, Sled as u8]),
            Role::Link(limb, _) => {
                let family = CollisionFamily::LIMBS[limb as usize];
                (family, vec![family as u8])
            }
        }
    }

    // Part of each flag of `CollisionFlags`.
    fn flag(self) -> u32 {
        match self {
            Role::Chassis => CollisionFlags::CHASSIS,
            Role::Sled => CollisionFlags::SLED,
            Role::Link(_, 9) => CollisionFlags::WHEELS,
            Role::Link(..) => CollisionFlags::LIMBS,
            Role::Base | Role::DirectDrive => 0,
        }
    }
}

// One body per collision shape, and the part and the frame that each has.
#[derive(Clone, Debug)]
pub(super) struct Shapes {
    // Detects the contacts and never steps. Its non-smooth mode reads the envelopes,
    // which are zero under smooth contacts but for the held cylinders.
    system: System,
    // The robot has smooth contacts.
    smooth: bool,
    owners: Vec<(usize, Frame)>,
    sled: Option<SledHull>,
    // Shape index and contact points of each cylinder whose points are held.
    wheels: Vec<(usize, ContactManifold)>,
}

// Shape index, hull and contact points with the floor of the sled.
#[derive(Clone, Debug)]
struct SledHull {
    index: usize,
    hull: TriangleMesh,
    manifold: ContactManifold,
}

// The hull that `ChCollisionModelBullet::InjectConvexHull` makes: its vertices move
// inward by the safe margin, and a sphere of that radius sweeps it.
fn set_hull(body: &mut Body, hull: &TriangleMesh, smooth: bool) -> Option<()> {
    let margin = if smooth {
        SMOOTH_MARGIN
    } else {
        contact::MARGIN
    };
    body.mesh = Some(contact::collision_surface(&hull.offset(-margin)?)?);
    body.mesh_sweep_radius = margin;
    Some(())
}

impl Shapes {
    pub(super) fn new() -> Self {
        Shapes {
            system: System::new(Vec3::ZERO),
            owners: Vec::new(),
            sled: None,
            wheels: Vec::new(),
            smooth: false,
        }
    }

    fn push(&mut self, part: usize, frame: Frame, mut body: Body, model: (u8, u16)) {
        (body.family, body.mask) = model;
        shape_settings(&mut body, self.smooth);
        self.system.add_body(body);
        self.owners.push((part, frame));
    }

    // Contacts of the shapes at the poses and the flags of `bodies`, on the body indices.
    pub(super) fn detect(&mut self, bodies: &[Body]) -> Option<Vec<Hit>> {
        for (index, &(part, frame)) in self.owners.iter().enumerate() {
            let owner = bodies.get(part)?;
            let pose = owner.collision_frame() * frame;
            let shape = self.system.body_mut(index)?;
            shape.position = pose.position;
            shape.orientation = pose.rotation;
            shape.collide = owner.collide;
        }
        let found = self.system.contacts().ok()?;
        let sled = self.sled.as_ref().map(|s| s.index);
        let mut hits = Vec::new();
        let mut deepest: Option<Hit> = None;
        let mut lines: Vec<Option<Hit>> = vec![None; self.wheels.len()];
        for hit in found {
            // Bullet gives unit vectors in single precision.
            let mut hit = *hit;
            hit.contact.normal = hit.contact.normal.normalized();
            if Some(hit.a) == sled || Some(hit.b) == sled {
                // The surface gives a contact for every triangle, the hull one point per pass.
                if deepest.is_none_or(|d| hit.contact.depth < d.contact.depth) {
                    deepest = Some(hit);
                }
                continue;
            }
            let of = |(index, _): &(usize, ContactManifold)| *index == hit.a || *index == hit.b;
            if let Some(wheel) = self.wheels.iter().position(of) {
                if lines[wheel].is_none_or(|d: Hit| hit.contact.depth < d.contact.depth) {
                    lines[wheel] = Some(hit);
                }
                continue;
            }
            let (a, b) = (self.owners.get(hit.a)?.0, self.owners.get(hit.b)?.0);
            if a != b {
                hits.push(Hit { a, b, ..hit });
            }
        }
        if let Some(SledHull {
            index, manifold, ..
        }) = &mut self.sled
        {
            hits.extend(held_contacts(
                *index,
                manifold,
                deepest,
                &self.system,
                &self.owners,
                self.smooth,
            )?);
        }
        for ((index, manifold), deepest) in self.wheels.iter_mut().zip(lines) {
            let (system, owners) = (&self.system, &self.owners);
            let held = held_contacts(*index, manifold, deepest, system, owners, self.smooth)?;
            hits.extend(held);
        }
        Some(hits)
    }

    // Holds the contact points of the cylinders of `part` from pass to pass.
    pub(super) fn hold_contacts(&mut self, part: usize) {
        let owned = |(index, &(owner, _))| (owner == part).then_some(index);
        let indices: Vec<_> = self.owners.iter().enumerate().filter_map(owned).collect();
        for index in indices {
            if let Some(shape) = self.system.body_mut(index) {
                // Bullet holds points across a gap up to the breaking threshold.
                shape.collision_envelope = BREAKING * SMOOTH_MARGIN;
            }
            self.wheels.push((index, ContactManifold::default()));
        }
    }
}

// The up to four points that `cbtPersistentManifold` holds of a hull or a cylinder
// that finds its deepest point in each pass.
fn held_contacts(
    shape: usize,
    manifold: &mut ContactManifold,
    deepest: Option<Hit>,
    shapes: &System,
    owners: &[(usize, Frame)],
    smooth: bool,
) -> Option<Vec<Hit>> {
    let Some(hit) = deepest else {
        *manifold = ContactManifold::default();
        return Some(Vec::new());
    };
    let other = if hit.a == shape { hit.b } else { hit.a };
    let [a, b] = [hit.a, hit.b].map(|i| shapes.bodies()[i].collision_frame());
    let c = hit.contact;
    let candidate = CachedContact {
        point: ManifoldPoint::from_world(a, b, c.point_a, c.point_b, -c.normal)?,
        distance: c.depth,
    };
    let threshold = BREAKING
        * if smooth {
            SMOOTH_MARGIN
        } else {
            contact::ENVELOPE + contact::MARGIN
        };
    manifold.update(a, b, Some(candidate), threshold)?;
    let margin = if smooth {
        0.
    } else {
        shapes.bodies()[shape].collision_envelope + shapes.bodies()[other].collision_envelope
    };
    let points = manifold.points().iter().filter_map(|cached| {
        let point = cached
            .point
            .refresh(a, b, threshold, margin.max(f64::MIN_POSITIVE))?;
        let normal = -cached.point.normal_on_b;
        point.reported.then_some(Hit {
            a: owners[hit.a].0,
            b: owners[hit.b].0,
            contact: Contact {
                normal: normal.normalized(),
                point_a: point.point_a,
                point_b: point.point_b,
                depth: point.distance,
                effective_radius: c.effective_radius,
            },
        })
    });
    Some(points.collect())
}

impl RoboSimian {
    /// Names, shapes and filters of the parts as `Create` and `Initialize`
    /// set them: the sled and the wheels collide.
    pub(super) fn furnish(&mut self) -> Result<(), RoboSimianError> {
        let mut roles = vec![Role::Chassis];
        roles.extend(self.layout.sled.map(|_| Role::Sled));
        for limb in Limb::ALL {
            roles.extend((0..LINK_NAMES.len()).map(|link| Role::Link(limb, link)));
        }
        for (index, role) in roles.into_iter().enumerate() {
            let name = self.names[index].trim_end_matches("_body").to_string();
            self.furnish_part(index, role, name)?;
        }
        self.enable_collision(CollisionFlags::SLED | CollisionFlags::WHEELS);
        Ok(())
    }

    fn furnish_part(
        &mut self,
        index: usize,
        role: Role,
        name: String,
    ) -> Result<(), RoboSimianError> {
        let (family, excluded) = role.filter();
        let filter = (family as u8, contact::family_mask(&excluded));
        self.furnish_shapes(index, role, name, role.shapes(), filter)
    }

    // As `furnish_part` with the given shapes, family and excluded families.
    pub(super) fn furnish_shapes(
        &mut self,
        index: usize,
        role: Role,
        name: String,
        shapes: Vec<(ShapeForm, Frame)>,
        (family, mask): (u8, u16),
    ) -> Result<(), RoboSimianError> {
        let friction = self.role_friction(role);
        let smooth = self.system.smc().is_some();
        let elasticity = self.elasticity;
        let body = self
            .system
            .body_mut(index)
            .ok_or(RoboSimianError::Assembly)?;
        body.family = family;
        body.mask = mask;
        body.material = Material {
            friction: Some(friction),
            restitution: Some(0.),
            ..Material::default()
        };
        body.collide = false;
        if smooth {
            body.hertz_material = elasticity;
        }
        let model = (body.family, body.mask);
        for (form, frame) in shapes {
            let shape = match form {
                ShapeForm::Cuboid(lengths) => Body::cuboid(1., Vec3::ZERO, lengths),
                ShapeForm::Cylinder { radius, height } => {
                    Body::cylinder(1., Vec3::ZERO, radius, height)
                }
                // The hull comes with the mesh file.
                _ => continue,
            };
            let shape = shape.map_err(|_| RoboSimianError::Assembly)?;
            self.shapes.push(index, frame, shape, model);
        }
        self.items.push(Item {
            name,
            // The default of `Create`; a direct-drive wheel starts without shapes.
            visual: if role == Role::DirectDrive {
                VisualizationType::None
            } else {
                VisualizationType::Collision
            },
            role,
        });
        Ok(())
    }

    // Composite friction of the contacts of a part: the override of the
    // sled and the wheels under non-smooth contacts, else the material. Under
    // non-smooth contacts the floor does not lower it, so the part does.
    fn role_friction(&self, role: Role) -> f64 {
        let nsc = self.system.smc().is_none();
        let own = f64::from(super::default_contact_material().mu);
        match role {
            Role::Sled if nsc => f64::from(self.friction.0),
            Role::Link(_, 9) if nsc => f64::from(self.friction.1),
            _ if nsc => own.min(self.floor_friction),
            _ => own,
        }
    }

    pub(super) fn update_friction(&mut self) {
        for index in 0..self.items.len() {
            let friction = self.role_friction(self.items[index].role);
            if let Some(body) = self.system.body_mut(index) {
                body.material.friction = Some(friction);
            }
        }
    }

    /// `RS_Part::GetName` of part `index` in body order: the body name
    /// without `_body`, or the name of [`Self::set_name`].
    pub fn name(&self, index: usize) -> Option<&str> {
        self.items.get(index).map(|item| item.name.as_str())
    }

    /// `RS_Part::SetName`. The body keeps its name, as in C++. False, with
    /// nothing changed, for an index that is not a part or a name longer than
    /// [`MAX_NAME`].
    pub fn set_name(&mut self, index: usize, name: &str) -> bool {
        match self.items.get_mut(index) {
            Some(item) if name.len() <= MAX_NAME => {
                item.name = name.into();
                true
            }
            _ => false,
        }
    }

    /// `RS_Part::SetVisualizationType` of part `index`: no shapes, the mesh
    /// of the part, or for the other types its collision shapes. False for an
    /// index that is not a part.
    pub fn set_visualization_type(&mut self, index: usize, visual: VisualizationType) -> bool {
        let item = self.items.get_mut(index);
        item.map(|item| item.visual = visual).is_some()
    }

    fn visualize(&mut self, visual: VisualizationType, select: impl Fn(Role) -> bool) {
        for item in self.items.iter_mut().filter(|item| select(item.role)) {
            item.visual = visual;
        }
    }

    /// `SetVisualizationTypeChassis`.
    pub fn set_visualization_type_chassis(&mut self, visual: VisualizationType) {
        self.visualize(visual, |role| role == Role::Chassis);
    }

    /// `SetVisualizationTypeSled`; without a sled nothing changes.
    pub fn set_visualization_type_sled(&mut self, visual: VisualizationType) {
        self.visualize(visual, |role| role == Role::Sled);
    }

    /// `SetVisualizationTypeLimbs`: every link of the four limbs, wheels included.
    pub fn set_visualization_type_limbs(&mut self, visual: VisualizationType) {
        self.visualize(visual, |role| matches!(role, Role::Link(..)));
    }

    /// `SetVisualizationTypeLimb`: every link of `limb`, its wheel included.
    pub fn set_visualization_type_limb(&mut self, limb: Limb, visual: VisualizationType) {
        self.visualize(visual, |role| matches!(role, Role::Link(l, _) if l == limb));
    }

    /// `SetVisualizationTypeWheels`: the four wheels and the direct-drive
    /// wheels. The compiled function has no statement left
    /// (`RoboSimian.cpp:556`), so with [`Self::set_compiled_quirks`] nothing changes.
    pub fn set_visualization_type_wheels(&mut self, visual: VisualizationType) {
        if !self.compiled_quirks {
            self.visualize(visual, |role| {
                matches!(role, Role::Link(_, 9) | Role::DirectDrive)
            });
        }
    }

    /// The shapes of `AddVisualizationAssets` in body order, with the color of the part.
    pub fn visual_shapes(&self) -> Vec<PartShape> {
        let mut shapes = Vec::new();
        for (index, item) in self.items.iter().enumerate() {
            let Look(mesh, offset, [r, g, b]) = item.role.look();
            let forms = match item.visual {
                VisualizationType::None => Vec::new(),
                VisualizationType::Mesh => {
                    let form = ShapeForm::Mesh {
                        file: format!("robot/robosimian/obj/{mesh}.obj"),
                        sweep_radius: 0.,
                    };
                    let at = Vec3::new(offset, 0., 0.);
                    vec![(form, Frame::new(at, Quat::IDENTITY))]
                }
                _ => item.role.shapes(),
            };
            shapes.extend(forms.into_iter().map(|(form, frame)| {
                let form = match form {
                    ShapeForm::Hull { file } => ShapeForm::Mesh {
                        file,
                        sweep_radius: 0.,
                    },
                    form => form,
                };
                PartShape::new(index, form, frame).colored(Color { r, g, b })
            }));
        }
        shapes
    }

    /// The shapes of `AddCollisionShapes` in body order, of the enabled and the disabled parts.
    pub fn collision_shapes(&self) -> Vec<PartShape> {
        let parts = self.items.iter().enumerate();
        parts
            .flat_map(|(index, item)| {
                let shapes = item.role.shapes().into_iter();
                shapes.map(move |(form, frame)| PartShape::new(index, form, frame))
            })
            .collect()
    }

    /// Family, family mask and collision flag of each part with a collision
    /// shape: part index, `GetFamily`, `GetFamilyMask`, `IsCollisionEnabled`.
    pub fn collision_filters(&self) -> Vec<(usize, u8, u16, bool)> {
        let parts = self.items.iter().zip(self.system.bodies()).enumerate();
        parts
            .filter(|(_, (item, _))| !item.role.shapes().is_empty())
            .map(|(index, (_, body))| (index, body.family, body.mask, body.collide))
            .collect()
    }

    /// Collision hull of the sled from the text of `robosim_sled_coll.obj`.
    /// The sled makes no contact before this call. False, with nothing
    /// changed, without a sled, on a floor or for text whose vertices span no volume.
    pub fn set_sled_mesh(&mut self, text: &str) -> bool {
        ConnectedAsset::from_obj(text, false, false)
            .is_ok_and(|asset| self.set_sled_hull(asset.mesh.vertices().to_vec()))
    }

    pub(super) fn set_sled_hull(&mut self, vertices: Vec<Vec3>) -> bool {
        let smooth = self.system.smc().is_some();
        let hull = || {
            let hull = HullPoints::new(vertices)?.bullet_mesh()?;
            let one = Vec3::new(1., 1., 1.);
            let mut body = Body::from_local_inertia(1., Frame::IDENTITY, one, Vec3::ZERO).ok()?;
            // Both contact methods must accept the hull.
            set_hull(&mut body, &hull, !smooth)?;
            set_hull(&mut body, &hull, smooth)?;
            Some((hull, body))
        };
        let floor = self.system.bodies().len() > self.items.len();
        let (Some(part), false, Some((hull, body))) = (self.layout.sled, floor, hull()) else {
            return false;
        };
        let index = match &self.shapes.sled {
            Some(sled) => {
                let index = sled.index;
                if let Some(old) = self.shapes.system.body_mut(index) {
                    old.mesh = body.mesh;
                }
                index
            }
            None => {
                let owner = &self.system.bodies()[part];
                let model = (owner.family, owner.mask);
                self.shapes.push(part, Frame::IDENTITY, body, model);
                self.shapes.owners.len() - 1
            }
        };
        self.shapes.sled = Some(SledHull {
            index,
            hull,
            manifold: ContactManifold::default(),
        });
        true
    }

    /// `RoboSimian::EnableCollision(flags)` with a combination of
    /// [`CollisionFlags`]. At first the sled and the wheels collide. A
    /// direct-drive wheel is in no group and keeps its state.
    pub fn enable_collision(&mut self, flags: u32) {
        for index in 0..self.items.len() {
            let flag = self.items[index].role.flag();
            if flag != 0 {
                self.enable_part(index, flags & flag != 0);
            }
        }
    }

    pub(super) fn enable_part(&mut self, index: usize, state: bool) {
        if let Some(body) = self.system.body_mut(index) {
            body.collide = state;
        }
    }

    /// `RS_Limb::SetCollideLinks`: the links of `limb` but its wheel, off at first.
    pub fn set_collide_links(&mut self, limb: Limb, state: bool) {
        let first = self.limb_first_body(limb);
        for index in first..first + 9 {
            self.enable_part(index, state);
        }
    }

    /// `RS_Limb::SetCollideWheel`: the wheel of `limb`, on at first.
    pub fn set_collide_wheel(&mut self, limb: Limb, state: bool) {
        self.enable_part(self.wheel_body(limb), state);
    }

    /// Replaces the non-smooth contacts by those of a default `ChSystemSMC`,
    /// as `ChContactMethod::SMC` in the constructor does. The shapes lose
    /// their envelope and every part takes friction 0.8 and the elasticity of
    /// [`super::default_contact_material`]. Rejects a robot that has a floor and changes nothing.
    pub fn use_smooth_contacts(&mut self) -> bool {
        if self.system.bodies().len() > self.items.len()
            || !self.system.set_smc(Some(Smc::default()))
        {
            return false;
        }
        self.shapes.smooth = true;
        for index in 0..self.items.len() {
            if let Some(body) = self.system.body_mut(index) {
                body.hertz_material = self.elasticity;
            }
        }
        for index in 0..self.shapes.owners.len() {
            if let Some(body) = self.shapes.system.body_mut(index) {
                shape_settings(body, true);
            }
        }
        if let Some(sled) = &self.shapes.sled {
            if let Some(body) = self.shapes.system.body_mut(sled.index) {
                // `set_sled_mesh` has tried this hull.
                set_hull(body, &sled.hull, true);
            }
        }
        self.update_friction();
        true
    }

    /// Adds a fixed floor, a box of 20 m x 20 m x 1 m below the chassis whose
    /// top is at the world height `height`. A smooth contact takes the
    /// smaller friction and the floor the elasticity of a default `ChContactMaterialSMC`. Under non-smooth contacts the sled and the wheels keep the
    /// friction of [`Self::set_friction_coefficients`] whatever the friction of the floor
    /// is, as the `ContactMaterial` callback of the C++ sets it, and the solver becomes
    /// `ChSolverBB` on the joint and contact rows, see [`Self::set_solver_iterations`]. Rejects
    /// a second floor, a height that is not finite or an invalid material and changes nothing.
    pub fn add_floor(&mut self, height: f64, material: Material) -> bool {
        let smooth = self.system.smc().is_some();
        let under = self.system.bodies()[0].position;
        if self.system.bodies().len() > self.items.len() {
            return false;
        }
        let Some(mut floor) = contact::robot_floor(Vec3::Z, under, height, material) else {
            return false;
        };
        floor.collide = true;
        let model = (floor.family, floor.mask);
        let part = self.items.len();
        self.shapes
            .push(part, Frame::IDENTITY, floor.clone(), model);
        // The body itself has no shape, as the parts.
        let bare = Body::from_local_inertia(floor.mass(), floor.frame(), floor.inertia, Vec3::ZERO);
        let Ok(mut floor) = bare else {
            return false;
        };
        floor.fixed = true;
        floor.collide = true;
        floor.material = material;
        if smooth {
            floor.hertz_material.poisson = ELASTICITY.poisson;
        } else {
            // The floor takes the largest friction, so the smaller value of a pair is that
            // of the part; the chassis and the links take the given one.
            self.floor_friction = material.friction.unwrap_or(f64::INFINITY);
            self.update_friction();
            floor.material = Material {
                friction: Some(f64::MAX),
                restitution: Some(0.),
                ..material
            };
            self.system.joint_solver = Solver::ChronoBb;
        }
        self.system.add_body(floor);
        true
    }

    /// Iterations of `ChSolverBB` with non-smooth contacts, 1 to 4096. False, with nothing
    /// changed, for another number.
    pub fn set_solver_iterations(&mut self, iterations: usize) -> bool {
        let mut settings = self.system.bb_contact_settings();
        settings.max_iterations = iterations;
        self.system.set_bb_contact_settings(settings)
    }

    /// Contacts at the current state, grouped by body pair. `None` when the detection fails.
    pub fn contacts(&self) -> Option<Vec<ContactPair>> {
        let hits = self.shapes.clone().detect(self.system.bodies())?;
        Some(contact::pairs(&hits))
    }

    /// `ReportContacts`: the two part names (body names) of each contact point in
    /// penetration that involves the robot, `other` for a body outside it. `None` when
    /// the detection fails.
    pub fn report_contacts(&self) -> Option<Vec<[String; 2]>> {
        let names = &self.names;
        let name = |i: usize| names.get(i).cloned().unwrap_or_else(|| "other".into());
        let hits = self.shapes.clone().detect(self.system.bodies())?;
        Some(
            hits.iter()
                .filter(|hit| hit.contact.depth < 0. && hit.a.min(hit.b) < names.len())
                .map(|hit| [name(hit.a), name(hit.b)])
                .collect(),
        )
    }

    /// Adds an `RS_WheelDD`, a direct-drive wheel of 3.4925 kg on a revolute
    /// joint about its Z axis, at `position` in m and roll-pitch-yaw `rpy` in rad in the
    /// current reference frame of the chassis. The robot of the C++ class does not use this
    /// part. Its body follows the others and it collides, but not with the chassis and the
    /// sled. Returns the body index. Rejects a pose that is not finite, a long name, a robot
    /// that has a floor and more than two such wheels, and changes nothing.
    pub fn add_direct_drive_wheel(
        &mut self,
        name: &str,
        position: Vec3,
        rpy: Vec3,
    ) -> Result<usize, RoboSimianError> {
        if !(position.is_finite() && rpy.is_finite()) {
            return Err(RoboSimianError::Pose);
        }
        let index = self.items.len();
        let wheels = self.items.iter().filter(|i| i.role == Role::DirectDrive);
        if index != self.system.bodies().len() || wheels.count() >= 2 || name.len() > MAX_NAME {
            return Err(RoboSimianError::Assembly);
        }
        let mut next = self.clone();
        let chassis = next.system.bodies()[0].collision_frame();
        let reference = chassis * Frame::new(position, rpy_to_quat(rpy));
        let inertia = Vec3::new(0.01, 0.01, 0.02);
        let body = part::centroidal_body(3.4925, Vec3::ZERO, inertia, Vec3::ZERO, reference)
            .ok_or(RoboSimianError::Assembly)?;
        next.parts.push(part::state(&body));
        next.names.push(format!("{name}_body"));
        next.system.add_body(body);
        let frame = joint_frame(reference, Vec3::Z).ok_or(RoboSimianError::Assembly)?;
        let row = SystemJoint::lock_revolute(0, index, frame, next.system.bodies());
        next.system
            .joints
            .push(row.ok_or(RoboSimianError::Assembly)?);
        next.joints.push(Joint {
            name: "direct_drive",
            limb: None,
            kind: JointKind::Revolute,
            first: 0,
            second: index,
            frame,
        });
        next.furnish_part(index, Role::DirectDrive, name.into())?;
        next.enable_part(index, true);
        *self = next;
        Ok(index)
    }

    /// Sets the angular velocity of the chassis in rad/s in the axes of its reference
    /// frame (`GetChassisBody()->SetAngVelLocal`). False, with nothing changed, for a vector that is not finite.
    pub fn set_chassis_angular_velocity(&mut self, velocity: Vec3) -> bool {
        let body = self.system.body_mut(0).filter(|_| velocity.is_finite());
        body.map(|b| b.angular_velocity = b.collision_frame().rotation.rotate(velocity))
            .is_some()
    }

    /// `GetWheelPos`: the position of the reference frame of the wheel of `limb` in m.
    pub fn wheel_position(&self, limb: Limb) -> Vec3 {
        let wheel = &self.system.bodies()[self.wheel_body(limb)];
        wheel.collision_frame().position
    }

    /// `GetWheelAngVelocity`: the angular velocity of the wheel of `limb` in
    /// the axes of its reference frame in rad/s.
    pub fn wheel_angular_velocity(&self, limb: Limb) -> Vec3 {
        let wheel = &self.system.bodies()[self.wheel_body(limb)];
        let rotation = wheel.collision_frame().rotation;
        rotation.conjugate().rotate(wheel.angular_velocity)
    }

    /// `RS_Limb::GetMotorTorques`: the reaction torque of the eight motors
    /// of `limb` in N m in the last step, zero before the first step.
    /// `GetMotorTorque` adds the moment of the joint force about the position error of the
    /// joint, which is zero without error and reaches 2.8e-6 N m in the driven flight.
    pub fn motor_torques(&self, limb: Limb) -> [f64; 8] {
        self.drives[limb as usize]
            .map(|joint| -self.system.drive_reaction(joint).unwrap_or(0.) + 0.)
    }

    /// `RS_Limb::GetMotorTorque` of motor `name`, `joint1` to `joint8`.
    /// `None` for another name, for which the C++ returns zero.
    pub fn motor_torque(&self, limb: Limb, name: &str) -> Option<f64> {
        super::motor_index(name).map(|motor| self.motor_torques(limb)[motor])
    }

    /// `SetOutputDirectory`: directory and file prefix of [`Self::output_paths`],
    /// an empty directory and `results` at first. False, with nothing
    /// changed, for a text longer than [`MAX_NAME`].
    pub fn set_output_directory(&mut self, directory: &str, root: &str) -> bool {
        (directory.len() <= MAX_NAME && root.len() <= MAX_NAME) && {
            self.output = (directory.into(), root.into());
            true
        }
    }

    /// The files that `Initialize` opens, `DIR/ROOT_limb0.dat` to `DIR/ROOT_limb3.dat`.
    pub fn output_paths(&self) -> [String; 4] {
        let (directory, root) = &self.output;
        std::array::from_fn(|i| format!("{directory}/{root}_limb{i}.dat"))
    }

    /// `Output`: the line of each limb file with its newline. It holds the
    /// time, then for the eight motors the angles, speeds, torques, and the
    /// values and rates of the motor functions. The caller appends the
    /// lines to [`Self::output_paths`]. `None` when a body state is not finite.
    pub fn output(&self) -> Option<[String; 4]> {
        let mut lines: [String; 4] = Default::default();
        for (line, limb) in lines.iter_mut().zip(Limb::ALL) {
            let functions = self.motor_actuations(limb);
            let mut values = vec![self.time()];
            values.extend(self.motor_angles(limb));
            values.extend(self.motor_omegas(limb)?);
            values.extend(self.motor_torques(limb));
            values.extend(functions.map(|f| f[0]));
            values.extend(functions.map(|f| f[1]));
            let words: Vec<_> = values.iter().map(|&v| scientific_point(v, 7)).collect();
            *line = words.join("  ") + "\n";
        }
        Some(lines)
    }

    /// The `RS_DriverCallback` of the robot: the chassis position and the time of the
    /// last start of the cycle phase in [`Self::step`], zero before one.
    pub fn progress(&self) -> DriverCallback {
        self.progress
    }

    /// Phase change of the driver in the last step, `None` without one.
    pub fn phase_change(&self) -> Option<(Phase, Phase)> {
        self.change
    }
}

// Envelope and margin of a shape under the contact method.
fn shape_settings(shape: &mut Body, smooth: bool) {
    let (envelope, margin) = if smooth {
        (0., SMOOTH_MARGIN)
    } else {
        (contact::ENVELOPE, contact::MARGIN)
    };
    shape.collision_envelope = envelope;
    shape.set_safe_margin(margin);
}

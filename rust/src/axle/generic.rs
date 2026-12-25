//! GenericWheeledSuspension assemblies with named rigid bodies. The JSON reader
//! expands mirrored parts and resolves their connections before installation.
use super::{connect, positive, JointType, LinkShape, Mount, PivotSpec, Spindle, Upright};
use crate::{
    coupled::Couplings,
    joints::{Joint, Rotation},
    loads::{Bushing, Matrix6},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    tsda::ForceLaw,
};

mod json;
mod primaxx;

#[cfg(test)]
mod tests;

/// GenericWheeledSuspension IDs follow file order, left then right for a
/// mirrored part. PRIMAXX lists shared bodies first, then each side in turn.
/// Each vector contains a contiguous range in the corresponding system.
#[derive(Clone, Debug, PartialEq)]
pub struct GenericAxle {
    pub spindles: [usize; 2],
    pub hubs: [usize; 2],
    pub shafts: [usize; 2],
    pub couplings: [usize; 2],
    pub track: f64,
    /// Body IDs for the ends of an optional antiroll bar.
    pub antiroll: Option<[usize; 2]>,
    /// Named suspension bodies, excluding the two spindles.
    pub bodies: Vec<usize>,
    /// Name and side (0 left, 1 right, 2 unmirrored) of each entry of `bodies`, as the keys of
    /// ChGenericWheeledSuspension. The parts of a PRIMAXX have empty names, here and in the lists below.
    pub body_names: Vec<(String, usize)>,
    /// Named kinematic joints, excluding distance constraints and spindle revolutes.
    pub joints: Vec<usize>,
    pub joint_names: Vec<(String, usize)>,
    /// Joints with Bushing Data, queried with [System::bushing].
    pub bushings: Vec<usize>,
    pub bushing_names: Vec<(String, usize)>,
    pub distances: Vec<usize>,
    pub distance_names: Vec<(String, usize)>,
    /// Translational elements queried with [System::spring_state].
    pub springs: Vec<usize>,
    /// Name and side (0 left, 1 right, 2 unmirrored) of each element of
    /// `springs`, as the TSDA keys of ChGenericWheeledSuspension.
    pub spring_names: Vec<(String, usize)>,
    /// HendricksonPRIMAXX or GenericWheeledSuspension.
    pub template: super::Template,
    /// IsSteerable and IsIndependent of the file.
    pub steerable: bool,
    pub independent: bool,
    /// Rotational elements queried with [System::torsion].
    pub torsions: Vec<usize>,
    pub torsion_names: Vec<(String, usize)>,
}

/// Geometry and connections of a generic suspension in the chassis-aligned
/// suspension frame. The body indices in a parsed definition are local to it.
///
/// Each mirrored definition describes the left side. The right side reflects
/// local Y before mounting. For rotational springs this preserves Chrono's
/// special axis transform `(x,y,z) -> (-x,0,-z)`. A purely lateral axis
/// therefore becomes world +X on the right, as in the UAZ replica.
#[derive(Clone, Debug, PartialEq)]
pub struct GenericSpec {
    /// HendricksonPRIMAXX or GenericWheeledSuspension.
    pub template: super::Template,
    pub spindle: Spindle,
    pub axle_inertia: f64,
    pub steerable: bool,
    pub independent: bool,
    /// Wheel alignment angles in radians.
    pub toe: f64,
    pub camber: f64,
    attachments: [Target; 2],
    antiroll: Option<[usize; 2]>,
    bodies: Vec<Component>,
    joints: Vec<Connection<Pivot>>,
    distances: Vec<Connection<[Vec3; 2]>>,
    springs: Vec<Connection<Spring>>,
    torsions: Vec<Connection<Torsion>>,
    /// The rigid parts of a converted template under their getter names (HendricksonPRIMAXX::getAxlehousingMass
    /// is part "Axlehousing"), with whether the template has a COM getter for it.
    parts: Vec<(&'static str, Upright, bool)>,
    /// The hardpoints that the shapes of a HendricksonPRIMAXX join.
    pub(super) primaxx: Option<super::shapes::PrimaxxPoints>,
    /// The tie rod body of a HendricksonPRIMAXX (UseTierodBodies); None for a distance constraint.
    pub(in crate::axle) tierod_body: Option<super::TierodSpec>,
    /// The "Bushing Data" of that tie rod body (HendricksonPRIMAXX::getTierodBushingData).
    pub(in crate::axle) tierod_bushing: Option<PivotSpec>,
}

impl GenericSpec {
    /// The named rigid parts of a converted template: name, body and whether its COM has a getter.
    pub(in crate::axle) fn parts(&self) -> &[(&'static str, Upright, bool)] {
        &self.parts
    }

    /// The visualization primitives of each named body, in the axes of the installed body.
    pub(super) fn body_shapes(&self) -> impl Iterator<Item = &[Primitive]> {
        self.bodies.iter().map(|b| &b.shapes[..])
    }

    /// The shape drawn along each spring-damper.
    pub(super) fn spring_shapes(&self) -> impl Iterator<Item = Option<LinkShape>> + '_ {
        self.springs.iter().map(|s| s.element.shape)
    }

    /// The force law of the first spring-damper of this name.
    pub(in crate::axle) fn spring_law(&self, name: &str) -> Option<&ForceLaw> {
        self.springs
            .iter()
            .map(|s| &s.element)
            .find(|s| s.name == name)
            .map(|s| &s.law)
    }
}

#[derive(Clone, Debug, PartialEq)]
struct Component {
    key: (String, usize),
    frame: Frame,
    mass: f64,
    inertia: Vec3,
    shapes: Vec<Primitive>,
}

/// A visualization primitive in the axes of its component.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Primitive {
    Sphere { center: Vec3, radius: f64 },
    Box { frame: Frame, size: Vec3 },
    Cylinder { ends: [Vec3; 2], radius: f64 },
}

/// A joint definition: type, frame and optional compliance.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Pivot {
    kind: Kind,
    frame: Frame,
    bushing: Option<PivotSpec>,
    /// The rotation of `frame` is in the world axes (QUNIT in a template), not in the suspension axes.
    world_axes: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Target {
    Chassis,
    Steering,
    SteeringOrChassis,
    /// The balancer beam of a side, 0 left or 1 right.
    Subchassis(usize),
    Body(usize),
}

#[derive(Clone, Debug, PartialEq)]
struct Connection<T> {
    /// Name and side (0 left, 1 right, 2 unmirrored).
    key: (String, usize),
    ends: [Target; 2],
    element: T,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    Lock,
    Revolute,
    Spherical,
    Universal,
    Prismatic,
    Cylindrical,
    PointLine,
    PointPlane,
}

impl Kind {
    /// The diagonals of ChJoint::CreateBushing, from the linear, rotational and free rotational value. None for the
    /// sliding joints, which Chrono refuses.
    fn bushing(self, values: [f64; 3]) -> Option<Matrix6> {
        let kind = match self {
            Self::Lock => JointType::Lock,
            Self::Spherical => JointType::Spherical,
            Self::Revolute => JointType::Revolute,
            Self::Universal => JointType::Universal,
            _ => return None,
        };
        Some(kind.bushing_matrix(values))
    }

    fn joint(self, [a, b]: [usize; 2], frame: Frame, bodies: &[Body]) -> Option<Joint> {
        let p = frame.position;
        let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| frame.rotation.rotate(v));
        match self {
            Self::Lock => {
                // A generic lock specifies its own point, unlike Joint::weld.
                let mut joint = Joint::spherical(a, b, p, bodies)?;
                let Joint::Anchored { rotation, .. } = &mut joint else {
                    return None;
                };
                *rotation = Rotation::Locked(
                    bodies[a].frame().rotation.conjugate() * bodies[b].frame().rotation,
                );
                Some(joint)
            }
            Self::Revolute => Joint::revolute(a, b, p, z, bodies),
            Self::Spherical => Joint::spherical(a, b, p, bodies),
            Self::Universal => Joint::universal(a, b, p, x, y, bodies),
            // ChLinkLock evaluates the first marker in the second marker's
            // frame. Rust's sliding guides follow the first argument.
            Self::Prismatic => Joint::prismatic(b, a, p, z, bodies),
            Self::Cylindrical => Joint::cylindrical(b, a, p, z, bodies),
            Self::PointLine => Joint::point_line(b, a, p, x, bodies),
            Self::PointPlane => Joint::point_plane(b, a, p, z, bodies),
        }
    }
}

fn keys<T>(connections: &[Connection<T>]) -> Vec<(String, usize)> {
    connections.iter().map(|c| c.key.clone()).collect()
}

#[derive(Clone, Debug, PartialEq)]
struct Spring {
    /// TSDA name and side (0 left, 1 right, 2 unmirrored).
    name: String,
    side: usize,
    points: [Vec3; 2],
    law: ForceLaw,
    auto_length: bool,
    shape: Option<LinkShape>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Torsion {
    axis: Vec3,
    stiffness: f64,
    damping: f64,
    preload: f64,
}

impl GenericSpec {
    /// Whether a bar has a named attachment on each side.
    pub fn supports_antiroll(&self) -> bool {
        self.independent && self.antiroll.is_some()
    }

    fn has_endpoint(&self, target: Target) -> bool {
        self.joints.iter().any(|c| c.ends.contains(&target))
            || self.distances.iter().any(|c| c.ends.contains(&target))
            || self.springs.iter().any(|c| c.ends.contains(&target))
            || self.torsions.iter().any(|c| c.ends.contains(&target))
    }

    /// Whether an installed steering link can attach to this suspension.
    pub fn supports_steering(&self) -> bool {
        self.steerable && (self.requires_steering() || self.has_endpoint(Target::SteeringOrChassis))
    }

    /// A named Steering endpoint must resolve to an installed steering link.
    pub fn requires_steering(&self) -> bool {
        self.has_endpoint(Target::Steering)
    }

    /// Whether an element hangs from the beams of a subchassis.
    pub fn requires_subchassis(&self) -> bool {
        self.has_endpoint(Target::Subchassis(0)) || self.has_endpoint(Target::Subchassis(1))
    }

    /// The private connection graph is validated when read. Recheck the
    /// adjustable spindle and suspension parameters before installation.
    pub fn valid(&self) -> bool {
        self.spindle.valid()
            && positive(&[self.axle_inertia])
            && self.toe.is_finite()
            && self.camber.is_finite()
            && (self.independent || self.antiroll.is_none())
            && (self.steerable || !self.requires_steering())
    }

    /// Install at a chassis-local origin. Supply spindle speeds about local
    /// +Y in rad/s. A failed attachment leaves all three systems unchanged.
    #[allow(clippy::too_many_arguments)]
    pub fn install(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        location: Vec3,
        spin: [f64; 2],
        steering: Option<usize>,
    ) -> Option<GenericAxle> {
        self.install_on(
            (world, train, couplings),
            chassis,
            location,
            spin,
            steering,
            None,
        )
    }

    /// [Self::install] with the left and right beams of a balancer for the elements that name "Subchassis". An
    /// unmirrored element takes the right beam, as compiled. None without beams if the file needs them.
    pub fn install_on(
        &self,
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        chassis: usize,
        location: Vec3,
        spin: [f64; 2],
        steering: Option<usize>,
        subchassis: Option<[usize; 2]>,
    ) -> Option<GenericAxle> {
        if !self.valid()
            || !location.is_finite()
            || !spin.into_iter().all(f64::is_finite)
            || (steering.is_some() && !self.supports_steering())
        {
            return None;
        }
        let base = world.body(chassis)?;
        base.validate().ok()?;
        if let Some(link) = steering {
            world.body(link)?.validate().ok()?;
        } else if self.requires_steering() {
            return None;
        }
        for id in subchassis.into_iter().flatten() {
            world.body(id)?.validate().ok()?;
        }
        if subchassis.is_none() && self.requires_subchassis() {
            return None;
        }
        let mount = Mount {
            base,
            location,
            spindle: self.spindle,
            axle_inertia: self.axle_inertia,
        };
        let origin = Frame::new(base.point_to_world(location), base.frame().rotation);
        let mut trial = world.clone();
        let mut bodies = Vec::with_capacity(self.bodies.len());
        for part in &self.bodies {
            let mut body = mount.component(part.mass, part.inertia, part.frame.position)?;
            body.orientation = origin.rotation * part.frame.rotation;
            body.validate().ok()?;
            bodies.push(trial.add_body(body));
        }
        let resolve = |target| match target {
            Target::Chassis => Some(chassis),
            Target::Steering => steering,
            Target::SteeringOrChassis => Some(steering.unwrap_or(chassis)),
            Target::Subchassis(side) => subchassis.map(|beams| beams[side]),
            Target::Body(i) => bodies.get(i).copied(),
        };
        let pair = |[a, b]: [Target; 2]| Some([resolve(a)?, resolve(b)?]);
        let antiroll = self.antiroll.map(|indices| indices.map(|i| bodies[i]));
        let (mut joints, mut joint_names) = (Vec::new(), Vec::new());
        let (mut bushings, mut bushing_names) = (Vec::new(), Vec::new());
        for connection in &self.joints {
            let pivot = connection.element;
            let [a, b] = pair(connection.ends)?;
            let mut frame = origin * pivot.frame;
            if pivot.world_axes {
                frame.rotation = pivot.frame.rotation;
            }
            if let Some(data) = pivot.bushing {
                let bushing = Bushing::new(
                    a,
                    b,
                    frame,
                    pivot.kind.bushing(data.stiffness)?,
                    pivot.kind.bushing(data.damping)?,
                    trial.bodies(),
                )?;
                bushings.push(trial.add_bushing(bushing)?);
                bushing_names.push(connection.key.clone());
            } else {
                let joint = pivot.kind.joint([a, b], frame, trial.bodies())?;
                joints.push(trial.joints.len());
                joint_names.push(connection.key.clone());
                trial.joints.push(joint);
            }
        }
        let mut distances = Vec::with_capacity(self.distances.len());
        for connection in &self.distances {
            let [a, b] = pair(connection.ends)?;
            distances.push(mount.rod(&mut trial, a, b, 1., connection.element)?);
        }

        let mut hub = |i: usize, side: f64| {
            let support = resolve(self.attachments[i])?;
            let orientation = origin.rotation
                * Quat::from_axis_angle(Vec3::Z, -side * self.toe)
                * Quat::from_axis_angle(Vec3::X, -side * self.camber);
            mount.add_hub(&mut trial, support, side, orientation, spin[i], -1.)
        };
        let hubs = [hub(0, 1.)?, hub(1, -1.)?];

        let mut springs = Vec::with_capacity(self.springs.len());
        for connection in &self.springs {
            let [a, b] = pair(connection.ends)?;
            let spring = &connection.element;
            // Point1 and Point2 are suspension hardpoints, even when an
            // endpoint belongs to a rotated body or the steering subsystem.
            let [p, q] = spring.points.map(|v| origin.transform_point(v));
            let mut law = spring.law.clone();
            if spring.auto_length {
                law.rest_length = (p - q).norm();
            }
            let local_a = trial.body(a)?.point_to_local(p);
            let local_b = trial.body(b)?.point_to_local(q);
            let id = trial
                .add_tsda_allowing_overlap(a, b, local_a, local_b, law)
                .ok()?;
            if trial.spring_state(id)?.length <= 0. {
                return None;
            }
            springs.push(id);
        }
        let mut torsions = Vec::with_capacity(self.torsions.len());
        for connection in &self.torsions {
            let [a, b] = pair(connection.ends)?;
            let t = connection.element;
            // SetFromAxisX normalizes in world space. For the zero vector
            // produced by Chrono's mirrored UAZ leaf axes this selects world X.
            let axis = origin.rotation.rotate(t.axis).normalized();
            torsions.push(trial.add_suspension_rsda(
                a,
                b,
                axis,
                t.stiffness,
                t.damping,
                t.preload,
            )?);
        }
        *world = trial;
        let (shafts, couplings) = connect(hubs, train, couplings);
        Some(GenericAxle {
            spindles: hubs.map(|h| h.spindle),
            hubs: hubs.map(|h| h.joint),
            shafts,
            couplings,
            track: 2. * self.spindle.com.y,
            antiroll,
            bodies,
            body_names: self.bodies.iter().map(|b| b.key.clone()).collect(),
            joints,
            joint_names,
            bushings,
            bushing_names,
            distances,
            distance_names: keys(&self.distances),
            spring_names: self
                .springs
                .iter()
                .map(|c| (c.element.name.clone(), c.element.side))
                .collect(),
            springs,
            torsions,
            torsion_names: keys(&self.torsions),
            template: self.template,
            steerable: self.steerable,
            independent: self.independent,
        })
    }
}

//! Connect a second chassis at the mounting points of both parts.
use super::{valid, Chassis, ChassisSpec};
use crate::{
    drive::Drive,
    joints::Joint,
    math::{Frame, Quat, Vec3},
    physics::System,
    vehicle_json::Object,
};
use std::f64::consts::FRAC_PI_2;

/// Connector models in src/chrono_vehicle/chassis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ConnectorSpec {
    /// Spherical trailer hitch.
    Hitch,
    /// A universal joint permits pitch and yaw.
    FifthWheel,
    /// Relative roll with stiffness in N·m/rad and damping equal to stiffness / 100.
    Torsion { stiffness: f64 },
    /// Prescribed yaw with the maximum steering angle in radians.
    Articulated { max_angle: f64 },
}

/// Rear chassis and connection IDs to retain alongside the system checkpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConnectedChassis {
    pub chassis: Chassis,
    pub joint: usize,
    /// Use with [crate::steering::set_steering] for an articulated connector.
    pub actuator: Option<usize>,
}

impl ConnectorSpec {
    /// Parse a Chrono ChassisConnector definition, converting degrees to radians.
    pub fn from_json(text: &str) -> Option<Self> {
        let root = Object::parse_vehicle(text)?;
        let ("ChassisConnector", template) = root.part()? else {
            return None;
        };
        let spec = match template {
            "ChassisConnectorHitch" => Self::Hitch,
            "ChassisConnectorFifthWheel" => Self::FifthWheel,
            "ChassisConnectorTorsion" => Self::Torsion {
                stiffness: root.number("Torsional Stiffness")?,
            },
            "ChassisConnectorArticulated" => Self::Articulated {
                max_angle: root.number("Maximum Steering Angle (deg)")?.to_radians(),
            },
            _ => return None,
        };
        spec.valid().then_some(spec)
    }

    fn valid(self) -> bool {
        match self {
            Self::Hitch | Self::FifthWheel => true,
            Self::Torsion { stiffness } => stiffness.is_finite() && stiffness > 0.,
            Self::Articulated { max_angle } => max_angle > 0. && max_angle < std::f64::consts::PI,
        }
    }
}

impl ChassisSpec {
    /// Install a rear chassis with coincident connectors, parallel reference
    /// frames and zero initial relative motion. The rear body is dynamic even
    /// on a fixed parent. Any rear contact geometry must be resolved first.
    /// The world is unchanged on failure.
    pub fn attach(
        &self,
        world: &mut System,
        parent: &Chassis,
        connector: ConnectorSpec,
    ) -> Option<ConnectedChassis> {
        if !connector.valid() || !valid(parent.reference) || !parent.rear.is_finite() {
            return None;
        }
        let a = parent.body;
        let base = world.body(a)?;
        base.validate().ok()?;
        let point = base.frame().transform_point(parent.rear);
        let rotation = parent.reference_frame(world)?.rotation;
        let frame = Frame::new(point - rotation.rotate(self.front?), rotation);

        let mut trial = world.clone();
        let chassis = self.install(&mut trial, frame, 0., false)?;
        let b = chassis.body;
        if !base.fixed {
            let rear = trial.body_mut(b)?;
            rear.velocity = base.velocity_at(rear.position);
            rear.angular_velocity = base.angular_velocity;
            rear.validate().ok()?;
        }

        let z = rotation.rotate(Vec3::Z);
        let joint = trial.joints.len();
        let mut actuator = None;
        let constraint = match connector {
            // ChLinkLockSpherical (ChChassisConnectorHitch.cpp:44-46) and ChLinkLockRevolute (ChChassisConnectorTorsion.cpp:46-51).
            ConnectorSpec::Hitch => Joint::lock_spherical(a, b, point, trial.bodies())?,
            ConnectorSpec::FifthWheel => {
                Joint::universal(a, b, point, z, rotation.rotate(Vec3::Y), trial.bodies())?
            }
            ConnectorSpec::Torsion { stiffness } => {
                let x = rotation.rotate(Vec3::X);
                trial
                    .add_torsion(a, b, x, stiffness, stiffness / 100., 0.)
                    .ok()?;
                let frame = Frame::new(point, rotation * Quat::from_axis_angle(Vec3::Y, FRAC_PI_2));
                Joint::lock_revolute(a, b, frame, trial.bodies())?
            }
            // The motor of ChChassisConnectorArticulated has the rear chassis as body 1 and the front chassis as body 2, whose
            // axes carry the position rows.
            ConnectorSpec::Articulated { .. } => {
                Joint::lock_revolute(b, a, Frame::new(point, rotation), trial.bodies())?
            }
        };
        trial.joints.push(constraint);
        if let ConnectorSpec::Articulated { max_angle } = connector {
            // Positive steering rotates the rear clockwise relative to the front.
            let motor = Drive::angular_constant(a, b, z, -max_angle, trial.bodies())?;
            actuator = Some(trial.joints.len());
            trial.joints.push(Joint::Drive(motor));
        }
        *world = trial;
        Some(ConnectedChassis {
            chassis,
            joint,
            actuator,
        })
    }
}

//! Panhard rods in ChPushPipeAxle and ChRigidPanhardAxle, including their
//! steered counterparts. The rod is a massive body with two spherical joints.
use crate::{
    axle::{lock_hinge, mirror, positive, Mount, TierodSpec},
    joints::Joint,
    math::Vec3,
    physics::System,
    vehicle_json::Object,
};

/// Chassis and axle attachments are signed suspension coordinates in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PanhardSpec {
    pub rod: TierodSpec,
    pub chassis: Vec3,
    pub axle: Vec3,
    pub support: PanhardSupport,
}

/// Longitudinal location of a tube held laterally by a Panhard rod.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PanhardSupport {
    /// Spherical connection at the chassis end of the push pipe.
    PushPipe {
        pivot: Vec3,
        /// Vertical offset for visualization only.
        portal_offset: f64,
    },
    /// A planar guide at the tube center and a built-in anti-roll bar.
    /// The two hardpoints refer to the left arm. The right arm is mirrored.
    Planar {
        arm: TierodSpec,
        chassis: Vec3,
        axle: Vec3,
        /// Torsional stiffness and damping in N m/rad and N m s/rad.
        stiffness: f64,
        damping: f64,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Panhard {
    pub rod: usize,
    /// Spherical joint IDs at the chassis, then the axle tube.
    pub balls: [usize; 2],
    pub bar: Option<PanhardBar>,
}

/// Component IDs for the built-in anti-roll bar of a rigid Panhard axle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PanhardBar {
    /// Body IDs in left, right order.
    pub arms: [usize; 2],
    /// Chassis to left and left to right revolute joints.
    pub hinges: [usize; 2],
    /// Left and right point-plane joints against the axle tube.
    pub slides: [usize; 2],
}

impl PanhardSpec {
    pub(super) fn from_object(part: &Object, push_pipe: bool) -> Option<Self> {
        if part.contains("Watt Mechanism") {
            return None;
        }
        let tube = part.object("Axle Tube")?;
        let rod = part.object("Panhard Rod")?;
        let (at_chassis, at_axle, support) = if push_pipe {
            if part.contains("Anti Roll Bar")
                || !tube.only_keys(&[
                    "Mass",
                    "COM",
                    "Inertia",
                    "Radius",
                    "Portal Offset",
                    "Location Connector Chassis",
                ])
            {
                return None;
            }
            (
                "Location Connector Chassis",
                "Location Connector Axle",
                PanhardSupport::PushPipe {
                    pivot: tube.vector("Location Connector Chassis")?,
                    portal_offset: tube.number("Portal Offset")?,
                },
            )
        } else {
            let bar = part.object("Anti Roll Bar")?;
            if !tube.only_keys(&["Mass", "COM", "Inertia", "Radius"])
                || !bar.only_keys(&[
                    "Mass",
                    "Inertia",
                    "Radius",
                    "Location Chassis",
                    "Location Axle",
                    "Rotational Stiffness",
                    "Rotational Damping",
                ])
            {
                return None;
            }
            (
                "Location Chassis",
                "Location Axle",
                PanhardSupport::Planar {
                    arm: TierodSpec::from_object(bar)?,
                    chassis: bar.vector("Location Chassis")?,
                    axle: bar.vector("Location Axle")?,
                    stiffness: bar.number("Rotational Stiffness")?,
                    damping: bar.number("Rotational Damping")?,
                },
            )
        };
        if !rod.only_keys(&["Mass", "Inertia", "Radius", at_chassis, at_axle]) {
            return None;
        }
        let spec = Self {
            rod: TierodSpec::from_object(rod)?,
            chassis: rod.vector(at_chassis)?,
            axle: rod.vector(at_axle)?,
            support,
        };
        spec.valid().then_some(spec)
    }

    pub fn valid(&self) -> bool {
        let span = self.axle - self.chassis;
        if !self.rod.valid() || !span.norm().is_normal() || !span.y.is_normal() {
            return false;
        }
        match self.support {
            PanhardSupport::PushPipe {
                pivot,
                portal_offset,
            } => {
                // A rod whose axis passes through the spherical pivot does
                // not constrain the tube's rotation at the initial pose.
                portal_offset.is_finite() && (pivot - self.axle).cross(span).norm().is_normal()
            }
            PanhardSupport::Planar {
                arm,
                chassis,
                axle,
                stiffness,
                damping,
            } => {
                arm.valid()
                    && chassis.is_finite()
                    && axle.is_finite()
                    && positive(&[chassis.y, axle.y])
                    && (axle.x - chassis.x).is_normal()
                    && [stiffness, damping]
                        .iter()
                        .all(|v| v.is_finite() && *v >= 0.)
            }
        }
    }

    pub(super) fn install(
        &self,
        mount: &Mount<'_>,
        trial: &mut System,
        chassis: usize,
        tube: usize,
    ) -> Option<(usize, Panhard)> {
        let point = |p| mount.base.point_to_world(mount.location + p);
        let direction = |v| mount.base.direction_to_world(v);
        let guide = trial.joints.len();
        // ChLinkLock measures position in the second marker's frame. In
        // both planar and point-plane constraints this frame is on the tube.
        let joint = match self.support {
            PanhardSupport::PushPipe { pivot, .. } => {
                Joint::lock_spherical(tube, chassis, point(pivot), trial.bodies())?
            }
            PanhardSupport::Planar { .. } => Joint::planar(
                tube,
                chassis,
                trial.body(tube)?.position,
                direction(Vec3::X),
                trial.bodies(),
            )?,
        };
        trial.joints.push(joint);

        let center = 0.5 * (self.chassis + self.axle);
        let rod = trial.add_body(mount.component(self.rod.mass, self.rod.inertia, center)?);
        let [c, a] = [self.chassis, self.axle].map(point);
        if !(a - c).norm().is_normal() {
            return None;
        }
        let first = trial.joints.len();
        let joints = [
            Joint::lock_spherical(chassis, rod, c, trial.bodies())?,
            Joint::lock_spherical(tube, rod, a, trial.bodies())?,
        ];
        trial.joints.extend(joints);

        let bar = if let PanhardSupport::Planar {
            arm,
            chassis: pivot,
            axle,
            stiffness,
            damping,
        } = self.support
        {
            let center = mirror(pivot, 0.);
            let hinge = point(center);
            let axis = direction(-Vec3::Y);
            let normal = direction(Vec3::Z);
            let mut arms = [0; 2];
            let mut hinges = [0; 2];
            let mut slides = [0; 2];
            for (i, sign) in [1., -1.].into_iter().enumerate() {
                let com = 0.5 * (mirror(pivot, sign) + center);
                let tip = point(mirror(axle, sign));
                let body = mount.component(arm.mass, arm.inertia, com)?;
                if body.position == hinge || tip == point(mirror(pivot, sign)) {
                    return None;
                }
                arms[i] = trial.add_body(body);
                let support = if i == 0 { chassis } else { arms[0] };
                let joints = [
                    lock_hinge(support, arms[i], hinge, axis, trial.bodies())?,
                    Joint::point_plane(tube, arms[i], tip, normal, trial.bodies())?,
                ];
                hinges[i] = trial.joints.len();
                slides[i] = hinges[i] + 1;
                trial.joints.extend(joints);
            }
            trial
                .add_torsion(arms[0], arms[1], axis, stiffness, damping, 0.)
                .ok()?;
            Some(PanhardBar {
                arms,
                hinges,
                slides,
            })
        } else {
            None
        };
        Some((
            guide,
            Panhard {
                rod,
                balls: [first, first + 1],
                bar,
            },
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        axle::Spindle,
        joints::{Rotation, Solver},
        math::Quat,
        physics::Body,
    };

    macro_rules! fixture {
        ($path:literal) => {
            include_str!(concat!("../../../../data/vehicle/", $path, ".json"))
        };
    }
    const FRONT: &str = fixture!("gclass/suspension/G500_FrontAxle");
    const REAR: &str = fixture!("gclass/suspension/G500_RearAxle");
    const PUSH_FRONT: &str = fixture!("uaz/suspension/UAZBUS_FrontPushPipeAxle");
    const PUSH_REAR: &str = fixture!("uaz/suspension/UAZBUS_RearPushPipeAxle");

    // Isolate the tube's guidance so no springs or other links can mask
    // an incorrect constraint or anti-roll torque.
    fn stand(text: &str, push: bool) -> (System, usize, Panhard) {
        let part = Object::parse_suspension(text).unwrap();
        let spec = PanhardSpec::from_object(&part, push).unwrap();
        let mut base = Body::new(1000., Vec3::new(4., 0.2, 1.)).unwrap();
        base.fixed = true;
        base.orientation = Quat::from_axis_angle(Vec3::Z, 0.37);
        let mut world = System::new(Vec3::ZERO);
        world.joint_solver = Solver::BarzilaiBorwein;
        let mount = Mount {
            base: &base,
            location: Vec3::new(-1.1, 0., 0.25),
            spindle: Spindle::from_object(part.object("Spindle").unwrap()).unwrap(),
            axle_inertia: 0.4,
        };
        world.add_body(base.clone());
        let tube = world.add_body(
            mount
                .component(124., Vec3::new(22.21, 0.0775, 22.21), Vec3::ZERO)
                .unwrap(),
        );
        let (guide, ids) = spec.install(&mount, &mut world, 0, tube).unwrap();
        let rod = world.body(ids.rod).unwrap();
        let local = base.frame().inverse_transform_point(rod.position) - mount.location;
        assert!((local - (spec.chassis + spec.axle) * 0.5).norm() < 1e-12);
        assert_eq!(rod.mass(), if push { 15. } else { 10. });
        for (i, id) in ids.balls.into_iter().enumerate() {
            let Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation: Rotation::LockSpherical { .. },
            } = world.joints[id]
            else {
                panic!()
            };
            assert_eq!((a, b), ([0, tube][i], ids.rod));
            let expected = base.point_to_world(mount.location + [spec.chassis, spec.axle][i]);
            assert!((world.body(a).unwrap().point_to_world(local_a) - expected).norm() < 1e-12);
            assert!((rod.point_to_world(local_b) - expected).norm() < 1e-12);
        }
        if let PanhardSupport::PushPipe { pivot, .. } = spec.support {
            let Joint::Anchored {
                a,
                b,
                local_a,
                rotation: Rotation::LockSpherical { .. },
                ..
            } = world.joints[guide]
            else {
                panic!()
            };
            assert_eq!((a, b), (tube, 0));
            assert!((local_a - pivot).norm() < 1e-12);
            assert_eq!(ids.bar, None);
        } else {
            let Joint::Slide {
                a,
                b,
                plane: true,
                axis_a,
                axis_b: Some(_),
                ..
            } = world.joints[guide]
            else {
                panic!()
            };
            assert_eq!((a, b), (tube, 0));
            assert!((axis_a - Vec3::X).norm() < 1e-12);
            let bar = ids.bar.unwrap();
            for (arm, id) in bar.arms.into_iter().zip(bar.slides) {
                let Joint::Slide {
                    a,
                    b,
                    plane: true,
                    axis_a,
                    axis_b: None,
                    ..
                } = world.joints[id]
                else {
                    panic!()
                };
                assert_eq!((a, b), (tube, arm));
                assert!((axis_a - Vec3::Z).norm() < 1e-12);
            }
        }
        (world, tube, ids)
    }

    #[test]
    fn four_guides_preserve_signed_anchors_and_joint_frames() {
        for (text, push) in [
            (FRONT, false),
            (REAR, false),
            (PUSH_FRONT, true),
            (PUSH_REAR, true),
        ] {
            let (mut world, tube, _) = stand(text, push);
            world.body_mut(tube).unwrap().apply_force(2000. * Vec3::Z);
            world.step(0.0001).unwrap();
            let body = world.body(tube).unwrap();
            assert!(body.velocity.z > 0.);
            // The front and rear pipes pivot in opposite directions.
            let pitch = body.direction_to_local(body.angular_velocity).y;
            if push {
                assert!(pitch * if text == PUSH_FRONT { -1. } else { 1. } > 1e-4);
            } else {
                assert!(pitch.abs() < 1e-8);
            }
        }
    }

    #[test]
    fn antiroll_bar_resists_differential_travel() {
        let roll = |text: &str| {
            let (mut world, tube, ids) = stand(text, false);
            let axis = world.body(0).unwrap().direction_to_world(Vec3::X);
            let [l, r] = ids.bar.unwrap().arms;
            for _ in 0..12 {
                world.body_mut(tube).unwrap().apply_torque(1000. * axis);
                world.step(0.0005).unwrap();
            }
            let rate = |id| world.body(id).unwrap().angular_velocity;
            let relative = world.body(0).unwrap().direction_to_local(rate(l) - rate(r));
            assert!(relative.y > 0.);
            rate(tube).dot(axis)
        };
        let undamped = REAR.replace(
            "\"Rotational Damping\":           10.0",
            "\"Rotational Damping\": 0",
        );
        let free = undamped.replace("1000.0", "0.0");
        let sprung = roll(&undamped);
        assert!(roll(REAR) < sprung && sprung < roll(&free));
    }

    #[test]
    fn reject_degenerate_pivots_and_unsupported_rod_properties() {
        for (text, push) in [
            (PUSH_REAR.replace("[1, 0.0, 0.0]", "[-0.1, 0, 0]"), true),
            (PUSH_FRONT.replace("Portal Offset", "Missing"), true),
            (REAR.replace("0.5142, 0.0]", "0, 0.0]"), false),
            (REAR.replace("[0.4, 0.4, -0.05]", "[0, 0.4, -0.05]"), false),
            (FRONT.replace("1000.0", "-1.0"), false),
            (
                FRONT.replace(
                    "\"Panhard Rod\" :\n  {",
                    "\"Panhard Rod\": {\"Bushing Data\":{}, ",
                ),
                false,
            ),
        ] {
            let part = Object::parse_suspension(&text).unwrap();
            assert!(PanhardSpec::from_object(&part, push).is_none(), "{text}");
        }
    }
}

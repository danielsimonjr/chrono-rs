//! Longitudinal ball joint and three-body Watt linkage in ChDeDionAxle
//! and ChToeBarDeDionAxle.
use crate::{
    axle::{lock_hinge, positive, Mount},
    joints::Joint,
    math::Vec3,
    physics::System,
    vehicle_json::Object,
};

/// Hardpoints use suspension coordinates in metres. Pairs follow the JSON
/// labels Left, Right, even when Left has a negative lateral coordinate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DeDionSpec {
    pub connector: Vec3,
    /// Left end of the stabilizer connectors, drawn only (see SuspensionSpec::visual_shapes).
    pub stabilizer: Option<Vec3>,
    pub steered: bool,
    pub center_mass: f64,
    pub side_mass: f64,
    pub center_inertia: Vec3,
    pub side_inertia: Vec3,
    pub radius: f64,
    pub center_points: [Vec3; 2],
    pub chassis_points: [Vec3; 2],
}

/// Watt linkage IDs. The longitudinal ball joint is the axle's guide.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DeDion {
    pub center: usize,
    pub sides: [usize; 2],
    pub pivot: usize,
    pub center_balls: [usize; 2],
    pub chassis_balls: [usize; 2],
}

impl DeDionSpec {
    pub(super) fn from_object(part: &Object, steered: bool) -> Option<Self> {
        if part.contains("Panhard Rod") || part.contains("Anti Roll Bar") {
            return None;
        }
        let tube = part.object("Axle Tube")?;
        let watt = part.object("Watt Mechanism")?;
        if !tube.only_keys(&[
            "Mass",
            "COM",
            "Inertia",
            "Radius",
            "Location Connector Chassis",
            "Location Stabilizer",
        ]) || !watt.only_keys(&[
            "Center Link Mass",
            "Side Link Mass",
            "Center Link Inertia",
            "Side Link Inertia",
            "Link Radius",
            "Location Left Link to Center",
            "Location Right Link to Center",
            "Location Left Link to Chassis",
            "Location Right Link to Chassis",
        ]) {
            return None;
        }
        // Both Chrono JSON adapters leave the stabilizer disconnected.
        let mut stabilizer = None;
        if tube.contains("Location Stabilizer") {
            stabilizer = Some(tube.vector("Location Stabilizer")?);
        }
        let spec = Self {
            connector: tube.vector("Location Connector Chassis")?,
            stabilizer,
            steered,
            center_mass: watt.number("Center Link Mass")?,
            side_mass: watt.number("Side Link Mass")?,
            center_inertia: watt.vector("Center Link Inertia")?,
            side_inertia: watt.vector("Side Link Inertia")?,
            radius: watt.number("Link Radius")?,
            center_points: [
                watt.vector("Location Left Link to Center")?,
                watt.vector("Location Right Link to Center")?,
            ],
            chassis_points: [
                watt.vector("Location Left Link to Chassis")?,
                watt.vector("Location Right Link to Chassis")?,
            ],
        };
        spec.valid().then_some(spec)
    }

    fn pivot(&self) -> Vec3 {
        let [left, right] = self.center_points;
        // The two C++ constructors use different parentheses for cntrPos.
        // Preserve the off-center pivot of the unsteered axle.
        if self.steered {
            (left + right) * 0.5
        } else {
            left + right * 0.5
        }
    }

    pub fn valid(&self) -> bool {
        self.connector.is_finite()
            && self.pivot().is_finite()
            && positive(&[self.center_mass, self.side_mass, self.radius])
            && [self.center_inertia, self.side_inertia]
                .iter()
                .all(|i| positive(&[i.x, i.y, i.z]))
            && (self.center_points[0] - self.center_points[1])
                .norm()
                .is_normal()
            && self
                .chassis_points
                .iter()
                .zip(self.center_points)
                .all(|(&outer, inner)| {
                    (outer - inner).norm().is_normal() && (outer + inner).is_finite()
                })
    }

    pub(super) fn install(
        &self,
        mount: &Mount<'_>,
        trial: &mut System,
        chassis: usize,
        tube: usize,
    ) -> Option<(usize, DeDion)> {
        let world = |p| mount.base.point_to_world(mount.location + p);
        let guide = trial.joints.len();
        let connector =
            Joint::lock_spherical(tube, chassis, world(self.connector), trial.bodies())?;
        trial.joints.push(connector);

        let pos = self.pivot();
        let center = trial.add_body(mount.component(self.center_mass, self.center_inertia, pos)?);
        let mut add_side = |i: usize| {
            let midpoint = (self.chassis_points[i] + self.center_points[i]) * 0.5;
            Some(trial.add_body(mount.component(self.side_mass, self.side_inertia, midpoint)?))
        };
        let sides = [add_side(0)?, add_side(1)?];

        // Both C++ versions use QuatFromAngleY(pi/2) directly in world space.
        let hinge = lock_hinge(center, tube, world(pos), Vec3::X, trial.bodies())?;
        let pivot = trial.joints.len();
        trial.joints.push(hinge);
        let mut center_balls = [0; 2];
        let mut chassis_balls = [0; 2];
        for (i, side) in sides.into_iter().enumerate() {
            let inner =
                Joint::lock_spherical(side, center, world(self.center_points[i]), trial.bodies())?;
            let outer = Joint::lock_spherical(
                side,
                chassis,
                world(self.chassis_points[i]),
                trial.bodies(),
            )?;
            center_balls[i] = trial.joints.len();
            chassis_balls[i] = center_balls[i] + 1;
            trial.joints.extend([inner, outer]);
        }
        Some((
            guide,
            DeDion {
                center,
                sides,
                pivot,
                center_balls,
                chassis_balls,
            },
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        axle::{AxleGuidance, GuidedSpec},
        coupled::Couplings,
        joints::{Rotation, Solver},
        math::Quat,
        physics::Body,
        shaft::checkpoint::Train,
    };

    const FRONT: &str =
        include_str!("../../../../data/vehicle/duro/suspension/duro_toebar_dedion.json");
    const REAR: &str =
        include_str!("../../../../data/vehicle/duro/suspension/duro_dedion_axle.json");

    fn near(actual: Vec3, expected: Vec3) {
        assert!(
            (actual - expected).norm() < 1e-10,
            "{actual:?} vs {expected:?}"
        );
    }

    #[test]
    fn duro_watt_link_frames_and_anchors_follow_the_two_templates() {
        for (file, x, connector_x, pivot) in [
            (FRONT, 0.15, -1.675, Vec3::new(0.15, 0., 0.15)),
            (REAR, -0.2, 1.905, Vec3::new(-0.3, 0., 0.275)),
        ] {
            let spec = GuidedSpec::from_json(file).unwrap();
            let mut world = System::new(Vec3::ZERO);
            let mut body = Body::new(1800., Vec3::new(2., -4., 1.)).unwrap();
            body.orientation = Quat::from_axis_angle(Vec3::Z, 0.6);
            body.velocity = Vec3::new(2., 3., 0.);
            body.angular_velocity = Vec3::Z * 0.1;
            let chassis = world.add_body(body);
            let offset = Vec3::new(-1.2, -0.05, 0.1);
            let axle = spec
                .install(
                    &mut world,
                    &mut Train::default(),
                    &mut Couplings::default(),
                    chassis,
                    offset,
                    [0.; 2],
                    None,
                )
                .unwrap();
            let AxleGuidance::DeDion(watt) = axle.guidance else {
                panic!()
            };
            let base = world.body(chassis).unwrap();
            let point = |p| base.point_to_world(offset + p);
            let ball = |id: usize, from, to, p| {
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
                assert_eq!((a, b), (from, to));
                near(world.body(a).unwrap().point_to_world(local_a), point(p));
                near(world.body(b).unwrap().point_to_world(local_b), point(p));
            };
            ball(
                axle.base.guide,
                axle.base.tube,
                chassis,
                Vec3::new(connector_x, 0., 0.1),
            );
            let center = world.body(watt.center).unwrap();
            near(center.position, point(pivot));
            assert_eq!(center.inertia, Vec3::new(0.05, 0.01, 0.05));
            let Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation: Rotation::LockRevolute { marker_a, marker_b },
            } = world.joints[watt.pivot]
            else {
                panic!()
            };
            assert_eq!((a, b), (watt.center, axle.base.tube));
            near(center.point_to_world(local_a), point(pivot));
            near(world.body(b).unwrap().point_to_world(local_b), point(pivot));
            near(center.direction_to_world(marker_a.rotate(Vec3::Z)), Vec3::X);
            near(
                world
                    .body(b)
                    .unwrap()
                    .direction_to_world(marker_b.rotate(Vec3::Z)),
                Vec3::X,
            );
            for (i, (y, z)) in [(-0.44, 0.25), (0.44, 0.05)].into_iter().enumerate() {
                let side = world.body(watt.sides[i]).unwrap();
                near(side.position, point(Vec3::new(x, y * 0.5, z)));
                near(side.velocity, base.velocity_at(side.position));
                assert_eq!(side.inertia, Vec3::new(0.07, 0.01, 0.07));
                assert_eq!(side.mass(), 15.);
                ball(
                    watt.center_balls[i],
                    watt.sides[i],
                    watt.center,
                    Vec3::new(x, 0., z),
                );
                ball(
                    watt.chassis_balls[i],
                    watt.sides[i],
                    chassis,
                    Vec3::new(x, y, z),
                );
            }
        }
    }

    #[test]
    fn rear_axle_moves_under_load_while_watt_links_stay_connected() {
        let mut world = System::new(Vec3::ZERO);
        world.joint_solver = Solver::BarzilaiBorwein;
        let mut base = Body::new(1800., Vec3::ZERO).unwrap();
        base.fixed = true;
        let chassis = world.add_body(base);
        let mut train = Train::default();
        let mut coupling = Couplings::default();
        let axle = GuidedSpec::from_json(REAR)
            .unwrap()
            .install(
                &mut world,
                &mut train,
                &mut coupling,
                chassis,
                Vec3::ZERO,
                [0.; 2],
                None,
            )
            .unwrap();
        let AxleGuidance::DeDion(watt) = axle.guidance else {
            panic!()
        };
        for _ in 0..12 {
            world
                .body_mut(axle.base.spindles[0])
                .unwrap()
                .apply_force(Vec3::Z * 9000.);
            coupling.step(&mut world, &mut train, 0.0001).unwrap();
        }
        let [left, right] = axle
            .base
            .spindles
            .map(|id| world.body(id).unwrap().position.z);
        assert!(left - right > 1e-5);
        for id in [axle.base.guide, watt.pivot]
            .into_iter()
            .chain(watt.center_balls)
            .chain(watt.chassis_balls)
        {
            let Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                ..
            } = world.joints[id]
            else {
                panic!()
            };
            let p = world.body(a).unwrap().point_to_world(local_a);
            let q = world.body(b).unwrap().point_to_world(local_b);
            assert!((p - q).norm() < 1e-8);
        }
    }

    #[test]
    fn invalid_watt_link_geometry_and_inertias_are_rejected() {
        for bad in [
            REAR.replace("Location Connector Chassis", "Connector"),
            REAR.replace("15.0,", "-15.0,"),
            REAR.replace("[0.07, 0.01, 0.07]", "[0.07, 0, 0.07]"),
            REAR.replace("[-0.2, -0.44, 0.25]", "[-0.2, 0, 0.25]"),
            REAR.replace("[-0.2, 0.0, 0.05]", "[-0.2, 0, 0.25]"),
            REAR.replace(r#""Link Radius":"#, r#""Bushing Data": {}, "Link Radius":"#),
        ] {
            assert_ne!(bad, REAR);
            assert!(GuidedSpec::from_json(&bad).is_none());
        }
    }
}

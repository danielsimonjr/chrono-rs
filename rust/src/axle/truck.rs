//! Solid three-link suspensions with a central triangular guide, two
//! longitudinal links and optional axle-mounted bell-crank steering.
use super::{connect, mirror, Hub, LeafElement, Mount};
use crate::{
    coupled::Couplings,
    joints::Joint,
    math::{Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
};

mod json;
pub use json::{TruckBody, TruckLink, TruckSpec, TruckSteeringSpec};
#[cfg(test)]
mod tests;

/// Installed component IDs in left, right order.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TruckAxle {
    pub spindles: [usize; 2],
    pub hubs: [usize; 2],
    pub shafts: [usize; 2],
    pub couplings: [usize; 2],
    pub springs: [usize; 2],
    pub shocks: [usize; 2],
    pub tube: usize,
    pub triangle: usize,
    pub triangle_hinge: usize,
    pub triangle_ball: usize,
    /// Longitudinal links with spherical axle joints and universal chassis joints.
    pub links: [usize; 2],
    pub balls: [usize; 2],
    pub universals: [usize; 2],
    pub steering: Option<TruckSteering>,
    pub track: f64,
}

/// One drag link drives the bell crank. A tie rod connects each knuckle
/// to that crank through a pair of spherical joints.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TruckSteering {
    pub knuckles: [usize; 2],
    pub kingpins: [usize; 2],
    pub tierods: [usize; 2],
    pub knuckle_balls: [usize; 2],
    pub bell_balls: [usize; 2],
    pub bell_crank: usize,
    pub bell_hinge: usize,
    pub draglink: usize,
    pub draglink_ball: usize,
    pub draglink_universal: usize,
}

#[derive(Clone, Copy)]
struct Side {
    hub: Hub,
    link: usize,
    ball: usize,
    universal: usize,
    spring: usize,
    shock: usize,
}

// Both templates use a world axis as the reference. Body frames stay
// chassis-aligned while the universal joint frame follows the link.
fn universal(
    trial: &System,
    a: usize,
    b: usize,
    anchor: Vec3,
    delta: Vec3,
    reference: Vec3,
) -> Option<Joint> {
    let z = delta.normalized();
    let y = z.cross(reference);
    if y.norm() <= 1e-12 {
        return None;
    }
    Joint::universal(a, b, anchor, y.cross(z), y, trial.bodies())
}

impl TruckSteeringSpec {
    fn install(
        &self,
        mount: &Mount<'_>,
        trial: &mut System,
        tube: usize,
        support: usize,
        alignment: [Quat; 2],
    ) -> Option<TruckSteering> {
        let point = |p| mount.base.point_to_world(mount.location + p);
        let direction = |d| mount.base.direction_to_world(d);
        let body = |part: TruckBody, center| mount.component(part.mass, part.inertia, center);
        let bell_crank = trial.add_body(body(self.bell_crank, self.bell_axle)?);
        let bell_hinge = trial.joints.len();
        let hinge = Joint::revolute(
            tube,
            bell_crank,
            point(self.bell_axle),
            direction(Vec3::Z),
            trial.bodies(),
        )?;
        let center = (self.draglink_steering + self.draglink_bell) * 0.5;
        let draglink = trial.add_body(body(self.draglink, center)?);
        let ball = Joint::spherical(
            draglink,
            support,
            point(self.draglink_steering),
            trial.bodies(),
        )?;
        let joint = universal(
            trial,
            draglink,
            bell_crank,
            point(self.draglink_bell),
            direction(self.draglink_steering - self.draglink_bell),
            Vec3::Z,
        )?;
        trial.joints.extend([hinge, ball, joint]);

        let mut add_side = |side, orientation| {
            let m = |p| mirror(p, side);
            let mut part = body(self.knuckle, m(self.knuckle_com))?;
            part.orientation = orientation;
            let knuckle = trial.add_body(part);
            let [low, high] = self.kingpin.map(m);
            let pin = Joint::revolute(
                tube,
                knuckle,
                point((low + high) * 0.5),
                direction(low - high),
                trial.bodies(),
            )?;
            let outer = m(self.knuckle_tierod);
            let inner = m(self.bell_tierod);
            let tierod = trial.add_body(body(self.tierod, (outer + inner) * 0.5)?);
            let outer_ball = Joint::spherical(tierod, knuckle, point(outer), trial.bodies())?;
            let inner_ball = Joint::spherical(tierod, bell_crank, point(inner), trial.bodies())?;
            let kingpin = trial.joints.len();
            trial.joints.extend([pin, outer_ball, inner_ball]);
            Some((knuckle, tierod, kingpin))
        };
        let [(left, left_rod, left_pin), (right, right_rod, right_pin)] =
            [add_side(1., alignment[0])?, add_side(-1., alignment[1])?];
        Some(TruckSteering {
            knuckles: [left, right],
            kingpins: [left_pin, right_pin],
            tierods: [left_rod, right_rod],
            knuckle_balls: [left_pin + 1, right_pin + 1],
            bell_balls: [left_pin + 2, right_pin + 2],
            bell_crank,
            bell_hinge,
            draglink,
            draglink_ball: bell_hinge + 1,
            draglink_universal: bell_hinge + 2,
        })
    }
}

impl TruckSpec {
    /// Install both sides at a chassis-local offset. Spins are relative to the
    /// chassis in rad/s. The bell-crank drag link attaches to the chassis when
    /// no steering body is supplied. Plain three-link axles take no steering body.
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
    ) -> Option<TruckAxle> {
        if !self.valid()
            || !location.is_finite()
            || !spin.into_iter().all(f64::is_finite)
            || (steering.is_some() && self.steering.is_none())
        {
            return None;
        }
        let base = world.body(chassis)?;
        base.validate().ok()?;
        if let Some(id) = steering {
            world.body(id)?.validate().ok()?;
        }
        let mount = Mount {
            base,
            location,
            spindle: self.spindle,
            axle_inertia: self.axle_inertia,
        };
        let mut trial = world.clone();
        let point = |p| base.point_to_world(location + p);
        let rotation = base.frame().rotation;
        let t = self.tube;
        let tube = trial.add_body(mount.component(t.mass, t.inertia, t.com)?);

        // ChSolidThreeLinkAxle averages both mirrored ends of the triangle.
        // The two chassis mounts together act as one transverse hinge.
        let top = self.triangle;
        let pivot = mirror(top.chassis, 0.);
        let tip = mirror(top.axle, 0.);
        let triangle = trial.add_body(mount.component(
            top.body.mass,
            top.body.inertia,
            (pivot + tip) * 0.5,
        )?);
        let hinge = Joint::revolute(
            triangle,
            chassis,
            point(pivot),
            rotation.rotate(-Vec3::Y),
            trial.bodies(),
        )?;
        let ball = Joint::spherical(triangle, tube, point(tip), trial.bodies())?;
        let triangle_hinge = trial.joints.len();
        trial.joints.extend([hinge, ball]);

        let alignment = [1., -1.].map(|side| {
            rotation
                * Quat::from_axis_angle(Vec3::Z, -side * self.toe)
                * Quat::from_axis_angle(Vec3::X, -side * self.camber)
        });
        let steering = match &self.steering {
            Some(s) => Some(s.install(
                &mount,
                &mut trial,
                tube,
                steering.unwrap_or(chassis),
                alignment,
            )?),
            None => None,
        };
        let mut add_side = |i: usize, side: f64| {
            let m = |p| mirror(p, side);
            let rod = self.link;
            let link = trial.add_body(mount.component(
                rod.body.mass,
                rod.body.inertia,
                m((rod.chassis + rod.axle) * 0.5),
            )?);
            let ball = Joint::spherical(link, tube, point(m(rod.axle)), trial.bodies())?;
            let pivot = universal(
                &trial,
                link,
                chassis,
                point(m(rod.chassis)),
                rotation.rotate(m(rod.chassis - rod.axle)),
                Vec3::Y,
            )?;
            let first = trial.joints.len();
            trial.joints.extend([ball, pivot]);

            // Bell-crank axles apply toe and camber to the knuckles and hub
            // axes but leave the spindle bodies aligned with the chassis.
            let hub = if let Some(s) = steering {
                mount.add_hub_with_axis(
                    &mut trial,
                    s.knuckles[i],
                    side,
                    rotation,
                    spin[i],
                    alignment[i].rotate(-Vec3::Y),
                )?
            } else {
                mount.add_hub(&mut trial, tube, side, alignment[i], spin[i], -1.)?
            };
            let mut element = |e: &LeafElement| {
                let id = trial
                    .add_tsda(
                        chassis,
                        tube,
                        location + m(e.chassis),
                        m(e.axle) - t.com,
                        e.law.clone(),
                    )
                    .ok()?;
                (trial.spring_state(id)?.length > 0.).then_some(id)
            };
            Some(Side {
                hub,
                link,
                ball: first,
                universal: first + 1,
                shock: element(&self.shock)?,
                spring: element(&self.spring)?,
            })
        };
        let sides = [add_side(0, 1.)?, add_side(1, -1.)?];
        let hubs = sides.map(|s| s.hub);
        *world = trial;
        let (shafts, couplings) = connect(hubs, train, couplings);
        Some(TruckAxle {
            spindles: hubs.map(|h| h.spindle),
            hubs: hubs.map(|h| h.joint),
            shafts,
            couplings,
            springs: sides.map(|s| s.spring),
            shocks: sides.map(|s| s.shock),
            tube,
            triangle,
            triangle_hinge,
            triangle_ball: triangle_hinge + 1,
            links: sides.map(|s| s.link),
            balls: sides.map(|s| s.ball),
            universals: sides.map(|s| s.universal),
            steering,
            track: 2. * self.spindle.com.y,
        })
    }
}

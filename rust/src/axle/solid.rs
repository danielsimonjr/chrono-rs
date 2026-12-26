//! ChSolidAxle with four longitudinal links, a transverse trackbar and
//! a steering bell crank pivoted on the axle tube.
use super::{connect, lock_hinge, mirror, on_body, reference_base, Hub, LeafElement, Mount};
use crate::{
    chassis::Chassis,
    coupled::Couplings,
    joints::Joint,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
};

mod json;
pub use json::{SolidLink, SolidSpec};
#[cfg(test)]
mod tests;

/// Body and joint IDs. Pairs use left, right order unless indicated.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SolidAxle {
    pub spindles: [usize; 2],
    pub hubs: [usize; 2],
    pub shafts: [usize; 2],
    pub couplings: [usize; 2],
    pub springs: [usize; 2],
    pub shocks: [usize; 2],
    pub tube: usize,
    pub trackbar: usize,
    pub tierod: usize,
    pub draglink: usize,
    pub bell_crank: usize,
    pub knuckles: [usize; 2],
    pub kingpins: [usize; 2],
    pub upper: [usize; 2],
    pub lower: [usize; 2],
    /// Chassis joints indexed by side, then upper and lower link.
    pub universals: [[usize; 2]; 2],
    /// Axle joints in the same order as the universals.
    pub balls: [[usize; 2]; 2],
    /// Axle end, chassis end.
    pub trackbar_balls: [usize; 2],
    pub tierod_ball: usize,
    pub tierod_universal: usize,
    pub draglink_ball: usize,
    pub draglink_universal: usize,
    pub bell_hinge: usize,
    pub bell_plane: usize,
    pub track: f64,
}

#[derive(Clone, Copy)]
struct Side {
    hub: Hub,
    knuckle: usize,
    kingpin: usize,
    upper: usize,
    lower: usize,
    universals: [usize; 2],
    balls: [usize; 2],
    tierod_joint: usize,
    spring: usize,
    shock: usize,
}

// Local Z points from a to b. Local Y is normal to the hardpoint plane.
// Mirror the points before taking cross products to keep both frames right-handed.
fn link_frame(a: Vec3, b: Vec3, reference: Vec3) -> Option<Quat> {
    let axis = b - a;
    let normal = (a - reference).cross(b - reference);
    if !axis.norm().is_normal() || !normal.norm().is_normal() {
        return None;
    }
    let y = normal.normalized();
    let z = axis.normalized();
    (y.dot(z).abs() < 1e-10).then(|| Quat::from_axes(y.cross(z), y, z))
}

impl SolidSpec {
    /// Mount at a chassis-local offset. A missing steering link attaches the
    /// drag link to the chassis. Initial left and right spin are in rad/s.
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
    ) -> Option<SolidAxle> {
        self.install_standard(
            (world, train, couplings),
            (chassis, Frame::IDENTITY),
            location,
            spin,
            steering,
        )
    }

    /// [Self::install] with `location` in chassis reference coordinates, also when
    /// the chassis principal axes are rotated relative to that frame.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn install_mounted(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: Chassis,
        location: Vec3,
        spin: [f64; 2],
        steering: Option<usize>,
    ) -> Option<SolidAxle> {
        self.install_standard(
            (world, train, couplings),
            (chassis.body, chassis.reference),
            location,
            spin,
            steering,
        )
    }

    fn install_standard(
        &self,
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        (chassis, reference): (usize, Frame),
        location: Vec3,
        spin: [f64; 2],
        steering: Option<usize>,
    ) -> Option<SolidAxle> {
        if !self.valid() || !location.is_finite() || !spin.into_iter().all(f64::is_finite) {
            return None;
        }
        let base = &reference_base(world.body(chassis)?, reference)?;
        let support = steering.unwrap_or(chassis);
        world.body(support)?.validate().ok()?;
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
        let rod = self.trackbar;
        let center = (self.trackbar_axle + self.trackbar_chassis) * 0.5;
        let trackbar = trial.add_body(mount.component(rod.mass, rod.inertia, center)?);
        let rod = self.tierod;
        let tierod = trial.add_body(mount.component(
            rod.mass,
            rod.inertia,
            mirror(self.tierod_knuckle, 0.),
        )?);
        let first = trial.joints.len();
        let axle_ball =
            Joint::lock_spherical(trackbar, tube, point(self.trackbar_axle), trial.bodies())?;
        let base_ball = Joint::lock_spherical(
            trackbar,
            chassis,
            point(self.trackbar_chassis),
            trial.bodies(),
        )?;
        trial.joints.extend([axle_ball, base_ball]);

        let mut add_side = |side: f64, speed: f64| {
            let m = |p| mirror(p, side);
            let alignment = rotation
                * Quat::from_axis_angle(Vec3::Z, -side * self.toe)
                * Quat::from_axis_angle(Vec3::X, -side * self.camber);
            let k = self.knuckle;
            let mut body = mount.component(k.mass, k.inertia, m(k.com))?;
            body.orientation = alignment;
            let knuckle = trial.add_body(body);
            let mut link = |spec: SolidLink, frame: Quat| {
                let part = spec.body;
                let mut body = mount.component(part.mass, part.inertia, m(part.com))?;
                body.orientation = frame;
                let id = trial.add_body(body);
                let universal = Joint::universal(
                    chassis,
                    id,
                    point(m(spec.chassis)),
                    frame.rotate(Vec3::X),
                    frame.rotate(Vec3::Y),
                    trial.bodies(),
                )?;
                let ball = Joint::lock_spherical(tube, id, point(m(spec.axle)), trial.bodies())?;
                let joint = trial.joints.len();
                trial.joints.extend([universal, ball]);
                Some((id, joint, joint + 1))
            };
            let upper_frame = link_frame(
                m(self.upper.axle),
                m(self.upper.chassis),
                m(self.lower.axle),
            )?;
            let lower_frame = link_frame(
                m(self.lower.chassis),
                m(self.lower.axle),
                m(self.upper.axle),
            )?;
            let (upper, upper_pivot, upper_ball) = link(self.upper, rotation * upper_frame)?;
            let (lower, lower_pivot, lower_ball) = link(self.lower, rotation * lower_frame)?;
            let tip = point(m(self.tierod_knuckle));
            let tie = if side > 0. {
                Joint::lock_spherical(tierod, knuckle, tip, trial.bodies())?
            } else {
                Joint::universal(
                    tierod,
                    knuckle,
                    tip,
                    rotation.rotate(Vec3::X),
                    rotation.rotate(Vec3::Z),
                    trial.bodies(),
                )?
            };
            let [low, high] = self.kingpin.map(m);
            let pin = lock_hinge(
                tube,
                knuckle,
                point((low + high) * 0.5),
                rotation.rotate(low - high),
                trial.bodies(),
            )?;
            let tierod_joint = trial.joints.len();
            trial.joints.extend([tie, pin]);
            // The knuckle and hub axis take the toe and camber rotations.
            // ChSolidAxle leaves the spindle body aligned with the chassis.
            let hub = mount.add_hub_with_axis(
                &mut trial,
                knuckle,
                side,
                rotation,
                speed,
                alignment.rotate(-Vec3::Y),
            )?;
            let mut element = |e: &LeafElement| {
                let id = trial
                    .add_tsda(
                        chassis,
                        tube,
                        on_body(reference, location + m(e.chassis)),
                        m(e.axle) - t.com,
                        e.law.clone(),
                    )
                    .ok()?;
                (trial.spring_state(id)?.length > 0.).then_some(id)
            };
            Some(Side {
                hub,
                knuckle,
                kingpin: tierod_joint + 1,
                upper,
                lower,
                universals: [upper_pivot, lower_pivot],
                balls: [upper_ball, lower_ball],
                tierod_joint,
                shock: element(&self.shock)?,
                spring: element(&self.spring)?,
            })
        };
        let sides = [add_side(1., spin[0])?, add_side(-1., spin[1])?];
        let frame =
            rotation * link_frame(self.bell_draglink, self.draglink_chassis, self.lower.axle)?;
        let drag = self.draglink;
        let mut body = mount.component(
            drag.mass,
            drag.inertia,
            (self.bell_draglink + self.draglink_chassis) * 0.5,
        )?;
        body.orientation = frame;
        let draglink = trial.add_body(body);
        let crank = self.bell_crank;
        let center = (self.bell_draglink + self.bell_axle + self.bell_tierod) / 3.;
        let mut body = mount.component(crank.mass, crank.inertia, center)?;
        body.orientation = frame;
        let bell_crank = trial.add_body(body);
        let draglink_ball = trial.joints.len();
        let ball = Joint::lock_spherical(
            draglink,
            support,
            point(self.draglink_chassis),
            trial.bodies(),
        )?;
        let universal = Joint::universal(
            draglink,
            bell_crank,
            point(self.bell_draglink),
            frame.rotate(Vec3::X),
            frame.rotate(Vec3::Y),
            trial.bodies(),
        )?;
        // ChSolidAxle initializes the hinge with QUNIT, hence world Z.
        // The point-plane link's second marker puts the plane on the tie rod.
        let hinge = lock_hinge(
            bell_crank,
            tube,
            point(self.bell_axle),
            Vec3::Z,
            trial.bodies(),
        )?;
        let plane = Joint::point_plane(
            tierod,
            bell_crank,
            point(self.bell_tierod),
            rotation.rotate(-Vec3::Y),
            trial.bodies(),
        )?;
        trial.joints.extend([ball, universal, hinge, plane]);

        let hubs = sides.map(|s| s.hub);
        *world = trial;
        let (shafts, couplings) = connect(hubs, train, couplings);
        Some(SolidAxle {
            spindles: hubs.map(|h| h.spindle),
            hubs: hubs.map(|h| h.joint),
            shafts,
            couplings,
            springs: sides.map(|s| s.spring),
            shocks: sides.map(|s| s.shock),
            tube,
            trackbar,
            tierod,
            draglink,
            bell_crank,
            knuckles: sides.map(|s| s.knuckle),
            kingpins: sides.map(|s| s.kingpin),
            upper: sides.map(|s| s.upper),
            lower: sides.map(|s| s.lower),
            universals: sides.map(|s| s.universals),
            balls: sides.map(|s| s.balls),
            trackbar_balls: [first, first + 1],
            tierod_ball: sides[0].tierod_joint,
            tierod_universal: sides[1].tierod_joint,
            draglink_ball,
            draglink_universal: draglink_ball + 1,
            bell_hinge: draglink_ball + 2,
            bell_plane: draglink_ball + 3,
            track: 2. * self.spindle.com.y,
        })
    }
}

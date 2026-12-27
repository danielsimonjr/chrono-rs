//! Leaf spring suspensions with a rigid axle tube guided in heave and roll.
//! ChToeBarLeafspringAxle adds steering knuckles, a tie rod and a drag link.
use super::{
    connect, lock_hinge, mirror, reference_base, Hub, Mount, Spindle, TierodSpec, Upright,
};
use crate::{
    chassis::Chassis,
    coupled::Couplings,
    joints::Joint,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    tsda::ForceLaw,
};

mod json;
#[cfg(test)]
mod tests;

/// Left-side suspension coordinates in metres. The tube COM and drag link
/// endpoints are shared by the two sides and retain their signed coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct LeafSpec {
    pub spindle: Spindle,
    pub tube: Upright,
    pub spring: LeafElement,
    pub shock: LeafElement,
    pub axle_inertia: f64,
    pub camber: f64,
    pub toe: f64,
    pub steering: Option<ToeBarSpec>,
}

/// Spring or shock joining a chassis hardpoint to an axle tube hardpoint.
#[derive(Clone, Debug, PartialEq)]
pub struct LeafElement {
    pub chassis: Vec3,
    pub axle: Vec3,
    pub law: ForceLaw,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ToeBarSpec {
    pub knuckle: Upright,
    pub lower: Vec3,
    pub upper: Vec3,
    /// Negative Y selects the right knuckle.
    pub drag_knuckle: Vec3,
    pub drag_chassis: Vec3,
    pub tierod_knuckle: Vec3,
    pub tierod: TierodSpec,
    pub draglink: TierodSpec,
}

/// Component IDs in left, right order. Retain with the coupled checkpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LeafAxle {
    pub spindles: [usize; 2],
    pub hubs: [usize; 2],
    pub shafts: [usize; 2],
    pub couplings: [usize; 2],
    pub springs: [usize; 2],
    pub shocks: [usize; 2],
    pub tube: usize,
    pub guide: usize,
    pub track: f64,
    pub steering: Option<ToeBar>,
}

/// Steering bodies and joints in a ToeBarLeafspringAxle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ToeBar {
    pub knuckles: [usize; 2],
    pub kingpins: [usize; 2],
    pub tierod: usize,
    pub draglink: usize,
    pub tierod_ball: usize,
    pub tierod_universal: usize,
    pub draglink_ball: usize,
    /// Spherical on De Dion axles, universal on other toe-bar axles.
    pub draglink_knuckle: usize,
    /// Index of the knuckle actuated by the drag link, 0 left or 1 right.
    pub actuated: usize,
}

// Most toe bars apply toe and camber to the knuckles. SAE applies them
// to the spindles, and De Dion uses a spherical drag link connection.
#[derive(Clone, Copy)]
pub(super) enum ToeBarModel {
    Standard,
    DeDion,
    Sae,
}

impl ToeBarSpec {
    fn install(
        &self,
        mount: &Mount<'_>,
        trial: &mut System,
        support: usize,
        tube: usize,
        alignment: [Quat; 2],
        spherical_draglink: bool,
    ) -> Option<ToeBar> {
        let point = |p| mount.base.point_to_world(mount.location + p);
        let k = self.knuckle;
        let mut add_knuckle = |side: f64, rotation| {
            let mut body = mount.component(k.mass, k.inertia, mirror(k.com, side))?;
            body.orientation = rotation;
            let knuckle = trial.add_body(body);
            let center = point(mirror((self.upper + self.lower) * 0.5, side));
            let axis = mount
                .base
                .direction_to_world(mirror(self.lower - self.upper, side));
            let joint = lock_hinge(tube, knuckle, center, axis, trial.bodies())?;
            let kingpin = trial.joints.len();
            trial.joints.push(joint);
            Some((knuckle, kingpin))
        };
        let [(left, left_pin), (right, right_pin)] = [
            add_knuckle(1., alignment[0])?,
            add_knuckle(-1., alignment[1])?,
        ];

        let center = mirror(self.tierod_knuckle, 0.);
        let tierod =
            trial.add_body(mount.component(self.tierod.mass, self.tierod.inertia, center)?);
        let ball = Joint::lock_spherical(tierod, left, point(self.tierod_knuckle), trial.bodies())?;
        let universal = Joint::universal(
            tierod,
            right,
            point(mirror(self.tierod_knuckle, -1.)),
            mount.base.direction_to_world(Vec3::X),
            mount.base.direction_to_world(Vec3::Z),
            trial.bodies(),
        )?;
        let tierod_ball = trial.joints.len();
        trial.joints.extend([ball, universal]);

        let knuckles = [left, right];
        let actuated = usize::from(self.drag_knuckle.y < 0.);
        let outboard = point(self.drag_knuckle);
        let inboard = point(self.drag_chassis);
        let delta = inboard - outboard;
        if !delta.norm().is_normal() {
            return None;
        }
        let z = delta.normalized();
        // ChToeBarLeafspringAxle uses the normal of the plane through
        // the world origin and the two drag link ends. If the origin
        // lies on the link line, use a transverse chassis axis instead.
        let mut normal = outboard.cross(z);
        if normal.norm() <= 1e-12 * outboard.norm().max(1.) {
            normal = mount.base.direction_to_world(Vec3::Z).cross(z);
            if normal.norm() <= 1e-12 {
                normal = mount.base.direction_to_world(Vec3::X).cross(z);
            }
        }
        if !normal.norm().is_normal() {
            return None;
        }
        let y = normal.normalized();
        let x = y.cross(z).normalized();
        let center = (self.drag_chassis + self.drag_knuckle) * 0.5;
        let mut body = mount.component(self.draglink.mass, self.draglink.inertia, center)?;
        body.orientation = Quat::from_axes(x, y, z);
        let draglink = trial.add_body(body);
        let ball = Joint::lock_spherical(draglink, support, inboard, trial.bodies())?;
        let knuckle = if spherical_draglink {
            Joint::lock_spherical(draglink, knuckles[actuated], outboard, trial.bodies())?
        } else {
            Joint::universal(draglink, knuckles[actuated], outboard, x, y, trial.bodies())?
        };
        let draglink_ball = trial.joints.len();
        trial.joints.extend([ball, knuckle]);
        Some(ToeBar {
            knuckles,
            kingpins: [left_pin, right_pin],
            tierod,
            draglink,
            tierod_ball,
            tierod_universal: tierod_ball + 1,
            draglink_ball,
            draglink_knuckle: draglink_ball + 1,
            actuated,
        })
    }
}

#[derive(Clone, Copy)]
struct Side {
    hub: Hub,
    spring: usize,
    shock: usize,
}

impl LeafSpec {
    /// Assemble both sides atomically at a chassis-local offset. Spins
    /// are relative spindle speeds about local +Y, left then right, in rad/s.
    /// Only a toe-bar axle supports a steering link. Without one its drag
    /// link connects to the chassis.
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
    ) -> Option<LeafAxle> {
        self.install_standard(
            (world, train, couplings),
            (chassis, Frame::IDENTITY, None),
            location,
            spin,
            steering,
        )
    }

    /// Place the suspension in chassis reference coordinates even when
    /// the chassis principal axes are rotated relative to that frame. The
    /// springs go to the left and right walking `beams` where these are given.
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
        beams: Option<[usize; 2]>,
    ) -> Option<LeafAxle> {
        self.install_standard(
            (world, train, couplings),
            (chassis.body, chassis.reference, beams),
            location,
            spin,
            steering,
        )
    }

    fn install_standard(
        &self,
        systems: (&mut System, &mut Train, &mut Couplings),
        (chassis, reference, beams): (usize, Frame, Option<[usize; 2]>),
        location: Vec3,
        spin: [f64; 2],
        steering: Option<usize>,
    ) -> Option<LeafAxle> {
        self.assemble(
            systems,
            (chassis, reference, beams),
            location,
            spin,
            steering,
            ToeBarModel::Standard,
            |mount, trial, tube| {
                // ChLinkLock expresses translation in marker 2 (the axle tube).
                // The guide rotates with the tube, so combined roll and heave
                // displace the axle center laterally in the chassis frame.
                let joint = Joint::revolute_prismatic(
                    tube,
                    chassis,
                    trial.body(tube)?.position,
                    mount.base.direction_to_world(-Vec3::Z),
                    mount.base.direction_to_world(Vec3::X),
                    trial.bodies(),
                )?;
                let guide = trial.joints.len();
                trial.joints.push(joint);

                Some((guide, ()))
            },
        )
        .map(|(axle, ())| axle)
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn install_with<G>(
        &self,
        systems: (&mut System, &mut Train, &mut Couplings),
        chassis: usize,
        location: Vec3,
        spin: [f64; 2],
        steering: Option<usize>,
        model: ToeBarModel,
        add_guide: impl FnOnce(&Mount<'_>, &mut System, usize) -> Option<(usize, G)>,
    ) -> Option<(LeafAxle, G)> {
        self.assemble(
            systems,
            (chassis, Frame::IDENTITY, None),
            location,
            spin,
            steering,
            model,
            add_guide,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn assemble<G>(
        &self,
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        (chassis, reference, beams): (usize, Frame, Option<[usize; 2]>),
        location: Vec3,
        spin: [f64; 2],
        steering: Option<usize>,
        model: ToeBarModel,
        add_guide: impl FnOnce(&Mount<'_>, &mut System, usize) -> Option<(usize, G)>,
    ) -> Option<(LeafAxle, G)> {
        if !self.valid()
            || !location.is_finite()
            || !spin.into_iter().all(f64::is_finite)
            || (self.steering.is_none() && steering.is_some())
        {
            return None;
        }
        let base = reference_base(world.body(chassis)?, reference)?;
        let reference = Frame::new(reference.position, reference.rotation);
        let support = steering.unwrap_or(chassis);
        world.body(support)?.validate().ok()?;
        let mount = Mount {
            base: &base,
            location,
            spindle: self.spindle,
            axle_inertia: self.axle_inertia,
        };
        let mut trial = world.clone();
        let t = self.tube;
        let body = mount.component(t.mass, t.inertia, t.com)?;
        let tube = trial.add_body(body);
        let (guide, linkage) = add_guide(&mount, &mut trial, tube)?;
        let rotation = base.frame().rotation;
        let alignment = [1., -1.].map(|side| {
            rotation
                * Quat::from_axis_angle(Vec3::Z, -side * self.toe)
                * Quat::from_axis_angle(Vec3::X, -side * self.camber)
        });
        let (knuckles, spindles) = match model {
            ToeBarModel::Sae => ([rotation; 2], alignment),
            ToeBarModel::Standard | ToeBarModel::DeDion => (alignment, [rotation; 2]),
        };
        let steering = match &self.steering {
            Some(spec) => Some(spec.install(
                &mount,
                &mut trial,
                support,
                tube,
                knuckles,
                matches!(model, ToeBarModel::DeDion),
            )?),
            None => None,
        };
        let mut add_side = |i: usize, side: f64| {
            let hub = if let Some(bar) = steering {
                let axis = alignment[i].rotate(-Vec3::Y);
                mount.add_hub_with_axis(
                    &mut trial,
                    bar.knuckles[i],
                    side,
                    spindles[i],
                    spin[i],
                    axis,
                )?
            } else {
                mount.add_hub(&mut trial, tube, side, alignment[i], spin[i], -1.)?
            };
            let mut add_element = |e: &LeafElement, beam: Option<usize>| {
                let p = location + mirror(e.chassis, side);
                let (support, a) = match beam {
                    Some(id) => (id, trial.body(id)?.point_to_local(base.point_to_world(p))),
                    None => (chassis, reference.transform_point(p)),
                };
                let b = mirror(e.axle, side) - t.com;
                let id = trial
                    .add_tsda_allowing_overlap(support, tube, a, b, e.law.clone())
                    .ok()?;
                (trial.spring_state(id)?.length > 0.).then_some(id)
            };
            Some(Side {
                hub,
                shock: add_element(&self.shock, None)?,
                spring: add_element(&self.spring, beams.map(|ids| ids[i]))?,
            })
        };
        let sides = [add_side(0, 1.)?, add_side(1, -1.)?];
        let hubs = sides.map(|s| s.hub);
        *world = trial;
        let (shafts, couplings) = connect(hubs, train, couplings);
        Some((
            LeafAxle {
                spindles: hubs.map(|h| h.spindle),
                hubs: hubs.map(|h| h.joint),
                shafts,
                couplings,
                tube,
                guide,
                steering,
                springs: sides.map(|s| s.spring),
                shocks: sides.map(|s| s.shock),
                track: 2. * self.spindle.com.y,
            },
            linkage,
        ))
    }
}

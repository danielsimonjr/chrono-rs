//! AddVisualizationAssets(VisualizationType::PRIMITIVES) of the ChSuspension templates: the cylinders of the rigid
//! parts and the springs and segments drawn along the force elements and distance links. RemoveVisualizationAssets is
//! the empty list of `primitives` false. The shapes carry no color.
use super::{
    generic::Primitive, mirror, AxleGuidance, ControlArm, GuidanceSpec, PanhardSupport, ToeBar,
    ToeBarSpec,
};
use crate::{
    math::{Frame, Vec3},
    physics::System,
    wheeled::{Axle, SuspensionSpec},
};

/// A cylinder fixed to a body, with both ends in the frame of the body (m).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VisualCylinder {
    pub body: usize,
    pub ends: [Vec3; 2],
    pub radius: f64,
}

/// A sphere fixed to a body, with its center in body axes (m).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VisualSphere {
    pub body: usize,
    pub center: Vec3,
    pub radius: f64,
}

/// A box fixed to a body: its frame in body axes and its full dimensions (m).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VisualBox {
    pub body: usize,
    pub frame: Frame,
    pub size: Vec3,
}

/// The shape drawn between the two end points of a link.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LinkShape {
    /// ChVisualShapeSpring: coil radius in m, points along the coil and turns.
    Spring {
        radius: f64,
        resolution: usize,
        turns: f64,
    },
    /// ChVisualShapeSegment.
    Segment,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum VisualLink {
    /// A spring-damper by its [System::spring_state] ID.
    Tsda(usize, LinkShape),
    /// A distance link by its ID in [System::joints].
    Distance(usize, LinkShape),
}

/// The shapes that one suspension adds.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct VisualShapes {
    pub cylinders: Vec<VisualCylinder>,
    /// Spheres and boxes come from the Primitives of a generic suspension.
    pub spheres: Vec<VisualSphere>,
    pub boxes: Vec<VisualBox>,
    pub links: Vec<VisualLink>,
}

const COIL: LinkShape = coil(0.06, 15.);

const fn coil(radius: f64, turns: f64) -> LinkShape {
    LinkShape::Spring {
        radius,
        resolution: 150,
        turns,
    }
}

/// Collects cylinders between points given in the suspension frame.
struct Canvas<'a> {
    world: &'a System,
    /// The suspension frame in the world.
    frame: Frame,
    cylinders: Vec<VisualCylinder>,
    /// Every body named so far is in the world.
    known: bool,
}

/// ChVehicle code skips an upright or knuckle arm shorter than this (m, squared as in the C++).
const SHORT: f64 = 1e-6;

impl Canvas<'_> {
    fn local(&mut self, body: usize, p: Vec3) -> Vec3 {
        match self.world.body(body) {
            Some(b) => b
                .frame()
                .inverse_transform_point(self.frame.transform_point(p)),
            None => {
                self.known = false;
                Vec3::ZERO
            }
        }
    }

    fn cylinder(&mut self, body: usize, a: Vec3, b: Vec3, radius: f64) {
        let ends = [self.local(body, a), self.local(body, b)];
        self.cylinders.push(VisualCylinder { body, ends, radius });
    }

    /// Arms from each point to a common one, without those of zero length.
    fn star(&mut self, body: usize, center: Vec3, points: &[Vec3], radius: f64) {
        for &p in points {
            if (p - center).dot(p - center) > SHORT {
                self.cylinder(body, p, center, radius);
            }
        }
    }

    /// Arms from a common point to each other one, without those of zero length.
    fn rays(&mut self, body: usize, center: Vec3, points: &[Vec3], radius: f64) {
        for &p in points {
            if (p - center).dot(p - center) > SHORT {
                self.cylinder(body, center, p, radius);
            }
        }
    }

    /// Arms from each point to the center of mass of the body.
    fn hub(&mut self, body: usize, points: &[Vec3], radius: f64) {
        for &p in points {
            let end = self.local(body, p);
            if end.dot(end) > SHORT {
                self.cylinders.push(VisualCylinder {
                    body,
                    ends: [end, Vec3::ZERO],
                    radius,
                });
            }
        }
    }

    fn arm(&mut self, body: usize, spec: &ControlArm, side: f64) {
        let m = |p| mirror(p, side);
        for end in [spec.points.front, spec.points.back] {
            self.cylinder(body, m(end), m(spec.points.upright), spec.radius);
        }
    }

    fn across(&mut self, body: usize, left: Vec3, radius: f64) {
        self.cylinder(body, left, mirror(left, -1.), radius);
    }

    fn toe_bar(&mut self, spec: &ToeBarSpec, bar: &ToeBar) {
        self.across(bar.tierod, spec.tierod_knuckle, spec.tierod.radius);
        // drag_knuckle has the sign of the actuated side.
        self.cylinder(
            bar.draglink,
            spec.drag_chassis,
            spec.drag_knuckle,
            spec.draglink.radius,
        );
        for (body, side) in bar.knuckles.into_iter().zip([1., -1.]) {
            let points = [spec.lower, spec.upper, spec.tierod_knuckle].map(|p| mirror(p, side));
            self.hub(body, &points, spec.knuckle.radius);
        }
    }
}

const SIDES: [f64; 2] = [1., -1.];

impl SuspensionSpec {
    /// The shapes of the suspension that this file installs as `axle`, `frame` being the suspension frame in the
    /// world at installation. Call it before the first step, as ChVehicle::Initialize does: the points of the file
    /// are fixed to the bodies at their current poses. `primitives` false gives no shapes. None if the axle is of
    /// another template or a body is not in `world`.
    ///
    /// The compiled ChRigidPinnedAxle draws its pin from one side of the pin point to a fixed point of the axle tube
    /// (ChRigidPinnedAxle.cpp AddVisualizationAssets adds the pin offset to one end only): `compiled_quirks` keeps
    /// that, the default centers the cylinder on the pin. The compiled De Dion axles draw the stabilizer connector as
    /// a cylinder of zero length at the suspension origin, since DeDionAxle.cpp:88 replaces "Location Stabilizer".
    pub fn visual_shapes(
        &self,
        world: &System,
        axle: &Axle,
        frame: Frame,
        primitives: bool,
        compiled_quirks: bool,
    ) -> Option<VisualShapes> {
        if !primitives {
            return Some(VisualShapes::default());
        }
        let mut c = Canvas {
            world,
            frame,
            cylinders: Vec::new(),
            known: true,
        };
        let mut links = Vec::new();
        let (mut spheres, mut boxes) = (Vec::new(), Vec::new());
        let number = |name| match self.getter(name) {
            Some(super::Getter::Number(v)) => Some(v),
            _ => None,
        };
        // ChSuspension::AddVisualizationSpindle: the rim axis of each spindle.
        let (radius, width) = (number("getSpindleRadius")?, number("getSpindleWidth")?);
        for body in axle.spindles() {
            let half = 0.5 * width * Vec3::Y;
            c.cylinders.push(VisualCylinder {
                body,
                ends: [half, -half],
                radius,
            });
        }
        let mut elements = |springs: [usize; 2], shocks: [usize; 2], shape| {
            links.extend(springs.map(|id| VisualLink::Tsda(id, shape)));
            links.extend(shocks.map(|id| VisualLink::Tsda(id, LinkShape::Segment)));
        };
        match (self, axle) {
            (Self::Rigid(s), Axle::Rigid(a)) => {
                if let (Some(tube), Some(body)) = (&s.tube, a.tube) {
                    c.across(body, s.spindle.com, tube.radius);
                    c.hub(body, &[tube.pin], 0.5 * tube.radius);
                    let pin = c.local(body, tube.pin);
                    let half = 1.5 * tube.radius * Vec3::X;
                    let far = if compiled_quirks { half } else { pin + half };
                    c.cylinders.push(VisualCylinder {
                        body,
                        ends: [pin - half, far],
                        radius: tube.radius,
                    });
                }
            }
            (Self::Leaf(s), Axle::Leaf(a)) => {
                let outer = match &s.steering {
                    None => s.spindle.com,
                    Some(bar) => bar.outer(s.tube.com),
                };
                c.across(a.tube, outer, s.tube.radius);
                if let (Some(spec), Some(bar)) = (&s.steering, &a.steering) {
                    c.toe_bar(spec, bar);
                }
                elements(a.springs, a.shocks, COIL);
            }
            (Self::Sae(s), Axle::Sae(a)) => {
                let (spec, base) = (&s.base, &a.base);
                let outer = match &spec.steering {
                    None => spec.spindle.com,
                    Some(bar) => bar.outer(spec.tube.com),
                };
                c.across(base.tube, outer, spec.tube.radius);
                if let (Some(spec), Some(bar)) = (&spec.steering, &base.steering) {
                    c.toe_bar(spec, bar);
                }
                let r = spec.tube.radius / 10.;
                let middle = (s.clamps[0] + s.clamps[1]) * 0.5;
                for (part, side) in a.sides.iter().zip(SIDES) {
                    let mut rod =
                        |body, p, q| c.cylinder(body, mirror(p, side), mirror(q, side), r);
                    rod(part.leaves[0], s.front_hanger, s.clamps[0]);
                    rod(part.clamps[0], s.clamps[0], middle);
                    rod(part.clamps[1], s.clamps[1], middle);
                    rod(part.leaves[1], s.shackle, s.clamps[1]);
                    rod(part.shackle, s.shackle, s.rear_hanger);
                }
                elements(base.springs, base.shocks, coil(0.03, 10.));
            }
            (Self::Guided(s), Axle::Guided(a)) => {
                let (spec, base) = (&s.base, &a.base);
                let r = spec.tube.radius;
                let mut outer = match &spec.steering {
                    None => spec.spindle.com,
                    Some(bar) => bar.outer(spec.tube.com),
                };
                match (&s.guidance, a.guidance) {
                    (GuidanceSpec::Panhard(p), AxleGuidance::Panhard(ids)) => {
                        c.cylinder(ids.rod, p.axle, p.chassis, p.rod.radius);
                        match (p.support, ids.bar) {
                            (
                                PanhardSupport::PushPipe {
                                    pivot,
                                    portal_offset,
                                },
                                _,
                            ) => {
                                let lift = portal_offset * Vec3::Z;
                                outer += lift;
                                let spindle = spec.spindle.com + lift;
                                let end = Vec3::new(spindle.x, pivot.y, spindle.z);
                                c.cylinder(base.tube, end, pivot, r);
                            }
                            (
                                PanhardSupport::Planar {
                                    arm, chassis, axle, ..
                                },
                                Some(bar),
                            ) => {
                                let center = Vec3::new(chassis.x, 0., chassis.z);
                                for (body, side) in bar.arms.into_iter().zip(SIDES) {
                                    let end = mirror(chassis, side);
                                    c.cylinder(body, mirror(axle, side), end, arm.radius);
                                    c.cylinder(body, center, end, arm.radius);
                                }
                            }
                            _ => return None,
                        }
                    }
                    (GuidanceSpec::DeDion(d), AxleGuidance::DeDion(ids)) => {
                        let center = Vec3::new(outer.x, 0., outer.z);
                        c.cylinder(base.tube, center, d.connector, r);
                        // DeDionAxle::Create sets STABI_CON to the origin and leaves the read commented out.
                        let stabilizer = if compiled_quirks {
                            Some(Vec3::ZERO)
                        } else {
                            d.stabilizer
                        };
                        if let Some(p) = stabilizer {
                            c.across(base.tube, p, 0.5 * r);
                        }
                        let [lower, upper] = d.center_points;
                        c.cylinder(ids.center, lower, upper, d.radius);
                        for i in 0..2 {
                            c.cylinder(
                                ids.sides[i],
                                d.center_points[i],
                                d.chassis_points[i],
                                d.radius,
                            );
                        }
                    }
                    _ => return None,
                }
                c.across(base.tube, outer, r);
                if let (Some(spec), Some(bar)) = (&spec.steering, &base.steering) {
                    c.toe_bar(spec, bar);
                }
                elements(base.springs, base.shocks, COIL);
            }
            (Self::Truck(s), Axle::Truck(a)) => {
                let r = 0.5 * s.tube.radius;
                let outer = match &s.steering {
                    None => s.spindle.com,
                    Some(st) => (st.kingpin[0] + st.kingpin[1]) * 0.5,
                };
                c.across(a.tube, outer, s.tube.radius);
                let ball = Vec3::new(s.triangle.axle.x, 0., s.triangle.axle.z);
                for side in SIDES {
                    c.cylinder(a.triangle, ball, mirror(s.triangle.chassis, side), r);
                }
                for (body, side) in a.links.into_iter().zip(SIDES) {
                    c.cylinder(
                        body,
                        mirror(s.link.axle, side),
                        mirror(s.link.chassis, side),
                        r,
                    );
                }
                if let (Some(st), Some(ids)) = (&s.steering, a.steering) {
                    c.cylinder(ids.draglink, st.draglink_steering, st.draglink_bell, 0.02);
                    // The bell crank pin is vertical in the world.
                    let up = c.frame.rotation.conjugate().rotate(0.1 * Vec3::Z);
                    let bell = st.bell_axle;
                    c.cylinder(ids.bell_crank, bell - up, bell + up, 0.05);
                    for end in [
                        st.draglink_bell,
                        st.bell_tierod,
                        mirror(st.bell_tierod, -1.),
                    ] {
                        c.cylinder(ids.bell_crank, bell, end, 0.02);
                    }
                    for (i, side) in SIDES.into_iter().enumerate() {
                        let m = |p| mirror(p, side);
                        let knuckle = ids.knuckles[i];
                        c.cylinder(knuckle, m(st.kingpin[0]), m(st.kingpin[1]), 0.03);
                        c.cylinder(knuckle, m(outer), m(s.spindle.com), 0.03);
                        c.cylinder(knuckle, m(outer), m(st.knuckle_tierod), 0.03);
                        c.cylinder(
                            ids.tierods[i],
                            m(st.knuckle_tierod),
                            m(st.bell_tierod),
                            0.03,
                        );
                    }
                }
                elements(a.springs, a.shocks, COIL);
            }
            (Self::Solid(s), Axle::Solid(a)) => {
                let y = 0.5 * (s.kingpin[0].y + s.kingpin[1].y);
                let outer = Vec3::new(s.tube.com.x, y, s.tube.com.z);
                c.across(a.tube, outer, s.tube.radius);
                c.across(a.tierod, s.tierod_knuckle, s.tierod.radius);
                c.cylinder(
                    a.draglink,
                    s.draglink_chassis,
                    s.bell_draglink,
                    s.draglink.radius,
                );
                for ends in [[s.bell_draglink, s.bell_axle], [s.bell_axle, s.bell_tierod]] {
                    c.cylinder(a.bell_crank, ends[0], ends[1], s.bell_crank.radius);
                }
                c.cylinder(
                    a.trackbar,
                    s.trackbar_axle,
                    s.trackbar_chassis,
                    s.trackbar.radius,
                );
                for (i, side) in SIDES.into_iter().enumerate() {
                    let m = |p| mirror(p, side);
                    c.cylinder(
                        a.tube,
                        m(s.lower.axle),
                        m(s.upper.axle),
                        s.lower.body.radius,
                    );
                    let points = [s.kingpin[0], s.kingpin[1], s.tierod_knuckle].map(m);
                    c.hub(a.knuckles[i], &points, s.knuckle.radius);
                    for (body, link) in [(a.upper[i], &s.upper), (a.lower[i], &s.lower)] {
                        c.cylinder(body, m(link.axle), m(link.chassis), link.body.radius);
                    }
                }
                elements(a.springs, a.shocks, COIL);
            }
            (Self::Generic(s), Axle::Generic(a)) => {
                if let Some(points) = s.primaxx {
                    let radius = |name| number(name);
                    let housing = radius("getAxlehousingRadius")?;
                    let [frame_body, beam] = [*a.bodies.first()?, *a.bodies.get(1)?];
                    c.across(frame_body, points.outer, housing);
                    c.across(
                        beam,
                        points.beam_transverse,
                        radius("getTransversebeamRadius")?,
                    );
                    for (i, side) in SIDES.into_iter().enumerate() {
                        let m = |p| mirror(p, side);
                        // A side lists the knuckle, torque rod and lower beam, then the tie rod body if any.
                        let stride = a.bodies.len().checked_sub(2)? / 2;
                        let first = 2 + stride * i;
                        let &[knuckle, rod, lower] = a.bodies.get(first..first + 3)? else {
                            return None;
                        };
                        if let (4, Some(tierod)) = (stride, &s.tierod_body) {
                            let ends = [points.tierod_chassis, points.tierod].map(m);
                            c.cylinder(a.bodies[first + 3], ends[0], ends[1], tierod.radius);
                        }
                        c.cylinder(
                            frame_body,
                            m(points.beam_housing),
                            m(points.rod_housing),
                            0.5 * housing,
                        );
                        let ends = [points.upper, points.lower, points.tierod].map(m);
                        c.hub(knuckle, &ends, radius("getKnuckleRadius")?);
                        c.cylinder(
                            rod,
                            m(points.rod_housing),
                            m(points.rod_chassis),
                            radius("getTorquerodRadius")?,
                        );
                        let r = radius("getLowerbeamRadius")?;
                        c.cylinder(lower, m(points.beam_chassis), m(points.beam_housing), r);
                        c.cylinder(lower, m(points.beam_housing), m(points.beam_transverse), r);
                    }
                    for &id in &a.springs {
                        links.extend([COIL, LinkShape::Segment].map(|s| VisualLink::Tsda(id, s)));
                    }
                }
                for (&body, shapes) in a.bodies.iter().zip(s.body_shapes()) {
                    for shape in shapes {
                        match *shape {
                            Primitive::Sphere { center, radius } => spheres.push(VisualSphere {
                                body,
                                center,
                                radius,
                            }),
                            Primitive::Box { frame, size } => {
                                boxes.push(VisualBox { body, frame, size });
                            }
                            Primitive::Cylinder { ends, radius } => {
                                c.cylinders.push(VisualCylinder { body, ends, radius });
                            }
                        }
                    }
                }
                for (&id, shape) in a.springs.iter().zip(s.spring_shapes()) {
                    links.extend(shape.map(|shape| VisualLink::Tsda(id, shape)));
                }
                links.extend(
                    a.distances
                        .iter()
                        .map(|&id| VisualLink::Distance(id, LinkShape::Segment)),
                );
            }
            (Self::Double(s), Axle::Double(a)) => {
                for (i, side) in SIDES.into_iter().enumerate() {
                    let m = |p| mirror(p, side);
                    let ends = [s.lower.points.upright, s.upper.points.upright, s.tierod[1]].map(m);
                    let center = m((s.spindle.com + s.upright.com) * 0.5);
                    c.star(a.uprights[i], center, &ends, s.upright.radius);
                    c.arm(a.upper[i], &s.upper, side);
                    c.arm(a.lower[i], &s.lower, side);
                    if let (Some(ids), Some(rod)) = (a.links, &s.tierod_body) {
                        c.cylinder(ids[i].body, m(s.tierod[0]), m(s.tierod[1]), rod.radius);
                    }
                }
                elements(a.springs, a.shocks, coil(2. * s.lower.radius, 15.));
                let rods = a.tierods.into_iter().flatten();
                links.extend(rods.map(|id| VisualLink::Distance(id, LinkShape::Segment)));
            }
            (Self::Reduced(s), Axle::Reduced(a)) => {
                for (i, side) in SIDES.into_iter().enumerate() {
                    let m = |p| mirror(p, side);
                    let ends = [s.lower.upright, s.upper.upright, s.tierod[1]].map(m);
                    let center = m((s.spindle.com + s.upright.com) * 0.5);
                    c.star(a.uprights[i], center, &ends, s.upright.radius);
                }
                links.extend(a.shocks.map(|id| VisualLink::Tsda(id, COIL)));
                let rods = a.rods.into_iter().flatten();
                links.extend(rods.map(|id| VisualLink::Distance(id, LinkShape::Segment)));
            }
            (Self::Strut(s), Axle::Strut(a)) => {
                for (i, side) in SIDES.into_iter().enumerate() {
                    let m = |p| mirror(p, side);
                    let ends = [s.lower.points.upright, s.spring.upright, s.tierod[1]].map(m);
                    let center = m((s.spindle.com + s.upright.com) * 0.5);
                    c.star(a.uprights[i], center, &ends, s.upright.radius);
                    c.cylinder(
                        a.struts[i],
                        m(s.spring.chassis),
                        m(s.spring.upright),
                        s.strut.radius,
                    );
                    c.arm(a.lower[i], &s.lower, side);
                    if let (Some(ids), Some(rod)) = (a.links, &s.tierod_body) {
                        c.cylinder(ids[i].body, m(s.tierod[0]), m(s.tierod[1]), rod.radius);
                    }
                }
                elements(a.springs, a.shocks, COIL);
                let rods = a.tierods.into_iter().flatten();
                links.extend(rods.map(|id| VisualLink::Distance(id, LinkShape::Segment)));
            }
            (Self::Multi(s), Axle::Multi(a)) => {
                for (i, side) in SIDES.into_iter().enumerate() {
                    let m = |p| mirror(p, side);
                    let ends = [
                        s.upper.points.upright,
                        s.lateral.upright,
                        s.trailing.upright,
                        s.tierod[1],
                        s.upright.com,
                    ];
                    c.hub(a.uprights[i], &ends.map(m), s.upright.radius);
                    c.arm(a.upper[i], &s.upper, side);
                    let rod = &s.lateral;
                    c.cylinder(a.lateral[i], m(rod.upright), m(rod.chassis), rod.radius);
                    let (rod, middle) = (&s.trailing, s.spring.arm);
                    c.cylinder(a.trailing[i], m(rod.chassis), m(middle), rod.radius);
                    c.cylinder(a.trailing[i], m(middle), m(rod.upright), rod.radius);
                    if let (Some(ids), Some(rod)) = (a.links, &s.tierod_body) {
                        c.cylinder(ids[i].body, m(s.tierod[0]), m(s.tierod[1]), rod.radius);
                    }
                }
                elements(a.springs, a.shocks, COIL);
                let rods = a.tierods.into_iter().flatten();
                links.extend(rods.map(|id| VisualLink::Distance(id, LinkShape::Segment)));
            }
            (Self::Three(s), Axle::Three(a)) => {
                for (i, side) in SIDES.into_iter().enumerate() {
                    let m = |p| mirror(p, side);
                    let arm = &s.arm;
                    c.cylinder(a.arms[i], m(arm.chassis), m(arm.com), arm.radius);
                    c.cylinder(a.arms[i], m(arm.spindle), m(arm.com), arm.radius);
                    c.rays(
                        a.arms[i],
                        m(arm.spindle),
                        &[s.upper.arm, s.lower.arm].map(m),
                        arm.radius,
                    );
                    for (body, link) in [(a.upper[i], &s.upper), (a.lower[i], &s.lower)] {
                        c.cylinder(body, m(link.chassis), m(link.com), link.radius);
                        c.cylinder(body, m(link.arm), m(link.com), link.radius);
                    }
                }
                elements(a.springs, a.shocks, COIL);
            }
            (Self::Semi(s), Axle::Semi(a)) => {
                for (body, side) in a.arms.into_iter().zip(SIDES) {
                    let m = |p| mirror(p, side);
                    let arm = &s.arm;
                    for end in [arm.outer, arm.inner] {
                        c.cylinder(body, m(end), m(arm.spindle), arm.radius);
                    }
                    c.rays(body, m(arm.spindle), &[m(s.spindle.com)], arm.radius);
                }
                elements(a.springs, a.shocks, COIL);
            }
            (Self::Single(s), Axle::Single(a)) => {
                for (i, side) in SIDES.into_iter().enumerate() {
                    let m = |p| mirror(p, side);
                    let ends = [s.spindle.com, s.arm.upright, s.tierod[1]].map(m);
                    c.rays(a.uprights[i], m(s.upright.com), &ends, s.upright.radius);
                    let (body, r) = (a.arms[i], s.arm.radius);
                    c.cylinder(body, m(s.arm.chassis), m(s.arm.upright), r);
                    // The inner pivot along the X axis of the arm.
                    let pivot = c.local(body, m(s.arm.chassis));
                    c.cylinders.push(VisualCylinder {
                        body,
                        ends: [pivot + r * Vec3::X, pivot - r * Vec3::X],
                        radius: r,
                    });
                    if let (Some(ids), Some(rod)) = (a.links, &s.tierod_body) {
                        c.cylinder(ids[i].body, m(s.tierod[0]), m(s.tierod[1]), rod.radius);
                    }
                }
                for shape in [coil(0.04, 15.), LinkShape::Segment] {
                    links.extend(a.shocks.map(|id| VisualLink::Tsda(id, shape)));
                }
                let rods = a.tierods.into_iter().flatten();
                links.extend(rods.map(|id| VisualLink::Distance(id, LinkShape::Segment)));
            }
            _ => return None,
        }
        let known = c.known && c.cylinders.iter().all(|s| world.body(s.body).is_some());
        let finite = c
            .cylinders
            .iter()
            .all(|s| s.radius.is_finite() && s.ends.iter().all(|p| p.is_finite()));
        (known && finite).then_some(VisualShapes {
            cylinders: c.cylinders,
            spheres,
            boxes,
            links,
        })
    }
}

impl ToeBarSpec {
    /// The left end of the axle tube of a steered axle: the kingpin height is that of the tube center.
    fn outer(&self, tube: Vec3) -> Vec3 {
        Vec3::new(tube.x, 0.5 * (self.lower.y + self.upper.y), tube.z)
    }
}

/// The left hardpoints of a HendricksonPRIMAXX file that its shapes join.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct PrimaxxPoints {
    /// End of the axle housing.
    pub outer: Vec3,
    pub upper: Vec3,
    pub lower: Vec3,
    pub tierod: Vec3,
    /// Inboard end of the tie rod.
    pub tierod_chassis: Vec3,
    pub rod_chassis: Vec3,
    pub rod_housing: Vec3,
    pub beam_chassis: Vec3,
    pub beam_housing: Vec3,
    pub beam_transverse: Vec3,
}

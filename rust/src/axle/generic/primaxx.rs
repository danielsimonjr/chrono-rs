//! Translate the hardpoints of ChHendricksonPRIMAXX into the same body and
//! connection lists as the generic suspension. This follows the incomplete
//! C++ assembly, including the unconnected transverse beam.
use super::{Component, Connection, GenericSpec, Kind, Pivot, Spindle, Spring, Target};
use crate::{
    axle::{mirror, shapes::PrimaxxPoints, TierodSpec, Upright},
    math::{Frame, Quat, Vec3},
    tsda::ForceLaw,
    vehicle_json::Object,
};
use std::f64::consts::FRAC_PI_2;

#[cfg(test)]
mod tests;

const CHASSIS: &str = "Chassis Attachment Point";
const HOUSING: &str = "Axle Housing Attachment Point";
const TRANSVERSE: &str = "Transverse Beam Attachment Point";
const LOWER: &str = "Lower Attachment Point";
const UPPER: &str = "Upper Attachment Point";

fn component(part: &Object, side: f64, rotation: Quat) -> Option<Component> {
    let body = Upright::from_object(part)?;
    body.valid().then(|| Component {
        key: Default::default(),
        shapes: Vec::new(),
        frame: Frame::new(mirror(body.com, side), rotation),
        mass: body.mass,
        inertia: body.inertia,
    })
}

fn unit(v: Vec3) -> Option<Vec3> {
    v.norm().is_normal().then(|| v.normalized())
}

// The long axis of each arm is Z. Its Y axis is normal to the plane
// through its ends and the other arm's housing point.
fn arm_rotation(normal: Vec3, span: Vec3) -> Option<Quat> {
    let y = unit(normal)?;
    let z = unit(span)?;
    (y.dot(z).abs() < 1e-10).then(|| Quat::from_axes(y.cross(z), y, z))
}

fn kingpin(upper: Vec3, lower: Vec3, spindle: Vec3) -> Option<Frame> {
    let z = unit(upper - lower)?;
    let x = unit((upper - spindle).cross(lower - spindle))?;
    let center = 0.5 * upper + 0.5 * lower;
    (x.dot(z).abs() < 1e-10).then(|| Frame::new(center, Quat::from_axes(x, z.cross(x), z)))
}

fn shock(part: &Object, end: &str) -> Option<Spring> {
    if !part.only_keys(&[
        "Location Chassis",
        end,
        "Free Length",
        "Spring Coefficient",
        "Spring Curve Data",
        "Damping Coefficient",
        "Damping Curve Data",
        "Degressivity Compression",
        "Degressivity Expansion",
        "Minimum Length",
        "Maximum Length",
        "Deformation",
        "Map Data",
        "Preload",
    ]) {
        return None;
    }
    let a = part.vector("Location Chassis")?;
    let b = part.vector(end)?;
    if !(b - a).norm().is_normal() {
        return None;
    }
    Some(Spring {
        name: String::new(),
        side: 2,
        points: [a, b],
        law: ForceLaw::from_object_allowing_overlap(part)?,
        // InitializeSide registers a force functor without calling SetRestLength.
        // ChLinkTSDA therefore uses the initial distance despite the Free Length.
        auto_length: true,
        shape: None,
    })
}

pub(super) fn from_object(root: &Object) -> Option<GenericSpec> {
    if !root.only_keys(&[
        "Name",
        "Type",
        "Template",
        "Output",
        "Spindle",
        "Axle Housing",
        "Transverse Beam",
        "Knuckle",
        "Torque Rod",
        "Lower Beam",
        "Tierod",
        "Shock Axle Housing",
        "Shock Lower Beam",
        "Axle",
    ]) {
        return None;
    }
    let spindle = root.object("Spindle")?;
    let axle = root.object("Axle")?;
    let housing = root.object("Axle Housing")?;
    let beam = root.object("Transverse Beam")?;
    let knuckle = root.object("Knuckle")?;
    let rod = root.object("Torque Rod")?;
    let lower = root.object("Lower Beam")?;
    let tierod = root.object("Tierod")?;
    let rigid = &["Mass", "COM", "Inertia", "Radius"];
    if !spindle.only_keys(&["Mass", "COM", "Inertia", "Radius", "Width"])
        || !axle.only_keys(&["Inertia"])
        || !housing.only_keys(rigid)
        || !beam.only_keys(rigid)
        || !knuckle.only_keys(&["Mass", "COM", "Inertia", "Radius", LOWER, UPPER])
        || !rod.only_keys(&["Mass", "COM", "Inertia", "Radius", CHASSIS, HOUSING])
        || !lower.only_keys(&[
            "Mass", "COM", "Inertia", "Radius", CHASSIS, HOUSING, TRANSVERSE,
        ])
        || !tierod.only_keys(&[
            "Location Chassis",
            "Location Knuckle",
            "Mass",
            "Radius",
            "Inertia",
            "Bushing Data",
        ])
    {
        return None;
    }
    // HendricksonPRIMAXX::Create reads the "Bushing Data" of a tie rod body only.
    let (tierod_body, tierod_bushing) = TierodSpec::body_from_object(tierod)?;
    if tierod_body.is_some_and(|b| !b.valid_body()) || tierod_bushing.is_some_and(|b| !b.valid()) {
        return None;
    }

    // The transverse attachment point is read by HendricksonPRIMAXX::Create.
    // InitializeSide never creates the corresponding spherical joints.
    lower.vector(TRANSVERSE)?;
    let shocks = [
        shock(root.object("Shock Axle Housing")?, "Location Axle Housing")?,
        shock(root.object("Shock Lower Beam")?, "Location Lower Beam")?,
    ];
    let tie = [
        tierod.vector("Location Chassis")?,
        tierod.vector("Location Knuckle")?,
    ];
    if !(tie[1] - tie[0]).norm().is_normal() {
        return None;
    }
    let mut spec = GenericSpec {
        template: super::super::Template::HendricksonPrimaxx,
        spindle: Spindle::from_object(spindle)?,
        axle_inertia: axle.number("Inertia")?,
        steerable: true,
        independent: false,
        toe: 0.,
        camber: 0.,
        antiroll: None,
        bodies: vec![
            component(housing, 1., Quat::IDENTITY)?,
            component(beam, 1., Quat::IDENTITY)?,
        ],
        attachments: [Target::Chassis; 2],
        joints: Vec::with_capacity(10),
        distances: Vec::with_capacity(2),
        springs: Vec::with_capacity(4),
        torsions: Vec::new(),
        parts: vec![
            ("Axlehousing", Upright::from_object(housing)?, true),
            ("Transversebeam", Upright::from_object(beam)?, true),
            ("Knuckle", Upright::from_object(knuckle)?, false),
            ("Torquerod", Upright::from_object(rod)?, false),
            ("Lowerbeam", Upright::from_object(lower)?, false),
        ],
        primaxx: Some(PrimaxxPoints {
            outer: Vec3::new(
                housing.vector("COM")?.x,
                0.5 * (knuckle.vector(UPPER)?.y + knuckle.vector(LOWER)?.y),
                housing.vector("COM")?.z,
            ),
            upper: knuckle.vector(UPPER)?,
            lower: knuckle.vector(LOWER)?,
            tierod: tie[1],
            tierod_chassis: tie[0],
            rod_chassis: rod.vector(CHASSIS)?,
            rod_housing: rod.vector(HOUSING)?,
            beam_chassis: lower.vector(CHASSIS)?,
            beam_housing: lower.vector(HOUSING)?,
            beam_transverse: lower.vector(TRANSVERSE)?,
        }),
        tierod_body,
        tierod_bushing,
    };
    let axle_body = Target::Body(0);
    // Both chassis pivots on both sides use chassis rotation times Rx(pi/2).
    let hinge = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let point = |p| mirror(p, side);
        let ra = point(rod.vector(HOUSING)?);
        let rc = point(rod.vector(CHASSIS)?);
        let la = point(lower.vector(HOUSING)?);
        let lc = point(lower.vector(CHASSIS)?);
        let rod_rotation = arm_rotation((ra - la).cross(rc - la), rc - ra)?;
        let lower_rotation = arm_rotation((lc - ra).cross(la - ra), lc - la)?;
        let pin = kingpin(
            point(knuckle.vector(UPPER)?),
            point(knuckle.vector(LOWER)?),
            point(spec.spindle.com),
        )?;

        let first = spec.bodies.len();
        let [knuckle_body, rod_body, lower_body] = [first, first + 1, first + 2].map(Target::Body);
        spec.bodies.extend([
            component(knuckle, side, Quat::IDENTITY)?,
            component(rod, side, rod_rotation)?,
            component(lower, side, lower_rotation)?,
        ]);
        spec.attachments[i] = knuckle_body;
        let joint = |a, b, kind, frame| Connection {
            key: Default::default(),
            ends: [a, b],
            element: Pivot {
                kind,
                frame,
                bushing: None,
                world_axes: false,
            },
        };
        spec.joints.extend([
            joint(axle_body, knuckle_body, Kind::Revolute, pin),
            joint(
                axle_body,
                rod_body,
                Kind::Spherical,
                Frame::new(ra, Quat::IDENTITY),
            ),
            joint(
                axle_body,
                lower_body,
                Kind::Spherical,
                Frame::new(la, Quat::IDENTITY),
            ),
            joint(
                Target::Chassis,
                rod_body,
                Kind::Revolute,
                Frame::new(rc, hinge),
            ),
            joint(
                Target::Chassis,
                lower_body,
                Kind::Revolute,
                Frame::new(lc, hinge),
            ),
        ]);
        if let Some(body) = tierod_body {
            // ChHendricksonPRIMAXX.cpp:298-324: the body has Z along the rod and X in the plane of the rod and chassis
            // X; a spherical joint on the world axes joins it to the knuckle and a universal joint on the body axes to
            // the steering link or chassis, both bushings with the tie rod bushing data.
            let [inboard, outboard] = tie.map(point);
            let z = unit(outboard - inboard)?;
            let y = unit(z.cross(Vec3::X))?;
            let rotation = Quat::from_axes(y.cross(z), y, z);
            let rod_body = Target::Body(spec.bodies.len());
            spec.bodies.push(Component {
                key: Default::default(),
                shapes: Vec::new(),
                frame: Frame::new((inboard + outboard) * 0.5, rotation),
                mass: body.mass,
                inertia: body.inertia,
            });
            let pivot = |a, b, kind, frame, world_axes| Connection {
                key: Default::default(),
                ends: [a, b],
                element: Pivot {
                    kind,
                    frame,
                    bushing: tierod_bushing,
                    world_axes,
                },
            };
            spec.joints.extend([
                pivot(
                    knuckle_body,
                    rod_body,
                    Kind::Spherical,
                    Frame::new(outboard, Quat::IDENTITY),
                    true,
                ),
                pivot(
                    Target::SteeringOrChassis,
                    rod_body,
                    Kind::Universal,
                    Frame::new(inboard, rotation),
                    false,
                ),
            ]);
        } else {
            spec.distances.push(Connection {
                key: Default::default(),
                ends: [Target::SteeringOrChassis, knuckle_body],
                element: tie.map(point),
            });
        }
        // ChHendricksonPRIMAXX::ReportSuspensionForce lists ShockLB, then ShockAH.
        for (mut spring, name) in shocks.clone().into_iter().zip(["ShockAH", "ShockLB"]).rev() {
            spring.points = spring.points.map(point);
            spring.name = name.to_string();
            spring.side = i;
            // Even Shock Lower Beam uses the housing body in InitializeSide.
            spec.springs.push(Connection {
                key: (spring.name.clone(), i),
                ends: [Target::Chassis, axle_body],
                element: spring,
            });
        }
    }
    spec.valid().then_some(spec)
}

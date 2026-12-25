//! The belts of band tracks with ANCF webs ([track::AncfBelt]): the mesh with its links, contact surface and inertia,
//! and its motion without wheels.
use super::geometry::{Input, INPUT};
use super::track_parts::{catalog, MAX_OUTPUT};
use crate::driveline::track::{
    AncfBelt, AncfContact, AncfElementType, AncfLayers, AncfMotion, AncfWeb, BandShoe, BandWeb,
    TrackAssemblyParts, TrackShoe,
};
use crate::math::{Frame, Quat, Vec3};
use crate::tire_fea::links::ContactSurface;

/// Largest number of shoes of [track_ancf_motion].
const MAX_MOTION_SHOES: usize = 64;
/// Largest number of steps of one [track_ancf_motion] call.
const MAX_MOTION_STEPS: usize = 64;

fn flag(v: f64) -> Option<bool> {
    (v == 0. || v == 1.).then_some(v == 1.)
}

fn count(v: f64, limit: usize) -> Option<usize> {
    (v >= 1. && v <= limit as f64 && v.fract() == 0.).then_some(v as usize)
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn quat(v: &[f64]) -> Quat {
    Quat::new(v[0], v[1], v[2], v[3])
}

// The frame as given: Frame::new would scale a rotation that is no unit quaternion, which the belt refuses.
fn frame(v: &[f64]) -> Frame {
    Frame {
        position: vec3(v),
        rotation: quat(&v[3..]),
    }
}

fn put(out: &mut Vec<f64>, v: Vec3) {
    out.extend([v.x, v.y, v.z]);
}

fn put_frame(out: &mut Vec<f64>, f: Frame) {
    put(out, f.position);
    let q = f.rotation;
    out.extend([q.w, q.x, q.y, q.z]);
}

// The parts of the catalog, with the web of the shoe replaced by the element type (0 or 1), the
// elements along and across it and the curvature flag unless the type is -1.
fn parts(web: &[f64]) -> Option<(TrackAssemblyParts, BandShoe, AncfWeb)> {
    let mut parts = INPUT.with_borrow(|bytes| catalog(std::str::from_utf8(bytes).ok()?))?;
    let TrackShoe::Band(shoe) = &mut parts.shoe else {
        return None;
    };
    let mut own = *shoe.ancf()?;
    if web[0] != -1. {
        own.element = if flag(web[0])? {
            AncfElementType::Ancf8
        } else {
            AncfElementType::Ancf4
        };
        let limit = crate::driveline::track::MAX_ANCF_ELEMENTS;
        own.elements = [count(web[1], limit)?, count(web[2], limit)?];
        own.constrain_curvature = flag(web[3])?;
        shoe.web = BandWeb::Ancf(own);
    }
    let shoe = BandShoe::clone(shoe);
    Some((parts, shoe, own))
}

// The numbers of a belt stay within the limit. Two triangles or six for each element.
pub(super) fn belt_fits(web: &AncfWeb, contact: AncfContact, shoes: usize) -> bool {
    let elements = web.elements[0] * web.elements[1];
    let faces = if contact == AncfContact::TriangleMesh {
        18
    } else {
        0
    };
    let per_shoe = 20 + 12 * web.node_count() + (8 + faces) * elements + 40 * web.elements[1];
    shoes.checked_mul(per_shoe).is_some_and(|n| n <= MAX_OUTPUT)
}

// The numbers that [track_ancf_belt] returns, for the layers of the assembly file.
pub(super) fn belt_numbers(belt: &AncfBelt, layers: &AncfLayers, quirks: bool) -> Option<Vec<f64>> {
    let inertias = belt.inertias(quirks)?;
    let mesh = belt.mesh();
    let first = mesh.elements.first()?;
    let (faces, radius): (&[[usize; 3]], f64) = match belt.contact() {
        None => (&[], 0.),
        Some(ContactSurface::Nodes(radius)) => (&[], *radius),
        Some(ContactSurface::Faces(faces, radius)) => (faces, *radius),
    };
    let sizes = [
        belt.shoe_count(),
        mesh.nodes.len(),
        mesh.elements.len(),
        first.nodes.len(),
        belt.connections().len(),
        faces.len(),
    ];
    let mut out: Vec<f64> = sizes.iter().map(|&n| n as f64).collect();
    out.push(radius);
    out.extend(belt.counts().map(|n| n as f64));
    out.extend(first.lengths);
    out.extend(first.layers.iter().map(|l| l.thickness));
    out.extend(first.layers.iter().map(|l| l.angle_deg));
    let layers = if quirks { layers.compiled() } else { *layers }.to_numbers();
    out.extend(&layers[..20]);
    out.extend(&layers[23..]);
    for (&tread, part) in belt.treads().iter().zip(&inertias) {
        put_frame(&mut out, tread);
        out.push(part.mass);
        put(&mut out, part.com.position);
        out.extend(part.inertia.as_flattened());
    }
    for (now, flat) in belt.nodes().iter().zip(&mesh.nodes) {
        for v in [now.position, now.slope, now.curvature, flat.slope] {
            put(&mut out, v);
        }
    }
    out.extend(
        mesh.elements
            .iter()
            .flat_map(|e| &e.nodes)
            .map(|&n| n as f64),
    );
    for c in belt.connections() {
        out.extend([c.node as f64, c.tread as f64]);
        put_frame(&mut out, Frame::new(c.point, c.rotation));
        out.push(f64::from(c.fixed_curvature));
    }
    out.extend(faces.as_flattened().iter().map(|&n| n as f64));
    Some(out)
}

/// The belt of a TrackAssemblyBandANCF file, [AncfBelt::assemble]. The text is the catalog of `track_assembly`. The
/// numbers are the element type (0 for 4 nodes, 1 for 8, -1 for the web of the shoe file), the elements along and
/// across a web and 1 for a held curvature, the contact surface (0 none, 1 nodes, 2 triangles), 1 for the compiled
/// quirks, the chassis frame (position xyz, rotation e0 e1 e2 e3) and the location of the assembly in it. Return
///
/// - the counts of shoes, nodes, elements, nodes of an element, links and contact triangles, the contact radius
///   (0 without contact) and the four numbers of [AncfBelt::counts];
/// - the lengths of an element, and the thickness and the fibre angle in degrees of its three layers;
/// - the density, E, nu and G of the rubber and of the steel, the structural damping, and the friction, restitution,
///   normal stiffness and normal damping of the contact material;
/// - per shoe the frame of the tread, the mass, the centre of mass in that frame and the inertia (9);
/// - per node the position, the slope and the curvature, then its slope in the unstressed shape;
/// - per element its nodes;
/// - per link the node, the tread, the point and the rotation in the frame of the tread, and 1 for a held curvature;
/// - per triangle its nodes.
///
/// Returns 0 with the input kept for invalid input and for more than 2^20 numbers.
#[no_mangle]
pub extern "C" fn track_ancf_belt() -> usize {
    let input = Input::take();
    let out = (|| {
        let v = <&[f64; 16]>::try_from(&input[..]).ok()?;
        let contact = match v[4] {
            0. => AncfContact::None,
            1. => AncfContact::NodeCloud,
            2. => AncfContact::TriangleMesh,
            _ => return None,
        };
        let quirks = flag(v[5])?;
        let (parts, _, web) = parts(&v[..4])?;
        // Before the belt takes memory.
        if !belt_fits(&web, contact, parts.description.shoes.count) {
            return None;
        }
        let belt = AncfBelt::assemble(&parts, frame(&v[6..]), vec3(&v[13..]), contact, quirks)?;
        belt_numbers(&belt, &parts.description.web?, quirks)
    })();
    out.map_or(0, |out| input.publish_within(out, MAX_OUTPUT))
}

/// The motion of a closed belt of ANCF band shoes without wheels and contacts, [AncfMotion]. The text is the catalog of
/// `track_assembly`, which gives the shoe and the layers. The numbers are the element type, elements and curvature flag as
/// for [track_ancf_belt], 1 for the compiled quirks, the gravity in m/s2, the rotation of the chassis, the time step in s,
/// the steps (at most 64) and the shoes (2 to 64), then per shoe 1 for a fixed tread and the frames of the tread and of the
/// centre of the web. Return per step and shoe the frame of the tread and [AncfMotion::tension] in N, then per node its
/// position and slope and, for 8-node elements, its curvature after the last step. Returns 0 with the input kept for
/// invalid input, a step that fails and more than 2^20 numbers.
#[no_mangle]
pub extern "C" fn track_ancf_motion() -> usize {
    let input = Input::take();
    let out = (|| {
        let (head, rest) = input.split_first_chunk::<15>()?;
        let quirks = flag(head[4])?;
        let steps = count(head[13], MAX_MOTION_STEPS)?;
        let shoes = count(head[14], MAX_MOTION_SHOES)?;
        let (rows, odd) = rest.as_chunks::<15>();
        if rows.len() != shoes || !odd.is_empty() {
            return None;
        }
        let fixed = rows
            .iter()
            .map(|r| flag(r[0]))
            .collect::<Option<Vec<_>>>()?;
        let frames: Vec<_> = rows
            .iter()
            .map(|r| [frame(&r[1..]), frame(&r[8..])])
            .collect();
        let (parts, shoe, web) = parts(&head[..4])?;
        let nodes = shoes.checked_mul(web.node_count())?;
        if 10 * steps * shoes + nodes.checked_mul(9)? > MAX_OUTPUT {
            return None;
        }
        let layers = parts.description.web?;
        let layers = if quirks { layers.compiled() } else { layers };
        let belt = AncfBelt::new(&shoe, &layers, AncfContact::None, quat(&head[8..]), &frames)?;
        let mut motion = AncfMotion::new(&belt, vec3(&head[5..]), &fixed, quirks)?;
        let mut out = Vec::with_capacity(10 * steps * shoes + 9 * nodes);
        for _ in 0..steps {
            if !motion.step(head[12]) {
                return None;
            }
            for s in 0..shoes {
                put_frame(&mut out, motion.tread(s)?);
                put(&mut out, motion.tension(s)?);
            }
        }
        for n in 0..nodes {
            out.extend(motion.node(n)?);
        }
        Some(out)
    })();
    out.map_or(0, |out| input.publish_within(out, MAX_OUTPUT))
}

/// [AncfBelt::visual_shapes] of the visualization type `vis` (its index in `VisualizationType::ALL`): the count of shapes, then per
/// shape 1 for a surface, its data type, the range of its colours, 1 for shrunk elements and their factor, 1 for smooth
/// faces, 1 for a wire frame, 1 for the undeformed shape, and 1 for dots at the nodes and their size in m.
/// Returns 0 for another type.
#[no_mangle]
pub extern "C" fn track_ancf_shapes(vis: u32) -> usize {
    use crate::mbs_yaml::utils::VisualizationType;
    let Some(&vis) = VisualizationType::ALL.get(vis as usize) else {
        return 0;
    };
    let shapes = AncfBelt::visual_shapes(vis);
    let mut out = vec![shapes.len() as f64];
    for s in shapes {
        out.push(f64::from(s.surface.is_some()));
        let surface = s.surface.map_or([0.; 7], |f| {
            [
                f64::from(f.data as u8),
                f.range[0],
                f.range[1],
                f64::from(f.shrink.is_some()),
                f.shrink.unwrap_or(0.),
                f64::from(f.smooth),
                f64::from(f.undeformed),
            ]
        });
        out.extend(surface);
        out.extend([
            f64::from(s.wireframe),
            f64::from(s.node_dots.is_some()),
            s.node_dots.unwrap_or(0.),
        ]);
    }
    Input::take().publish_within(out, MAX_OUTPUT)
}

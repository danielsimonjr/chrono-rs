//! The boundary contact, the bounding box and the internal state of the held ChFfrfBody at the Wasm boundary.
use super::super::geometry::{index, pose, Input};
use super::body::{publish, refused, with_body};
use crate::{
    chrono_io::checkpoint_block::{CheckpointEntry, CheckpointReader, CheckpointWriter},
    ffrf::body::{Body, BodyError, ContactMaterial, ContactSettings},
    math::Vec3,
    physics::{HertzMaterial, Material, PhysicalSmcLaw, Smc, SmcMaterial},
};

fn bad() -> BodyError {
    BodyError("FFRF contact data has an invalid size".into())
}

fn vector(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

/// Friction, restitution, Young's modulus (Pa), Poisson ratio, kn, kt, gn and gt.
fn material(v: &[f64]) -> ContactMaterial {
    ContactMaterial {
        material: Material {
            friction: Some(v[0]),
            restitution: Some(v[1]),
            ..Material::default()
        },
        hertz: HertzMaterial {
            young: v[2],
            poisson: v[3],
        },
        smc: SmcMaterial {
            kn: v[4],
            kt: v[5],
            gn: v[6],
            gt: v[7],
            ..SmcMaterial::default()
        },
    }
}

/// The settings of ChSystemSMC for the contacts of the body: the collision envelope and the safe margin of the boxes (m),
/// `UseMaterialProperties`, and the force law, 0 ChDefaultContactForceTorqueSMC, 1 and 2 ChContactForcePhysicalSMC with the
/// Hooke and the Hertz law.
#[no_mangle]
pub extern "C" fn ffrf_body_contact(
    envelope: f64,
    margin: f64,
    properties: bool,
    law: u32,
) -> bool {
    let settings = ContactSettings {
        smc: Smc {
            use_material_properties: properties,
            ..Smc::default()
        },
        envelope,
        margin,
    };
    let law = match law {
        0 => None,
        1 => Some(PhysicalSmcLaw::Hooke),
        2 => Some(PhysicalSmcLaw::Hertz),
        _ => return refused(BodyError("FFRF contact force law is unknown".into())),
    };
    with_body(|b| b.set_contact(settings, law)).map_or_else(refused, |()| true)
}

fn id(result: Result<usize, BodyError>) -> i32 {
    result.map_or_else(
        |e| {
            refused(e);
            -1
        },
        |i| i as i32,
    )
}

/// `AddContactNodeCloud` with the point radius `radius` (m). DATA holds the eight values of the material, then the boundary
/// nodes, none for all. Returns the index of the surface, or -1 with the message.
#[no_mangle]
pub extern "C" fn ffrf_body_node_cloud(radius: f64) -> i32 {
    let input = Input::take();
    id(with_body(|b| {
        let (values, nodes) = input.split_first_chunk::<8>().ok_or_else(bad)?;
        if nodes.len() > b.boundary_nodes().len() {
            return Err(bad());
        }
        let nodes = nodes.iter().map(|&x| index(x).ok_or_else(bad));
        let nodes = nodes.collect::<Result<Vec<_>, _>>()?;
        b.add_contact_node_cloud(material(values), radius, &nodes)
    }))
}

/// A box that the surfaces touch. DATA holds its frame (position, wxyz), side lengths (m), mass (kg) and material. Returns
/// its index, or -1 with the message.
#[no_mangle]
pub extern "C" fn ffrf_body_contact_box() -> i32 {
    let input = Input::take();
    id(with_body(|b| {
        let v: &[f64; 19] = input[..].try_into().map_err(|_| bad())?;
        let place = pose(v[..7].try_into().map_err(|_| bad())?);
        b.add_contact_box(&place, vector(&v[7..]), v[10], material(&v[11..]))
    }))
}

/// Move the box `index`. DATA holds its frame (position, wxyz), velocity (m/s) and local angular velocity (rad/s).
#[no_mangle]
pub extern "C" fn ffrf_body_move_box(index: usize) -> bool {
    let input = Input::take();
    let done = with_body(|b| {
        let v: &[f64; 13] = input[..].try_into().map_err(|_| bad())?;
        let place = pose(v[..7].try_into().map_err(|_| bad())?);
        b.move_contact_box(index, &place, vector(&v[7..]), vector(&v[10..]))
    });
    done.map_or_else(refused, |()| true)
}

/// Find the contacts at the current state and hold their forces for a step of `dt` (s).
#[no_mangle]
pub extern "C" fn ffrf_body_compute_contacts(dt: f64) -> bool {
    with_body(|b| b.compute_contacts(dt).map(drop)).map_or_else(refused, |()| true)
}

/// Fields 18 to 20 of [super::body::ffrf_body_get]: the contacts, 17 values each (surface, node, box, the point on the
/// surface and on the box, the normal from the surface to the box, the distance, the effective radius and the force on the
/// box), `GetTotalAABB` (minimum, maximum) and the entries of `SaveInternalState`.
pub(super) fn get(b: &Body, field: usize) -> Result<Vec<f64>, BodyError> {
    let unknown = || BodyError("FFRF body field is unknown".into());
    Ok(match field {
        18 => {
            let values = b.contacts().iter().flat_map(|c| {
                [c.cloud as f64, c.node as f64, c.contact_box as f64]
                    .into_iter()
                    .chain(c.point_surface)
                    .chain(c.point_box)
                    .chain(c.normal)
                    .chain([c.distance, c.effective_radius])
                    .chain(c.force)
            });
            values.collect()
        }
        19 => {
            let a = b.total_aabb();
            vec![a.min.x, a.min.y, a.min.z, a.max.x, a.max.y, a.max.z]
        }
        20 => {
            let mut writer = CheckpointWriter::default();
            b.save_internal_state(&mut writer).ok_or_else(unknown)?;
            let number = |e: &CheckpointEntry| match e {
                CheckpointEntry::Number(v) => Ok(*v),
                CheckpointEntry::Bytes(_) => Err(unknown()),
            };
            writer
                .entries()
                .iter()
                .map(number)
                .collect::<Result<_, _>>()?
        }
        _ => return Err(unknown()),
    })
}

/// `LoadInternalState` from the entries in DATA, `SaveInternalState` of field 20.
#[no_mangle]
pub extern "C" fn ffrf_body_load_internal() -> bool {
    let input = Input::take();
    let entries = input.iter().map(|&v| CheckpointEntry::Number(v)).collect();
    let mut reader = CheckpointReader::new(entries);
    let done = with_body(|b| {
        b.load_internal_state(&mut reader)
            .map_err(|e| BodyError(e.to_string()))
    });
    done.map_or_else(refused, |()| true)
}

/// The contact surface `surface`, with the collision models at the current state (`SyncCollisionModels`): the point radius,
/// then for each point the boundary node, the position and the orientation (wxyz). Returns the count, or 0 with the message.
#[no_mangle]
pub extern "C" fn ffrf_body_contact_surface(surface: usize) -> usize {
    let values = with_body(|b| {
        let unknown = || BodyError("FFRF contact surface is unknown".into());
        let (nodes, radius, _) = b.contact_node_cloud(surface).ok_or_else(unknown)?;
        let cloud = b.contact_surface(surface).ok_or_else(unknown)?;
        let mut values = vec![radius];
        for (i, &node) in nodes.iter().enumerate() {
            let place = cloud.contactable(i).ok_or_else(unknown)?;
            let place = place.collision_model_frame();
            let (p, q) = (place.position, place.rotation);
            values.extend([node as f64, p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        }
        Ok(values)
    });
    match values {
        Ok(v) => publish(v),
        Err(e) => {
            refused(e);
            0
        }
    }
}

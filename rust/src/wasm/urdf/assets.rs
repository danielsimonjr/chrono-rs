//! Bind an explicitly supplied mesh to URDF collisions by filename. The
//! filename is a lookup key only and never used to load an external resource.
use super::{error, Shape, INPUT, ROBOT};
use crate::surface::TriangleMesh;

const MAX_BYTES: usize = 8 * 1024 * 1024;

fn parse(bytes: &[u8], format: i32) -> Result<TriangleMesh, String> {
    if bytes.len() > MAX_BYTES {
        return Err("collision mesh exceeds 8 MiB".into());
    }
    match format {
        0 => {
            let text = std::str::from_utf8(bytes).map_err(|_| "invalid OBJ UTF-8")?;
            TriangleMesh::from_obj(text).map_err(|e| e.to_string())
        }
        1 => TriangleMesh::from_stl(bytes),
        2 => {
            let text = std::str::from_utf8(bytes).map_err(|_| "invalid COLLADA UTF-8")?;
            TriangleMesh::from_collada(text)
        }
        _ => Err("unknown collision mesh format".into()),
    }
}

/// Select a mesh by link and local collider index. Replace every reference
/// with the same filename and return the number of unique mesh vertices.
/// Format codes are 0 for OBJ, 1 for STL and 2 for COLLADA.
#[no_mangle]
pub extern "C" fn urdf_attach_mesh(link: usize, collider: usize, format: i32) -> i32 {
    let result = ROBOT.with_borrow_mut(|slot| -> Result<i32, String> {
        let robot = slot.as_mut().ok_or("missing robot")?;
        let link = robot.links.get(link).ok_or("invalid link index")?;
        let collider = link
            .collisions
            .get(collider)
            .ok_or("invalid collider index")?;
        let Shape::Mesh { filename, .. } = &collider.shape else {
            return Err("collider is not a mesh".into());
        };
        let filename = filename.clone();
        let mesh = INPUT.with_borrow(|bytes| parse(bytes, format))?;
        // The input byte limit also bounds the vertex count below i32::MAX.
        Ok(robot.attach_mesh(&filename, &mesh)? as i32)
    });
    // error() replaces INPUT, so no borrow of the mesh bytes can remain here.
    result.unwrap_or_else(error)
}

/// Configure the meshes on one link without modifying other instances of
/// their assets. Return zero on success or the negated error text length.
#[no_mangle]
pub extern "C" fn urdf_set_mesh_sweep_radius(link: usize, radius: f64) -> i32 {
    ROBOT.with_borrow_mut(|slot| {
        let Some(robot) = slot.as_mut() else {
            return error("missing robot".into());
        };
        robot
            .set_mesh_sweep_radius(link, radius)
            .map_or_else(error, |()| 0)
    })
}

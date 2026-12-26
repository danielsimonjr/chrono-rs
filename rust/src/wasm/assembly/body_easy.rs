//! `ChBodyEasyClusterOfSpheres`, the mass properties of a sphere cluster, and `ChBodyEasyMesh`, a body from a mesh
//! or a cylinder along a body axis, `ChBodyEasyCylinder` (rust/src/physics/body_easy.rs).
use super::{DATA, WORLD};
use crate::{
    geometry::{CollisionMesh, ShapeAxis},
    math::{Frame, Quat, Vec3},
    physics::{Body, ClusterOfSpheres},
    wasm::geometry::read_surface,
};

/// Add the body of [Body::easy_mesh] from the mesh in the data values (`nv` vertices, then `nt` triangles) with its
/// reference frame at (x, y, z), (w, i, j, k). `density` is used when `compute_mass` is 1 and the sweep radius when
/// `collide` is 1. The body index, or -1 for a refused value.
#[no_mangle]
pub extern "C" fn add_easy_mesh_body(
    nv: usize,
    nt: usize,
    compute_mass: u32,
    density: f64,
    collide: u32,
    sweep: f64,
    fixed: u32,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    i: f64,
    j: f64,
    k: f64,
) -> i32 {
    let build = || {
        let mesh = DATA.with_borrow(|values| {
            let mut data = values.as_slice();
            let mesh = read_surface(&mut data, nv, nt, CollisionMesh::MAX_ELEMENTS)?;
            data.is_empty().then_some(mesh)
        })?;
        let rotation = Quat::from_scalar_vector(w, Vec3::new(i, j, k));
        if compute_mass.max(collide).max(fixed) > 1 || !rotation.norm().is_normal() {
            return None;
        }
        let reference = Frame::new(Vec3::new(x, y, z), rotation.normalized());
        let density = (compute_mass == 1).then_some(density);
        let mut body =
            Body::easy_mesh(&mesh, density, (collide == 1).then_some(sweep), reference).ok()?;
        body.fixed = fixed == 1;
        Some(body)
    };
    build().map_or(-1, |body| {
        WORLD.with_borrow_mut(|w| w.add_body(body) as i32)
    })
}

/// Add the body of [Body::easy_cylinder] along the body axis `axis` (0 X, 1 Y, 2 Z) at (x, y, z), (w, i, j, k), with a
/// collision shape when `collide` is 1. The body index, or -1 for a refused value.
#[no_mangle]
pub extern "C" fn add_easy_cylinder_body(
    axis: u32,
    radius: f64,
    height: f64,
    density: f64,
    collide: u32,
    fixed: u32,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    i: f64,
    j: f64,
    k: f64,
) -> i32 {
    let build = || {
        let axis = match axis {
            0 => ShapeAxis::X,
            1 => ShapeAxis::Y,
            2 => ShapeAxis::Z,
            _ => return None,
        };
        let rotation = Quat::from_scalar_vector(w, Vec3::new(i, j, k));
        if collide.max(fixed) > 1 || !rotation.norm().is_normal() {
            return None;
        }
        let pose = Frame::new(Vec3::new(x, y, z), rotation.normalized());
        let mut body =
            Body::easy_cylinder(axis, radius, height, density, collide == 1, pose).ok()?;
        body.fixed = fixed == 1;
        Some(body)
    };
    build().map_or(-1, |body| {
        WORLD.with_borrow_mut(|w| w.add_body(body) as i32)
    })
}

/// Read `n` spheres from the data values as x, y, z (m) and radius (m) each, and write the mass (kg), barycenter (m),
/// the inertia about it (kg m², nine entries row by row) and the sphere centers relative to the barycenter: return
/// `13 + 3 n`, or 0 for another count, no sphere or more than [crate::physics::MAX_CLUSTER_SPHERES], a radius or
/// density that is not positive, or a value that is not finite.
#[no_mangle]
pub extern "C" fn cluster_of_spheres(n: usize, density: f64) -> usize {
    let Some(values) =
        DATA.with_borrow(|data| (n.checked_mul(4) == Some(data.len())).then(|| data.clone()))
    else {
        return 0;
    };
    let positions: Vec<Vec3> = values
        .as_chunks::<4>()
        .0
        .iter()
        .map(|v| Vec3::new(v[0], v[1], v[2]))
        .collect();
    let radii: Vec<f64> = values.as_chunks::<4>().0.iter().map(|v| v[3]).collect();
    let Some(cluster) = ClusterOfSpheres::new(&positions, &radii, density) else {
        return 0;
    };
    let mut out = vec![
        cluster.mass,
        cluster.barycenter.x,
        cluster.barycenter.y,
        cluster.barycenter.z,
    ];
    out.extend(cluster.inertia.iter().flatten());
    for p in &cluster.offsets {
        out.extend([p.x, p.y, p.z]);
    }
    let len = out.len();
    DATA.with(|data| data.replace(out));
    len
}

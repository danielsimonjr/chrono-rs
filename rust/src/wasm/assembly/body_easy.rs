//! `ChBodyEasyClusterOfSpheres`: the mass properties of a sphere cluster (rust/src/physics/body_easy.rs).
use super::DATA;
use crate::{math::Vec3, physics::ClusterOfSpheres};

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

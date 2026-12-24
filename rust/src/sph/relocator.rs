//! `SphParticleRelocator` of `src/chrono_fsi/sph/physics/SphParticleRelocator.cu`: shift a
//! marker set, or move the particles inside a box onto the grid points of an integer box,
//! with their state reset to the default properties.
//!
//! Both operations reset the velocity (m/s), the pressure (Pa) and the stress (Pa) of every
//! marker that they touch and give it the reference density (kg/m³) and viscosity (Pa·s); the
//! marker code is kept. The device partition (`thrust::partition`) does not keep the order of
//! the markers; [move_aabb_to_aabb] keeps it on both sides of the partition, so the moved set
//! and the positions are those of the C++, in a deterministic order.

use super::dynamics::{in_aabb, Marker};
use crate::geometry::IntAabb;
use crate::math::Vec3;

/// `SphParticleRelocator::DefaultProperties`: reference density (kg/m³) and viscosity (Pa·s).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DefaultProperties {
    pub rho0: f64,
    pub mu0: f64,
}

/// Diagonal and off-diagonal stress components (Pa) of one marker.
pub type Tau = [Vec3; 2];

fn reset(m: &mut Marker, tau: &mut Tau, props: DefaultProperties) {
    m.velocity = Vec3::ZERO;
    m.rho_pres_mu = [props.rho0, 0., props.mu0, m.rho_pres_mu[3]];
    *tau = [Vec3::ZERO; 2];
}

/// `SphParticleRelocator::Shift` (`shift_op`): move every marker by `shift` (m) and reset its
/// state. Returns false, with the markers unchanged, for a non-finite shift or slices of
/// different lengths.
pub fn shift(
    markers: &mut [Marker],
    tau: &mut [Tau],
    shift: Vec3,
    props: DefaultProperties,
) -> bool {
    if !shift.is_finite() || markers.len() != tau.len() {
        return false;
    }
    for (m, t) in markers.iter_mut().zip(tau.iter_mut()) {
        m.position += shift;
        reset(m, t, props);
    }
    true
}

/// `SphParticleRelocator::MoveAABB2AABB` (`inaabb_op`, `togrid_op`): the markers inside the
/// closed box `src_min`..`src_max` go first, and the k-th of them moves to grid point k of `dest`
/// (x fastest, then y, then z) at `spacing` (m), with its state reset. Grid points past the end
/// of `dest` continue upwards in z, as compiled. Returns the number of moved markers, or None,
/// with the markers unchanged, for an inverted destination (the C++ divides by zero), a spacing
/// that is not positive, a non-finite box or slices of different lengths.
pub fn move_aabb_to_aabb(
    markers: &mut [Marker],
    tau: &mut [Tau],
    src_min: Vec3,
    src_max: Vec3,
    dest: IntAabb,
    spacing: f64,
    props: DefaultProperties,
) -> Option<usize> {
    if markers.len() != tau.len() {
        return None;
    }
    let positions: Vec<Vec3> = markers.iter().map(|m| m.position).collect();
    let (order, n_move) = move_plan(&positions, src_min, src_max, dest, spacing)?;
    let moved: Vec<(Marker, Tau)> = order.iter().map(|&i| (markers[i], tau[i])).collect();
    for (k, (m, t)) in moved.into_iter().enumerate() {
        markers[k] = m;
        tau[k] = t;
    }
    for (k, (m, t)) in markers
        .iter_mut()
        .zip(tau.iter_mut())
        .take(n_move)
        .enumerate()
    {
        m.position = grid_point(k, dest, spacing);
        reset(m, t, props);
    }
    Some(n_move)
}

/// The order of [move_aabb_to_aabb] for markers at `positions`: the indices of the markers inside
/// the closed source box, then those of the others, each in index order, with the number inside.
/// None for the input that [move_aabb_to_aabb] rejects.
pub fn move_plan(
    positions: &[Vec3],
    src_min: Vec3,
    src_max: Vec3,
    dest: IntAabb,
    spacing: f64,
) -> Option<(Vec<usize>, usize)> {
    let dim = dest.size()?;
    if dim.iter().any(|&d| d < 0)
        || !(spacing.is_finite() && spacing > 0.)
        || !src_min.is_finite()
        || !src_max.is_finite()
    {
        return None;
    }
    let inside: Vec<bool> = positions
        .iter()
        .map(|&p| in_aabb(p, src_min, src_max))
        .collect();
    let mut order: Vec<usize> = (0..positions.len()).filter(|&i| inside[i]).collect();
    let n_move = order.len();
    order.extend((0..positions.len()).filter(|&i| !inside[i]));
    Some((order, n_move))
}

/// `togrid_op`: the position (m) of grid point `k` of `dest` (x fastest, then y, then z, past the
/// end upwards in z) at `spacing` (m). `dest` must not be inverted ([move_plan] checks it).
pub fn grid_point(k: usize, dest: IntAabb, spacing: f64) -> Vec3 {
    let (nx, ny) = (
        i64::from(dest.max[0]) - i64::from(dest.min[0]) + 1,
        i64::from(dest.max[1]) - i64::from(dest.min[1]) + 1,
    );
    let idx = k as i64;
    let x = idx % nx + i64::from(dest.min[0]);
    let y = (idx / nx) % ny + i64::from(dest.min[1]);
    let z = idx / nx / ny + i64::from(dest.min[2]);
    Vec3::new(spacing * x as f64, spacing * y as f64, spacing * z as f64)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn marker(x: f64, y: f64, z: f64) -> Marker {
        Marker {
            position: Vec3::new(x, y, z),
            velocity: Vec3::new(1., 2., 3.),
            rho_pres_mu: [1010., 5., 0.2, -1.],
        }
    }

    const PROPS: DefaultProperties = DefaultProperties {
        rho0: 1000.,
        mu0: 0.1,
    };

    #[test]
    fn moves_inside_markers_onto_the_destination_grid() {
        let mut m = vec![marker(5., 0., 0.), marker(0., 0., 0.), marker(0.1, 0.1, 0.)];
        let mut t = vec![[Vec3::new(1., 1., 1.); 2]; 3];
        let dest = IntAabb {
            min: [10, 0, 0],
            max: [11, 0, 0],
        };
        let n = move_aabb_to_aabb(
            &mut m,
            &mut t,
            Vec3::new(-0.05, -0.05, -0.05),
            Vec3::new(0.15, 0.15, 0.05),
            dest,
            0.1,
            PROPS,
        );
        assert_eq!(n, Some(2));
        assert_eq!(m[0].position, Vec3::new(1.0, 0., 0.));
        assert_eq!(m[1].position, Vec3::new(0.1 * 11., 0., 0.));
        assert_eq!(m[2].position, Vec3::new(5., 0., 0.));
        assert_eq!(m[0].rho_pres_mu, [1000., 0., 0.1, -1.]);
        assert_eq!(m[2].rho_pres_mu, [1010., 5., 0.2, -1.]);
        assert_eq!(t[0], [Vec3::ZERO; 2]);
        // A third moved marker continues above the destination box.
        let mut m = vec![marker(0., 0., 0.); 3];
        let mut t = vec![[Vec3::ZERO; 2]; 3];
        move_aabb_to_aabb(
            &mut m,
            &mut t,
            Vec3::new(-1., -1., -1.),
            Vec3::new(1., 1., 1.),
            dest,
            0.1,
            PROPS,
        )
        .unwrap();
        assert_eq!(m[2].position, Vec3::new(1.0, 0., 0.1));
    }

    #[test]
    fn rejections_leave_markers_unchanged() {
        let mut m = vec![marker(0., 0., 0.)];
        let mut t = vec![[Vec3::ZERO; 2]];
        let before = (m.clone(), t.clone());
        let inverted = IntAabb {
            min: [1, 0, 0],
            max: [0, 0, 0],
        };
        assert_eq!(
            move_aabb_to_aabb(&mut m, &mut t, Vec3::ZERO, Vec3::ZERO, inverted, 0.1, PROPS),
            None
        );
        let ok = IntAabb {
            min: [0; 3],
            max: [0; 3],
        };
        assert_eq!(
            move_aabb_to_aabb(&mut m, &mut t, Vec3::ZERO, Vec3::ZERO, ok, 0., PROPS),
            None
        );
        assert!(!shift(&mut m, &mut t, Vec3::new(f64::NAN, 0., 0.), PROPS));
        assert!(!shift(&mut m, &mut [], Vec3::ZERO, PROPS));
        assert_eq!((m, t), before);
    }
}

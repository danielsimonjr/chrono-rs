//! `ChBodyEasyClusterOfSpheres` (ChBodyEasy.h): the mass properties of a cluster of spheres of one density and the
//! sphere centers relative to the barycenter, which becomes the body origin. Overlapping spheres count twice, as in
//! the C++. Lengths in m, density in kg/m³, mass in kg, inertia in kg m².
use super::{Body, Error};
use crate::math::{Frame, Vec3};

/// Most spheres of one cluster.
pub const MAX_CLUSTER_SPHERES: usize = 65_536;

/// The result of `ChBodyEasyClusterOfSpheres::SetupBody`.
#[derive(Clone, Debug, PartialEq)]
pub struct ClusterOfSpheres {
    /// `GetMass`: the sum of the sphere masses.
    pub mass: f64,
    /// The barycenter of the given positions, which the C++ moves to the body origin.
    pub barycenter: Vec3,
    /// `GetInertia` about the barycenter, in the axes of the positions: rows of the symmetric matrix.
    pub inertia: [[f64; 3]; 3],
    /// The sphere centers relative to the barycenter, where the collision spheres sit.
    pub offsets: Vec<Vec3>,
    pub radii: Vec<f64>,
}

impl ClusterOfSpheres {
    /// `ChBodyEasyClusterOfSpheres(positions, radii, density, ...)`: the barycenter is accumulated sphere by sphere
    /// and the inertia summed with the parallel axis theorem, in the order of the C++. None for lists of different
    /// lengths, no sphere or more than [MAX_CLUSTER_SPHERES], a radius that is not positive, a density that is not
    /// positive or a value that is not finite.
    pub fn new(positions: &[Vec3], radii: &[f64], density: f64) -> Option<Self> {
        if positions.len() != radii.len()
            || positions.is_empty()
            || positions.len() > MAX_CLUSTER_SPHERES
            || !(density.is_finite() && density > 0.)
            || !radii.iter().all(|r| r.is_finite() && *r > 0.)
            || !positions.iter().all(|p| p.is_finite())
        {
            return None;
        }
        let sphere_mass = |r: f64| density * (4. / 3. * std::f64::consts::PI * r.powf(3.));
        let (mut mass, mut barycenter) = (0., Vec3::ZERO);
        for (&p, &r) in positions.iter().zip(radii) {
            let m = sphere_mass(r);
            barycenter = (barycenter * mass + p * m) * (1. / (mass + m));
            mass += m;
        }
        let mut inertia = [[0.; 3]; 3];
        for (&p, &r) in positions.iter().zip(radii) {
            let m = sphere_mass(r);
            let own = 2. / 5. * m * r.powf(2.);
            let d = p - barycenter;
            let length2 = d.norm_squared();
            inertia[0][0] += own + m * (length2 - d.x * d.x);
            inertia[1][1] += own + m * (length2 - d.y * d.y);
            inertia[2][2] += own + m * (length2 - d.z * d.z);
            inertia[0][1] += m * (-d.x * d.y);
            inertia[0][2] += m * (-d.x * d.z);
            inertia[1][2] += m * (-d.y * d.z);
        }
        inertia[1][0] = inertia[0][1];
        inertia[2][0] = inertia[0][2];
        inertia[2][1] = inertia[1][2];
        let offsets = positions.iter().map(|&p| p - barycenter).collect();
        let cluster = Self {
            mass,
            barycenter,
            inertia,
            offsets,
            radii: radii.to_vec(),
        };
        (mass.is_finite()
            && barycenter.is_finite()
            && inertia.iter().flatten().all(|v| v.is_finite()))
        .then_some(cluster)
    }

    /// A body with the mass and inertia of the cluster, its origin (the barycenter) at `reference`. The body carries
    /// one shape, so the spheres of [Self::offsets] are not collision shapes of it.
    pub fn body(&self, reference: Frame) -> Result<Body, Error> {
        let i = self.inertia;
        Body::from_local_inertia(
            self.mass,
            reference,
            Vec3::new(i[0][0], i[1][1], i[2][2]),
            Vec3::new(i[0][1], i[0][2], i[1][2]),
        )
    }
}

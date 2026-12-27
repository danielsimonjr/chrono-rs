//! `ChBodyEasyClusterOfSpheres` (ChBodyEasy.h): the mass properties of a cluster of spheres of one density and the
//! sphere centers relative to the barycenter, which becomes the body origin. Overlapping spheres count twice, as in
//! the C++. Lengths in m, density in kg/m³, mass in kg, inertia in kg m².
//! [Body::easy_mesh] is `ChBodyEasyMesh` and [Body::easy_cylinder] `ChBodyEasyCylinder`.
use super::{Body, CollisionMesh, Error};
use crate::{
    geometry::{Cylinder, ShapeAxis},
    math::{Frame, Vec3},
    robot::part::mesh_body,
    surface::TriangleMesh,
};

impl Body {
    /// `ChBodyEasyCylinder`: a solid cylinder of `density` (kg/m³) along the body axis `axis`, with the radius and the
    /// height in m and its center of mass at the origin of `pose`. The mass is the density times π r² h, and the inertia is
    /// diagonal in the body axes for each axis. With `collide` the cylinder is the collision shape of the body, turned
    /// into the axis ([ShapeAxis::rotation]): the reference frame of the body is then that of the shape, and the frame of
    /// the C++ body is [Body::moving_frame]. An error for a density, a radius, a height or a mass that is not positive
    /// and finite, or an invalid pose.
    pub fn easy_cylinder(
        axis: ShapeAxis,
        radius: f64,
        height: f64,
        density: f64,
        collide: bool,
        pose: Frame,
    ) -> Result<Self, Error> {
        let shape = Cylinder::new(radius, height).ok_or(Error::InvalidBody)?;
        let mass = density * (std::f64::consts::PI * radius * radius * height);
        let mut body = Self::cylinder(mass, pose.position, radius, height)?;
        let gyration = shape.gyration() * mass;
        body.inertia = axis.moments(gyration.z, gyration.x);
        // The body has no frame but that of its mass center before the shape gets one.
        body.set_reference_to_world(pose)?;
        if !collide {
            body.cylinder = None;
            body.mesh_cylinder_margin = 0.;
        } else if axis != ShapeAxis::Z {
            // Bullet holds a turned shape in a compound at the mass center.
            body.reference_to_com = Frame::new(Vec3::ZERO, axis.rotation());
            body.compound = Some(Frame::IDENTITY);
        }
        body.validate()?;
        Ok(body)
    }

    /// The default `sphere_swept` of `ChBodyEasyMesh`, in m.
    pub const EASY_MESH_SWEEP: f64 = 0.001;

    /// `ChBodyEasyMesh`: a body whose reference frame is the frame of the mesh, placed at `reference` in the world.
    /// With a `density` (kg/m³) the mass, the center of mass and the principal inertia are those of the solid inside the
    /// mesh (`compute_mass`); an open mesh gives the signed integrals of its faces, as in the C++. Without one the body
    /// keeps the mass 1 kg and the inertia 1 kg m² of a new body, with its center of mass at the reference frame. With a
    /// `sweep` radius (m, [Body::EASY_MESH_SWEEP] in the C++) the mesh is the collision shape of the body
    /// (`create_collision`). For the constructors with a file name, read the mesh with
    /// [crate::surface::ConnectedAsset::from_obj]. An error for a density or a mass that is not positive, a negative
    /// radius or a value that is not finite.
    pub fn easy_mesh(
        mesh: &TriangleMesh,
        density: Option<f64>,
        sweep: Option<f64>,
        reference: Frame,
    ) -> Result<Self, Error> {
        let mut body = match density {
            Some(density) => {
                if !(density.is_finite() && density > 0.) {
                    return Err(Error::InvalidBody);
                }
                let solid = mesh.mass_properties_unchecked(true, 1.);
                solid
                    .and_then(|s| mesh_body(&s, density, reference))
                    .ok_or(Error::InvalidBody)?
            }
            None => {
                let mut body = Self::new(1., reference.position)?;
                body.set_reference_to_world(reference)?;
                body
            }
        };
        if let Some(sweep) = sweep {
            body.mesh = Some(CollisionMesh::new(mesh.clone()).ok_or(Error::InvalidBody)?);
            body.mesh_sweep_radius = sweep;
        }
        body.validate()?;
        Ok(body)
    }
}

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

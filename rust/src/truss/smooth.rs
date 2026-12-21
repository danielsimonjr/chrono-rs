//! Incoming smooth contact forces on deforming XYZ triangles.
use super::{AnalysisError, Error, FaceLink, Mesh, Vec3};
use crate::{
    fea::TriangleContact,
    geometry::Contact,
    physics::{smc, HertzMaterial, Material, Smc, SmcMaterial, SmcModel},
};

/// Properties of one side of a deformable XYZ contact pair.
/// Each contact supplies its own combined friction coefficient.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SmcSurface {
    /// Coefficient of restitution in [0, 1].
    pub restitution: f64,
    /// Direct stiffness, damping and adhesion coefficients.
    pub coefficients: SmcMaterial,
    /// Young's modulus and Poisson's ratio for material-based contact.
    pub elasticity: HertzMaterial,
}

impl Default for SmcSurface {
    fn default() -> Self {
        Self {
            restitution: 0.4,
            coefficients: SmcMaterial::default(),
            elasticity: HertzMaterial::default(),
        }
    }
}

impl SmcSurface {
    fn proxy(self) -> Result<smc::Surface, Error> {
        if !(0.0..=1.).contains(&self.restitution)
            || !self.coefficients.valid()
            || !self.elasticity.valid()
        {
            return Err(Error::InvalidProjection);
        }
        Ok(smc::Surface {
            // ChContactTriangleXYZ::GetContactableMass always returns 1 kg.
            // The structural solve still uses the actual nodal masses.
            mass: 1.,
            material: Material {
                restitution: Some(self.restitution),
                ..Default::default()
            },
            smc_material: self.coefficients,
            hertz_material: self.elasticity,
        })
    }
}

/// World forces in newtons, in the order of each input list.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SmcForces {
    /// Smooth force on each second triangle.
    pub contacts: Vec<Vec3>,
    /// Reaction on the first node in each coincidence pair.
    pub links: Vec<Vec3>,
    /// Reaction on each node attached to a face.
    pub faces: Vec<Vec3>,
}

impl Mesh {
    /// Advance with ChSystemSMC Hooke coefficients, single-step tangential
    /// displacement and constant adhesion. Supply fresh triangle witnesses
    /// each step. Returns the world force on each second triangle in newtons.
    /// Contact forces enter the linearized implicit Euler residual once.
    pub fn step_smc_contacts(
        &mut self,
        dt: f64,
        contacts: &[TriangleContact],
        material: SmcMaterial,
    ) -> Result<Vec<Vec3>, AnalysisError> {
        if !material.valid() || material.adhesion_dmt != 0. {
            return Err(Error::InvalidProjection.into());
        }
        let settings = Smc {
            model: SmcModel::Hooke,
            use_material_properties: false,
            ..Default::default()
        };
        let surface = SmcSurface {
            coefficients: material,
            ..Default::default()
        };
        self.step_smc_pair(dt, contacts, settings, [surface; 2])
    }

    /// Apply one smooth contact law to two XYZ surfaces and advance the mesh.
    /// The ordered surfaces correspond to the first and second triangle of
    /// every hit. The returned forces act on the second triangles. Contact
    /// geometry uses Chrono's default 0.1 m curvature radius unless overridden.
    pub fn step_smc_pair(
        &mut self,
        dt: f64,
        contacts: &[TriangleContact],
        settings: Smc,
        surfaces: [SmcSurface; 2],
    ) -> Result<Vec<Vec3>, AnalysisError> {
        Ok(self
            .step_smc_linked(dt, contacts, settings, surfaces, &[], &[])?
            .contacts)
    }

    /// Advance with smooth contact loads and bilateral node and face links.
    /// The incoming forces and constraint impulses enter one linearized
    /// implicit Euler solve. Failed steps do not change the mesh or time.
    pub fn step_smc_linked(
        &mut self,
        dt: f64,
        contacts: &[TriangleContact],
        settings: Smc,
        surfaces: [SmcSurface; 2],
        links: &[[usize; 2]],
        faces: &[FaceLink],
    ) -> Result<SmcForces, AnalysisError> {
        if !settings.valid() {
            return Err(Error::InvalidProjection.into());
        }
        let [first, second] = surfaces.map(SmcSurface::proxy);
        let (mut first, mut second) = (first?, second?);
        if !dt.is_finite() || dt <= 0. {
            return Err(Error::InvalidStep.into());
        }
        let mut loads = if contacts.is_empty() {
            Vec::new()
        } else {
            vec![Vec3::ZERO; self.nodes.len()]
        };
        let mut forces = Vec::with_capacity(contacts.len());
        for hit in contacts {
            let weights = hit.signed_weights(self)?;
            if !(hit.friction as f32).is_finite() {
                return Err(Error::InvalidProjection.into());
            }
            first.material.friction = Some(hit.friction);
            second.material.friction = Some(hit.friction);
            let geometry = Contact {
                normal: hit.normal,
                point_a: hit.point_a,
                point_b: hit.point_b,
                depth: hit.distance,
                effective_radius: 0.1,
            };
            let mut relative = Vec3::ZERO;
            for (id, w) in weights {
                relative += self.nodes[id].velocity * w;
            }
            if !relative.is_finite() {
                return Err(Error::NonFinite.into());
            }
            let force = smc::surface_force(settings, &first, &second, geometry, relative, dt)
                .ok_or(Error::NonFinite)?;
            for (id, w) in weights {
                if !self.nodes[id].fixed {
                    loads[id] += force * w;
                    if !loads[id].is_finite() {
                        return Err(Error::NonFinite.into());
                    }
                }
            }
            forces.push(force);
        }
        let mut reactions = self.step_node_constraints(dt, links, faces, &loads)?;
        let face_forces = reactions.split_off(links.len());
        Ok(SmcForces {
            contacts: forces,
            links: reactions,
            faces: face_forces,
        })
    }
}

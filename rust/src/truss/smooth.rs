//! Incoming smooth contact forces on deforming XYZ triangles.
use super::{AnalysisError, Error, Mesh, Vec3};
use crate::{
    fea::TriangleContact,
    geometry::Contact,
    physics::{smc, Material, Smc, SmcMaterial, SmcModel},
};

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
        if !dt.is_finite() || dt <= 0. {
            return Err(Error::InvalidStep.into());
        }
        if contacts.is_empty() {
            self.step_chrono_implicit(dt)?;
            return Ok(Vec::new());
        }
        let settings = Smc {
            model: SmcModel::Hooke,
            use_material_properties: false,
            ..Default::default()
        };
        let mut loads = vec![Vec3::ZERO; self.nodes.len()];
        let mut forces = Vec::with_capacity(contacts.len());
        for hit in contacts {
            let weights = hit.signed_weights(self)?;
            if !(hit.friction as f32).is_finite() {
                return Err(Error::InvalidProjection.into());
            }
            // ChContactTriangleXYZ returns one kilogram for each proxy.
            // Only the structural solve uses the actual nodal masses.
            let proxy = smc::Surface {
                mass: 1.,
                material: Material {
                    friction: Some(hit.friction),
                    ..Default::default()
                },
                smc_material: material,
                hertz_material: Default::default(),
            };
            let geometry = Contact {
                normal: hit.normal,
                point_a: hit.point_a,
                point_b: hit.point_b,
                depth: hit.distance,
                // Direct Hooke coefficients and constant adhesion ignore radius.
                effective_radius: 1.,
            };
            let mut relative = Vec3::ZERO;
            for (id, w) in weights {
                relative += self.nodes[id].velocity * w;
            }
            if !relative.is_finite() {
                return Err(Error::NonFinite.into());
            }
            let force = smc::surface_force(settings, &proxy, &proxy, geometry, relative, dt)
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
        self.implicit_step(dt, true, &loads)?;
        Ok(forces)
    }
}

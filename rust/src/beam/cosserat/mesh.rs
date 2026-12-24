// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Triangulated Cosserat sections, following `ChElasticityCosseratMesh`.
use super::{diagonal, Damping, Section, Shape, Vec3};

/// Local elastic moduli in Pa.
#[derive(Clone, Copy, Debug)]
pub struct Material {
    pub young: f64,
    pub shear: f64,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Fiber {
    y: f64,
    z: f64,
    material: Material,
}

impl Fiber {
    fn stress(self, [axial, sy, sz, twist, ky, kz]: [f64; 6]) -> Vec3 {
        Vec3::new(
            self.material.young * (axial + ky * self.z - kz * self.y),
            self.material.shear * (sy - twist * self.z),
            self.material.shear * (sz + twist * self.y),
        )
    }
}

impl Section {
    /// Maximum number of vertices or triangles in a section mesh.
    pub const MAX_MESH_ITEMS: usize = 65_536;

    /// Interpolate the vertex **stresses** linearly on each Y/Z triangle.
    /// Provide a single material or one per vertex. Disconnected regions
    /// and either winding are allowed. All triangles contribute positively
    /// by area, so overlapping regions count repeatedly. The mesh model
    /// has no torsional warping or shear correction. For varying material
    /// the resulting stiffness need not be symmetric.
    pub fn mesh(
        vertices: &[[f64; 2]],
        triangles: &[[usize; 3]],
        materials: &[Material],
        damping: Damping,
    ) -> Option<Self> {
        if !(3..=Self::MAX_MESH_ITEMS).contains(&vertices.len())
            || !(1..=Self::MAX_MESH_ITEMS).contains(&triangles.len())
            || (materials.len() != 1 && materials.len() != vertices.len())
            || !vertices.as_flattened().iter().all(|x| x.is_finite())
            || !materials.iter().all(|m| {
                [m.young, m.shear]
                    .into_iter()
                    .all(|x| x.is_finite() && x > 0.)
            })
        {
            return None;
        }
        // For the shape function N_i of a vertex, integrate N_i, y*N_i
        // and z*N_i. On a triangle integral(N_i*N_j) = A*(1+delta_ij)/12.
        let mut weights = vec![[0.; 3]; vertices.len()];
        for &[i, j, k] in triangles {
            let &[ya, za] = vertices.get(i)?;
            let &[yb, zb] = vertices.get(j)?;
            let &[yc, zc] = vertices.get(k)?;
            let area = ((yb - ya) * (zc - za) - (yc - ya) * (zb - za)).abs() * 0.5;
            if !area.is_normal() {
                return None;
            }
            for id in [i, j, k] {
                let [y, z] = vertices[id];
                weights[id][0] += area / 3.;
                weights[id][1] += area / 12. * (ya + yb + yc + y);
                weights[id][2] += area / 12. * (za + zb + zc + z);
            }
        }
        // The law is linear. Assemble each column once, avoiding the
        // upstream generic finite difference and repeated mesh passes.
        let mut fibers = Vec::with_capacity(vertices.len());
        let mut stiffness = [[0.; 6]; 6];
        for (i, (&[y, z], [a, my, mz])) in vertices.iter().zip(weights).enumerate() {
            let fiber = Fiber {
                y,
                z,
                material: materials[if materials.len() == 1 { 0 } else { i }],
            };
            for column in 0..6 {
                let mut mode = [0.; 6];
                mode[column] = 1.;
                let s = fiber.stress(mode);
                stiffness[0][column] += a * s.x;
                stiffness[1][column] += a * s.y;
                stiffness[2][column] += a * s.z;
                stiffness[3][column] += my * s.z - mz * s.y;
                stiffness[4][column] += mz * s.x;
                stiffness[5][column] -= my * s.x;
            }
            fibers.push(fiber);
        }
        let mut section = Self::new(stiffness, diagonal([1.; 6]), damping)?;
        section.fibers = Some(fibers);
        Some(section)
    }

    /// Chrono's two-triangle rectangle or twelve-triangle disk. The disk
    /// includes the final perimeter vertex at 2*pi as a separate point.
    pub fn mesh_solid(shape: Shape, material: Material, damping: Damping) -> Option<Self> {
        match shape {
            Shape::Rectangular { width_y, width_z } if width_y > 0. && width_z > 0. => {
                let (y, z) = (width_y * 0.5, width_z * 0.5);
                Self::mesh(
                    &[[y, z], [y, -z], [-y, -z], [-y, z]],
                    &[[0, 1, 2], [0, 2, 3]],
                    &[material],
                    damping,
                )
            }
            Shape::Circular { diameter } if diameter > 0. => {
                let radius = diameter * 0.5;
                let mut vertices = vec![[0., 0.], [radius, 0.]];
                let mut triangles = Vec::with_capacity(12);
                for i in 1..=12 {
                    let (s, c) = (i as f64 * (std::f64::consts::TAU / 12.)).sin_cos();
                    vertices.push([radius * c, radius * s]);
                    triangles.push([0, i, i + 1]);
                }
                Self::mesh(&vertices, &triangles, &[material], damping)
            }
            _ => None,
        }
    }

    /// Elastic point stresses `[sigma_xx, sigma_xy, sigma_xz]` in Pa at
    /// mesh vertices, in input order. No values for non-mesh laws.
    pub fn vertex_stresses(&self, strain: [f64; 6]) -> Option<Vec<Vec3>> {
        self.fibers
            .as_ref()?
            .iter()
            .map(|fiber| {
                let s = fiber.stress(strain);
                s.is_finite().then_some(s)
            })
            .collect()
    }
}

//! Legacy ASCII export following ChMeshExporter and ChFfrfReductionResult::WriteVTK.
use super::{Error, MeshData};
use crate::math::Vec3;
use std::fmt::Write;

fn vectors(out: &mut String, values: &[Vec3]) {
    for v in values {
        // Rust's float display preserves round-trip precision. Formatting into
        // a String is infallible, with no filesystem or stream to flush.
        writeln!(out, "{} {} {}", v.x, v.y, v.z).unwrap();
    }
}

impl MeshData {
    /// Write a nodal scalar and a scaled centroid gradient per volume cell.
    /// Use -1 for the electric field or negative conductivity for heat flux.
    pub fn field_vtk(
        &self,
        values: &[f64],
        scalar: &str,
        vector: &str,
        scale: f64,
    ) -> Result<String, Error> {
        if !self.triangles.is_empty()
            || vector.is_empty()
            || !vector
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b"_.-".contains(&b))
            || !scale.is_finite()
        {
            return Err(Error::new(
                0,
                "expected a volume mesh, valid vector name and finite scale",
            ));
        }
        let mut out = self.vtk(None, Some((scalar, values)))?;
        let cells = self.tetrahedra.len() + self.quadratic.len();
        writeln!(out, "CELL_DATA {cells}\nVECTORS {vector} double").unwrap();
        for cell in 0..cells {
            let g = crate::diffusion::gradient(self, values, cell, [0.25; 4])
                .map_err(|_| Error::new(0, "invalid scalar gradient"))?
                * scale;
            if !g.is_finite() {
                return Err(Error::new(0, "nonfinite cell vector"));
            }
            vectors(&mut out, &[g]);
        }
        Ok(out)
    }

    /// Write an ASCII VTK 3.0 unstructured grid. Coordinates remain in the
    /// reference configuration. Use the optional displacement point field
    /// to warp the mesh in a viewer. Named node sets are omitted.
    ///
    /// Linear tetrahedra precede quadratic tetrahedra and triangles. A
    /// negative corner orientation is reversed in the output only, keeping
    /// midside nodes on their original edges. Triangle winding is preserved.
    pub fn vtk(
        &self,
        displacement: Option<&[Vec3]>,
        scalar: Option<(&str, &[f64])>,
    ) -> Result<String, Error> {
        let n = self.points.len();
        if n == 0 || self.points.iter().any(|p| !p.is_finite()) {
            return Err(Error::new(0, "VTK requires finite mesh points"));
        }
        if let Some(values) = displacement {
            if values.len() != n || values.iter().any(|v| !v.is_finite()) {
                return Err(Error::new(0, "expected one finite displacement per point"));
            }
        }
        if let Some((name, values)) = scalar {
            if name.is_empty()
                || !name
                    .bytes()
                    .all(|c| c.is_ascii_alphanumeric() || b"_.-".contains(&c))
                || (displacement.is_some() && name == "displacement")
            {
                return Err(Error::new(0, "invalid or duplicate VTK point field name"));
            }
            if values.len() != n || values.iter().any(|x| !x.is_finite()) {
                return Err(Error::new(0, "expected one finite scalar per point"));
            }
        }

        // Legacy connectivity uses 32-bit signed integers, including the
        // node count that precedes the indices of each cell.
        let nt = self.tetrahedra.len() as u64;
        let nq = self.quadratic.len() as u64;
        let nf = self.triangles.len() as u64;
        let cells = nt + nq + nf;
        let entries = 5 * nt + 11 * nq + 4 * nf;
        if n > i32::MAX as usize || entries > i32::MAX as u64 {
            return Err(Error::new(0, "mesh exceeds legacy VTK index limits"));
        }

        let mut out = format!(
            "# vtk DataFile Version 3.0\nProject Chrono mesh\nASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS {n} double\n"
        );
        vectors(&mut out, &self.points);
        writeln!(out, "CELLS {cells} {entries}").unwrap();
        let point = |i: usize| {
            self.points
                .get(i)
                .copied()
                .ok_or(Error::new(0, "cell point index out of range"))
        };
        let reversed = |[a, b, c, d]: [usize; 4]| -> Result<bool, Error> {
            let origin = point(a)?;
            let (x, y, z) = (point(b)? - origin, point(c)? - origin, point(d)? - origin);
            // Scale first so volume tests also work at very small mesh scales.
            let scale = x.norm().max(y.norm()).max(z.norm());
            let det = (x / scale).dot((y / scale).cross(z / scale));
            if !det.is_finite() || det.abs() <= 16.0 * f64::EPSILON {
                return Err(Error::new(0, "degenerate tetrahedron"));
            }
            Ok(det < 0.0)
        };
        for &ids in &self.tetrahedra {
            let [a, b, c, d] = ids;
            let (b, c) = if reversed(ids)? { (c, b) } else { (b, c) };
            writeln!(out, "4 {a} {b} {c} {d}").unwrap();
        }
        for mut ids in self.quadratic.iter().copied() {
            for (i, &id) in ids.iter().enumerate().skip(4) {
                if id >= n || ids[..i].contains(&id) {
                    return Err(Error::new(0, "invalid quadratic tetrahedron midside node"));
                }
            }
            if reversed([ids[0], ids[1], ids[2], ids[3]])? {
                // Both Abaqus and VTK order edges as 01, 12, 20, 03, 13, 23.
                ids.swap(1, 2);
                ids.swap(4, 6);
                ids.swap(8, 9);
            }
            out.push_str("10");
            for id in ids {
                write!(out, " {id}").unwrap();
            }
            out.push('\n');
        }
        for &[a, b, c] in &self.triangles {
            let origin = point(a)?;
            let (x, y) = (point(b)? - origin, point(c)? - origin);
            let scale = x.norm().max(y.norm());
            let area = (x / scale).cross(y / scale).norm();
            if !area.is_finite() || area <= 16.0 * f64::EPSILON {
                return Err(Error::new(0, "degenerate triangle"));
            }
            writeln!(out, "3 {a} {b} {c}").unwrap();
        }
        writeln!(out, "CELL_TYPES {cells}").unwrap();
        for _ in &self.tetrahedra {
            out.push_str("10\n");
        }
        for _ in &self.quadratic {
            out.push_str("24\n");
        }
        for _ in &self.triangles {
            out.push_str("5\n");
        }

        if displacement.is_some() || scalar.is_some() {
            writeln!(out, "POINT_DATA {n}").unwrap();
        }
        if let Some(values) = displacement {
            out.push_str("VECTORS displacement double\n");
            vectors(&mut out, values);
        }
        if let Some((name, values)) = scalar {
            writeln!(out, "SCALARS {name} double 1\nLOOKUP_TABLE default").unwrap();
            for value in values {
                writeln!(out, "{value}").unwrap();
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mesh() -> MeshData {
        MeshData {
            points: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
            tetrahedra: vec![[0, 2, 1, 3]],
            triangles: vec![[2, 1, 0]],
            ..MeshData::default()
        }
    }

    #[test]
    fn mixed_cells_are_oriented_and_fields_share_one_point_header() {
        let mesh = mesh();
        let displacements = [Vec3::X, Vec3::ZERO, Vec3::Y, Vec3::Z];
        let out = mesh
            .vtk(
                Some(&displacements),
                Some(("temperature", &[20., 21., 22., 23.])),
            )
            .unwrap();
        assert!(out.starts_with("# vtk DataFile Version 3.0\n"));
        assert!(out.ends_with(concat!(
            "ASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS 4 double\n",
            "0 0 0\n1 0 0\n0 1 0\n0 0 1\n",
            "CELLS 2 9\n4 0 1 2 3\n3 2 1 0\nCELL_TYPES 2\n10\n5\n",
            "POINT_DATA 4\nVECTORS displacement double\n",
            "1 0 0\n0 0 0\n0 1 0\n0 0 1\n",
            "SCALARS temperature double 1\nLOOKUP_TABLE default\n20\n21\n22\n23\n"
        )));
        assert_eq!(mesh.tetrahedra, [[0, 2, 1, 3]]);
    }

    fn quadratic_mesh() -> MeshData {
        let mut mesh = mesh();
        for (a, b) in [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)] {
            mesh.points.push((mesh.points[a] + mesh.points[b]) * 0.5);
        }
        mesh.quadratic.push([0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
        mesh
    }

    #[test]
    fn quadratic_tet_reversal_preserves_edge_nodes_and_mixed_cell_counts() {
        let mut mesh = quadratic_mesh();
        let original = mesh.vtk(None, None).unwrap();
        assert!(original.ends_with(concat!(
            "CELLS 3 20\n4 0 1 2 3\n",
            "10 0 1 2 3 4 5 6 7 8 9\n",
            "3 2 1 0\nCELL_TYPES 3\n10\n24\n5\n"
        )));
        let reversed = [0, 2, 1, 3, 6, 5, 4, 7, 9, 8];
        mesh.quadratic[0] = reversed;
        assert_eq!(mesh.vtk(None, None).unwrap(), original);
        assert_eq!(mesh.quadratic[0], reversed);
    }

    #[test]
    fn invalid_quadratic_nodes_are_rejected() {
        for id in [0, 4, 10] {
            let mut mesh = quadratic_mesh();
            mesh.quadratic[0][9] = id;
            assert!(mesh.vtk(None, None).is_err());
        }
    }

    #[test]
    fn geometry_only_and_scalar_only() {
        let mut mesh = mesh();
        mesh.triangles.clear();
        mesh.tetrahedra[0] = [0, 1, 2, 3];
        for p in &mut mesh.points {
            *p *= 1e-150;
        }
        let out = mesh.vtk(None, None).unwrap();
        assert!(out.ends_with("CELLS 1 5\n4 0 1 2 3\nCELL_TYPES 1\n10\n"));
        let scalar = mesh.vtk(None, Some(("stress_xx", &[0.; 4]))).unwrap();
        assert!(scalar.starts_with(&out));
        assert!(scalar.contains("POINT_DATA 4\nSCALARS stress_xx double 1\n"));
    }

    #[test]
    fn bad_fields_cannot_corrupt_the_stream() {
        let mesh = mesh();
        assert!(mesh.vtk(Some(&[Vec3::ZERO; 3]), None).is_err());
        assert!(mesh.vtk(Some(&[Vec3::X * f64::NAN; 4]), None).is_err());
        assert!(mesh.vtk(None, Some(("a", &[f64::INFINITY; 4]))).is_err());
        assert!(mesh.vtk(None, Some(("a", &[0.; 3]))).is_err());
        for name in ["", "stress\nCELL_DATA", "displacement"] {
            assert!(mesh
                .vtk(Some(&[Vec3::ZERO; 4]), Some((name, &[0.; 4])))
                .is_err());
        }
    }

    #[test]
    fn rejects_missing_points_and_degenerate_cells() {
        let mut mesh = mesh();
        mesh.tetrahedra[0][3] = 4;
        assert!(mesh.vtk(None, None).is_err());
        mesh.tetrahedra[0][3] = 1;
        assert!(mesh.vtk(None, None).is_err());
        mesh.tetrahedra.clear();
        mesh.triangles[0][2] = 1;
        assert!(mesh.vtk(None, None).is_err());
        mesh.triangles[0][2] = 0;
        mesh.points[1].x = f64::NAN;
        assert!(mesh.vtk(None, None).is_err());
    }
}

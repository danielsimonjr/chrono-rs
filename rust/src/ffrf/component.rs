//! Component model file of a floating-frame reduction (ChFfrfComponentFile.cpp, `ChFfrfReductionResult::WriteFile`
//! and `ReadFile`; Project Chrono, BSD-3-Clause): a versioned JSON document holding everything the body and the
//! recovery use, and the surface and the section shapes for display. Matrices are objects `{"rows", "cols", "data"}`
//! with row-major data; quaternions are `[e0, e1, e2, e3]`; the surface is a flat list of node indices, three per
//! triangle; a section shape is a list of polylines, each a flat list `[y0, z0, y1, z1, ...]`.
//!
//! The text is returned and read in place of the C++ file, so the WebAssembly build needs no file system; the name
//! passed to [ReductionResult::read_file] only appears in the messages, as the C++ path does. The writer prints the
//! layout of RapidJSON's `PrettyWriter` with single-line arrays and its number forms
//! ([super::dtoa::rapidjson_dtoa]); numbers are read at full precision, so a read reproduces the
//! written doubles exactly.
use super::reduction::{
    fail, BeamRecovery, ReducedModel, ReductionError, ReductionResult, SolidRecovery,
};
use super::surface::SurfaceBuilder;
use crate::json::Value;
use crate::math::{Quat, Vec3};
use std::collections::BTreeSet;

/// `format_name` of the document.
pub const FORMAT_NAME: &str = "chrono-ffrf-component";
/// `format_version` of the document.
pub const FORMAT_VERSION: i64 = 1;
/// The producer entry: the Chrono version of the reference sources (CHRONO_VERSION of the top CMakeLists.txt).
pub const PRODUCER: &str = "Chrono 11.0.0 ChFfrfReduction";
/// Largest component document this port reads, in bytes (a model at the size limits of the reduction takes about
/// 4 MiB; the parsed document then stays below 96 MiB in WebAssembly).
pub const MAX_COMPONENT_BYTES: usize = 4 << 20;

/// RapidJSON `PrettyWriter` with `kFormatSingleLineArray` and an indent of four spaces.
struct Pretty {
    out: String,
    levels: Vec<(bool, usize)>,
}

impl Pretty {
    fn indent(&mut self) {
        let width = 4 * self.levels.len();
        self.out.extend(std::iter::repeat_n(' ', width));
    }

    fn prefix(&mut self) {
        let Some(&(in_array, count)) = self.levels.last() else {
            return;
        };
        if in_array {
            if count > 0 {
                self.out.push_str(", ");
            }
        } else if count % 2 == 1 {
            self.out.push_str(": ");
        } else {
            self.out.push_str(if count > 0 { ",\n" } else { "\n" });
            self.indent();
        }
        if let Some(level) = self.levels.last_mut() {
            level.1 += 1;
        }
    }

    fn raw(&mut self, text: &str) {
        self.prefix();
        self.out.push_str(text);
    }

    fn string(&mut self, text: &str) {
        self.raw(&format!("\"{text}\""));
    }

    fn uint(&mut self, value: impl std::fmt::Display) {
        self.raw(&value.to_string());
    }

    fn number(&mut self, value: f64) -> Result<(), ReductionError> {
        if !value.is_finite() {
            return fail("FFRF component file cannot store a nonfinite value");
        }
        self.raw(&super::dtoa::rapidjson_dtoa(value).unwrap_or_default());
        Ok(())
    }

    fn start(&mut self, array: bool) {
        self.prefix();
        self.out.push(if array { '[' } else { '{' });
        self.levels.push((array, 0));
    }

    fn end(&mut self) {
        let Some((array, count)) = self.levels.pop() else {
            return;
        };
        if !array && count > 0 {
            self.out.push('\n');
            self.indent();
        }
        self.out.push(if array { ']' } else { '}' });
    }

    fn numbers(
        &mut self,
        key: &str,
        values: impl IntoIterator<Item = f64>,
    ) -> Result<(), ReductionError> {
        self.string(key);
        self.start(true);
        for v in values {
            self.number(v)?;
        }
        self.end();
        Ok(())
    }

    fn matrix(
        &mut self,
        key: &str,
        rows: usize,
        cols: usize,
        data: &[f64],
    ) -> Result<(), ReductionError> {
        self.string(key);
        self.start(false);
        self.string("rows");
        self.uint(rows);
        self.string("cols");
        self.uint(cols);
        self.numbers("data", data.iter().copied())?;
        self.end();
        Ok(())
    }

    fn indices(&mut self, key: &str, values: &[u32]) {
        self.string(key);
        self.start(true);
        for v in values {
            self.uint(v);
        }
        self.end();
    }
}

fn quaternion_values(q: &[Quat]) -> impl Iterator<Item = f64> + '_ {
    q.iter().flat_map(|r| [r.w, r.x, r.y, r.z])
}

fn vectors(v: &[Vec3]) -> Vec<f64> {
    v.iter().flat_map(|p| [p.x, p.y, p.z]).collect()
}

// Rows of a square row-major matrix, or of a matrix of `cols` columns.
fn rows_of(data: &[f64], cols: usize) -> usize {
    data.len().checked_div(cols).unwrap_or(0)
}

/// The accessors of the C++ `Reader`: every message names the file and the entry.
struct Reader<'a> {
    file: &'a str,
}

impl Reader<'_> {
    fn fail<T>(&self, what: &str) -> Result<T, ReductionError> {
        fail(format!("FFRF component file {} {what}", self.file))
    }

    fn member<'v>(&self, v: &'v Value, key: &str) -> Result<&'v Value, ReductionError> {
        match v {
            Value::Object(_) => v
                .get(key)
                .map_or_else(|| self.fail(&format!("lacks the entry '{key}'")), Ok),
            _ => self.fail(&format!("lacks the entry '{key}'")),
        }
    }

    fn count(&self, v: &Value, key: &str) -> Result<u32, ReductionError> {
        match self.member(v, key)? {
            Value::Int(i) if (0..=i64::from(u32::MAX)).contains(i) => Ok(*i as u32),
            _ => self.fail(&format!("entry '{key}' is not a nonnegative integer")),
        }
    }

    fn numbers(&self, v: &Value, key: &str, size: u64) -> Result<Vec<f64>, ReductionError> {
        let value = self.member(v, key)?;
        let Some(items) = value.as_array().filter(|a| a.len() as u64 == size) else {
            return self.fail(&format!("entry '{key}' is not an array of {size} numbers"));
        };
        items
            .iter()
            .map(|x| match x.as_f64() {
                Some(d) if d.is_finite() => Ok(d),
                _ => self.fail(&format!(
                    "entry '{key}' holds a nonnumeric or nonfinite value"
                )),
            })
            .collect()
    }

    fn indices(&self, v: &Value, key: &str, bound: u32) -> Result<Vec<u32>, ReductionError> {
        let Some(items) = self.member(v, key)?.as_array() else {
            return self.fail(&format!("entry '{key}' is not an array"));
        };
        items
            .iter()
            .map(|x| match x {
                Value::Int(i) if *i >= 0 && *i < i64::from(bound) => Ok(*i as u32),
                _ => self.fail(&format!(
                    "entry '{key}' holds an index outside [0, {bound})"
                )),
            })
            .collect()
    }

    // A negative expected size accepts any size; `may_be_empty` also accepts 0 x 0. Returns (rows, cols, data).
    fn matrix(
        &self,
        v: &Value,
        key: &str,
        rows: i64,
        cols: i64,
        may_be_empty: bool,
    ) -> Result<(usize, usize, Vec<f64>), ReductionError> {
        let value = self.member(v, key)?;
        let (r, c) = (self.count(value, "rows")?, self.count(value, "cols")?);
        if r > i32::MAX as u32 || c > i32::MAX as u32 {
            return self.fail(&format!("matrix '{key}' is too large"));
        }
        let (r, c) = (i64::from(r), i64::from(c));
        if !(may_be_empty && r == 0 && c == 0)
            && ((rows >= 0 && r != rows) || (cols >= 0 && c != cols))
        {
            return self.fail(&format!(
                "matrix '{key}' is {r} x {c}, inconsistent with the rest of the model"
            ));
        }
        let data = self.numbers(value, "data", (r * c) as u64)?;
        Ok((r as usize, c as usize, data))
    }

    fn quaternions(&self, v: &Value, key: &str, count: usize) -> Result<Vec<Quat>, ReductionError> {
        let data = self.numbers(v, key, 4 * count as u64)?;
        data.as_chunks::<4>()
            .0
            .iter()
            .map(|&[w, x, y, z]| {
                let q = Quat { w, x, y, z };
                if ((w * w + x * x + y * y + z * z).sqrt() - 1.).abs() > 1e-12 {
                    self.fail(&format!(
                        "entry '{key}' holds a quaternion that is not of unit length"
                    ))
                } else {
                    Ok(q)
                }
            })
            .collect()
    }

    fn section_shape(&self, v: &Value, key: &str) -> Result<Vec<Vec<[f64; 2]>>, ReductionError> {
        let Some(lines) = self.member(v, key)?.as_array().filter(|a| !a.is_empty()) else {
            return self.fail(&format!("entry '{key}' is not a nonempty array of lines"));
        };
        lines
            .iter()
            .map(|line| {
                let Some(values) = line.as_array().filter(|l| l.len() >= 4 && l.len() % 2 == 0) else {
                    return self.fail(&format!("entry '{key}' holds a line that is not a list of at least two (y, z) points"));
                };
                values
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .map(|[y, z]| match (y.as_f64(), z.as_f64()) {
                        (Some(y), Some(z)) if y.is_finite() && z.is_finite() => Ok([y, z]),
                        _ => self.fail(&format!("entry '{key}' holds a nonnumeric or nonfinite value")),
                    })
                    .collect()
            })
            .collect()
    }
}

impl ReductionResult {
    /// `WriteFile`: the component document as text (the C++ writes it to a file), ending with a newline. Refuses a
    /// nonfinite value, as RapidJSON does.
    pub fn write_file(&self) -> Result<String, ReductionError> {
        let mut w = Pretty {
            out: String::new(),
            levels: Vec::new(),
        };
        let nq = self.model.num_coordinates();
        let m = &self.model;
        w.start(false);
        w.string("format");
        w.string(FORMAT_NAME);
        w.string("version");
        w.uint(FORMAT_VERSION);
        w.string("producer");
        w.string(PRODUCER);
        let c = self.reference_center;
        w.numbers("reference_center", [c.x, c.y, c.z])?;
        w.indices("node_dof_offsets", &self.node_dof_offsets);
        w.matrix(
            "reference_positions",
            self.reference_positions.len(),
            3,
            &vectors(&self.reference_positions),
        )?;
        w.numbers(
            "reference_rotations",
            quaternion_values(&self.reference_rotations),
        )?;
        w.indices("surface", self.surface.as_flattened());
        w.indices("boundary_indices", &self.boundary_indices);
        w.string("num_requested_modes");
        w.uint(self.num_requested_modes);
        w.string("num_dynamic_modes");
        w.uint(self.num_dynamic_modes);
        w.string("num_gravity_shapes");
        w.uint(self.num_gravity_shapes);
        w.matrix(
            "fixed_interface_eigenvalues",
            1,
            self.fixed_interface_eigenvalues.len(),
            &self.fixed_interface_eigenvalues,
        )?;
        w.matrix("Psi", rows_of(&self.psi, nq), nq, &self.psi)?;
        w.string("model");
        w.start(false);
        w.matrix(
            "boundary_reference",
            m.boundary_reference.len(),
            3,
            &vectors(&m.boundary_reference),
        )?;
        w.numbers(
            "boundary_rotations",
            quaternion_values(&m.boundary_rotations),
        )?;
        w.matrix("Mbar", rows_of(&m.mbar, nq), nq, &m.mbar)?;
        w.matrix("Kbar", rows_of(&m.kbar, nq), nq, &m.kbar)?;
        let damping = if m.rbar.is_empty() { 0 } else { nq };
        w.matrix("Rbar", rows_of(&m.rbar, damping), damping, &m.rbar)?;
        w.matrix("Gamma", rows_of(&m.gamma, 6), 6, &m.gamma)?;
        w.matrix("M0", rows_of(&m.m0, nq + 6), nq + 6, &m.m0)?;
        w.matrix("C", rows_of(&m.c, nq + 6), nq + 6, &m.c)?;
        w.matrix("H", rows_of(&m.h, 3 * nq), 3 * nq, &m.h)?;
        w.end();
        w.string("beam_recovery");
        w.start(true);
        for beam in &self.beam_recovery {
            w.start(false);
            w.string("element_index");
            w.uint(beam.element_index);
            w.string("node_a");
            w.uint(beam.node_a);
            w.string("node_b");
            w.uint(beam.node_b);
            w.numbers(
                "reference_rotation",
                quaternion_values(&[beam.reference_rotation]),
            )?;
            // Lines of fewer than two points draw nothing and are left out.
            let lines: Vec<_> = beam.section_shape.iter().filter(|l| l.len() >= 2).collect();
            if !lines.is_empty() {
                w.string("section_shape");
                w.start(true);
                for line in lines {
                    w.start(true);
                    for p in line {
                        w.number(p[0])?;
                        w.number(p[1])?;
                    }
                    w.end();
                }
                w.end();
            }
            w.matrix("stiffness", 12, 12, beam.stiffness.as_flattened())?;
            w.end();
        }
        w.end();
        w.string("solid_recovery");
        w.start(true);
        for solid in &self.solid_recovery {
            w.start(false);
            w.string("element_index");
            w.uint(solid.element_index);
            w.indices("nodes", &solid.nodes);
            w.matrix("stress", 6, 12, solid.stress.as_flattened())?;
            w.end();
        }
        w.end();
        w.end();
        w.out.push('\n');
        Ok(w.out)
    }

    /// `ReadFile`: the result held by the component document `text`; `file` names it in the messages. The full mass
    /// and stiffness are not stored, so `m` and `k` stay empty. Refuses a document above [MAX_COMPONENT_BYTES] and
    /// every inconsistency the C++ refuses, with its message.
    pub fn read_file(file: &str, text: &[u8]) -> Result<Self, ReductionError> {
        let read = Reader { file };
        if text.len() > MAX_COMPONENT_BYTES {
            return read.fail(&format!(
                "has {} bytes, above the limit {MAX_COMPONENT_BYTES} of this port",
                text.len()
            ));
        }
        // RapidJSON parses the text up to its first NUL byte. This port refuses invalid UTF-8 as invalid JSON, where
        // RapidJSON without kParseValidateEncodingFlag would keep the bytes inside a string.
        let end = text.iter().position(|&b| b == 0).unwrap_or(text.len());
        let document = std::str::from_utf8(&text[..end])
            .ok()
            .and_then(Value::parse_keep_duplicates);
        let Some(document) = document.filter(|d| matches!(d, Value::Object(_))) else {
            return read.fail("is not valid JSON");
        };
        let format = read.member(&document, "format")?;
        if format.as_str() != Some(FORMAT_NAME)
            || i64::from(read.count(&document, "version")?) != FORMAT_VERSION
        {
            return read.fail(&format!(
                "is not a {FORMAT_NAME} document of version {FORMAT_VERSION}"
            ));
        }
        let mut result = ReductionResult::default();
        let center = read.numbers(&document, "reference_center", 3)?;
        result.reference_center = Vec3::new(center[0], center[1], center[2]);
        let (n, _, positions) = read.matrix(&document, "reference_positions", -1, 3, false)?;
        result.reference_positions = positions
            .as_chunks::<3>()
            .0
            .iter()
            .map(|p| Vec3::new(p[0], p[1], p[2]))
            .collect();
        result.node_dof_offsets = read.indices(&document, "node_dof_offsets", u32::MAX)?;
        let offsets = &result.node_dof_offsets;
        if n == 0 || offsets.len() != n + 1 || offsets[0] != 0 {
            return read.fail("has node DOF offsets inconsistent with the node table");
        }
        for i in 0..n {
            let stride = offsets[i + 1].wrapping_sub(offsets[i]);
            if offsets[i + 1] < offsets[i] || (stride != 3 && stride != 6) {
                return read.fail("has a node with other than 3 or 6 DOFs");
            }
        }
        let stride_of = |offsets: &[u32], i: usize| offsets[i + 1] - offsets[i];
        result.reference_rotations = read.quaternions(&document, "reference_rotations", n)?;
        result.boundary_indices = read.indices(&document, "boundary_indices", n as u32)?;
        if result
            .boundary_indices
            .iter()
            .collect::<BTreeSet<_>>()
            .len()
            != result.boundary_indices.len()
        {
            return read.fail("repeats a boundary node");
        }
        result.num_requested_modes = read.count(&document, "num_requested_modes")?;
        result.num_dynamic_modes = read.count(&document, "num_dynamic_modes")?;
        result.num_gravity_shapes = read.count(&document, "num_gravity_shapes")?;
        let nd = i64::from(result.num_dynamic_modes);
        result.fixed_interface_eigenvalues = read
            .matrix(&document, "fixed_interface_eigenvalues", 1, nd, false)?
            .2;
        let rows = i64::from(*result.node_dof_offsets.last().unwrap_or(&0));
        let (_, nq, psi) = read.matrix(&document, "Psi", rows, -1, false)?;
        result.psi = psi;
        let nb = result.boundary_indices.len();
        let model = read.member(&document, "model")?;
        let mut m = ReducedModel {
            boundary_reference: read
                .matrix(model, "boundary_reference", nb as i64, 3, false)?
                .2
                .as_chunks::<3>()
                .0
                .iter()
                .map(|p| Vec3::new(p[0], p[1], p[2]))
                .collect(),
            ..ReducedModel::default()
        };
        let rotations = read.member(model, "boundary_rotations")?;
        let count = if rotations.as_array().is_some_and(|a| !a.is_empty()) {
            nb
        } else {
            0
        };
        m.boundary_rotations = read.quaternions(model, "boundary_rotations", count)?;
        let stride = if m.boundary_rotations.is_empty() {
            3
        } else {
            6
        };
        if nq as u64
            != (stride * nb) as u64
                + u64::from(result.num_dynamic_modes)
                + u64::from(result.num_gravity_shapes)
        {
            return read.fail("has a basis whose column count does not match its boundary, mode and gravity-shape counts");
        }
        let q = nq as i64;
        m.mbar = read.matrix(model, "Mbar", q, q, false)?.2;
        m.kbar = read.matrix(model, "Kbar", q, q, false)?.2;
        m.rbar = read.matrix(model, "Rbar", q, q, true)?.2;
        m.gamma = read.matrix(model, "Gamma", q, 6, false)?.2;
        m.m0 = read.matrix(model, "M0", 6 + q, 6 + q, false)?.2;
        m.c = read.matrix(model, "C", 3 * q, 6 + q, false)?.2;
        m.h = read.matrix(model, "H", 3 * q, 3 * q, false)?.2;
        result.model = m;
        let Some(beams) = read.member(&document, "beam_recovery")?.as_array() else {
            return read.fail("entry 'beam_recovery' is not an array");
        };
        for value in beams {
            let element_index = read.count(value, "element_index")?;
            let node_a = read.count(value, "node_a")?;
            let node_b = read.count(value, "node_b")?;
            let offsets = &result.node_dof_offsets;
            if node_a as usize >= n
                || node_b as usize >= n
                || stride_of(offsets, node_a as usize) != 6
                || stride_of(offsets, node_b as usize) != 6
            {
                return read.fail("has a beam whose end nodes are not 6-DOF nodes of the table");
            }
            let reference_rotation = read.quaternions(value, "reference_rotation", 1)?[0];
            let section_shape = match value.get("section_shape") {
                Some(_) => read.section_shape(value, "section_shape")?,
                None => Vec::new(),
            };
            let data = read.matrix(value, "stiffness", 12, 12, false)?.2;
            let mut stiffness = [[0.; 12]; 12];
            stiffness.as_flattened_mut().copy_from_slice(&data);
            result.beam_recovery.push(BeamRecovery {
                element_index,
                node_a,
                node_b,
                reference_rotation,
                stiffness,
                section_shape,
            });
        }
        let Some(solids) = read.member(&document, "solid_recovery")?.as_array() else {
            return read.fail("entry 'solid_recovery' is not an array");
        };
        for value in solids {
            let element_index = read.count(value, "element_index")?;
            let nodes = read.indices(value, "nodes", n as u32)?;
            if nodes.len() != 4 {
                return read.fail("has a tetrahedron without four nodes");
            }
            if nodes
                .iter()
                .any(|&i| stride_of(&result.node_dof_offsets, i as usize) != 3)
            {
                return read.fail("has a tetrahedron on a node with rotations");
            }
            let data = read.matrix(value, "stress", 6, 12, false)?.2;
            let mut stress = [[0.; 12]; 6];
            stress.as_flattened_mut().copy_from_slice(&data);
            result.solid_recovery.push(SolidRecovery {
                element_index,
                nodes: [nodes[0], nodes[1], nodes[2], nodes[3]],
                stress,
            });
        }
        let points: Vec<[f64; 3]> = result
            .reference_positions
            .iter()
            .map(|p| [p.x, p.y, p.z])
            .collect();
        if document.get("surface").is_some() {
            let nodes = read.indices(&document, "surface", n as u32)?;
            if nodes.len() % 3 != 0 {
                return read.fail(
                    "entry 'surface' does not hold triangles (a multiple of three node indices)",
                );
            }
            result.surface = nodes.as_chunks::<3>().0.to_vec();
        } else {
            // Without the entry, the surface is that of the tetrahedra.
            let mut surface = SurfaceBuilder::default();
            for solid in &result.solid_recovery {
                surface.add_tetrahedron(solid.nodes, &points);
            }
            result.surface = surface.build(&points).unwrap_or_default();
        }
        Ok(result)
    }
}

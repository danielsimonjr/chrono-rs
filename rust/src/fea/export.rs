// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChMeshExporter`: the cells of a mesh of ANCF cables, ANCF 3423 shells and
//! ANCF 3813 bricks, and a frame of its motion, as legacy ASCII VTK text.
//! Numbers have the six digits of a C++ stream.
//!
//! With `compiled_quirks` the text is the one of the C++ for every mesh. The
//! default differs from it in three points, where the compiled file is not
//! valid or holds the numbers of another element:
//! - an element of another type is left out. C++ counts it in CELLS,
//!   CELL_TYPES and the data without a line for its nodes
//!   (ChMeshExporter.cpp:47, 121);
//! - CELL_DATA counts the bricks. C++ omits them but writes their values
//!   (ChMeshExporter.cpp:155-163);
//! - a brick has the deflection and strain zero, and the third strain of a
//!   cable is zero. C++ repeats the values of the element before
//!   (ChMeshExporter.cpp:167-187).

use crate::beam::ancf::CableElement;
use crate::cxx_text::general;
use crate::math::Vec3;
use crate::shell_ancf::Element as ShellElement;
use std::fmt::Write;

/// Most nodes and most cells of a file.
pub const MAX_ITEMS: usize = 100_000;
/// Longest cell text of a frame in bytes: [`MAX_ITEMS`] bricks on nodes below [`MAX_ITEMS`], 54 bytes each, and the
/// two headings.
pub const MAX_MESH_TEXT: usize = 54 * MAX_ITEMS + 40;

/// An element of the mesh, with the numbers that a frame has for it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ExportCell {
    /// `ChElementCableANCF`: nodes A and B, `GetCurrLength() -
    /// GetRestLength()` in m and the axial strain and curvature (1/m) of
    /// `EvaluateSectionStrain` at the middle.
    Cable {
        nodes: [usize; 2],
        stretch: f64,
        strain: [f64; 2],
    },
    /// `ChElementShellANCF_3423`: nodes A to D, `EvaluateDeflection` in m and
    /// the strains xx, yy and xy of the first layer at the center.
    Shell {
        nodes: [usize; 4],
        deflection: f64,
        strain: [f64; 3],
    },
    /// `ChElementHexaANCF_3813`: nodes A to H.
    Brick([usize; 8]),
    /// An element of another type, which has no VTK cell.
    Other,
}

impl ExportCell {
    /// A cable with the node coordinates `q` (position and slope of A, then of
    /// B). `None` when these are not finite.
    pub fn cable(nodes: [usize; 2], cable: &CableElement, q: [Vec3; 4]) -> Option<Self> {
        let stretch = CableElement::current_length(q) - cable.rest_length();
        Some(Self::Cable {
            nodes,
            stretch: stretch.is_finite().then_some(stretch)?,
            strain: cable.section_strain(0., q)?,
        })
    }

    /// A shell with the node coordinates `x`. The strain belongs to the last
    /// force evaluation of `shell`; `None` before the first one.
    pub fn shell(nodes: [usize; 4], shell: &ShellElement, x: &[f64; 24]) -> Option<Self> {
        let (strain, _) = shell.section_strain_stress([0.; 3], 0).ok()?;
        Some(Self::Shell {
            nodes,
            deflection: shell.deflection(x).ok()?,
            strain: [strain[0], strain[1], strain[3]],
        })
    }

    fn nodes(&self) -> &[usize] {
        match self {
            Self::Cable { nodes, .. } => nodes,
            Self::Shell { nodes, .. } => nodes,
            Self::Brick(nodes) => nodes,
            Self::Other => &[],
        }
    }

    // The VTK cell type.
    fn vtk_type(&self) -> Option<u8> {
        match self {
            Self::Cable { .. } => Some(3),
            Self::Shell { .. } => Some(9),
            Self::Brick(_) => Some(12),
            Self::Other => None,
        }
    }
}

/// A node of the mesh: position in m, velocity in m/s, acceleration in m/s².
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ExportNode {
    pub position: Vec3,
    pub velocity: Vec3,
    pub acceleration: Vec3,
}

// C++ adds this to every value but the positions, so that none is zero.
const OFFSET: f64 = 1e-20;

fn vector(out: &mut String, v: Vec3) {
    let [x, y, z] = [v.x, v.y, v.z].map(|x| general(x, 6));
    // Writing to a String cannot fail.
    let _ = writeln!(out, "{x} {y} {z}");
}

/// `ChMeshExporter::WriteMesh`: the CELLS and CELL_TYPES sections. The node
/// indices are the places in the node list of the mesh. `None` for more than
/// [`MAX_ITEMS`] cells.
pub fn write_mesh(cells: &[ExportCell], compiled_quirks: bool) -> Option<String> {
    (cells.len() <= MAX_ITEMS).then_some(())?;
    let known = cells.iter().filter_map(|c| Some((c, c.vtk_type()?)));
    let count = if compiled_quirks {
        cells.len()
    } else {
        known.clone().count()
    };
    let size: usize = known.clone().map(|(c, _)| 1 + c.nodes().len()).sum();
    let mut out = format!("\nCELLS {count} {size}\n");
    for (c, _) in known.clone() {
        let _ = write!(out, "{} ", c.nodes().len());
        for n in c.nodes() {
            let _ = write!(out, "{n} ");
        }
        out.push('\n');
    }
    let _ = writeln!(out, "\nCELL_TYPES {count}");
    for (_, t) in known {
        let _ = writeln!(out, "{t}");
    }
    Some(out)
}

/// `ChMeshExporter::WriteFrame`: a VTK file of the mesh at its present state.
/// `mesh_text` is the result of [`write_mesh`] for the same cells. `None` for
/// more than [`MAX_ITEMS`] nodes or cells, a cell of a node that is not there,
/// a number that is not finite, or a `mesh_text` that is
/// empty or longer than [`MAX_MESH_TEXT`].
pub fn write_frame(
    nodes: &[ExportNode],
    mesh_text: &str,
    cells: &[ExportCell],
    compiled_quirks: bool,
) -> Option<String> {
    (nodes.len().max(cells.len()) <= MAX_ITEMS).then_some(())?;
    (1..=MAX_MESH_TEXT)
        .contains(&mesh_text.len())
        .then_some(())?;
    let finite = |n: &ExportNode| {
        n.position.is_finite() && n.velocity.is_finite() && n.acceleration.is_finite()
    };
    nodes.iter().all(finite).then_some(())?;
    let mut data: Vec<(f64, Vec3)> = Vec::with_capacity(cells.len());
    let mut counted = 0;
    let (mut scalar, mut strain) = (0., Vec3::ZERO);
    for c in cells {
        c.nodes().iter().all(|&n| n < nodes.len()).then_some(())?;
        if !compiled_quirks {
            (scalar, strain) = (0., Vec3::ZERO);
        }
        match *c {
            ExportCell::Cable {
                stretch,
                strain: [x, y],
                ..
            } => (scalar, strain) = (stretch, Vec3::new(x, y, strain.z)),
            ExportCell::Shell {
                deflection,
                strain: [x, y, z],
                ..
            } => (scalar, strain) = (deflection, Vec3::new(x, y, z)),
            ExportCell::Brick(_) | ExportCell::Other => {}
        }
        strain += Vec3::new(OFFSET, OFFSET, OFFSET);
        (f64::is_finite(scalar) && strain.is_finite()).then_some(())?;
        if compiled_quirks || c.vtk_type().is_some() {
            data.push((scalar + OFFSET, strain));
        }
        counted += usize::from(match c {
            ExportCell::Brick(_) => !compiled_quirks,
            ExportCell::Other => false,
            _ => true,
        });
    }
    let mut out = format!(
        "# vtk DataFile Version 2.0\nUnstructured Grid Example\nASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS {} float\n",
        nodes.len()
    );
    for n in nodes {
        vector(&mut out, n.position);
    }
    out.push_str(mesh_text);
    let _ = write!(
        out,
        "\nCELL_DATA {counted}\nSCALARS Deflection float 1\nLOOKUP_TABLE default\n"
    );
    for (scalar, _) in &data {
        out.push_str(&general(*scalar, 6));
        out.push('\n');
    }
    out.push_str("VECTORS Strain float\n");
    for &(_, strain) in &data {
        vector(&mut out, strain);
    }
    let _ = write!(
        out,
        "\nPOINT_DATA {}\nVECTORS Velocity float\n",
        nodes.len()
    );
    let offset = Vec3::new(OFFSET, OFFSET, OFFSET);
    for n in nodes {
        vector(&mut out, n.velocity + offset);
    }
    out.push_str("VECTORS Acceleration float\n");
    for n in nodes {
        vector(&mut out, n.acceleration + offset);
    }
    Some(out)
}

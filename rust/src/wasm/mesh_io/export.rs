//! `ChMeshExporter` over the shared text and number buffers.
use super::text;
use crate::fea::export::{write_frame, write_mesh, ExportCell, ExportNode, MAX_ITEMS};
use crate::math::Vec3;
use crate::wasm::geometry::{index, Input, INPUT};

// The cells: a type each (0 cable, 1 shell, 2 brick, 3 other), its nodes and its numbers.
fn cells(mut d: &[f64]) -> Option<Vec<ExportCell>> {
    fn take<const N: usize>(d: &mut &[f64]) -> Option<[f64; N]> {
        let (head, rest) = d.split_first_chunk::<N>()?;
        *d = rest;
        Some(*head)
    }
    fn nodes<const N: usize>(d: &mut &[f64]) -> Option<[usize; N]> {
        let mut out = [0; N];
        for (o, x) in out.iter_mut().zip(take::<N>(d)?) {
            *o = index(x)?;
        }
        Some(out)
    }
    let mut out = Vec::new();
    while let Some((&kind, rest)) = d.split_first() {
        (out.len() < MAX_ITEMS).then_some(())?;
        d = rest;
        out.push(match index(kind)? {
            0 => {
                let nodes = nodes(&mut d)?;
                let [stretch, x, y] = take(&mut d)?;
                ExportCell::Cable {
                    nodes,
                    stretch,
                    strain: [x, y],
                }
            }
            1 => {
                let nodes = nodes(&mut d)?;
                let [deflection, x, y, z] = take(&mut d)?;
                ExportCell::Shell {
                    nodes,
                    deflection,
                    strain: [x, y, z],
                }
            }
            2 => ExportCell::Brick(nodes(&mut d)?),
            3 => ExportCell::Other,
            _ => return None,
        });
    }
    Some(out)
}

/// `ChMeshExporter::WriteMesh` of the cells in `mesh_values`. Leaves the text in the byte buffer and returns its
/// length, 0 for refused cells.
#[no_mangle]
pub extern "C" fn mesh_write_cells(compiled_quirks: bool) -> i32 {
    let input = Input::take();
    cells(&input)
        .and_then(|c| write_mesh(&c, compiled_quirks))
        .map_or(0, text)
}

/// `ChMeshExporter::WriteFrame` with the text of [`mesh_write_cells`] in the byte input. `mesh_values` holds nine
/// numbers for each of the `nodes` nodes (position, velocity, acceleration), then the cells. Leaves the text in the
/// byte buffer and returns its length, 0 for refused input.
#[no_mangle]
pub extern "C" fn mesh_write_frame(nodes: usize, compiled_quirks: bool) -> i32 {
    let input = Input::take();
    let write = || {
        (nodes <= MAX_ITEMS).then_some(())?;
        let (states, rest) = input.split_at_checked(9 * nodes)?;
        let v = |d: &[f64], i: usize| Vec3::new(d[i], d[i + 1], d[i + 2]);
        let states: Vec<ExportNode> = states
            .as_chunks::<9>()
            .0
            .iter()
            .map(|d| ExportNode {
                position: v(d, 0),
                velocity: v(d, 3),
                acceleration: v(d, 6),
            })
            .collect();
        let cells = cells(rest)?;
        INPUT.with_borrow(|bytes| {
            let mesh_text = std::str::from_utf8(bytes).ok()?;
            write_frame(&states, mesh_text, &cells, compiled_quirks)
        })
    };
    write().map_or(0, text)
}

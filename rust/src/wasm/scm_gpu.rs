//! Host half of the SCM contact kernel on WebGPU (chrono_rs::soil::device),
//! for `rust/web/scm-gpu.mjs`. The caller writes the input block with
//! `mesh_values` and reads the result block with `output_buffer`. Every
//! function returns the number of result values, or zero for a rejected input.

use super::{geometry::DATA, sph::publish};
use crate::soil::{
    device::{self, INPUTS, MAX_HITS, OUTPUTS, PARAMETERS},
    Contact, Node, Soil,
};

// Hits of an input block: 8 values each, as device::INPUTS orders them.
fn hits(values: &[f64], count: usize) -> Option<Vec<(Node, Contact)>> {
    if !(1..=MAX_HITS).contains(&count) || values.len() != INPUTS * count {
        return None;
    }
    Some(
        values
            .as_chunks::<INPUTS>()
            .0
            .iter()
            .map(|h| {
                let node = Node {
                    plastic_sinkage: h[5],
                    yield_pressure: h[6],
                    shear_displacement: h[7],
                };
                let contact = Contact {
                    sinkage: h[0],
                    normal_speed: h[1],
                    slip_speed: h[2],
                    patch_area: h[3],
                    patch_perimeter: h[4],
                };
                (node, contact)
            })
            .collect(),
    )
}

// The soil values and the step that start an input block, then the hits.
fn block(v: &[f64]) -> Option<(Soil, f64, &[f64])> {
    let (head, body) = v.split_at_checked(9)?;
    let soil = Soil {
        k_phi: head[0],
        k_c: head[1],
        n: head[2],
        cohesion: head[3],
        friction_deg: head[4],
        janosi: head[5],
        elastic: head[6],
        damping: head[7],
    };
    Some((soil, head[8], body))
}

/// Pack hits for scm.wgsl. Input: the 8 soil values of `soil_step` (k_phi,
/// k_c, n, cohesion, friction angle in degrees, Janosi scale, elastic
/// stiffness, damping), the step, then `count` hits of 8 values: sinkage,
/// normal speed, slip speed, patch area and perimeter, plastic sinkage, yield
/// pressure and shear displacement. `count` is at most 262,144. Result: the
/// 12 parameters, then 8 values per hit, all f32 values.
#[no_mangle]
pub extern "C" fn scm_gpu_pack(count: usize) -> usize {
    let out = DATA.with_borrow(|v| {
        let (soil, dt, body) = block(v)?;
        let setup = device::pack(&soil, dt, &hits(body, count)?).ok()?;
        let mut out = Vec::with_capacity(PARAMETERS + setup.hits.len());
        out.extend(
            setup
                .parameters
                .iter()
                .chain(&setup.hits)
                .map(|&x| f64::from(x)),
        );
        Some(out)
    });
    out.map_or(0, publish)
}

/// Check the readback of scm.wgsl. Input: the `8 count` floats of the output
/// buffer (written as f64), then the `count` hits of the pack. Result: 7
/// values per hit as `soil_step` returns them; a separated hit keeps its
/// history and has zero stresses.
#[no_mangle]
pub extern "C" fn scm_gpu_unpack(count: usize) -> usize {
    let out = DATA.with_borrow(|v| {
        let floats = OUTPUTS.checked_mul(count)?;
        let (readback, body) = v.split_at_checked(floats)?;
        let hits = hits(body, count)?;
        let readback: Vec<f32> = readback.iter().map(|&x| x as f32).collect();
        let result = device::unpack(&readback, &hits).ok()?;
        Some(
            result
                .iter()
                .flat_map(|(n, s)| {
                    [
                        s.pressure,
                        s.shear,
                        s.elastic_sinkage,
                        s.plastic_flow,
                        n.plastic_sinkage,
                        n.yield_pressure,
                        n.shear_displacement,
                    ]
                })
                .collect::<Vec<f64>>(),
        )
    });
    out.map_or(0, publish)
}

/// The CPU form of `scm_gpu_pack` and `scm_gpu_unpack`: Node::step for each
/// hit with the input of `scm_gpu_pack`. Result: 7 values per hit as
/// `soil_step` returns them, or zero if any hit is rejected.
#[no_mangle]
pub extern "C" fn scm_cpu_contact(count: usize) -> usize {
    let out = DATA.with_borrow(|v| {
        let (soil, dt, body) = block(v)?;
        let hits = hits(body, count)?;
        let mut out = Vec::with_capacity(7 * hits.len());
        for (mut node, contact) in hits {
            let s = node.step(&soil, contact, dt).ok()?;
            out.extend([
                s.pressure,
                s.shear,
                s.elastic_sinkage,
                s.plastic_flow,
                node.plastic_sinkage,
                node.yield_pressure,
                node.shear_displacement,
            ]);
        }
        Some(out)
    });
    out.map_or(0, publish)
}

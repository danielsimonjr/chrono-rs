//! ChFfrfReduction and ChFfrfReductionResult (ChFfrfReduction.h) at the Wasm boundary. One reduction result is held
//! between calls; a rejected call leaves it and DATA as they were and keeps the message for
//! [ffrf_reduction_error].
use super::super::geometry::{index, pose, Input, INPUT};
use crate::{
    ffrf::reduction::{
        Reduction, ReductionError, ReductionResult, Tetrahedron, Triplets, MAX_FULL_COORDINATES,
    },
    math::Vec3,
};
use std::cell::RefCell;

thread_local! {
    static RESULT: RefCell<Option<ReductionResult>> = const { RefCell::new(None) };
    static ERROR: RefCell<String> = const { RefCell::new(String::new()) };
}

/// Largest number of matrix entries of one input matrix: a full 512 x 512 matrix.
pub(crate) const MAX_ENTRIES: usize = MAX_FULL_COORDINATES * MAX_FULL_COORDINATES;
/// Largest number of tetrahedra of one input.
pub(crate) const MAX_TETRAHEDRA: usize = 1 << 16;

fn rejected(error: ReductionError) -> usize {
    ERROR.set(error.0);
    0
}

fn entries(values: &[f64]) -> Option<Vec<(usize, usize, f64)>> {
    values
        .as_chunks::<3>()
        .0
        .iter()
        .map(|&[r, c, v]| Some((index(r)?, index(c)?, v)))
        .collect()
}

/// The message of the last rejected reduction call, in the byte buffer of `surface_bytes`; returns its length.
#[no_mangle]
pub extern "C" fn ffrf_reduction_error() -> usize {
    let text = ERROR.with_borrow(|e| e.clone().into_bytes());
    let size = text.len();
    INPUT.with_borrow_mut(|out| *out = text);
    size
}

/// `ChFfrfReduction::BuildFromMatrices`. DATA holds `n` absolute positions (xyz), `nm` mass entries and `nk`
/// stiffness entries (row, column, value) of matrices of `size` rows, `nb` boundary node indices and `nt` tetrahedra
/// (four nodes, Young's modulus, Poisson's ratio). Returns the number of reduced coordinates and keeps the result, or 0
/// with the previous result and DATA unchanged.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn ffrf_reduction_build(
    n: usize,
    size: usize,
    nm: usize,
    nk: usize,
    nb: usize,
    nt: usize,
    num_modes: u32,
    gravity: bool,
) -> usize {
    let input = Input::take();
    if n > MAX_FULL_COORDINATES / 3
        || size > MAX_FULL_COORDINATES
        || nm > MAX_ENTRIES
        || nk > MAX_ENTRIES
        || nb > n
        || nt > MAX_TETRAHEDRA
        || input.len() != 3 * n + 3 * nm + 3 * nk + nb + 6 * nt
    {
        return rejected(ReductionError(
            "FFRF reduction input has an invalid size".into(),
        ));
    }
    let mut rest: &[f64] = &input;
    let mut take = |k: usize| rest.split_off(..k).unwrap_or_default();
    let positions: Vec<Vec3> = take(3 * n)
        .as_chunks::<3>()
        .0
        .iter()
        .map(|&[x, y, z]| Vec3::new(x, y, z))
        .collect();
    let (Some(m), Some(k)) = (entries(take(3 * nm)), entries(take(3 * nk))) else {
        return rejected(ReductionError(
            "FFRF reduction input has an invalid matrix index".into(),
        ));
    };
    let Some(boundary) = take(nb)
        .iter()
        .map(|&x| index(x).map(|i| i as u32))
        .collect::<Option<Vec<_>>>()
    else {
        return rejected(ReductionError(
            "FFRF reduction input has an invalid boundary index".into(),
        ));
    };
    let Some(tets) = take(6 * nt)
        .as_chunks::<6>()
        .0
        .iter()
        .map(|t| {
            Some(Tetrahedron {
                nodes: [index(t[0])?, index(t[1])?, index(t[2])?, index(t[3])?].map(|i| i as u32),
                young_modulus: t[4],
                poisson_ratio: t[5],
            })
        })
        .collect::<Option<Vec<_>>>()
    else {
        return rejected(ReductionError(
            "FFRF reduction input has an invalid tetrahedron node".into(),
        ));
    };
    match Reduction::build_from_matrices(
        &positions,
        Triplets { size, entries: &m },
        Triplets { size, entries: &k },
        &boundary,
        num_modes,
        gravity,
        &tets,
    ) {
        Ok(result) => {
            let nq = result.num_coordinates();
            RESULT.set(Some(result));
            nq
        }
        Err(e) => rejected(e),
    }
}

/// One field of the held result into DATA as its length followed by its values; returns length + 1, or 0 without a
/// result or for an unknown field. Fields: 0 Psi, 1 Mbar, 2 Kbar, 3 Rbar, 4 Gamma, 5 M0, 6 C, 7 H, 8 reference_center,
/// 9 reference_positions, 10 fixed_interface_eigenvalues, 11 the counts (requested, dynamic and gravity modes, nq,
/// FE rows), 12 boundary_reference, 13 surface, 14 the solid stress operators (6 x 12 each), 15 boundary_indices,
/// 16 node_dof_offsets, 17 boundary_rotations (wxyz), 18 reference_rotations (wxyz), 19 M, 20 K.
#[no_mangle]
pub extern "C" fn ffrf_reduction_get(field: usize) -> usize {
    let values = RESULT.with_borrow(|r| {
        let r = r.as_ref()?;
        let m = &r.model;
        let vecs = |v: &[Vec3]| v.iter().flat_map(|p| [p.x, p.y, p.z]).collect::<Vec<_>>();
        let quats = |v: &[crate::math::Quat]| {
            v.iter()
                .flat_map(|q| [q.w, q.x, q.y, q.z])
                .collect::<Vec<_>>()
        };
        let ints = |v: &[u32]| v.iter().map(|&i| f64::from(i)).collect::<Vec<_>>();
        Some(match field {
            0 => r.psi.clone(),
            1 => m.mbar.clone(),
            2 => m.kbar.clone(),
            3 => m.rbar.clone(),
            4 => m.gamma.clone(),
            5 => m.m0.clone(),
            6 => m.c.clone(),
            7 => m.h.clone(),
            8 => vecs(&[r.reference_center]),
            9 => vecs(&r.reference_positions),
            10 => r.fixed_interface_eigenvalues.clone(),
            11 => vec![
                f64::from(r.num_requested_modes),
                f64::from(r.num_dynamic_modes),
                f64::from(r.num_gravity_shapes),
                r.num_coordinates() as f64,
                f64::from(*r.node_dof_offsets.last()?),
            ],
            12 => vecs(&m.boundary_reference),
            13 => r.surface.iter().flatten().map(|&i| f64::from(i)).collect(),
            14 => r
                .solid_recovery
                .iter()
                .flat_map(|s| s.stress.as_flattened().to_vec())
                .collect(),
            15 => ints(&r.boundary_indices),
            16 => ints(&r.node_dof_offsets),
            17 => quats(&m.boundary_rotations),
            18 => quats(&r.reference_rotations),
            19 => r.m.clone(),
            20 => r.k.clone(),
            _ => return None,
        })
    });
    let Some(values) = values else { return 0 };
    let mut out = Vec::with_capacity(values.len() + 1);
    out.push(values.len() as f64);
    out.extend(values);
    let count = out.len();
    super::DATA.set(out);
    count
}

/// `ChFfrfReduction::SetRayleighDamping` (`kind` 0: alpha, beta) or `SetModalDamping` (`kind` 1: the ratio `a`) on
/// the held model. False with the model unchanged for a rejected call or without a result.
#[no_mangle]
pub extern "C" fn ffrf_reduction_damping(kind: u32, a: f64, b: f64) -> bool {
    RESULT.with_borrow_mut(|r| {
        let Some(r) = r.as_mut() else { return false };
        let mut model = r.model.clone();
        let done = match kind {
            0 => Reduction::set_rayleigh_damping(&mut model, a, b),
            1 => Reduction::set_modal_damping(&mut model, a),
            _ => Err(ReductionError("FFRF damping kind is unknown".into())),
        };
        match done {
            Ok(()) => {
                r.model = model;
                true
            }
            Err(e) => {
                ERROR.set(e.0);
                false
            }
        }
    })
}

/// `ChFfrfReductionResult::Recover`. DATA holds the frame (position, wxyz) and the `nq` elastic coordinates. Returns
/// the node frames (position, wxyz each) then the solid stresses (6 each), or 0 with DATA unchanged.
#[no_mangle]
pub extern "C" fn ffrf_reduction_recover() -> usize {
    let input = Input::take();
    let out = RESULT.with_borrow(|r| {
        let r = r.as_ref()?;
        let (frame, q) = input.split_first_chunk::<7>()?;
        let state = match r.recover(&pose(*frame), q) {
            Ok(s) => s,
            Err(e) => {
                ERROR.set(e.0);
                return None;
            }
        };
        let mut out: Vec<f64> = state
            .nodes
            .iter()
            .flat_map(|f| super::super::geometry::fields(*f))
            .collect();
        out.extend(state.solids.iter().flatten());
        Some(out)
    });
    match out {
        Some(out) => input.publish_within(out, 7 * MAX_FULL_COORDINATES + 6 * MAX_TETRAHEDRA),
        None => 0,
    }
}

thread_local! {
    static NASTRAN: RefCell<Option<crate::ffrf::nastran::NastranModel>> = const { RefCell::new(None) };
}

/// `ChFfrfNastranLoader::Load`. The byte buffer of `input_buffer` holds the bulk data name and file, the OUTPUT4 name
/// and file and the F06 name and file, of the six given lengths. Keeps the model and returns its grid count, or 0 with
/// the previous model kept and the message for [ffrf_reduction_error]. Each file is limited by the loader
/// (8 MiB of text, 32 MiB of OUTPUT4) and each name to 4096 bytes.
#[no_mangle]
pub extern "C" fn ffrf_nastran_load(
    bdf_name: usize,
    bdf: usize,
    op4_name: usize,
    op4: usize,
    f06_name: usize,
    f06: usize,
) -> usize {
    use crate::ffrf::nastran::{NastranFile, NastranLoader};
    let lengths = [bdf_name, bdf, op4_name, op4, f06_name, f06];
    let result = INPUT.with_borrow(|bytes| {
        if lengths.iter().step_by(2).any(|&n| n > 4096)
            || lengths.iter().try_fold(0_usize, |s, &n| s.checked_add(n)) != Some(bytes.len())
        {
            return Err(ReductionError(
                "FFRF Nastran input has invalid lengths".into(),
            ));
        }
        let mut rest: &[u8] = bytes;
        let mut parts = lengths.map(|n| rest.split_off(..n).unwrap_or_default());
        let mut file = |k: usize| -> Result<NastranFile, ReductionError> {
            let name = std::str::from_utf8(std::mem::take(&mut parts[2 * k]))
                .map_err(|_| ReductionError("FFRF Nastran file name is not UTF-8".into()))?;
            Ok(NastranFile {
                name,
                bytes: std::mem::take(&mut parts[2 * k + 1]),
            })
        };
        let (b, o, f) = (file(0)?, file(1)?, file(2)?);
        NastranLoader::load(b, o, f)
    });
    match result {
        Ok(model) => {
            let n = model.grid_ids.len();
            NASTRAN.set(Some(model));
            n
        }
        Err(e) => rejected(e),
    }
}

/// One field of the held Nastran model into DATA as its length followed by its values; returns length + 1, or 0.
/// Fields: 0 grid_ids, 1 positions, 2 M entries (row, column, value), 3 K entries, 4 tetrahedra (four nodes, E, nu),
/// 5 element_ids.
#[no_mangle]
pub extern "C" fn ffrf_nastran_get(field: usize) -> usize {
    let values = NASTRAN.with_borrow(|m| {
        let m = m.as_ref()?;
        let triplets = |t: &[(usize, usize, f64)]| {
            t.iter()
                .flat_map(|&(r, c, v)| [r as f64, c as f64, v])
                .collect::<Vec<_>>()
        };
        Some(match field {
            0 => m.grid_ids.iter().map(|&i| f64::from(i)).collect(),
            1 => m.positions.iter().flat_map(|p| [p.x, p.y, p.z]).collect(),
            2 => triplets(&m.m),
            3 => triplets(&m.k),
            4 => m
                .tetrahedra
                .iter()
                .flat_map(|t| {
                    t.nodes
                        .iter()
                        .map(|&n| f64::from(n))
                        .chain([t.young_modulus, t.poisson_ratio])
                        .collect::<Vec<_>>()
                })
                .collect(),
            5 => m.element_ids.iter().map(|&i| f64::from(i)).collect(),
            _ => return None,
        })
    });
    let Some(values) = values else { return 0 };
    let mut out = Vec::with_capacity(values.len() + 1);
    out.push(values.len() as f64);
    out.extend(values);
    let count = out.len();
    super::DATA.set(out);
    count
}

/// `ChFfrfNastranModel::GetNodeIndex` on the held model: the node-table index, or -1 with the message for
/// [ffrf_reduction_error].
#[no_mangle]
pub extern "C" fn ffrf_nastran_node_index(grid_id: i32) -> i32 {
    NASTRAN.with_borrow(|m| match m.as_ref().map(|m| m.get_node_index(grid_id)) {
        Some(Ok(i)) => i32::try_from(i).unwrap_or(-1),
        Some(Err(e)) => {
            ERROR.set(e.0);
            -1
        }
        None => -1,
    })
}

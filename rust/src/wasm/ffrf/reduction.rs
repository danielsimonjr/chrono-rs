//! ChFfrfReduction and ChFfrfReductionResult (ChFfrfReduction.h) at the Wasm boundary. One reduction result is held
//! between calls; a rejected call leaves it and DATA as they were and keeps the message for
//! [ffrf_reduction_error].
use super::super::{
    beam::euler::read_section,
    geometry::{index, pose, Input, INPUT},
};
use crate::{
    ffrf::reduction::{
        RecoveredBeam, Reduction, ReductionError, ReductionResult, SourceElement, SourceMesh,
        SourceNode, Tetrahedron, Triplets, MAX_FULL_COORDINATES,
    },
    hexa::Material,
    math::{Quat, Vec3, Wrench},
};
use std::cell::RefCell;

thread_local! {
    pub(super) static RESULT: RefCell<Option<ReductionResult>> = const { RefCell::new(None) };
    pub(super) static ERROR: RefCell<String> = const { RefCell::new(String::new()) };
}

/// Largest number of matrix entries of one input matrix: a full 512 x 512 matrix.
pub(crate) const MAX_ENTRIES: usize = MAX_FULL_COORDINATES * MAX_FULL_COORDINATES;
/// Largest number of tetrahedra of one input.
pub(crate) const MAX_TETRAHEDRA: usize = 1 << 16;
/// Largest number of values of one input mesh, enough for the two matrices of an element with every coordinate.
const MAX_MESH_VALUES: usize = 3 * MAX_ENTRIES;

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

/// Reads the numbers of DATA in order; `None` past their end.
struct Reader<'a>(&'a [f64]);

impl<'a> Reader<'a> {
    fn take(&mut self, count: usize) -> Option<&'a [f64]> {
        self.0.split_off(..count)
    }

    fn array<const N: usize>(&mut self) -> Option<[f64; N]> {
        self.take(N)?.try_into().ok()
    }

    fn vector(&mut self) -> Option<Vec3> {
        self.array().map(|[x, y, z]| Vec3::new(x, y, z))
    }

    /// A count that the numbers left can hold.
    fn count(&mut self) -> Option<usize> {
        let [n] = self.array()?;
        index(n).filter(|&n| n <= self.0.len())
    }

    fn list<T>(&mut self, mut item: impl FnMut(&mut Self) -> Option<T>) -> Option<Vec<T>> {
        let n = self.count()?;
        (0..n).map(|_| item(self)).collect()
    }

    fn id(&mut self) -> Option<u32> {
        let [n] = self.array()?;
        index(n).map(|n| n as u32)
    }

    fn node(&mut self) -> Option<SourceNode> {
        let reference = pose(self.take(7)?.try_into().ok()?);
        let present = pose(self.take(7)?.try_into().ok()?);
        let [rotations, fixed, mass] = self.array()?;
        let mut inertia = [[0.; 3]; 3];
        inertia.as_flattened_mut().copy_from_slice(self.take(9)?);
        Some(SourceNode {
            reference,
            pose: present,
            rotations: rotations == 1.,
            fixed: fixed == 1.,
            mass,
            inertia,
            force: self.vector()?,
            torque: self.vector()?,
        })
    }

    fn element(&mut self) -> Option<SourceElement> {
        let [kind] = self.array()?;
        let nodes = self.list(Self::id)?;
        match kind {
            0. => {
                let [young, poisson, density] = self.array()?;
                let material = Material::new(young, poisson, density).ok()?;
                Some(SourceElement::Solid { nodes, material })
            }
            1. => {
                let n = 3 * nodes.len();
                let square = n.checked_mul(n)?;
                Some(SourceElement::Operators {
                    nodes,
                    stiffness: self.take(square)?.to_vec(),
                    mass: self.take(square)?.to_vec(),
                    force: self.take(n)?.to_vec(),
                })
            }
            2. => {
                let up = self.vector()?;
                let (section, rest) = read_section(self.0, true)?;
                self.0 = rest;
                Some(SourceElement::Beam {
                    nodes: nodes.try_into().ok()?,
                    up,
                    section,
                    section_shape: self.list(|r| r.list(Self::array))?,
                })
            }
            _ => None,
        }
    }

    fn mesh(&mut self) -> Option<(SourceMesh, Vec<u32>)> {
        let mesh = SourceMesh {
            nodes: self.list(Self::node)?,
            elements: self.list(Self::element)?,
            loads: self.list(|r| r.list(Self::id))?,
            contacts: self.list(|r| r.list(Self::id))?,
            constraints: self.list(|r| r.list(|r| Some((r.id()?, u8::try_from(r.id()?).ok()?))))?,
        };
        let boundary = self.list(Self::id)?;
        self.0.is_empty().then_some((mesh, boundary))
    }
}

/// `ChFfrfReduction::Build`, or `BuildWithRotations` for `rotations`, on the mesh in DATA. Every list starts with its
/// length. The lists are: the nodes (reference pose and present pose with wxyz, 1 with rotations, 1 when fixed, mass,
/// inertia row-major, force, torque); the elements (kind, node list, then for 0 a solid Young's modulus, Poisson's
/// ratio and density, for 1 operators the stiffness, mass and force, for 2 an Euler beam the up vector, the section as
/// `euler_frame_init_offset` reads it and the list of section lines, each a list of points); the loads and the contact
/// surfaces (node lists); the constraint rows (lists of node and coordinate); the boundary. Returns the number of
/// reduced coordinates and keeps the result, or 0 with the previous result and DATA unchanged.
#[no_mangle]
pub extern "C" fn ffrf_reduction_mesh(
    num_modes: u32,
    gravity: bool,
    rotations: bool,
    compiled_quirks: bool,
) -> usize {
    let input = Input::take();
    let parsed = if input.len() > MAX_MESH_VALUES {
        None
    } else {
        Reader(&input).mesh()
    };
    let Some((mesh, boundary)) = parsed else {
        return rejected(ReductionError("FFRF mesh input is invalid".into()));
    };
    let build = if rotations {
        Reduction::build_with_rotations
    } else {
        Reduction::build
    };
    match build(&mesh, &boundary, num_modes, gravity, compiled_quirks) {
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
/// 16 node_dof_offsets, 17 boundary_rotations (wxyz), 18 reference_rotations (wxyz), 19 M, 20 K, 21 the beam
/// recovery data (element index, node a, node b, reference rotation wxyz, then the 144 stiffness values per beam),
/// 22 the section shapes (per beam: line count, then per line its point count and its y, z pairs), 23 the solid
/// recovery elements (element index, four nodes per tetrahedron).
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
            21 => r
                .beam_recovery
                .iter()
                .flat_map(|b| {
                    let q = b.reference_rotation;
                    [
                        f64::from(b.element_index),
                        f64::from(b.node_a),
                        f64::from(b.node_b),
                        q.w,
                        q.x,
                        q.y,
                        q.z,
                    ]
                    .into_iter()
                    .chain(b.stiffness.as_flattened().iter().copied())
                })
                .collect(),
            22 => r
                .beam_recovery
                .iter()
                .flat_map(|b| {
                    std::iter::once(b.section_shape.len() as f64).chain(
                        b.section_shape.iter().flat_map(|line| {
                            std::iter::once(line.len() as f64).chain(line.iter().flatten().copied())
                        }),
                    )
                })
                .collect(),
            23 => r
                .solid_recovery
                .iter()
                .flat_map(|s| {
                    std::iter::once(f64::from(s.element_index)).chain(s.nodes.map(f64::from))
                })
                .collect(),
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
/// the node frames (position, wxyz each), the recovered beams (20 values each, as [ffrf_beam_recover]) then the solid
/// stresses (6 each), or 0 with DATA unchanged.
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
        out.extend(state.beams.iter().flat_map(beam_fields));
        out.extend(state.solids.iter().flatten());
        Some(out)
    });
    match out {
        Some(out) => input.publish_within(out, MAX_RECOVERED_VALUES),
        None => 0,
    }
}

/// Largest number of values of one recovered state: a component document of [crate::ffrf::component::MAX_COMPONENT_BYTES] holds fewer than
/// 2^18 nodes, 2^14 beams and 2^15 tetrahedra.
const MAX_RECOVERED_VALUES: usize = 3 << 20;

fn beam_fields(b: &RecoveredBeam) -> [f64; 20] {
    let mut out = [0.; 20];
    let v = |w: Vec3| [w.x, w.y, w.z];
    let q = |r: Quat| [r.w, r.x, r.y, r.z];
    for (k, part) in [
        v(b.end_a.force),
        v(b.end_a.torque),
        v(b.end_b.force),
        v(b.end_b.torque),
    ]
    .iter()
    .enumerate()
    {
        out[3 * k..3 * k + 3].copy_from_slice(part);
    }
    out[12..16].copy_from_slice(&q(b.rotation_a));
    out[16..20].copy_from_slice(&q(b.rotation_b));
    out
}

/// `ChFfrfBeamRecovery::Recover` of the beam `index` of the held result. DATA holds the frame (position, wxyz) and
/// the end vector `u` (12). Returns the 20 values of a recovered beam (end_a force, torque, end_b force, torque,
/// rotation_a, rotation_b in wxyz), or 0 with DATA unchanged.
#[no_mangle]
pub extern "C" fn ffrf_beam_recover(index: usize) -> usize {
    let input = Input::take();
    let out = RESULT.with_borrow(|r| {
        let beam = r.as_ref()?.beam_recovery.get(index)?;
        let (frame, u) = input.split_first_chunk::<7>()?;
        let u: &[f64; 12] = u.try_into().ok()?;
        match beam.recover(&pose(*frame), u) {
            Ok(b) => Some(beam_fields(&b).to_vec()),
            Err(e) => {
                ERROR.set(e.0);
                None
            }
        }
    });
    out.map_or(0, |out| input.publish_within(out, 20))
}

/// `ChFfrfRecoveredBeam::Section` and `SectionRotation` at `eta`. DATA holds the 20 values of a recovered beam;
/// returns the section force, torque and rotation (wxyz), 10 values, or 0 with DATA unchanged.
#[no_mangle]
pub extern "C" fn ffrf_beam_section(eta: f64) -> usize {
    let input = Input::take();
    let Ok(&v) = <&[f64; 20]>::try_from(&input[..]) else {
        ERROR.set("FFRF recovered beam needs 20 values".into());
        return 0;
    };
    let vec = |k: usize| Vec3::new(v[k], v[k + 1], v[k + 2]);
    let quat = |k: usize| Quat::new(v[k], v[k + 1], v[k + 2], v[k + 3]);
    let beam = RecoveredBeam {
        end_a: Wrench {
            force: vec(0),
            torque: vec(3),
        },
        end_b: Wrench {
            force: vec(6),
            torque: vec(9),
        },
        rotation_a: quat(12),
        rotation_b: quat(16),
    };
    match beam
        .section(eta)
        .and_then(|w| Ok((w, beam.section_rotation(eta)?)))
    {
        Ok((w, r)) => input.publish_within(
            vec![
                w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z, r.w, r.x, r.y,
                r.z,
            ],
            10,
        ),
        Err(e) => {
            ERROR.set(e.0);
            0
        }
    }
}

/// `ChFfrfReductionResult::WriteVTK` of the held result as text in the byte buffer of `surface_bytes`. DATA holds the
/// frame (position, wxyz) and the `nq` elastic coordinates; returns the text length, or 0 with the message for
/// [ffrf_reduction_error].
#[no_mangle]
pub extern "C" fn ffrf_reduction_vtk() -> usize {
    let input = Input::take();
    let text = RESULT.with_borrow(|r| {
        let r = r
            .as_ref()
            .ok_or_else(|| ReductionError("FFRF reduction result is missing".into()))?;
        let (frame, q) = input
            .split_first_chunk::<7>()
            .ok_or_else(|| ReductionError("FFRF recovery q is nonfinite or incomplete".into()))?;
        r.write_vtk(&pose(*frame), q)
    });
    drop(input);
    publish_text(text)
}

fn publish_text(text: Result<String, ReductionError>) -> usize {
    match text {
        Ok(text) => {
            let size = text.len();
            INPUT.set(text.into_bytes());
            size
        }
        Err(e) => rejected(e),
    }
}

/// `ChFfrfReductionResult::WriteFile` of the held result: the component document in the byte buffer of
/// `surface_bytes`. Returns its length, or 0 with the message for [ffrf_reduction_error].
#[no_mangle]
pub extern "C" fn ffrf_component_write() -> usize {
    let text = RESULT.with_borrow(|r| match r.as_ref() {
        Some(r) => r.write_file(),
        None => Err(ReductionError("FFRF reduction result is missing".into())),
    });
    publish_text(text)
}

/// `ChFfrfReductionResult::ReadFile`. The byte buffer of `input_buffer` holds the file name (at most 4096 bytes, used
/// in the messages) and the document, of the given lengths; the document is limited to [crate::ffrf::component::MAX_COMPONENT_BYTES]. Keeps
/// the result and returns its node count, or 0 with the previous result kept and the message for
/// [ffrf_reduction_error].
#[no_mangle]
pub extern "C" fn ffrf_component_read(name: usize, text: usize) -> usize {
    let result = INPUT.with_borrow(|bytes| {
        if name > 4096 || name.checked_add(text) != Some(bytes.len()) {
            return Err(ReductionError(
                "FFRF component input has invalid lengths".into(),
            ));
        }
        let (file, text) = bytes.split_at(name);
        let file = std::str::from_utf8(file)
            .map_err(|_| ReductionError("FFRF component file name is not UTF-8".into()))?;
        ReductionResult::read_file(file, text)
    });
    match result {
        Ok(result) => {
            let n = result.reference_positions.len();
            RESULT.set(Some(result));
            n
        }
        Err(e) => rejected(e),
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

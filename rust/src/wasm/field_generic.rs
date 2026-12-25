//! WebAssembly access to `crate::field::generic_model`: one call builds a
//! ChFEModelGeneric or ChFEModelIntegrating model and answers its state,
//! load and descriptor calls.
use super::field_nodes::{input, kind, publish, take_index, take_vec3};
use crate::field::deformation::MAX_HEXAHEDRON_ORDER;
use crate::field::fe_model::FieldModel;
use crate::field::generic_model::{
    ElementLaw, ElementMatrices, ElementView, GenericModel, Integrating, PointCoefficients,
    MAX_MODEL_FIELDS, MAX_POINT_STATES,
};
use crate::field::model::{MAX_ELEMENTS, MAX_NODES};
use crate::field::node_field::{FieldData, FieldKind};

/// Most values of the input: 8 MiB.
const MAX_INPUT: usize = 1 << 20;

enum Law {
    Elements(ElementMatrices),
    Points(Integrating<PointCoefficients>),
}

impl ElementLaw for Law {
    fn internal_loads(&self, e: &ElementView, fi: &mut [f64]) -> bool {
        match self {
            Self::Elements(l) => l.internal_loads(e, fi),
            Self::Points(l) => l.internal_loads(e, fi),
        }
    }

    fn krm_matrices(&self, e: &ElementView, h: &mut [f64], kf: f64, rf: f64, mf: f64) -> bool {
        match self {
            Self::Elements(l) => l.krm_matrices(e, h, kf, rf, mf),
            Self::Points(l) => l.krm_matrices(e, h, kf, rf, mf),
        }
    }
}

type Input<'a> = std::slice::Iter<'a, f64>;

fn take<'a>(it: &mut Input<'a>, n: usize) -> Option<&'a [f64]> {
    let (head, tail) = it.as_slice().split_at_checked(n)?;
    *it = tail.iter();
    Some(head)
}

fn take_kinds(it: &mut Input, limit: usize) -> Option<Vec<FieldKind>> {
    let n = take_index(it, limit)?;
    let mut one = || kind(take_index(it, 6)? as u32, take_index(it, 16)? as u32);
    (0..n).map(|_| one()).collect()
}

// fixed, State and StateDt of one datum.
fn read_state(it: &mut Input, d: &mut FieldData) -> Option<()> {
    let n = d.num_coords_pos_level();
    d.set_state(take(it, n)?).ok()?;
    d.set_state_dt(take(it, n)?).ok()
}

/// One model of `crate::field::generic_model` with all its answers. Input:
/// the field count and per field its kind (codes of [node_field_create]
/// (super::field_nodes::node_field_create)) and generic size; the count of
/// states per material point and the same pairs; 1 for ChElementDataKRM;
/// the law (1 element matrices, 2 point coefficients); the node count and
/// per node its position in m and per field the fixed flag, State and
/// StateDt; the element count and per element the node count (4 or 8), the
/// node indices, its quadrature order (0 for the default) and for law 1 the row-major K, R and M; for law 2 k, r and
/// m per field; per element, point and state the fixed flag, the mass,
/// State, StateDt, Load and an acceleration (the mass and acceleration
/// count for a displacement only); per field its offsets x and w; the
/// offsets of the model; the time, the factor c, the factors of K, R and M,
/// the time of the scatter, the lengths nx and nv; x and x2 (nx each); v,
/// w, a and dv (nv each).
///
/// Output: the count of point states, GetNumCoordsPosLevel,
/// GetNumCoordsVelLevel, the two offsets of every point state; x, v and T
/// of IntStateGather over the given vectors; IntStateGatherAcceleration
/// over a; from zero vectors IntStateIncrement (x + dv, nx),
/// IntStateGetIncrement (x2 − x), IntLoadResidual_F and IntLoadResidual_Mv
/// with w (nv each); a flag, and when it is 1 IntLoadLumpedMass_Md (nv) and
/// its error, 0 when an element has no positive mass; per element the
/// counts of matpoints_data and of nodes, the flag of its lumped mass with
/// the values and the error, then 1 for a KRM block with the variables
/// (field × nodes + node) and the matrix after LoadKRMMatrices, 0 for none;
/// per point state the variables q and f after IntToDescriptor(v, w), and
/// IntFromDescriptor (nv); at last, after IntStateScatter(x2, w),
/// IntStateScatterAcceleration(a) and ForceToRest, the time and per point
/// state State, StateDt and the acceleration of a displacement. Zero means
/// rejected.
#[no_mangle]
pub extern "C" fn field_generic_model() -> usize {
    let Some(values) = input(MAX_INPUT) else {
        return 0;
    };
    if !values.iter().all(|v| v.is_finite()) {
        return 0;
    }
    answer(values).map_or(0, publish)
}

fn answer(values: Vec<f64>) -> Option<Vec<f64>> {
    let mut it = values.iter();
    let kinds = take_kinds(&mut it, MAX_MODEL_FIELDS)?;
    let point_kinds = take_kinds(&mut it, MAX_POINT_STATES)?;
    let krm = take_index(&mut it, 1)? == 1;
    let law = take_index(&mut it, 2)?;
    let coords: usize = kinds.iter().map(|k| k.num_coords_vel_level()).sum();
    let n = take_index(&mut it, MAX_NODES)?;
    let mut nodes = Vec::new();
    for _ in 0..n {
        let position = take_vec3(&mut it)?;
        let mut data = Vec::new();
        for &k in &kinds {
            let mut d = FieldData::new(k)?;
            d.set_fixed(take_index(&mut it, 1)? == 1);
            read_state(&mut it, &mut d)?;
            data.push(d);
        }
        nodes.push((position, data));
    }
    let e = take_index(&mut it, MAX_ELEMENTS)?;
    let (mut elements, mut matrices) = (Vec::new(), Vec::new());
    for _ in 0..e {
        let count = take_index(&mut it, 8)?;
        let ids = (0..count).map(|_| take_index(&mut it, n.checked_sub(1)?));
        let ids = ids.collect::<Option<Vec<_>>>()?;
        let order = match take_index(&mut it, MAX_HEXAHEDRON_ORDER)? {
            0 => None,
            order => Some(order),
        };
        elements.push((ids, order));
        if law == 1 {
            let size = (count * coords).pow(2);
            let mut one = || take(&mut it, size).map(<[f64]>::to_vec);
            matrices.push([one()?, one()?, one()?]);
        }
    }
    let law = match law {
        1 => Law::Elements(ElementMatrices(matrices)),
        2 => {
            let all = take(&mut it, 3 * kinds.len())?;
            let all = all.as_chunks::<3>().0.to_vec();
            Law::Points(Integrating(PointCoefficients(all)))
        }
        _ => return None,
    };
    let mut m = GenericModel::new(&kinds, &point_kinds, krm, law).ok()?;
    for (i, (position, data)) in nodes.into_iter().enumerate() {
        m.add_node(position).ok()?;
        for (f, d) in data.into_iter().enumerate() {
            *m.node_data_mut(f, i)? = d;
        }
    }
    for (ids, order) in &elements {
        let id = m.add_element(ids).ok()?;
        m.set_quadrature_order(id, *order).ok()?;
    }
    m.setup_initial();
    for id in 0..e {
        for p in 0..m.data_per_element(id)?.matpoints_data.len() {
            for d in m.point_states_mut(id, p)? {
                d.set_fixed(take_index(&mut it, 1)? == 1);
                let mass = *it.next()?;
                read_state(&mut it, d)?;
                let n = d.num_coords_pos_level();
                d.set_load(take(&mut it, n)?).ok()?;
                let acceleration = take(&mut it, n)?;
                if d.kind() == FieldKind::Displacement3D {
                    d.set_node_mass(mass).ok()?;
                    d.int_state_scatter_acceleration(0, acceleration).ok()?;
                }
            }
        }
    }
    let mut offset = || take_index(&mut it, MAX_INPUT);
    let fields = kinds.iter().map(|_| Some((offset()?, offset()?)));
    let fields = fields.collect::<Option<Vec<_>>>()?;
    let (off_x, off_w) = (offset()?, offset()?);
    m.set_offsets(off_x, off_w, &fields).ok()?;
    m.setup();
    let &[time, c, kf, rf, mf, scatter_time] = take(&mut it, 6)?.as_array()?;
    let nx = take_index(&mut it, MAX_INPUT)?;
    let nv = take_index(&mut it, MAX_INPUT)?;
    let (x, x2) = (take(&mut it, nx)?, take(&mut it, nx)?);
    let (v, w) = (take(&mut it, nv)?, take(&mut it, nv)?);
    let (a, dv) = (take(&mut it, nv)?, take(&mut it, nv)?);
    if it.next().is_some() {
        return None;
    }

    m.update(time).ok()?;
    let mut out = vec![
        m.point_states().count() as f64,
        m.num_coords_pos_level() as f64,
        m.num_coords_vel_level() as f64,
    ];
    for d in m.point_states() {
        out.push(d.offset_pos_level()? as f64);
        out.push(d.offset_vel_level()? as f64);
    }
    let (mut gx, mut gv, mut ga) = (x.to_vec(), v.to_vec(), a.to_vec());
    let t = m.int_state_gather(off_x, &mut gx, off_w, &mut gv).ok()?;
    m.int_state_gather_acceleration(off_w, &mut ga).ok()?;
    out.extend(gx.into_iter().chain(gv).chain([t]).chain(ga));
    let mut one = vec![0.; nx];
    m.int_state_increment(off_x, &mut one, x, off_w, dv).ok()?;
    out.extend(&one);
    let mut one = vec![0.; nv];
    m.int_state_get_increment(off_x, x2, x, off_w, &mut one)
        .ok()?;
    out.extend(&one);
    one.fill(0.);
    m.int_load_residual_f(off_w, &mut one, c).ok()?;
    out.extend(&one);
    one.fill(0.);
    m.int_load_residual_mv(off_w, &mut one, w, c).ok()?;
    out.extend(&one);
    one.fill(0.);
    match m.int_load_lumped_mass_md(off_w, &mut one, c) {
        Ok(error) => out.extend([1.].into_iter().chain(one).chain([error])),
        Err(_) => out.push(0.),
    }
    m.load_krm_matrices(kf, rf, mf).ok()?;
    for (id, _, ids) in m.elements() {
        let data = m.data_per_element(id)?;
        out.extend([data.matpoints_data.len() as f64, ids.len() as f64]);
        match m.element_lumped_mass(id) {
            Ok((md, error)) => out.extend([1.].into_iter().chain(md).chain([error])),
            Err(_) => out.push(0.),
        }
        match data.element_data.krm() {
            Some(block) => {
                out.push(1.);
                out.extend(block.variables.iter().map(|&v| v as f64));
                out.extend(&block.matrix);
            }
            None => out.push(0.),
        }
    }
    m.int_to_descriptor(off_w, v, w).ok()?;
    for d in m.point_states() {
        let (q, f) = d.variables();
        out.extend(q.iter().chain(f));
    }
    let mut back = vec![0.; nv];
    m.int_from_descriptor(off_w, &mut back).ok()?;
    out.extend(back);
    m.int_state_scatter(off_x, x2, off_w, w, scatter_time)
        .ok()?;
    m.int_state_scatter_acceleration(off_w, a).ok()?;
    m.force_to_rest();
    out.push(m.time());
    for d in m.point_states() {
        out.extend(d.state().iter().chain(d.state_dt()));
        if let Some(a) = d.pos_dt2() {
            out.extend([a.x, a.y, a.z]);
        }
    }
    out.iter().all(|v| v.is_finite()).then_some(out)
}

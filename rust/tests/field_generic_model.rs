//! Replays field-generic-model.csv: the calls of ChFEModelImpl on models
//! derived from ChFEModelGeneric and ChFEModelIntegrating (compiled Chrono).
use chrono_rs::field::fe_model::FieldModel;
use chrono_rs::field::generic_model::*;
use chrono_rs::field::node_field::{Error, FieldKind};
use chrono_rs::math::Vec3;

// Relative to max(1, |value|); the largest error is 6.2e-15.
const TOLERANCE: f64 = 1e-14;

#[derive(Clone, Debug)]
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

    fn krm_matrices(&self, e: &ElementView, h: &mut [f64], k: f64, r: f64, m: f64) -> bool {
        match self {
            Self::Elements(l) => l.krm_matrices(e, h, k, r, m),
            Self::Points(l) => l.krm_matrices(e, h, k, r, m),
        }
    }
}

struct Row<'a>(&'a [f64]);

impl<'a> Row<'a> {
    fn take(&mut self, n: usize) -> &'a [f64] {
        let (head, tail) = self.0.split_at(n);
        self.0 = tail;
        head
    }

    fn one(&mut self) -> f64 {
        self.take(1)[0]
    }

    fn index(&mut self) -> usize {
        self.one() as usize
    }

    fn kinds(&mut self) -> Vec<FieldKind> {
        (0..self.index())
            .map(|_| {
                let (code, n) = (self.index(), self.index());
                match code {
                    1 => FieldKind::Scalar,
                    2 => FieldKind::Vector,
                    3 => FieldKind::Temperature,
                    5 => FieldKind::Displacement3D,
                    _ => FieldKind::Generic(n),
                }
            })
            .collect()
    }
}

struct Case {
    m: GenericModel<Law>,
    off: (usize, usize),
    time: f64,
    c: f64,
    factors: [f64; 3],
    x: Vec<f64>,
    x2: Vec<f64>,
    v: Vec<f64>,
    w: Vec<f64>,
    a: Vec<f64>,
    dv: Vec<f64>,
}

fn read(row: &[f64]) -> Case {
    let mut r = Row(row);
    let (kinds, point_kinds) = (r.kinds(), r.kinds());
    let (krm, law) = (r.one() == 1., r.index());
    let width: usize = kinds.iter().map(|k| k.num_coords_vel_level()).sum();
    let nodes: Vec<_> = (0..r.index())
        .map(|_| {
            let p = r.take(3);
            let data: Vec<_> = kinds
                .iter()
                .map(|k| {
                    let n = k.num_coords_vel_level();
                    (r.one() == 1., r.take(n), r.take(n))
                })
                .collect();
            (Vec3::new(p[0], p[1], p[2]), data)
        })
        .collect();
    let mut matrices = Vec::new();
    let elements: Vec<(Vec<usize>, usize)> = (0..r.index())
        .map(|_| {
            let n = r.index();
            let ids = r.take(n).iter().map(|&v| v as usize).collect();
            let order = r.index();
            if law == 1 {
                let size = (n * width).pow(2);
                matrices.push(std::array::from_fn(|_| r.take(size).to_vec()));
            }
            (ids, order)
        })
        .collect();
    let law = if law == 1 {
        Law::Elements(ElementMatrices(matrices))
    } else {
        let all = r.take(3 * kinds.len()).as_chunks::<3>().0.to_vec();
        Law::Points(Integrating(PointCoefficients(all)))
    };
    let mut m = GenericModel::new(&kinds, &point_kinds, krm, law).unwrap();
    for (i, (p, data)) in nodes.iter().enumerate() {
        assert_eq!(m.add_node(*p), Ok(i));
        for (f, (fixed, s, v)) in data.iter().enumerate() {
            let d = m.node_data_mut(f, i).unwrap();
            d.set_state(s).unwrap();
            d.set_state_dt(v).unwrap();
            d.set_fixed(*fixed);
        }
    }
    for (i, (ids, order)) in elements.iter().enumerate() {
        assert_eq!(m.add_element(ids), Ok(i));
        m.set_quadrature_order(i, Some(*order)).unwrap();
        assert_eq!(m.quadrature_order(i), Some(*order));
    }
    m.setup_initial();
    for id in 0..elements.len() {
        for p in 0..m.data_per_element(id).unwrap().matpoints_data.len() {
            for d in m.point_states_mut(id, p).unwrap() {
                let n = d.num_coords_vel_level();
                d.set_fixed(r.one() == 1.);
                let mass = r.one();
                d.set_state(r.take(n)).unwrap();
                d.set_state_dt(r.take(n)).unwrap();
                d.set_load(r.take(n)).unwrap();
                let a = r.take(n);
                if d.kind() == FieldKind::Displacement3D {
                    d.set_node_mass(mass).unwrap();
                    d.set_pos_dt2(Vec3::new(a[0], a[1], a[2])).unwrap();
                }
            }
        }
    }
    let fields: Vec<_> = kinds.iter().map(|_| (r.index(), r.index())).collect();
    let off = (r.index(), r.index());
    m.set_offsets(off.0, off.1, &fields).unwrap();
    m.setup();
    let (time, c) = (r.one(), r.one());
    let factors = [r.one(), r.one(), r.one()];
    let (nx, nv) = (r.index(), r.index());
    m.update(time).unwrap();
    let case = Case {
        m,
        off,
        time,
        c,
        factors,
        x: r.take(nx).to_vec(),
        x2: r.take(nx).to_vec(),
        v: r.take(nv).to_vec(),
        w: r.take(nv).to_vec(),
        a: r.take(nv).to_vec(),
        dv: r.take(nv).to_vec(),
    };
    assert!(r.0.is_empty());
    case
}

fn table() -> Vec<Vec<f64>> {
    include_str!("field-generic-model.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn near(got: &[f64], want: &[f64], name: &str, worst: &mut f64) {
    assert_eq!(got.len(), want.len(), "{name}");
    for (i, (g, w)) in got.iter().zip(want).enumerate() {
        let e = (g - w).abs() / w.abs().max(1.);
        assert!(e <= TOLERANCE, "{name}[{i}]: {g} instead of {w}");
        *worst = worst.max(e);
    }
}

#[test]
fn model_calls_match_compiled_models() {
    let table = table();
    let mut worst = 0.;
    let mut cases = 0;
    for row in table.iter().filter(|r| r[0] == 1.) {
        cases += 1;
        let rows = |kind: f64| -> Vec<&[f64]> {
            let of_case = table.iter().filter(|r| r[0] == kind && r[1] == row[1]);
            of_case.map(|r| &r[2..]).collect()
        };
        let mut near = |got: &[f64], want: &[f64], name: &str| near(got, want, name, &mut worst);
        let Case {
            mut m,
            off: (ox, ow),
            time,
            c,
            factors: [kf, rf, mf],
            x,
            x2,
            v,
            w,
            a,
            dv,
        } = read(&row[2..]);
        let mut got = vec![
            m.num_coords_pos_level() as f64,
            m.num_coords_vel_level() as f64,
        ];
        for d in m.point_states() {
            got.push(d.offset_pos_level().unwrap() as f64);
            got.push(d.offset_vel_level().unwrap() as f64);
        }
        near(&got, rows(2.)[0], "GetNumCoords and offsets");
        let (mut gx, mut gv, mut ga) = (x.clone(), v.clone(), a.clone());
        let t = m.int_state_gather(ox, &mut gx, ow, &mut gv).unwrap();
        gx.extend(gv);
        gx.push(t);
        near(&gx, rows(3.)[0], "IntStateGather");
        m.int_state_gather_acceleration(ow, &mut ga).unwrap();
        near(&ga, rows(4.)[0], "IntStateGatherAcceleration");
        let mut xn = vec![0.; x.len()];
        m.int_state_increment(ox, &mut xn, &x, ow, &dv).unwrap();
        near(&xn, rows(5.)[0], "IntStateIncrement");
        let zero = vec![0.; v.len()];
        let mut r = zero.clone();
        m.int_state_get_increment(ox, &x2, &x, ow, &mut r).unwrap();
        near(&r, rows(6.)[0], "IntStateGetIncrement");
        r = zero.clone();
        m.int_load_residual_f(ow, &mut r, c).unwrap();
        near(&r, rows(7.)[0], "IntLoadResidual_F");
        r = zero.clone();
        m.int_load_residual_mv(ow, &mut r, &w, c).unwrap();
        near(&r, rows(8.)[0], "IntLoadResidual_Mv");
        r = zero.clone();
        let error = m.int_load_lumped_mass_md(ow, &mut r, c).unwrap();
        r.push(error);
        near(&r, rows(9.)[0], "IntLoadLumpedMass_Md");
        m.load_krm_matrices(kf, rf, mf).unwrap();
        let (lumped, blocks) = (rows(10.), rows(11.));
        let sizes = &rows(14.)[0][6..];
        assert_eq!(m.element_slots(), lumped.len());
        for id in 0..m.element_slots() {
            let (md, error) = m.element_lumped_mass(id).unwrap();
            let got: Vec<f64> = [id as f64].into_iter().chain(md).chain([error]).collect();
            near(&got, lumped[id], "ElementIntLoadLumpedMass_Md");
            let data = m.data_per_element(id).unwrap();
            let mut got = vec![id as f64];
            match (&data.element_data, data.element_data.krm()) {
                (ElementData::Krm(_), Some(block)) => {
                    got.push(1.);
                    got.extend(block.variables.iter().map(|&v| v as f64));
                    got.extend(&block.matrix);
                }
                (ElementData::None, None) => got.push(0.),
                other => panic!("{other:?}"),
            }
            near(&got, blocks[id], "GetKRM");
            let size = [data.matpoints_data.len() as f64, data.nodes.len() as f64];
            assert_eq!(size, sizes[2 * id..2 * id + 2]);
        }
        m.int_to_descriptor(ow, &v, &w).unwrap();
        let mut got: Vec<f64> = Vec::new();
        for d in m.point_states() {
            let (q, f) = d.variables();
            got.extend(q.iter().chain(f));
        }
        let mut back = zero.clone();
        m.int_from_descriptor(ow, &mut back).unwrap();
        got.extend(back);
        near(&got, rows(12.)[0], "descriptor");
        m.int_state_scatter(ox, &x2, ow, &w, time + 1.).unwrap();
        m.int_state_scatter_acceleration(ow, &a).unwrap();
        m.force_to_rest();
        let mut got = vec![m.time()];
        for d in m.point_states() {
            got.extend(d.state().iter().chain(d.state_dt()));
            if let Some(a) = d.pos_dt2() {
                got.extend([a.x, a.y, a.z]);
            }
        }
        near(&got, rows(13.)[0], "IntStateScatter");
        // DataPerElement() and DataPerElement(3, 4); the auxiliary point data belong to the law.
        for (i, data) in [DataPerElement::default(), DataPerElement::new(3, 4)]
            .iter()
            .enumerate()
        {
            let want = &rows(14.)[0][3 * i..];
            assert_eq!(data.matpoints_data.len() as f64, want[0]);
            assert_eq!(data.nodes.len() as f64, want[2]);
            assert!(data.element_data.krm().is_none());
        }
    }
    assert_eq!(cases, 5);
    println!("largest relative error {worst:e}");
}

#[test]
fn bad_calls_leave_model_and_vectors_unchanged() {
    let table = table();
    let Case {
        mut m,
        off: (ox, ow),
        x,
        v,
        ..
    } = read(&table[0][2..]);
    let states = |m: &GenericModel<Law>| m.point_states().cloned().collect::<Vec<_>>();
    let before = states(&m);
    let (n, end) = (m.num_coords_vel_level(), v.len());
    let short = &v[..ow + n - 1];
    assert_eq!(
        m.int_state_scatter(ox, &x, ow, short, 2.),
        Err(Error::OutOfRange)
    );
    assert_eq!(
        m.int_state_scatter(ox, &x[..5], ow, &v, 2.),
        Err(Error::OutOfRange)
    );
    assert_eq!(
        m.int_state_scatter(ox, &x, ow, &v, f64::NAN),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        m.int_state_scatter_acceleration(usize::MAX, &v),
        Err(Error::OutOfRange)
    );
    assert_eq!(m.int_to_descriptor(ow, &v, short), Err(Error::OutOfRange));
    assert_eq!(m.update(f64::INFINITY), Err(Error::InvalidInput));
    assert_eq!((states(&m), m.time()), (before, 0.75));
    let mut r = v.clone();
    assert_eq!(
        m.int_load_residual_f(ow, &mut r[..end - 1], 1.),
        Err(Error::OutOfRange)
    );
    assert_eq!(
        m.int_load_residual_mv(ow, &mut r, &v[1..], 1.),
        Err(Error::WrongKind)
    );
    assert_eq!(
        m.int_load_lumped_mass_md(end, &mut r, 1.),
        Err(Error::OutOfRange)
    );
    assert_eq!(m.int_from_descriptor(end, &mut r), Err(Error::OutOfRange));
    assert_eq!(
        m.int_state_gather_acceleration(end, &mut r),
        Err(Error::OutOfRange)
    );
    assert_eq!(r, v);
    assert!(m.add_node(Vec3::new(f64::NAN, 0., 0.)).is_err());
    assert_eq!(m.add_element(&[0, 1, 2, 8]), Err(Error::UnknownNode));
    assert_eq!(m.add_element(&[0, 1, 2]), Err(Error::InvalidInput));
    assert_eq!(m.num_nodes(false), 8);
    assert!(m.remove_element(0));
    assert!(!m.remove_element(0));
    assert!(m.data_per_element(0).is_none());
    assert_eq!(m.point_states().count(), 0);

    let none = || PointCoefficients(vec![[1., 0., 0.]]);
    let kinds = [FieldKind::Generic(16); 3];
    for (fields, points) in [
        (&kinds[..0], &kinds[..0]),
        (&kinds[..], &kinds[..0]),
        (&[FieldKind::Scalar; 9][..], &kinds[..0]),
        (&kinds[..1], &[FieldKind::Scalar; 9][..]),
        (&kinds[..1], &[FieldKind::Generic(17)][..]),
    ] {
        assert!(GenericModel::new(fields, points, false, Integrating(none())).is_err());
    }
    // The limits themselves are accepted: eight fields, 32 coordinates per
    // node, eight states per point.
    let eight = [FieldKind::Scalar; 8];
    for (fields, points) in [(&eight[..], &eight[..]), (&kinds[..2], &kinds[..0])] {
        assert!(GenericModel::new(fields, points, false, Integrating(none())).is_ok());
    }
    // An element without mass has no lumped mass, and Md stays as it was.
    let mut m = GenericModel::new(&[FieldKind::Scalar], &[], true, Integrating(none())).unwrap();
    for p in [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]] {
        m.add_node(Vec3::new(p[0], p[1], p[2])).unwrap();
    }
    m.add_element(&[1, 2, 3, 0]).unwrap();
    m.setup_initial();
    m.setup();
    let mut md = vec![5.; 4];
    assert_eq!(
        m.int_load_lumped_mass_md(0, &mut md, 1.),
        Err(Error::InvalidInput)
    );
    assert_eq!(md, vec![5.; 4]);
    // An inverted element is refused by the quadrature loop, before any block changes.
    m.load_krm_matrices(1., 0., 0.).unwrap();
    let block = |m: &GenericModel<_>| {
        m.data_per_element(0)
            .unwrap()
            .element_data
            .krm()
            .unwrap()
            .matrix
            .clone()
    };
    let loaded = block(&m);
    let inverted = m.add_element(&[0, 1, 2, 3]).unwrap();
    m.setup_initial();
    m.setup();
    assert_eq!(m.load_krm_matrices(2., 0., 0.), Err(Error::InvalidInput));
    assert_eq!(
        m.int_load_residual_f(0, &mut md, 1.),
        Err(Error::InvalidInput)
    );
    assert_eq!(block(&m), vec![0.; 16]);
    assert_eq!(md, vec![5.; 4]);
    assert!(m.remove_element(inverted));
    m.load_krm_matrices(2., 0., 0.).unwrap();
    assert_eq!(block(&m)[0], 2. * loaded[0]);
}

// SetQuadratureOrder: the point states follow the order, a refused order
// changes nothing, and the limits of the points hold at their last value.
#[test]
fn quadrature_order_sizes_the_point_states() {
    let kinds = [FieldKind::Scalar];
    let law = || Integrating(PointCoefficients(vec![[1., 0., 1.]]));
    let mut m = GenericModel::new(&kinds, &kinds, false, law()).unwrap();
    for k in 0..8 {
        let (x, y, z) = ((k + 1) / 2 % 2, k / 2 % 2, k / 4);
        m.add_node(Vec3::new(x as f64, y as f64, z as f64)).unwrap();
    }
    let hexahedron = [0, 1, 2, 3, 4, 5, 6, 7];
    m.add_element(&hexahedron).unwrap();
    m.add_element(&hexahedron).unwrap();
    m.set_quadrature_order(0, Some(3)).unwrap();
    let sizes =
        |m: &GenericModel<_>| [0, 1].map(|i| m.data_per_element(i).unwrap().matpoints_data.len());
    assert_eq!(sizes(&m), [27, 8]);
    m.setup_initial();
    m.setup();
    assert_eq!((sizes(&m), m.num_coords_vel_level()), ([27, 8], 35));
    m.point_states_mut(1, 7).unwrap()[0]
        .set_state(&[4.])
        .unwrap();
    for order in [0, 11] {
        assert_eq!(
            m.set_quadrature_order(0, Some(order)),
            Err(Error::InvalidInput)
        );
    }
    assert_eq!(m.set_quadrature_order(2, None), Err(Error::InvalidInput));
    // The same order keeps the states, a new one starts without them.
    m.set_quadrature_order(1, Some(2)).unwrap();
    assert_eq!(m.point_states().last().unwrap().state(), [4.]);
    m.set_quadrature_order(1, Some(1)).unwrap();
    m.setup();
    assert_eq!((sizes(&m), m.num_coords_vel_level()), ([27, 1], 28));
    assert_eq!(m.point_states().last().unwrap().state(), [0.]);
    m.set_quadrature_order(0, None).unwrap();
    assert_eq!((sizes(&m), m.quadrature_order(0)), ([8, 1], Some(2)));
    assert!(m.remove_element(0));
    assert_eq!(m.quadrature_order(0), None);

    // 32 hexahedra of order 10 hold 32,000 of 32,768 points, one more is refused.
    for _ in 0..32 {
        let id = m.add_element(&hexahedron).unwrap();
        m.set_quadrature_order(id, Some(10)).unwrap();
    }
    let id = m.add_element(&hexahedron).unwrap();
    assert_eq!(
        m.set_quadrature_order(id, Some(10)),
        Err(Error::InvalidInput)
    );
    assert_eq!(m.quadrature_order(id), Some(2));
    m.set_quadrature_order(id, Some(9)).unwrap();
    // 32,000 + 729 + 1 points: 38 are left, four hexahedra of 8 take 32.
    for _ in 0..4 {
        m.add_element(&hexahedron).unwrap();
    }
    assert_eq!(m.add_element(&hexahedron), Err(Error::InvalidInput));
}

// Offsets at the end of the address range are refused by the calls that use
// them, not wrapped to the start of the vectors.
#[test]
fn offsets_do_not_wrap() {
    let mut m = GenericModel::new(
        &[FieldKind::Scalar],
        &[FieldKind::Scalar],
        false,
        Integrating(PointCoefficients(vec![[1., 0., 1.]])),
    )
    .unwrap();
    for p in [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.], [0., 0., 0.]] {
        m.add_node(Vec3::new(p[0], p[1], p[2])).unwrap();
    }
    m.add_element(&[0, 1, 2, 3]).unwrap();
    m.add_element(&[0, 1, 2, 3]).unwrap();
    m.setup_initial();
    let end = usize::MAX;
    m.set_offsets(end, end, &[(end - 1, end - 1)]).unwrap();
    m.setup();
    let last = m.point_states().last().unwrap();
    assert_eq!(last.offset_pos_level(), Some(end));
    assert_eq!(last.offset_vel_level(), Some(end));
    let node = m.node_field(0).unwrap().node_data(3).unwrap();
    assert_eq!(node.offset_pos_level(), Some(end));
    assert_eq!(node.offset_vel_level(), Some(end));
    let mut r = [1.; 6];
    assert_eq!(m.int_load_residual_f(4, &mut r, 1.), Err(Error::OutOfRange));
    assert_eq!(r, [1.; 6]);
}

// The largest models of the limits, and one element above each.
#[test]
fn element_limits_hold_at_their_last_value() {
    // The elements of each order in turn; one more of the last is refused.
    fn fill(fields: &[FieldKind], points: &[FieldKind], counts: &[(usize, usize)]) {
        let law = Integrating(PointCoefficients(vec![[1., 0., 1.]; fields.len()]));
        let mut m = GenericModel::new(fields, points, true, law).unwrap();
        for k in 0..8 {
            let (x, y, z) = ((k + 1) / 2 % 2, k / 2 % 2, k / 4);
            m.add_node(Vec3::new(x as f64, y as f64, z as f64)).unwrap();
        }
        let mut add = |order| {
            let id = m.add_element(&[0, 1, 2, 3, 4, 5, 6, 7])?;
            if order == 2 {
                return Ok(());
            }
            m.set_quadrature_order(id, Some(order))
        };
        for &(order, most) in counts {
            for k in 0..most {
                assert_eq!(add(order), Ok(()), "element {k} of {most}");
            }
        }
        let (order, most) = counts[counts.len() - 1];
        assert_eq!(add(order), Err(Error::InvalidInput), "above {most}");
    }
    let scalar = [FieldKind::Scalar];
    // 2,000 elements.
    fill(&scalar, &[], &[(2, 2000)]);
    // 32 elements of 1,000 points and 96 of 8 make 32,768 points.
    fill(&scalar, &[], &[(10, 32)]);
    fill(&scalar, &[], &[(10, 32), (2, 96)]);
    // Three states at each of 8 points make 32,760 of 32,768 in 1,365.
    fill(&scalar, &[FieldKind::Scalar; 3], &[(2, 1365)]);
    // 9,216 tangent values of each element in 1,048,576: 113.
    fill(&[FieldKind::Displacement3D; 4], &[], &[(2, 113)]);
}

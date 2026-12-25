//! Replays field-models.csv: the bookkeeping of ChFEModel and ChFEModelImpl
//! of src/chrono/fea/multiphysics on ChFEModelThermal, ChFEModelDeformation
//! and ChFEModelThermoDeformation, through `chrono_rs::field::fe_model`:
//! IsElementAdded and RemoveElement, the counts, the element iterator with
//! get_data_per_node, GetField, GetMaterial and GetAutomaticGravity.
//!
//! Tolerance, declared before the comparison: exact (0). Every value is a
//! copy of an input or a count.
//!
//! The class keeps its elements and nodes in unordered maps, so the rows of
//! the iterator are compared by element id and the nodes of a field by node
//! index. The class reads 0 for GetNumPerNodeCoordsPosLevel, ..VelLevel and
//! GetNumNodes until InitialDataSetup (stages 0 and 1); the port gives the
//! counts at all times, and those columns are compared from stage 2 on.
use chrono_rs::field::fe_model::FieldModel;
use chrono_rs::field::heat::{ThermalMaterial, ThermoelasticMaterial};
use chrono_rs::field::model::DeformationModel;
use chrono_rs::field::stress::{Elastic, StressMaterial};
use chrono_rs::field::thermal_model::{ThermalModel, ThermoDeformationModel};
use chrono_rs::math::Vec3;

fn rows() -> Vec<Vec<f64>> {
    include_str!("field-models.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

const A: [usize; 4] = [0, 1, 2, 3];
const B: [usize; 4] = [1, 2, 3, 4];
const C: [usize; 8] = [4, 5, 6, 7, 8, 9, 10, 11];

fn reference(k: usize) -> Vec3 {
    let at = [
        (0., 0., 0.),
        (0., 1., 0.),
        (1., 0., 0.),
        (0., 0., 1.),
        (1., 1., 1.),
        (2., 1., 1.),
        (2., 2., 1.),
        (1., 2., 1.),
        (1., 1., 2.),
        (2., 1., 2.),
        (2., 2., 2.),
        (1., 2., 2.),
    ];
    let (x, y, z) = at[k];
    Vec3::new(x, y, z)
}

fn position(k: usize) -> Vec3 {
    let f = k as f64;
    reference(k) + Vec3::new(f / 100., 0., -f / 100.)
}

fn speed(k: usize) -> Vec3 {
    let k = k as f64;
    Vec3::new(k, -k, k / 2.)
}

fn force(k: usize) -> Vec3 {
    let k = k as f64;
    Vec3::new(k, 0., -k)
}

fn stress() -> StressMaterial {
    // The default material of ChFEModelDeformation.
    StressMaterial::StVenant(Elastic::new(1e7, 0.4, 1000.).unwrap())
}

fn thermal() -> ThermalModel {
    let mut m = ThermalModel::new(ThermalMaterial::default());
    for k in 0..12 {
        m.add_node(reference(k), 20. + k as f64).unwrap();
        m.set_load(k, k as f64 / 10.).unwrap();
        m.set_fixed(k, k == 2).unwrap();
    }
    m
}

fn deformation() -> DeformationModel {
    let mut m = DeformationModel::new(stress()).unwrap();
    for k in 0..12 {
        m.add_node(reference(k)).unwrap();
        m.set_state(k, position(k), speed(k)).unwrap();
        m.set_load(k, force(k)).unwrap();
        m.set_fixed(k, k == 2).unwrap();
    }
    m
}

fn thermo() -> ThermoDeformationModel {
    let material = ThermoelasticMaterial::new(stress(), ThermalMaterial::default());
    let mut m = ThermoDeformationModel::new(&material).unwrap();
    for k in 0..12 {
        m.add_node(reference(k), 20. + k as f64).unwrap();
        m.set_state(k, position(k), speed(k)).unwrap();
        m.set_load(k, force(k)).unwrap();
        m.set_heat_load(k, k as f64 / 10.).unwrap();
        m.set_fixed(k, k == 2).unwrap();
        m.set_temperature_fixed(k, k == 2).unwrap();
    }
    m
}

fn stage(m: &impl FieldModel, row: &[f64]) {
    let added: Vec<f64> = (0..3)
        .map(|id| f64::from(u8::from(m.is_element_added(id))))
        .collect();
    assert_eq!(added, row[3..6], "IsElementAdded {row:?}");
    assert_eq!(m.num_fields() as f64, row[6]);
    if row[2] >= 2. {
        assert_eq!(m.num_per_node_coords_pos_level() as f64, row[7]);
        assert_eq!(m.num_per_node_coords_vel_level() as f64, row[8]);
        assert_eq!(
            m.num_nodes(true) as f64,
            row[9],
            "compiled GetNumNodes {row:?}"
        );
    } else {
        // The class reads 0 before InitialDataSetup.
        assert_eq!([row[7], row[8], row[9]], [0., 0., 0.]);
    }
}

fn after(m: &impl FieldModel, model: f64, rows: &[Vec<f64>], material: [f64; 5]) {
    // The iterator, by element id.
    let mut iterated: Vec<&Vec<f64>> = rows
        .iter()
        .filter(|r| r[0] == 1. && r[1] == model)
        .collect();
    iterated.sort_by(|a, b| a[2].total_cmp(&b[2]));
    let ours: Vec<_> = m.elements().collect();
    assert_eq!(ours.len(), iterated.len());
    for ((id, _, nodes), row) in ours.iter().zip(iterated) {
        let mut got = vec![*id as f64, nodes.len() as f64];
        for i in 0..nodes.len() {
            for f in 0..m.num_fields() {
                got.extend(m.element_node_data(*id, i, f).unwrap().state());
            }
        }
        assert_eq!(got, row[2..], "iterator {row:?}");
    }
    // The fields, by node index.
    for row in rows.iter().filter(|r| r[0] == 2. && r[1] == model) {
        let field = m.field(row[2] as usize).unwrap();
        assert_eq!(
            [
                field.num_nodes() as f64,
                field.num_field_coords_pos_level() as f64
            ],
            row[3..5]
        );
        let width = 2 + 3 * field.num_field_coords_pos_level();
        let mut want: Vec<&[f64]> = row[5..].chunks(width).collect();
        want.sort_by(|a, b| a[0].total_cmp(&b[0]));
        for (k, w) in want.iter().enumerate() {
            let d = field.node_data(k).unwrap();
            let mut got = vec![k as f64, f64::from(u8::from(d.is_fixed()))];
            got.extend(d.state().iter().chain(d.state_dt()).chain(d.load()));
            assert_eq!(got, *w, "field {} node {k}", row[2]);
        }
    }
    let row = rows.iter().find(|r| r[0] == 3. && r[1] == model).unwrap();
    assert_eq!(material, row[2..], "GetMaterial and GetAutomaticGravity");
}

fn run<M: FieldModel>(
    mut m: M,
    model: f64,
    rows: &[Vec<f64>],
    add: impl Fn(&mut M),
    material: impl Fn(&M) -> [f64; 3],
    gravity: impl Fn(&mut M) -> [f64; 2],
) {
    let stages: Vec<&Vec<f64>> = rows
        .iter()
        .filter(|r| r[0] == 0. && r[1] == model)
        .collect();
    stage(&m, stages[0]);
    add(&mut m);
    stage(&m, stages[1]);
    stage(&m, stages[2]);
    // A node shared by two elements counts once by default.
    assert_eq!(m.num_nodes(false), 12);
    assert!(m.remove_element(1));
    stage(&m, stages[3]);
    assert_eq!(m.num_nodes(false), 12);
    let [a, b, c] = material(&m);
    let [g0, g1] = gravity(&mut m);
    after(&m, model, rows, [a, b, c, g0, g1]);
    // Nodes 4 to 11 belong to no element once C is removed as well: the
    // model holds 12 nodes and its elements reach 4 of them.
    assert!(m.remove_element(2));
    assert_eq!((m.model_nodes(), m.num_nodes(false)), (12, 4));
}

#[test]
fn model_bookkeeping_matches_the_class() {
    let rows = rows();
    let on = |g: Option<(Vec3, usize)>| f64::from(u8::from(g.is_some()));
    let gravity = (Vec3::new(0., 0., -9.81), 2);
    run(
        thermal(),
        1.,
        &rows,
        |m| {
            m.add_tetrahedron(A).unwrap();
            m.add_tetrahedron(B).unwrap();
            m.add_hexahedron(C).unwrap();
        },
        |m| {
            [
                m.material().conductivity(0.),
                m.material().specific_heat(0.),
                m.material().density(),
            ]
        },
        |_| [0., 0.],
    );
    run(
        deformation(),
        2.,
        &rows,
        |m| {
            m.add_tetrahedron(A).unwrap();
            m.add_tetrahedron(B).unwrap();
            m.add_hexahedron(C).unwrap();
        },
        |m| {
            let e = m.material().elastic().unwrap();
            [e.young_modulus(), e.poisson_ratio(), e.density()]
        },
        |m| {
            let before = on(m.automatic_gravity());
            m.set_automatic_gravity(Some(gravity)).unwrap();
            assert_eq!(m.automatic_gravity(), Some(gravity));
            [before, on(m.automatic_gravity())]
        },
    );
    run(
        thermo(),
        3.,
        &rows,
        |m| {
            m.add_tetrahedron(A).unwrap();
            m.add_tetrahedron(B).unwrap();
            m.add_hexahedron(C).unwrap();
        },
        |m| {
            [
                m.material().expansion(),
                m.material().rest_temperature(),
                m.material().density(),
            ]
        },
        |m| {
            let before = on(m.automatic_gravity());
            m.set_automatic_gravity(Some(gravity)).unwrap();
            [before, on(m.automatic_gravity())]
        },
    );
    // ElementData of the class inserts an element it does not hold
    // (ChFEModel.h:249); the port answers None and adds nothing.
    let row = rows.iter().find(|r| r[0] == 4.).unwrap();
    assert_eq!(row[2], 1.);
    let m = thermal();
    assert!(m.element_at(0).is_none() && !m.is_element_added(0));
    assert!(deformation().point_data(0).is_none());
}

#[test]
fn removed_elements_leave_the_sums_and_keep_their_ids() {
    // A removed element no longer loads the residual, and the ids of the
    // others stay.
    let mut m = thermal();
    m.add_tetrahedron(A).unwrap();
    m.add_tetrahedron(B).unwrap();
    let both = m.residual().unwrap();
    let mut only_a = thermal();
    only_a.add_tetrahedron(A).unwrap();
    let a = only_a.residual().unwrap();
    assert_ne!(both, a);
    assert!(m.remove_element(1));
    assert_eq!(m.residual().unwrap(), a);
    assert_eq!(m.element_nodes(0), Some(&A[..]));
    assert_eq!(m.add_hexahedron(C).unwrap(), 2);
    // Removing twice, or an unknown id, is refused with the model unchanged.
    assert!(!m.remove_element(1));
    assert!(!m.remove_element(7));
    assert_eq!(
        m.elements().map(|(id, _, _)| id).collect::<Vec<_>>(),
        [0, 2]
    );
    // The same in the deformation and thermo-deformation models.
    let mut d = deformation();
    d.add_tetrahedron(A).unwrap();
    d.add_tetrahedron(B).unwrap();
    let mut d_a = deformation();
    d_a.add_tetrahedron(A).unwrap();
    assert!(d.remove_element(1));
    assert_eq!(d.residual().unwrap(), d_a.residual().unwrap());
    let mut t = thermo();
    t.add_tetrahedron(A).unwrap();
    t.add_tetrahedron(B).unwrap();
    let mut t_a = thermo();
    t_a.add_tetrahedron(A).unwrap();
    assert!(t.remove_element(1));
    assert!(!t.remove_element(1));
    assert_eq!(t.residual().unwrap(), t_a.residual().unwrap());
    assert_eq!(t.heat().residual().unwrap(), t_a.heat().residual().unwrap());
    // Unknown fields and nodes.
    assert!(t.field(2).is_none() && t.node_data(12, 0).is_none());
    assert!(t.element_node_data(1, 0, 0).is_none() && t.element_node_data(0, 4, 0).is_none());
}

//! Replays src/tests/rust/fea-shell-bst.sh: two ChElementShellBST elements,
//! one with its three neighbours and one without the second, set up, moved and
//! asked for every output block of the generator (listed there).
use chrono_rs::fea::elements::shell_bst::{BstLayer, ShapeVector, STIFFNESS_DELTA};

// The step of ChElementShellBST::ComputeKRMmatricesGlobal (ChElementShellBST.cpp:298).
const CPP_DELTA: f64 = 1e-10;
use chrono_rs::fea::elements::{generic, FeaElement, FeaNode, ShellBst, ShellElement};
use chrono_rs::math::Vec3;
use chrono_rs::shell_material::{KirchhoffElasticity, KirchhoffMaterial};
use std::rc::Rc;

const REFERENCE: [[f64; 3]; 6] = [
    [0., 0., 0.],
    [1., 0., 0.05],
    [0.3, 0.9, 0.],
    [1.2, 0.8, 0.1],
    [-0.5, 0.6, -0.1],
    [0.5, -0.7, 0.05],
];
const MOVED: [[f64; 3]; 6] = [
    [0.01, -0.02, 0.03],
    [1.05, 0.02, 0.0],
    [0.28, 0.95, 0.04],
    [1.25, 0.75, 0.3],
    [-0.45, 0.62, -0.2],
    [0.52, -0.66, 0.15],
];
// Closed forms: square roots, arc tangents and the layer integration differ
// from the compiled class by a few ulps of the largest entry of a block.
const CLOSED: f64 = 1e-12;
// The stiffness is a forward difference of step 1e-10: 16 ulps of the largest
// internal force over the step, times the factor 1.3, bound the difference
// (measured: about 2 ulps); a change of a sign, factor or branch moves entries
// by their own size.
fn stiffness_tolerance(force_scale: f64) -> f64 {
    1.3 * 16. * f64::EPSILON * force_scale / CPP_DELTA
}

fn v(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}
fn push(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

/// The nodes and the set-up element of case `c`, before the move.
fn build(c: usize) -> (Vec<FeaNode>, ShellBst, [Option<usize>; 6]) {
    let mut nodes = Vec::new();
    let mut index = [None; 6];
    for i in 0..6 {
        if c == 1 && i == 4 {
            continue;
        }
        let mut n = FeaNode::xyz(v(REFERENCE[i])).unwrap();
        n.set_offsets(3 * nodes.len() as u32, 3 * nodes.len() as u32);
        index[i] = Some(nodes.len());
        nodes.push(n);
    }
    let mut a = KirchhoffMaterial::new(
        KirchhoffElasticity::isotropic(70., 0.3).unwrap(),
        None,
        None,
    );
    a.set_density(1000.).unwrap();
    let mut b = KirchhoffMaterial::new(
        KirchhoffElasticity::orthotropic(50., 20., 0.25, 8.).unwrap(),
        None,
        None,
    );
    b.set_density(1500.).unwrap();
    let mut el = ShellBst::new();
    el.set_nodes([0, 1, 2], [index[3], index[4], index[5]])
        .unwrap();
    el.add_layer(0.04, 0., Rc::new(a)).unwrap();
    el.add_layer(0.06, 0.4, Rc::new(b)).unwrap();
    el.setup_initial(&mut nodes).unwrap();
    (nodes, el, index)
}

fn move_nodes(nodes: &mut [FeaNode], index: &[Option<usize>; 6]) {
    for i in 0..6 {
        let Some(k) = index[i] else { continue };
        nodes[k].set_value(0, v(MOVED[i])).unwrap();
        let f = i as f64;
        nodes[k]
            .set_rate(0, Vec3::new(0.1 * f, -0.2 + 0.05 * f, 0.3 - 0.1 * f))
            .unwrap();
    }
}

/// The blocks of case `c`, in the order of the generator.
fn blocks(c: usize) -> Vec<Vec<f64>> {
    let (mut nodes, mut el, index) = build(c);
    el.set_compiled_quirks(true);
    let mut out = Vec::new();
    let mut o = vec![el.area()];
    push(&mut o, el.l0());
    el.cm().into_iter().for_each(|x| push(&mut o, x));
    el.ci().into_iter().for_each(|x| push(&mut o, x));
    push(&mut o, el.ri());
    push(&mut o, el.phi0());
    o.extend(el.jux().iter().flatten());
    o.push(el.thickness());
    o.extend(el.layers_z());
    o.push(el.density());
    out.push(o);
    let b = |x: bool| f64::from(u8::from(x));
    out.push(vec![
        el.num_nodes() as f64,
        el.num_coords_pos_level() as f64,
        el.node_num_coords_pos_level(0) as f64,
        el.loadable_num_coords_pos_level() as f64,
        el.loadable_num_coords_vel_level() as f64,
        el.num_field_coords() as f64,
        el.num_sub_blocks() as f64,
        el.num_layers() as f64,
        b(el.is_triangle_shell()),
        b(el.is_triangle_integration_needed()),
        b(el.is_triangle_prism_integration_needed()),
    ]);
    move_nodes(&mut nodes, &index);
    let n = el.num_coords_pos_level();
    let mut o = el.state_block(&nodes).unwrap();
    let (mut x, mut w) = (vec![0.; n], vec![0.; n]);
    el.loadable_get_state_block_pos_level(&nodes, 0, &mut x)
        .unwrap();
    el.loadable_get_state_block_vel_level(&nodes, 0, &mut w)
        .unwrap();
    o.extend(&x);
    o.extend(&w);
    out.push(o);
    let mut o = el.compute_internal_forces(&nodes).unwrap();
    for q in [el.e(), el.k(), el.n(), el.m(), el.phi()] {
        push(&mut o, q);
    }
    out.push(o);
    out.push(
        el.compute_krm_matrices_global(&nodes, 1.3, 0.7, 0.2)
            .unwrap(),
    );
    out.push(el.compute_krm_matrices_global(&nodes, 0., 0., 0.5).unwrap());
    let mut md = vec![0.25; 3 * nodes.len()];
    let mut error = 0.125;
    el.ele_int_load_lumped_mass_md(&nodes, &mut md, &mut error, 0.5)
        .unwrap();
    md.push(error);
    out.push(md);
    let mut o = Vec::new();
    push(&mut o, el.evaluate_section_point(&nodes, 0.2, 0.3).unwrap());
    let (d, r) = el.evaluate_section_displacement(&nodes, 0.2, 0.3).unwrap();
    push(&mut o, d);
    push(&mut o, r);
    let (p, q) = el.evaluate_section_frame(&nodes, 0.2, 0.3).unwrap();
    push(&mut o, p);
    o.extend([q.w, q.x, q.y, q.z]);
    push(
        &mut o,
        el.evaluate_section_vel_norm(&nodes, 0.2, 0.3, Vec3::new(1., 2., 3.))
            .unwrap(),
    );
    push(&mut o, el.compute_normal(&nodes, 0.2, 0.3).unwrap());
    out.push(o);
    let f = [1.5, -2., 0.5];
    let mut qi = vec![-9.; n];
    let mut o = Vec::new();
    let det = el.compute_nf(0.2, 0.3, &mut qi, &f).unwrap();
    o.extend(&qi);
    o.push(det);
    let det = el.compute_nf_volume(0.2, 0.3, 0.1, &mut qi, &f).unwrap();
    o.extend(&qi);
    o.push(det);
    out.push(o);
    let dv: Vec<f64> = (0..n).map(|i| 0.01 * (i + 1) as f64).collect();
    let mut xn = vec![0.; n];
    el.loadable_state_increment(&nodes, 0, &mut xn, &x, 0, &dv)
        .unwrap();
    out.push(xn);
    for (k, node) in nodes.iter_mut().enumerate() {
        node.set_offsets(0, 7 + 5 * k as u32);
    }
    nodes[1].set_fixed(true);
    let mut o = Vec::new();
    for blk in 0..el.num_sub_blocks() {
        o.extend([
            f64::from(el.sub_block_offset(&nodes, blk).unwrap()),
            el.sub_block_size(blk) as f64,
            b(el.is_sub_block_active(&nodes, blk).unwrap()),
        ]);
    }
    out.push(o);
    let j = el.jux();
    out.push(
        [
            ShellBst::shape_functions(0.2, 0.3),
            ShellBst::shape_functions_derivative_u(0.2, 0.3),
            ShellBst::shape_functions_derivative_v(0.2, 0.3),
            ShellBst::shape_functions_derivative_x(&j, 0.2, 0.3),
            ShellBst::shape_functions_derivative_y(&j, 0.2, 0.3),
        ]
        .concat(),
    );
    // The generic hooks on vectors of 40 entries, with the offsets and the fixed node above.
    let mut r = vec![0.5; 40];
    FeaElement::ele_int_load_residual_f(&mut el, &nodes, &mut r, 0.7).unwrap();
    assert!(el.generic().forces_up_to_date);
    out.push(r);
    let mut r = vec![0.5; 40];
    let w: Vec<f64> = (0..40).map(|i| 0.1 * (i + 1) as f64).collect();
    el.ele_int_load_residual_mv(&nodes, &mut r, &w, 0.3)
        .unwrap();
    out.push(r);
    let (mut md, mut error) = (vec![0.25; 40], 0.125);
    generic::ele_int_load_lumped_mass_md(&mut el, &nodes, &mut md, &mut error, 0.5).unwrap();
    md.push(error);
    let (mut own, mut error) = (vec![0.25; 40], 0.125);
    FeaElement::ele_int_load_lumped_mass_md(&mut el, &nodes, &mut own, &mut error, 0.5).unwrap();
    md.extend(own);
    md.push(error);
    out.push(md);
    let g = Vec3::new(0.5, -9.81, 1.2);
    let mut r = vec![0.5; 40];
    el.ele_int_load_residual_f_gravity(&nodes, &mut r, g, 0.6)
        .unwrap();
    r.extend(el.compute_gravity_forces(&nodes, g).unwrap());
    out.push(r);
    out.push(el.compute_mmatrix_global(&nodes).unwrap());
    el.load_krm_matrices(&nodes, 0., 0., 0.4).unwrap();
    let mut o = el.generic().krm.clone();
    FeaElement::update(&mut el);
    assert!(!el.generic().forces_up_to_date);
    el.load_krm_matrices(&nodes, 1.1, 0.2, 0.3).unwrap();
    o.extend(&el.generic().krm);
    o.extend([
        b(el.supports_checkpoint()),
        el.num_coords_pos_level_active() as f64,
        el.node_num_coords_pos_level_active(0) as f64,
    ]);
    out.push(o);
    out
}

#[test]
fn replay_matches_the_compiled_bst_element() {
    let rows: Vec<Vec<f64>> = include_str!("fea-shell-bst.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 36);
    assert_eq!(STIFFNESS_DELTA, CPP_DELTA);
    let (mut worst, mut worst_k) = (0f64, 0f64);
    for c in 0..2 {
        let got = blocks(c);
        let force_scale = rows[18 * c + 3]
            .iter()
            .skip(2)
            .fold(0f64, |s, v| s.max(v.abs()));
        for (blk, g) in got.iter().enumerate() {
            let row = &rows[18 * c + blk];
            assert_eq!((row[0], row[1]), (c as f64, blk as f64));
            let e = &row[2..];
            assert_eq!(g.len(), e.len(), "case {c} block {blk}");
            let scale = e.iter().fold(1f64, |s, v| s.max(v.abs()));
            let stiffness = blk == 4 || blk == 17;
            let tol = if stiffness {
                stiffness_tolerance(force_scale)
            } else {
                CLOSED * scale
            };
            for (i, (a, b)) in g.iter().zip(e).enumerate() {
                let err = (a - b).abs();
                if stiffness {
                    worst_k = worst_k.max(err);
                } else {
                    worst = worst.max(err / scale);
                }
                assert!(
                    err <= tol,
                    "case {c} block {blk} entry {i}: {a} vs {b} (tolerance {tol:e})"
                );
            }
        }
    }
    eprintln!("largest relative error {worst:e}, stiffness {worst_k:e}");
}

/// The numbers of an element, to check that a refused call left it unchanged.
fn snapshot(el: &ShellBst) -> Vec<f64> {
    let mut o = vec![el.area(), el.thickness()];
    for q in [
        el.l0(),
        el.ri(),
        el.phi0(),
        el.phi(),
        el.e(),
        el.k(),
        el.n(),
        el.m(),
        el.e0(),
        el.k0(),
    ] {
        push(&mut o, q);
    }
    el.cm()
        .into_iter()
        .chain(el.ci())
        .for_each(|q| push(&mut o, q));
    o.extend(el.jux().iter().flatten());
    o.extend(el.layers_z());
    o
}

#[test]
fn velocity_norm_adds_to_its_input_only_with_compiled_quirks() {
    let (mut nodes, mut el, index) = build(0);
    move_nodes(&mut nodes, &index);
    // N = (0.2, 0.3, 0.5) on the speeds of nodes 0, 1 and 2.
    let expected = Vec3::new(
        0.2 * 0. + 0.3 * 0.1 + 0.5 * 0.2,
        0.2 * -0.2 + 0.3 * -0.15 + 0.5 * -0.1,
        0.2 * 0.3 + 0.3 * 0.2 + 0.5 * 0.1,
    );
    let plain = el
        .evaluate_section_vel_norm(&nodes, 0.2, 0.3, Vec3::new(1., 2., 3.))
        .unwrap();
    assert!((plain - expected).norm() < 1e-15);
    el.set_compiled_quirks(true);
    assert!(el.compiled_quirks());
    let quirk = el
        .evaluate_section_vel_norm(&nodes, 0.2, 0.3, Vec3::new(1., 2., 3.))
        .unwrap();
    assert!((quirk - expected - Vec3::new(1., 2., 3.)).norm() < 1e-15);
}

#[test]
fn rejected_calls_leave_the_element_unchanged() {
    let (mut nodes, mut el, index) = build(0);
    move_nodes(&mut nodes, &index);
    el.compute_internal_forces(&nodes).unwrap();
    let before = snapshot(&el);
    let n = el.num_coords_pos_level();
    // Missing or wrong nodes.
    assert!(el.compute_internal_forces(&nodes[..5]).is_none());
    let mut slopes = nodes.clone();
    slopes[2] = FeaNode::xyz_d(Vec3::ZERO, Vec3::X).unwrap();
    assert!(el.compute_internal_forces(&slopes).is_none());
    assert!(el
        .compute_krm_matrices_global(&slopes, 1., 0., 0.)
        .is_none());
    // Wrong sizes and nonfinite inputs.
    assert!(el
        .compute_internal_forces_impl(&vec![0.; n - 1], &vec![0.; n - 1])
        .is_none());
    assert!(el
        .compute_internal_forces_impl(&vec![f64::NAN; n], &vec![0.; n])
        .is_none());
    assert!(el
        .compute_krm_matrices_global(&nodes, f64::NAN, 0., 0.)
        .is_none());
    let (mut md, mut error) = (vec![0.; 5], 0.);
    assert!(el
        .ele_int_load_lumped_mass_md(&nodes, &mut md, &mut error, 1.)
        .is_none());
    assert_eq!(md, vec![0.; 5]);
    let mut qi = vec![0.; 8];
    assert!(el.compute_nf(0.2, 0.3, &mut qi, &[1., 2., 3.]).is_none());
    let mut xn = vec![7.; n];
    assert!(el
        .loadable_state_increment(&nodes, 1, &mut xn, &vec![0.; n], 0, &vec![0.; n])
        .is_none());
    assert_eq!(xn, vec![7.; n]);
    // Offsets near the top of usize are refused, not wrapped.
    assert!(el
        .loadable_state_increment(&nodes, usize::MAX, &mut xn, &vec![0.; n], 0, &vec![0.; n])
        .is_none());
    assert!(el
        .loadable_get_state_block_pos_level(&nodes, usize::MAX - 1, &mut xn)
        .is_none());
    assert_eq!(xn, vec![7.; n]);
    assert!(el
        .evaluate_section_vel_norm(&nodes, 0.2, 0.3, Vec3::new(f64::NAN, 0., 0.))
        .is_none());
    assert!(
        el.sub_block_offset(&nodes, 6).is_none() && el.is_sub_block_active(&nodes, 6).is_none()
    );
    assert!(el
        .add_layer(
            0.,
            0.,
            Rc::new(KirchhoffMaterial::new(
                KirchhoffElasticity::generic(),
                None,
                None
            ))
        )
        .is_none());
    assert!(el.set_layer_z_reference(f64::INFINITY).is_none());
    assert!(el.set_nodes([0, 1, 1], [None; 3]).is_none());
    assert!(el.set_nodes([0, 1, 2], [Some(0), None, None]).is_none());
    assert_eq!(snapshot(&el), before);
    // A degenerate main triangle: refused, element and nodes unchanged.
    let mut flat = vec![
        FeaNode::xyz(Vec3::ZERO).unwrap(),
        FeaNode::xyz(Vec3::X).unwrap(),
        FeaNode::xyz(Vec3::X * 2.).unwrap(),
    ];
    flat[0].set_x0(Vec3::Y).unwrap();
    let mut line = ShellBst::new();
    line.set_nodes([0, 1, 2], [None; 3]).unwrap();
    let fresh = snapshot(&line);
    assert!(line.setup_initial(&mut flat).is_none());
    assert_eq!(snapshot(&line), fresh);
    assert_eq!(flat[0].x0(), Vec3::Y);
    // An element without set-up refuses forces.
    assert!(line.compute_internal_forces(&flat).is_none());
    assert!(ShellBst::default().state_block(&nodes).is_none());
}

#[test]
fn queries_of_the_set_up_element() {
    let (mut nodes, mut el, _) = build(1);
    assert_eq!(el.num_nodes(), 5);
    assert_eq!(
        (el.node(3), el.node(4), el.node(5)),
        (Some(3), Some(4), None)
    );
    assert_eq!(el.node_main_triangle(2), Some(2));
    assert_eq!(el.node_main_triangle(3), None);
    assert_eq!(
        (
            el.node_neighbour(0),
            el.node_neighbour(1),
            el.node_neighbour(2)
        ),
        (Some(3), None, Some(4))
    );
    assert_eq!(el.loadable_get_variables(), vec![0, 1, 2, 3, 4]);
    assert_eq!(el.layers().len(), 2);
    let layer: &BstLayer = el.layer(1).unwrap();
    let n: ShapeVector = ShellBst::shape_functions(0.25, 0.5);
    assert_eq!(n, [0.25, 0.5, 0.25]);
    assert_eq!(
        (
            layer.thickness(),
            layer.fiber_angle(),
            layer.material().density()
        ),
        (0.06, 0.4, 1500.)
    );
    assert!(el.layer(2).is_none());
    // The reference set at the set-up, and a layer stack from a given bottom.
    assert_eq!(nodes[3].x0(), v(REFERENCE[3]));
    el.set_layer_z_reference(0.01).unwrap();
    assert_eq!(el.layers_z(), &[0.01, 0.01 + 0.04, 0.01 + 0.04 + 0.06]);
    el.set_layer_z_reference_centered();
    assert_eq!(el.layers_z()[0], -0.05);
    // SetAsNeutral takes the moved positions; then the forces vanish.
    nodes[2].set_value(0, Vec3::new(0.3, 0.95, 0.1)).unwrap();
    el.set_as_neutral(&mut nodes).unwrap();
    assert_eq!(nodes[2].x0(), Vec3::new(0.3, 0.95, 0.1));
    el.setup_initial(&mut nodes).unwrap();
    let f = el.compute_internal_forces(&nodes).unwrap();
    assert!(f.iter().all(|x| x.abs() < 1e-13), "{f:?}");
    el.update();
    assert_eq!(el.k0(), Vec3::ZERO);
    assert_eq!(el.e0(), Vec3::ZERO);
}

#[test]
fn generic_hooks_refuse_short_vectors_and_deprecated_calls() {
    let (mut nodes, mut el, index) = build(0);
    move_nodes(&mut nodes, &index);
    for (k, node) in nodes.iter_mut().enumerate() {
        node.set_offsets(0, 7 + 5 * k as u32);
    }
    let before = snapshot(&el);
    // The last node writes at 32..35: a vector of 34 entries is refused and left as it was.
    let mut r = vec![0.5; 34];
    assert!(FeaElement::ele_int_load_residual_f(&mut el, &nodes, &mut r, 1.).is_none());
    assert!(el
        .ele_int_load_residual_mv(&nodes, &mut r, &vec![0.; 40], 1.)
        .is_none());
    assert!(el
        .ele_int_load_residual_mv(&nodes, &mut vec![0.; 40], &r, 1.)
        .is_none());
    assert!(el
        .ele_int_load_residual_f_gravity(&nodes, &mut r, Vec3::new(f64::NAN, 0., 0.), 1.)
        .is_none());
    let mut error = 0.;
    assert!(
        generic::ele_int_load_lumped_mass_md(&mut el, &nodes, &mut r, &mut error, 1.).is_none()
    );
    assert!(el.load_krm_matrices(&nodes, f64::NAN, 0., 0.).is_none());
    assert_eq!(r, vec![0.5; 34]);
    assert!(!el.generic().forces_up_to_date && el.generic().krm.is_empty());
    assert_eq!(snapshot(&el), before);
    // Only both factors zero select the mass branch: K alone loads the stiffness block.
    el.load_krm_matrices(&nodes, 1.1, 0., 0.3).unwrap();
    let k = el
        .compute_krm_matrices_global(&nodes, 1.1, 0., 0.3)
        .unwrap();
    assert_eq!(el.generic().krm, k);
    let m = el.compute_mmatrix_global(&nodes).unwrap();
    assert!(k.iter().zip(&m).any(|(a, b)| (a - 0.3 * b).abs() > 1e-3));
    // The deprecated C++ methods throw; here they are refused.
    assert!(el.variables_fb_load_internal_forces(1.).is_none());
    assert!(el.variables_fb_increment_mq().is_none());
    // Checkpoints hold nothing beyond the state vectors.
    assert!(el.save_internal_state().is_empty());
    assert!(el.load_internal_state(&[]).is_some() && el.load_internal_state(&[1.]).is_none());
    el.ele_do_integration();
    el.element_update_end_step(0.5);
    el.compute_nodal_mass();
    assert_eq!(el.inject_krm_matrices(), vec![0, 1, 2, 3, 4, 5]);
    assert_eq!(FeaElement::node(&el, 3), Some(3));
    // The ChElementShell interface answers as the element does.
    let shell: &dyn ShellElement = &el;
    assert!(shell.is_triangle_shell());
    assert_eq!(
        shell.evaluate_section_point(&nodes, 0.2, 0.3),
        el.evaluate_section_point(&nodes, 0.2, 0.3)
    );
    assert_eq!(
        shell.evaluate_section_frame(&nodes, 0.2, 0.3),
        el.evaluate_section_frame(&nodes, 0.2, 0.3)
    );
    assert_eq!(
        shell.evaluate_section_displacement(&nodes, 0.2, 0.3),
        el.evaluate_section_displacement(&nodes, 0.2, 0.3)
    );
    let r = Vec3::new(1., 2., 3.);
    assert_eq!(
        shell.evaluate_section_vel_norm(&nodes, 0.2, 0.3, r),
        el.evaluate_section_vel_norm(&nodes, 0.2, 0.3, r)
    );
    assert_eq!(FeaElement::state_block(&el, &nodes), el.state_block(&nodes));
    // No gravity without density or acceleration.
    assert!(el
        .compute_gravity_forces(&nodes, Vec3::ZERO)
        .unwrap()
        .iter()
        .all(|&f| f == 0.));
    let mut g = GenericStateCheck::default();
    g.0.forces_up_to_date = true;
    assert_ne!(g.0, chrono_rs::fea::elements::GenericState::default());
}

#[derive(Default)]
struct GenericStateCheck(chrono_rs::fea::elements::GenericState);

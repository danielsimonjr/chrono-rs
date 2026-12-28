//! The core-loaders.csv replay retains the historical inactive-block numbering at 47d2a9b0d1.
//! The loaders of ChLoaderU.h, ChLoaderUV.h and ChLoaderUVW.h and the ChLoad that wraps them, as [Loader] and [Load] on
//! an [ElementLoadable] or a [BodyLoadable]. Reference: src/tests/rust/core-loaders.sh, which writes
//! rust/tests/core-loaders.csv (scene, hook, values; the hooks are listed there).
use chrono_rs::{
    beam::ancf::{CableElement, CableSection},
    element_load::Gravity,
    fea::elements::{FeaNode, ShellBst},
    hexa::{self, Jacobian, Kind},
    loads::{
        BodyLoadable, ElementLoadable, FieldForce, ForceOnSurface, Load, LoadCustom, LoadJacobians,
        LoadModel, Loadable, Loader, LoaderForce, LoaderRule, MAX_LOADER_POINTS, MAX_LOAD_COORDS,
    },
    math::Vec3,
    shell_material::{KirchhoffElasticity, KirchhoffMaterial},
};
use std::{collections::BTreeMap, rc::Rc};

const TABLE: &str = include_str!("core-loaders.csv");
/// Bounds relative to max(1, |value|), set before the comparison: closed form 1e-12; a Jacobian by differences of 1e-8
/// carries the rounding of two loads over 1e-8, so 1e-14 of the largest load over 1e-8.
const TOL: f64 = 1e-12;

type Scene = BTreeMap<usize, Vec<f64>>;

fn scenes() -> BTreeMap<usize, Scene> {
    let mut out: BTreeMap<usize, Scene> = BTreeMap::new();
    for line in TABLE.lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let hooks = out.entry(row[0] as usize).or_default();
        assert!(hooks.insert(row[1] as usize, row[2..].to_vec()).is_none());
    }
    out
}

fn v3(d: &[f64]) -> Vec3 {
    Vec3::new(d[0], d[1], d[2])
}

struct Reader<'a>(&'a [f64]);
impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> &'a [f64] {
        let (a, b) = self.0.split_at(n);
        self.0 = b;
        a
    }
}

enum Either {
    Body(BodyLoadable),
    Element(ElementLoadable),
}

fn nodes(r: &mut Reader, count: usize, slope: bool) -> (Vec<FeaNode>, Vec<Vec3>) {
    let mut reference = Vec::new();
    let nodes = (0..count)
        .map(|_| {
            let p = v3(r.take(3));
            let mut n = if slope {
                FeaNode::xyz_d(p, v3(r.take(3))).unwrap()
            } else {
                FeaNode::xyz(p).unwrap()
            };
            for k in 0..n.num_blocks() {
                n.set_rate(k, v3(r.take(3))).unwrap();
            }
            reference.push(v3(r.take(3)));
            let &[offset, active] = r.take(2) else {
                unreachable!()
            };
            n.set_offsets(offset as u32, offset as u32);
            n.set_fixed(active == 0.);
            n
        })
        .collect();
    (nodes, reference)
}

fn shell(x: &[Vec3], neighbours: [Option<usize>; 3], density: f64, thickness: f64) -> ShellBst {
    let elasticity = KirchhoffElasticity::isotropic(70., 0.3).unwrap();
    let mut material = KirchhoffMaterial::new(elasticity, None, None);
    material.set_density(density).unwrap();
    let mut shell = ShellBst::new();
    shell.set_nodes([0, 1, 2], neighbours).unwrap();
    shell.add_layer(thickness, 0., Rc::new(material)).unwrap();
    let mut rest: Vec<_> = x.iter().map(|&p| FeaNode::xyz(p).unwrap()).collect();
    shell.setup_initial(&mut rest).unwrap();
    shell
}

/// The loadable, the loader and whether the row is of the compiled code.
fn record(d: &[f64]) -> (Either, Loader, bool) {
    let quirks = d[d.len() - 1] == 1.;
    let mut r = Reader(&d[..d.len() - 1]);
    let &[kind, density, size, mask] = r.take(4) else {
        unreachable!()
    };
    let loadable = match kind as usize {
        0 => {
            let b = r.take(21);
            let of = |a: usize, b: &[f64]| -> [f64; 3] { b[a..a + 3].try_into().unwrap() };
            Either::Body(
                BodyLoadable::new(
                    b[..7].try_into().unwrap(),
                    b[7..13].try_into().unwrap(),
                    of(13, b),
                    of(16, b),
                    b[19] as usize,
                    b[20] == 1.,
                )
                .unwrap(),
            )
        }
        1 => {
            let (n, x) = nodes(&mut r, 2, true);
            let section = CableSection {
                area: size,
                density,
                ..CableSection::default()
            };
            let slopes = [n[0].value(1).unwrap(), n[1].value(1).unwrap()];
            let e = CableElement::new(&section, [x[0], slopes[0], x[1], slopes[1]]).unwrap();
            Either::Element(ElementLoadable::cable(e, n).unwrap())
        }
        2 => {
            let (n, x) = nodes(&mut r, 8, false);
            let material = hexa::Material::new(1e5, 0.3, density).unwrap();
            let e = hexa::Element::new(Kind::Hexa8, &x, material, None).unwrap();
            Either::Element(ElementLoadable::hexahedron(e, n).unwrap())
        }
        3 => Either::Element(
            ElementLoadable::hexahedron_face(Jacobian::Chrono, nodes(&mut r, 4, false).0).unwrap(),
        ),
        4 => {
            let (n, x) = nodes(&mut r, 4, false);
            let volume = (x[1] - x[0]).cross(x[2] - x[0]).dot(x[3] - x[0]).abs() / 6.;
            Either::Element(ElementLoadable::tetrahedron(volume, density, n).unwrap())
        }
        5 => Either::Element(ElementLoadable::tetrahedron_face(nodes(&mut r, 3, false).0).unwrap()),
        6 => {
            assert_eq!(mask, 5.);
            let (n, x) = nodes(&mut r, 5, false);
            let e = shell(&x, [Some(3), None, Some(4)], density, size);
            Either::Element(ElementLoadable::shell(e, n).unwrap())
        }
        k => {
            let node = nodes(&mut r, 1, k == 8).0.pop().unwrap();
            Either::Element(ElementLoadable::node(node).unwrap())
        }
    };
    let &[rule, a, b, c, law] = r.take(5) else {
        unreachable!()
    };
    let n = [a as usize, b as usize, c as usize];
    let rule = match rule as usize {
        0 => LoaderRule::DistributedU([n[0]]),
        1 => LoaderRule::AtomicU([a]),
        2 => LoaderRule::DistributedUV([n[0], n[1]]),
        3 => LoaderRule::AtomicUV([a, b]),
        4 => LoaderRule::DistributedUVW(n),
        _ => LoaderRule::AtomicUVW([a, b, c]),
    };
    let force: Box<dyn LoaderForce> = match law as usize {
        0 => {
            let mut f = FieldForce::default();
            for row in &mut f.coefficients {
                *row = r.take(6).try_into().unwrap();
            }
            let &[k, d, stiff] = r.take(3) else {
                unreachable!()
            };
            (f.stiffness, f.damping, f.stiff) = (k, d, stiff == 1.);
            Box::new(f)
        }
        1 => Box::new(ForceOnSurface::new(v3(r.take(3))).unwrap()),
        _ => Box::new(Gravity {
            acceleration: v3(r.take(3)),
            density: r.take(1)[0],
            ..Gravity::default()
        }),
    };
    assert!(r.0.is_empty());
    let mut loader = Loader::new(rule, force).unwrap();
    loader.set_compiled_quirks(quirks);
    (loadable, loader, quirks)
}

fn close(actual: &[f64], expected: &[f64], tol: f64, scale: f64, what: &str) -> f64 {
    assert_eq!(actual.len(), expected.len(), "{what}");
    let mut worst = 0f64;
    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        let error = (a - e).abs() / e.abs().max(scale);
        assert!(error <= tol, "{what} [{i}]: {a} against {e}");
        worst = worst.max(error);
    }
    worst
}

fn ramp(n: usize) -> Vec<f64> {
    (0..n).map(|i| 0.1 * i as f64 - 0.4).collect()
}

/// Replay one scene: the largest errors of the closed-form hooks and of the differences.
fn replay<L: Loadable + Clone>(
    id: usize,
    s: &Scene,
    l: L,
    loader: Loader,
    quirks: bool,
) -> [f64; 2] {
    let what = |h: usize| format!("scene {id} hook {h}");
    let near = |a: &[f64], h: usize| close(a, &s[&h], TOL, 1., &what(h));
    let mut worst = near(&loader.compute_q(&l, None, None).unwrap(), 1);
    let mut load: Load<L> = Load::from_loader(l.clone(), loader.clone()).unwrap();
    load.set_compiled_quirks(quirks);
    let (nx, nw) = (load.num_coords_pos_level(), load.num_coords_vel_level());
    let (x1, w1) = s[&2].split_at(nx);
    load.compute_q(x1, w1).unwrap();
    worst = worst.max(near(load.q(), 3));
    let b = |b: bool| f64::from(u8::from(b));
    let mut counts = vec![
        nx as f64,
        nw as f64,
        load.num_field_coords() as f64,
        l.num_sub_blocks() as f64,
        b(load.is_stiff()),
        b(load.supports_checkpoint()),
        // The generator prints the density of the volumes alone.
        if s[&4][6] == 0. { 0. } else { l.density() },
    ];
    for k in 0..l.num_sub_blocks() {
        counts.extend([
            l.sub_block_offset(k) as f64,
            l.sub_block_size(k) as f64,
            b(l.is_sub_block_active(k)),
        ]);
    }
    worst = worst.max(near(&counts, 4));
    let (x, w) = (load.state_block_x(), load.state_block_w());
    worst = worst.max(near(&[x.clone(), w.clone()].concat(), 13));
    load.create_jacobian_matrices();
    load.compute_jacobian(&x, &w).unwrap();
    // A difference carries the rounding of the largest load over the step.
    let largest = s[&1].iter().fold(1f64, |a, q| a.max(q.abs()));
    let j = load.jacobians().unwrap().clone();
    let fd = 1e-14 / 1e-8;
    let mut rough = close(&j.k, &s[&5], fd, largest, &what(5));
    rough = rough.max(close(&j.r, &s[&6], fd, largest, &what(6)));
    if quirks {
        worst = worst.max(near(load.q(), 7));
    } else {
        // The documented load ends at Q(x, w); the C++ loader at its last difference.
        worst = worst.max(near(load.q(), 1));
    }
    load.compute_q(&x, &w).unwrap();
    let mut r = vec![0.; 80];
    load.load_residual_f(&mut r, 0.7).unwrap();
    worst = worst.max(near(&r, 8));
    if s.contains_key(&9) {
        let mut mv = vec![0.; 80];
        load.load_residual_mv(&mut mv, &ramp(80), 0.3).unwrap();
        worst = worst.max(near(&mv, 9));
    }
    let mut md = vec![0.; 80];
    let error = load.load_lumped_mass(&mut md, 0.5).unwrap();
    md.push(error);
    worst = worst.max(near(&md, 10));
    let krm = load.load_krm(0.9, -0.4, 1.3).unwrap();
    rough = rough.max(close(&krm, &s[&11], 2. * fd, largest, &what(11)));
    let dw: Vec<f64> = (0..nw)
        .map(|i| 0.01 * (i + 1) as f64 * if i % 2 == 1 { -1. } else { 1. })
        .collect();
    worst = worst.max(near(&load.state_increment(&x, &dw).unwrap(), 12));
    load.update().unwrap();
    worst = worst.max(near(load.q(), if quirks { 14 } else { 1 }));
    [worst, rough]
}

// Measured: closed form 4.8e-15, differences 2.8e-8 of the largest load (the bound is 1e-6).
#[test]
fn loaders_and_their_loads_match_chrono() {
    let (mut worst, mut count) = ([0f64; 2], 0);
    for (id, s) in scenes().iter().filter(|(id, _)| **id < 100) {
        let (loadable, loader, quirks) = record(&s[&0]);
        let errors = match loadable {
            Either::Body(l) => replay(*id, s, l, loader, quirks),
            Either::Element(l) => replay(*id, s, l, loader, quirks),
        };
        worst = [worst[0].max(errors[0]), worst[1].max(errors[1])];
        count += 1;
    }
    assert_eq!(count, 47);
    println!("closed form {:e}, differences {:e}", worst[0], worst[1]);
}

/// The model of scenes 100 to 102: `Q_i = i + 1`, `M_ij = 1 + i + 0.1 j`.
#[derive(Debug, Clone)]
struct Counting;
impl<L> LoadModel<L> for Counting {
    fn clone_model(&self) -> Box<dyn LoadModel<L>> {
        Box::new(Counting)
    }
    fn is_stiff(&self) -> bool {
        true
    }
    fn compute_q(&self, _: &[L], _: &[f64], _: &[f64], q: &mut [f64]) -> Option<()> {
        for (i, q) in q.iter_mut().enumerate() {
            *q = (i + 1) as f64;
        }
        Some(())
    }
    fn compute_jacobian(
        &self,
        _: &[L],
        _: &[f64],
        _: &[f64],
        j: &mut LoadJacobians,
    ) -> Option<bool> {
        for i in 0..j.size {
            for k in 0..j.size {
                j.m[i * j.size + k] = 1. + i as f64 + 0.1 * k as f64;
            }
        }
        Some(true)
    }
}

/// The residual, `M w` and lumped mass (and error) hooks in a system of 80 coordinates.
fn mass_hooks<L: Loadable>(load: &LoadCustom<L>) -> [Vec<f64>; 3] {
    let mut f = vec![0.; 80];
    load.load_residual_f(&mut f, 0.7).unwrap();
    let mut mv = vec![0.; 80];
    load.load_residual_mv(&mut mv, &ramp(80), 0.3).unwrap();
    let mut md = vec![0.; 80];
    let error = load.load_lumped_mass(&mut md, 0.5).unwrap();
    md.push(error);
    [f, mv, md]
}

fn at_rest(offset: usize, active: bool) -> BodyLoadable {
    let x = [0., 0., 0., 1., 0., 0., 0.];
    BodyLoadable::new(x, [0.; 6], [0.; 3], [0.; 3], offset, active).unwrap()
}

// Archived C++ at 47d2a9b0d1, ChLoad.cpp:142-201, :280-339 and :477-535: the hooks number the rows of the active blocks alone, so a
// block behind an inactive one takes the rows of that one. ChLoadCustomMultiple::LoadIntLoadResidual_F (:461-475) counts
// them. By default every hook gives a block its own rows.
#[test]
fn blocks_behind_an_inactive_one_take_their_own_rows() {
    let s = scenes();
    for (id, first) in [(100, false), (102, true)] {
        let bodies = vec![at_rest(0, first), at_rest(6, true)];
        let mut load = LoadCustom::new(bodies, Box::new(Counting)).unwrap();
        load.update().unwrap();
        load.set_compiled_quirks(true);
        for (hook, a) in mass_hooks(&load).iter().enumerate() {
            close(
                a,
                &s[&id][&(8 + hook)],
                TOL,
                1.,
                &format!("scene {id} hook {}", 8 + hook),
            );
        }
        load.set_compiled_quirks(false);
        let [f, mv, md] = mass_hooks(&load);
        let w = ramp(80);
        for row in 6..12 {
            let first = if first { 0 } else { 6 };
            let sum: f64 = (first..12)
                .map(|k| (1. + row as f64 + 0.1 * k as f64) * w[k])
                .sum();
            assert!((f[row] - 0.7 * (row + 1) as f64).abs() < 1e-13);
            assert!(
                (mv[row] - 0.3 * sum).abs() < 1e-12,
                "{} {}",
                mv[row],
                0.3 * sum
            );
            assert!((md[row] - 0.5 * (1. + 1.1 * row as f64)).abs() < 1e-13);
        }
        assert_eq!(f[..6].iter().all(|&v| v == 0.), !first);
    }
    // One loadable of two blocks, the first fixed: the compiled residual shifts too.
    let hooks = |quirks: bool| {
        let (Either::Element(cable), _, _) = record(&s[&40][&0]) else {
            unreachable!()
        };
        assert!(!cable.is_sub_block_active(0) && cable.is_sub_block_active(1));
        let mut load = LoadCustom::new(vec![cable], Box::new(Counting)).unwrap();
        load.set_compiled_quirks(quirks);
        load.update().unwrap();
        mass_hooks(&load)
    };
    for (hook, a) in hooks(true).iter().enumerate() {
        close(
            a,
            &s[&101][&(8 + hook)],
            TOL,
            1.,
            &format!("scene 101 hook {}", 8 + hook),
        );
    }
    let [f, _, md] = hooks(false);
    for k in 0..6 {
        assert!((f[7 + k] - 0.7 * (7 + k) as f64).abs() < 1e-13);
        assert!((md[7 + k] - 0.5 * (7.6 + 1.1 * k as f64)).abs() < 1e-13);
    }
}

fn unit_shell() -> ElementLoadable {
    let x = [Vec3::ZERO, Vec3::X, Vec3::new(0., 1., 0.)];
    let nodes = x.iter().map(|&p| FeaNode::xyz(p).unwrap()).collect();
    ElementLoadable::shell(shell(&x, [None; 3], 1., 0.5), nodes).unwrap()
}

fn thickness_law(w: f64, ww: f64) -> Box<dyn LoaderForce> {
    let mut f = FieldForce::default();
    (f.coefficients[3][2], f.coefficients[4][2]) = (w, ww);
    Box::new(f)
}

// C++ defect, the triangle-prism branch of ChLoaderUVWdistributed::ComputeQ (ChLoaderUVW.cpp): `Vlroots[iw]` for the
// thickness coordinate. A load that is odd through the thickness must vanish, and one of w^2 integrate to 1/3 of the
// constant one.
#[test]
fn a_triangle_prism_integrates_through_its_thickness() {
    let shell = unit_shell();
    let total = |law: Box<dyn LoaderForce>, points: [usize; 3], quirks: bool| {
        let mut loader = Loader::new(LoaderRule::DistributedUVW(points), law).unwrap();
        loader.set_compiled_quirks(quirks);
        loader
            .compute_q(&shell, None, None)
            .map(|q| q.iter().sum::<f64>())
    };
    assert!(
        total(thickness_law(1., 0.), [3, 1, 2], false)
            .unwrap()
            .abs()
            < 1e-15
    );
    // The volume is 0.25; the triangle table has 14 digits.
    let square = total(thickness_law(0., 1.), [3, 1, 2], false).unwrap();
    assert!((square - 0.25 / 3.).abs() < 1e-13, "{square}");
    let compiled = total(thickness_law(1., 0.), [3, 1, 2], true).unwrap();
    assert!(
        (compiled - 0.25 * (0.33333333333333 + 0.2) / 2.).abs() < 1e-13,
        "{compiled}"
    );
    // The compiled loop reads past the one triangle point of order 1.
    assert!(total(thickness_law(1., 0.), [1, 1, 2], true).is_none());
    assert!(total(thickness_law(1., 0.), [1, 1, 2], false).is_some());
}

#[test]
fn a_hexahedron_face_has_its_area_by_default() {
    let corners = [[0., 0.], [2., 0.], [2., 3.], [0., 3.]];
    let face = |jacobian| {
        let nodes = corners.map(|[x, y]| FeaNode::xyz(Vec3::new(x, y, 1.)).unwrap());
        ElementLoadable::hexahedron_face(jacobian, nodes.to_vec()).unwrap()
    };
    let force = Box::new(ForceOnSurface::new(Vec3::new(0., 0., 5.)).unwrap());
    let loader = Loader::new(LoaderRule::DistributedUV([2, 2]), force).unwrap();
    for (jacobian, scale) in [(Jacobian::Exact, 1.), (Jacobian::Chrono, 4.)] {
        let q = loader.compute_q(&face(jacobian), None, None).unwrap();
        assert!((q.iter().sum::<f64>() - scale * 30.).abs() < 1e-12);
    }
}

#[test]
fn loader_setters_replace_or_refuse() {
    let mut force = ForceOnSurface::new(Vec3::X).unwrap();
    assert!(ForceOnSurface::new(Vec3::new(f64::NAN, 0., 0.)).is_none());
    force.set_force(Vec3::new(1., 2., 3.)).unwrap();
    assert!(force.set_force(Vec3::new(f64::INFINITY, 0., 0.)).is_none());
    assert_eq!(force.force(), Vec3::new(1., 2., 3.));
    let boxed = || Box::new(force);
    for rule in [
        LoaderRule::DistributedU([0]),
        LoaderRule::DistributedU([MAX_LOADER_POINTS + 1]),
        LoaderRule::DistributedUV([2, 0]),
        LoaderRule::DistributedUVW([2, 2, usize::MAX]),
        LoaderRule::AtomicU([f64::NAN]),
        LoaderRule::AtomicUV([0., f64::INFINITY]),
        LoaderRule::AtomicUVW([0., 0., f64::NAN]),
    ] {
        assert!(Loader::new(rule, boxed()).is_none(), "{rule:?}");
    }
    let mut loader = Loader::new(LoaderRule::AtomicUV([0., 0.]), boxed()).unwrap();
    assert!(loader
        .set_rule(LoaderRule::AtomicUV([f64::NAN, 0.]))
        .is_none());
    assert_eq!(loader.rule(), LoaderRule::AtomicUV([0., 0.]));
    loader.set_rule(LoaderRule::AtomicUV([0.25, 0.5])).unwrap();
    // The shell has no U interface, and its triangle tables end at order 5.
    let shell = unit_shell();
    assert!(loader.accepts(&shell));
    let line = Loader::new(LoaderRule::AtomicU([0.]), boxed()).unwrap();
    let high = Loader::new(LoaderRule::DistributedUV([6, 1]), boxed()).unwrap();
    assert!(!line.accepts(&shell) && !high.accepts(&shell));
    assert!(Load::from_loader(shell.clone(), line.clone()).is_none());
    let mut load = Load::from_loader(shell.clone(), loader).unwrap();
    load.update().unwrap();
    let q = load.q().to_vec();
    assert!(load.jacobians().is_none() && !load.is_stiff());
    assert!(load.set_loader(line).is_none() && load.set_loader(high).is_none());
    assert_eq!(load.q(), q);
    // Shape values 0.5, 0.25 and 0.25 or their permutation: they sum to one.
    assert!((q.iter().sum::<f64>() - 6.).abs() < 1e-14);
    load.set_loader(Loader::new(LoaderRule::DistributedUV([1, 1]), boxed()).unwrap())
        .unwrap();
    assert!(load.q().iter().all(|&v| v == 0.));
    load.update().unwrap();
    // The area is 0.5.
    assert!((load.q().iter().sum::<f64>() - 3.).abs() < 1e-14);
}

#[test]
fn refused_states_and_loadables_change_nothing() {
    let loader = |stiff| {
        let force = FieldForce {
            stiffness: 2.,
            stiff,
            ..FieldForce::default()
        };
        Loader::new(LoaderRule::DistributedUV([1, 1]), Box::new(force)).unwrap()
    };
    let shell = unit_shell();
    let l = loader(true);
    assert!(l.compute_q(&shell, Some(&[0.; 8]), None).is_none());
    assert!(l.compute_q(&shell, None, Some(&[0.; 10])).is_none());
    assert!(l.compute_q(&shell, Some(&[f64::NAN; 9]), None).is_none());
    let mut load = Load::from_loader(shell.clone(), loader(true)).unwrap();
    load.update().unwrap();
    let before = (load.q().to_vec(), load.jacobians().cloned());
    assert!(load.compute_q(&[0.; 8], &[0.; 9]).is_none());
    assert!(load
        .compute_jacobian(&[f64::INFINITY; 9], &[0.; 9])
        .is_none());
    assert!(load.compute_q(&[f64::MAX; 9], &[0.; 9]).is_none());
    assert!(load.state_increment(&[0.; 9], &[0.; 8]).is_none());
    assert!(load.set_loadables(vec![]).is_none());
    let two = FeaNode::xyz(Vec3::ZERO).unwrap();
    assert!(load
        .set_loadables(vec![ElementLoadable::node(two.clone()).unwrap()])
        .is_none());
    // A residual shorter than the offsets of the nodes.
    let mut short = vec![0.; 2];
    assert!(load.load_residual_f(&mut short, 1.).is_none() && short == [0.; 2]);
    assert_eq!((load.q().to_vec(), load.jacobians().cloned()), before);
    // Loadables of the wrong nodes.
    let pair = || vec![two.clone(), two.clone()];
    assert!(ElementLoadable::tetrahedron(0., 1., [pair(), pair()].concat()).is_none());
    assert!(ElementLoadable::tetrahedron(1., -1., [pair(), pair()].concat()).is_none());
    assert!(ElementLoadable::tetrahedron(1., 1., pair()).is_none());
    assert!(ElementLoadable::tetrahedron_face(pair()).is_none());
    assert!(ElementLoadable::hexahedron_face(Jacobian::Exact, pair()).is_none());
    assert!(ElementLoadable::node(FeaNode::xyz_p(Vec3::ZERO).unwrap()).is_none());
    // The load can move its nodes and keep its sizes.
    let mut moved = shell.clone();
    moved.nodes_mut()[0]
        .set_value(0, Vec3::new(0., 0., 1.))
        .unwrap();
    load.set_loadables(vec![moved]).unwrap();
    let node = &load.loadables()[0].nodes()[0];
    assert_eq!(node.value(0), Some(Vec3::new(0., 0., 1.)));
    assert!(load.model().is_stiff());
    load.update().unwrap();
    assert!(load.q() != before.0);
}

/// A loadable of `0` coordinates in one block.
#[derive(Debug, Clone)]
struct Wide(usize);
impl Loadable for Wide {
    fn loadable_num_coords_pos_level(&self) -> usize {
        self.0
    }
    fn loadable_num_coords_vel_level(&self) -> usize {
        self.0
    }
    fn loadable_state_block_x(&self) -> Vec<f64> {
        vec![0.; self.0]
    }
    fn loadable_state_block_w(&self) -> Vec<f64> {
        vec![0.; self.0]
    }
    fn loadable_state_increment(&self, x: &[f64], dw: &[f64]) -> Option<Vec<f64>> {
        Some(x.iter().zip(dw).map(|(x, d)| x + d).collect())
    }
    fn num_field_coords(&self) -> usize {
        1
    }
    fn num_sub_blocks(&self) -> usize {
        1
    }
    fn sub_block_offset(&self, _: usize) -> usize {
        0
    }
    fn sub_block_size(&self, _: usize) -> usize {
        self.0
    }
    fn is_sub_block_active(&self, _: usize) -> bool {
        true
    }
}

#[test]
fn a_load_is_bounded_and_an_interface_can_be_missing() {
    let load = |n| LoadCustom::new(vec![Wide(n)], Box::new(Counting));
    assert!(load(MAX_LOAD_COORDS).is_some() && load(MAX_LOAD_COORDS + 1).is_none());
    // A loadable without ComputeNF takes no loader, and has the defaults of the C++ base classes.
    let w = Wide(3);
    assert!(w.compute_nf_u(0., &[1.]).is_none() && w.compute_nf_uv(0., 0., &[1.]).is_none());
    assert!(w.compute_nf_uvw(Vec3::ZERO, &[1.], None).is_none() && w.density() == 0.);
    assert!(!w.is_triangle_prism_integration_needed() && !w.is_tetrahedron_integration_needed());
    let model = load(3).unwrap();
    assert!(!model.supports_checkpoint());
}

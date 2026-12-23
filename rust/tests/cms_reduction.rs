//! One reduction for the three entry points of component mode synthesis: the Craig–Bampton
//! component of scalar coordinates (`cms::Component`), the modal superposition of given modes
//! (`cms::Component::from_modes`) and the reduced assembly of `ChCmsAssembly` (`cms::CmsAssembly`).
//!
//! A chain of four items with six coordinates each, one boundary item, identity rotations and the
//! floating frame at the origin, is reduced by `Component` and by `CmsAssembly`. Both use the
//! same interior modes, so the reductions differ only by the scale of each modal coordinate:
//! `CmsAssembly` takes the mode-acceleration shapes `-K_II⁻¹ M_II v` scaled to the mean boundary
//! mass, `Component` the mass-normalized shapes. The tolerance, relative to the largest entry, is
//! 1e-10: the solves with `K_II` (condition number below 1e3 here) round off at about 1e-13.
use chrono_rs::cms::{CmsAssembly, CmsDamping, CmsError, CmsSettings, Component, FullModel, Modes};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::modal;

const ITEMS: usize = 4;
const N: usize = 6 * ITEMS;
const TOL: f64 = 1e-10;

// Stiffness and mass of a free chain: the path Laplacian (springs between neighbours) and a
// consistent chain mass, each times a symmetric positive definite 6 x 6 block that couples the
// translations and rotations.
fn model() -> (Vec<f64>, Vec<f64>) {
    let block = |d: [f64; 6], c: f64| {
        let mut b = [[0.; 6]; 6];
        for i in 0..6 {
            b[i][i] = d[i];
            if i + 1 < 6 {
                b[i][i + 1] = c * d[i].min(d[i + 1]);
                b[i + 1][i] = b[i][i + 1];
            }
        }
        b
    };
    let kb = block([3e3, 2e3, 4e3, 50., 80., 60.], 0.2);
    let mb = block([2., 2., 2., 0.1, 0.12, 0.08], 0.1);
    let mut k = vec![0.; N * N];
    let mut m = vec![0.; N * N];
    for e in 0..ITEMS - 1 {
        let s = 1. + 0.3 * e as f64;
        for (a, b, sk, sm) in [
            (e, e, s, 2. * s),
            (e + 1, e + 1, s, 2. * s),
            (e, e + 1, -s, s),
            (e + 1, e, -s, s),
        ] {
            for i in 0..6 {
                for j in 0..6 {
                    k[(6 * a + i) * N + 6 * b + j] += sk * kb[i][j];
                    m[(6 * a + i) * N + 6 * b + j] += sm * mb[i][j] / 6.;
                }
            }
        }
    }
    (k, m)
}

fn block(a: &[f64], rows: std::ops::Range<usize>, cols: std::ops::Range<usize>) -> Vec<f64> {
    rows.flat_map(|i| cols.clone().map(move |j| a[i * N + j]))
        .collect()
}

fn error(a: &[f64], b: &[f64]) -> f64 {
    assert_eq!(a.len(), b.len());
    let scale = b.iter().fold(0_f64, |s, x| s.max(x.abs()));
    a.iter()
        .zip(b)
        .fold(0_f64, |s, (x, y)| s.max((x - y).abs()))
        / scale
}

fn full_model(k: &[f64], m: &[f64]) -> FullModel {
    FullModel {
        boundary_items: 1,
        internal_items: ITEMS - 1,
        boundary_constraints: 0,
        internal_constraints: 0,
        mass: m.to_vec(),
        stiffness: k.to_vec(),
        jacobian: Vec::new(),
        positions: (0..ITEMS)
            .flat_map(|_| [0., 0., 0., 1., 0., 0., 0.])
            .collect(),
        frame_position: Vec3::ZERO,
        frame_rotation: Quat::new(1., 0., 0., 0.),
    }
}

#[test]
fn component_and_cms_assembly_share_one_craig_bampton_reduction() {
    let (k, m) = model();
    let retain = 5;
    let component = Component::new(&k, &m, &[0, 1, 2, 3, 4, 5], retain).unwrap();
    // The interior modes of Component, given to CmsAssembly as Chrono's modal solver gives them.
    let interior = 6..N;
    let modes = modal::modes(
        &block(&k, interior.clone(), interior.clone()),
        &block(&m, interior.clone(), interior),
        retain,
    )
    .unwrap();
    let cms = CmsAssembly::reduce_with_modes(
        &full_model(&k, &m),
        CmsSettings::default(),
        &CmsDamping::None,
        Modes {
            eigenvalues: modes
                .iter()
                .map(|mode| -(std::f64::consts::TAU * mode.frequency).powi(2))
                .collect(),
            vectors: modes.iter().map(|mode| mode.shape.clone()).collect(),
        },
    )
    .unwrap();

    // Frequencies of the interior modes.
    assert!(error(cms.frequencies(), component.frequencies()) < TOL);
    let mut changed = cms.frequencies().to_vec();
    changed[2] *= 1. + 1e-8;
    assert!(error(&changed, component.frequencies()) > TOL);

    // The same columns, up to a scale for each modal coordinate.
    let n = 6 + retain;
    let psi = cms.reduction_matrix();
    assert_eq!((psi.rows(), psi.cols()), (N, n));
    let mut scale = vec![1.; n];
    for (j, s) in scale.iter_mut().enumerate() {
        let mut unit = vec![0.; n];
        unit[j] = 1.;
        let column = component.expand(&unit).unwrap();
        let cms_column = psi.col(j);
        let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
        *s = dot(&cms_column, &column) / dot(&column, &column);
        let scaled: Vec<f64> = column.iter().map(|x| x * *s).collect();
        assert!(error(&cms_column, &scaled) < TOL, "column {j}");
    }
    assert!(scale[..6].iter().all(|s| (s - 1.).abs() < TOL));
    assert!(scale[6..].iter().all(|s| s.abs() > 1e-3));

    // Reduced matrices: D⁻¹ (CmsAssembly) D⁻¹ = Component with D = diag(scale).
    let (kc, mc) = component.matrices();
    let (m_red, k_red, _) = cms.reduced_matrices();
    let unscale = |a: &chrono_rs::cms::Mat| -> Vec<f64> {
        (0..n)
            .flat_map(|i| (0..n).map(move |j| (i, j)))
            .map(|(i, j)| a.get(i, j) / (scale[i] * scale[j]))
            .collect()
    };
    assert!(error(&unscale(k_red), &kc) < TOL);
    assert!(error(&unscale(m_red), &mc) < TOL);
    // The Guyan blocks need no scale.
    let guyan = |a: &[f64]| block_n(a, n, 6);
    assert!(error(&guyan(m_red.data()), &guyan(&mc)) < TOL);
    // A free chain held at one item has no condensed stiffness: zero at the scale of K.
    let scale = kc.iter().fold(0_f64, |s, x| s.max(x.abs()));
    for x in guyan(k_red.data()).iter().chain(&guyan(&kc)) {
        assert!(x.abs() < TOL * scale, "{x}");
    }
}

fn block_n(a: &[f64], n: usize, size: usize) -> Vec<f64> {
    (0..size)
        .flat_map(|i| (0..size).map(move |j| a[i * n + j]))
        .collect()
}

#[test]
fn modal_superposition_is_the_basis_of_the_whole_model_without_boundary() {
    // CmsAssembly needs a boundary item for its floating frame, so the modal superposition of all
    // items is the dynamic-only basis of Component.
    let (k, m) = model();
    let mut model = full_model(&k, &m);
    model.boundary_items = 0;
    model.internal_items = ITEMS;
    assert_eq!(
        CmsAssembly::reduce_with_modes(
            &model,
            CmsSettings::default(),
            &CmsDamping::None,
            Modes {
                eigenvalues: vec![-1.],
                vectors: vec![vec![0.; N]]
            }
        )
        .err(),
        Some(CmsError::InvalidInput)
    );
    let modes = modal::modes(&k, &m, 8).unwrap();
    let basis = Component::from_modes(&modes, &m).unwrap();
    let (kr, mr) = basis.matrices();
    for i in 0..8 {
        for j in 0..8 {
            let lambda = (std::f64::consts::TAU * modes[i].frequency).powi(2);
            assert_eq!(kr[i * 8 + j], if i == j { lambda } else { 0. });
            assert_eq!(mr[i * 8 + j], if i == j { 1. } else { 0. });
        }
    }
    let freq: Vec<f64> = modes.iter().map(|m| m.frequency).collect();
    assert_eq!(basis.frequencies(), &freq[..]);
    // q = Φᵀ M x, x = Φ q and f = Φᵀ F, for each retained mode.
    let x: Vec<f64> = (0..N).map(|i| (i as f64 * 0.7).sin()).collect();
    let q = basis.project_state(&x).unwrap();
    let f = basis.project_load(&x).unwrap();
    let mx: Vec<f64> = (0..N)
        .map(|i| (0..N).map(|j| m[i * N + j] * x[j]).sum())
        .collect();
    for (j, mode) in modes.iter().enumerate() {
        let expected: f64 = mode.shape.iter().zip(&mx).map(|(a, b)| a * b).sum();
        assert!((q[j] - expected).abs() < 1e-12 * expected.abs().max(1.));
        let load: f64 = mode.shape.iter().zip(&x).map(|(a, b)| a * b).sum();
        assert!((f[j] - load).abs() < 1e-12 * load.abs().max(1.));
    }
    let expanded = basis.expand(&q).unwrap();
    let again = basis.project_state(&expanded).unwrap();
    assert!(error(&again, &q) < 1e-12);
    // Rejections: no mode, a mode of another size, a mass that is not positive definite, modes
    // that are not mass-orthonormal.
    assert!(Component::from_modes(&[], &m).is_err());
    assert!(Component::from_modes(&modes[..1], &m[..36]).is_err());
    let mut wrong = modes[..2].to_vec();
    wrong[1].shape = wrong[0].shape.clone();
    assert!(Component::from_modes(&wrong, &m).is_err());
    let negative: Vec<f64> = m.iter().map(|x| -x).collect();
    assert!(Component::from_modes(&modes[..1], &negative).is_err());
}

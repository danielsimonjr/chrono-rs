use super::*;

const GENERAL: Matrix3 = [[1.1, 0.2, -0.05], [-0.1, 0.95, 0.15], [0.03, -0.12, 1.05]];
const L: Matrix3 = [[0.3, -1.2, 0.5], [0.7, -0.4, 0.9], [-0.6, 0.2, 0.1]];

fn rotation() -> Matrix3 {
    let q =
        crate::math::Quat::from_axis_angle(crate::math::Vec3::new(1., 2., 3.).normalized(), 0.7);
    let axes = [
        crate::math::Vec3::X,
        crate::math::Vec3::Y,
        crate::math::Vec3::Z,
    ]
    .map(|a| q.rotate(a));
    std::array::from_fn(|i| std::array::from_fn(|j| [axes[j].x, axes[j].y, axes[j].z][i]))
}

fn materials() -> Vec<StressMaterial> {
    vec![
        StressMaterial::StVenant(Elastic::new(2e5, 0.3, 7800.).unwrap()),
        StressMaterial::NeoHookean(Elastic::new(1e6, 0.45, 1200.).unwrap()),
        StressMaterial::Ogden(Ogden::equivalent_neo_hookean(1e6, 0.3).unwrap()),
        StressMaterial::Ogden(Ogden::new(&[(6.3e5, 1.3), (1.2e3, 5.), (-1e4, -2.)], 2e7).unwrap()),
    ]
}

fn max_abs(m: &Modulus) -> f64 {
    m.iter().flatten().fold(0., |a, b| a.max(b.abs()))
}

#[test]
fn rotation_alone_gives_no_stress_or_energy() {
    for m in materials() {
        let s = m.stress(&rotation(), None).unwrap();
        // Roundoff in J - 1 is scaled by the bulk modulus, up to 2e7 Pa.
        assert!(s.iter().all(|v| v.abs() < 1e-8), "{m:?} {s:?}");
        assert!(m.energy(&rotation()).unwrap().abs() < 1e-8);
    }
}

#[test]
fn stress_is_the_strain_derivative_of_the_energy() {
    // Central differences of W(E) with engineering shear: S_i = dW/dE_i.
    let f = mul(&rotation(), &GENERAL);
    for m in materials() {
        let s = m.stress(&f, None).unwrap();
        let c = mul(&transpose(&f), &f);
        for (i, &si) in s.iter().enumerate() {
            let h = 1e-6;
            let energy_at = |delta: f64| {
                let mut e = c;
                let (a, b) = [(0, 0), (1, 1), (2, 2), (1, 2), (0, 2), (0, 1)][i];
                // dE_eng = delta changes C_ab and C_ba by delta (shear) or 2 delta (normal).
                let dc = if a == b { 2. * delta } else { delta };
                e[a][b] += dc;
                if a != b {
                    e[b][a] += dc;
                }
                // F' = sqrt(C') via a symmetric factor keeps C' = F'ᵀF'.
                let (values, axes) = symmetric_eigen(e).unwrap();
                let r = values.map(f64::sqrt);
                let u: Matrix3 = std::array::from_fn(|p| {
                    std::array::from_fn(|q| (0..3).map(|k| axes[p][k] * r[k] * axes[q][k]).sum())
                });
                m.energy(&u).unwrap()
            };
            let ds = (energy_at(h) - energy_at(-h)) / (2. * h);
            assert!(
                (ds - si).abs() <= 1e-6 * s.iter().fold(1., |a: f64, b| a.max(b.abs())),
                "{m:?} {i} {ds} {si}"
            );
        }
    }
}

#[test]
fn analytic_tangents_match_difference_tangent() {
    let f = [[0.8, -0.3, 0.1], [0.25, 1.1, -0.2], [-0.15, 0.05, 0.7]];
    let c = mul(&transpose(&f), &f);
    for m in materials().into_iter().take(2) {
        let exact = m.elastic_tangent(&c).unwrap();
        let approx = m.difference_tangent(&c).unwrap();
        let scale = max_abs(&exact);
        for i in 0..6 {
            for j in 0..6 {
                assert!(
                    (exact[i][j] - approx[i][j]).abs() < 1e-4 * scale,
                    "{m:?} {i} {j}"
                );
            }
        }
    }
}

#[test]
fn small_strain_limits_agree_with_linear_elasticity() {
    let neo = StressMaterial::NeoHookean(Elastic::new(1e6, 0.3, 1000.).unwrap());
    let ogden = StressMaterial::Ogden(Ogden::equivalent_neo_hookean(1e6, 0.3).unwrap());
    let stv = StressMaterial::StVenant(Elastic::new(1e6, 0.3, 1000.).unwrap());
    let reference = stv.elastic_tangent(&IDENTITY).unwrap();
    for m in [neo, ogden] {
        let c = m.elastic_tangent(&IDENTITY).unwrap();
        for i in 0..6 {
            for j in 0..6 {
                assert!(
                    (c[i][j] - reference[i][j]).abs() < 1e-3 * reference[0][0],
                    "{m:?} {i} {j}"
                );
            }
        }
    }
}

#[test]
fn viscous_laws_agree_at_the_reference_configuration() {
    let v = Viscous::new(150., 40.).unwrap();
    let (linear, newton) = (
        StressMaterial::ViscoLinear(v),
        StressMaterial::ViscoNewton(v),
    );
    let a = linear.stress(&IDENTITY, Some(&L)).unwrap();
    let b = newton.stress(&IDENTITY, Some(&L)).unwrap();
    for i in 0..6 {
        assert!((a[i] - b[i]).abs() < 1e-12);
    }
    let (_, da) = linear.tangent(&IDENTITY, Some(&L)).unwrap();
    let (_, db) = newton.tangent(&IDENTITY, Some(&L)).unwrap();
    assert_eq!(da, db);
    // Newtonian stress is linear in l: the tangent maps Ė to S.
    let (_, d) = newton.tangent(&GENERAL, Some(&L)).unwrap();
    let f_dot = mul(&L, &GENERAL);
    let e_dot = scale(
        &map2(
            &mul(&transpose(&GENERAL), &f_dot),
            &mul(&transpose(&f_dot), &GENERAL),
            |x, y| x + y,
        ),
        0.5,
    );
    let rate = [
        e_dot[0][0],
        e_dot[1][1],
        e_dot[2][2],
        2. * e_dot[1][2],
        2. * e_dot[0][2],
        2. * e_dot[0][1],
    ];
    let s = newton.stress(&GENERAL, Some(&L)).unwrap();
    for i in 0..6 {
        let predicted: f64 = (0..6).map(|j| d[i][j] * rate[j]).sum();
        assert!(
            (predicted - s[i]).abs() < 1e-10 * 300.,
            "{i} {predicted} {}",
            s[i]
        );
    }
}

#[test]
fn parallel_sums_parts() {
    let a = StressMaterial::StVenant(Elastic::new(2e5, 0.3, 1000.).unwrap());
    let b = StressMaterial::ViscoLinear(Viscous::new(150., 40.).unwrap());
    let p = StressMaterial::parallel(a.clone(), b.clone()).unwrap();
    assert!(p.needs_velocity_gradient());
    assert_eq!(
        p.stress(&GENERAL, None),
        Err(Error::MissingVelocityGradient)
    );
    let s = p.stress(&GENERAL, Some(&L)).unwrap();
    let (sa, sb) = (
        a.stress(&GENERAL, None).unwrap(),
        b.stress(&GENERAL, Some(&L)).unwrap(),
    );
    for i in 0..6 {
        assert_eq!(s[i], sa[i] + sb[i]);
    }
    assert_eq!(p.energy(&GENERAL), Err(Error::NotHyperelastic));
    let mut deep = a.clone();
    for _ in 0..MAX_PARALLEL_DEPTH {
        deep = StressMaterial::parallel(deep, a.clone()).unwrap();
    }
    assert_eq!(
        StressMaterial::parallel(deep, a).unwrap_err(),
        Error::InvalidParameter
    );
}

#[test]
fn p_wave_modulus_and_compiled_quirks() {
    let e = Elastic::new(1e6, 0.25, 900.).unwrap();
    assert!((e.p_wave_modulus(false) - 1e6 * 0.75 / (1.25 * 0.5)).abs() < 1e-6);
    assert!((e.p_wave_modulus(true) - 1e6 * 0.75 * 0.5 / 1.25).abs() < 1e-6);
    // M = λ + 2G holds only for the documented formula.
    assert!((e.p_wave_modulus(false) - e.lame_first() - 2. * e.shear_modulus()).abs() < 1e-6);
    assert_eq!(e.density(), 900.);
    assert_eq!(
        Elastic::with_quirks(1e6, 0.25, 900., true)
            .unwrap()
            .density(),
        1000.
    );
}

#[test]
fn invalid_input_is_rejected_without_change() {
    let mut e = Elastic::new(1e6, 0.3, 1000.).unwrap();
    let before = e;
    for bad in [0.5, -1., f64::NAN] {
        assert_eq!(e.set_poisson_ratio(bad), Err(Error::InvalidParameter));
    }
    assert_eq!(e.set_young_modulus(0.), Err(Error::InvalidParameter));
    assert_eq!(e.set_shear_modulus(1e6 / 3.), Err(Error::InvalidParameter));
    assert_eq!(e.set_density(-1.), Err(Error::InvalidParameter));
    assert_eq!(
        e.set_rayleigh(f64::INFINITY, 0.),
        Err(Error::InvalidParameter)
    );
    assert_eq!(e, before);
    e.set_shear_modulus(4e5).unwrap();
    assert!((e.poisson_ratio() - 0.25).abs() < 1e-15);
    assert!(Elastic::new(1e6, 0.3, 0.).is_err());
    assert!(Ogden::new(&[(1., -1.)], 1.).is_err());
    assert!(Ogden::new(&[(1., 1.)], 0.).is_err());
    assert!(Ogden::new(&vec![(1., 1.); MAX_OGDEN_TERMS + 1], 1.).is_err());
    assert!(Ogden::new(&vec![(1., 1.); MAX_OGDEN_TERMS], 1.).is_ok());
    assert!(Viscous::new(f64::NAN, 1.).is_err());
    let m = StressMaterial::NeoHookean(e);
    let inverted = [[-1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    assert_eq!(m.stress(&inverted, None), Err(Error::InvalidDeformation));
    assert_eq!(
        m.tangent(&[[f64::NAN; 3]; 3], None),
        Err(Error::InvalidDeformation)
    );
    let v = StressMaterial::ViscoNewton(Viscous::new(1., 1.).unwrap());
    assert_eq!(
        v.stress(&IDENTITY, Some(&[[f64::NAN; 3]; 3])),
        Err(Error::InvalidDeformation)
    );
    assert_eq!(v.difference_tangent(&IDENTITY), Err(Error::NotHyperelastic));
    let mut o = Ogden::new(&[(1., 1.)], 1.).unwrap();
    assert!(o.set_density(0.).is_err());
    assert_eq!(o.density(), DEFAULT_DENSITY);
    assert_eq!(
        StressMaterial::Ogden(o).elastic_stress(&[[1., 0., 0.], [0., -1., 0.], [0., 0., -1.]]),
        Err(Error::InvalidDeformation)
    );
}

#[test]
fn inverse_and_determinant() {
    let inv = inverse(&GENERAL).unwrap();
    let p = mul(&GENERAL, &inv);
    for i in 0..3 {
        for j in 0..3 {
            assert!((p[i][j] - IDENTITY[i][j]).abs() < 1e-15);
        }
    }
    assert!(inverse(&[[1., 2., 3.], [2., 4., 6.], [0., 0., 1.]]).is_none());
    assert_eq!(determinant(&IDENTITY), 1.);
    assert_eq!(from_voigt(&to_voigt(&IDENTITY)), IDENTITY);
}

#[test]
fn plastic_shear_order_and_history() {
    use crate::plasticity::VonMises;
    let elastic = Elastic::new(1e7, 0.3, 800.).unwrap();
    let m = StressMaterial::Plastic(VonMisesPlastic::new(elastic, 1e-3).unwrap());
    assert_eq!(m.point_width(), 6);
    assert!(VonMisesPlastic::new(elastic, 0.).is_err());
    assert!(VonMisesPlastic::new(elastic, f64::NAN).is_err());
    // Simple shear in xy: E holds γ / 2 in xy and γ² / 2 in yy.
    let gamma = 0.002;
    let f = [[1., gamma, 0.], [0., 1., 0.], [0., 0., 1.]];
    let mut trial = [0.; 6];
    let s = m.stress_at(&f, None, &[0.; 6], &mut trial).unwrap();
    // The plastic flow is the engineering xy entry (index 3 of `plasticity`)
    // and the stress the xy entry of the field Voigt order (index 5).
    assert!(trial[3] > 0. && trial[4] == 0. && trial[5] == 0.);
    assert!(trial[..3].iter().all(|v| v.abs() < 0.1 * trial[3]));
    assert!(s[5] > 0. && s[3].abs() < 1e-9 && s[4].abs() < 1e-9);
    let mut law = VonMises::new(1e7, 0.3, 1e-3).unwrap();
    let state = law
        .update([0., 0.5 * gamma * gamma, 0., gamma, 0., 0.])
        .unwrap();
    assert!((state.plastic[3] - trial[3]).abs() < 1e-15);
    assert!((state.stress[3] - s[5]).abs() < 1e-6 * s[5]);
    // Without history the plain stress equals the trial of an empty point.
    assert_eq!(m.stress(&f, None).unwrap(), s);
    // From the committed flow, the same shape is elastic: no new flow.
    let mut again = [0.; 6];
    let s2 = m.stress_at(&f, None, &trial, &mut again).unwrap();
    assert_eq!(again, trial);
    assert!((s2[5] - s[5]).abs() < 1e-9 * s[5]);
    // Unloaded to F = I the history leaves a residual stress −C εp.
    let identity = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    let r = m.stress_at(&identity, None, &trial, &mut again).unwrap();
    assert!((r[5] + elastic.shear_modulus() * trial[3]).abs() < 1e-9);
    // Slices of the wrong length are refused.
    assert!(m.stress_at(&f, None, &[0.; 5], &mut [0.; 6]).is_err());
    assert!(StressMaterial::StVenant(elastic)
        .stress_at(&f, None, &[], &mut [])
        .is_ok());
    // The tangent of the yielding point is the derivative of the stress at a fixed history; elastic points and
    // `with_elastic_tangent` keep the C of ChMaterial3DStressStVenant.
    let elastic_c = elastic.stress_strain_matrix();
    let law = VonMisesPlastic::new(elastic, 1e-3).unwrap();
    assert!(!law.elastic_tangent());
    let frozen = StressMaterial::Plastic(law.with_elastic_tangent(true));
    assert_eq!(frozen.tangent(&f, None).unwrap().0, elastic_c);
    assert_eq!(m.tangent_at(&f, None, &trial).unwrap().0, elastic_c);
    assert!(m.tangent_at(&f, None, &trial[..5]).is_err());
    let strained = |e: &[f64; 6]| {
        // C = I + 2 E from the engineering Voigt strain xx, yy, zz, yz, xz, xy.
        [
            [1. + 2. * e[0], e[5], e[4]],
            [e[5], 1. + 2. * e[1], e[3]],
            [e[4], e[3], 1. + 2. * e[2]],
        ]
    };
    let e = [2e-3, -1e-3, 5e-4, 1e-3, -2e-3, 3e-3];
    let history = [1e-4, -2e-4, 1e-4, 3e-4, 0., -1e-4];
    let tangent = law.tangent(&strained(&e), &history).unwrap();
    for j in 0..6 {
        let (mut a, mut b) = (e, e);
        a[j] += 1e-8;
        b[j] -= 1e-8;
        let (p, _) = law.stress(&strained(&a), &history).unwrap();
        let (q, _) = law.stress(&strained(&b), &history).unwrap();
        for i in 0..6 {
            let slope = (p[i] - q[i]) / 2e-8;
            assert!(
                (slope - tangent[i][j]).abs() < 1e-6 * elastic_c[0][0],
                "{i} {j}: {slope} {}",
                tangent[i][j]
            );
        }
    }
}

#[test]
fn plastic_shear_cycle_follows_the_closed_form() {
    // Perfect von Mises plasticity in simple shear of the Green–Lagrange
    // strain (C = I + 2E, E_xy = γ / 2): τ = μ (γ − γp) up to the yield
    // shear τy = σy / √3, σy = 2 μ εy; then τ stays at ±τy while γp grows,
    // unloading is elastic and reverse loading yields at −τy. Each strain
    // commits its trial, as the end of a step does.
    let (young, poisson, yield_strain) = (2e7, 0.3, 5e-3);
    let p =
        VonMisesPlastic::new(Elastic::new(young, poisson, 100.).unwrap(), yield_strain).unwrap();
    let mu = young / (2. * (1. + poisson));
    let tau_y = 2. * mu * yield_strain / 3f64.sqrt();
    let gamma_y = tau_y / mu;
    let mut path: Vec<f64> = (0..=40).map(|i| 0.1 * gamma_y * f64::from(i)).collect();
    path.extend((0..=80).map(|i| 4. * gamma_y - 0.1 * gamma_y * f64::from(i)));
    path.extend((0..=40).map(|i| -4. * gamma_y + 0.1 * gamma_y * f64::from(i)));
    let (mut committed, mut gp, mut plastic_steps) = ([0.; 6], 0f64, 0);
    for &g in &path {
        let c = [[1., g, 0.], [g, 1., 0.], [0., 0., 1.]];
        let (s, trial) = p.stress(&c, &committed).unwrap();
        let mut tau = mu * (g - gp);
        if tau.abs() > tau_y {
            tau = tau_y.copysign(tau);
            gp = g - tau / mu;
            plastic_steps += 1;
        }
        // Field Voigt order xx, yy, zz, yz, xz, xy; point data in
        // engineering order xx, yy, zz, xy, yz, xz.
        assert!((s[5] - tau).abs() < 1e-9 * tau_y, "{g}: {} {tau}", s[5]);
        for k in 0..5 {
            assert!(s[k].abs() < 1e-9 * tau_y, "{g}: {s:?}");
        }
        assert!((trial[3] - gp).abs() < 1e-12, "{g}: {trial:?} {gp}");
        assert!(trial
            .iter()
            .enumerate()
            .all(|(k, v)| k == 3 || v.abs() < 1e-15));
        committed = trial;
    }
    assert!(plastic_steps > 60, "{plastic_steps}");
    // The last branch yields from γ = −2 γy on, so at γ = 0 the plastic
    // shear is −γy and the stress +τy.
    assert!((gp + gamma_y).abs() < 1e-12);
}

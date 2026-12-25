use super::*;
use crate::field::stress::{Elastic, Viscous};

fn hexa() -> FieldElement {
    FieldElement::Hexahedron8([
        Vec3::new(0., 0., 0.),
        Vec3::new(1.1, 0.05, 0.),
        Vec3::new(1.05, 0.9, -0.05),
        Vec3::new(-0.1, 1.0, 0.02),
        Vec3::new(0.05, -0.02, 1.0),
        Vec3::new(1.0, 0.1, 1.1),
        Vec3::new(1.1, 1.05, 0.95),
        Vec3::new(0.0, 0.95, 1.05),
    ])
}

fn tetra() -> FieldElement {
    FieldElement::Tetrahedron4([
        Vec3::new(1., 0., 0.),
        Vec3::new(0., 1., 0.),
        Vec3::new(0., 0., 1.),
        Vec3::ZERO,
    ])
}

fn neo() -> StressMaterial {
    StressMaterial::NeoHookean(Elastic::new(1e6, 0.3, 1200.).unwrap())
}

#[test]
fn rigid_motion_has_no_internal_load() {
    let q = crate::math::Quat::from_axis_angle(Vec3::new(1., 2., -1.).normalized(), 1.1);
    for e in [hexa(), tetra()] {
        let x: Vec<_> = e
            .nodes()
            .iter()
            .map(|p| q.rotate(*p) + Vec3::new(0.3, -1., 2.))
            .collect();
        let v = vec![Vec3::ZERO; x.len()];
        let f = internal_loads(&e, &neo(), &x, &v, None).unwrap();
        assert!(f.iter().all(|f| f.abs() < 1e-8), "{f:?}");
    }
}

#[test]
fn stiffness_at_rest_is_the_derivative_of_the_load() {
    // At the reference state S = 0, so the omitted geometric stiffness vanishes.
    for e in [hexa(), tetra()] {
        let x: Vec<_> = e.nodes().to_vec();
        let v = vec![Vec3::ZERO; x.len()];
        let n = 3 * x.len();
        let k = krm(&e, &neo(), &x, &v, 1., 0., 0., None).unwrap();
        for col in 0..n {
            let h = 1e-6;
            let shifted = |sign: f64| {
                let mut y = x.clone();
                let p = &mut y[col / 3];
                match col % 3 {
                    0 => p.x += sign * h,
                    1 => p.y += sign * h,
                    _ => p.z += sign * h,
                }
                internal_loads(&e, &neo(), &y, &v, None).unwrap()
            };
            let (fp, fm) = (shifted(1.), shifted(-1.));
            for row in 0..n {
                let fd = -(fp[row] - fm[row]) / (2. * h);
                assert!(
                    (fd - k[row * n + col]).abs() < 1e-4 * 1e6,
                    "{row} {col} {fd} {}",
                    k[row * n + col]
                );
            }
        }
    }
}

#[test]
fn mass_totals_density_times_volume() {
    for (e, volume) in [
        (tetra(), 1. / 6.),
        (
            FieldElement::Hexahedron8(HEX_SIGNS.map(|s| Vec3::new(s[0], s[1], s[2]))),
            8.,
        ),
    ] {
        let x = e.nodes().to_vec();
        let v = vec![Vec3::ZERO; x.len()];
        let m = krm(&e, &neo(), &x, &v, 0., 0., 1., None).unwrap();
        let n = 3 * x.len();
        let total: f64 = (0..n)
            .map(|r| {
                (0..n)
                    .filter(|c| c % 3 == r % 3)
                    .map(|c| m[r * n + c])
                    .sum::<f64>()
            })
            .sum();
        assert!(
            (total - 3. * 1200. * volume).abs() < 1e-9 * total,
            "{total}"
        );
    }
}

#[test]
fn damping_needs_velocity_and_rate() {
    let e = tetra();
    let p = StressMaterial::parallel(
        neo(),
        StressMaterial::ViscoNewton(Viscous::new(150., 40.).unwrap()),
    )
    .unwrap();
    let x = e.nodes().to_vec();
    let still = vec![Vec3::ZERO; 4];
    let moving = vec![Vec3::X, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO];
    assert!(internal_loads(&e, &p, &x, &still, None)
        .unwrap()
        .iter()
        .all(|f| f.abs() < 1e-12));
    assert!(internal_loads(&e, &p, &x, &moving, None)
        .unwrap()
        .iter()
        .any(|f| f.abs() > 1.));
    let with = krm(&e, &p, &x, &still, 0., 1., 0., None).unwrap();
    assert!(with.iter().any(|v| v.abs() > 1.));
}

#[test]
fn stiffness_of_a_viscous_material_without_damping_factor() {
    // ComputeKRMmatrices with R = 0 passes a null D, through which both
    // viscous classes write; the matrix is that of the elastic part.
    let e = hexa();
    let x: Vec<Vec3> = e.nodes().iter().map(|p| *p * 1.1).collect();
    let v = vec![Vec3::ZERO; x.len()];
    let viscous = Viscous::new(3., 2.).unwrap();
    let elastic = krm(&e, &neo(), &x, &v, 1., 0., 0., None).unwrap();
    for part in [
        StressMaterial::ViscoLinear(viscous),
        StressMaterial::ViscoNewton(viscous),
    ] {
        let alone = krm(&e, &part, &x, &v, 1., 0., 0., None).unwrap();
        assert!(alone.iter().all(|h| *h == 0.));
        let both = StressMaterial::parallel(neo(), part).unwrap();
        assert_eq!(krm(&e, &both, &x, &v, 1., 0., 0., None).unwrap(), elastic);
        assert_ne!(krm(&e, &both, &x, &v, 1., 1., 0., None).unwrap(), elastic);
    }
}

#[test]
fn invalid_input_is_rejected() {
    let e = tetra();
    let x = e.nodes().to_vec();
    let v = vec![Vec3::ZERO; 4];
    assert_eq!(
        internal_loads(&e, &neo(), &x[..3], &v, None),
        Err(Error::InvalidParameter)
    );
    assert_eq!(
        internal_loads(&e, &neo(), &x, &v, Some(6)),
        Err(Error::InvalidParameter)
    );
    assert_eq!(
        internal_loads(&e, &neo(), &x, &v, Some(0)),
        Err(Error::InvalidParameter)
    );
    let mut bad = x.clone();
    bad[0].x = f64::NAN;
    assert_eq!(
        internal_loads(&e, &neo(), &bad, &v, None),
        Err(Error::InvalidDeformation)
    );
    let flipped = FieldElement::Tetrahedron4([x[1], x[0], x[2], x[3]]);
    assert_eq!(
        internal_loads(&flipped, &neo(), &x, &v, None),
        Err(Error::InvalidDeformation)
    );
    assert_eq!(
        krm(&e, &neo(), &x, &v, f64::NAN, 0., 0., None),
        Err(Error::InvalidParameter)
    );
    let h = hexa();
    let xh = h.nodes().to_vec();
    let vh = vec![Vec3::ZERO; 8];
    assert!(internal_loads(&h, &neo(), &xh, &vh, Some(MAX_HEXAHEDRON_ORDER)).is_ok());
    assert!(internal_loads(&h, &neo(), &xh, &vh, Some(MAX_HEXAHEDRON_ORDER + 1)).is_err());
}

#[test]
fn expansion_and_point_data_are_checked() {
    let x = hexa().nodes().to_vec();
    let v = vec![Vec3::ZERO; 8];
    let expand = |temperatures: &[f64], coefficient: f64| {
        internal_loads_expanded(
            &hexa(),
            &neo(),
            &x,
            &v,
            Some(Expansion {
                temperatures,
                coefficient,
                rest: 300.,
            }),
            None,
        )
    };
    let mut t = [300.; 8];
    assert!(expand(&t, 1e-3).is_ok());
    t[3] = f64::NAN;
    assert_eq!(expand(&t, 1e-3), Err(Error::InvalidDeformation));
    // 1 + α (T − T₀) = −0.5: a finite inverse of a negative stretch. Saint
    // Venant–Kirchhoff would accept the inverted gradient, so the stretch
    // itself is refused.
    let kirchhoff = StressMaterial::StVenant(Elastic::new(1e6, 0.3, 1200.).unwrap());
    let inverted = Expansion {
        temperatures: &[0.; 8],
        coefficient: 5e-3,
        rest: 300.,
    };
    assert_eq!(
        internal_loads_expanded(&hexa(), &kirchhoff, &x, &v, Some(inverted), None),
        Err(Error::InvalidDeformation)
    );
    assert_eq!(expand(&[0.; 8], 5e-3), Err(Error::InvalidDeformation));
    // The point data must hold point_width values per point.
    let plastic = StressMaterial::Plastic(
        crate::field::stress::VonMisesPlastic::new(Elastic::new(1e6, 0.3, 1200.).unwrap(), 1e-3)
            .unwrap(),
    );
    let run = |committed: &[f64], trial: &mut [f64]| {
        internal_loads_with_data(&hexa(), &plastic, &x, &v, None, None, committed, trial)
    };
    assert!(run(&[0.; 48], &mut [0.; 48]).is_ok());
    assert_eq!(run(&[0.; 47], &mut [0.; 47]), Err(Error::InvalidParameter));
    assert_eq!(run(&[0.; 49], &mut [0.; 49]), Err(Error::InvalidParameter));
}

use super::*;

fn tet() -> [Vec3; 4] {
    [
        Vec3::new(0.2, -0.1, 0.4),
        Vec3::new(1.4, 0.3, 0.1),
        Vec3::new(0.5, 1.6, -0.2),
        Vec3::new(0.7, 0.4, 1.3),
    ]
}

fn area(nodes: &[Vec3; 4], face: usize) -> f64 {
    let [a, b, c] = tetra_face_nodes(face).unwrap().map(|i| nodes[i]);
    0.5 * (b - a).cross(c - a).norm()
}

#[test]
fn uniform_flux_totals_flux_times_area_on_every_face() {
    let nodes = tet();
    for face in 0..4 {
        for order in 1..=5 {
            let q = tetra_face_load(&nodes, &[300.; 4], face, HeatLoad::Flux(7.), order, false)
                .unwrap();
            let total: f64 = q.iter().sum();
            assert!(
                (total - 7. * area(&nodes, face)).abs() < 1e-12,
                "{face} {order}"
            );
        }
    }
    // The compiled face 3 integrates over the area of face 2.
    let q = tetra_face_load(&nodes, &[300.; 4], 3, HeatLoad::Flux(7.), 1, true).unwrap();
    assert!((q.iter().sum::<f64>() - 7. * area(&nodes, 2)).abs() < 1e-12);
}

#[test]
fn face_shape_functions_interpolate_the_face_nodes() {
    let t = tet();
    // tet() is negatively oriented; swapping two nodes makes it positive.
    let nodes = [t[1], t[0], t[2], t[3]];
    for face in 0..4 {
        let ids = tetra_face_nodes(face).unwrap();
        assert!(!ids.contains(&face));
        for (u, v) in [(0.2, 0.3), (0.6, 0.1)] {
            let n = tetra_face_shape(face, u, v).unwrap();
            assert!((n.iter().sum::<f64>() - 1.).abs() < 1e-15);
            // Every face node weight is nonnegative inside the face.
            assert!(n.iter().all(|&w| w >= 0.));
        }
        let normal = tetra_face_normal(&nodes, face).unwrap();
        let centroid = (nodes[0] + nodes[1] + nodes[2] + nodes[3]) * 0.25;
        // Outward for this positively oriented tetrahedron.
        let sign = (nodes[0] - nodes[3]).dot((nodes[1] - nodes[3]).cross(nodes[2] - nodes[3]));
        assert!(sign > 0.);
        assert!(normal.dot(nodes[ids[0]] - centroid) > 0., "{face}");
    }
}

#[test]
fn convection_and_radiation_follow_the_temperature_difference() {
    let h = HeatLoad::Convection {
        coefficient: 20.,
        fluid: 300.,
    };
    assert_eq!(h.flux(310., false), -200.);
    let r = HeatLoad::Radiation {
        emissivity: 0.5,
        environment: 400.,
    };
    // A colder surface gains heat from a hotter environment.
    let expected = -0.5 * STEFAN_BOLTZMANN * (300f64.powi(4) - 400f64.powi(4));
    assert!((r.flux(300., false) - expected).abs() < 1e-12 * expected.abs());
    assert!(r.flux(300., false) > 0.);
    assert!(r.flux(300., true) < 0.);
    assert_eq!(r.flux(400., false), 0.);
    // Linear temperature on a face: convection integrates exactly with order 2.
    let nodes = tet();
    let t = [300., 420., 350., 280.];
    let q = tetra_face_load(&nodes, &t, 1, h, 2, false).unwrap();
    let ids = tetra_face_nodes(1).unwrap();
    let mean = ids.iter().map(|&i| t[i]).sum::<f64>() / 3.;
    assert!((q.iter().sum::<f64>() + 20. * (mean - 300.) * area(&nodes, 1)).abs() < 1e-9);
}

#[test]
fn volume_source_totals_source_times_volume() {
    let nodes = tet();
    let volume = (nodes[0] - nodes[3]).dot((nodes[1] - nodes[3]).cross(nodes[2] - nodes[3])) / 6.;
    for order in 1..=5 {
        let q = tetra_volume_source(&nodes, 2e4, order).unwrap();
        // Signed, as in the class: tet() is negatively oriented.
        assert!(volume < 0.);
        assert!((q.iter().sum::<f64>() - 2e4 * volume).abs() < 1e-9 * 2e4 * volume.abs());
    }
}

#[test]
fn materials_and_continua() {
    let m = ThermalMaterial::nonlinear(&[(0., 1.5), (100., 2.5), (300., 2.)], &[(0., 800.)], 7800.)
        .unwrap();
    assert_eq!(m.conductivity(50.), 2.);
    assert_eq!(m.conductivity(-10.), 1.5);
    assert_eq!(m.conductivity(1e3), 2.);
    assert_eq!(m.dt_multiplier(0.), 7800. * 800.);
    let q = m.heat_flux(Vec3::new(1., -2., 0.), 50.).unwrap();
    assert_eq!(q, Vec3::new(-2., 4., -0.));
    let d = ThermalMaterial::default();
    assert_eq!(
        (d.conductivity(0.), d.specific_heat(0.), d.density()),
        (1., 1000., 1000.)
    );
    let e = Continuum::electrostatics_relative(2.).unwrap();
    assert_eq!(e.matrix()[1][1], 2. * VACUUM_PERMITTIVITY);
    assert_eq!(e.dt_multiplier(), 0.);
    assert_eq!(Continuum::poisson().matrix()[2][2], 1.);
    let mut tm = ThermoelasticMaterial::new(
        StressMaterial::StVenant(super::super::stress::Elastic::new(1e6, 0.3, 1000.).unwrap()),
        ThermalMaterial::default(),
    );
    tm.set_density(2700.).unwrap();
    assert_eq!(
        (tm.density(), tm.stress.density(), tm.thermal.density()),
        (2700., 2700., 2700.)
    );
}

#[test]
fn invalid_input_is_rejected_without_change() {
    assert!(ThermalMaterial::linear(0., 1., 1.).is_err());
    assert!(ThermalMaterial::nonlinear(&[], &[(0., 1.)], 1.).is_err());
    assert!(ThermalMaterial::nonlinear(&[(0., 1.); 2], &[(0., 1.)], 1.).is_err());
    let many: Vec<_> = (0..=MAX_CURVE_POINTS).map(|i| (i as f64, 1.)).collect();
    assert!(ThermalMaterial::nonlinear(&many, &[(0., 1.)], 1.).is_err());
    assert!(ThermalMaterial::nonlinear(&many[..MAX_CURVE_POINTS], &[(0., 1.)], 1.).is_ok());
    let mut m = ThermalMaterial::default();
    assert!(m.set_density(-1.).is_err());
    assert_eq!(m.density(), 1000.);
    assert!(m.heat_flux(Vec3::new(f64::NAN, 0., 0.), 0.).is_err());
    let mut c = Continuum::poisson();
    assert!(c.set_density(0.).is_err());
    assert_eq!(c.density(), 1000.);
    assert!(Continuum::electrostatics_relative(-1.).is_err());
    let mut tm = ThermoelasticMaterial::new(
        StressMaterial::ViscoLinear(super::super::stress::Viscous::new(1., 1.).unwrap()),
        m,
    );
    assert!(tm.set_density(f64::NAN).is_err());
    assert!(tm.set_expansion(f64::INFINITY).is_err());
    assert_eq!(
        (tm.density(), tm.stress.density(), tm.expansion()),
        (1000., 1000., 0.)
    );
    let nodes = tet();
    let t = [300.; 4];
    for load in [
        HeatLoad::Flux(f64::NAN),
        HeatLoad::Convection {
            coefficient: -1.,
            fluid: 0.,
        },
        HeatLoad::Radiation {
            emissivity: 1.5,
            environment: 0.,
        },
        HeatLoad::Radiation {
            emissivity: 0.5,
            environment: -1.,
        },
    ] {
        assert_eq!(
            tetra_face_load(&nodes, &t, 0, load, 1, false),
            Err(Error::InvalidParameter)
        );
    }
    assert!(tetra_face_load(&nodes, &t, 4, HeatLoad::Flux(1.), 1, false).is_err());
    assert!(tetra_face_load(&nodes, &t, 0, HeatLoad::Flux(1.), 6, false).is_err());
    assert!(tetra_face_load(&nodes, &t, 0, HeatLoad::Flux(1.), 0, false).is_err());
    assert!(tetra_face_load(&[Vec3::ZERO; 4], &t, 0, HeatLoad::Flux(1.), 1, false).is_err());
    assert!(tetra_volume_source(&[Vec3::ZERO; 4], 1., 1).is_err());
    assert!(tetra_volume_source(&nodes, 1., 6).is_err());
}

#[test]
fn accessors_round_trip() {
    let mut e = super::super::stress::Elastic::new(2e5, 0.3, 1000.).unwrap();
    assert_eq!(e.young_modulus(), 2e5);
    e.set_rayleigh(0.5, 1e-3).unwrap();
    assert_eq!(e.rayleigh(), (0.5, 1e-3));
    let mut tm = ThermoelasticMaterial::new(
        StressMaterial::StVenant(e),
        ThermalMaterial::linear(2., 900., 2700.).unwrap(),
    );
    tm.set_expansion(1.2e-5).unwrap();
    tm.set_rest_temperature(293.15).unwrap();
    assert_eq!((tm.expansion(), tm.rest_temperature()), (1.2e-5, 293.15));
    assert_eq!(
        (tm.thermal.conductivity(0.), tm.thermal.specific_heat(0.)),
        (2., 900.)
    );
    let c = Continuum::Thermal(tm.thermal.clone());
    let copy = c.clone();
    assert_eq!(copy.matrix(), c.matrix());
    assert_eq!(copy.dt_multiplier(), 2700. * 900.);
    let v = super::super::stress::Viscous::new(3., 4.).unwrap();
    assert_eq!((v.volumetric, v.deviatoric), (3., 4.));
}

#[test]
fn volume_source_order_is_bounded() {
    let cube = FieldElement::Hexahedron8(std::array::from_fn(|i| {
        Vec3::new(
            (i & 1 ^ i >> 1 & 1) as f64,
            (i >> 1 & 1) as f64,
            (i >> 2) as f64,
        )
    }));
    assert!(volume_source(&cube, 1., 10).is_ok());
    assert_eq!(volume_source(&cube, 1., 11), Err(Error::InvalidParameter));
}

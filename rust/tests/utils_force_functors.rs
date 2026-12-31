//! The translational functors of ChForceFunctors from
//! src/tests/rust/utils-force-functors.sh: forces, stops, exportJSON byte for
//! byte and the text of print_data.
use chrono_rs::force_functors::{ForceFunctor, ForceFunctorKind};
use chrono_rs::math::Vec3;
use chrono_rs::physics::{Body, System};

/// Largest error relative to max(1, |C++|): 1.37e-15.
const TOLERANCE: f64 = 5e-15;

const K: [[f64; 2]; 4] = [[-0.5, -4000.], [0., 0.], [0.2, 1000.], [0.6, 5000.5]];
const C: [[f64; 2]; 4] = [[-2., -300.], [-0.5, -50.], [0.5, 40.], [3., 200.]];
const DEFS: [f64; 4] = [-0.2, 0., 0.1, 0.3];
const VELS: [f64; 3] = [-1., 0.25, 2.];

fn data() -> Vec<Vec<f64>> {
    vec![
        vec![-120.5, -40., 3.25, 60.],
        vec![-100., 0., 20., 1234567.],
        vec![1e-7, 15., 90., 200.],
    ]
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("utils-force-functors.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn text(codes: &[f64]) -> String {
    codes.iter().map(|&c| char::from(c as u8)).collect()
}

/// The functors of the generator before the calls of [modify].
fn functors() -> Vec<ForceFunctor> {
    let mut nk = ForceFunctor::nonlinear_spring(&[], 150.).unwrap();
    for [x, y] in K {
        nk.add_point_k(x, y).unwrap();
    }
    let mut map = ForceFunctor::map_spring_damper(&[], &[], &[], -3.).unwrap();
    assert_eq!(map.evaluate(0., 0., 1., 0.), None);
    map.add_map_row(-1., &[5., 6.]).unwrap();
    map.add_map_row(1.5, &[-2., 7.125]).unwrap();
    assert_eq!(map.evaluate(0., 0., 1., 0.), None);
    map.set_deformations(&[0., 0.5]).unwrap();
    let mut own = ForceFunctor::linear_spring(200., 0.).unwrap();
    own.set_stops(
        &[[0.005, 100.], [0.055, 900.]],
        &[[0.015, 300.], [0.001, 30.]],
    )
    .unwrap();
    vec![
        ForceFunctor::linear_spring(1200., 25.).unwrap(),
        nk,
        ForceFunctor::linear_damper(85.5).unwrap(),
        ForceFunctor::nonlinear_damper(&C).unwrap(),
        ForceFunctor::degressive_damper(70., 0., 70., 0.).unwrap(),
        ForceFunctor::degressive_damper(70., 0., 90., 0.).unwrap(),
        ForceFunctor::degressive_damper(70., 0.5, 70., 1.5).unwrap(),
        ForceFunctor::degressive_damper(70., 0.5, 90., 1.5).unwrap(),
        ForceFunctor::linear_spring_damper(900., 40., -10.).unwrap(),
        ForceFunctor::nonlinear_spring_damper(&K, &C, -7.5).unwrap(),
        ForceFunctor::map_spring_damper(&DEFS, &VELS, &data(), 12.5).unwrap(),
        map,
        ForceFunctor::nonlinear_spring(&[], 3.).unwrap(),
        ForceFunctor::nonlinear_damper(&[]).unwrap(),
        ForceFunctor::nonlinear_spring_damper(&[], &[], 4.).unwrap(),
        own,
    ]
}

fn modify(f: &mut [ForceFunctor]) -> Option<()> {
    f[0].enable_stops(0.4, 0.6)?;
    f[0].set_spring_coefficient(750.)?;
    f[0].set_preload(-30.)?;
    f[1].enable_stops(0.4, 0.6)?;
    f[1].set_stop_coefficients(2000., 3000.5)?;
    f[1].add_point_k(1., 9000.)?;
    f[2].set_damping_coefficient(20.)?;
    f[3].add_point_c(5., 260.)?;
    f[8].enable_stops(0.4, 0.6)?;
    f[8].set_stops(
        &[[0., 0.], [0.1, 1000.]],
        &[[0., 10.], [0.2, 50.], [0.05, 20.]],
    )?;
    f[8].set_spring_coefficient(600.)?;
    f[8].set_damping_coefficient(60.)?;
    f[9].enable_stops(0.6, 0.4)?;
    f[9].set_preload(12.5)?;
    f[9].add_point_k(-1., -10000.)?;
    f[9].add_point_c(0., 0.)?;
    f[10].enable_stops(0.4, 0.6)?;
    f[11].add_map_row(3., &[8., 9.])?;
    f[12].enable_stops(0.4, 0.6)?;
    f[12].set_stops(&[], &[])?;
    f[15].enable_stops(0.4, 0.6)
}

#[test]
fn forces_and_texts_match_chrono() {
    let rows = rows();
    let mut f = functors();
    let (mut forces, mut texts, mut largest) = (0, 0, 0f64);
    let mut close = |a: f64, e: f64| {
        let error = (a - e).abs() / e.abs().max(1.);
        largest = largest.max(error);
        forces += 1;
    };
    for step in [0., 1.] {
        if step == 1. {
            modify(&mut f).unwrap();
        }
        for r in rows.iter().filter(|r| r[0] == 0. && r[2] == step) {
            let functor = &f[r[1] as usize];
            close(functor.evaluate(0.25, r[3], r[4], r[5]).unwrap(), r[6]);
        }
        for r in rows.iter().filter(|r| r[0] == 2. && r[2] == step) {
            assert_eq!(f[r[1] as usize].export_json(), text(&r[3..]));
            texts += 1;
        }
    }
    for r in rows.iter().filter(|r| r[0] == 1.) {
        close(f[r[1] as usize].evaluate_stops(r[2]), r[3]);
    }
    for r in rows.iter().filter(|r| r[0] == 4.) {
        let before = f[r[1] as usize].clone();
        let thrown = f[r[1] as usize].enable_stops(0.1, 0.9).is_none();
        assert_eq!(f64::from(u8::from(thrown)), r[2]);
        assert_eq!(f[r[1] as usize], before);
    }
    f.push(ForceFunctor::map_spring_damper(&[], &[], &[], 0.).unwrap());
    for r in rows.iter().filter(|r| r[0] == 3.) {
        assert_eq!(f[r[1] as usize].print_data().unwrap(), text(&r[2..]));
        texts += 1;
    }
    assert!(largest <= TOLERANCE, "{largest:e}");
    println!("{forces} forces, {texts} texts, largest error {largest:e}");
    assert_eq!((forces, texts), (392, 35));
}

#[test]
fn constructors_give_the_eight_classes() {
    let f = functors();
    for (i, kind) in [
        (0, ForceFunctorKind::LinearSpring),
        (1, ForceFunctorKind::NonlinearSpring),
        (2, ForceFunctorKind::LinearDamper),
        (3, ForceFunctorKind::NonlinearDamper),
        (4, ForceFunctorKind::DegressiveDamper),
        (8, ForceFunctorKind::LinearSpringDamper),
        (9, ForceFunctorKind::NonlinearSpringDamper),
        (10, ForceFunctorKind::MapSpringDamper),
    ] {
        assert_eq!(f[i].kind(), kind);
        assert_eq!(f[i].type_name(), format!("{kind:?}Force"));
        assert_eq!(f[i].print_data().is_some(), i == 10);
    }
}

#[test]
fn rejected_input_keeps_state() {
    let nan = f64::NAN;
    assert_eq!(ForceFunctor::linear_spring(nan, 0.), None);
    assert_eq!(ForceFunctor::linear_spring(1., f64::INFINITY), None);
    assert_eq!(ForceFunctor::linear_damper(nan), None);
    assert_eq!(ForceFunctor::degressive_damper(1., -1., 1., 0.), None);
    assert_eq!(ForceFunctor::degressive_damper(nan, 0., 1., 0.), None);
    assert_eq!(ForceFunctor::nonlinear_damper(&[[0., 1.], [0., 2.]]), None);
    assert_eq!(ForceFunctor::nonlinear_spring(&[[0., nan]], 0.), None);
    let map = |d: &[f64], v: &[f64], f: &[Vec<f64>]| ForceFunctor::map_spring_damper(d, v, f, 0.);
    assert_eq!(map(&[0., 0.], &[1.], &[vec![1., 2.]]), None);
    assert_eq!(map(&[0., 1.], &[1.], &[vec![1.]]), None);
    assert_eq!(map(&[0., 1.], &[1., 2.], &[vec![1., 2.]]), None);
    assert_eq!(map(&[0., 1.], &[1.], &[vec![1., nan]]), None);

    // A force above the largest number has no value.
    let stiff = ForceFunctor::linear_spring(1e300, 0.).unwrap();
    assert_eq!(stiff.evaluate(0., 0., 1e10, 0.), None);
    assert_eq!(stiff.evaluate(0., 0., 1., 0.), Some(-1e300));

    let mut f = functors();
    let before = f.clone();
    for i in [2, 3, 4] {
        assert_eq!(f[i].set_preload(1.), None);
        assert_eq!(f[i].enable_stops(0.1, 0.2), None);
        assert_eq!(f[i].set_stops(&[], &[]), None);
        assert_eq!(f[i].set_stop_coefficients(1., 1.), None);
    }
    assert_eq!(f[0].enable_stops(nan, 0.2), None);
    assert_eq!(f[0].set_stops(&[[0., 0.], [0., 1.]], &[]), None);
    assert_eq!(f[0].set_stop_coefficients(nan, 1.), None);
    assert_eq!(f[0].set_damping_coefficient(1.), None);
    assert_eq!(f[2].set_spring_coefficient(1.), None);
    assert_eq!(f[0].set_spring_coefficient(nan), None);
    assert_eq!(f[1].add_point_k(0.2, 1.), None);
    assert_eq!(f[1].add_point_c(0.2, 1.), None);
    assert_eq!(f[3].add_point_c(3., 1.), None);
    assert_eq!(f[10].add_map_row(2., &[1.; 4]), None);
    assert_eq!(f[10].add_map_row(3., &[1.; 3]), None);
    assert_eq!(f[10].add_map_row(3., &[1., 2., 3., nan]), None);
    assert_eq!(f[10].set_deformations(&[1., 2.]), None);
    assert_eq!(f[10].set_deformations(&[1., 2., 2., 3.]), None);
    assert_eq!(f[0].add_map_row(3., &[1.]), None);
    assert_eq!(f[0].set_deformations(&[1.]), None);
    assert_eq!(f, before);
    for state in [[nan, 1., 0.], [1., nan, 0.], [1., 1., nan]] {
        let [rest, length, vel] = state;
        assert!(f
            .iter()
            .all(|f| f.evaluate(0., rest, length, vel).is_none()));
    }
}

/// A functor drives a TSDA of a system through its law.
#[test]
fn laws_give_the_same_force() {
    let mut f = functors();
    modify(&mut f).unwrap();
    let mut system = System::new(Vec3::ZERO);
    let a = system.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let b = system.add_body(Body::new(1., Vec3::new(0.35, 0., 0.)).unwrap());
    let mut laws = 0;
    for (i, f) in f.iter().enumerate() {
        // Overlapping stops, and stops without a curve.
        let Some(law) = f.law(0.5) else {
            assert!([9, 12].contains(&i), "{i}");
            continue;
        };
        assert_eq!(Some(law.force(0.35, 1.2)), f.evaluate(0., 0.5, 0.35, 1.2));
        assert!(system.add_tsda(a, b, Vec3::ZERO, Vec3::ZERO, law).is_ok());
        laws += 1;
    }
    assert_eq!(laws, 14);
    assert_eq!(f[0].law(-1.), None);
    let empty = ForceFunctor::map_spring_damper(&[], &[], &[], 0.).unwrap();
    assert_eq!(empty.law(1.), None);

    // The stops alone, before and after enable_stops.
    let mut spring = ForceFunctor::linear_spring(1., 0.).unwrap();
    let number = |f: &ForceFunctor, key: &str| f.stops_json().get(key).and_then(|v| v.as_f64());
    assert_eq!(number(&spring, "max length"), Some(0.));
    spring.enable_stops(0.25, 2.).unwrap();
    assert_eq!(number(&spring, "min length"), Some(0.25));
    assert_eq!(number(&spring, "max length"), Some(2.));
}

#[test]
fn mapped_law_keeps_custom_stops_through_conversion() {
    let mut map = ForceFunctor::map_spring_damper(
        &[-0.125, 0.125],
        &[-1., 1.],
        &[vec![-3., -1.], vec![1., 3.]],
        7.,
    )
    .unwrap();
    map.enable_stops(0.375, 0.625).unwrap();
    map.set_stops(&[[0., 0.], [0.25, 60.]], &[[0., 0.], [0.25, 100.]])
        .unwrap();
    let law = map.law(0.5).unwrap();
    for (length, stop) in [
        (0.25, 30.),
        (0.375, 0.),
        (0.5, 0.),
        (0.625, 0.),
        (0.75, -50.),
    ] {
        for velocity in [-2., -0.5, 0., 0.5, 2.] {
            let expected = 7. - 8. * (length - 0.5) - 2. * velocity + stop;
            assert_eq!(map.evaluate(0., 0.5, length, velocity), Some(expected));
            assert_eq!(law.force(length, velocity), expected);
        }
    }
}

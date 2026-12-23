//! Getters, setters, defaults and GetType of the ChFunction classes against
//! src/tests/rust/core-function-law.sh. The rows are replayed in order: each
//! Rust call mirrors one C++ call of the generator.
use chrono_rs::{
    constant_jerk::ConstantJerk,
    function_law::{
        ConstAccFunction, ConstFunction, CycloidalFunction, Fillet3Function, FunctionType,
        LambdaFunction, Poly23Function, Poly345Function, PolyFunction, RampFunction, SineFunction,
        SineStepFunction,
    },
    function_operator::{Derivative, Operator, OperatorFunction},
    functions::{Interpolator, Sample, ScalarFunction},
    integral::Integral,
    math::Quat,
    rotation_spline::RotationSpline,
    sequence::Sequence,
    spline_function::BSpline,
    squad::Squad,
};

const XS: [f64; 9] = [-0.5, 0., 0.25, 0.5, 1., 1.5, 2.5, 3., 4.];

#[derive(Default)]
struct Rows(Vec<Vec<f64>>);

impl Rows {
    fn sample(&mut self, id: u32, x: f64, s: Sample) {
        self.0.push([&[0., id as f64, x][..], &s].concat());
    }
    fn samples(&mut self, id: u32, xs: &[f64], f: impl Fn(f64) -> Sample) {
        for &x in xs {
            self.sample(id, x, f(x));
        }
    }
    fn values(&mut self, id: u32, step: u32, v: &[f64]) {
        self.0.push([&[1., id as f64, step as f64][..], v].concat());
    }
    fn reject(&mut self, id: u32, step: u32, rejected: Option<()>) {
        assert!(rejected.is_none(), "case {id} step {step} must be rejected");
        self.0.push(vec![3., id as f64, step as f64]);
    }
    fn kind(&mut self, id: u32, t: FunctionType) {
        self.0.push(vec![2., id as f64, t.index() as f64]);
    }
}

fn poly_operand() -> PolyFunction {
    PolyFunction::new(&[0.5, 1., -0.25]).unwrap()
}

#[derive(Clone)]
enum Operand {
    Poly(PolyFunction),
    Ramp(RampFunction),
}

impl ScalarFunction for Operand {
    fn value(&self, x: f64) -> f64 {
        match self {
            Operand::Poly(p) => p.sample(x)[0],
            Operand::Ramp(r) => r.sample(x)[0],
        }
    }
}

fn rotations() -> Vec<Quat> {
    let q = Quat::new;
    vec![
        Quat::IDENTITY,
        q(0.8, 0.6, 0., 0.),
        q(0.5, 0.5, 0.5, -0.5),
        q(-0.6, 0., 0.8, 0.),
        q(0.8, 0., 0., -0.6),
    ]
}

fn rust_rows() -> Rows {
    let mut r = Rows::default();

    // 1 ConstFunction
    let mut c = ConstFunction::default();
    r.values(1, 0, &[c.constant()]);
    c.set_constant(2.5).unwrap();
    r.values(1, 1, &[c.constant()]);
    r.samples(1, &[-1., 3.], |x| c.sample(x));

    // 2 RampFunction
    let mut ramp = RampFunction::default();
    r.values(2, 0, &[ramp.start_val(), ramp.angular_coeff()]);
    ramp.set_start_val(-1.).unwrap();
    ramp.set_angular_coeff(3.).unwrap();
    r.values(2, 1, &[ramp.start_val(), ramp.angular_coeff()]);
    r.samples(2, &[-2., 0.5], |x| ramp.sample(x));

    // 3 SineFunction
    let sine_values = |s: &SineFunction| {
        [
            s.amplitude(),
            s.frequency(),
            s.angular_rate(),
            s.phase(),
            s.shift(),
        ]
    };
    let s = SineFunction::default();
    r.values(3, 0, &sine_values(&s));
    r.samples(3, &[0.7], |x| s.sample(x));
    let mut s2 = SineFunction::new(2., 0.5, 0.3, 1.).unwrap();
    r.values(3, 1, &sine_values(&s2));
    r.samples(3, &XS, |x| s2.sample(x));
    s2.set_angular_rate(4.).unwrap();
    r.values(3, 2, &sine_values(&s2));
    s2.set_frequency(1.25).unwrap();
    s2.set_phase(-0.4).unwrap();
    s2.set_shift(-2.).unwrap();
    s2.set_amplitude(-1.5).unwrap();
    r.values(3, 3, &sine_values(&s2));
    r.samples(3, &XS, |x| s2.sample(x));

    // 4 PolyFunction
    let mut p = PolyFunction::default();
    r.values(
        4,
        0,
        &[p.order() as f64, p.degree() as f64, p.coefficients()[0]],
    );
    r.samples(4, &[1.], |x| p.sample(x));
    p.set_coefficients(&[1., -2., 0.5, 0.25]).unwrap();
    r.values(4, 1, &[p.order() as f64, p.degree() as f64]);
    r.samples(4, &XS, |x| p.sample(x));
    r.reject(4, 2, p.set_coefficients(&[]));
    r.values(4, 3, &[p.order() as f64, p.coefficients()[3]]);

    // 5 Poly23Function
    let mut p23 = Poly23Function::default();
    r.values(5, 0, &[p23.amplitude(), p23.start(), p23.end()]);
    r.samples(5, &XS, |x| p23.sample(x));
    p23.set_start_arg(1.).unwrap();
    p23.set_end_arg(3.).unwrap();
    p23.set_amplitude(-2.).unwrap();
    let k = p23.coefficients();
    r.values(
        5,
        1,
        &[
            p23.amplitude(),
            p23.start(),
            p23.end(),
            k.positive_acceleration,
            k.negative_acceleration,
            k.velocity,
        ],
    );
    r.samples(5, &XS, |x| p23.sample(x));

    // 6 Poly345Function and 7 CycloidalFunction
    let mut p345 = Poly345Function::default();
    r.values(6, 0, &[p345.height(), p345.width()]);
    p345.set_width(2.).unwrap();
    p345.set_height(-3.).unwrap();
    r.reject(6, 1, p345.set_width(0.));
    r.reject(6, 2, p345.set_width(-1.));
    let k = p345.coefficients();
    r.values(
        6,
        3,
        &[
            p345.height(),
            p345.width(),
            k.positive_acceleration,
            k.negative_acceleration,
            k.velocity,
        ],
    );
    r.samples(6, &XS, |x| p345.sample(x));
    let mut cy = CycloidalFunction::default();
    r.values(7, 0, &[cy.height(), cy.width()]);
    cy.set_width(2.).unwrap();
    cy.set_height(-3.).unwrap();
    r.reject(7, 1, cy.set_width(0.));
    r.reject(7, 2, cy.set_width(-1.));
    r.values(7, 3, &[cy.height(), cy.width()]);
    r.samples(7, &XS, |x| cy.sample(x));

    // 8 ConstAccFunction
    let acc = |f: &ConstAccFunction| {
        [
            f.displacement(),
            f.first_acceleration_end(),
            f.second_acceleration_start(),
            f.duration(),
        ]
    };
    let mut ca = ConstAccFunction::default();
    r.values(8, 0, &acc(&ca));
    let k = ca.coefficients().unwrap();
    r.values(
        8,
        1,
        &[k.positive_acceleration, k.negative_acceleration, k.velocity],
    );
    r.samples(8, &XS, |x| ca.sample(x));
    ca.set_duration(2.).unwrap();
    ca.set_first_acceleration_end(0.3).unwrap();
    r.values(8, 2, &acc(&ca));
    ca.set_second_acceleration_start(0.2).unwrap();
    r.values(8, 3, &acc(&ca));
    ca.set_first_acceleration_end(0.6).unwrap();
    r.values(8, 4, &acc(&ca));
    ca.set_acceleration_points(0.25, 0.75).unwrap();
    ca.set_displacement(-2.).unwrap();
    r.values(8, 5, &acc(&ca));
    r.samples(8, &XS, |x| ca.sample(x));
    r.reject(8, 6, ca.set_acceleration_points(0.8, 0.2));
    r.reject(8, 7, ca.set_first_acceleration_end(1.5));
    r.reject(8, 8, ca.set_second_acceleration_start(-0.1));
    r.reject(8, 9, ca.set_duration(-1.));
    r.reject(8, 10, ca.set_acceleration_points(0.5, 1.5));
    r.values(8, 11, &acc(&ca));
    let ca2 = ConstAccFunction::new(1.5, 0.2, 0.9, 3.).unwrap();
    r.values(8, 12, &acc(&ca2));
    r.samples(8, &XS, |x| ca2.sample(x));
    // C++ accepts a zero duration against its own message ("should be
    // greater than 0"); the port keeps the documented rule and gives the
    // compiled one through set_duration_compiled.
    assert!(ca.set_duration(0.).is_none());
    assert_eq!(ca.duration(), 2.);
    ca.set_duration_compiled(0.).unwrap();
    r.values(8, 13, &acc(&ca));

    // 9 Fillet3Function
    let fil = |f: &Fillet3Function| {
        [
            f.width(),
            f.start_val(),
            f.end_val(),
            f.start_der(),
            f.end_der(),
        ]
    };
    let mut fl = Fillet3Function::default();
    r.values(9, 0, &fil(&fl));
    r.samples(9, &[0.5], |x| fl.sample(x));
    fl.set_width(2.).unwrap();
    fl.set_start_val(1.).unwrap();
    fl.set_end_val(3.).unwrap();
    fl.set_start_der(0.5).unwrap();
    fl.set_end_der(-1.).unwrap();
    r.values(9, 1, &fil(&fl));
    r.samples(9, &XS, |x| fl.sample(x));
    fl.setup();
    r.samples(9, &[-0.5, 0., 2., 2.5], |x| fl.sample(x));
    r.reject(9, 2, fl.set_width(-1.));
    r.values(9, 3, &fil(&fl));
    // A zero width: refused as documented, accepted as compiled.
    let mut fz = Fillet3Function::default();
    fz.set_start_val(1.).unwrap();
    fz.set_end_val(3.).unwrap();
    assert!(fz.set_width(0.).is_none());
    fz.set_width_compiled(0.).unwrap();
    assert!(fz.set_width_compiled(-1.).is_none());
    r.values(9, 4, &[fz.width(), fz.start_val(), fz.end_val()]);
    fz.setup();
    r.samples(9, &[-0.5, 0., 0.5], |x| fz.sample(x));

    // 10 SineStepFunction
    let mut ss = SineStepFunction::new([1., 3.], [3., 1.]).unwrap();
    r.samples(10, &XS, |x| ss.sample(x));
    ss.set_first_point([0., 0.]).unwrap();
    r.samples(10, &XS, |x| ss.sample(x));
    ss.set_second_point([2., 5.]).unwrap();
    r.samples(10, &XS, |x| ss.sample(x));

    // 11 ConstantJerk
    let jerk = |j: &ConstantJerk| {
        [
            &[j.duration(), j.displacement()][..],
            &j.boundary_conditions(),
        ]
        .concat()
    };
    let cj = ConstantJerk::default();
    r.values(11, 0, &jerk(&cj));
    r.samples(11, &[0.5], |x| cj.sample(x));
    let cj = ConstantJerk::limited(2., -1., 0., 0., 1., 2., 4.).unwrap();
    r.values(11, 1, &jerk(&cj));
    r.samples(11, &XS, |x| cj.sample(x));

    // 12 Interpolator
    let mut table = Interpolator::default();
    r.samples(12, &[0.5], |x| table.sample(x));
    table.add_point(1., 2., false).unwrap();
    table.add_point(-1., -3., false).unwrap();
    table.add_point(0.3, 0.7, false).unwrap();
    table.add_point(2.5, -1., false).unwrap();
    r.reject(12, 0, table.add_point(0.3, 9., false));
    table.add_point(1., 0.1, true).unwrap();
    r.values(
        12,
        1,
        &[
            table.start().unwrap(),
            table.end().unwrap(),
            table.max().unwrap(),
            table.min().unwrap(),
            table.table().len() as f64,
        ],
    );
    let pairs: Vec<f64> = table.table().iter().flat_map(|&(x, y)| [x, y]).collect();
    r.values(12, 2, &pairs);
    r.samples(12, &[0.2, 0.3, 1., 1.4, 1., 0.3, -1., 2.5, -2., 3.], |x| {
        table.sample(x)
    });
    table.set_extrapolate(true);
    assert!(table.extrapolate());
    r.samples(12, &[-2., 3., 0.3], |x| table.sample(x));
    table.reset();
    assert_eq!(table.cursor(), 0);
    assert_eq!(table.start(), None);
    r.samples(12, &[0.5], |x| table.sample(x));
    table.add_point(0., 1., false).unwrap();
    r.samples(12, &[-1., 0., 1.], |x| table.sample(x));
    table.add_point(2., 5., false).unwrap();
    table.add_point(1., 0., false).unwrap();
    r.samples(12, &[-1., 0.5, 1., 1.5, 3.], |x| table.sample(x));

    // 13 LambdaFunction
    let mut la = LambdaFunction::<fn(f64) -> f64>::default();
    assert!(la.function().is_none() && la.sample(1.)[0].is_nan());
    la.set_function(|x| x * x * x);
    r.samples(13, &[0.5, 2.], |x| la.sample(x));

    // 14 mirror, 15 repeat and 16 operator
    let zero = || Operand::Poly(PolyFunction::default());
    let mut mi = OperatorFunction::new(Operator::MIRROR_DEFAULT, zero(), None);
    r.values(14, 0, &[mi.operator().mirror_axis().unwrap()]);
    r.samples(14, &[1.], |x| mi.sample(x));
    mi.set_first_operand(Operand::Poly(poly_operand()));
    mi.set_mirror_axis(1.5).unwrap();
    r.values(14, 1, &[mi.operator().mirror_axis().unwrap()]);
    r.samples(14, &XS, |x| mi.sample(x));
    let mut re = OperatorFunction::new(Operator::REPEAT_DEFAULT, zero(), None);
    let slices = |o: Operator| {
        [
            o.slice_start().unwrap(),
            o.slice_width().unwrap(),
            o.slice_shift().unwrap(),
        ]
    };
    r.values(15, 0, &slices(re.operator()));
    r.samples(15, &[1.], |x| re.sample(x));
    re.set_first_operand(Operand::Poly(poly_operand()));
    re.set_slice_start(0.5).unwrap();
    re.set_slice_width(1.25).unwrap();
    re.set_slice_shift(0.3).unwrap();
    r.values(15, 1, &slices(re.operator()));
    r.samples(15, &XS, |x| re.sample(x));
    let mut op = OperatorFunction::new(Operator::Add, zero(), None);
    r.values(16, 0, &[op.operator().operation_type().unwrap() as f64]);
    op.set_first_operand(Operand::Poly(poly_operand()));
    op.set_second_operand(Some(Operand::Ramp(RampFunction::new(1., 2.).unwrap())));
    assert!(op.second_operand().is_some() && op.first_operand().value(2.) == 1.5);
    for k in 0..=9 {
        op.set_operator(Operator::from_operation_type(k).unwrap());
        r.values(16, 1 + k, &[op.operator().operation_type().unwrap() as f64]);
        r.samples(16, &[0.25, 1.5], |x| op.sample(x));
    }

    // 17 rotation B-spline and 18 SQUAD knot maps
    let knots = vec![-2., -2., -2., -1., 2., 3., 3., 3.];
    let rb = RotationSpline::new(2, rotations(), Some(knots), false).unwrap();
    r.values(
        17,
        0,
        &[
            rb.order() as f64,
            rb.closed() as u8 as f64,
            rb.rotations().len() as f64,
            rb.knots().len() as f64,
        ],
    );
    for u in [-0.5, 0., 0.25, 1., 1.75] {
        r.values(
            17,
            1,
            &[
                u,
                rb.knot_u_from_u(u).unwrap(),
                rb.u_from_knot_u(u).unwrap(),
            ],
        );
    }
    let rs = Squad::new(rotations(), Some(vec![-2., -1., 0.5, 1., 4.]), false).unwrap();
    r.values(
        18,
        0,
        &[
            rs.closed() as u8 as f64,
            rs.rotations().len() as f64,
            rs.knots().len() as f64,
        ],
    );
    for u in [-0.5, 0., 0.25, 1., 1.75] {
        r.values(
            18,
            1,
            &[
                u,
                rs.knot_u_from_u(u).unwrap(),
                rs.u_from_knot_u(u).unwrap(),
            ],
        );
    }

    // GetType of each class
    r.kind(1, c.function_type());
    r.kind(2, ramp.function_type());
    r.kind(3, s.function_type());
    r.kind(4, p.function_type());
    r.kind(5, p23.function_type());
    r.kind(6, p345.function_type());
    r.kind(7, cy.function_type());
    r.kind(8, ca.function_type());
    r.kind(9, fl.function_type());
    r.kind(10, ss.function_type());
    r.kind(11, cj.function_type());
    r.kind(12, table.function_type());
    r.kind(13, la.function_type());
    r.kind(14, mi.function_type());
    r.kind(15, re.function_type());
    r.kind(16, op.function_type());
    r.kind(
        19,
        BSpline::new(2, vec![0., 1., 0.5], None)
            .unwrap()
            .function_type(),
    );
    r.kind(20, Derivative::new(poly_operand()).function_type());
    r.kind(21, Integral::default().function_type());
    r.kind(22, sequence().function_type());
    r
}

fn sequence() -> Sequence {
    let segment = chrono_rs::sequence::Segment::default();
    Sequence::new(0., false, &[segment], |_, _| [0.; 4]).unwrap()
}

// Closed-form laws agree to rounding. The table differences of case 12
// cross a knot with steps of 4e-6 and reach 4e11; compare them relative to
// their size.
fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-11 * b.abs().max(1.)
}

#[test]
fn function_laws_match_chrono() {
    let expected: Vec<Vec<f64>> = include_str!("core-function-law.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let actual = rust_rows().0;
    assert_eq!(actual.len(), expected.len());
    let mut worst = 0f64;
    for (i, (a, e)) in actual.iter().zip(&expected).enumerate() {
        assert_eq!(a.len(), e.len(), "row {} {:?} vs {:?}", i + 1, a, e);
        // The table value at an interior knot depends on the C++ cursor in
        // the last bit only: compare the values of case 12 exactly.
        if e[0] == 0. && e[1] == 12. {
            assert_eq!(
                a[3].to_bits(),
                e[3].to_bits(),
                "row {} {:?} vs {:?}",
                i + 1,
                a,
                e
            );
        }
        for (x, y) in a.iter().zip(e) {
            assert!(close(*x, *y), "row {} {:?} vs {:?}", i + 1, a, e);
            worst = worst.max((x - y).abs() / y.abs().max(1.));
        }
    }
    println!("{} rows, largest scaled error {worst:e}", expected.len());
}

#[test]
fn rejections_keep_the_state() {
    let mut s = SineFunction::default();
    assert!(s.set_amplitude(f64::NAN).is_none() && s.set_frequency(f64::INFINITY).is_none());
    assert_eq!(s, SineFunction::default());
    let mut f = Fillet3Function::default();
    assert!(f.set_width(0.).is_none() && f.set_end_der(f64::NAN).is_none());
    assert_eq!(f, Fillet3Function::default());
    assert!(SineStepFunction::new([1., 0.], [1., 2.]).is_none());
    let mut t = Interpolator::new(vec![(0., 1.), (1., 2.)], false).unwrap();
    assert!(t.add_point(f64::NAN, 0., true).is_none());
    assert!(t.add_point(1., 7., false).is_none());
    assert_eq!(t.table(), &[(0., 1.), (1., 2.)]);
    let mut op = OperatorFunction::new(Operator::Add, poly_operand(), None);
    assert!(op.set_mirror_axis(1.).is_none() && op.set_slice_width(2.).is_none());
    assert_eq!(op.operator(), Operator::Add);
    assert_eq!(Operator::from_operation_type(10), None);
    assert_eq!(Operator::MIRROR_DEFAULT.operation_type(), None);
    assert_eq!(FunctionType::from_index(21), None);
    assert_eq!(FunctionType::ALL.len(), 21);
    // ChFunctionFillet3::Setup reads uninitialized matrix entries; the
    // port solves the documented conditions y(0), y(w), y'(0) and y'(w).
    let mut f = Fillet3Function::default();
    f.set_width(2.).unwrap();
    f.set_start_val(1.).unwrap();
    f.set_end_val(3.).unwrap();
    f.set_start_der(0.5).unwrap();
    f.set_end_der(-1.).unwrap();
    f.setup();
    let [c1, c2, c3, c4] = f.cubic();
    let y = |x: f64| ((c1 * x + c2) * x + c3) * x + c4;
    let dy = |x: f64| (3. * c1 * x + 2. * c2) * x + c3;
    for (a, b) in [(y(0.), 1.), (y(2.), 3.), (dy(0.), 0.5), (dy(2.), -1.)] {
        assert!((a - b).abs() < 1e-14, "{a} vs {b}");
    }
    assert_eq!(f.sample(1.)[0], y(1.));
    // A copy of ChFunctionInterp clears the cursor of the copy only.
    let t = Interpolator::new(vec![(0., 0.), (1., 1.), (2., 4.)], false).unwrap();
    t.sample(1.5);
    assert_eq!(t.cursor(), 2);
    let copy = Interpolator::clone(&t);
    assert_eq!((copy.cursor(), t.cursor()), (3, 2));
    assert_eq!(copy.table(), t.table());
    // Defaults of the rotation laws: degree 1 through two identity rotations.
    let spline = RotationSpline::default();
    assert_eq!(
        (spline.order(), spline.rotations(), spline.closed()),
        (1, &[Quat::IDENTITY; 2][..], false)
    );
    assert_eq!(Squad::default().rotations(), &[Quat::IDENTITY; 2]);
    let b = BSpline::new(2, vec![0., 1., 0.5], None).unwrap();
    assert_eq!(b.basis().degree(), 2);
    assert_eq!(b.basis().knots(), b.knots());
    // The SQUAD order is 3: the C++ class leaves it indeterminate.
    assert_eq!(Squad::new(rotations(), None, false).unwrap().order(), 3);
}

#[test]
fn interpolator_nan_abscissa_gives_nan() {
    // A NaN abscissa passes neither end test of ChFunctionInterp::GetVal;
    // the port returns NaN instead of searching the table.
    let mut t = chrono_rs::functions::Interpolator::default();
    for (x, y) in [(0., 1.), (1., 3.), (2., 2.)] {
        t.add_point(x, y, false).unwrap();
    }
    assert!(t.get_val(f64::NAN).is_nan());
    assert_eq!(t.get_val(0.5), 2.);
}

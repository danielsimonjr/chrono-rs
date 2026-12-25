//! The archives of chrono/functions against the compiled classes: every class as its
//! default constructor makes it and with parameters set, written by ChArchiveOutJSON and
//! ChArchiveOutBinary and read back (src/tests/rust/archive-functions.sh).
use chrono_rs::{
    chrono_archive::{
        Family, FunctionArchiveOptions, FunctionLaw, PositionLaw, RotationLaw, ScalarLaw,
        SegmentLine, SharedLaw, FUNCTION_CLASSES, MAX_LAW_DEPTH, MAX_TABLE_WORK,
    },
    chrono_serialization::binary::LongWidth,
    function_law::{ConstFunction, PolyFunction, RampFunction},
    function_operator::{Operator, OperatorFunction},
    functions::ScalarFunction,
    math::{Quat, Vec3},
    rotation::AngleSequence,
    rotation_spline::RotationSpline,
    squad::Squad,
};

const TABLES: [(&str, Family, &str, usize); 4] = [
    ("laws", Family::Scalar, include_str!("archive-laws.csv"), 30),
    (
        "graphs",
        Family::Scalar,
        include_str!("archive-graphs.csv"),
        21,
    ),
    (
        "position-laws",
        Family::Position,
        include_str!("archive-position-laws.csv"),
        10,
    ),
    (
        "rotation-laws",
        Family::Rotation,
        include_str!("archive-rotation-laws.csv"),
        19,
    ),
];

const QUIRKS: FunctionArchiveOptions = FunctionArchiveOptions {
    short_numbers: false,
    compiled_quirks: true,
};

#[derive(Default)]
struct Case {
    name: &'static str,
    text: String,
    stream: Vec<u8>,
    write: &'static str,
    // What was read and the outcome.
    reads: Vec<(u32, &'static str)>,
    // What was sampled, the argument and the values.
    samples: Vec<(u32, f64, Vec<f64>)>,
    refused: Vec<(String, String, &'static str)>,
}

fn cases(table: &'static str, count: usize) -> Vec<Case> {
    let mut out: Vec<Case> = Vec::new();
    for line in table.lines() {
        let mut cells = line.splitn(3, ',');
        let (kind, name, rest) = (
            cells.next().unwrap(),
            cells.next().unwrap(),
            cells.next().unwrap(),
        );
        if out.iter().all(|c| c.name != name) {
            out.push(Case {
                name,
                ..Case::default()
            });
        }
        let case = out.iter_mut().find(|c| c.name == name).unwrap();
        let two = || rest.split_once(',').unwrap();
        match kind {
            "json" => {
                case.text.push_str(two().1);
                case.text.push('\n');
            }
            "binary" => {
                case.stream = (0..rest.len())
                    .step_by(2)
                    .map(|k| u8::from_str_radix(&rest[k..k + 2], 16).unwrap())
                    .collect();
            }
            "write" => case.write = rest,
            "read" => case.reads.push((two().0.parse().unwrap(), two().1)),
            "sample" => {
                let numbers: Vec<f64> = rest.split(',').map(|x| x.parse().unwrap()).collect();
                case.samples
                    .push((numbers[0] as u32, numbers[1], numbers[2..].to_vec()));
            }
            "refused" => {
                // The texts hold commas: the message starts after the last one that a
                // message of the reader follows.
                let at = ["Cannot", "Missing", "Invalid"]
                    .iter()
                    .filter_map(|m| rest.find(&format!(",{m}")))
                    .min()
                    .unwrap();
                let pair = rest[..at].replace('~', "\t");
                let half = pair[1..].find(",\"").unwrap() + 1;
                case.refused.push((
                    pair[..half].into(),
                    pair[half + 1..].into(),
                    &rest[at + 1..],
                ));
            }
            "knots" => {}
            _ => panic!("unknown row {kind}"),
        }
    }
    assert_eq!(out.len(), count);
    out
}

const OWN: [&str; 2] = ["ChFunctionPositionXYZFunctions", "ChFunctionPositionLine"];

/// The text with the version of the class itself, which ArchiveOut of two classes leaves
/// out: the compiled ArchiveIn reads it.
fn with_own_version(text: &str) -> String {
    let base = "\t\t\"_version_N6chrono18ChFunctionPositionE\"";
    for class in OWN {
        if text.contains(&format!("\"_type\"\t: \"{class}\"")) {
            return text.replacen(base, &format!("\t\t\"_version_{class}\"\t: 0,\n{base}"), 1);
        }
    }
    text.into()
}

fn read(family: Family, text: &str) -> Result<FunctionLaw, String> {
    FunctionLaw::read_json(family, "fun", text)
}

/// The laws whose knots no archive holds, made as the reference makes them.
fn with_knots(name: &str) -> Option<RotationLaw> {
    let rotations: Vec<Quat> = (0..5)
        .map(|k| {
            let axis = Vec3::new(1., 0.5 * k as f64, -0.25);
            let (sin, cos) = ((0.4 * k as f64 - 0.3) / 2.).sin_cos();
            let v = axis * (sin / axis.norm());
            Quat::new(cos, v.x, v.y, v.z)
        })
        .collect();
    let space = SharedLaw::new(ScalarLaw::Ramp(RampFunction::new(0., 1.)?)).ok()?;
    match name {
        "rotation-bspline-knots" => {
            let knots = vec![0., 0., 0., 0.2, 0.7, 1., 1., 1.];
            let spline = RotationSpline::new(2, rotations, Some(knots), false)?;
            Some(RotationLaw::BSpline { spline, space })
        }
        "rotation-squad-knots" => {
            let squad = Squad::new(rotations, Some(vec![0., 0.2, 0.3, 0.7, 1.]), false)?;
            Some(RotationLaw::Squad { squad, space })
        }
        _ => None,
    }
}

/// The bound of a column. A rotation curve is differenced twice with a step of 1e-4, which
/// amplifies the rounding of a quaternion by 1e4 and 1e8. A function of functions is differenced with the step h = 4e-6 of
/// ChFunction::GetDer, whose weights sum to 8 / (2 h) = 1e6: the last bit of a sine or
/// power near 10 (2e-15), which depends on the math library, grows by 1e6 per derivative.
/// The table comes from the GNU C library: another version or processor can differ from it
/// as the library of the WebAssembly module does, for which archive_functions.mjs has the
/// same bounds.
fn bound(case: &Case, column: usize) -> f64 {
    let starts = |names: &[&str]| names.iter().any(|n| case.name.starts_with(n));
    if starts(&["rotation-abc", "rotation-bspline", "rotation-squad"]) && column >= 4 {
        return if column < 7 { 4e-11 } else { 2e-7 };
    }
    let library = case.text.contains("ChFunctionSine") || case.text.contains("\"POW\"");
    if starts(&["repeat", "operator", "derivative"]) && library {
        return if cfg!(target_env = "gnu") {
            [1e-12, 4e-10, 7e-5, 30.][column]
        } else {
            [1e-12, 2e-9, 2e-3, 2e3][column]
        };
    }
    1e-12
}

#[test]
fn every_function_class_is_archived_as_compiled() {
    let (mut texts, mut samples, mut compiled_reads) = (0, 0, 0);
    let mut worst = [0_f64; 2];
    let mut classes = Vec::new();
    for (table, family, text, count) in TABLES {
        for case in cases(text, count) {
            let name = case.name;
            if name == "rotation-squad-default" {
                // ChFunctionRotationSQUAD() throws for its own two rotations.
                assert!(case.write.starts_with("ComputeKnotUniform") && case.text.is_empty());
                continue;
            }
            if name == "derivative-default" {
                // The operand is a null pointer, which GetVal calls.
                assert_eq!(case.write, "signal 11");
                assert_eq!(
                    read(family, &case.text).unwrap_err(),
                    "'m_operand_fun' is a null pointer"
                );
                assert_eq!(
                    FunctionLaw::read_binary(family, &case.stream, LongWidth::Lp64).unwrap_err(),
                    "'m_operand_fun' is a null pointer"
                );
                continue;
            }
            assert_eq!(case.write, "ok");
            let from_text = read(family, &case.text).unwrap();
            let law = FunctionLaw::read_binary(family, &case.stream, LongWidth::Lp64).unwrap();
            classes.push(law.class().name);
            assert_eq!(law.family(), family);

            // The bytes of the compiled writers. The stream keeps the sign of a zero, the
            // reader of the text does not.
            assert_eq!(law.write_json("fun", QUIRKS).unwrap(), case.text, "{name}");
            assert_eq!(
                law.write_binary(LongWidth::Lp64, QUIRKS).unwrap(),
                case.stream
            );
            assert_eq!(
                from_text
                    .write_json("fun", QUIRKS)
                    .unwrap()
                    .replace("-0,", "0,"),
                case.text.replace("-0,", "0,"),
            );
            // The default differs only where the compiled class cannot read its archive,
            // and in the name of one mode.
            let plain = FunctionArchiveOptions::default();
            let readable = with_own_version(&case.text).replace("\"mode\"\t: \"SOH\"", {
                if family == Family::Rotation {
                    "\"mode\"\t: \"OVERRIDE\""
                } else {
                    "\"mode\"\t: \"SOH\""
                }
            });
            assert_eq!(law.write_json("fun", plain).unwrap(), readable, "{name}");
            let stream = law.write_binary(LongWidth::Lp64, plain).unwrap();
            assert_eq!(
                stream.len() - case.stream.len(),
                if case.reads.iter().any(|r| r.0 == 4) {
                    4
                } else {
                    0
                }
            );
            let again = [
                read(family, &readable).unwrap(),
                FunctionLaw::read_binary(family, &stream, LongWidth::Lp64).unwrap(),
            ];
            for law in &again {
                assert_eq!(
                    law.write_json("fun", QUIRKS).unwrap().replace("-0,", "0,"),
                    case.text.replace("-0,", "0,")
                );
            }
            texts += 1;

            // What the compiled archives read: everything but the classes below.
            for (what, outcome) in &case.reads {
                let own = *what < 3 && case.reads.iter().any(|r| r.0 == 3);
                let refused = own
                    || name == "sinestep"
                    || name.starts_with("bspline")
                    || name.starts_with("rotation-squad");
                assert_eq!(*outcome != "ok", refused, "{name}: {outcome}");
                compiled_reads += usize::from(!refused);
            }

            let curve = with_knots(name).map(FunctionLaw::Rotation);
            if let Some(curve) = &curve {
                // The knots would be lost.
                let class = curve.class().name;
                for result in [
                    curve.write_json("fun", plain).map(|_| ()),
                    curve.write_binary(LongWidth::Lp64, plain).map(|_| ()),
                ] {
                    assert_eq!(
                        result.unwrap_err(),
                        format!("the archive of a {class} does not hold its knots")
                    );
                }
                assert!(curve.write_json("fun", QUIRKS).is_ok());
            }
            let sampled: Vec<_> = match &curve {
                Some(curve) => vec![curve],
                None => again.iter().chain([&law, &from_text]).collect(),
            };
            for (_, x, values) in &case.samples {
                for law in &sampled {
                    let ours = law.sample(*x, true);
                    assert_eq!(ours.len(), values.len());
                    for (k, (a, b)) in ours.iter().zip(values).enumerate() {
                        let error = (a - b).abs() / b.abs().max(1.);
                        assert!(
                            error <= bound(&case, k),
                            "{table} {name} at {x}, column {k}: {a} vs {b}"
                        );
                        let curve = usize::from(bound(&case, k) > 1e-12);
                        worst[curve] = worst[curve].max(error);
                    }
                }
                samples += 1;
            }

            for (from, to, message) in &case.refused {
                let refusal = read(family, &case.text.replace(from.as_str(), to)).unwrap_err();
                // The compiled class asks for a version that its archive does not have
                // before it comes to the damaged member.
                let expected = match (message.contains("_version_"), from.contains("ampl")) {
                    (false, _) => message,
                    (true, false) => "Cannot find 'm_y0'",
                    (true, true) => "Invalid number after 'm_ampl'",
                };
                assert_eq!(refusal, expected, "{name} {from} {to}");
            }
        }
    }
    classes.sort_unstable();
    classes.dedup();
    let table: Vec<_> = FUNCTION_CLASSES.iter().map(|c| c.name).collect();
    assert_eq!(classes, table);
    println!("{texts} archives, {samples} samples, {compiled_reads} compiled reads: {worst:?}");
    assert_eq!((texts, compiled_reads), (78, 144));
}

#[test]
fn shared_operands_and_getters_come_back() {
    let find = |table: usize, name: &str| {
        let (_, family, text, count) = TABLES[table];
        let all = cases(text, count);
        read(family, &all.iter().find(|c| c.name == name).unwrap().text).unwrap()
    };
    let operand = |law: &SharedLaw, second: bool| match law.law() {
        ScalarLaw::Operator(f) if second => f.second_operand().unwrap().clone(),
        ScalarLaw::Operator(f) => f.first_operand().clone(),
        _ => panic!("no operator"),
    };
    // The product twice, of one ramp twice.
    let FunctionLaw::Scalar(sum) = find(1, "operator-shared") else {
        panic!()
    };
    let product = operand(&sum, false);
    assert!(product.shares(&operand(&sum, true)));
    assert!(operand(&product, false).shares(&operand(&product, true)));

    let FunctionLaw::Position(mut line) = find(2, "position-line") else {
        panic!()
    };
    let segment = SegmentLine::new(Vec3::new(1., 2., 3.), Vec3::new(-1., 0.5, 4.));
    assert_eq!(line.line(), Some(&segment));
    let space = line.space_function().unwrap();
    assert_eq!(space.law().class().name, "ChFunctionSine");
    let at = |law: &PositionLaw| law.evaluate(0.3, false).unwrap().position;
    let before = at(&line);
    line.update(0.3); // ChFunctionPosition::Update does nothing
    assert_eq!(at(&line), before);
    let FunctionLaw::Position(xyz) = find(2, "position-xyz") else {
        panic!()
    };
    assert!(xyz.line().is_none() && xyz.space_function().is_none());

    let FunctionLaw::Rotation(mut abc) = find(3, "rotation-abc-zyx") else {
        panic!()
    };
    let names = [
        abc.function_angle_a(),
        abc.function_angle_b(),
        abc.function_angle_c(),
    ]
    .map(|f| f.unwrap().law().class().name);
    assert_eq!(
        names,
        ["ChFunctionSine", "ChFunctionRamp", "ChFunctionPoly"]
    );
    assert_eq!(
        abc.rotation_representation(),
        Some(AngleSequence::CardanZyx)
    );
    let before = abc.evaluate(0.3).unwrap().rotation;
    abc.update(0.3); // ChFunctionRotation::Update does nothing
    assert_eq!(abc.evaluate(0.3).unwrap().rotation, before);
    assert!(abc.function_angle().is_none() && abc.space_function().is_none());

    let FunctionLaw::Rotation(axis) = find(3, "rotation-axis") else {
        panic!()
    };
    let angle = axis.function_angle().unwrap();
    assert_eq!(angle.law().class().name, "ChFunctionSine");
    assert!(axis.function_angle_a().is_none() && axis.rotation_representation().is_none());
    for name in ["rotation-bspline-closed", "rotation-squad-closed"] {
        let FunctionLaw::Rotation(curve) = find(3, name) else {
            panic!()
        };
        assert_eq!(curve.space_function().unwrap().value(0.5), 0.3125);
    }
}

#[test]
fn a_line_with_the_documented_acceleration() {
    // x(t) = (1 - t²) a + t² b, so that x'' = 2 (b - a); the compiled class gives another
    // acceleration (position_law.rs).
    let square = PolyFunction::new(&[0., 0., 1.]).unwrap();
    let law = FunctionLaw::Position(PositionLaw::Line {
        line: SegmentLine::new(Vec3::new(1., 2., 3.), Vec3::new(-1., 0.5, 4.)),
        space: SharedLaw::new(ScalarLaw::Poly(square)).unwrap(),
    });
    let acceleration = law.sample(0.5, false)[6..].to_vec();
    for (a, b) in acceleration.iter().zip([-4., -3., 2.]) {
        assert!((a - b).abs() < 1e-7, "{a}");
    }
    let compiled = law.sample(0.5, true)[6..].to_vec();
    assert!((compiled[0] - acceleration[0]).abs() > 1e-3);
}

fn constant(value: f64) -> SharedLaw {
    SharedLaw::new(ScalarLaw::Const(ConstFunction::new(value).unwrap())).unwrap()
}

fn mirror(operand: SharedLaw) -> Result<SharedLaw, String> {
    SharedLaw::new(ScalarLaw::Operator(OperatorFunction::new(
        Operator::Mirror { axis: 1. },
        operand,
        None,
    )))
}

fn sum(first: SharedLaw, second: SharedLaw) -> Result<SharedLaw, String> {
    SharedLaw::new(ScalarLaw::Operator(OperatorFunction::new(
        Operator::Add,
        first,
        Some(second),
    )))
}

#[test]
fn graphs_are_limited_in_depth_and_work() {
    let mut law = constant(2.5);
    for _ in 1..MAX_LAW_DEPTH {
        law = mirror(law).unwrap();
    }
    assert!(mirror(law.clone()).unwrap_err().contains("deeper"));
    assert_eq!(law.value(0.25), 2.5);
    // The deepest graph is written and read back in both forms.
    let law = FunctionLaw::Scalar(law);
    let options = FunctionArchiveOptions::default();
    let text = law.write_json("fun", options).unwrap();
    let stream = law.write_binary(LongWidth::Llp64, options).unwrap();
    let back = read(Family::Scalar, &text).unwrap();
    assert_eq!(back.write_json("fun", options).unwrap(), text);
    let back = FunctionLaw::read_binary(Family::Scalar, &stream, LongWidth::Llp64).unwrap();
    assert_eq!(back.write_json("fun", options).unwrap(), text);

    // Each level that holds the one below twice doubles the evaluations: 15 (2^17 - 1)
    // are below 2^20 and 15 (2^17 + ...) of the next level are not.
    let mut law = constant(0.5);
    for _ in 0..15 {
        law = sum(law.clone(), law).unwrap();
    }
    assert!(sum(law.clone(), law.clone())
        .unwrap_err()
        .contains("evaluations"));
    assert_eq!(law.value(0.), 16384.);
}

/// A sum over `count` integrals of `samples` values each. All share one integrand, a sum
/// of itself over 12 levels: the document stays small while each table asks for many
/// evaluations.
fn integrals(count: usize, samples: usize) -> String {
    let mut id = 0;
    let mut open = |class: &str| {
        id += 1;
        (id, format!("{{\"_type\":\"{class}\",\"_object_ID\":{id},"))
    };
    let mut cost = String::from("null");
    for level in 0..13 {
        let (own, head) = open(["ChFunctionOperator", "ChFunctionConst"][usize::from(level == 0)]);
        cost = match level {
            0 => format!("{head}\"m_constant\":1}}"),
            _ => {
                let below = own - 1;
                format!(
                    "{head}\"m_first_fun\":{cost},\
                     \"m_second_fun\":{{\"_type\":\"\",\"_reference_ID\":{below}}},\
                     \"operation_type\":\"ADD\"}}"
                )
            }
        };
    }
    let mut law = String::new();
    for k in 0..count {
        let (_, head) = open("ChFunctionIntegral");
        let integrand = match k {
            0 => cost.clone(),
            _ => "{\"_type\":\"\",\"_reference_ID\":13}".into(),
        };
        let table = format!(
            "{head}\"m_integrand_fun\":{integrand},\"m_integration_order\":1,\"m_offset\":0,\
             \"m_x_start\":0,\"m_x_end\":1,\"m_num_samples\":{samples}}}"
        );
        law = match k {
            0 => table,
            _ => {
                let (_, head) = open("ChFunctionOperator");
                format!(
                    "{head}\"m_first_fun\":{law},\"m_second_fun\":{table},\"operation_type\":\"ADD\"}}"
                )
            }
        };
    }
    format!("{{\"fun\":{law}}}")
}

#[test]
fn the_tables_of_all_integrals_share_one_work_limit() {
    let read =
        |count, samples| FunctionLaw::from_members(Family::Scalar, &integrals(count, samples));
    // One evaluation of the integrand is 2^13 - 1 of laws, and a table takes two of them
    // for each value.
    let most = (MAX_TABLE_WORK / 2 / 8191) as usize;
    assert_eq!(most, 1024);
    let limit = format!("the tables of the integrals take more than {MAX_TABLE_WORK} evaluations");
    assert!(read(1, most).is_ok());
    assert_eq!(read(1, most + 1).unwrap_err(), limit);
    assert!(read(4, most / 4).is_ok());
    assert_eq!(read(4, most / 4 + 1).unwrap_err(), limit);
}

/// The text from `at` to the next quote.
fn tag_name(text: &str, at: usize) -> &str {
    text[at..].split('"').next().unwrap()
}

#[test]
fn damaged_archives_are_refused() {
    let (_, family, text, count) = TABLES[1];
    let graphs = cases(text, count);
    let case = |name: &str| graphs.iter().find(|c| c.name == name).unwrap();
    let change = |text: &str, from: &str, to: &str| {
        assert!(text.contains(from), "{from}");
        read(family, &text.replacen(from, to, 1)).unwrap_err()
    };
    let mirror = &case("mirror").text;
    let integral = &case("integral").text;
    // A function that is its own operand: the id of the outer object is a reference.
    let from = mirror.find("\"_object_ID\"\t: 1000000002").unwrap();
    let own = format!(
        "{}\"_reference_ID\"\t: 1000000001{}",
        &mirror[..from],
        &mirror[from + "\"_object_ID\"\t: 1000000002".len()..]
    );
    assert_eq!(
        read(family, &own).unwrap_err(),
        "a function is its own operand"
    );
    assert_eq!(
        change(mirror, "ChFunctionPoly\"", "ChFunctionPositionLine\""),
        "Cannot find '_version_N6chrono18ChFunctionPositionE'"
    );
    assert_eq!(
        change(
            mirror,
            "\"_version_ChFunctionMirror\"\t: 0",
            "\"_version_ChFunctionMirror\"\t: 1"
        ),
        "the archive has another version of ChFunctionMirror"
    );
    assert_eq!(
        change(
            integral,
            "\"m_num_samples\"\t: ",
            "\"m_num_samples\"\t: 4000000000, \"rest\"\t: "
        ),
        "the integrals hold more than 1000000 values"
    );
    assert_eq!(
        read(Family::Rotation, mirror).unwrap_err(),
        "a ChFunctionMirror is no ChFunctionRotation"
    );
    // The compiled class keeps the order of an integral and does not use it.
    let order = |k: i32| format!("\"m_integration_order\"\t: {k}");
    let third = integral.replacen(&order(1), &order(3), 1);
    assert_ne!(&third, integral);
    let kept = read(family, &third).unwrap();
    assert_eq!(kept.write_json("fun", QUIRKS).unwrap(), third);
    assert_eq!(
        kept.sample(0.5, false),
        read(family, integral).unwrap().sample(0.5, false)
    );
    // Neither a stream cut anywhere nor one with a byte more is a function.
    let stream = &case("repeat").stream;
    for end in 0..stream.len() {
        assert!(FunctionLaw::read_binary(family, &stream[..end], LongWidth::Lp64).is_err());
    }
    let longer: Vec<u8> = stream.iter().copied().chain([0]).collect();
    assert_eq!(
        FunctionLaw::read_binary(family, &longer, LongWidth::Lp64).unwrap_err(),
        "1 bytes follow the function"
    );

    // A class that is not registered, as the held object and as an operand.
    for (table, family, name) in [
        (0, Family::Scalar, "sine-default"),
        (2, Family::Position, "position-setpoint-default"),
        (3, Family::Rotation, "rotation-abc-default"),
        // The line and its space function.
        (2, Family::Position, "position-line-default"),
    ] {
        let all = cases(TABLES[table].2, TABLES[table].3);
        let text = &all.iter().find(|c| c.name == name).unwrap().text;
        for (k, (at, tag)) in text.match_indices("\"_type\"\t: \"").enumerate() {
            let unknown = format!("{}{tag}NoSuch{}", &text[..at], &text[at + tag.len()..]);
            let refusal = read(family, &unknown).unwrap_err();
            let class = tag_name(&unknown, at + tag.len());
            assert_eq!(
                refusal,
                format!("Cannot call CallConstructorDefault(). Class {class} not registered, and is without default constructor."),
                "{name} {k}"
            );
        }
    }

    // SetClosed(true) appends copies of the first rotations: a closed curve without them.
    let curves = cases(TABLES[3].2, TABLES[3].3);
    for name in ["rotation-bspline", "rotation-squad"] {
        let text = &curves.iter().find(|c| c.name == name).unwrap().text;
        let open = "\"closed\"\t: false";
        assert!(text.contains(open));
        let refusal = read(
            Family::Rotation,
            &text.replacen(open, "\"closed\"\t: true", 1),
        )
        .unwrap_err();
        assert!(refusal.ends_with("cannot have these values"), "{refusal}");
    }

    // Values that the setters of the classes refuse.
    let laws = cases(TABLES[0].2, TABLES[0].3);
    for (name, from, to) in [
        (
            "fillet3",
            "\"m_width\"\t: ",
            "\"m_width\"\t: 0, \"rest\"\t: ",
        ),
        ("bspline", "\"m_n\"\t: ", "\"m_n\"\t: 8, \"rest\"\t: "),
        (
            "constjerk",
            "\"m_sign\"\t: ",
            "\"m_sign\"\t: 0, \"rest\"\t: ",
        ),
    ] {
        let text = &laws.iter().find(|c| c.name == name).unwrap().text;
        let refusal = change(text, from, to);
        assert!(
            refusal.ends_with("cannot have these values"),
            "{name}: {refusal}"
        );
    }
    let bspline = &laws.iter().find(|c| c.name == "bspline").unwrap().text;
    assert_eq!(
        change(
            bspline,
            "\"rows\"\t: ",
            "\"rows\"\t: 4000000000, \"rest\"\t: "
        ),
        "the rows and columns of 'm_cpoints' do not match its data"
    );
}

//! The archives of chrono/functions (crate::chrono_archive::FunctionLaw) for JavaScript.
use super::archive_model::{flag, from_hex, long_width, put};
use super::geometry::INPUT;
use crate::chrono_archive::{Family, FunctionArchiveOptions, FunctionLaw, RotationLaw};
use crate::chrono_serialization::model_json::MAX_JSON;
use crate::json::Value as Json;
use crate::rotation::AngleSequence;

fn family(input: &Json) -> Result<Family, String> {
    let name = input.get("family").and_then(Json::as_str);
    Family::ALL
        .into_iter()
        .find(|f| Some(f.name()) == name)
        .ok_or_else(|| "family is ChFunction, ChFunctionPosition or ChFunctionRotation".into())
}

fn text<'a>(input: &'a Json, key: &str) -> Option<&'a str> {
    input.get(key).and_then(Json::as_str)
}

fn load(input: &Json) -> Result<FunctionLaw, String> {
    let family = family(input)?;
    if let Some(members) = text(input, "members") {
        FunctionLaw::from_members(family, members)
    } else if let Some(json) = text(input, "json") {
        FunctionLaw::read_json(family, text(input, "name").unwrap_or("fun"), json)
    } else {
        let bytes = text(input, "bytes")
            .and_then(from_hex)
            .ok_or("no archive")?;
        FunctionLaw::read_binary(family, &bytes, long_width(input, "longBytes")?)
    }
}

fn describe(law: &FunctionLaw) -> String {
    let member = |name: &str| Json::Str(name.into());
    let mut out = vec![
        ("class", member(law.class().name)),
        ("family", member(law.family().name())),
        (
            "functions",
            Json::Array(
                law.class()
                    .members()
                    .filter(|m| law.function(m).is_some())
                    .map(member)
                    .collect(),
            ),
        ),
    ];
    if let FunctionLaw::Position(p) = law {
        if let Some(line) = p.line() {
            let point = |v: crate::math::Vec3| {
                Json::Array([v.x, v.y, v.z].into_iter().map(Json::Float).collect())
            };
            let line = Json::object(vec![
                ("start", point(line.start)),
                ("end", point(line.end)),
                ("closed", Json::Bool(line.closed)),
            ]);
            out.push(("line", line));
        }
    }
    if let FunctionLaw::Rotation(r) = law {
        if let Some(sequence) = RotationLaw::rotation_representation(r) {
            out.push((
                "representation",
                member(match sequence {
                    AngleSequence::EulerZxz => "EULER_ANGLES_ZXZ",
                    AngleSequence::CardanZxy => "CARDAN_ANGLES_ZXY",
                    AngleSequence::CardanZyx => "CARDAN_ANGLES_ZYX",
                    AngleSequence::CardanXyz => "CARDAN_ANGLES_XYZ",
                }),
            ));
        }
    }
    Json::object(out).to_text()
}

fn run(kind: u32, input: &Json) -> Result<Vec<u8>, String> {
    let mut law = load(input)?;
    let options = FunctionArchiveOptions {
        short_numbers: !flag(input, "fullPrecision", true)?,
        compiled_quirks: flag(input, "compiledQuirks", false)?,
    };
    if let Some(member) = text(input, "function") {
        let function = law.function(member);
        law = FunctionLaw::Scalar(
            function.ok_or_else(|| format!("{} has no function {member}", law.class().name))?,
        );
    }
    match kind {
        0 => Ok(describe(&law).into_bytes()),
        1 => law
            .write_json(text(input, "outName").unwrap_or("fun"), options)
            .map(String::into_bytes),
        2 => law.write_binary(long_width(input, "outLongBytes")?, options),
        3 => {
            let xs = input
                .get("xs")
                .and_then(Json::as_array)
                .and_then(|a| a.iter().map(Json::as_f64).collect::<Option<Vec<_>>>())
                .ok_or("xs is a list of numbers")?;
            let samples = law.samples(&xs, options.compiled_quirks)?;
            Ok(samples.iter().flat_map(|x| x.to_le_bytes()).collect())
        }
        _ => Err("no such request".into()),
    }
}

/// One law of chrono/functions. The input buffer holds a JSON object of at most 4 MiB:
/// `family` (the base class), and the law as `json` (ChArchiveOutJSON text of the pointer
/// `name`, "fun" if absent), `bytes` (a ChArchiveOutBinary stream in hexadecimal, with
/// `longBytes`) or `members` ([FunctionLaw::from_members]); `function` takes the law that
/// the member of this name holds instead. `kind` 0: the class, base class, pointers to
/// functions, line and angle set as JSON; 1: the ChArchiveOutJSON text (`outName`,
/// `fullPrecision`, `compiledQuirks`); 2: the ChArchiveOutBinary stream (`outLongBytes`); 3: the samples at
/// `xs` as little-endian doubles. The byte buffer then holds the result; returns its byte
/// count, or minus the length of the error text.
#[no_mangle]
pub extern "C" fn function_archive_run(kind: u32) -> isize {
    let input = INPUT.with_borrow(|b| {
        (b.len() <= MAX_JSON)
            .then(|| std::str::from_utf8(b).ok().and_then(Json::parse))
            .flatten()
    });
    let result = match input {
        None => Err("input is not JSON of at most 4 MiB".to_owned()),
        Some(j) => run(kind, &j),
    };
    match result {
        Ok(bytes) => put(bytes) as isize,
        Err(e) => -(put(e.into_bytes()) as isize),
    }
}

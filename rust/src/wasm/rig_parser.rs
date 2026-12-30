//! `ChParserWheelRigYAML`: one parser with its test rig per Wasm instance (`mbs_yaml::rig`). Text goes through the input
//! buffer with NUL between fields, numbers through the number buffer. A call that can be refused returns minus the length of
//! the message, which the input buffer then holds.
use super::chassis::read_parts;
use super::geometry::{DATA, INPUT};
use super::yaml_parser::{give, texts};
use crate::mbs_yaml::rig::WheelRigParser;
use crate::mbs_yaml::vehicle::{RigOptions, WheelRigDescription};
use crate::wheel::WheelAssembly;
use std::cell::RefCell;
use std::collections::BTreeMap;

/// Longest text of all files together, in bytes.
const MAX_TEXT: usize = 8 << 20;
/// Most files of one parser.
const MAX_FILES: usize = 256;

struct Loaded {
    parser: WheelRigParser,
    /// The files of the caller by their names.
    files: BTreeMap<String, String>,
}

thread_local! {
    static LOADED: RefCell<Option<Loaded>> = const { RefCell::new(None) };
}

/// The base class of the parser, for the exports of `yaml_parser`.
pub(super) fn with_base<T>(f: impl FnOnce(&mut crate::mbs_yaml::ParserYaml) -> T) -> Option<T> {
    LOADED.with_borrow_mut(|l| Some(f(l.as_mut()?.parser.parser_mut())))
}

pub(super) fn answer(result: Result<usize, String>) -> isize {
    match result {
        Ok(value) => value as isize,
        Err(message) => -give(message.into_bytes()).max(1),
    }
}

fn call(f: impl FnOnce(&mut Loaded) -> Result<usize, String>) -> isize {
    answer(LOADED.with_borrow_mut(|l| f(l.as_mut().ok_or("no parser is loaded")?)))
}

/// The files of the input buffer, `reference NUL wrapper`, then `NUL name NUL text` for each other file: `reference` is the
/// folder of the wrapper file. A file exists when it has a text. Returns what `make` gives for (wrapper, reader, reference,
/// existence of a file), and the files.
pub(super) fn read_scene<T>(
    make: impl FnOnce(
        &str,
        &dyn Fn(&str) -> Option<String>,
        &str,
        &dyn Fn(&str) -> bool,
    ) -> Result<T, String>,
) -> Result<(T, BTreeMap<String, String>), String> {
    INPUT.with_borrow(|input| {
        let text = (input.len() <= MAX_TEXT).then_some(input);
        let text = text.and_then(|b| std::str::from_utf8(b).ok());
        let mut fields = text.ok_or("the input is not text or too long")?.split('\0');
        let reference = fields.next().unwrap_or_default();
        let wrapper = fields.next().ok_or("the wrapper file is missing")?;
        let files = read_parts(fields).filter(|f| f.len() <= MAX_FILES);
        let files = files.ok_or("the files are not pairs of a name and a text")?;
        let read = |name: &str| files.get(name).map(|t| (*t).to_owned());
        let exists = |name: &str| files.contains_key(name);
        let made = make(wrapper, &read, reference, &exists)?;
        let own = |(name, text): (&str, &str)| (name.to_owned(), text.to_owned());
        Ok((made, files.into_iter().map(own).collect()))
    })
}

/// `ChParserWheelRigYAML(file)` and `CreateSystem` of the files of [read_scene]. Returns 0; a refusal keeps the parser
/// of before.
#[no_mangle]
pub extern "C" fn rig_parser_load(compiled_quirks: bool) -> isize {
    let made = read_scene(|wrapper, read, reference, exists| {
        let d = WheelRigDescription::load_with(
            wrapper,
            read,
            reference,
            exists,
            RigOptions {
                compiled_quirks,
                ..RigOptions::default()
            },
        );
        let d = d.map_err(|e| e.to_string())?;
        WheelRigParser::new(d, compiled_quirks).map_err(|e| e.to_string())
    });
    answer(made.map(|(parser, files)| {
        LOADED.set(Some(Loaded { parser, files }));
        0
    }))
}

/// The number buffer: `OutputEnabled`, `PlotsEnabled`, `IsCustomAssembly`, whether there is a rig, `GetRigStep` (s), the
/// time (s) and `PatchEndReached` of the rig. The input buffer: the name of the assembly, then the pairs of its parameters.
/// Returns the length of that text.
#[no_mangle]
pub extern "C" fn rig_parser_info() -> isize {
    call(|l| {
        let p = &l.parser;
        let flag = |b: bool| f64::from(u8::from(b));
        let rig = p.rig();
        let end = rig.and_then(|m| Some(m.rig().patch_end_reached(m.hub()?.pos.x)));
        DATA.set(vec![
            flag(p.output_enabled()),
            flag(p.plots_enabled()),
            flag(p.description.custom),
            flag(rig.is_some()),
            p.rig_step(),
            rig.map_or(0., |m| m.system().time()),
            flag(end == Some(true)),
        ]);
        let mut text = p.description.assembly.clone();
        for (key, value) in &p.description.parameters {
            text.push('\0');
            text.push_str(key);
            text.push('\0');
            text.push_str(value);
        }
        Ok(give(text.into_bytes()) as usize)
    })
}

/// `RegisterWheelAssembly` of a factory whose assembly the caller already made: `name NUL wheel NUL tire NUL suspension NUL mesh`
/// with the texts of the JSON files and of the OBJ mesh of a rigid tire; the last two can be empty. Returns 0.
#[no_mangle]
pub extern "C" fn rig_parser_register() -> isize {
    call(|l| {
        let texts = texts::<5>(MAX_TEXT).ok_or("the input is not five texts or too long")?;
        let [name, wheel, tire, suspension, mesh] = texts;
        let suspension = (!suspension.is_empty()).then_some(suspension);
        let file = |_: &str| (!mesh.is_empty()).then(|| mesh.clone());
        let quirks = l.parser.compiled_quirks();
        let made = WheelAssembly::from_json(&wheel, &tire, suspension.as_deref(), file, quirks);
        let made = made.ok_or("the factory made no valid assembly")?;
        let factory = Box::new(move |_: &[(String, String)]| Some(made.clone()));
        match l.parser.register_wheel_assembly(&name, factory) {
            true => Ok(0),
            false => Err("too many factories".to_owned()),
        }
    })
}

/// `CreateRig` with the files of [rig_parser_load]. Returns 0; a refusal keeps the rig of before.
#[no_mangle]
pub extern "C" fn rig_parser_create() -> isize {
    call(|l| {
        let read = |name: &str| l.files.get(name).cloned();
        l.parser.create_rig(&read).map_err(|e| e.to_string())?;
        Ok(0)
    })
}

/// `ChWheelTestRig::Advance(step)` of the rig: bit 0 the drop ended, bit 1 the measurements started.
#[no_mangle]
pub extern "C" fn rig_parser_advance(step: f64) -> isize {
    call(|l| {
        let rig = l.parser.rig_mut().ok_or("there is no rig")?;
        let e = rig.advance(step).ok_or("the step failed")?;
        Ok(usize::from(e.drop_done) | usize::from(e.output_enabled) << 1)
    })
}

/// The state of the rig in the number buffer, as `wheel_rig_model_state` gives it. Returns the count.
#[no_mangle]
pub extern "C" fn rig_parser_state() -> isize {
    call(|l| {
        let rig = l.parser.rig().ok_or("there is no rig")?;
        let state = super::wheel_rig::state(rig).ok_or("the rig has no state")?;
        let size = state.len();
        DATA.set(state);
        Ok(size)
    })
}

/// Initial SPH bounds, marker counts and fluid time for the current CRM rig.
#[no_mangle]
pub extern "C" fn rig_parser_crm() -> isize {
    call(|l| {
        let rig = l.parser.rig().ok_or("there is no rig")?;
        let Some(patch) = rig.crm_patch() else {
            return Ok(0);
        };
        let bounds = rig.terrain_sph_bounds().ok_or("missing CRM bounds")?;
        let fluid = patch.fluid();
        let markers = fluid.num_body_markers(0).ok_or("missing CRM spindle")?;
        DATA.set(vec![
            bounds.min.x,
            bounds.min.y,
            bounds.min.z,
            bounds.max.x,
            bounds.max.y,
            bounds.max.z,
            fluid.num_fluid() as f64,
            fluid.num_wall() as f64,
            markers as f64,
            fluid.time(),
        ]);
        Ok(10)
    })
}

/// `WriteOutput(frame, time)`: 1, or 0 without a rig.
#[no_mangle]
pub extern "C" fn rig_parser_write_output(frame: i32, time: f64) -> isize {
    call(|l| {
        let written = l.parser.write_output(frame, time);
        written.map(usize::from).map_err(|e| e.to_string())
    })
}

/// `GeneratePlots`: the number of warnings in decimal, then each warning, and the file, the command, the Windows command and the
/// script of each plot, with NUL between them. Returns the length of the text.
#[no_mangle]
pub extern "C" fn rig_parser_plots() -> isize {
    call(|l| {
        let p = l.parser.generate_plots().map_err(|e| e.to_string())?;
        let mut fields = vec![p.warnings.len().to_string()];
        fields.extend(p.warnings);
        for run in p.plots {
            fields.extend([run.file, run.command, run.windows_command, run.script]);
        }
        Ok(give(fields.join("\0").into_bytes()) as usize)
    })
}

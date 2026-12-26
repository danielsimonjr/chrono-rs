//! The ChParserYAML part of one YAML parser per Wasm instance (`mbs_yaml::parser`). Text goes
//! through the input buffer, with NUL between fields.
use super::geometry::{DATA, INPUT};
use crate::chrono_io::output::{OutputFormat, OutputMode};
use crate::mbs_yaml::build::sample_function;
use crate::mbs_yaml::parser::{ParserYaml, RenderFrame, MAX_NAME};
use std::cell::RefCell;

/// Longest document, in bytes.
const MAX_TEXT: usize = 4 << 20;

thread_local! {
    pub(super) static PARSER: RefCell<Option<ParserYaml>> = const { RefCell::new(None) };
}

pub(super) fn give(bytes: Vec<u8>) -> isize {
    let size = bytes.len() as isize;
    INPUT.set(bytes);
    size
}

/// The fields of an input of at most `limit` bytes.
pub(super) fn texts<const N: usize>(limit: usize) -> Option<[String; N]> {
    INPUT.with_borrow(|input| {
        if input.len() > limit {
            return None;
        }
        let text = std::str::from_utf8(input).ok()?;
        let fields: Vec<String> = text.split('\0').map(str::to_owned).collect();
        fields.try_into().ok()
    })
}

/// `ChParserYAML::LoadSimData` of the document `label NUL text`. Returns 1, or minus the length
/// of the refusal in the input buffer; a refusal keeps the parser of before.
#[no_mangle]
pub extern "C" fn yaml_parser_load(compiled_quirks: bool) -> isize {
    let Some([label, text]) = texts(MAX_TEXT) else {
        return -give(b"the input is not text or too long".to_vec());
    };
    match ParserYaml::load(&label, &text, compiled_quirks) {
        Ok(parser) => {
            PARSER.set(Some(parser));
            1
        }
        Err(e) => -give(e.to_string().into_bytes()),
    }
}

/// The settings in the number buffer (see `yamlParserSettings` of rust/web/chrono.mjs) and the
/// model name, the image type and the output and image directories in the input buffer. Returns
/// the length of the text, or 0 without a parser.
#[no_mangle]
pub extern "C" fn yaml_parser_settings() -> isize {
    with(0, |p| {
        let flag = |b: bool| f64::from(u8::from(b));
        let (v, a) = (&p.visual, &p.frame_acceleration);
        let direction = a.as_ref().map_or(crate::math::Vec3::X, |a| a.direction);
        let [output, render] = p.frames();
        let mut out = vec![
            match p.format() {
                OutputFormat::Ascii => 0.,
                OutputFormat::Hdf5 => 1.,
                OutputFormat::None => 2.,
            },
            flag(p.mode() == OutputMode::Series),
            p.output.fps,
            flag(v.render),
            v.render_fps,
            flag(v.camera_vertical == 'Y'),
            flag(v.enable_shadows),
            flag(v.write_images),
            flag(p.verbose()),
            flag(a.is_some()),
            f64::from(output),
            f64::from(render),
        ];
        for v in [v.camera_location, v.camera_target, direction] {
            out.extend([v.x, v.y, v.z]);
        }
        DATA.set(out);
        give(
            [&p.name, &v.image_type, p.output_dir(), p.image_dir()]
                .join("\0")
                .into_bytes(),
        )
    })
}

/// Use the parser of [`yaml_parser_load`], or else the base class of that of `mbs_parser_load`, `rig_parser_load`,
/// `vehicle_parser_load` or `fluid_parser_load`.
fn with<T>(none: T, f: impl FnOnce(&mut ParserYaml) -> T) -> T {
    let mut f = Some(f);
    let mut use_it = |p: &mut ParserYaml| f.take().map(|f| f(p));
    PARSER
        .with_borrow_mut(|p| p.as_mut().and_then(&mut use_it))
        .or_else(|| super::mbs_parser::with_base(&mut use_it).flatten())
        .or_else(|| super::rig_parser::with_base(&mut use_it).flatten())
        .or_else(|| super::vehicle_parser::with_base(&mut use_it).flatten())
        .or_else(|| super::fluid_parser::with_base(&mut use_it).flatten())
        .unwrap_or(none)
}

/// `SetVerbose`.
#[no_mangle]
pub extern "C" fn yaml_parser_set_verbose(verbose: bool) -> bool {
    with(false, |p| {
        p.set_verbose(verbose);
        true
    })
}

/// `SetOutputDir` of the directory in the input buffer, with the answer whether it exists.
/// The result is the length of `image directory to create NUL terminal text`, or minus the length
/// of the refusal.
#[no_mangle]
pub extern "C" fn yaml_parser_set_output_dir(is_directory: bool) -> isize {
    let Some([dir]) = texts(MAX_NAME) else {
        return -give(b"the directory name is not text or too long".to_vec());
    };
    with(0, |p| match p.set_output_dir(&dir, |_| is_directory) {
        Ok(d) => give(format!("{}\0{}", d.create.unwrap_or_default(), d.text).into_bytes()),
        Err(e) => -give(e.to_string().into_bytes()),
    })
}

/// `PrintOutputFileName` of `label NUL stem`, or with `info` `PrintOutputFileInfo`. The length of
/// the text, 0 for none, or -1 for a bad input.
#[no_mangle]
pub extern "C" fn yaml_parser_file_text(info: bool) -> isize {
    if info {
        return with(-1, |p| give(p.print_output_file_info().into_bytes()));
    }
    let Some([label, stem]) = texts(2 * MAX_NAME) else {
        return -1;
    };
    with(-1, |p| {
        give(p.print_output_file_name(&label, &stem).into_bytes())
    })
}

/// `ChParserYAML::WriteOutput`: open the output database. False without output.
#[no_mangle]
pub extern "C" fn yaml_parser_write_output() -> bool {
    with(false, ParserYaml::open_output)
}

/// `Output(time)` of the base class: the frame that was written, or -1 when none is due.
#[no_mangle]
pub extern "C" fn yaml_parser_output(time: f64) -> i32 {
    with(-1, |p| match p.output_due(time) {
        Some(frame) => {
            p.open_output();
            p.output_done();
            frame
        }
        None => -1,
    })
}

/// `Render(vis, time)`, with the answer of `Run`: -1 stop, 0 wait, 1 draw a frame, or one more
/// than the length of the image file name to write after the frame.
#[no_mangle]
pub extern "C" fn yaml_parser_render(running: bool, time: f64) -> isize {
    with(-1, |p| match p.render(running, time) {
        RenderFrame::Stop => -1,
        RenderFrame::Wait => 0,
        RenderFrame::Draw(None) => 1,
        RenderFrame::Draw(Some(name)) => 1 + give(name.into_bytes()),
    })
}

/// [ParserYaml::set_frames].
#[no_mangle]
pub extern "C" fn yaml_parser_set_frames(output: i32, render: i32) -> bool {
    with(false, |p| p.set_frames([output, render]))
}

/// `GetFrameAcceleration` at `time` (s), in m/s^2; NaN without one.
#[no_mangle]
pub extern "C" fn yaml_parser_frame_acceleration(time: f64) -> f64 {
    with(f64::NAN, |p| {
        p.frame_acceleration
            .as_ref()
            .and_then(|a| sample_function(&a.function, time))
            .map_or(f64::NAN, |v| v[0])
    })
}

/// The output file as `name NUL contents`: its length, 0 before the first write, or -1 when the
/// contents pass a limit of the writer.
#[no_mangle]
pub extern "C" fn yaml_parser_output_file() -> isize {
    with(0, |p| output_file(p))
}

pub(super) fn output_file(p: &ParserYaml) -> isize {
    match p.output_file() {
        Ok(Some((name, contents))) => {
            let mut bytes = name.into_bytes();
            bytes.push(0);
            bytes.extend(contents);
            give(bytes)
        }
        Ok(None) => 0,
        Err(_) => -1,
    }
}

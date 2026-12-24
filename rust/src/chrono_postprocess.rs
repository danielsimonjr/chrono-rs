// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Script text of `chrono_postprocess`: [gnuplot] for ChGnuPlot, [`PostProcess`] for
//! ChPostProcessBase and [`OutputNames`] for the file names that ChPovRay
//! ([`crate::exchange_povray::PovRay`]) and ChBlender ([`crate::assets::BlenderExport`])
//! share. The Rust types build the text and return it with the path at which the C++
//! class writes it. They do not start a program or write files.
pub mod gnuplot;

/// postprocess::ChPostProcessBase: an exporter that reads a system and writes one script
/// for the whole run (`ExportScript`) and data files once per frame (`ExportData`).
///
/// The C++ base holds a `ChSystem*`. A Rust exporter holds the state it reads, as
/// [`PostProcess::System`]; the caller replaces it before each frame.
pub trait PostProcess {
    /// What the exporter reads (`ChSystem` in C++).
    type System;
    /// The files of `ExportScript`.
    type Script;
    /// The files of `ExportData`.
    type Data;
    /// `SetSystem`.
    fn set_system(&mut self, system: Self::System);
    /// `GetSystem`.
    fn system(&self) -> &Self::System;
    /// `ExportScript(filename)`: the script files of the system, or `None` for an invalid
    /// name or system, with the exporter unchanged.
    fn export_script(&mut self, filename: &str) -> Option<Self::Script>;
    /// `ExportData(filename)`: the data files of the current state, or `None` for an
    /// invalid name or system, with the exporter unchanged.
    fn export_data(&mut self, filename: &str) -> Option<Self::Data>;
}

/// The file names of ChPovRay and ChBlender: `SetBasePath`, `SetOutputScriptFile`,
/// `SetPictureFilebase`, `SetOutputDataFilebase` and `SetFramenumber`, with the
/// subdirectories `anim` and `output` of both classes.
///
/// Both classes document the picture default `pic` (`ChPovRay.h`, `ChBlender.h`) and set
/// `picture` in their constructors; both append `/` to the base path on each
/// `ExportScript` (`base_path = base_path + "/"`), so a second script goes to `base//`
/// and data exported before the first script to `baseoutput/`. By default a non-empty
/// base path is followed by one `/` and the picture default is `pic`; `compiled_quirks`
/// gives the compiled names.
#[derive(Clone, Debug, PartialEq)]
pub struct OutputNames {
    /// Subdirectory of the pictures (`pic_path`), `anim`.
    pub pic_path: String,
    /// Subdirectory of the data files (`out_path`), `output`.
    pub out_path: String,
    /// `SetPictureFilebase`; `None` is the default ([`Self::picture`]).
    pub picture: Option<String>,
    /// `SetOutputScriptFile`.
    pub script: String,
    /// `SetOutputDataFilebase`, default `state`.
    pub data: String,
    /// `SetFramenumber`: the number of the next `ExportData`, default 0.
    pub frame_number: u32,
    /// The compiled names (see the type).
    pub compiled_quirks: bool,
    base_path: String,
    /// The `base_path` member of the compiled class, which `ExportScript` extends.
    compiled_base: String,
}

impl OutputNames {
    /// The defaults of a class whose script is named `script` (`render_frames.pov` for
    /// ChPovRay, `exported` for ChBlender).
    pub fn new(script: &str) -> Self {
        Self {
            pic_path: "anim".into(),
            out_path: "output".into(),
            picture: None,
            script: script.into(),
            data: "state".into(),
            frame_number: 0,
            compiled_quirks: false,
            base_path: String::new(),
            compiled_base: String::new(),
        }
    }

    /// `SetBasePath`: the directory that [`Self::file_name`] puts in front of each file.
    /// Rejects a path with a line break or a NUL character, with the names unchanged.
    pub fn set_base_path(&mut self, path: &str) -> Option<()> {
        if !valid_name(path) {
            return None;
        }
        self.base_path = path.into();
        self.compiled_base = path.into();
        Some(())
    }

    /// The path of `SetBasePath`.
    pub fn base_path(&self) -> &str {
        &self.base_path
    }

    /// `SetPictureFilebase`, or the documented default `pic` (`picture`, as the C++
    /// constructors set it, with `compiled_quirks`).
    pub fn picture(&self) -> &str {
        match &self.picture {
            Some(name) => name,
            None if self.compiled_quirks => "picture",
            None => "pic",
        }
    }

    /// The path at which the C++ classes open the file `name`: the base path, a `/` and
    /// the name, or the name alone without a base path. With `compiled_quirks` the base
    /// path as the compiled class extends it on each `ExportScript`.
    pub fn file_name(&self, name: &str) -> String {
        if self.compiled_quirks {
            format!("{}{name}", self.compiled_base)
        } else if self.base_path.is_empty() {
            name.into()
        } else {
            format!("{}/{name}", self.base_path)
        }
    }

    /// What `ExportScript` does to the names: the compiled class appends `/` to a
    /// non-empty base path.
    pub fn begin_script(&mut self) {
        if !self.compiled_base.is_empty() {
            self.compiled_base.push('/');
        }
    }

    /// The name that `ExportData()` passes to `ExportData(filename)`: `out_path`, `/`,
    /// the data name and the frame number in five digits.
    pub fn frame_name(&self) -> String {
        format!("{}/{}{:05}", self.out_path, self.data, self.frame_number)
    }

    /// The path of the ChBlender assets script: `<script>.assets.py` in the base path.
    pub fn blender_assets(&self) -> String {
        self.file_name(&format!("{}.assets.py", self.script))
    }

    /// The path of the ChBlender frame script of `ExportData()`: the frame name with
    /// `.py` in the base path (the `.dat` file has the same stem).
    pub fn blender_frame(&self) -> String {
        format!("{}.py", self.file_name(&self.frame_name()))
    }

    /// The picture path of the ini file of ChPovRay, `anim/<picture>`.
    pub fn picture_path(&self) -> String {
        format!("{}/{}", self.pic_path, self.picture())
    }

    /// The render path of ChBlender, `<dir>/<base>anim/<picture>_######`, where `dir` is
    /// the absolute working directory that the C++ class takes from the file system,
    /// with `\` turned into `/`.
    pub fn render_path(&self, dir: &str) -> String {
        let base = self.file_name(&self.pic_path);
        let path = if dir.is_empty() || base.starts_with('/') {
            base
        } else {
            format!("{dir}/{base}")
        };
        format!("{path}/{}_######", self.picture()).replace('\\', "/")
    }
}

/// A file name or path that a file list with one name per line can carry.
pub fn valid_name(name: &str) -> bool {
    !name.contains(['\n', '\r', '\0'])
}

/// Most bytes of a program of [names_from_program].
pub const MAX_NAMES_PROGRAM_BYTES: usize = 1 << 20;

/// Run the file naming of ChPovRay or ChBlender from a program, for hosts that cannot
/// hold an [`OutputNames`] value, such as the Wasm module. One instruction per line,
/// fields separated by commas: `class,povray|blender` (first line; the default script
/// name), `set,base_path|script_file|picture_file|data_file,name`, `set,frame,number`,
/// `set,quirks,0|1`, `dir,path` (the working directory of the render path), `script`
/// (`ExportScript()`) and `data` (`ExportData()`). Each `script` writes the line
/// `script,<path>` (`ChPovRay`: the main script; `ChBlender`: the assets script) and
/// `picture,<anim/picture>` (the ini picture of ChPovRay) or `render,<path>` (the render
/// path of ChBlender) and, for ChBlender, the line `data,<path>` of the frame script that
/// its `ExportScript` writes without advancing the frame number; each `data` writes `data,<path>` (without the extension for
/// ChPovRay, the `.py` script for ChBlender) and advances the frame number. Returns
/// `None` for a malformed line or more than [`MAX_NAMES_PROGRAM_BYTES`] bytes.
pub fn names_from_program(program: &str) -> Option<String> {
    use std::fmt::Write;
    if program.len() > MAX_NAMES_PROGRAM_BYTES {
        return None;
    }
    let mut blender = false;
    let mut names = OutputNames::new("render_frames.pov");
    let mut dir = String::new();
    let mut out = String::new();
    for (i, line) in program.lines().enumerate() {
        let f: Vec<&str> = line.split(',').collect();
        let text = |rest: &[&str]| -> Option<String> {
            let t = rest.join(",");
            valid_name(&t).then_some(t)
        };
        match f.as_slice() {
            ["class", "povray"] if i == 0 => {}
            ["class", "blender"] if i == 0 => {
                blender = true;
                names = OutputNames::new("exported");
            }
            ["set", "base_path", rest @ ..] => names.set_base_path(&text(rest)?)?,
            ["set", "script_file", rest @ ..] => names.script = text(rest)?,
            ["set", "picture_file", rest @ ..] => names.picture = Some(text(rest)?),
            ["set", "data_file", rest @ ..] => names.data = text(rest)?,
            ["set", "frame", n] => names.frame_number = n.parse().ok()?,
            ["set", "quirks", "0"] => names.compiled_quirks = false,
            ["set", "quirks", "1"] => names.compiled_quirks = true,
            ["dir", rest @ ..] => dir = text(rest)?,
            ["script"] => {
                names.begin_script();
                if blender {
                    let _ = writeln!(out, "script,{}", names.blender_assets());
                    let _ = writeln!(out, "render,{}", names.render_path(&dir));
                    // ChBlender::ExportScript ends with ExportData() and lowers the frame
                    // number again (ChBlender.cpp:353-355).
                    let _ = writeln!(out, "data,{}", names.blender_frame());
                } else {
                    let _ = writeln!(out, "script,{}", names.file_name(&names.script));
                    let _ = writeln!(out, "picture,{}", names.picture_path());
                }
            }
            ["data"] => {
                let path = if blender {
                    names.blender_frame()
                } else {
                    names.file_name(&names.frame_name())
                };
                let _ = writeln!(out, "data,{path}");
                names.frame_number = names.frame_number.checked_add(1)?;
            }
            _ => return None,
        }
        if out.len() > MAX_NAMES_PROGRAM_BYTES * 4 {
            return None;
        }
    }
    Some(out)
}

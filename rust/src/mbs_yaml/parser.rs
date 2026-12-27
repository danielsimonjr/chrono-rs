//! `ChParserYAML`, the part that all YAML parsers share: the output and visualization settings,
//! the prescribed frame acceleration, the output database and the frames that `Output` and
//! `Render` choose.
//!
//! The crate opens no file and prints nothing. A method that prints in C++ returns the text, one
//! that opens a file returns its name, and [ParserYaml::output_file] gives the contents that the
//! C++ database writes when it is closed. Times are in s and rates in frames per second.
use super::description::{read_frame_acceleration, FrameAcceleration, MbsDescription};
use super::syntax::{tree, At, Context, YamlError};
use super::utils::{OutputSettings, Res, VisualSettings};
use crate::chrono_io::output::{
    file_name, Channel, Components, OutputError, OutputFormat, OutputMode,
};
use crate::chrono_io::output_database::OutputDatabase;

/// Longest directory, label or file stem, in bytes.
pub const MAX_NAME: usize = 4096;

/// What [ParserYaml::set_output_dir] did.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct OutputDir {
    /// The terminal text of a verbose parser.
    pub text: String,
    /// The image directory that the caller creates, when run-time images are saved.
    pub create: Option<String>,
}

/// What [ParserYaml::render] asks of the visual system.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RenderFrame {
    /// `ChVisualSystem::Run` returned false: the visual system must shut down.
    Stop,
    /// No frame is due at this time.
    Wait,
    /// Render one frame, and write it to the named image file if there is a name.
    Draw(Option<String>),
}

/// `ChParserYAML`.
#[derive(Clone, Debug, PartialEq)]
pub struct ParserYaml {
    pub name: String,
    pub output: OutputSettings,
    pub visual: VisualSettings,
    pub frame_acceleration: Option<FrameAcceleration>,
    verbose: bool,
    output_dir: String,
    image_dir: String,
    database: Option<OutputDatabase>,
    /// The next frames of `Output` and `Render`.
    frames: [i32; 2],
}

impl Default for ParserYaml {
    /// The constructor of ChParserYAML: name "model", no output, no visualization, directory ".".
    fn default() -> Self {
        Self::new(
            "model",
            OutputSettings::default(),
            VisualSettings::default(),
            false,
        )
    }
}

impl ParserYaml {
    /// A parser that read these settings. Images go to `./images` before `SetOutputDir`, the
    /// `images` subdirectory of the default output directory, as ChParserYAML.h:45 documents.
    /// With `compiled_quirks` they go to `.` when the file has a `visualization` block: the
    /// settings of the block then replace those of the constructor (ChParserYAML.cpp:32, :81;
    /// ChVisualSystem.cpp:157).
    pub fn new(
        name: &str,
        output: OutputSettings,
        visual: VisualSettings,
        compiled_quirks: bool,
    ) -> Self {
        let image_dir = if compiled_quirks && visual.given {
            "."
        } else {
            "./images"
        };
        Self {
            name: name.into(),
            output,
            visual,
            frame_acceleration: None,
            verbose: false,
            output_dir: ".".into(),
            image_dir: image_dir.into(),
            database: None,
            frames: [0; 2],
        }
    }

    /// The shared part of a ChParserMbsYAML that read the description.
    pub fn of(d: &MbsDescription, compiled_quirks: bool) -> Self {
        let (output, visual) = (d.output.clone(), d.visual.clone());
        Self {
            frame_acceleration: d.sim.frame_acceleration.clone(),
            ..Self::new(&d.name, output, visual, compiled_quirks)
        }
    }

    /// `ChParserYAML::LoadSimData` and `ReadFrameAcceleration` of the `simulation` block, for a
    /// document of a parser of the caller: any other key is left to that parser. The optional
    /// key `name` is the model name. A blank document gives the defaults. `compiled_quirks` is
    /// that of [Self::new].
    pub fn load(label: &str, text: &str, compiled_quirks: bool) -> Res<Self> {
        if text.trim().is_empty() {
            return Ok(Self::default());
        }
        let root = tree(text).ok_or_else(|| YamlError {
            path: label.into(),
            message: "malformed or unsupported YAML".into(),
        })?;
        let ctx = Context::new();
        let a = At::root(&root, label, &ctx);
        let (output, visual) = read_sim_data(&a)?;
        let name = a.opt("name").map(|v| v.string()).transpose()?;
        let frame_acceleration = match a.opt("simulation") {
            Some(sim) => read_frame_acceleration(&sim)?,
            None => None,
        };
        Ok(Self {
            frame_acceleration,
            ..Self::new(
                name.as_deref().unwrap_or("model"),
                output.unwrap_or_default(),
                visual.unwrap_or_default(),
                compiled_quirks,
            )
        })
    }

    /// `SetVerbose`: with it [Self::set_output_dir] returns the terminal text.
    pub fn set_verbose(&mut self, verbose: bool) {
        self.verbose = verbose;
    }

    pub fn verbose(&self) -> bool {
        self.verbose
    }

    /// The root output directory.
    pub fn output_dir(&self) -> &str {
        &self.output_dir
    }

    /// `GetImageDir`.
    pub fn image_dir(&self) -> &str {
        &self.image_dir
    }

    pub fn format(&self) -> OutputFormat {
        match self.output.format {
            "ASCII" => OutputFormat::Ascii,
            "HDF5" => OutputFormat::Hdf5,
            _ => OutputFormat::None,
        }
    }

    pub fn mode(&self) -> OutputMode {
        match self.output.mode {
            "SERIES" => OutputMode::Series,
            _ => OutputMode::Frames,
        }
    }

    /// `OutputEnabled` of the base class.
    pub fn output_enabled(&self) -> bool {
        self.format() != OutputFormat::None
    }

    /// `SetOutputDir`: set the root output directory `dir` and the image directory
    /// `dir/images`. `is_directory` answers whether a named directory exists; it is asked only
    /// when output is enabled. An unknown directory or a name past [MAX_NAME] is refused and
    /// changes nothing (the C++ keeps the new names when it throws).
    pub fn set_output_dir(
        &mut self,
        dir: &str,
        is_directory: impl FnOnce(&str) -> bool,
    ) -> Res<OutputDir> {
        let refuse = |message: &str| {
            Err(YamlError {
                path: dir.chars().take(80).collect(),
                message: message.into(),
            })
        };
        if dir.len() > MAX_NAME {
            return refuse("the directory name is too long");
        }
        if self.output_enabled() && !is_directory(dir) {
            return refuse("Invalid directory");
        }
        self.output_dir = dir.into();
        self.image_dir = format!("{dir}/images");
        let create =
            (self.visual.render && self.visual.write_images).then(|| self.image_dir.clone());
        let mut text = String::new();
        if self.verbose {
            text = self.print_output_file_info();
            if let Some(images) = &create {
                text.push_str(&format!("Image directory: {images}\n"));
            }
        }
        Ok(OutputDir { text, create })
    }

    /// `PrintOutputFileInfo` of the base class: the single file of the output database.
    pub fn print_output_file_info(&self) -> String {
        self.print_output_file_name("Output file: ", &self.name)
    }

    /// `PrintOutputFileName`: the label and the name of the output file with the given stem;
    /// empty without output.
    pub fn print_output_file_name(&self, label: &str, stem: &str) -> String {
        match self.output_file_name(stem) {
            Some(name) => format!("{label}{name}\n"),
            None => String::new(),
        }
    }

    fn output_file_name(&self, stem: &str) -> Option<String> {
        file_name(
            &format!("{}/{stem}", self.output_dir),
            self.mode(),
            self.format(),
        )
    }

    /// `ChParserYAML::WriteOutput`, which only opens the output database at the first call.
    /// False when the file asks for no output.
    pub fn open_output(&mut self) -> bool {
        if self.database.is_none() {
            self.database = OutputDatabase::new(self.format(), self.mode(), false);
        }
        self.database.is_some()
    }

    /// `WriteOutput` of a derived class: open the database at the first call and write one
    /// frame. False when the file asks for no output (the compiled ChParserMbsYAML then uses a
    /// null pointer, ChParserMbsYAML.cpp:1847). A refused write changes nothing.
    pub fn write_output(
        &mut self,
        frame: i32,
        time: f64,
        sets: &[&Components],
        channels: &[Channel],
    ) -> Result<bool, OutputError> {
        let new = self.database.is_none();
        if !self.open_output() {
            return Ok(false);
        }
        let Some(database) = &mut self.database else {
            return Ok(false);
        };
        if let Err(e) = database.write(frame, time, sets, channels) {
            if new {
                self.database = None;
            }
            return Err(e);
        }
        Ok(true)
    }

    /// Name and contents of the output file after the frames written so far; None before the
    /// first one.
    pub fn output_file(&self) -> Result<Option<(String, Vec<u8>)>, OutputError> {
        let (Some(database), Some(name)) = (&self.database, self.output_file_name(&self.name))
        else {
            return Ok(None);
        };
        Ok(Some((name, database.finish()?)))
    }

    /// `Output(time)`: the frame to write at `time`, when one is due. Each call gives at most one
    /// frame, also after a jump over several. [Self::output_done] counts it.
    pub fn output_due(&self, time: f64) -> Option<i32> {
        due(time, self.frames[0], self.output.fps)
    }

    /// Count the frame that [Self::output_due] gave, after it was written.
    pub fn output_done(&mut self) {
        self.frames[0] = self.frames[0].saturating_add(1);
    }

    /// `Render(vis_sys, time)`, with `running` the answer of `ChVisualSystem::Run`: whether a
    /// frame is due, and the name of its image file when images are saved. Each call gives at
    /// most one frame.
    pub fn render(&mut self, running: bool, time: f64) -> RenderFrame {
        if !running {
            return RenderFrame::Stop;
        }
        let Some(frame) = due(time, self.frames[1], self.visual.render_fps) else {
            return RenderFrame::Wait;
        };
        self.frames[1] = frame.saturating_add(1);
        RenderFrame::Draw(self.visual.write_images.then(|| {
            format!(
                "{}/img_{:05}.{}",
                self.image_dir, self.frames[1], self.visual.image_type
            )
        }))
    }

    /// The next frames of `Output` and `Render`.
    pub fn frames(&self) -> [i32; 2] {
        self.frames
    }

    /// Go on from the frames of another parser. ChParserYAML documents that `Output` and
    /// `Render` keep the frequency of the parser (ChParserYAML.h:111, :117), which is the default here,
    /// but the compiled class counts in static variables (ChParserYAML.cpp:209, :220): a second
    /// parser of a process waits until its time passes the frames of the first. Give the
    /// [Self::frames] of the last parser to get that result. Negative counts are refused.
    pub fn set_frames(&mut self, frames: [i32; 2]) -> bool {
        let valid = frames.iter().all(|f| *f >= 0);
        if valid {
            self.frames = frames;
        }
        valid
    }
}

/// The output and visualization blocks of `LoadSimData`; None for a block that is not there.
pub(super) fn read_sim_data(a: &At) -> Res<(Option<OutputSettings>, Option<VisualSettings>)> {
    Ok((
        a.opt("output")
            .map(|v| OutputSettings::read(&v))
            .transpose()?,
        a.opt("visualization")
            .map(|v| VisualSettings::read(&v))
            .transpose()?,
    ))
}

/// `time >= frame / fps`, false for a rate of zero at every frame, as in C++.
fn due(time: f64, frame: i32, fps: f64) -> Option<i32> {
    (time >= f64::from(frame) / fps).then_some(frame)
}

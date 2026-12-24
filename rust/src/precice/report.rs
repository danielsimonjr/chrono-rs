//! The terminal messages, the run-time output database and the render
//! schedule of `ChPreciceAdapter` (`SetVerbose`, `EnableOutput`,
//! `SetOutputDir`, `SetOutputSettings`, `EnableVisualization`,
//! `SetVisualizationSettings`, `WriteOutput`, `Output`, `Render`).
//!
//! The messages that the C++ prints to `cout` are collected as lines (at
//! most [MAX_MESSAGES]; later lines are counted, not stored). The output
//! database (`ChOutputASCII` or `ChOutputHDF5` named `mbs_results` in the
//! output directory) is kept in memory: [OutputDb::finish] gives the bytes
//! that the C++ writes to the file. The render schedule lists the frames
//! that `ChVisualSystemVSG::Render` would draw, with the image file names of
//! `WriteImageToFile`; the drawing itself belongs to the WebGPU renderer
//! (`rust/gpu/src/render.rs`).
//!
//! The C++ counts output and render frames in function-static variables
//! (ChPreciceAdapter.cpp:988 and :999), shared by every adapter of the
//! process and never reset. Each adapter counts its own frames from 0 by
//! default; `compiled_quirks` shares one counter per thread, as compiled.
use super::Error;
use crate::chrono_io::output::{
    file_name, Channel, Components, OutputError, OutputFormat, OutputMode,
};
use crate::chrono_io::output_ascii::OutputAscii;
use crate::chrono_io::output_hdf5::OutputHdf5;
use crate::math::Vec3;
use crate::mbs_yaml::utils::{OutputSettings, VisualSettings};
use std::cell::Cell;

/// Most message lines kept by one adapter.
pub const MAX_MESSAGES: usize = 100_000;
/// Most render frames listed by one adapter.
pub const MAX_RENDER_FRAMES: usize = 1 << 20;
/// Most bytes of the render schedule of one adapter (the frames and their
/// image names); later frames are not listed.
pub const MAX_RENDER_BYTES: usize = 64 << 20;
/// Longest output directory, image directory or image type (bytes).
pub const MAX_PATH: usize = 4096;
/// File stem of the output database (`mbs_results`, ChPreciceAdapter.cpp:967).
pub const OUTPUT_STEM: &str = "mbs_results";

thread_local! {
    /// `static int output_frame` of ChPreciceAdapter::Output.
    static OUTPUT_FRAME: Cell<usize> = const { Cell::new(0) };
    /// `static int render_frame` of ChPreciceAdapter::Render.
    static RENDER_FRAME: Cell<usize> = const { Cell::new(0) };
}

/// `ChOutput`: the output database of the participant.
#[derive(Debug)]
pub enum OutputDb {
    Ascii(Box<OutputAscii>),
    Hdf5(Box<OutputHdf5>),
}

impl OutputDb {
    fn new(format: OutputFormat, mode: OutputMode) -> Option<Self> {
        match format {
            OutputFormat::Ascii => Some(Self::Ascii(Box::new(OutputAscii::new(mode)))),
            OutputFormat::Hdf5 => Some(Self::Hdf5(Box::new(OutputHdf5::new(mode)))),
            OutputFormat::None => None,
        }
    }

    /// `ChOutput::Write` of component sets and channels at `frame` and `time` (s).
    pub fn write(
        &mut self,
        frame: usize,
        time: f64,
        sets: &[&Components],
        channels: &[Channel],
    ) -> Result<(), OutputError> {
        let frame = i32::try_from(frame).map_err(|_| OutputError::Size)?;
        match self {
            Self::Ascii(db) => db.write(frame, time, sets, channels),
            Self::Hdf5(db) => db.write(frame, time, sets, channels),
        }
    }

    /// The bytes of the file (the C++ destructor writes the `SERIES` buffers).
    pub fn finish(&self) -> Result<Vec<u8>, OutputError> {
        match self {
            Self::Ascii(db) => Ok(db.finish().into_bytes()),
            Self::Hdf5(db) => db.finish(),
        }
    }
}

/// One frame of the render schedule: index, simulation time (s) and the
/// image file of `WriteImageToFile` when images are written.
#[derive(Clone, Debug, PartialEq)]
pub struct RenderFrame {
    pub frame: usize,
    pub time: f64,
    pub image: Option<String>,
}

fn parse_format(name: &str) -> Option<OutputFormat> {
    [OutputFormat::None, OutputFormat::Ascii, OutputFormat::Hdf5]
        .into_iter()
        .find(|f| f.as_str() == name)
}

fn parse_mode(name: &str) -> Option<OutputMode> {
    [OutputMode::Frames, OutputMode::Series]
        .into_iter()
        .find(|m| m.as_str() == name)
}

fn check_path(path: &str) -> bool {
    !path.is_empty() && path.len() <= MAX_PATH && !path.contains('\0')
}

/// The reporting state of one adapter.
#[derive(Debug)]
pub(super) struct Reporting {
    /// `m_verbose`.
    pub verbose: bool,
    messages: Vec<String>,
    dropped: usize,
    /// `m_prefix1` and `m_prefix2`, set at initialization.
    prefix: (String, String),
    /// `m_output`, `m_output_dir`, `m_output_settings`, `m_output_db`.
    pub output: bool,
    pub output_dir: String,
    pub output_settings: OutputSettings,
    pub db: Option<OutputDb>,
    output_frame: usize,
    /// `m_visualize`, `m_vis_settings` (with its image directory).
    pub visualize: bool,
    pub vis: VisualSettings,
    pub image_dir: String,
    render_frame: usize,
    pub frames: Vec<RenderFrame>,
    /// Bytes held by `frames`, at most [MAX_RENDER_BYTES].
    frame_bytes: usize,
}

impl Default for Reporting {
    fn default() -> Self {
        Self {
            verbose: false,
            messages: Vec::new(),
            dropped: 0,
            prefix: (String::new(), String::new()),
            output: false,
            output_dir: ".".into(),
            output_settings: OutputSettings::default(),
            db: None,
            output_frame: 0,
            visualize: false,
            vis: VisualSettings::default(),
            image_dir: ".".into(),
            render_frame: 0,
            frames: Vec::new(),
            frame_bytes: 0,
        }
    }
}

impl Reporting {
    pub fn messages(&self) -> &[String] {
        &self.messages
    }
    pub fn dropped(&self) -> usize {
        self.dropped
    }

    /// One line after `m_prefix1` (`first`) or `m_prefix2`, if verbose.
    pub fn say(&mut self, first: bool, text: &str) {
        if !self.verbose {
            return;
        }
        if self.messages.len() >= MAX_MESSAGES {
            self.dropped += 1;
            return;
        }
        let prefix = if first {
            &self.prefix.0
        } else {
            &self.prefix.1
        };
        self.messages.push(format!("{prefix}{text}"));
    }

    /// Appends `text` to the last line (a `cout` without `endl`).
    pub fn append(&mut self, text: &str) {
        if !self.verbose {
            return;
        }
        match self.messages.last_mut() {
            Some(line) if self.dropped == 0 => line.push_str(text),
            _ => self.say(false, text),
        }
    }

    /// `InitializeSimulation`: the prefixes, then output off without a format
    /// and visualization off without rendering; images go to
    /// `<output dir>/images`.
    pub fn initialize(&mut self, participant: &str) {
        let first = format!("[{participant}] ");
        let second = " ".repeat(first.len());
        self.prefix = (first, second);
        if self.output_settings.format == OutputFormat::None.as_str() {
            self.output = false;
        }
        if !self.vis.render {
            self.visualize = false;
        } else if self.vis.write_images {
            self.image_dir = format!("{}/images", self.output_dir);
        }
    }

    /// `SetOutputDir`. An empty path, one above [MAX_PATH] bytes or one with a
    /// NUL byte is refused with the directory unchanged.
    pub fn set_output_dir(&mut self, dir: &str) -> Result<(), Error> {
        if !check_path(dir) {
            return Err(Error::InvalidInput);
        }
        self.output_dir = dir.to_owned();
        Ok(())
    }

    /// `SetOutputSettings(settings)`: format `NONE`, `ASCII` or `HDF5`, mode
    /// `FRAMES` or `SERIES` and a positive finite frequency (Hz).
    pub fn set_output_settings(&mut self, settings: &OutputSettings) -> Result<(), Error> {
        let format = parse_format(settings.format).ok_or(Error::InvalidInput)?;
        let mode = parse_mode(settings.mode).ok_or(Error::InvalidInput)?;
        self.set_output(format, mode, settings.fps)
    }

    /// `SetOutputSettings(format, mode, output_fps)`.
    pub fn set_output(
        &mut self,
        format: OutputFormat,
        mode: OutputMode,
        fps: f64,
    ) -> Result<(), Error> {
        if !(fps > 0. && fps.is_finite()) {
            return Err(Error::InvalidInput);
        }
        self.output_settings = OutputSettings {
            format: format.as_str(),
            mode: mode.as_str(),
            fps,
        };
        Ok(())
    }

    /// `SetVisualizationSettings(settings)`: a positive finite render
    /// frequency (Hz), a vertical camera axis `Y` or `Z`, finite camera
    /// points and an image type of at most [MAX_PATH] bytes.
    pub fn set_visualization_settings(&mut self, settings: &VisualSettings) -> Result<(), Error> {
        if !(settings.render_fps > 0. && settings.render_fps.is_finite())
            || !matches!(settings.camera_vertical, 'Y' | 'Z')
            || !settings.camera_location.is_finite()
            || !settings.camera_target.is_finite()
            || !check_path(&settings.image_type)
        {
            return Err(Error::InvalidInput);
        }
        self.vis = settings.clone();
        Ok(())
    }

    /// `SetVisualizationSettings(render_fps, camera_vertical, camera_location,
    /// camera_target, enable_shadows, write_images, image_dir, image_type)`:
    /// also turns rendering on.
    #[allow(clippy::too_many_arguments)]
    pub fn set_visualization(
        &mut self,
        render_fps: f64,
        camera_vertical: char,
        camera_location: Vec3,
        camera_target: Vec3,
        enable_shadows: bool,
        write_images: bool,
        image_dir: &str,
        image_type: &str,
    ) -> Result<(), Error> {
        if !check_path(image_dir) {
            return Err(Error::InvalidInput);
        }
        let settings = VisualSettings {
            render: true,
            render_fps,
            camera_vertical,
            camera_location,
            camera_target,
            enable_shadows,
            write_images,
            image_type: image_type.to_owned(),
        };
        self.set_visualization_settings(&settings)?;
        self.image_dir = image_dir.to_owned();
        Ok(())
    }

    /// The name of the output file (`<dir>/mbs_results.<MODE>.<ext>`), `None`
    /// without a format.
    pub fn output_file_name(&self) -> Option<String> {
        let format = parse_format(self.output_settings.format)?;
        let mode = parse_mode(self.output_settings.mode)?;
        file_name(OUTPUT_STEM, mode, format).map(|f| format!("{}/{f}", self.output_dir))
    }

    /// `WriteOutput`: creates the database on first use. False without a
    /// format, when the solver must not be asked to write (the C++ derived
    /// adapters dereference the null database there).
    pub fn prepare_output(&mut self) -> bool {
        if self.db.is_none() {
            let (Some(format), Some(mode)) = (
                parse_format(self.output_settings.format),
                parse_mode(self.output_settings.mode),
            ) else {
                return false;
            };
            self.db = OutputDb::new(format, mode);
        }
        self.db.is_some()
    }

    /// `Output(time)`: the frame to write at `time`, if output is on and the
    /// time reached the next frame (`frame / fps`). The counter moves only
    /// with [Reporting::commit_output], after the frame was written, as the
    /// C++ increments it after WriteOutput returns.
    pub fn output_due(&self, time: f64, compiled_quirks: bool) -> Option<usize> {
        if !self.output {
            return None;
        }
        let frame = if compiled_quirks {
            OUTPUT_FRAME.with(Cell::get)
        } else {
            self.output_frame
        };
        (time >= frame as f64 / self.output_settings.fps).then_some(frame)
    }

    /// Counts the written output frame `frame`.
    pub fn commit_output(&mut self, frame: usize, compiled_quirks: bool) {
        if compiled_quirks {
            OUTPUT_FRAME.with(|f| f.set(frame + 1));
        } else {
            self.output_frame = frame + 1;
        }
    }

    /// `Render(time)`: appends the frame due at `time` to the schedule, if
    /// visualization and rendering are on (the C++ needs a running VSG
    /// window as well). A full schedule ([MAX_RENDER_FRAMES] frames or
    /// [MAX_RENDER_BYTES]) takes no more frames. Images are named `<image dir>/img_<frame + 1, 5
    /// digits>.<type>`.
    pub fn render(&mut self, time: f64, compiled_quirks: bool) {
        if !self.visualize || !self.vis.render || self.frames.len() >= MAX_RENDER_FRAMES {
            return;
        }
        let frame = if compiled_quirks {
            RENDER_FRAME.with(Cell::get)
        } else {
            self.render_frame
        };
        if time < frame as f64 / self.vis.render_fps {
            return;
        }
        let image = self.vis.write_images.then(|| {
            format!(
                "{}/img_{:05}.{}",
                self.image_dir,
                frame + 1,
                self.vis.image_type
            )
        });
        let bytes = std::mem::size_of::<RenderFrame>() + image.as_ref().map_or(0, String::len);
        if self.frame_bytes + bytes > MAX_RENDER_BYTES {
            return;
        }
        self.frame_bytes += bytes;
        self.frames.push(RenderFrame { frame, time, image });
        if compiled_quirks {
            RENDER_FRAME.with(|f| f.set(frame + 1));
        } else {
            self.render_frame = frame + 1;
        }
    }
}

/// Resets the per-thread frame counters of `compiled_quirks` to 0, as a new
/// process starts them.
pub fn reset_compiled_frame_counters() {
    OUTPUT_FRAME.with(|f| f.set(0));
    RENDER_FRAME.with(|f| f.set(0));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn messages_stop_at_the_cap_and_count_the_rest() {
        let mut r = Reporting::default();
        r.say(true, "quiet");
        assert!(r.messages().is_empty());
        r.verbose = true;
        for k in 0..MAX_MESSAGES + 3 {
            r.say(true, &k.to_string());
        }
        r.append(" lost");
        assert_eq!(r.messages().len(), MAX_MESSAGES);
        assert_eq!(
            r.messages()[MAX_MESSAGES - 1],
            (MAX_MESSAGES - 1).to_string()
        );
        assert_eq!(r.dropped(), 4);
    }

    #[test]
    fn the_render_schedule_stays_within_its_byte_budget() {
        // Image names of 2 x MAX_PATH bytes: 2^20 frames would hold 8 GiB.
        let mut r = Reporting {
            visualize: true,
            ..Reporting::default()
        };
        let long = "d".repeat(MAX_PATH);
        r.set_visualization(1., 'Z', Vec3::X, Vec3::ZERO, false, true, &long, &long)
            .unwrap();
        for k in 0..20_000 {
            r.render(f64::from(k), false);
        }
        let bytes: usize = r
            .frames
            .iter()
            .map(|f| std::mem::size_of::<RenderFrame>() + f.image.as_ref().map_or(0, String::len))
            .sum();
        assert!(bytes <= MAX_RENDER_BYTES, "{bytes}");
        assert!(!r.frames.is_empty());
        let last = r.frames.len();
        r.render(1e9, false);
        assert_eq!(r.frames.len(), last, "a full schedule takes no frame");
    }

    #[test]
    fn the_output_frame_moves_only_when_committed() {
        let mut r = Reporting {
            output: true,
            ..Reporting::default()
        };
        r.set_output(OutputFormat::Ascii, OutputMode::Frames, 10.)
            .unwrap();
        assert_eq!(r.output_due(0., false), Some(0));
        assert_eq!(r.output_due(0., false), Some(0));
        r.commit_output(0, false);
        assert_eq!(r.output_due(0.05, false), None);
        assert_eq!(r.output_due(0.1, false), Some(1));
        reset_compiled_frame_counters();
        assert_eq!(r.output_due(0.05, true), Some(0));
        r.commit_output(0, true);
        assert_eq!(r.output_due(0.05, true), None);
        reset_compiled_frame_counters();
    }
}

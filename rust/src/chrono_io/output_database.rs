//! The database that a `ChOutput` pointer holds: a [OutputAscii] or a [OutputHdf5], chosen at run
//! time by an [OutputFormat].
use super::output::{Channel, Components, OutputError, OutputFormat, OutputMode};
use super::output_ascii::OutputAscii;
use super::output_hdf5::OutputHdf5;

/// `std::shared_ptr<ChOutput>` with its two concrete classes.
#[derive(Clone, Debug, PartialEq)]
pub enum OutputDatabase {
    Ascii(Box<OutputAscii>),
    Hdf5(Box<OutputHdf5>),
}

impl OutputDatabase {
    /// An empty database; `None` for [OutputFormat::None]. `compiled_quirks` is
    /// [OutputHdf5::compiled_quirks].
    pub fn new(format: OutputFormat, mode: OutputMode, compiled_quirks: bool) -> Option<Self> {
        Some(match format {
            OutputFormat::Ascii => Self::Ascii(Box::new(OutputAscii::new(mode))),
            OutputFormat::Hdf5 => Self::Hdf5(Box::new(
                OutputHdf5::new(mode).compiled_quirks(compiled_quirks),
            )),
            OutputFormat::None => return None,
        })
    }

    /// `ChOutput::Write`. A refused write leaves the database unchanged.
    pub fn write(
        &mut self,
        frame: i32,
        time: f64,
        sets: &[&Components],
        channels: &[Channel],
    ) -> Result<(), OutputError> {
        match self {
            Self::Ascii(a) => a.write(frame, time, sets, channels),
            Self::Hdf5(h) => h.write(frame, time, sets, channels),
        }
    }

    /// The bytes of the file that the C++ destructor closes.
    pub fn finish(&self) -> Result<Vec<u8>, OutputError> {
        match self {
            Self::Ascii(a) => Ok(a.finish().into_bytes()),
            Self::Hdf5(h) => h.finish(),
        }
    }
}

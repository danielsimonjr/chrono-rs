//! The data collection of `ChSteeringController`, `ChSpeedController` and
//! `ChAdaptiveSpeedController`: rows of numbers that `WriteOutputFile` writes
//! through a `ChWriterCSV`.

use crate::cxx_text::scientific_point;

/// Rows collected while the log is enabled.
///
/// Each value is written with `std::scientific`, `std::showpos` and 6 digits
/// and a tab after it, as in C++. The C++ log grows without limit; this one
/// keeps the first [DataLog::MAX_ROWS] rows and drops later ones.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DataLog {
    text: Option<String>,
    rows: usize,
    enabled: bool,
}

impl DataLog {
    /// Largest row count (at most 108 bytes a row of seven values, 14 MiB).
    pub const MAX_ROWS: usize = 1 << 17;

    /// `StartDataCollection`: create the log on the first call, then append.
    pub fn start(&mut self) {
        self.text.get_or_insert_with(String::new);
        self.enabled = true;
    }

    /// `StopDataCollection`: suspend appending; the rows stay available.
    pub fn stop(&mut self) {
        self.enabled = false;
    }

    /// `IsDataCollectionEnabled`.
    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    /// `IsDataAvailable`: collection was started at least once.
    pub fn is_available(&self) -> bool {
        self.text.is_some()
    }

    /// The text that `WriteOutputFile` writes, or `None` when collection was
    /// never started (the C++ function then writes no file).
    pub fn text(&self) -> Option<&str> {
        self.text.as_deref()
    }

    /// Append one row while the log is enabled.
    pub fn record(&mut self, values: &[f64]) {
        let Some(log) = self.text.as_mut() else {
            return;
        };
        if !self.enabled || self.rows >= Self::MAX_ROWS {
            return;
        }
        self.rows += 1;
        for &value in values {
            let text = scientific_point(value, 6);
            if !text.starts_with('-') {
                log.push('+');
            }
            log.push_str(&text);
            log.push('\t');
        }
        log.push('\n');
    }
}

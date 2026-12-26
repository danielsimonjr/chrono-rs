//! The loggers of `src/chrono_fsi/sph/utils/SphUtilsLogging.cuh`: named counts ([CountLogger]) and
//! named real values such as time steps ([QuantityLogger]), with their statistics as text, as JSON
//! and as columns of a file. The caller prints or stores the texts: a Wasm module has no console and
//! no files. A logger is a value, not the `GetInstance` singleton; each [super::run::System] owns one
//! for its time steps, so two fluids do not mix their logs.
//!
//! Two defects of the C++ (`compiled_quirks`):
//! - `QuantityLogger::SetValue` (SphUtilsLogging.cuh:215-221) "overwrites the last value if it
//!   exists" by its comment, but appends. By default [QuantityLogger::set_value] overwrites.
//! - `PrintStatsJson` (SphUtilsLogging.cuh:135 and :272) writes a name without escapes, so a name
//!   with a quote gives a text that is no JSON. By default the name is escaped.

use crate::cxx_text::stream;
use std::collections::BTreeMap;
use std::fmt::Write;

/// Most values of one logger, over all its names: 2^20.
pub const MAX_VALUES: usize = 1 << 20;
/// Most names of one logger.
pub const MAX_NAMES: usize = 1024;
/// Most bytes of a name.
pub const MAX_NAME_BYTES: usize = 256;
/// Most bytes of the text of [QuantityLogger::values_text].
pub const MAX_TEXT_BYTES: usize = 1 << 24;

/// The name whose calls divide the totals of every [SizeStats].
const HYDROELASTIC: &str = "HydroelasticQuery";

/// The quantities that `SphFluidDynamics::computeTimeStep` logs and `PrintTimeSteps` writes (s).
pub const TIME_STEPS: [&str; 3] = [
    "time_step",
    "min_courant_viscous_time_step",
    "min_acceleration_time_step",
];

#[derive(Clone, Debug, PartialEq)]
struct Series<T> {
    values: Vec<T>,
    total: T,
}

/// The values of each name in byte order, as in the `std::map` of the C++.
#[derive(Clone, Debug, PartialEq)]
struct Log<T> {
    series: BTreeMap<String, Series<T>>,
    count: usize,
    enabled: bool,
}

impl<T> Default for Log<T> {
    fn default() -> Self {
        Self {
            series: BTreeMap::new(),
            count: 0,
            enabled: true,
        }
    }
}

impl<T: Copy + Default> Log<T> {
    fn last(&self, name: &str) -> Option<T> {
        self.series.get(name)?.values.last().copied()
    }

    /// Append `value`, whose new total is `total(old total)`. False, unchanged, above a limit or
    /// without a total. A disabled logger ignores the call and returns true.
    fn push(&mut self, name: &str, value: T, total: impl Fn(T) -> Option<T>) -> bool {
        if !self.enabled {
            return true;
        }
        if name.len() > MAX_NAME_BYTES || self.count >= MAX_VALUES {
            return false;
        }
        if let Some(s) = self.series.get_mut(name) {
            let Some(total) = total(s.total) else {
                return false;
            };
            if s.values.try_reserve(1).is_err() {
                return false;
            }
            s.values.push(value);
            s.total = total;
        } else {
            let Some(total) = total(T::default()).filter(|_| self.series.len() < MAX_NAMES) else {
                return false;
            };
            let values = vec![value];
            self.series.insert(name.into(), Series { values, total });
        }
        self.count += 1;
        true
    }
}

fn least<T: Copy + PartialOrd + Default>(values: &[T]) -> T {
    let pick = |m: T, &x: &T| if x < m { x } else { m };
    values
        .iter()
        .fold(values.first().copied().unwrap_or_default(), pick)
}

fn largest<T: Copy + PartialOrd + Default>(values: &[T]) -> T {
    let pick = |m: T, &x: &T| if m < x { x } else { m };
    values
        .iter()
        .fold(values.first().copied().unwrap_or_default(), pick)
}

/// A name inside a JSON string.
fn escaped(name: &str, compiled_quirks: bool) -> String {
    if compiled_quirks {
        return name.into();
    }
    let mut out = String::with_capacity(name.len());
    for c in name.chars() {
        match c {
            '"' | '\\' => out.extend(['\\', c]),
            c if c < ' ' => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out
}

/// `PrintStatsJson`: one object `key` with the fields of each name, then the `extra` text.
fn json_text(key: &str, rows: impl Iterator<Item = (String, String)>, extra: &str) -> String {
    let rows: Vec<String> = rows
        .map(|(name, fields)| format!("    \"{name}\": {{{fields}}}"))
        .collect();
    let extra = if extra.is_empty() {
        String::new()
    } else {
        format!(",\n{extra}")
    };
    format!("{{\n  \"{key}\": {{\n{}\n  }}{extra}\n}}", rows.join(",\n"))
}

/// `CountLogger::SizeStats`: the statistics of a count.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SizeStats {
    pub min: i64,
    pub max: i64,
    /// The total over the number of calls of `HydroelasticQuery`, if that name has values, and over
    /// [Self::call_count] otherwise.
    pub avg: f64,
    pub total: i64,
    pub call_count: usize,
}

/// `CountLogger`: integers by name, for example the size of a problem.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CountLogger {
    log: Log<i64>,
}

impl CountLogger {
    /// `AddCount`: append a count. False, unchanged, above [MAX_VALUES], [MAX_NAMES] or
    /// [MAX_NAME_BYTES], or for a total that leaves 64 bits (an overflow in the C++).
    pub fn add_count(&mut self, name: &str, count: i64) -> bool {
        self.log.push(name, count, |t| t.checked_add(count))
    }

    /// `Increment`: append the last count plus `delta` (1 by default in the C++), or `delta` for a
    /// new name. False, unchanged, as [Self::add_count].
    pub fn increment(&mut self, name: &str, delta: i64) -> bool {
        match self.log.last(name).unwrap_or(0).checked_add(delta) {
            Some(count) => self.add_count(name, count),
            None => !self.log.enabled,
        }
    }

    /// `SetValue`: append `value`, as [Self::add_count].
    pub fn set_value(&mut self, name: &str, value: i64) -> bool {
        self.add_count(name, value)
    }

    /// `GetStats`; zeros for a name without counts.
    pub fn stats(&self, name: &str) -> SizeStats {
        let Some(s) = self.log.series.get(name) else {
            return SizeStats::default();
        };
        let calls = self.log.series.get(HYDROELASTIC).unwrap_or(s).values.len();
        SizeStats {
            min: least(&s.values),
            max: largest(&s.values),
            avg: s.total as f64 / calls as f64,
            total: s.total,
            call_count: s.values.len(),
        }
    }

    /// `PrintStats`: the statistics of every name.
    pub fn stats_text(&self) -> String {
        let mut out = String::from("\n=== Problem Size Statistics ===\n");
        for name in self.log.series.keys() {
            let s = self.stats(name);
            let _ = write!(
                out,
                "Problem Size: {name}\n  Calls: {}\n  Min: {}\n  Max: {}\n  Avg: {}\n  Total: {}\n\n",
                s.call_count, s.min, s.max, stream(s.avg), s.total
            );
        }
        out
    }

    /// `PrintStatsJson`: the object `problem_sizes`. A text `extra` follows it as it is: one or more
    /// JSON members.
    pub fn stats_json(&self, extra: &str, compiled_quirks: bool) -> String {
        let row = |name: &String| {
            let s = self.stats(name);
            let fields = format!(
                "\"calls\": {}, \"min\": {}, \"max\": {}, \"avg\": {}, \"total\": {}",
                s.call_count,
                s.min,
                s.max,
                stream(s.avg),
                s.total
            );
            (escaped(name, compiled_quirks), fields)
        };
        json_text("problem_sizes", self.log.series.keys().map(row), extra)
    }

    /// `Clear`: remove every name; the enabled flag stays.
    pub fn clear(&mut self) {
        (self.log.series, self.log.count) = (BTreeMap::new(), 0);
    }

    /// `SetEnabled`: a disabled logger ignores additions and keeps its values.
    pub fn set_enabled(&mut self, enabled: bool) {
        self.log.enabled = enabled;
    }

    /// `IsEnabled`; true at the start.
    pub fn is_enabled(&self) -> bool {
        self.log.enabled
    }
}

/// `QuantityLogger::QuantityStats`: the statistics of a quantity.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct QuantityStats {
    pub min: f64,
    pub max: f64,
    pub avg: f64,
    pub total: f64,
    pub call_count: usize,
    pub last_value: f64,
}

/// Why [QuantityLogger::values_text] gives no text.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ValuesError {
    /// A name without values: the C++ prints this name and leaves an empty file.
    NotFound(String),
    /// More than [MAX_NAMES] columns or [MAX_TEXT_BYTES] bytes.
    TooLarge,
}

impl std::fmt::Display for ValuesError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NotFound(name) => write!(f, "Quantity '{name}' not found"),
            Self::TooLarge => f.write_str("The text of the values is too large"),
        }
    }
}

impl std::error::Error for ValuesError {}

/// `QuantityLogger`: real numbers by name, for example the time steps of a fluid.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct QuantityLogger {
    log: Log<f64>,
}

impl QuantityLogger {
    /// `AddValue`: append a value. False, unchanged, above [MAX_VALUES], [MAX_NAMES] or
    /// [MAX_NAME_BYTES], or for a value or a total that is not finite.
    pub fn add_value(&mut self, name: &str, value: f64) -> bool {
        let total = |t: f64| Some(t + value).filter(|t| t.is_finite() && value.is_finite());
        self.log.push(name, value, total)
    }

    /// `Increment`: append the last value plus `delta` (1 by default in the C++), or `delta` for a
    /// new name. False, unchanged, as [Self::add_value].
    pub fn increment(&mut self, name: &str, delta: f64) -> bool {
        let value = self.log.last(name).map_or(delta, |last| delta + last);
        self.add_value(name, value)
    }

    /// `SetValue`: replace the last value, or append the first one. With `compiled_quirks` always
    /// append. False, unchanged, as [Self::add_value].
    pub fn set_value(&mut self, name: &str, value: f64, compiled_quirks: bool) -> bool {
        if compiled_quirks || !self.log.enabled {
            return self.add_value(name, value);
        }
        let Some(s) = self.log.series.get_mut(name) else {
            return self.add_value(name, value);
        };
        // The sum in order, as std::accumulate: the old total less the old value rounds differently.
        let earlier = s.values.len() - 1;
        let total = s.values[..earlier].iter().fold(0., |t, x| t + x) + value;
        let ok = total.is_finite() && value.is_finite();
        if ok {
            s.values[earlier] = value;
            s.total = total;
        }
        ok
    }

    /// `GetStats`; zeros for a name without values.
    pub fn stats(&self, name: &str) -> QuantityStats {
        let Some(s) = self.log.series.get(name) else {
            return QuantityStats::default();
        };
        QuantityStats {
            min: least(&s.values),
            max: largest(&s.values),
            avg: s.total / s.values.len() as f64,
            total: s.total,
            call_count: s.values.len(),
            last_value: s.values.last().copied().unwrap_or_default(),
        }
    }

    /// `PrintStats`: the statistics of every name.
    pub fn stats_text(&self) -> String {
        let mut out = String::from("\n=== Quantity Statistics ===\n");
        for name in self.log.series.keys() {
            let s = self.stats(name);
            let _ = write!(
                out,
                "Quantity: {name}\n  Calls: {}\n  Min: {}\n  Max: {}\n  Avg: {}\n  Total: {}\n  Last: {}\n\n",
                s.call_count, stream(s.min), stream(s.max), stream(s.avg), stream(s.total), stream(s.last_value)
            );
        }
        out
    }

    /// `PrintStatsJson`: the object `quantities`, as [CountLogger::stats_json].
    pub fn stats_json(&self, extra: &str, compiled_quirks: bool) -> String {
        let row = |name: &String| {
            let s = self.stats(name);
            let fields = format!(
                "\"calls\": {}, \"min\": {}, \"max\": {}, \"avg\": {}, \"total\": {}, \"last\": {}",
                s.call_count,
                stream(s.min),
                stream(s.max),
                stream(s.avg),
                stream(s.total),
                stream(s.last_value)
            );
            (escaped(name, compiled_quirks), fields)
        };
        json_text("quantities", self.log.series.keys().map(row), extra)
    }

    /// `WriteQuantityValuesToFile`: a header `index,NAME,...`, then one line for each index; a shorter
    /// quantity leaves its cell empty.
    pub fn values_text(&self, names: &[&str]) -> Result<String, ValuesError> {
        if names.len() > MAX_NAMES {
            return Err(ValuesError::TooLarge);
        }
        let mut columns = Vec::with_capacity(names.len());
        let mut out = String::from("index");
        for name in names {
            let Some(s) = self.log.series.get(*name) else {
                return Err(ValuesError::NotFound(name.to_string()));
            };
            columns.push(&s.values);
            out.push(',');
            out.push_str(name);
        }
        out.push('\n');
        let rows = columns.iter().map(|c| c.len()).max().unwrap_or(0);
        for i in 0..rows {
            let _ = write!(out, "{i}");
            for column in &columns {
                out.push(',');
                if let Some(&x) = column.get(i) {
                    out.push_str(&stream(x));
                }
            }
            out.push('\n');
            if out.len() > MAX_TEXT_BYTES {
                return Err(ValuesError::TooLarge);
            }
        }
        Ok(out)
    }

    /// Log the [TIME_STEPS] (s) of `SphFluidDynamics::computeTimeStep`: all three, or none when one of
    /// them is refused.
    pub(super) fn add_time_steps(&mut self, values: [f64; 3]) -> bool {
        let fits = |(name, x): (&&str, f64)| {
            let total = self.log.series.get(*name).map_or(0., |s| s.total) + x;
            x.is_finite() && total.is_finite()
        };
        self.log.count + 3 <= MAX_VALUES
            && TIME_STEPS.iter().zip(values).all(fits)
            && TIME_STEPS
                .iter()
                .zip(values)
                .all(|(n, x)| self.add_value(n, x))
    }

    /// `ChFsiFluidSystemSPH::PrintTimeSteps`: [Self::values_text] of the [TIME_STEPS].
    pub fn time_steps_text(&self) -> Result<String, ValuesError> {
        self.values_text(&TIME_STEPS)
    }

    /// `Clear`: remove every name; the enabled flag stays.
    pub fn clear(&mut self) {
        (self.log.series, self.log.count) = (BTreeMap::new(), 0);
    }

    /// `SetEnabled`: a disabled logger ignores additions and keeps its values.
    pub fn set_enabled(&mut self, enabled: bool) {
        self.log.enabled = enabled;
    }

    /// `IsEnabled`; true at the start.
    pub fn is_enabled(&self) -> bool {
        self.log.enabled
    }
}

/// `PrintAllStats`: the statistics of both loggers.
pub fn all_stats_text(counts: &CountLogger, quantities: &QuantityLogger) -> String {
    counts.stats_text() + &quantities.stats_text()
}

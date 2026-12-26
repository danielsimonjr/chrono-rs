//! `CountLogger` and `QuantityLogger` of the SPH module (`sph::logging`): one of each for the instance,
//! as `GetInstance`.
use super::{geometry::INPUT, mesh_io::text, sph::publish};
use crate::sph::logging::{all_stats_text, CountLogger, QuantityLogger, ValuesError};
use std::cell::RefCell;

/// Most bytes of the extra JSON text of [sph_log_text].
const MAX_EXTRA_BYTES: usize = 1 << 20;
/// Most bytes of the names of [sph_log_values].
const MAX_NAMES_BYTES: usize = 1 << 20;

thread_local! {
    static LOGS: RefCell<(CountLogger, QuantityLogger)> = RefCell::default();
}

/// The text in the byte buffer with its length, or the reason with its negative length.
pub(super) fn reply(result: Result<String, ValuesError>) -> i32 {
    match result {
        Ok(out) => text(out),
        Err(e) => -text(e.to_string()),
    }
}

/// The byte buffer as text of at most `limit` bytes.
fn with_input<R>(limit: usize, f: impl FnOnce(&str) -> R) -> Option<R> {
    INPUT.with_borrow(|bytes| {
        let bytes = (bytes.len() <= limit).then_some(bytes)?;
        std::str::from_utf8(bytes).ok().map(f)
    })
}

/// Log `value` under the name of the byte buffer: `logger` 0 CountLogger, 1 QuantityLogger; `what` 0
/// `AddCount` or `AddValue`, 1 `Increment`, 2 `SetValue`, which with `quirks` appends to a quantity. A
/// count is an integer of at most 2^53 in size. Returns 1, or 0, unchanged, for a refused value or name.
#[no_mangle]
pub extern "C" fn sph_log_add(logger: u32, what: u32, value: f64, quirks: bool) -> i32 {
    let integer = value.trunc() == value && value.abs() <= 9007199254740992.;
    let done = with_input(MAX_NAMES_BYTES, |name| {
        LOGS.with_borrow_mut(|(counts, quantities)| match (logger, what) {
            (0, 0) if integer => counts.add_count(name, value as i64),
            (0, 1) if integer => counts.increment(name, value as i64),
            (0, 2) if integer => counts.set_value(name, value as i64),
            (1, 0) => quantities.add_value(name, value),
            (1, 1) => quantities.increment(name, value),
            (1, 2) => quantities.set_value(name, value, quirks),
            _ => false,
        })
    });
    i32::from(done == Some(true))
}

/// `SetEnabled` (`what` 0 off, 1 on), `Clear` (2) or `IsEnabled` (3) of `logger` as in [sph_log_add]. Returns
/// whether the logger is enabled, or -1 for another code.
#[no_mangle]
pub extern "C" fn sph_log_control(logger: u32, what: u32) -> i32 {
    LOGS.with_borrow_mut(|(counts, quantities)| {
        match (logger, what) {
            (0, 0 | 1) => counts.set_enabled(what == 1),
            (1, 0 | 1) => quantities.set_enabled(what == 1),
            (0, 2) => counts.clear(),
            (1, 2) => quantities.clear(),
            (0 | 1, 3) => {}
            _ => return -1,
        }
        i32::from(if logger == 0 {
            counts.is_enabled()
        } else {
            quantities.is_enabled()
        })
    })
}

/// Publish `GetStats` of the name in the byte buffer: least, largest, average, total, number of calls and, for
/// a quantity, the last value. Returns 5 or 6, or -1 for another `logger`. A total of counts beyond 2^53 is
/// the nearest double.
#[no_mangle]
pub extern "C" fn sph_log_stats(logger: u32) -> i32 {
    let out = with_input(MAX_NAMES_BYTES, |name| {
        LOGS.with_borrow(|(counts, quantities)| match logger {
            0 => {
                let s = counts.stats(name);
                let (min, max, total) = (s.min as f64, s.max as f64, s.total as f64);
                Some(vec![min, max, s.avg, total, s.call_count as f64])
            }
            1 => {
                let s = quantities.stats(name);
                let calls = s.call_count as f64;
                Some(vec![s.min, s.max, s.avg, s.total, calls, s.last_value])
            }
            _ => None,
        })
    });
    out.flatten().map_or(-1, |v| publish(v) as i32)
}

/// The statistics as text in the byte buffer: `which` 0 `PrintStats` of the counts, 1 of the quantities, 2
/// `PrintAllStats`, 3 `PrintStatsJson` of the counts and 4 of the quantities, with the extra text that the
/// byte buffer holds and, with `quirks`, names without escapes. Returns its length, or -1.
#[no_mangle]
pub extern "C" fn sph_log_text(which: u32, quirks: bool) -> i32 {
    let out = with_input(MAX_EXTRA_BYTES, |extra| {
        LOGS.with_borrow(|(counts, quantities)| match which {
            0 => Some(counts.stats_text()),
            1 => Some(quantities.stats_text()),
            2 => Some(all_stats_text(counts, quantities)),
            3 => Some(counts.stats_json(extra, quirks)),
            4 => Some(quantities.stats_json(extra, quirks)),
            _ => None,
        })
    });
    out.flatten().map_or(-1, text)
}

/// `WriteQuantityValuesToFile` of the `count` names in the byte buffer, NUL bytes between them, as text in the
/// byte buffer. Returns its length, the negative length of the reason, or -1 for another count of names.
#[no_mangle]
pub extern "C" fn sph_log_values(count: usize) -> i32 {
    let out = with_input(MAX_NAMES_BYTES, |names| {
        let names: Vec<&str> = match count {
            0 => Vec::new(),
            _ => names.split('\0').collect(),
        };
        let run = |(_, q): &(CountLogger, QuantityLogger)| q.values_text(&names);
        (names.len() == count).then(|| LOGS.with_borrow(run))
    });
    out.flatten().map_or(-1, reply)
}

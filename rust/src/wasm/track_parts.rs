//! Readers of the track shoe, sprocket and track assembly description files.
//! Each export reads the text input and returns the numbers of the matching
//! `to_numbers` method; zero numbers mean that the input was rejected.
use super::geometry::{DATA, INPUT};
use crate::driveline::track;
use std::collections::BTreeMap;

fn parse<T>(read: impl FnOnce(&str) -> Option<T>) -> Option<T> {
    INPUT.with_borrow(|bytes| read(std::str::from_utf8(bytes).ok()?))
}

fn publish(numbers: Vec<f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(numbers);
        data.len()
    })
}

/// Read a Chrono TrackShoeSinglePin or TrackShoeDoublePin file. Return the
/// numbers of [track::TrackShoe::to_numbers].
#[no_mangle]
pub extern "C" fn track_shoe() -> usize {
    parse(track::TrackShoe::from_json).map_or(0, |shoe| publish(shoe.to_numbers()))
}

/// Read a Chrono SprocketSinglePin or SprocketDoublePin file. Return the
/// numbers of [track::TrackSprocket::to_numbers].
#[no_mangle]
pub extern "C" fn track_sprocket() -> usize {
    parse(track::TrackSprocket::from_json).map_or(0, |sprocket| publish(sprocket.to_numbers()))
}

/// Read a Chrono TrackBrakeSimple or TrackBrakeShafts file. Return the numbers of
/// [track::TrackBrake::to_numbers].
#[no_mangle]
pub extern "C" fn track_brake() -> usize {
    parse(track::TrackBrake::from_json).map_or(0, |brake| publish(brake.to_numbers().to_vec()))
}

/// Read a Chrono TrackAssemblySinglePin or TrackAssemblyDoublePin file and
/// every part that it names. The input holds the assembly text, then pairs of a
/// file name and the text of that file, all separated by NUL characters. Return
/// the numbers of [track::TrackAssemblyParts::to_numbers].
#[no_mangle]
pub extern "C" fn track_assembly() -> usize {
    let parts = parse(|text| {
        let mut fields = text.split('\0');
        let description = track::TrackAssemblyDescription::from_json(fields.next()?)?;
        let rest: Vec<&str> = fields.collect();
        let (pairs, odd) = rest.as_chunks::<2>();
        let files: BTreeMap<&str, &str> = pairs.iter().map(|&[name, text]| (name, text)).collect();
        if !odd.is_empty() || files.len() != pairs.len() {
            return None;
        }
        description.load(|name| files.get(name).map(|&text| text.to_owned()))
    });
    parts.map_or(0, |parts| publish(parts.to_numbers()))
}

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

/// Read a Chrono TrackShoeBandBushing file. Return the numbers of
/// [track::BandShoe::to_numbers].
#[no_mangle]
pub extern "C" fn track_band_shoe() -> usize {
    parse(track::BandShoe::from_json).map_or(0, |shoe| publish(shoe.to_numbers()))
}

/// Read a Chrono SprocketBand file. Return eight numbers for each piece of the
/// tooth outline: 0, segment start xyz and end xyz, 0, or 1, arc origin xyz,
/// radius, first and second angle and the counterclockwise flag.
#[no_mangle]
pub extern "C" fn track_band_profile() -> usize {
    use crate::line_path::Piece;
    let pieces = parse(track::TrackSprocket::from_json).and_then(|s| s.band_profile());
    pieces.map_or(0, |pieces| {
        let mut out = Vec::with_capacity(8 * pieces.len());
        for piece in pieces {
            match piece {
                Piece::Segment { start, end } => {
                    out.extend([0., start.x, start.y, start.z, end.x, end.y, end.z, 0.]);
                }
                Piece::Arc {
                    origin,
                    radius,
                    angle1,
                    angle2,
                    counterclockwise,
                } => out.extend([
                    1.,
                    origin.position.x,
                    origin.position.y,
                    origin.position.z,
                    radius,
                    angle1,
                    angle2,
                    f64::from(counterclockwise),
                ]),
            }
        }
        publish(out)
    })
}

/// Torque of the bending spring of a segmented track. The numbers are the
/// stiffness, damping, preload, angle and rate. Return the torque, or zero
/// numbers for an invalid input.
#[no_mangle]
pub extern "C" fn track_bending_torque() -> usize {
    let torque = DATA.with_borrow(|data| {
        let &[stiffness, damping, preload, angle, rate] = data.as_slice() else {
            return None;
        };
        track::BendingSpring {
            stiffness,
            damping,
            preload,
        }
        .torque(angle, rate)
    });
    torque.map_or(0, |torque| publish(vec![torque]))
}

/// Run a track test rig data driver over a table of inputs. The text input is the
/// table. The numbers are the post count, the delay and then the times of the calls
/// in order. Return one row of [track::RigInputs::to_numbers] for each time, or no
/// numbers when the table or a time is rejected.
#[no_mangle]
pub extern "C" fn track_rig_data() -> usize {
    let input = DATA.with_borrow(|data| data.clone());
    let [posts, delay, times @ ..] = input.as_slice() else {
        return 0;
    };
    if !(1. ..=1e6).contains(posts) || posts.fract() != 0. {
        return 0;
    }
    let Some(mut driver) =
        parse(|text| track::TestRigDataDriver::from_text(text, *posts as usize, *delay))
    else {
        return 0;
    };
    let mut out = Vec::new();
    for &time in times {
        if driver.synchronize(time).is_none() {
            return 0;
        }
        out.extend(driver.inputs().to_numbers(*delay));
    }
    publish(out)
}

/// Run a track test rig road driver over a road profile. The text input is the
/// profile. The numbers are the speed, the delay, 1 for the speeds of the C++ code
/// ([track::TestRigRoadDriver::compiled_quirks]) or 0, the post count, the post
/// locations and then the times of the calls in order. The result has the format
/// of [track_rig_data].
#[no_mangle]
pub extern "C" fn track_rig_road() -> usize {
    let input = DATA.with_borrow(|data| data.clone());
    let [speed, delay, quirks, posts, rest @ ..] = input.as_slice() else {
        return 0;
    };
    if posts.fract() != 0. || *posts < 1. || *posts > rest.len() as f64 {
        return 0;
    }
    let (locations, times) = rest.split_at(*posts as usize);
    let Some(mut driver) =
        parse(|text| track::TestRigRoadDriver::from_text(text, *speed, locations, *delay))
    else {
        return 0;
    };
    driver.compiled_quirks = *quirks != 0.;
    let mut out = Vec::new();
    for &time in times {
        if driver.synchronize(time).is_none() {
            return 0;
        }
        out.extend(driver.inputs().to_numbers(*delay));
    }
    publish(out)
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

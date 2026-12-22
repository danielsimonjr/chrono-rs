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

/// Run a track test rig interactive driver through a script of key actions. The
/// numbers are the post count, the delay, 1 for the info message of the C++ code
/// ([track::TestRigInteractiveDriver::compiled_quirks]) or 0, and then one triple
/// of action, repeat count and argument per run. The actions are 0 next post,
/// 1 previous post, 2 increase post, 3 decrease post, 4 increase throttle, 5
/// decrease throttle, 6 synchronize at the argument time, 7 set the displacement
/// step and 8 set the throttle step. Return, after each run, the time, the started
/// and ended flags, the throttle, the active post, its displacement, the post that
/// the info message names, and the displacement and speed of each post; no numbers
/// when an input is rejected.
#[no_mangle]
pub extern "C" fn track_rig_interactive() -> usize {
    let input = DATA.with_borrow(|data| data.clone());
    let [posts, delay, quirks, script @ ..] = input.as_slice() else {
        return 0;
    };
    if !(1. ..=1e6).contains(posts) || posts.fract() != 0. || script.len() % 3 != 0 {
        return 0;
    }
    let Some(mut driver) = track::TestRigInteractiveDriver::new(*posts as usize, *delay) else {
        return 0;
    };
    driver.compiled_quirks = *quirks != 0.;
    let mut out = Vec::new();
    for &[op, count, arg] in script.as_chunks::<3>().0 {
        if !(0. ..=1e6).contains(&count) || count.fract() != 0. || op.fract() != 0. {
            return 0;
        }
        for _ in 0..count as usize {
            let done = match op as i64 {
                0 => {
                    driver.next_post();
                    true
                }
                1 => {
                    driver.previous_post();
                    true
                }
                2 => {
                    driver.increase_post();
                    true
                }
                3 => {
                    driver.decrease_post();
                    true
                }
                4 => {
                    driver.increase_throttle();
                    true
                }
                5 => {
                    driver.decrease_throttle();
                    true
                }
                6 => driver.synchronize(arg).is_some(),
                7 => driver.set_displacement_delta(arg).is_some(),
                8 => driver.set_throttle_delta(arg).is_some(),
                _ => false,
            };
            if !done {
                return 0;
            }
        }
        let inputs = driver.inputs();
        let message = driver.info_message();
        let named = message
            .rsplit(' ')
            .next()
            .and_then(|n| n.parse::<f64>().ok());
        out.extend([
            inputs.time,
            f64::from(inputs.started(driver.delay())),
            f64::from(inputs.ended),
            inputs.throttle,
            driver.current_post() as f64,
            driver.post(),
            named.unwrap_or(f64::NAN),
        ]);
        out.extend(&inputs.displacement);
        out.extend(&inputs.speed);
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

/// Read a Chrono TrackedVehicle file and every part file that it names, and place
/// the vehicle. The text input is the vehicle file followed by pairs of file name
/// and file text, all separated by NUL, as for [track_assembly]. The numbers are
/// the chassis reference frame: position xyz and rotation e0 e1 e2 e3. Return the
/// left and right offsets, the chassis mass, the numbers of
/// [track::TrackDriveline::to_numbers], and per side the shoe count and the world
/// positions of the sprocket gear and of the idler wheel.
#[no_mangle]
pub extern "C" fn track_vehicle() -> usize {
    let pose = DATA.with_borrow(|data| data.clone());
    let &[x, y, z, e0, e1, e2, e3] = pose.as_slice() else {
        return 0;
    };
    let chassis = crate::math::Frame {
        position: crate::math::Vec3::new(x, y, z),
        rotation: crate::math::Quat::new(e0, e1, e2, e3),
    };
    let parts = parse(|text| {
        let mut fields = text.split('\0');
        let description = track::TrackedVehicleDescription::from_json(fields.next()?)?;
        let rest: Vec<&str> = fields.collect();
        let (pairs, odd) = rest.as_chunks::<2>();
        let files: BTreeMap<&str, &str> = pairs.iter().map(|&[name, text]| (name, text)).collect();
        if !odd.is_empty() || files.len() != pairs.len() {
            return None;
        }
        description.load(|name| files.get(name).map(|&text| text.to_owned()))
    });
    let Some(parts) = parts else {
        return 0;
    };
    let Some(placed) = parts.placed(chassis) else {
        return 0;
    };
    let offsets = parts.description.offsets;
    let mut out = vec![offsets[0], offsets[1], parts.chassis.properties.mass];
    out.extend(parts.driveline.to_numbers());
    for (side, [gear, wheel]) in placed.into_iter().enumerate() {
        out.push(parts.tracks[side].description.shoes.count as f64);
        out.extend([gear.x, gear.y, gear.z, wheel.x, wheel.y, wheel.z]);
    }
    publish(out)
}

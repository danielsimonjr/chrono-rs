//! Readers of the track shoe, sprocket and track assembly description files.
//! Each export reads the text input and returns the numbers of the matching
//! `to_numbers` method; zero numbers mean that the input was rejected.
use super::geometry::{Input, DATA, INPUT};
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

/// The largest output of a track export that reads its numbers through [Input]: 2^20 numbers (8 MiB). With the
/// shared buffer at its largest (64 MiB) and a copy of the output in a manager, one call stays below 96 MiB.
pub(super) const MAX_OUTPUT: usize = 1 << 20;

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

/// Read a sprocket file. Return the mesh of [track::TrackSprocket::visualization_mesh] in the layout of
/// `surface_import`.
#[no_mangle]
pub extern "C" fn track_gear_mesh(radius: f64, width: f64, delta: f64) -> usize {
    parse(track::TrackSprocket::from_json)
        .and_then(|s| s.visualization_mesh(radius, width, delta))
        .map_or(0, super::connected::output_asset)
}

/// Read a Chrono TrackShoeBandBushing file. Return its mass in kg (tread and web) and the centre and the size of the
/// contact box of a web segment in m.
#[no_mangle]
pub extern "C" fn track_band_web() -> usize {
    parse(track::BandShoe::from_json).map_or(0, |shoe| {
        let web = shoe.web_contact_box();
        let (c, s) = (web.center, web.size);
        let mass = track::TrackShoe::Band(Box::new(shoe)).mass();
        publish(vec![mass, c.x, c.y, c.z, s.x, s.y, s.z])
    })
}

/// The color of band shoe `index` as three numbers.
#[no_mangle]
pub extern "C" fn track_band_color(index: usize) -> usize {
    publish(track::BandShoe::color(index).map(f64::from).to_vec())
}

fn text_out(text: String) -> usize {
    let n = text.len();
    INPUT.set(text.into_bytes());
    n
}

/// Read a Chrono TrackShoeBandBushing file. Leave its part name, the tread mesh name of TrackShoeBandBushing, in the
/// input buffer and return its length in bytes. 0, with the input unchanged, for a rejected input.
#[no_mangle]
pub extern "C" fn track_band_name() -> usize {
    parse(|text| {
        track::BandShoe::from_json(text)?;
        let file = crate::vehicle_json::Object::parse_vehicle(text)?;
        Some(file.string("Name")?.to_owned())
    })
    .map_or(0, text_out)
}

/// The mesh name on the first line of the input and a Chrono TrackShoeBandBushing file after it. Leave the text of
/// [track::BandShoe::tread_povray] (`povray`) or of [track::BandShoe::tread_wavefront], which does not hold the name,
/// in the input buffer and return its length in bytes. 0, with the input unchanged, for a rejected input.
#[no_mangle]
pub extern "C" fn track_band_tread(povray: bool) -> usize {
    let text = INPUT.with_borrow(|bytes| {
        let (name, json) = std::str::from_utf8(bytes).ok()?.split_once('\n')?;
        let shoe = track::BandShoe::from_json(json)?;
        if povray {
            shoe.tread_povray(name)
        } else {
            shoe.tread_wavefront()
        }
    });
    text.map_or(0, text_out)
}

/// Run a [track::TrackRigPlot] over the steps of a rig: the output step in s, the road wheel count (at most 64), then
/// per step the time after it, whether the driver has started (1 or 0) and the positions of the sprocket, the idler
/// wheel and the road wheels, at most [MAX_OUTPUT] numbers. Leave the text in the input buffer and return its length
/// plus 1, or 0 for a rejected input.
#[no_mangle]
pub extern "C" fn track_rig_plot() -> usize {
    let input = Input::take();
    let text = (|| {
        if input.len() > MAX_OUTPUT {
            return None;
        }
        let (&[step, wheels], rows) = input.split_first_chunk()?;
        if !(0. ..=64.).contains(&wheels) || wheels.fract() != 0. {
            return None;
        }
        let mut plot = track::TrackRigPlot::new(step)?;
        let rows = rows.chunks_exact(8 + 3 * wheels as usize);
        if !rows.remainder().is_empty() {
            return None;
        }
        for row in rows {
            let started = match row[1] {
                0. => false,
                1. => true,
                _ => return None,
            };
            if !row.iter().all(|v| v.is_finite()) {
                return None;
            }
            if plot.due(row[0], started) {
                let points: Vec<_> = row[2..]
                    .as_chunks::<3>()
                    .0
                    .iter()
                    .map(|&[x, y, z]| crate::math::Vec3::new(x, y, z))
                    .collect();
                plot.collect(row[0], points[0], points[1], &points[2..]);
            }
        }
        Some(plot.text().to_string())
    })();
    text.map_or(0, |text| text_out(text) + 1)
}

/// Leave [track::TestRigRoadDriver::INFO_MESSAGE] in the input buffer and return its length.
#[no_mangle]
pub extern "C" fn track_rig_road_message() -> usize {
    text_out(track::TestRigRoadDriver::INFO_MESSAGE.to_string())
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
    let input = Input::take();
    let [posts, delay, times @ ..] = &input[..] else {
        return 0;
    };
    // One row of 4 + 2 posts numbers per time, at most MAX_OUTPUT numbers in all.
    if !(1. ..=1e6).contains(posts)
        || posts.fract() != 0.
        || times.len().saturating_mul(4 + 2 * *posts as usize) > MAX_OUTPUT
    {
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
    input.publish_within(out, MAX_OUTPUT)
}

/// Run a track test rig road driver over a road profile. The text input is the
/// profile. The numbers are the speed, the delay, 1 for the speeds of the C++ code
/// ([track::TestRigRoadDriver::compiled_quirks]) or 0, the post count, the post
/// locations and then the times of the calls in order. The result has the format
/// of [track_rig_data].
#[no_mangle]
pub extern "C" fn track_rig_road() -> usize {
    let input = Input::take();
    let [speed, delay, quirks, posts, rest @ ..] = &input[..] else {
        return 0;
    };
    if posts.fract() != 0. || *posts < 1. || *posts > rest.len() as f64 {
        return 0;
    }
    let (locations, times) = rest.split_at(*posts as usize);
    // One row of 4 + 2 posts numbers per time, at most MAX_OUTPUT numbers in all.
    if times.len().saturating_mul(4 + 2 * locations.len()) > MAX_OUTPUT {
        return 0;
    }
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
    input.publish_within(out, MAX_OUTPUT)
}

/// The largest sum of the repeat counts of one [track_rig_interactive] call.
const RIG_REPEAT_LIMIT: f64 = (1 << 24) as f64;

/// Run a track test rig interactive driver through a script of key actions. The
/// numbers are the post count, the delay, 1 for the info message of the C++ code
/// ([track::TestRigInteractiveDriver::compiled_quirks]) or 0, and then one triple
/// of action, repeat count and argument per run. The actions are 0 next post,
/// 1 previous post, 2 increase post, 3 decrease post, 4 increase throttle, 5
/// decrease throttle, 6 synchronize at the argument time, 7 set the displacement
/// step and 8 set the throttle step. Return, after each run, the time, the started
/// and ended flags, the throttle, the active post, its displacement, the post that
/// the info message names, and the displacement and speed of each post; no numbers
/// when an input is rejected, when the output would pass 2^22 numbers or when the
/// repeat counts add up to more than 2^24.
#[no_mangle]
pub extern "C" fn track_rig_interactive() -> usize {
    let input = Input::take();
    let [posts, delay, quirks, script @ ..] = &input[..] else {
        return 0;
    };
    if !(1. ..=1e6).contains(posts) || posts.fract() != 0. || script.len() % 3 != 0 {
        return 0;
    }
    let Some(mut driver) = track::TestRigInteractiveDriver::new(*posts as usize, *delay) else {
        return 0;
    };
    driver.compiled_quirks = *quirks != 0.;
    // Bound the output (32 MiB) and the total repeat count of one call.
    let runs = script.as_chunks::<3>().0;
    let width = 7 + 2 * *posts as usize;
    let repeats: f64 = runs.iter().map(|&[_, count, _]| count.abs()).sum();
    if width.saturating_mul(runs.len()) > 1 << 22 || repeats.is_nan() || repeats > RIG_REPEAT_LIMIT
    {
        return 0;
    }
    let mut out = Vec::with_capacity(width * runs.len());
    for &[op, count, arg] in runs {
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
    input.publish_within(out, 1 << 22)
}

/// Build a track test rig on a track assembly file and run its input stage. The
/// text input is the assembly file followed by pairs of file name and file text,
/// all separated by NUL, as for [track_assembly]. The numbers are 1 with the track
/// shoes or 0, 1 for the inputs of the C++ code during the delay
/// ([track::TrackTestRig::compiled_quirks]) or 0, the ride height, the displacement
/// limit, the delay, the maximum torque, and then per step the time, the throttle,
/// the displacement and the speed of each post given by the driver before its
/// synchronization. Return the displacement offset, the ride height, the post
/// radius, the post count, per post its position xyz and driver location, and then
/// per step the throttle input, the axle load, and per post the displacement input,
/// the setpoint and the setpoint rate.
#[no_mangle]
pub extern "C" fn track_test_rig() -> usize {
    let input = Input::take();
    let [track, quirks, ride, limit, delay, torque, steps @ ..] = &input[..] else {
        return 0;
    };
    let parts = parse(catalog);
    let rig = parts.and_then(|parts| {
        let mut rig = track::TrackTestRig::new(&parts, *track != 0.)?;
        rig.compiled_quirks = *quirks != 0.;
        rig.set_initial_ride_height(*ride)?;
        rig.set_displacement_limit(*limit)?;
        rig.set_displacement_delay(*delay)?;
        rig.set_max_torque(*torque)?;
        Some(rig)
    });
    let Some(rig) = rig else {
        return 0;
    };
    let n = rig.posts().len();
    let width = 2 + 2 * n;
    // 4 n + 4 numbers, then 2 + 3 n per step: at most MAX_OUTPUT numbers in all.
    let rows = steps.len() / width;
    if steps.len() % width != 0
        || rows.saturating_mul(2 + 3 * n).saturating_add(4 + 4 * n) > MAX_OUTPUT
    {
        return 0;
    }
    let mut out = vec![
        rig.displacement_offset(),
        rig.ride_height(),
        rig.post_radius(),
        n as f64,
    ];
    for (p, l) in rig.posts().iter().zip(rig.driver_locations()) {
        out.extend([p.x, p.y, p.z, *l]);
    }
    for step in steps.chunks(width) {
        let inputs = track::RigInputs {
            displacement: step[2..2 + n].to_vec(),
            speed: step[2 + n..].to_vec(),
            throttle: step[1],
            time: step[0],
            ended: false,
        };
        let Some(command) = rig.advance(step[0], &inputs) else {
            return 0;
        };
        out.extend([command.throttle, command.axle_load]);
        for i in 0..n {
            out.extend([
                command.displacement[i],
                command.setpoint[i],
                command.setpoint_speed[i],
            ]);
        }
    }
    input.publish_within(out, MAX_OUTPUT)
}

// An assembly file followed by pairs of file name and file text, all separated by NUL.
pub(super) fn catalog(text: &str) -> Option<track::TrackAssemblyParts> {
    let mut fields = text.split('\0');
    let description = track::TrackAssemblyDescription::from_json(fields.next()?)?;
    let rest: Vec<&str> = fields.collect();
    let (pairs, odd) = rest.as_chunks::<2>();
    let files: BTreeMap<&str, &str> = pairs.iter().map(|&[name, text]| (name, text)).collect();
    if !odd.is_empty() || files.len() != pairs.len() {
        return None;
    }
    description.load(|name| files.get(name).map(|&text| text.to_owned()))
}

/// Largest contact count of one [track_rig_step] call, over all its steps.
const MAX_RIG_CONTACTS: usize = 4_096;
/// Largest step count of one [track_rig_step] call.
const MAX_RIG_STEPS: usize = 64;

// The commands and contacts of one step of [track_rig_step]: 2 n setpoints and rates, the axle
// load, the contact count m and 13 m numbers. Returns the step and the rest of the input.
fn rig_step_input<'a>(
    input: &'a [f64],
    n: usize,
    budget: &mut usize,
) -> Option<(track::RigCommand, Vec<crate::physics::Hit>, &'a [f64])> {
    let (setpoints, rest) = input.split_at_checked(n.checked_mul(2)?)?;
    let [load, count, rest @ ..] = rest else {
        return None;
    };
    if count.fract() != 0. || !(0. ..=*budget as f64).contains(count) {
        return None;
    }
    let m = *count as usize;
    *budget -= m;
    let (contacts, rest) = rest.split_at_checked(m.checked_mul(13)?)?;
    let index = |v: f64| (v.fract() == 0. && (0. ..1e9).contains(&v)).then_some(v as usize);
    let mut hits = Vec::with_capacity(m);
    for c in contacts.as_chunks::<13>().0 {
        let v = |i: usize| crate::math::Vec3::new(c[i], c[i + 1], c[i + 2]);
        hits.push(crate::physics::Hit {
            a: index(c[0])?,
            b: index(c[1])?,
            contact: crate::geometry::Contact {
                point_a: v(2),
                point_b: v(5),
                normal: v(8),
                depth: c[11],
                effective_radius: c[12],
            },
        });
    }
    let command = track::RigCommand {
        setpoint: setpoints[..n].to_vec(),
        setpoint_speed: setpoints[n..].to_vec(),
        displacement: vec![0.; n],
        throttle: 0.,
        axle_load: *load,
    };
    Some((command, hits, rest))
}

/// Build the solved track test rig ([track::RigDynamics]) of a single-pin, double-pin or band assembly with
/// its shoes, from the text input of [track_test_rig], and take k steps in a row from its
/// initial state. The numbers are the ride height, the displacement limit, the delay,
/// the maximum torque, the step in s, the initial axle shaft speed in rad/s, the minimum
/// bounce speed in m/s ([track::RigDynamics::set_min_bounce_speed]), 1 for the compiled
/// behaviour or 0 for the documented one ([track::TrackTestRig::compiled_quirks]: the mass,
/// the actuator offset of a distance idler, the inertia of a double connector), the solver
/// iterations ([track::RigDynamics::set_max_iterations]), the post count n, the step count k (1 to 64),
/// the count of the bodies that start in motion (at most 65,536) and per such body its index, its
/// velocity in m/s and its angular velocity in rad/s in world axes, then per step the n setpoints in m, their n rates
/// in m/s, the axle load in N·m, the contact count m and per contact the two body indices,
/// the witness points on A and B, the unit normal from A to B, the signed distance and the
/// effective radius (13 numbers). One call takes at most 4,096 contacts in all. Return the body
/// count and the tension count (the shoe count for a chain with bushings, otherwise 0), then per
/// step, per body its position, rotation (w, x, y, z), velocity and angular velocity in
/// world axes (13 numbers), then the tensioner length, rate and force
/// ([track::TensionerLink::state]), the axle speed, the
/// rig mass ([track::RigDynamics::mass], 0 when compiled), and per post the marker distance
/// and the actuator force, and the tension of each shoe ([track::RigDynamics::tension]) as 3
/// numbers in N. Returns 0 for invalid input or a failed step.
#[no_mangle]
pub extern "C" fn track_rig_step() -> usize {
    let input = Input::take();
    let [ride, limit, delay, torque, dt, speed, bounce, quirks, iterations, n, k, moving, rest @ ..] =
        &input[..]
    else {
        return 0;
    };
    if moving.fract() != 0. || !(0. ..=65_536.).contains(moving) {
        return 0;
    }
    let Some((moving, rest)) = rest.split_at_checked(7 * *moving as usize) else {
        return 0;
    };
    if iterations.fract() != 0. || !(1. ..=4096.).contains(iterations) {
        return 0;
    }
    if *quirks != 0. && *quirks != 1. {
        return 0;
    }
    let mut rest = rest;
    if n.fract() != 0. || !(1. ..=4096.).contains(n) {
        return 0;
    }
    if k.fract() != 0. || !(1. ..=MAX_RIG_STEPS as f64).contains(k) {
        return 0;
    }
    let n = *n as usize;
    let mut budget = MAX_RIG_CONTACTS;
    let mut steps = Vec::new();
    for _ in 0..*k as usize {
        let Some((command, hits, tail)) = rig_step_input(rest, n, &mut budget) else {
            return 0;
        };
        steps.push((command, hits));
        rest = tail;
    }
    if !rest.is_empty() {
        return 0;
    }
    let out = parse(catalog).and_then(|parts| {
        let mut rig = track::TrackTestRig::new(&parts, true)?;
        rig.compiled_quirks = *quirks == 1.;
        rig.set_initial_ride_height(*ride)?;
        rig.set_displacement_limit(*limit)?;
        rig.set_displacement_delay(*delay)?;
        rig.set_max_torque(*torque)?;
        let mut rig = track::RigDynamics::new(&parts, rig, true)?;
        (rig.posts.len() == n && speed.is_finite()).then_some(())?;
        rig.set_min_bounce_speed(*bounce)?;
        rig.set_max_iterations(*iterations as usize)?;
        rig.train.shafts[0].speed = *speed;
        for &[id, vx, vy, vz, wx, wy, wz] in moving.as_chunks::<7>().0 {
            let v = crate::math::Vec3::new(vx, vy, vz);
            let w = crate::math::Vec3::new(wx, wy, wz);
            let index = id.fract() == 0. && (0. ..65_536.).contains(&id);
            if !index || !v.is_finite() || !w.is_finite() {
                return None;
            }
            let body = rig.world.body_mut(id as usize)?;
            body.velocity = v;
            body.angular_velocity = w;
        }
        let tensions = rig.tension(0).map_or(0, |_| rig.assembly.shoes.len());
        let mut out = vec![rig.world.bodies().len() as f64, tensions as f64];
        for (command, hits) in &steps {
            rig.advance(*dt, command, hits)?;
            for b in rig.world.bodies() {
                let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
                out.extend([
                    p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
                ]);
            }
            out.extend(rig.assembly.tensioner.state(&rig.world)?);
            out.push(rig.train.shafts[0].speed);
            out.push(rig.mass());
            for i in 0..n {
                out.extend([rig.actuator_marker_dist(i)?, rig.actuator_force(i)?]);
            }
            for i in 0..tensions {
                let f = rig.tension(i)?;
                out.extend([f.x, f.y, f.z]);
            }
        }
        Some(out)
    });
    out.map_or(0, |out| input.publish_within(out, MAX_OUTPUT))
}

/// ChPart inertia properties of the parts of the track assembly of the rig of the catalog
/// text input (as for [track_rig_step]), after Initialize. The number input is one flag:
/// 1 for the compiled assembly inertia ([track::TrackAssembly::inertia] with
/// `compiled_quirks`) and connector inertia ([track::DoublePinShoeSpec::connector_body]), 0 for
/// the documented ones. Return per part 26 numbers: the kind (0
/// sprocket, 1 brake, 2 idler, 3 idler wheel, 4 suspension, 5 road wheel, 6 roller, 7 shoe,
/// 8 track assembly), the index, the mass in kg, the transform position in m and rotation
/// (w, x, y, z), the COM frame in the part frame (position and rotation) and the inertia in
/// kg·m² (row-major 3x3). Returns 0 for invalid input.
#[no_mangle]
pub extern "C" fn track_rig_inertia() -> usize {
    let input = Input::take();
    let [quirks] = input[..] else {
        return 0;
    };
    if quirks != 0. && quirks != 1. {
        return 0;
    }
    let out = parse(catalog).and_then(|parts| {
        let mut rig = track::TrackTestRig::new(&parts, true)?;
        rig.compiled_quirks = quirks == 1.;
        let rig = track::RigDynamics::new(&parts, rig, true)?;
        let (a, w) = (&rig.assembly, &rig.world);
        let mut list = vec![
            (0, 0, a.sprocket_inertia(w)?),
            (1, 0, a.brake_inertia()),
            (2, 0, a.idler_inertia(w)?),
            (3, 0, a.idler_wheel_inertia(w)?),
        ];
        for i in 0..a.arms.len() {
            list.push((4, i, a.suspension_inertia(w, i)?));
            list.push((5, i, a.road_wheel_inertia(w, i)?));
        }
        for i in 0..a.rollers.len() {
            list.push((6, i, a.roller_inertia(w, i)?));
        }
        for i in 0..a.shoes.len() {
            list.push((7, i, a.shoe_inertia(w, i)?));
        }
        list.push((8, 0, a.inertia(w, quirks == 1.)?));
        let mut out = Vec::with_capacity(26 * list.len());
        for (kind, index, p) in list {
            out.extend([f64::from(kind), index as f64, p.mass]);
            for f in [p.transform, p.com] {
                let (x, q) = (f.position, f.rotation);
                out.extend([x.x, x.y, x.z, q.w, q.x, q.y, q.z]);
            }
            out.extend(p.inertia.as_flattened());
        }
        Some(out)
    });
    out.map_or(0, |out| input.publish_within(out, MAX_OUTPUT))
}

/// [track::TrackAssembly::record] of the track assembly of a rig after Initialize: the text input is
/// the JSON of the [crate::vehicle_core::record::TrackNames], the byte 1 and the catalog of
/// [track_rig_step]; it receives the JSON of the [crate::vehicle_core::record::TrackRecord].
/// Returns the length in bytes, or -1 with nothing changed for an invalid catalog, names that do not
/// cover the parts or a text above 1 MiB.
#[no_mangle]
pub extern "C" fn track_rig_record() -> i32 {
    let answer = parse(|text| {
        let (names, files) = text.split_once('\u{1}').filter(|_| text.len() <= 1 << 20)?;
        let names = crate::json::Value::parse(names)?;
        let names = crate::vehicle_core::record::TrackNames::from_value(&names)?;
        let parts = catalog(files)?;
        let rig = track::TrackTestRig::new(&parts, true)?;
        let rig = track::RigDynamics::new(&parts, rig, true)?;
        let record = rig.assembly.record(&rig.world, &parts, &names)?;
        Some(record.to_value().to_text())
    });
    let Some(size) = answer.as_ref().and_then(|a| i32::try_from(a.len()).ok()) else {
        return -1;
    };
    INPUT.set(answer.unwrap_or_default().into_bytes());
    size
}

/// `ChTrackTestRigDriver::LogInit` and `Log` of the data driver of the text input (a table
/// as for [track::TestRigDataDriver::from_text]): the numbers are the post count n (1 to
/// 4,096), the delay in s, the time count k (1 to 4,096; (n + 2) k at most 262,144) and k
/// times. The text input receives the header and the line that `Log` appends after
/// `Synchronize` at each time.
/// Returns its length in bytes, or 0 for rejected input.
#[no_mangle]
pub extern "C" fn track_rig_log() -> usize {
    let input = Input::take();
    let [n, delay, k, times @ ..] = &input[..] else {
        return 0;
    };
    let valid = |v: f64| v.fract() == 0. && (1. ..=4096.).contains(&v);
    // At most 262,144 numbers in the log (about 3.7 MB of text).
    if !valid(*n) || !valid(*k) || times.len() != *k as usize || (*n + 2.) * *k > 262_144. {
        return 0;
    }
    let text = parse(|text| {
        let mut driver = track::TestRigDataDriver::from_text(text, *n as usize, *delay)?;
        let mut log = driver.inputs().log_header();
        for &t in times {
            driver.synchronize(t)?;
            log.push_str(&driver.inputs().log_line(t));
        }
        Some(log)
    });
    text.map_or(0, |text| {
        let size = text.len();
        INPUT.with_borrow_mut(|bytes| *bytes = text.into_bytes());
        size
    })
}

/// The primitive visualization shapes of the track assembly of the catalog text input (as for
/// [track_rig_step]), with the body indices of the rig ([track::TrackAssembly::visuals]). The number
/// input is 7 flags: draw the sprocket, the idler, the suspensions, the idler wheel, the road
/// wheels, the rollers and the shoes. Return the shape count, then per shape its length in numbers,
/// the body, the type, 1 with a color or 0, red, green, blue, and by type: 0 a sphere (center, radius),
/// 1 a box (position, rotation wxyz, edge lengths), 2 a cylinder (two end points, radius), 3 a sprocket
/// outline (position, rotation, piece count), 4 a mesh (vertex count, vertices, triangles). Then the
/// tensioner and the shock of each suspension: 0 for none, 1 for a line, 2 for a coil, with its radius,
/// resolution and turns (4 numbers each). Returns 0 for invalid input.
#[no_mangle]
pub extern "C" fn track_rig_visuals() -> usize {
    use track::{VisualLink, VisualShape};
    let input = Input::take();
    let Ok(flags) = <[f64; 7]>::try_from(&input[..]) else {
        return 0;
    };
    if flags.iter().any(|&f| f != 0. && f != 1.) {
        return 0;
    }
    let [sprocket, idler, suspension, idler_wheel, road_wheel, roller, shoe] =
        flags.map(|f| f == 1.);
    let select = track::VisualSelection {
        sprocket,
        idler,
        suspension,
        idler_wheel,
        road_wheel,
        roller,
        shoe,
    };
    let visuals = parse(catalog).and_then(|parts| {
        let rig = track::TrackTestRig::new(&parts, true)?;
        let rig = track::RigDynamics::new(&parts, rig, true)?;
        rig.assembly.visuals(&parts, select)
    });
    let Some(visuals) = visuals else {
        return 0;
    };
    let v3 = |v: crate::math::Vec3| [v.x, v.y, v.z];
    let mut out = vec![visuals.parts.len() as f64];
    for part in &visuals.parts {
        let start = out.len();
        let color = part.color.map_or([0.; 3], |c| c.map(f64::from));
        out.extend([0., part.body as f64, 0., f64::from(part.color.is_some())]);
        out.extend(color);
        let mut pose = |f: crate::math::Frame| {
            out.extend(v3(f.position));
            out.extend([f.rotation.w, f.rotation.x, f.rotation.y, f.rotation.z]);
        };
        let kind = match &part.shape {
            VisualShape::Sphere { center, radius } => {
                out.extend(v3(*center));
                out.push(*radius);
                0.
            }
            VisualShape::Box { frame, size } => {
                pose(*frame);
                out.extend(v3(*size));
                1.
            }
            VisualShape::Cylinder { ends, radius } => {
                out.extend(ends.map(v3).as_flattened());
                out.push(*radius);
                2.
            }
            VisualShape::Outline { frame, pieces } => {
                pose(*frame);
                out.push(*pieces as f64);
                3.
            }
            VisualShape::Mesh { vertices, faces } => {
                out.push(vertices.len() as f64);
                out.extend(vertices.iter().flat_map(|&v| v3(v)));
                out.extend(faces.as_flattened().iter().map(|&i| i as f64));
                4.
            }
        };
        out[start + 2] = kind;
        out[start] = (out.len() - start) as f64;
    }
    for link in core::iter::once(&visuals.tensioner).chain(&visuals.shocks) {
        out.extend(match *link {
            None => [0.; 4],
            Some(VisualLink::Segment) => [1., 0., 0., 0.],
            Some(VisualLink::Spring {
                radius,
                resolution,
                turns,
            }) => [2., radius, resolution as f64, turns],
        });
    }
    input.publish_within(out, MAX_OUTPUT)
}

/// Contacts of a band sprocket with one tread body ([track::BandContacts]). The text input is a
/// SprocketBand file, NUL and a TrackShoeBandBushing file. The numbers are the gear pose and the
/// tread pose (each position xyz and rotation wxyz), 1 or 0 for the guide pin contact, and 1 for the
/// compiled height of the tooth tip or 0 for the documented one. Return the contact count, then per
/// contact its feature (0 tip, 1 and 2 the +X and -X flank, 3 guide pin), the points on the gear and
/// on the tread, the normal from the gear to the tread and the signed distance (11 numbers).
/// Returns 0 for invalid input.
#[no_mangle]
pub extern "C" fn track_band_sprocket() -> usize {
    let input = Input::take();
    let Ok(v) = <[f64; 16]>::try_from(&input[..]) else {
        return 0;
    };
    if v[14..].iter().any(|&f| f != 0. && f != 1.) {
        return 0;
    }
    let frame = |r: &[f64]| crate::math::Frame {
        position: crate::math::Vec3::new(r[0], r[1], r[2]),
        rotation: crate::math::Quat::new(r[3], r[4], r[5], r[6]),
    };
    let hits = parse(|text| {
        let (gear, shoe) = text.split_once('\0')?;
        let gear = track::TrackSprocket::from_json(gear)?;
        let mut profiles = track::BandContacts::new(&gear, &track::BandShoe::from_json(shoe)?)?;
        profiles.compiled_quirks = v[15] == 1.;
        profiles.contacts(frame(&v[..7]), frame(&v[7..14]), v[14] == 1.)
    });
    hits.map_or(0, |hits| {
        let mut out = vec![hits.len() as f64];
        for h in &hits {
            let c = h.contact;
            out.push(f64::from(h.feature as u8));
            for p in [c.point_a, c.point_b, c.normal] {
                out.extend([p.x, p.y, p.z]);
            }
            out.push(c.depth);
        }
        input.publish_within(out, MAX_OUTPUT)
    })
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
    let Ok([x, y, z, e0, e1, e2, e3]) =
        DATA.with_borrow(|data| <[f64; 7]>::try_from(data.as_slice()))
    else {
        return 0;
    };
    let chassis = crate::math::Frame {
        position: crate::math::Vec3::new(x, y, z),
        rotation: crate::math::Quat::new(e0, e1, e2, e3),
    };
    let Some(parts) = vehicle_parts() else {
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

// The vehicle file and its part files in the text input, as for [track_vehicle].
fn vehicle_parts() -> Option<track::TrackedVehicleParts> {
    with_vehicle_files(|json, read| track::TrackedVehicleDescription::from_json(json)?.load(read))
}

pub(super) fn with_vehicle_files<T>(
    f: impl FnOnce(&str, &mut dyn FnMut(&str) -> Option<String>) -> Option<T>,
) -> Option<T> {
    parse(|text| {
        let mut fields = text.split('\0');
        let json = fields.next()?;
        let rest: Vec<&str> = fields.collect();
        let (pairs, odd) = rest.as_chunks::<2>();
        let files: BTreeMap<&str, &str> = pairs.iter().map(|&[name, text]| (name, text)).collect();
        if !odd.is_empty() || files.len() != pairs.len() {
            return None;
        }
        f(json, &mut |name| {
            files.get(name).map(|&text| text.to_owned())
        })
    })
}

/// Every body of the vehicle of [track_vehicle] after Initialize at the chassis
/// reference frame of the numbers, from
/// [track::TrackedVehicleParts::bodies]: per body the side (-1 chassis, 0 left,
/// 1 right), the kind (the order of [track::BodyKind] from 0), the index, the mass
/// in kg, the world centre of mass xyz and the reference frame position xyz in m
/// and rotation e0 e1 e2 e3. Return 0 for invalid input.
#[no_mangle]
pub extern "C" fn track_vehicle_bodies() -> usize {
    let Ok([x, y, z, e0, e1, e2, e3]) =
        DATA.with_borrow(|data| <[f64; 7]>::try_from(data.as_slice()))
    else {
        return 0;
    };
    let chassis = crate::math::Frame {
        position: crate::math::Vec3::new(x, y, z),
        rotation: crate::math::Quat::new(e0, e1, e2, e3),
    };
    let Some(bodies) = vehicle_parts().and_then(|parts| parts.bodies(chassis)) else {
        return 0;
    };
    let mut out = Vec::with_capacity(14 * bodies.len());
    for b in bodies {
        let (p, q, c) = (b.frame.position, b.frame.rotation, b.com);
        out.extend([
            b.side.map_or(-1., |s| s as f64),
            b.kind as usize as f64,
            b.index as f64,
        ]);
        out.extend([b.mass, c.x, c.y, c.z, p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
    }
    publish(out)
}

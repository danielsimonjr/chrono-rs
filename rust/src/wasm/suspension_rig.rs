//! The drivers of the suspension test rig of a wheeled vehicle. Each export reads
//! its numbers from DATA and, for the data driver, the table from the text input,
//! and returns rows of [crate::wheeled::SuspensionRigInputs::to_numbers]; zero numbers
//! mean that the input was rejected. A rejected call leaves DATA as it was ([Input]).
use super::geometry::{Input, DATA, INPUT};
use crate::wheeled::{SuspensionRigDataDriver, SuspensionRigInteractiveDriver};

/// The largest table text of [suspension_rig_data] in bytes.
const TABLE_TEXT_LIMIT: usize = 1 << 20;
/// The largest axle count of one call.
const AXLE_LIMIT: f64 = 64.;
/// The largest output of one call in numbers (32 MiB).
const OUTPUT_LIMIT: usize = 1 << 22;
/// The largest sum of the repeat counts of one [suspension_rig_interactive] call.
const REPEAT_LIMIT: f64 = (1 << 24) as f64;

/// Move the result into DATA without a copy, which keeps the largest call below
/// 96 MiB of memory.
fn publish(numbers: Vec<f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        *data = numbers;
        data.len()
    })
}

fn axles(value: f64) -> Option<usize> {
    ((1. ..=AXLE_LIMIT).contains(&value) && value.fract() == 0.).then_some(value as usize)
}

/// Run a suspension test rig data driver over a table. The text input is the table
/// (at most 1 MiB). The numbers are the axle count (1 to 64), the delay in s and then
/// the times of the calls in order. Return one row of
/// [crate::wheeled::SuspensionRigInputs::to_numbers] for each time, or no numbers when the
/// table or a time is rejected or the output would pass 2^22 numbers.
#[no_mangle]
pub extern "C" fn suspension_rig_data() -> usize {
    let input = Input::take();
    let [axles, delay, times @ ..] = &input[..] else {
        return 0;
    };
    let Some(axles) = self::axles(*axles) else {
        return 0;
    };
    if (4 + 4 * axles).saturating_mul(times.len()) > OUTPUT_LIMIT {
        return 0;
    }
    let driver = INPUT.with_borrow(|bytes| {
        if bytes.len() > TABLE_TEXT_LIMIT {
            return None;
        }
        SuspensionRigDataDriver::from_text(std::str::from_utf8(bytes).ok()?, axles, *delay)
    });
    let Some(mut driver) = driver else {
        return 0;
    };
    let mut out = Vec::with_capacity((4 + 4 * axles) * times.len());
    for &time in times {
        if driver.synchronize(time).is_none() {
            return 0;
        }
        out.extend(driver.inputs().to_numbers(*delay));
    }
    input.publish_within(out, OUTPUT_LIMIT)
}

/// Run a suspension test rig interactive driver through a script. The numbers are
/// the axle count (1 to 64), the delay in s, and then one triple of action, repeat
/// count and argument per run. The actions are 0 next axle, 1 previous axle,
/// 2 increment left, 3 decrement left, 4 increment right, 5 decrement right,
/// 6 increment steering, 7 decrement steering, 8 synchronize at the argument time,
/// 9 set the displacement step, 10 set the steering step, 11 set the left input of
/// the active axle to the argument in [-0.5, 0.5], 12 set its right input in
/// [-1, 1] and 13 set the steering in [-0.3, 0.8]. Return, after each run, the
/// active axle, its left and right input and the numbers of
/// [crate::wheeled::SuspensionRigInputs::to_numbers]; no numbers when an input is rejected,
/// when the output would pass 2^22 numbers or when the repeat counts add up to
/// more than 2^24.
#[no_mangle]
pub extern "C" fn suspension_rig_interactive() -> usize {
    let input = Input::take();
    let [axles, delay, script @ ..] = &input[..] else {
        return 0;
    };
    let Some(axles) = self::axles(*axles) else {
        return 0;
    };
    if script.len() % 3 != 0 {
        return 0;
    }
    let Some(mut driver) = SuspensionRigInteractiveDriver::new(axles, *delay) else {
        return 0;
    };
    let runs = script.as_chunks::<3>().0;
    let width = 7 + 4 * axles;
    let repeats: f64 = runs.iter().map(|&[_, count, _]| count.abs()).sum();
    if width.saturating_mul(runs.len()) > OUTPUT_LIMIT || repeats.is_nan() || repeats > REPEAT_LIMIT
    {
        return 0;
    }
    let mut out = Vec::with_capacity(width * runs.len());
    for &[op, count, arg] in runs {
        if !(0. ..=REPEAT_LIMIT).contains(&count) || count.fract() != 0. || op.fract() != 0. {
            return 0;
        }
        for _ in 0..count as usize {
            if run(&mut driver, op as i64, arg).is_none() {
                return 0;
            }
        }
        out.extend([driver.active_axle() as f64, driver.left(), driver.right()]);
        out.extend(driver.inputs().to_numbers(driver.delay()));
    }
    input.publish_within(out, OUTPUT_LIMIT)
}

fn run(driver: &mut SuspensionRigInteractiveDriver, op: i64, arg: f64) -> Option<()> {
    let axle = driver.active_axle();
    match op {
        0 => driver.next_axle(),
        1 => driver.previous_axle(),
        2 => driver.increment_left(),
        3 => driver.decrement_left(),
        4 => driver.increment_right(),
        5 => driver.decrement_right(),
        6 => driver.increment_steering(),
        7 => driver.decrement_steering(),
        8 => driver.synchronize(arg)?,
        9 => driver.set_displacement_delta(arg)?,
        10 => driver.set_steering_delta(arg)?,
        11 => driver.set_left(axle, arg, -0.5, 0.5)?,
        12 => driver.set_right(axle, arg, -1., 1.)?,
        13 => driver.set_steering(arg, -0.3, 0.8)?,
        _ => return None,
    }
    Some(())
}

/// `ChSuspensionTestRig` file constructor: read the `SuspensionTestRig` JSON text of the
/// text input (at most 1 MiB). DATA receives the displacement limit in m, the ride height in
/// m (-1 when absent), the length in bytes of the vehicle file name, then the count and the
/// indices of the test axles, of the test steering mechanisms and of the test subchassis; the
/// text input receives the vehicle file name.
/// Returns the number count, or zero for a rejected file.
#[no_mangle]
pub extern "C" fn suspension_rig_spec() -> usize {
    use crate::wheeled::SuspensionRigSpec;
    let spec = INPUT.with_borrow(|bytes| {
        if bytes.len() > TABLE_TEXT_LIMIT {
            return None;
        }
        SuspensionRigSpec::from_json(std::str::from_utf8(bytes).ok()?)
    });
    let Some(spec) = spec else {
        return 0;
    };
    let name = spec.vehicle_file.into_bytes();
    let mut out = vec![spec.displacement_limit, spec.ride_height, name.len() as f64];
    for list in [&spec.axles, &spec.steerings, &spec.subchassis] {
        out.push(list.len() as f64);
        out.extend(list.iter().map(|&i| i as f64));
    }
    INPUT.with_borrow_mut(|bytes| *bytes = name);
    publish(out)
}

/// `ChSuspensionTestRigDriver::Log`: DATA holds the time in s, the steering, the axle count
/// (1 to 64), then the left and the right input of each axle. The text input receives the
/// line that `Log` appends. Returns its length in bytes, or zero for rejected input (a
/// time that is not finite, which Chrono writes as `nan` or `inf`).
#[no_mangle]
pub extern "C" fn suspension_rig_log() -> usize {
    use crate::wheeled::SuspensionRigInteractiveDriver;
    let input = Input::take();
    let [time, steering, n, values @ ..] = &input[..] else {
        return 0;
    };
    let Some(n) = axles(*n) else {
        return 0;
    };
    if values.len() != 2 * n || !time.is_finite() {
        return 0;
    }
    let Some(mut driver) = SuspensionRigInteractiveDriver::new(n, 0.) else {
        return 0;
    };
    let (left, right) = values.split_at(n);
    let wide = f64::INFINITY;
    for i in 0..n {
        if driver.set_left(i, left[i], -wide, wide).is_none()
            || driver.set_right(i, right[i], -wide, wide).is_none()
        {
            return 0;
        }
    }
    if driver.set_steering(*steering, -wide, wide).is_none() {
        return 0;
    }
    let line = driver.inputs().log_line(*time).into_bytes();
    let size = line.len();
    INPUT.with_borrow_mut(|bytes| *bytes = line);
    size
}

/// Build a suspension test rig and run its input stage. The numbers are the kind
/// (0 platform, 1 pushrod), 1 for the wheel travel reference of the C++ code
/// ([crate::wheeled::SuspensionTestRig::compiled_quirks]) or 0, the axle count n
/// (1 to 64), the displacement limit, the ride height, per axle the left and right
/// spindle xyz and the tire radius, and then per step the time, the time after the
/// step, the driver steering and per axle the driver left and right inputs and
/// rates, the left and right spindle z before the step, the left and right post z
/// before the step, the left and right spindle z after the step, the two heights
/// of `GetRideHeight` (posts or spindles) after the step and the tire radius after
/// the step. Return the delay, per axle the offset and the left and right post xyz,
/// and then per step the steering passed to the vehicle and per axle the left and
/// right inputs kept, the left and right setpoints, their rates, the left and right
/// wheel travel, the ride height and the terrain height under the left and right
/// spindle. No numbers when an input is rejected or the output would pass 2^22
/// numbers.
#[no_mangle]
pub extern "C" fn suspension_test_rig() -> usize {
    use crate::math::Vec3;
    use crate::wheeled::{
        SuspensionRigAxle, SuspensionRigInputs, SuspensionRigKind, SuspensionTestRig,
    };
    let input = Input::take();
    let [kind, quirks, n, limit, ride, rest @ ..] = &input[..] else {
        return 0;
    };
    let Some(n) = axles(*n) else {
        return 0;
    };
    let kind = match *kind {
        0. => SuspensionRigKind::Platform,
        1. => SuspensionRigKind::Pushrod,
        _ => return 0,
    };
    if rest.len() < 7 * n || (rest.len() - 7 * n) % (3 + 13 * n) != 0 {
        return 0;
    }
    let (layout, steps) = rest.split_at(7 * n);
    let width = 1 + 11 * n;
    let count = steps.len() / (3 + 13 * n);
    if (1 + 7 * n).saturating_add(width.saturating_mul(count)) > OUTPUT_LIMIT {
        return 0;
    }
    let list: Vec<SuspensionRigAxle> = layout
        .as_chunks::<7>()
        .0
        .iter()
        .map(|&[x0, y0, z0, x1, y1, z1, radius]| SuspensionRigAxle {
            spindle: [Vec3::new(x0, y0, z0), Vec3::new(x1, y1, z1)],
            tire_radius: radius,
        })
        .collect();
    let Some(mut rig) = SuspensionTestRig::new(kind, &list, *limit, *ride) else {
        return 0;
    };
    rig.compiled_quirks = *quirks != 0.;
    let mut out = Vec::with_capacity(1 + 7 * n + width * count);
    out.push(rig.delay());
    for i in 0..n {
        out.push(rig.offsets()[i]);
        for p in rig.posts(i).into_iter().flatten() {
            out.extend([p.x, p.y, p.z]);
        }
    }
    for s in steps.chunks_exact(3 + 13 * n) {
        let [time, after, steering] = [s[0], s[1], s[2]];
        let a = |i: usize, k: usize| s[3 + 13 * i + k];
        let driver = SuspensionRigInputs {
            steering,
            left: (0..n).map(|i| a(i, 0)).collect(),
            right: (0..n).map(|i| a(i, 1)).collect(),
            left_speed: (0..n).map(|i| a(i, 2)).collect(),
            right_speed: (0..n).map(|i| a(i, 3)).collect(),
            time,
            ended: false,
        };
        let spindles: Vec<[f64; 2]> = (0..n).map(|i| [a(i, 4), a(i, 5)]).collect();
        let posts: Vec<[f64; 2]> = (0..n).map(|i| [a(i, 6), a(i, 7)]).collect();
        let Some(step) = rig.advance(time, &driver, &spindles) else {
            return 0;
        };
        out.push(step.steering);
        for (i, axle) in list.iter().enumerate() {
            out.extend(step.inputs[i]);
            out.extend(step.setpoint[i]);
            out.extend(step.setpoint_speed[i]);
            for side in 0..2 {
                let Some(travel) = rig.wheel_travel(i, side, after, a(i, 8 + side)) else {
                    return 0;
                };
                out.push(travel);
            }
            let Some(height) = rig.ride_height(i, [a(i, 10), a(i, 11)], a(i, 12)) else {
                return 0;
            };
            out.push(height);
            for p in axle.spindle {
                let Some(h) = rig.terrain_height(p.x, p.y, &posts) else {
                    return 0;
                };
                out.push(h);
            }
        }
    }
    input.publish_within(out, OUTPUT_LIMIT)
}

use crate::{
    math::Vec3,
    wheel::Side,
    wheeled::{RigPlot, RigPlotSample, SuspensionRigAxle, SuspensionRigKind, SuspensionTestRig},
};

/// The header that `ChSuspensionTestRigDriver::LogInit` writes, in INPUT. Returns
/// its length.
#[no_mangle]
pub extern "C" fn suspension_rig_log_header() -> usize {
    let text = crate::wheeled::SuspensionRigInputs::LOG_HEADER;
    INPUT.set(text.as_bytes().to_vec());
    text.len()
}

thread_local! {
    static PLOT: std::cell::RefCell<Option<RigPlot>> = const { std::cell::RefCell::new(None) };
}

/// `SetPlotOutput` for a rig with `axle_count` tested axles and a step in s.
/// False keeps the previous rows.
#[no_mangle]
pub extern "C" fn suspension_rig_plot(axle_count: u32, step: f64) -> bool {
    let plot = RigPlot::new(axle_count as usize, step);
    let ok = plot.is_some();
    if ok {
        PLOT.set(plot);
    }
    ok
}

/// Whether a row is due after the step that ends at `time`: 1 or 0, or -1
/// without a plot.
#[no_mangle]
pub extern "C" fn suspension_rig_plot_due(time: f64, started: bool) -> i32 {
    PLOT.with_borrow_mut(|p| p.as_mut().map_or(-1, |p| i32::from(p.due(time, started))))
}

/// Append one row to every file. DATA holds, for the left and the right side of
/// each axle, the twelve numbers of [RigPlotSample] before the forces, the counts
/// of forces and torques and those values.
#[no_mangle]
pub extern "C" fn suspension_rig_plot_collect() -> bool {
    let input = Input::take();
    let mut rest = &input[..];
    let mut sides = Vec::new();
    while !rest.is_empty() {
        let Some((sample, left)) = plot_sample(rest) else {
            return false;
        };
        sides.push(sample);
        rest = left;
    }
    let (samples, []) = sides.as_chunks::<2>() else {
        return false;
    };
    PLOT.with_borrow_mut(|p| p.as_mut().is_some_and(|p| p.collect(samples).is_some()))
}

fn plot_sample(d: &[f64]) -> Option<(RigPlotSample, &[f64])> {
    let (
        &[time, input, displacement, actuator_force, x, y, z, u, v, w, travel, camber, nf, nt],
        rest,
    ) = d.split_first_chunk()?;
    let count = |n: f64| ((0. ..=64.).contains(&n) && n.fract() == 0.).then_some(n as usize);
    let (forces, rest) = rest.split_at_checked(count(nf)?)?;
    let (torques, rest) = rest.split_at_checked(count(nt)?)?;
    let sample = RigPlotSample {
        time,
        input,
        displacement,
        actuator_force,
        spindle: Vec3::new(x, y, z),
        velocity: Vec3::new(u, v, w),
        travel,
        camber,
        forces: forces.to_vec(),
        torques: torques.to_vec(),
    };
    Some((sample, rest))
}

/// The text of file `index` of `PlotOutput` (left and right of the first axle,
/// then of the next) in INPUT: its length plus one, or 0 without that file.
#[no_mangle]
pub extern "C" fn suspension_rig_plot_text(index: usize) -> usize {
    PLOT.with_borrow(|p| {
        let files = p.as_ref().map(|p| p.files("")).unwrap_or_default();
        files.get(index).map_or(0, |(_, text)| {
            INPUT.set(text.as_bytes().to_vec());
            text.len() + 1
        })
    })
}

/// The shapes of a rig, and the terrain that its tires see. DATA holds the kind
/// (0 platform, 1 pushrod), the compiled quirks flag, the axle count, per axle the
/// left and right spindle xyz and the tire radius, and then for the terrain the
/// location xyz and per axle the left and right post heights. Without those,
/// return eleven numbers per cylinder, left before right of each axle: the
/// carrier (0 post or rod, 1 chassis), the two ends, the radius and the colour.
/// With them, return the height, the point, the normal and the friction. No
/// numbers for a rejected input.
#[no_mangle]
pub extern "C" fn suspension_rig_scene() -> usize {
    let input = Input::take();
    match rig_scene(&input) {
        Some(numbers) => input.publish_within(numbers, OUTPUT_LIMIT),
        None => 0,
    }
}

fn rig_scene(input: &[f64]) -> Option<Vec<f64>> {
    let (&[kind, quirks, n], rest) = input.split_first_chunk()?;
    let n = axles(n)?;
    let kind = match kind {
        0. => SuspensionRigKind::Platform,
        1. => SuspensionRigKind::Pushrod,
        _ => return None,
    };
    let (layout, query) = rest.split_at_checked(7 * n)?;
    let layout = layout.as_chunks::<7>().0;
    let list: Vec<_> = layout
        .iter()
        .map(|&[a, b, c, d, e, f, tire_radius]| SuspensionRigAxle {
            spindle: [Vec3::new(a, b, c), Vec3::new(d, e, f)],
            tire_radius,
        })
        .collect();
    let mut rig = SuspensionTestRig::new(kind, &list, 0., -1.)?;
    rig.compiled_quirks = quirks != 0.;
    let mut out = Vec::new();
    if let Some((&[x, y, z], posts)) = query.split_first_chunk() {
        let (posts, []) = posts.as_chunks::<2>() else {
            return None;
        };
        let s = rig.terrain_sample(Vec3::new(x, y, z), posts)?;
        let (p, m) = (s.point, s.normal);
        return Some(vec![s.height, p.x, p.y, p.z, m.x, m.y, m.z, s.friction]);
    }
    if !query.is_empty() {
        return None;
    }
    for axle in 0..n {
        for side in [Side::Left, Side::Right] {
            for c in rig.shapes(axle, side)? {
                out.push(f64::from(u8::from(c.on_chassis)));
                out.extend(c.ends.iter().flat_map(|p| [p.x, p.y, p.z]));
                out.push(c.radius);
                out.extend([c.color.r, c.color.g, c.color.b].map(f64::from));
            }
        }
    }
    Some(out)
}

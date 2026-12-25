//! [crate::render::visual_system] for JavaScript: one ChVisualSystem per module. Numbers come
//! from and go to the shared number buffer, names through the shared input buffer. A rejected
//! call returns -1 and leaves the state unchanged.
use super::{
    geometry::{index, DATA, INPUT},
    render::{frame, rgb, xyz},
};
use crate::{
    math::{Frame, Vec3},
    render::visual_system::{
        Binding, Content, Grid, SkyMode, SystemInfo, SystemType, VisualSystem, MAX_RECORDS,
    },
};
use std::cell::{Cell, RefCell};

thread_local! {
    static VISUAL: RefCell<VisualSystem> = RefCell::default();
    // The static variable of the compiled ChVisualSystem::Render, kept over `visual_system_new`.
    static LAST_TIME: Cell<f64> = const { Cell::new(0.) };
}

fn boolean(value: f64) -> Option<bool> {
    (value == 0. || value == 1.).then_some(value != 0.)
}

fn whole(value: f64) -> Option<u32> {
    (value >= 0. && value <= f64::from(u32::MAX) && value.fract() == 0.).then_some(value as u32)
}

fn info(v: &[f64; 9]) -> Option<SystemInfo> {
    Some(SystemInfo {
        time: v[0],
        rtf: v[1],
        bodies: whole(v[2])?,
        links: whole(v[3])?,
        meshes: whole(v[4])?,
        shafts: whole(v[5])?,
        states: whole(v[6])?,
        constraints: whole(v[7])?,
        contacts: whole(v[8])?,
    })
}

fn binding(v: &[f64; 3]) -> Option<Binding> {
    Some(Binding {
        system: whole(v[0])?,
        item: whole(v[1])?,
        model: whole(v[2])?,
    })
}

fn put(s: &mut VisualSystem, op: u32, id: Option<usize>, v: &[f64]) -> Option<usize> {
    let done = |ok: Option<()>| ok.map(|()| 0);
    let test = |ok: bool| ok.then_some(0);
    match (op, v) {
        (0, [key, rest @ ..]) => {
            s.attach_system(u64::from(whole(*key)?), info(rest.try_into().ok()?)?)
        }
        (1, _) => done(s.update_system(id?, info(v.try_into().ok()?)?)),
        (2, _) => {
            let (rows, rest) = v.as_chunks::<3>();
            if !rest.is_empty() || rows.len() > MAX_RECORDS {
                return None;
            }
            let rows: Option<Vec<_>> = rows.iter().map(binding).collect();
            done(s.bind_all(&rows?))
        }
        (3, _) => done(s.bind_item(binding(v.try_into().ok()?)?)),
        (4, &[system, item]) => test(s.unbind_item(whole(system)?, whole(item)?)),
        (5, [_, _, _, _, _, _]) => s.add_camera(xyz(v), xyz(&v[3..])),
        (6, &[position, target, ..]) if v.len() == 8 => {
            let part = |set: f64, at: usize| Some(boolean(set)?.then(|| xyz(&v[at..])));
            done(s.update_camera(id, part(position, 2)?, part(target, 5)?))
        }
        (7, []) => done(s.set_active_camera(id?)),
        (8, _) if v.len() == 14 => s.add_grid(Grid {
            step: [v[0], v[1]],
            divisions: [whole(v[2])?, whole(v[3])?],
            frame: frame(&v[4..])?,
            color: rgb(&v[11..]),
        }),
        (9, [_, _, _]) => done(s.set_background(rgb(v))),
        (10, &[shape, content, ..]) if v.len() == 9 => {
            let content = whole(content)?;
            let content = if boolean(shape)? {
                Content::Shape(content)
            } else {
                Content::Model(content)
            };
            s.add_visual_model(content, frame(&v[2..])?)
        }
        (11, _) if v.len() == 7 => done(s.update_visual_model(id?, frame(v)?)),
        (12, _) if v.len() == 8 => s.render_frame(frame(v)?, v[7]),
        (13, &[length]) => done(s.render_cog_frames(length)),
        (14, &[clock, quirks]) => done(if boolean(quirks)? {
            let mut last = LAST_TIME.get();
            let ok = s.render_compiled(&mut last, clock);
            LAST_TIME.set(last);
            ok
        } else {
            s.render(clock)
        }),
        (15, &[kind, sky, verbose, images]) => {
            let kind = *SystemType::ALL.get(index(kind)?)?;
            let sky = *SkyMode::ALL.get(index(sky)?)?;
            let (verbose, images) = (boolean(verbose)?, boolean(images)?);
            (s.kind, s.sky, s.verbose) = (kind, sky, verbose);
            s.set_image_output(images);
            Some(0)
        }
        (16, []) => test(s.initialize()),
        (17, []) => {
            s.quit();
            Some(0)
        }
        (18, []) => test(s.begin_scene()),
        (19, []) => test(s.end_scene()),
        _ => None,
    }
}

/// Start a new visual system. The static time of the compiled `Render` stays, as in C++.
#[no_mangle]
pub extern "C" fn visual_system_new() {
    VISUAL.take();
}

/// Change the visual system with the numbers of the number buffer. `op`: 0 AttachSystem [key,
/// time, rtf, seven counts], 1 new counters of system `id`, 2 BindAll rows [system, item, model],
/// 3 BindItem, 4 UnbindItem, 5 AddCamera [position, target], 6 UpdateCamera of `id` or, below 0,
/// of the active camera [has position, has target, position, target], 7 active camera `id`,
/// 8 AddGrid [steps, divisions, pose, color], 9 SetBackgroundColor, 10 AddVisualModel [is a shape,
/// content, pose], 11 UpdateVisualModel of `id`, 12 RenderFrame [pose, axis length],
/// 13 RenderCOGFrames, 14 Render [clock, compiled quirks], 15 [type, sky, verbose, image output],
/// 16 Initialize, 17 Quit, 18 BeginScene, 19 EndScene. Returns the ID of a new record, or 0, or
/// -1 when it refuses.
#[no_mangle]
pub extern "C" fn visual_system_put(op: u32, id: i32) -> i32 {
    let id = usize::try_from(id).ok();
    let done = DATA.with_borrow(|v| VISUAL.with_borrow_mut(|s| put(s, op, id, v)));
    done.map_or(-1, |n| n as i32)
}

fn xyzs(out: &mut Vec<f64>, v: Vec3) {
    out.extend([v.x, v.y, v.z]);
}

fn pose(out: &mut Vec<f64>, f: Frame) {
    xyzs(out, f.position);
    out.extend([f.rotation.w, f.rotation.x, f.rotation.y, f.rotation.z]);
}

fn counters(out: &mut Vec<f64>, s: &SystemInfo) {
    out.extend([s.time, s.rtf]);
    out.extend(
        [
            s.bodies,
            s.links,
            s.meshes,
            s.shafts,
            s.states,
            s.constraints,
            s.contacts,
        ]
        .map(f64::from),
    );
}

/// Write records into the number buffer and return the count of numbers. `kind`: 0 the state
/// [initialized, run, type, sky, verbose, image output, background, active camera or -1, camera
/// position, camera target, length of the COG axes or 0, simulation time, RTF, seven counts],
/// 1 the cameras, 2 the grids, 3 the visual models, 4 the frames of the image, 5 the bindings,
/// 6 the key and counters of each system. 0 for another kind.
#[no_mangle]
pub extern "C" fn visual_system_get(kind: u32) -> usize {
    let mut out = Vec::new();
    VISUAL.with_borrow(|s| match kind {
        0 => {
            let flag = |b: bool| f64::from(u8::from(b));
            let c = s.background();
            out.extend([
                flag(s.is_initialized()),
                flag(s.run()),
                f64::from(s.kind as u8),
                f64::from(s.sky as u8),
                flag(s.verbose),
                flag(s.image_output().enabled),
            ]);
            out.extend([c.r, c.g, c.b].map(f64::from));
            out.push(s.active_camera().map_or(-1., |i| i as f64));
            xyzs(&mut out, s.camera_position());
            xyzs(&mut out, s.camera_target());
            out.extend([s.cog_axes().unwrap_or(0.), s.simulation_time(), s.rtf()]);
            let counts = [
                s.num_bodies(),
                s.num_links(),
                s.num_meshes(),
                s.num_shafts(),
                s.num_states(),
                s.num_constraints(),
                s.num_contacts(),
            ];
            out.extend(counts.map(|n| n as f64));
        }
        1 => {
            for c in s.cameras() {
                xyzs(&mut out, c.position);
                xyzs(&mut out, c.target);
            }
        }
        2 => {
            for g in s.grids() {
                out.extend(g.step);
                out.extend(g.divisions.map(f64::from));
                pose(&mut out, g.frame);
                out.extend([g.color.r, g.color.g, g.color.b].map(f64::from));
            }
        }
        3 => {
            for m in s.visual_models() {
                out.extend(match m.content {
                    Content::Model(id) => [0., f64::from(id)],
                    Content::Shape(id) => [1., f64::from(id)],
                });
                pose(&mut out, m.frame);
            }
        }
        4 => {
            for f in s.frames() {
                pose(&mut out, f.frame);
                out.push(f.length);
            }
        }
        5 => {
            for b in s.bindings() {
                out.extend([b.system, b.item, b.model].map(f64::from));
            }
        }
        6 => {
            for (key, info) in s.systems() {
                out.push(*key as f64);
                counters(&mut out, info);
            }
        }
        _ => {}
    });
    let n = out.len();
    DATA.set(out);
    n
}

/// `SetImageOutputDirectory` (field 0) or `WriteImageToFile` (1) of the name in the input buffer.
/// Returns 0, or -1 when it refuses.
#[no_mangle]
pub extern "C" fn visual_system_set_name(field: u32) -> i32 {
    let done = INPUT.with_borrow(|bytes| {
        let name = std::str::from_utf8(bytes).ok()?;
        VISUAL.with_borrow_mut(|s| match field {
            0 => s.set_image_output_directory(name),
            1 => s.write_image_to_file(name),
            _ => None,
        })
    });
    done.map_or(-1, |()| 0)
}

/// The image folder (field 0), or the file name of the image to write (1), which is given once,
/// into the byte buffer of `surface_bytes`. Returns its length, 0 for none.
#[no_mangle]
pub extern "C" fn visual_system_name(field: u32) -> usize {
    let name = VISUAL.with_borrow_mut(|s| match field {
        0 => s.image_output().directory.clone(),
        1 => s.take_image_request().unwrap_or_default(),
        _ => String::new(),
    });
    let n = name.len();
    INPUT.set(name.into_bytes());
    n
}

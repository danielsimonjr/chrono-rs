//! `SphView` for `createSphRun().view` and `sphView` of chrono.mjs: each call builds the view from the options in the
//! mesh buffer.
use super::{
    chassis::read_parts,
    geometry::{DATA, INPUT},
    mesh_io,
    sph_run::RUN,
};
use crate::{
    color::{Color, Colormap},
    geometry::Aabb,
    math::{Frame, Quat, Vec3, Vec3f},
    mbs_yaml::{
        sph::{ReadOptions, SphDescription},
        tdpf::TdpfDescription,
    },
    robot::shapes::json_numbers,
    sph::{output::Counts, view::*},
    tdpf::view::{self as waves, WaveView},
};

// Values of the options before the planes, of the state before the bodies, of a body and of a marker.
const OPTIONS: usize = 41;
const STATE: usize = 14;
const BODY: usize = 10;
const MARKER: usize = 9;

fn xyz(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn rgb(v: &[f64]) -> Color {
    Color::new(v[0] as f32, v[1] as f32, v[2] as f32)
}

/// The view of the options, and the values that follow them.
fn view(data: &[f64]) -> Option<(SphView, &[f64])> {
    let (v, rest) = data.split_at_checked(OPTIONS)?;
    if !v.iter().all(|x| x.is_finite()) {
        return None;
    }
    let mut view = SphView::new();
    for (k, kind) in CloudTag::ALL.into_iter().enumerate() {
        view.enable_markers(kind, v[k] != 0.);
        view.set_marker_color(kind, rgb(&v[5 + 3 * k..]));
    }
    view.enable_active_boxes(v[4] != 0., rgb(&v[17..]));
    let (range, up) = ([v[21], v[22]], xyz(&v[23..]));
    let color = match *ColorMode::ALL.get(v[20] as usize)? {
        ColorMode::None => None,
        ColorMode::Height => Some(ScalarColor::height(range, up)?),
        ColorMode::Pressure => Some(ScalarColor::pressure(range, v[26] != 0.)?),
        mode => Some(ScalarColor::new(mode, range)?),
    };
    let color = color.map(|c| Box::new(c) as Box<dyn MarkerColor>);
    view.set_sph_color(color, *Colormap::ALL.get(v[27] as usize)?);
    let frame = Frame::new(xyz(&v[29..]), Quat::new(v[32], v[33], v[34], v[35]));
    view.set_markers_frame((v[28] != 0.).then_some(frame));
    let (planes, rest) = rest.split_at_checked((v[39] as usize).checked_mul(6)?)?;
    let list: Vec<_> = (planes.as_chunks::<6>().0.iter())
        .map(|p| (xyz(p), xyz(&p[3..])))
        .collect();
    let planes = MarkerPlanes::new(list, v[36] != 0.)?;
    let of = |on: f64| (on != 0.).then(|| MarkerVisibility::Planes(planes.clone()));
    view.set_sph_visibility(of(v[37]));
    view.set_bce_visibility(of(v[38]));
    let (boxes, rest) = rest.split_at_checked((v[40] as usize).checked_mul(2)?)?;
    for b in boxes.as_chunks::<2>().0 {
        view.set_active_box_visibility(b[1] != 0., b[0] as i32);
    }
    Some((view, rest))
}

// Spacing, time, free flow duration, corners of the domain, the number of each kind of marker and of the bodies; the
// position, box and tag of each body; the position, velocity and properties of each marker.
fn state(data: &[f64]) -> Option<SphState> {
    let (v, rest) = data.split_at_checked(STATE)?;
    let (bodies, markers) = rest.split_at_checked((v[13] as usize).checked_mul(BODY)?)?;
    let (rows, []) = markers.as_chunks::<MARKER>() else {
        return None;
    };
    let column = |at: usize| rows.iter().map(|r| xyz(&r[at..]).into()).collect();
    let properties: Vec<Vec3f> = column(6);
    Some(SphState {
        markers: Markers {
            positions: column(0),
            velocities: column(3),
            properties,
            counts: Counts {
                fluid: v[9] as usize,
                walls: v[10] as usize,
                bodies: v[11] as usize,
                meshes: v[12] as usize,
            },
        },
        spacing: v[0],
        time: v[1],
        free_flow_duration: v[2],
        domain: Aabb {
            min: xyz(&v[3..]),
            max: xyz(&v[6..]),
        },
        bodies: (bodies.as_chunks::<BODY>().0.iter())
            .map(|b| ActiveBox {
                body: xyz(b),
                bounds: Aabb {
                    min: xyz(&b[3..]),
                    max: xyz(&b[6..]),
                },
                tag: b[9] as i32,
            })
            .collect(),
    })
}

/// `ChSphVisualizationVSG` without its window. Input: the visibility of the four kinds of markers and of the boxes, the
/// colors of the four kinds and of the boxes, the color mode with its range, up vector and bimodal flag, the colormap,
/// a flag with the frame of the markers, the mode of the planes (1 all), whether they apply to the SPH particles and to
/// the walls, the numbers of planes and of box settings; then point and normal of each plane, tag and visibility of
/// each box setting. With `run` the state is that of the system of `sph_run_create`, else it follows the options.
/// Output: the radius of each kind, the numbers of the four kinds and of the boxes; position, color and visibility of
/// each marker (7 values); tag, position, half size, quaternion, color and visibility of each box (15 values). Returns
/// the count, or 0 for invalid input.
#[no_mangle]
pub extern "C" fn sph_view(run: bool) -> usize {
    DATA.with_borrow_mut(|data| {
        let image = || {
            let (view, rest) = view(data)?;
            let state = if run {
                rest.is_empty().then_some(())?;
                RUN.with_borrow(|slot| slot.as_ref().map(|(s, _, _)| SphState::of(s)))?
            } else {
                state(rest)?
            };
            let (clouds, boxes) = (view.clouds(&state)?, view.wire_boxes(&state));
            let mut out = Vec::new();
            out.try_reserve_exact(9 + 7 * state.markers.positions.len() + 15 * boxes.len())
                .ok()?;
            out.extend(CloudTag::ALL.map(|k| SphView::marker_radius(k, state.spacing)));
            out.extend(clouds.iter().map(|c| c.len() as f64));
            out.push(boxes.len() as f64);
            let flag = |on: bool| f64::from(u8::from(on));
            for p in clouds.iter().flatten() {
                let (x, c) = (p.frame.position, p.color);
                out.extend([x.x, x.y, x.z]);
                out.extend([c.r, c.g, c.b].map(f64::from));
                out.push(flag(p.visible));
            }
            for b in boxes {
                let (x, h, q, c) = (b.frame.position, b.half_size, b.frame.rotation, b.color);
                out.extend([f64::from(b.tag), x.x, x.y, x.z, h.x, h.y, h.z]);
                out.extend([q.w, q.x, q.y, q.z]);
                out.extend([c.r, c.g, c.b].map(f64::from));
                out.push(flag(b.visible));
            }
            Some(out)
        };
        *data = image().unwrap_or_default();
        data.len()
    })
}

// The options of a view in JSON on the first line and the text of `PrintInfo` after it.
fn settings(input: &str) -> Result<String, String> {
    let mut fields = input.split('\0');
    let mut next = || fields.next().ok_or("Missing input");
    let (kind, label, text) = (next()?, next()?, next()?);
    let parts = read_parts(fields).ok_or("Invalid catalog")?;
    let read = |name: &str| parts.get(name).map(|text| (*text).to_owned());
    let options = ReadOptions::default();
    let refused = "The view refuses these settings";
    let map = |name: &str| Colormap::ALL.iter().position(|m| m.type_name() == name);
    match kind {
        "sph" => {
            let d = SphDescription::load(label, text, &read, options).map_err(|e| e.to_string())?;
            let s = d.sph_visual;
            let view = SphView::from_settings(&s).ok_or(refused)?;
            let shown = CloudTag::ALL.map(|k| view.markers_enabled(k).to_string());
            let planes: Vec<_> = (s.planes.iter())
                .map(|(p, n)| json_numbers(&[p.x, p.y, p.z, n.x, n.y, n.z]))
                .collect();
            let up = s.color_up;
            Ok(format!(
                "{{\"shown\":[{}],\"boxes\":{},\"mode\":{},\"range\":{},\"up\":{},\"bimodal\":{},\"map\":{},\"planes\":[{}],\
                 \"all\":{},\"sph\":{},\"wall\":{}}}\n{}",
                shown.join(","),
                s.active_boxes,
                view.color_mode() as usize,
                json_numbers(&s.color_range.unwrap_or([0., 1.])),
                json_numbers(&[up.x, up.y, up.z]),
                s.bimodal,
                map(s.color_map).ok_or(refused)?,
                planes.join(","),
                s.planes_all,
                s.planes_sph,
                s.planes_bce,
                settings_text(&s)
            ))
        }
        "tdpf" => {
            let d =
                TdpfDescription::load(label, text, &read, options).map_err(|e| e.to_string())?;
            let s = d.tdpf_visual;
            let view = WaveView::from_settings(&s, Default::default()).ok_or(refused)?;
            Ok(format!(
                "{{\"mode\":{},\"range\":{},\"map\":{},\"frequency\":{}}}\n{}",
                view.params().mode as usize,
                json_numbers(&s.range),
                map(s.color_map).ok_or(refused)?,
                s.update_fps,
                waves::settings_text(&s)
            ))
        }
        _ => Err("Unknown kind".into()),
    }
}

/// `Settings` of the SPH and TDPF views. INPUT holds `kind NUL label NUL text`, then `NUL name NUL text` for each file
/// that the simulation file names; `kind` is `sph` or `tdpf`. On return INPUT holds `ok`, the options in JSON and the
/// text of `PrintInfo`, or `error` and the reason. The result is its length in bytes, 0 for input that is not UTF-8
/// or above 4 MiB.
#[no_mangle]
pub extern "C" fn fluid_view_settings() -> i32 {
    let text = INPUT.with_borrow(|input| {
        let input = (input.len() <= 4 << 20).then(|| std::str::from_utf8(input).ok())??;
        Some(match settings(input) {
            Ok(text) => format!("ok\n{text}"),
            Err(reason) => format!("error\n{reason}"),
        })
    });
    text.map_or(0, mesh_io::text)
}

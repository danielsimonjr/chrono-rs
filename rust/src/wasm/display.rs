//! Cameras, symbols and element meshes of the display scene in `wasm/render.rs`.
use super::render::{camera, frame, id, rgb, with, xyz, State, NONE};
use crate::{
    color::Colormap,
    math::Vec3,
    render::{
        camera::{drag_point, Chase, Key, Mode, Orbit},
        fea,
        symbols::{self, BodyState, Contact, ContactDraw, ContactLabel, LinkState, Options},
        Camera,
    },
};

/// Cameras and symbols of a scene.
#[derive(Default)]
pub(super) struct Display {
    chase: Option<Chase>,
    orbit: Option<Orbit>,
    symbols: Option<symbols::Symbols>,
}

fn put(data: &mut Vec<f64>, points: &[Vec3]) {
    data.clear();
    data.extend(points.iter().flat_map(|p| [p.x, p.y, p.z]));
}

fn put_camera(data: &mut Vec<f64>, c: Camera) {
    put(data, &[c.eye, c.target, c.up]);
}

pub(super) fn text(state: &mut State, text: &str) -> usize {
    state.bytes = text.as_bytes().to_vec();
    text.len()
}

/// Start a camera that follows a body. Input: body pose, target point, driver pose, distance,
/// height, up.
#[no_mangle]
pub extern "C" fn camera_chase() -> bool {
    with(|state, data| {
        let v = data.as_slice();
        state.display.chase = (v.len() == 22)
            .then(|| {
                Chase::new(
                    frame(v)?,
                    xyz(&v[7..]),
                    frame(&v[10..])?,
                    [v[17], v[18]],
                    xyz(&v[19..]),
                )
            })
            .flatten();
        state.display.chase.is_some()
    })
}

/// Operations: 0 zoom, 1 turn, 2 raise, 3 mode, 4 angle, 5 horizontal gain, 6 vertical gain,
/// 7 lower and 8 upper zoom factor limit (`SetMultLimits`).
#[no_mangle]
pub extern "C" fn camera_chase_control(operation: usize, value: f64) -> bool {
    with(|state, _| {
        let Some(c) = state.display.chase.as_mut().filter(|_| value.is_finite()) else {
            return false;
        };
        match operation {
            0 => c.zoom(value as i32),
            1 => c.turn(value as i32),
            2 => c.raise(value as i32),
            3 => match Mode::ALL.get(value as usize) {
                Some(&mode) => c.set_mode(mode),
                None => return false,
            },
            4 => c.set_angle(value),
            5 => c.gains[0] = value,
            6 => c.gains[1] = value,
            7 => c.limits[0] = value,
            8 => c.limits[1] = value,
            _ => return false,
        }
        true
    })
}

/// Input: a fixed position and an optional fixed target.
#[no_mangle]
pub extern "C" fn camera_chase_fix() -> bool {
    with(|state, data| {
        let valid = data.iter().all(|v| v.is_finite()) && matches!(data.len(), 3 | 6);
        let Some(c) = state.display.chase.as_mut().filter(|_| valid) else {
            return false;
        };
        c.fix(xyz(data), data.get(3..6).map(xyz));
        true
    })
}

/// Move the camera for a time step. Input: the body pose. Output: eye, target, up and the mode.
#[no_mangle]
pub extern "C" fn camera_chase_update(step: f64) -> bool {
    with(|state, data| {
        let body = frame(data).filter(|f| f.position.is_finite() && step >= 0.);
        let (Some(c), Some(body)) = (&mut state.display.chase, body) else {
            return false;
        };
        c.body = body;
        c.update(step);
        put_camera(data, c.camera());
        data.push(c.mode() as u8 as f64);
        true
    })
}

/// Start the mouse camera. Input: position, target, limits of the distance, speeds.
#[no_mangle]
pub extern "C" fn camera_orbit(y_up: bool) -> bool {
    with(|state, data| {
        let v = data.as_slice();
        let camera = (v.len() == 11 && v.iter().all(|v| v.is_finite()) && 0. < v[6] && v[6] < v[7])
            .then(|| Orbit::new(xyz(v), xyz(&v[3..]), y_up))
            .flatten();
        state.display.orbit = camera.map(|mut camera| {
            camera.limits = [v[6], v[7]];
            camera.speeds = [v[8], v[9], v[10]];
            camera
        });
        state.display.orbit.is_some()
    })
}

/// Input events: 0 pointer (fractions of the window), 1 button and state, 2 wheel, 3 key and
/// state, 4 rotation around the target in degrees.
#[no_mangle]
pub extern "C" fn camera_orbit_event(event: usize, a: f64, b: f64) -> bool {
    with(|state, _| {
        let Some(c) = &mut state.display.orbit else {
            return false;
        };
        match event {
            0 => c.pointer([a, b]),
            1 => c.button(a as usize, b != 0.),
            2 => c.wheel(a),
            3 => match Key::ALL.get(a as usize) {
                Some(&key) => c.key(key, b != 0.),
                None => return false,
            },
            4 => c.auto_rotate(a),
            _ => return false,
        }
        true
    })
}

/// Apply the events of one image. Output: eye, target and up.
#[no_mangle]
pub extern "C" fn camera_orbit_update() -> bool {
    with(|state, data| {
        let Some(c) = &mut state.display.orbit else {
            return false;
        };
        c.animate();
        put_camera(data, c.camera());
        true
    })
}

/// Point under a pixel for a dragged point. Input: camera, pixel, start point.
#[no_mangle]
pub extern "C" fn render_drag(width: u32, height: u32) -> bool {
    with(|state, data| {
        let _ = state;
        let point = camera(data)
            .zip(data.get(13..18))
            .and_then(|(c, v)| drag_point(&c, [v[0], v[1]], [width, height], xyz(&v[2..])));
        if let Some(point) = point {
            put(data, &[point]);
        }
        point.is_some()
    })
}

const OPTIONS: usize = 10;
const BODY: usize = 15;
const LINK: usize = 20;
const CONTACT: usize = 17;

fn body(v: &[f64]) -> Option<BodyState> {
    Some(BodyState {
        frame: frame(v)?,
        com: frame(&v[7..])?,
        fixed: v[14] != 0.,
    })
}

fn link(v: &[f64]) -> Option<LinkState> {
    Some(LinkState {
        frames: [frame(v)?, frame(&v[7..])?],
        force: xyz(&v[14..]),
        torque: xyz(&v[17..]),
    })
}

fn contact(v: &[f64]) -> Option<Contact> {
    Some(Contact {
        points: [xyz(v), xyz(&v[3..])],
        plane: frame(&[0., 0., 0., v[6], v[7], v[8], v[9]])?.rotation,
        distance: v[10],
        force: xyz(&v[11..]),
        torque: xyz(&v[14..]),
    })
}

/// Input: sizes of the five frames and of the center of mass, contact vector (-1 for none) and
/// scale, link load (0 force, 1 torque) and scale. Then 15 numbers for each body (reference pose,
/// center of mass pose, fixed), 20 for each link (two poses, force, torque) and 17 for each
/// contact (two points, plane quaternion, distance, force, torque).
#[no_mangle]
pub extern "C" fn render_symbols(bodies: usize, links: usize, contacts: usize) -> bool {
    with(|state, data| {
        let counts = [(bodies, BODY), (links, LINK), (contacts, CONTACT)];
        let sizes = counts.map(|(n, size)| n.checked_mul(size).unwrap_or(usize::MAX / 8));
        if data.len() != OPTIONS + sizes.iter().sum::<usize>()
            || data.iter().any(|v| !v.is_finite())
        {
            return false;
        }
        let (head, rest) = data.split_at(OPTIONS);
        let (body_rows, rest) = rest.split_at(sizes[0]);
        let (link_rows, contact_rows) = rest.split_at(sizes[1]);
        let options = Options {
            frames: std::array::from_fn(|i| head[i]),
            com: head[5],
            contacts: (head[6] >= 0.)
                .then(|| ContactDraw::ALL.get(head[6] as usize).copied())
                .flatten(),
            contact_scale: head[7],
            link_torque: head[8] != 0.,
            link_scale: head[9],
        };
        let bodies: Option<Vec<_>> = body_rows
            .as_chunks::<BODY>()
            .0
            .iter()
            .map(|v| body(v))
            .collect();
        let links: Option<Vec<_>> = link_rows
            .as_chunks::<LINK>()
            .0
            .iter()
            .map(|v| link(v))
            .collect();
        let contacts: Option<Vec<_>> = contact_rows
            .as_chunks::<CONTACT>()
            .0
            .iter()
            .map(|v| contact(v))
            .collect();
        let (Some(bodies), Some(links), Some(contacts)) = (bodies, links, contacts) else {
            return false;
        };
        if state.display.symbols.is_none() {
            state.display.symbols = symbols::Symbols::new(&mut state.scene);
        }
        state
            .display
            .symbols
            .is_some_and(|s| s.update(&mut state.scene, &options, &bodies, &links, &contacts))
    })
}

/// One value for the label of each contact.
#[no_mangle]
pub extern "C" fn render_contact_values(mode: usize) -> bool {
    with(|_, data| {
        let rows = data.as_chunks::<CONTACT>().0.iter();
        let contacts: Option<Vec<_>> = rows.map(|v| contact(v)).collect();
        let (Some(contacts), Some(mode)) = (contacts, ContactLabel::ALL.get(mode)) else {
            return false;
        };
        *data = contacts.iter().map(|c| mode.value(c)).collect();
        true
    })
}

/// One value for the label of each link: norm, X, Y and Z of the force, then of the torque.
#[no_mangle]
pub extern "C" fn render_link_values(mode: usize) -> bool {
    with(|_, data| {
        let rows = data.as_chunks::<LINK>().0.iter();
        let values: Option<Vec<_>> = rows.map(|v| symbols::link_value(&link(v)?, mode)).collect();
        let valid = values.is_some();
        *data = values.unwrap_or_default();
        valid
    })
}

/// Stretch a unit segment, spring or cylinder between pairs of points. Input: two points, radius
/// and color for each.
#[no_mangle]
pub extern "C" fn render_segments(object: usize) -> bool {
    with(|state, data| {
        let (rows, rest) = data.as_chunks::<10>();
        let particles = rows
            .iter()
            .map(|r| symbols::stretched(xyz(r), xyz(&r[3..]), r[6], rgb(&r[7..])));
        rest.is_empty() && state.scene.set_particles(object, particles.collect())
    })
}

/// Write a number as a label into the byte buffer.
#[no_mangle]
pub extern "C" fn render_label(value: f64) -> usize {
    with(|state, _| text(state, &symbols::label(value)))
}

/// Write the five texts of a color bar, one on each line. Zero marks an invalid range.
#[no_mangle]
pub extern "C" fn render_legend(low: f64, high: f64, bimodal: bool) -> usize {
    with(|state, _| {
        let labels = symbols::legend([low, high], bimodal);
        labels.map_or(0, |labels| text(state, &labels.join("\n")))
    })
}

/// Replace the RGBA8 pixels in the byte buffer by a PNG file of `sensor::save::png`. Returns 0 with the buffer
/// unchanged for a buffer that does not hold `width` x `height` pixels, or over the limits of `sensor_save`
/// ([SAVE_BYTES](super::sensors::SAVE_BYTES), [SAVE_ROWS](super::sensors::SAVE_ROWS)), which keep the
/// encoder below 96 MiB of Wasm memory.
#[no_mangle]
pub extern "C" fn render_png(width: u32, height: u32) -> usize {
    with(|state, _| {
        if state.bytes.len() > super::sensors::SAVE_BYTES
            || height as usize > super::sensors::SAVE_ROWS
        {
            return 0;
        }
        let file =
            crate::sensor::save::png(&state.bytes, width as usize, height as usize, 4, false);
        let Some(file) = file else { return 0 };
        state.bytes = file;
        state.bytes.len()
    })
}

pub(super) struct Reader<'a>(pub &'a [f64]);

impl<'a> Reader<'a> {
    pub fn take(&mut self, n: usize) -> Option<&'a [f64]> {
        let (head, rest) = self.0.split_at_checked(n)?;
        self.0 = rest;
        Some(head)
    }
    pub fn one(&mut self) -> Option<f64> {
        Some(self.take(1)?[0])
    }
    pub fn count(&mut self) -> Option<usize> {
        self.one()
            .filter(|n| (0. ..1e8).contains(n))
            .map(|n| n as usize)
    }
    pub fn ids<const N: usize>(&mut self) -> Option<[usize; N]> {
        let v = self.take(N)?;
        Some(std::array::from_fn(|i| v[i] as usize))
    }
}

/// The outline of a beam section: 0 a circle with its radius and resolution, 1 a rectangle with its
/// sizes, 2 lines of points. No lines give an empty section.
pub(super) fn section(r: &mut Reader) -> Option<Vec<fea::SectionLine>> {
    match r.count()? {
        0 => {
            let radius = r.one()?;
            Some(fea::circular_section(
                radius,
                r.count().filter(|n| (3..=1000).contains(n))?,
            ))
        }
        1 => {
            let y = r.one()?;
            Some(fea::rectangular_section(y, r.one()?))
        }
        2 => {
            let mut lines = vec![];
            for _ in 0..r.count()? {
                let n = r.count()?;
                let points = r.take(n.checked_mul(2)?)?.as_chunks::<2>().0.iter();
                lines.push(points.map(|p| Vec3::new(0., p[0], p[1])).collect());
            }
            if lines.is_empty() {
                return Some(vec![]);
            }
            fea::polyline_section(&lines)
        }
        _ => None,
    }
}

enum Item {
    Tetrahedron([usize; 4], Option<[f64; 4]>),
    Hexahedron([usize; 8]),
    Beam(Vec<crate::math::Frame>, Vec<f64>, Vec<fea::SectionLine>),
    Shell(bool, usize, Vec<Vec3>, Vec<f64>),
    Face([Vec3; 3]),
}

/// Build or update the display mesh of finite elements. The input has the settings (data type,
/// smooth, shrink factor or 0, undeformed, range, colormap, color), the number of nodes with 13
/// numbers each, the number of elements and the elements, as rust/web/render.mjs writes them.
#[no_mangle]
pub extern "C" fn render_elements(mesh: usize) -> usize {
    with(|state, data| {
        let surface = elements(data);
        let Some(surface) = surface else { return NONE };
        let (geometry, colors) = surface.geometry();
        if mesh == NONE {
            return id(state.scene.add_geometry(&geometry, &colors));
        }
        let (p, n) = (&geometry.positions, &geometry.normals);
        id(state
            .scene
            .update_geometry(mesh, p, n, &colors)
            .then_some(mesh))
    })
}

/// The settings of a ChVisualShapeFEA from ten numbers: data type, smooth, shrink factor (0
/// for none), undeformed, range, colormap and RGB. None for a number that is not finite, a data
/// type or colormap that is not the index of one, or a flag other than 0 and 1.
pub(super) fn fea_settings(v: &[f64]) -> Option<fea::Settings> {
    let &[data, smooth, shrink, undeformed, low, high, colormap, ..] = v else {
        return None;
    };
    let whole = |x: f64| x >= 0. && x.fract() == 0.;
    let flag = |x: f64| x == 0. || x == 1.;
    let valid = v.iter().all(|x| x.is_finite())
        && whole(data)
        && whole(colormap)
        && flag(smooth)
        && flag(undeformed);
    valid.then_some(())?;
    Some(fea::Settings {
        data: *fea::DataType::ALL.get(data as usize)?,
        smooth: smooth != 0.,
        shrink: Some(shrink).filter(|&f| f != 0.),
        undeformed: undeformed != 0.,
        range: [low, high],
        colormap: *Colormap::ALL.get(colormap as usize)?,
        color: rgb(v.get(7..10)?),
    })
}

fn elements(data: &[f64]) -> Option<fea::Surface> {
    let mut r = Reader(data);
    let settings = fea_settings(r.take(10)?)?;
    let count = r.count()?;
    let rows = r.take(count.checked_mul(13)?)?.as_chunks::<13>().0.iter();
    let nodes: Vec<_> = rows
        .map(|v| fea::Node {
            position: xyz(v),
            reference: xyz(&v[3..]),
            speed: xyz(&v[6..]),
            acceleration: xyz(&v[9..]),
            field: v[12],
        })
        .collect();
    let count = r.count()?;
    let mut items = vec![];
    for _ in 0..count {
        items.push(match r.count()? {
            0 => {
                let ids = r.ids()?;
                let t = r.take(4)?;
                let t = t[0].is_finite().then(|| std::array::from_fn(|i| t[i]));
                Item::Tetrahedron(ids, t)
            }
            1 => Item::Hexahedron(r.ids()?),
            2 => {
                let section = section(&mut r).filter(|lines| !lines.is_empty())?;
                let n = r.count()?;
                let rows = r.take(n.checked_mul(8)?)?.as_chunks::<8>().0.iter();
                let frames: Option<Vec<_>> = rows.clone().map(|v| frame(v)).collect();
                Item::Beam(frames?, rows.map(|v| v[7]).collect(), section)
            }
            3 => {
                let triangle = r.one()? != 0.;
                let n = r.count().filter(|n| *n <= 1000)?;
                let count = if triangle { n * (n + 1) / 2 } else { n * n };
                let rows = r.take(4 * count)?.as_chunks::<4>().0.iter();
                let points = rows.clone().map(|v| xyz(v)).collect();
                Item::Shell(triangle, n, points, rows.map(|v| v[3]).collect())
            }
            4 => {
                let v = r.take(9)?;
                Item::Face([xyz(v), xyz(&v[3..]), xyz(&v[6..])])
            }
            _ => return None,
        });
    }
    let elements: Vec<_> = items
        .iter()
        .map(|item| match item {
            Item::Tetrahedron(ids, values) => fea::Element::Tetrahedron(*ids, *values),
            Item::Hexahedron(ids) => fea::Element::Hexahedron(*ids),
            Item::Beam(frames, values, section) => fea::Element::Beam {
                frames,
                values,
                section,
            },
            Item::Shell(triangle, resolution, points, values) => fea::Element::Shell {
                triangle: *triangle,
                resolution: *resolution,
                points,
                values,
            },
            Item::Face(points) => fea::Element::Face(*points),
        })
        .collect();
    r.0.is_empty()
        .then(|| fea::surface(&nodes, &elements, &settings))
        .flatten()
}

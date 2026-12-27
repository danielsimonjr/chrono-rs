//! One display scene for each Wasm instance. Numbers enter through `mesh_values`, image and text
//! bytes through `render_bytes`. The packed buffers are read in place with `render_buffer`.
use super::geometry::{pose, DATA};
use crate::{
    color::Color,
    math::{Frame, Vec3},
    render::{
        gallery,
        scene::{Draw, Map, Object, Pipeline, Shading, INSTANCE_FLOATS, MAPS, MATERIAL_FLOATS},
        shapes::{Barrel, Geometry, Segments},
        view::{Shadows, VIEW_FLOATS},
        Camera, Lens, Light, Material, Particle, Scene, Shape, Sun, Texture, View,
    },
};
use std::{cell::RefCell, fmt::Write};

#[derive(Default)]
pub(super) struct State {
    pub scene: Scene,
    pub bytes: Vec<u8>,
    pub display: super::display::Display,
    pub plugins: super::plugins::Plugins,
    /// Packed data of the last image, one entry for each buffer of `render_buffer`.
    words: [Vec<u32>; 4],
    floats: [Vec<f32>; 3],
}

thread_local! {
    static STATE: RefCell<State> = RefCell::default();
}

pub(super) const NONE: usize = usize::MAX;

pub(super) fn with<T>(call: impl FnOnce(&mut State, &mut Vec<f64>) -> T) -> T {
    STATE.with_borrow_mut(|state| DATA.with_borrow_mut(|data| call(state, data)))
}

pub(super) fn id(value: Option<usize>) -> usize {
    value.unwrap_or(NONE)
}

pub(super) fn xyz(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

pub(super) fn rgb(v: &[f64]) -> Color {
    Color::new(v[0] as f32, v[1] as f32, v[2] as f32)
}

pub(super) fn frame(v: &[f64]) -> Option<Frame> {
    Some(pose(v.get(..7)?.try_into().ok()?))
}

fn singles<const N: usize>(v: &[f64]) -> Vec<[f32; N]> {
    let rows = v.as_chunks::<N>().0.iter();
    rows.map(|row| row.map(|x| x as f32)).collect()
}

/// Start an empty scene.
#[no_mangle]
pub extern "C" fn render_new() {
    STATE.take();
}

/// Buffer for the bytes of a texture.
#[no_mangle]
pub extern "C" fn render_bytes(length: usize) -> *mut u8 {
    STATE.with_borrow_mut(|state| {
        if length > super::geometry::MAX_INPUT_BYTES {
            return std::ptr::null_mut();
        }
        state.bytes.clear();
        state.bytes.resize(length, 0);
        state.bytes.as_mut_ptr()
    })
}

/// The buffer layout and the pipelines as JSON, in the buffer of `render_bytes`.
#[no_mangle]
pub extern "C" fn render_layout() -> usize {
    let mut text = format!(
        "{{\"gallery\":{:?},\"colormaps\":{:?},\"instanceFloats\":{INSTANCE_FLOATS},\"materialFloats\":{MATERIAL_FLOATS},\
         \"viewFloats\":{VIEW_FLOATS},\"attributes\":[[0,3],[3,3],[6,2],[8,4]],\"maps\":{MAPS},\
         \"pipelines\":[",
        gallery::NAMES,
        crate::color::Colormap::ALL.map(|c| format!("{c:?}"))
    );
    for (i, pipeline) in Pipeline::ALL.into_iter().enumerate() {
        let s = pipeline.state();
        let comma = if i == 0 { "" } else { "," };
        let fragment = s.fragment.map_or("null".into(), |f| format!("\"{f}\""));
        write!(
            text,
            "{comma}{{\"vertex\":\"{}\",\"fragment\":{fragment},\"cullBack\":{},\"blend\":{},\
             \"compare\":\"{}\",\"depthWrite\":{}}}",
            s.vertex, s.cull_back, s.blend, s.compare, s.depth_write
        )
        .expect("a string accepts all text");
    }
    text.push_str("]}");
    STATE.with_borrow_mut(|state| {
        state.bytes = text.into_bytes();
        state.bytes.len()
    })
}

/// Add an object for a primitive shape with the sizes in the input. Returns its ID or the
/// largest index on failure, as all functions here that return an ID.
/// Set the divisions of the round shapes that are added from now on. 0 for a refused number.
#[no_mangle]
pub extern "C" fn render_divisions(divisions: usize) -> bool {
    with(|state, _| state.scene.set_divisions(divisions))
}

#[no_mangle]
pub extern "C" fn render_shape(kind: usize, material: usize) -> usize {
    with(|state, data| {
        let &[a, b, c, d, e] = data.as_slice() else {
            return NONE;
        };
        let (axes, radius, height) = (Vec3::new(a, b, c), a, b);
        let shape = match kind {
            0 => Shape::Box(axes),
            1 => Shape::Die(axes),
            2 => Shape::Sphere(radius),
            3 => Shape::Ellipsoid(axes),
            4 => Shape::Cylinder { radius, height },
            5 => Shape::Capsule { radius, height },
            6 => Shape::Cone { radius, height },
            7 => Shape::RoundedBox {
                lengths: axes,
                radius: d,
            },
            8 => Shape::RoundedCylinder {
                radius,
                height,
                rim: c,
            },
            9 => Shape::Barrel(Barrel {
                low: a,
                high: b,
                vertical: c,
                horizontal: d,
                offset: e,
            }),
            _ => return NONE,
        };
        let object = state.scene.shape(shape, material);
        id(object.and_then(|object| state.scene.add_object(object)))
    })
}

/// Add a triangle mesh, or a sky. The input holds positions, normals and texture coordinates of
/// all vertices, then RGBA if COLORS is set, then the indices.
#[no_mangle]
pub extern "C" fn render_mesh(vertices: usize, colors: bool, sky: bool) -> usize {
    with(|state, data| {
        let width = if colors { 12 } else { 8 };
        let Some((v, indices)) = vertices
            .checked_mul(width)
            .and_then(|n| data.split_at_checked(n))
        else {
            return NONE;
        };
        let geometry = Geometry {
            positions: singles(&v[..3 * vertices]),
            normals: singles(&v[3 * vertices..6 * vertices]),
            uv: singles(&v[6 * vertices..8 * vertices]),
            indices: indices.iter().map(|&i| i as u32).collect(),
        };
        if !indices.iter().all(|&i| super::geometry::index(i).is_some()) {
            return NONE;
        }
        id(if sky {
            state.scene.add_sky(&geometry)
        } else {
            let colors = singles(&v[8 * vertices..]);
            state.scene.add_geometry(&geometry, &colors)
        })
    })
}

type Lines = (Segments, Vec<[Color; 2]>);

/// Each line has two points and two colors.
fn lines(data: &[f64]) -> Option<Lines> {
    let (rows, rest) = data.as_chunks::<12>();
    let unit = |v: &[f64]| v.iter().all(|c| (0.0..=1.0).contains(c));
    if !rest.is_empty() || !rows.iter().all(|r| unit(&r[6..])) {
        return None;
    }
    Some((
        rows.iter().map(|r| [xyz(r), xyz(&r[3..])]).collect(),
        rows.iter().map(|r| [rgb(&r[6..]), rgb(&r[9..])]).collect(),
    ))
}

/// Add line segments, 12 numbers each: two points and two colors.
#[no_mangle]
pub extern "C" fn render_lines() -> usize {
    with(|state, data| {
        id(lines(data).and_then(|(segments, colors)| state.scene.add_lines(&segments, &colors)))
    })
}

#[no_mangle]
pub extern "C" fn render_billboard() -> usize {
    with(|state, _| id(state.scene.add_billboard()))
}

/// Add the edges of a triangle mesh as a line mesh.
#[no_mangle]
pub extern "C" fn render_wireframe(mesh: usize) -> usize {
    with(|state, _| id(state.scene.add_wireframe(mesh)))
}

/// Replace vertices: positions, normals and optional RGBA of a triangle mesh, or all segments of
/// a line mesh.
#[no_mangle]
pub extern "C" fn render_update(mesh: usize, line: bool) -> bool {
    with(|state, data| {
        if line {
            return lines(data).is_some_and(|(s, c)| state.scene.update_lines(mesh, &s, &c));
        }
        let Some(n) = state.scene.mesh_vertices(mesh) else {
            return false;
        };
        if data.len() != 6 * n && data.len() != 10 * n {
            return false;
        }
        let (p, normals, colors) = (&data[..3 * n], &data[3 * n..6 * n], &data[6 * n..]);
        state
            .scene
            .update_geometry(mesh, &singles(p), &singles(normals), &singles(colors))
    })
}

/// Add an RGBA8 image from `render_bytes`.
#[no_mangle]
pub extern "C" fn render_texture(width: u32, height: u32, srgb: bool) -> usize {
    STATE.with_borrow_mut(|state| {
        let bytes = std::mem::take(&mut state.bytes);
        let texture = Texture::new(width, height, bytes, srgb);
        id(texture.and_then(|t| state.scene.add_texture(t)))
    })
}

/// Copy one level of a texture to `render_bytes`. The output holds its width, its height, the
/// number of levels and the sRGB flag.
#[no_mangle]
pub extern "C" fn render_texture_level(texture: usize, level: usize) -> usize {
    with(|state, data| {
        data.clear();
        let Some(t) = state.scene.textures().get(texture) else {
            return 0;
        };
        let Some(l) = t.levels.get(level) else {
            return 0;
        };
        data.extend([
            f64::from(l.width),
            f64::from(l.height),
            t.levels.len() as f64,
            f64::from(t.srgb),
        ]);
        state.bytes = l.rgba.clone();
        data.len()
    })
}

fn material(data: &[f64]) -> Option<Material> {
    let (head, maps) = data.split_at_checked(26)?;
    let shading = match head[0] {
        0. => Shading::Physical,
        1. => Shading::SpecularGlossiness,
        2. => Shading::Phong,
        3. => Shading::Unlit,
        _ => return None,
    };
    if maps.len() != MAPS {
        return None;
    }
    let mut ids = [None; MAPS];
    for (id, &v) in ids.iter_mut().zip(maps) {
        // A negative number is no texture.
        if v >= 0. {
            *id = Some(super::geometry::index(v)?);
        }
    }
    let single = |k: usize| head[k] as f32;
    Some(Material {
        shading,
        diffuse: rgb(&head[1..]),
        specular: rgb(&head[4..]),
        emissive: rgb(&head[7..]),
        ambient: rgb(&head[10..]),
        opacity: single(13),
        shininess: single(14),
        metallic: single(15),
        roughness: single(16),
        cutoff: single(17),
        texture_scale: [single(18), single(19)],
        brightness: single(20),
        line_width: single(21),
        line_offset: single(22),
        maps: ids,
    })
}

/// Add a material, or replace the one with an ID.
#[no_mangle]
pub extern "C" fn render_material(target: usize) -> usize {
    with(|state, data| {
        let Some(material) = material(data) else {
            return NONE;
        };
        if target == NONE {
            id(state.scene.add_material(material))
        } else if state.scene.set_material(target, material) {
            target
        } else {
            NONE
        }
    })
}

/// Add an object with a mesh and a material.
#[no_mangle]
pub extern "C" fn render_object(mesh: usize, material: usize) -> usize {
    with(|state, _| id(state.scene.add_object(Object::new(mesh, material))))
}

/// Set the material, the flags and, from the input, the pose, scale and color of an object. A
/// value that is not a number keeps the old one.
#[no_mangle]
pub extern "C" fn render_set_object(object: usize, material: usize, flags: u32) -> bool {
    with(|state, data| {
        let Some(&old) = state.scene.objects().get(object) else {
            return false;
        };
        if data.len() != 13 {
            return false;
        }
        let known = |k: usize| !data[k].is_nan();
        let new = Object {
            mesh: old.mesh,
            material: if material == NONE {
                old.material
            } else {
                material
            },
            frame: if known(0) {
                frame(data).unwrap_or(old.frame)
            } else {
                old.frame
            },
            scale: if known(7) { xyz(&data[7..]) } else { old.scale },
            tint: if known(10) {
                rgb(&data[10..])
            } else {
                old.tint
            },
            visible: flags & 1 != 0,
            double_sided: flags & 2 != 0,
            overlay: flags & 4 != 0,
            casts_shadow: flags & 8 != 0,
        };
        state.scene.set_object(object, new)
    })
}

/// Set many poses. Each has 8 numbers: the object ID, the position and the quaternion.
#[no_mangle]
pub extern "C" fn render_poses() -> bool {
    with(|state, data| {
        let (rows, rest) = data.as_chunks::<8>();
        rest.is_empty()
            && rows.iter().all(|row| {
                let object = super::geometry::index(row[0]);
                object
                    .zip(frame(&row[1..]))
                    .is_some_and(|(object, frame)| state.scene.set_pose(object, frame))
            })
    })
}

/// Set the particles of an object, 11 numbers each: pose, color and visibility.
#[no_mangle]
pub extern "C" fn render_particles(object: usize) -> bool {
    with(|state, data| {
        let (rows, rest) = data.as_chunks::<14>();
        let particles: Option<Vec<Particle>> = rows
            .iter()
            .map(|r| {
                Some(Particle {
                    frame: frame(r)?,
                    color: rgb(&r[7..]),
                    visible: r[10] != 0.,
                    scale: xyz(&r[11..]),
                })
            })
            .collect();
        rest.is_empty() && particles.is_some_and(|p| state.scene.set_particles(object, p))
    })
}

const CAMERA: usize = 13;

/// Eye, target, up, lens (0 perspective, 1 orthographic), its angle or height, near and far.
pub(super) fn camera(v: &[f64]) -> Option<Camera> {
    let v = v.get(..CAMERA)?;
    let camera = Camera {
        eye: xyz(v),
        target: xyz(&v[3..]),
        up: xyz(&v[6..]),
        lens: if v[9] == 0. {
            Lens::Perspective { fov_y_deg: v[10] }
        } else {
            Lens::Orthographic { height: v[10] }
        },
        near: v[11],
        far: v[12],
    };
    Some(camera)
}

fn draws(list: &[Draw]) -> Vec<u32> {
    list.iter()
        .flat_map(|d| {
            [
                d.pipeline as u32,
                d.material,
                d.first_index,
                d.indices,
                d.first_instance,
                d.instances,
            ]
        })
        .collect()
}

/// A light has 14 numbers: kind (0 ambient, 1 directional, 2 point, 3 spot), color, intensity,
/// position or direction, direction of a spot, two half angles of a spot or the shadow flag of
/// a directional light, 0.
fn light(v: &[f64; 14]) -> Option<Light> {
    let color = [v[1] as f32, v[2] as f32, v[3] as f32];
    let intensity = v[4] as f32;
    Some(match v[0] {
        0. => Light::Ambient { color, intensity },
        1. => Light::Directional {
            color,
            intensity,
            direction: xyz(&v[5..]).normalized(),
            shadows: v[11] != 0.,
        },
        2. => Light::Point {
            color,
            intensity,
            position: xyz(&v[5..]),
        },
        3. => Light::Spot {
            color,
            intensity,
            position: xyz(&v[5..]),
            direction: xyz(&v[8..]).normalized(),
            inner: v[11],
            outer: v[12],
        },
        _ => return None,
    })
}

/// Pack one image. The input holds the camera, the background, the sun (intensity, azimuth,
/// elevation, vertical Y axis, shadows), the shadow maps (cascades, size, bias, distance), the
/// flag that decodes vertex colors, the flag that uses the sun, and the other lights.
#[no_mangle]
pub extern "C" fn render_pack(width: u32, height: u32) -> bool {
    with(|state, data| {
        let Some((head, lights)) = data.split_at_checked(CAMERA + 14) else {
            return false;
        };
        let (Some(camera), (lights, [])) = (camera(head), lights.as_chunks::<14>()) else {
            return false;
        };
        let v = &head[CAMERA..];
        let Some(size) = super::geometry::index(v[9]) else {
            return false;
        };
        let sun = Sun {
            intensity: v[3] as f32,
            azimuth: v[4],
            elevation: v[5],
            y_up: v[6] != 0.,
            shadows: v[7] != 0.,
        };
        let mut view = View::new(camera, [width, height], sun);
        view.background = rgb(v);
        view.shadows = Shadows {
            cascades: super::geometry::index(v[8]).unwrap_or(0),
            size: size as u32,
            bias: v[10],
            distance: v[11],
        };
        view.decode = v[12] != 0.;
        if v[13] == 0. {
            view.lights.clear();
        }
        let Some(lights) = lights.iter().map(light).collect::<Option<Vec<_>>>() else {
            return false;
        };
        view.lights.extend(lights);
        let Some(packed) = state.scene.pack(&view) else {
            return false;
        };
        data.clear();
        data.extend(packed.clear.map(f64::from));
        state.floats = [packed.view, packed.shadow_views.concat(), packed.instances];
        state.words[0] = draws(&packed.draws);
        state.words[1] = draws(&packed.shadow_draws);
        true
    })
}

/// Load an example scene by its index. The output is the input of `render_pack` for its view.
#[no_mangle]
pub extern "C" fn render_gallery(index: usize, width: u32, height: u32) -> usize {
    with(|state, data| {
        data.clear();
        let name = gallery::NAMES.get(index);
        let Some((scene, view)) = name.and_then(|name| gallery::build(name, [width, height]))
        else {
            return 0;
        };
        *state = State {
            scene,
            ..State::default()
        };
        view_input(&view, data);
        data.len()
    })
}

fn view_input(view: &View, data: &mut Vec<f64>) {
    let xyz = |v: Vec3| [v.x, v.y, v.z];
    let c = view.camera;
    data.extend([c.eye, c.target, c.up].into_iter().flat_map(xyz));
    data.extend(match c.lens {
        Lens::Perspective { fov_y_deg } => [0., fov_y_deg],
        Lens::Orthographic { height } => [1., height],
    });
    data.extend([c.near, c.far]);
    data.extend([view.background.r, view.background.g, view.background.b].map(f64::from));
    // The list below holds all lights, so there is no separate sun.
    data.extend([0.; 5]);
    let s = view.shadows;
    data.extend([s.cascades as f64, f64::from(s.size), s.bias, s.distance]);
    data.extend([f64::from(view.decode), 0.]);
    for light in &view.lights {
        let head = |kind: f64, color: [f32; 3], intensity: f32| {
            let [r, g, b] = color.map(f64::from);
            [kind, r, g, b, f64::from(intensity)]
        };
        let (head, place, direction, tail) = match *light {
            Light::Ambient { color, intensity } => {
                (head(0., color, intensity), Vec3::ZERO, Vec3::ZERO, [0.; 2])
            }
            Light::Directional {
                color,
                intensity,
                direction,
                shadows,
            } => {
                let tail = [f64::from(shadows), 0.];
                (head(1., color, intensity), direction, Vec3::ZERO, tail)
            }
            Light::Point {
                color,
                intensity,
                position,
            } => (head(2., color, intensity), position, Vec3::ZERO, [0.; 2]),
            Light::Spot {
                color,
                intensity,
                position,
                direction,
                inner,
                outer,
            } => {
                let tail = [inner, outer];
                (head(3., color, intensity), position, direction, tail)
            }
        };
        data.extend(head);
        data.extend(xyz(place));
        data.extend(xyz(direction));
        data.extend(tail);
        data.push(0.);
    }
}

/// Address of a buffer: 0 view, 1 shadow views, 2 instances, 3 draws, 4 shadow draws,
/// 5 materials, 6 vertices, 7 indices, 8 bytes, 9 texture IDs of the materials. The output holds
/// the number of its elements.
#[no_mangle]
pub extern "C" fn render_buffer(kind: usize) -> *const u8 {
    with(|state, data| {
        fn part<T>(data: &mut Vec<f64>, v: &[T]) -> *const u8 {
            data.clear();
            data.push(v.len() as f64);
            v.as_ptr().cast()
        }
        match kind {
            0..=2 => part(data, &state.floats[kind]),
            3 | 4 => part(data, &state.words[kind - 3]),
            5 => {
                // Keep the material data alive in the slot of the view until the next call.
                state.words[2] = state
                    .scene
                    .pack_materials()
                    .into_iter()
                    .map(f32::to_bits)
                    .collect();
                part(data, &state.words[2])
            }
            6 => part(data, state.scene.vertices()),
            7 => part(data, state.scene.indices()),
            8 => part(data, &state.bytes),
            9 => {
                let maps = state.scene.materials().iter().flat_map(|m| m.maps);
                state.words[3] = maps.map(|id| id.map_or(u32::MAX, |id| id as u32)).collect();
                part(data, &state.words[3])
            }
            _ => std::ptr::null(),
        }
    })
}

/// The range of changed vertex values since the last call: start and end, or nothing.
#[no_mangle]
pub extern "C" fn render_changes() -> usize {
    with(|state, data| {
        data.clear();
        if let Some(range) = state.scene.take_changes() {
            data.extend([range.start as f64, range.end as f64]);
        }
        data.len()
    })
}

/// Project points to pixels. The input holds the camera and then the points. Each result has
/// x, y and the distance along the view, or three times NaN for a point behind the camera.
#[no_mangle]
pub extern "C" fn render_project(width: u32, height: u32) -> usize {
    with(|_, data| {
        let Some(camera) = camera(data) else {
            return 0;
        };
        let points: Vec<Vec3> = data[CAMERA..]
            .as_chunks::<3>()
            .0
            .iter()
            .map(|p| xyz(p))
            .collect();
        data.clear();
        for p in points {
            let pixel = camera.project(p, [width, height]);
            data.extend(pixel.map_or([f64::NAN; 3], |([x, y], depth)| [x, y, depth]));
        }
        data.len()
    })
}

/// The ray through a pixel: 6 numbers. The input holds the camera, x and y.
#[no_mangle]
pub extern "C" fn render_ray(width: u32, height: u32) -> usize {
    with(|_, data| {
        let ray = camera(data)
            .zip(data.get(CAMERA..CAMERA + 2))
            .and_then(|(camera, p)| camera.ray([p[0], p[1]], [width, height]));
        data.clear();
        if let Some((p, d)) = ray {
            data.extend([p.x, p.y, p.z, d.x, d.y, d.z]);
        }
        data.len()
    })
}

/// The nearest object on a ray: object, particle and distance.
#[no_mangle]
pub extern "C" fn render_pick() -> usize {
    with(|state, data| {
        let hit = (data.len() == 6)
            .then(|| state.scene.pick(xyz(data), xyz(&data[3..]).normalized()))
            .flatten();
        data.clear();
        if let Some((object, particle, distance)) = hit {
            data.extend([object as f64, particle as f64, distance]);
        }
        data.len()
    })
}

/// World bounds of the visible objects that cast shadows: minimum and maximum.
#[no_mangle]
pub extern "C" fn render_bounds() -> usize {
    with(|state, data| {
        let b = state.scene.bounds();
        data.clear();
        if !b.is_inverted() {
            data.extend([b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]);
        }
        data.len()
    })
}

// The JavaScript driver binds the textures in this order.
const _: () = assert!(Map::Opacity as usize + 1 == MAPS);

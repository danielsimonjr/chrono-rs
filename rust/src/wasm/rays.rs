//! Ray-traced sensors of the world, on the CPU or for the WebGPU driver
//! `ray-tracer.mjs`. The wrapper `raySensors` owns the call order.
use super::{
    geometry::{DATA, INPUT},
    sensors::{compiled_radar, decode_beam, decode_lens, pack_lidar, pack_radar, sensor_pose},
    WORLD,
};
use crate::{
    camera::{Denoiser, DepthCamera, Label, SurfacePixel},
    lidar::{Beam, Lidar, LidarWindow, Return, ReturnMode},
    math::{f32_from_bytes, Frame, Quat, Vec3},
    radar::{mount_velocity, Radar},
    rays::{
        device::{self, Error, Job, Setup, Words},
        schlick_phase, Aperture, Background, ColorCamera, ColorPixel, Hapke, Integrator, Light,
        Lighting, Material, Ray, Reflectance, Scene, Shot, Texture, Textures, TimeBins,
    },
    sensor::Formulas,
};
use std::{
    cell::{Cell, RefCell},
    sync::Arc,
};

// A sensor of a job that waits for its image.
enum Request {
    Lidar(Lidar, (Beam, Formulas, ReturnMode)),
    Radar(Radar, Vec3),
    Camera(DepthCamera),
    Color(ColorCamera),
}

struct State {
    scene: Scene,
    images: Vec<Arc<Texture>>,
    setup: Option<Setup>,
    // World poses of all bodies at the start of the exposure.
    first: Vec<Frame>,
    time: f64,
    shot: Shot,
    // World velocity of a mounted sensor, and its offset on the body.
    velocity: Vec3,
    offset: Frame,
    request: Option<Request>,
}

thread_local! {
    static RAYS: RefCell<Option<State>> = const { RefCell::new(None) };
    // The time axis of the timed integrators of rays_color and rays_transient.
    static BINS: Cell<TimeBins> = Cell::new(TimeBins::default());
    // The denoiser of rays_color.
    static DENOISER: Cell<Option<Denoiser>> = const { Cell::new(None) };
    // The thin lens of rays_color and rays_transient.
    static APERTURE: Cell<Option<Aperture>> = const { Cell::new(None) };
}

// Values in a material row and in a light row.
const MATERIAL: usize = 35;
const LIGHT: usize = 16;

fn vector(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

// An image by its index. A negative index is no image.
fn image(images: &[Arc<Texture>], v: f64) -> Option<Option<Arc<Texture>>> {
    if v < 0. {
        return Some(None);
    }
    images.get(v as usize).cloned().map(Some)
}

fn read_material(images: &[Arc<Texture>], v: &[f64; MATERIAL]) -> Option<Material> {
    let id = |v: f64| ((0.0..=65535.).contains(&v) && v.fract() == 0.).then_some(v as u16);
    let map = |i: usize| image(images, v[28 + i]);
    Some(Material {
        lidar_intensity: v[0],
        radar_backscatter: v[1],
        label: Label {
            class_id: id(v[2])?,
            instance_id: id(v[3])?,
        },
        diffuse: vector(&v[4..]),
        specular: vector(&v[7..]),
        emissive: vector(&v[10..]),
        emissive_power: v[13],
        opacity: v[14],
        roughness: v[15],
        metallic: v[16],
        specular_workflow: v[17] != 0.,
        reflectance: match v[18] as i32 {
            0 => Reflectance::Principled,
            1 => Reflectance::Diffuse,
            2 => Reflectance::Specular,
            4 => Reflectance::VdbVol,
            _ => Reflectance::Hapke(Hapke {
                albedo: v[21],
                shape: v[22],
                weight: v[23],
                opposition: v[24],
                opposition_width: v[25],
                filling: v[26],
                slope: v[27],
            }),
        },
        texture_scale: [v[19], v[20]],
        textures: Textures {
            diffuse: map(0)?,
            specular: map(1)?,
            normal: map(2)?,
            metallic: map(3)?,
            roughness: map(4)?,
            opacity: map(5)?,
            weight: map(6)?,
        },
        ..Material::default()
    })
}

// Images as RGBA bytes in the shared byte buffer, one after the other.
fn read_images(sizes: &[f64]) -> Option<Vec<Arc<Texture>>> {
    INPUT.with_borrow(|bytes| {
        let mut texels = bytes.as_chunks::<4>().0;
        let read = |size: &[f64; 2]| {
            let [width, height] = size.map(|v| v as usize);
            let (image, rest) = texels.split_at_checked(width.checked_mul(height)?)?;
            texels = rest;
            Texture::new(width, height, image.to_vec()).map(Arc::new)
        };
        sizes.as_chunks::<2>().0.iter().map(read).collect()
    })
}

fn read_light(images: &[Arc<Texture>], v: &[f64; LIGHT]) -> Option<Light> {
    let (constant, position, color, range) = (v[1] != 0., vector(&v[2..]), vector(&v[5..]), v[8]);
    Some(match v[0] as i32 {
        0 => Light::Point {
            position,
            color,
            range,
            constant,
        },
        1 => Light::Spot {
            position,
            color,
            range,
            constant,
            direction: vector(&v[9..]),
            falloff_start: v[12],
            width: v[13],
        },
        2 => Light::Directional {
            color,
            elevation: v[9],
            azimuth: v[10],
        },
        3 => Light::Rectangle {
            position,
            color,
            range,
            constant,
            length: vector(&v[9..]),
            width: vector(&v[12..]),
        },
        4 => Light::Disk {
            position,
            color,
            range,
            constant,
            direction: vector(&v[9..]),
            radius: v[12],
        },
        _ => Light::Environment {
            map: image(images, v[9])??,
            scale: v[10],
        },
    })
}

// The background, the ambient light, the fog and the limits, then the lights.
fn read_lighting(images: &[Arc<Texture>], data: &[f64]) -> Option<Lighting> {
    let (v, lights) = data.split_at_checked(18)?;
    let (lights, rest) = lights.as_chunks::<LIGHT>();
    if !rest.is_empty() {
        return None;
    }
    Some(Lighting {
        background: match v[0] as i32 {
            0 => Background::Solid(vector(&v[1..])),
            1 => Background::Gradient {
                zenith: vector(&v[1..]),
                horizon: vector(&v[4..]),
            },
            _ => Background::Map(image(images, v[7])??),
        },
        ambient: vector(&v[8..]),
        fog_color: vector(&v[11..]),
        fog_scattering: v[14],
        epsilon: v[15],
        cutoff: v[16],
        max_depth: v[17] as u32,
        lights: lights
            .iter()
            .map(|row| read_light(images, row))
            .collect::<Option<_>>()?,
    })
}

/// Take a snapshot of the world. The shared input holds the number of images,
/// their sizes, and one row of values for each material: one material for all
/// bodies, or one for each body.
#[no_mangle]
pub extern "C" fn rays_create() -> i32 {
    let state = WORLD.with_borrow(|world| {
        let (images, materials) = DATA.with_borrow(|data| {
            let (count, data) = data.split_first()?;
            let (sizes, data) = data.split_at_checked(2 * *count as usize)?;
            let images = read_images(sizes)?;
            let (rows, rest) = data.as_chunks::<MATERIAL>();
            if !rest.is_empty() || (rows.len() > 1 && rows.len() != world.bodies().len()) {
                return None;
            }
            let materials: Option<Vec<_>> =
                rows.iter().map(|row| read_material(&images, row)).collect();
            Some((images, materials?))
        })?;
        let window = LidarWindow::capture(world, Frame::IDENTITY, None)?;
        Some(State {
            scene: Scene::from_system(world, materials)?,
            images,
            setup: None,
            first: window.frames,
            time: window.time,
            shot: Shot::still(Frame::IDENTITY, window.time, None),
            velocity: Vec3::ZERO,
            offset: Frame::IDENTITY,
            request: None,
        })
    });
    let created = state.is_some();
    RAYS.set(state);
    created.into()
}

/// Follow the world after its bodies moved. With `exposure`, the last poses
/// become the start of the exposure, otherwise it has no duration.
#[no_mangle]
pub extern "C" fn rays_advance(exposure: bool) -> i32 {
    let advance = |state: &mut State| {
        WORLD.with_borrow(|world| {
            let mut scene = state.scene.clone();
            scene.advance(world)?;
            if !exposure {
                scene.freeze();
            }
            let window = LidarWindow::capture(world, Frame::IDENTITY, None)?;
            if window.frames.len() != state.first.len() {
                return None;
            }
            // The scene keeps the first poses of the objects.
            let last = std::mem::replace(&mut state.first, window.frames);
            if exposure {
                state.first = last;
            } else {
                state.time = window.time;
            }
            state.scene = scene;
            Some(())
        })
    };
    RAYS.with_borrow_mut(|slot| slot.as_mut().and_then(advance).is_some().into())
}

/// Place the sensor. A mounted sensor follows its body during the exposure. A
/// free sensor moves from the pose in the shared input, if there is one, to
/// the pose in the arguments.
#[no_mangle]
pub extern "C" fn rays_pose(
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    mount: i32,
) -> i32 {
    let offset = Frame::new(Vec3::new(x, y, z), Quat::new(w, qx, qy, qz));
    let place = |state: &mut State| {
        let time = WORLD.with_borrow(|world| world.time());
        let (end, ignore, velocity) = WORLD
            .with_borrow(|world| sensor_pose(world, mount, offset.position, offset.rotation))?;
        let start = match ignore {
            Some(id) => WORLD.with_borrow(|world| {
                // The frame of the body differs from the one of its shape.
                let body = world.body(id)?;
                let shape = body.collision_frame();
                let local = shape.inverse() * Frame::new(body.position, body.orientation);
                Some(*state.first.get(id)? * local * offset)
            })?,
            None => DATA.with_borrow(|data| match *data.as_slice() {
                [] => Some(end),
                [x, y, z, w, i, j, k] => {
                    Some(Frame::new(Vec3::new(x, y, z), Quat::new(w, i, j, k)))
                }
                _ => None,
            })?,
        };
        state.shot = Shot {
            start,
            end,
            time: [state.time, time],
            ignore,
        };
        state.velocity = velocity;
        state.offset = offset;
        Some(())
    };
    RAYS.with_borrow_mut(|slot| slot.as_mut().and_then(place).is_some().into())
}

/// The nearest surface along a ray from `x`, `y`, `z` (m) with the unit direction `dx`, `dy`, `dz` at the start of the
/// exposure: range (m), unit normal, texture coordinates, tangent and material index in the shared output. 10, or 0 for a
/// miss, an invalid ray or no ray sensors.
#[no_mangle]
pub extern "C" fn rays_surface(x: f64, y: f64, z: f64, dx: f64, dy: f64, dz: f64) -> i32 {
    let (origin, direction) = (Vec3::new(x, y, z), Vec3::new(dx, dy, dz));
    let unit = (direction.norm() - 1.).abs() <= 1e-6;
    if !(origin.is_finite() && unit) {
        return 0;
    }
    let row = RAYS.with_borrow(|slot| {
        let scene = &slot.as_ref()?.scene;
        let ray = Ray {
            origin,
            direction,
            time: 0.,
            near: 0.,
            far: f64::MAX,
            ignore: None,
        };
        let hit = scene.nearest(&ray)?;
        let s = scene.surface(&ray, &hit)?;
        let (n, t) = (s.normal, s.tangent);
        let [u, v] = s.uv;
        Some([
            hit.range,
            n.x,
            n.y,
            n.z,
            u,
            v,
            t.x,
            t.y,
            t.z,
            s.material as f64,
        ])
    });
    row.map_or(0, |row| write(vec![row], |row| row))
}

/// [schlick_phase]: the part of the light per steradian that a medium scatters.
#[no_mangle]
pub extern "C" fn rays_schlick_phase(cosine: f64, k: f64) -> f64 {
    schlick_phase(cosine, k)
}

/// The most vertices of [rays_deform], the limit of the mesh of a body.
pub const MAX_DEFORM_VERTICES: usize = 1 << 16;

/// `UpdateDeformableMeshes`: replace the vertices of the mesh of a body, and
/// of the bodies that share it, by the ones in the shared input, three
/// coordinates each in the local frame. The mesh of a body has no vertex
/// normals. Returns the number of changed objects, or 0 with the scene kept
/// for another count of vertices, more than [MAX_DEFORM_VERTICES] of them, a
/// value that is not finite and a body without a mesh. A device needs a new
/// [rays_setup].
#[no_mangle]
pub extern "C" fn rays_deform(body: usize) -> i32 {
    let input = DATA.with_borrow(|data| {
        let (points, rest) = data.as_chunks::<3>();
        (rest.is_empty() && points.len() <= MAX_DEFORM_VERTICES)
            .then(|| points.iter().map(|v| vector(v)).collect())
    });
    let deform = |state: &mut State| {
        let object = (state.scene.objects().iter()).position(|o| o.body == Some(body))?;
        let count = state.scene.deform(object, input?, Vec::new())?;
        state.setup = None;
        state.request = None;
        Some(count as i32)
    };
    RAYS.with_borrow_mut(|slot| slot.as_mut().and_then(deform).unwrap_or(0))
}

/// The fog scattering per metre that leaves 1/256 of the light after
/// `distance` metres, `SetFogScatteringFromDistance`. NaN for NaN.
#[no_mangle]
pub extern "C" fn rays_fog_scattering(distance: f64) -> f64 {
    Lighting::fog_scattering_from_distance(distance).unwrap_or(f64::NAN)
}

// Leave the text of a refusal in checkpoint_buffer. Return its negative size.
fn refuse(error: Error) -> i32 {
    let text = error.to_string().into_bytes();
    let size = text.len();
    INPUT.with(|input| input.replace(text));
    -(size as i32)
}

// Publish the sizes of the parts and leave their bytes in checkpoint_buffer.
fn publish(head: &[usize], parts: &[&Words]) -> i32 {
    INPUT.with(|input| input.replace(parts.iter().flat_map(|w| w.bytes()).collect()));
    DATA.with_borrow_mut(|out| {
        out.clear();
        let sizes = parts.iter().map(|w| 4 * w.len());
        out.extend(head.iter().copied().chain(sizes).map(|v| v as f64));
        out.len() as i32
    })
}

/// Pack the fixed buffers. The first value is the size of the object buffer.
#[no_mangle]
pub extern "C" fn rays_setup() -> i32 {
    RAYS.with_borrow_mut(|slot| {
        let Some(state) = slot else { return 0 };
        match Setup::new(&state.scene) {
            Ok(setup) => {
                let parts = [
                    &setup.nodes,
                    &setup.triangles,
                    &setup.corners,
                    &setup.materials,
                    &setup.texels,
                ];
                let size = publish(&[4 * setup.objects], &parts);
                state.setup = Some(setup);
                size
            }
            Err(error) => refuse(error),
        }
    })
}

fn begin(state: &mut State, job: Result<Job, Error>, request: Request) -> i32 {
    state.request = None;
    match job {
        Ok(job) => {
            state.request = Some(request);
            publish(
                &[job.rays, job.stride, job.chunk, job.state, job.passes],
                &[&job.parameters, &job.nodes, &job.objects, &job.table],
            )
        }
        Err(error) => refuse(error),
    }
}

// Leave the rows of a CPU image or of a finished job in the shared output.
fn write<T, const N: usize>(rows: Vec<T>, pack: impl Fn(T) -> [f64; N]) -> i32 {
    super::sensors::write_rows(rows, pack).unwrap_or(0) as i32
}

fn write_scan(
    lidar: &Lidar,
    (_, formulas, mode): (Beam, Formulas, ReturnMode),
    mut returns: Vec<Return>,
) -> i32 {
    formulas
        .fill(lidar, mode, &mut returns)
        .map_or(0, |_| write(returns, pack_lidar))
}

/// Scan on the CPU, or prepare the job of the entry point `lidar`.
#[no_mangle]
pub extern "C" fn rays_lidar(
    width: usize,
    height: usize,
    fov: f64,
    low: f64,
    high: f64,
    near: f64,
    far: f64,
    sample_radius: usize,
    horizontal: f64,
    vertical: f64,
    shape: i32,
    mode: i32,
    gpu: bool,
) -> i32 {
    let sensor = Lidar::new(width, height, fov, low, high, near, far)
        .zip(decode_beam(
            sample_radius,
            horizontal,
            vertical,
            shape,
            mode,
        ))
        .filter(|(_, beam)| {
            super::sensors::wasm_returns(width, height, beam.0.mode.returns_per_beam())
        });
    RAYS.with_borrow_mut(|slot| {
        let (Some(state), Some((lidar, beam))) = (slot, sensor) else {
            return 0;
        };
        if gpu {
            let Some(setup) = &state.setup else { return 0 };
            let job = device::lidar(setup, &state.scene, &state.shot, &lidar, beam.0);
            return begin(state, job, Request::Lidar(lidar, beam));
        }
        lidar
            .scan_scene(&state.scene, &state.shot, beam.0)
            .map_or(0, |returns| write_scan(&lidar, beam, returns))
    })
}

/// Trace a radar with the velocity of its mount plus the given world velocity,
/// on the CPU or as the job of the entry point `surfaces`. `quirks` is the code
/// of the export `radar`.
#[no_mangle]
pub extern "C" fn rays_radar(
    width: usize,
    height: usize,
    fov: f64,
    vertical_fov: f64,
    near: f64,
    far: f64,
    x: f64,
    y: f64,
    z: f64,
    quirks: u32,
    gpu: bool,
) -> i32 {
    RAYS.with_borrow_mut(|slot| {
        let (Some(state), Some(mut radar), Some(compiled)) = (
            slot,
            Radar::new(width, height, fov, vertical_fov, near, far)
                .filter(|_| super::sensors::wasm_returns(width, height, 1)),
            compiled_radar(quirks),
        ) else {
            return 0;
        };
        radar.compiled_quirks = compiled;
        let mut velocity = state.velocity;
        if let (Some(id), Some(_)) = (state.shot.ignore, compiled) {
            let Some((v, w, q)) = WORLD.with_borrow(|world| {
                world
                    .body(id)
                    .map(|b| (b.velocity, b.angular_velocity, b.orientation))
            }) else {
                return 0;
            };
            velocity = mount_velocity(compiled, v, w, q, state.offset);
        }
        let velocity = velocity + Vec3::new(x, y, z);
        if !velocity.is_finite() {
            return 0;
        }
        if gpu {
            let Some(setup) = &state.setup else { return 0 };
            let job = device::radar(setup, &state.scene, &state.shot, &radar);
            return begin(state, job, Request::Radar(radar, velocity));
        }
        radar
            .scan_scene(&state.scene, &state.shot, velocity)
            .map_or(0, |returns| write(returns, pack_radar))
    })
}

/// Trace depth, normal and label of each pixel on the CPU, or prepare the job
/// of the entry point `surfaces`. At most 2^19 pixels.
#[no_mangle]
pub extern "C" fn rays_camera(
    width: usize,
    height: usize,
    fov: f64,
    near: f64,
    max_depth: f64,
    lens: i32,
    k1: f64,
    k2: f64,
    k3: f64,
    seed: u32,
    gpu: bool,
) -> i32 {
    // The image and its rows in the shared output take 96 bytes a pixel.
    if width.checked_mul(height).is_none_or(|n| n > COLOR_PIXELS) {
        return 0;
    }
    let camera = decode_lens(lens, [k1, k2, k3])
        .and_then(|lens| DepthCamera::new(width, height, fov, near, max_depth, lens));
    RAYS.with_borrow_mut(|slot| {
        let (Some(state), Some(camera)) = (slot, camera) else {
            return 0;
        };
        if gpu {
            let Some(setup) = &state.setup else { return 0 };
            let job = device::camera(setup, &state.scene, &state.shot, &camera, seed);
            return begin(state, job, Request::Camera(camera));
        }
        camera
            .surfaces_scene(&state.scene, &state.shot, seed)
            .map_or(0, |pixels| write(pixels, pack_surface))
    })
}

fn pack_surface(q: SurfacePixel) -> [f64; 6] {
    let label = [q.label.class_id, q.label.instance_id].map(f64::from);
    [
        q.depth, q.normal.x, q.normal.y, q.normal.z, label[0], label[1],
    ]
}

/// Set the time axis of the timed integrators, [TimeBins] in seconds or, for
/// the mitransient integrator, in metres. 1, or 0 with the axis unchanged for
/// an invalid one.
#[no_mangle]
pub extern "C" fn rays_time_bins(start: f64, width: f64, count: usize) -> i32 {
    let bins = TimeBins {
        start,
        width,
        count,
    };
    if !bins.valid() {
        return 0;
    }
    BINS.set(bins);
    1
}

/// Set the denoiser of rays_color, [Denoiser]: 0 passes turn it off. 1, or 0
/// with the denoiser unchanged for invalid values.
#[no_mangle]
pub extern "C" fn rays_denoiser(
    passes: u32,
    sigma_color: f64,
    sigma_albedo: f64,
    sigma_normal: f64,
) -> i32 {
    let denoiser = Denoiser {
        passes,
        sigma_color,
        sigma_albedo,
        sigma_normal,
    };
    if passes != 0 && !denoiser.valid() {
        return 0;
    }
    DENOISER.set((passes != 0).then_some(denoiser));
    1
}

/// Set the thin lens of rays_color and rays_transient, [Aperture]: a zero radius is the pinhole. 1, or 0 with the lens
/// unchanged for invalid values.
#[no_mangle]
pub extern "C" fn rays_aperture(radius: f64, focal_distance: f64) -> i32 {
    let lens = Aperture {
        radius,
        focal_distance,
    };
    if radius != 0. && !lens.valid() {
        return 0;
    }
    APERTURE.set((radius != 0.).then_some(lens));
    1
}

/// [Aperture::sample]: the offset and the direction of one ray in the shared output, for the unit direction `x`, `y`, `z`
/// of its pinhole ray and two random numbers. 6, or 0 for invalid values.
#[no_mangle]
pub extern "C" fn rays_aperture_sample(
    radius: f64,
    focal_distance: f64,
    x: f64,
    y: f64,
    z: f64,
    a: f64,
    b: f64,
) -> i32 {
    let lens = Aperture {
        radius,
        focal_distance,
    };
    let direction = Vec3::new(x, y, z);
    let unit = (direction.norm() - 1.).abs() <= 1e-6;
    if !(lens.valid() && unit && [a, b].iter().all(|v| (0.0..=1.).contains(v))) {
        return 0;
    }
    let ray = lens.sample(direction, [a, b]);
    ray.map_or(0, |(p, d)| {
        write(vec![[p.x, p.y, p.z, d.x, d.y, d.z]], |row| row)
    })
}

/// The most pixels of rays_color and rays_camera: 160 bytes a pixel for a
/// color image and its copy in the shared output, 80 MiB.
const COLOR_PIXELS: usize = 1 << 19;

/// The camera of rays_color and rays_transient, `None` for invalid flags or
/// more than [COLOR_PIXELS].
fn color_camera(
    (width, height, fov): (usize, usize, f64),
    (lens, k1, k2, k3): (i32, f64, f64, f64),
    factor: usize,
    gamma: f64,
    flags: u32,
) -> Option<ColorCamera> {
    if width.checked_mul(height)? > COLOR_PIXELS {
        return None;
    }
    let lens = decode_lens(lens, [k1, k2, k3])?;
    let mut camera = ColorCamera::new(width, height, fov, lens)?;
    camera.factor = factor;
    camera.gamma = gamma;
    let others = [
        Integrator::Volumetric,
        Integrator::Transient,
        Integrator::TimeGated,
        Integrator::MiTransient,
    ];
    camera.integrator = match (flags & 1, flags >> 5) {
        (0, 0) => Integrator::Legacy,
        (1, 0) => Integrator::Path,
        (0, k @ 1..=4) => others[k as usize - 1],
        _ => return None,
    };
    camera.indirect = flags & 2 != 0;
    camera.fog = flags & 4 != 0;
    camera.compiled_quirks = flags & 8 != 0;
    camera.physical = flags & 16 != 0;
    camera.bins = BINS.get();
    camera.denoiser = DENOISER.get();
    camera.aperture = APERTURE.get();
    Some(camera)
}

/// Render colors, distance, material color and normal of each pixel on the CPU,
/// or prepare the job of the entry point `camera`. The shared input holds the
/// lighting. `flags` holds the path integrator, the indirect light, the fog,
/// [ColorCamera::compiled_quirks] and [ColorCamera::physical] in bits 0 to 4,
/// and in bits 5 to 7 the volumetric (1), transient (2), time-gated (3) or
/// mitransient (4) integrator, which run on the CPU only, on the axis of
/// rays_time_bins. The denoiser of rays_denoiser filters the image on the
/// CPU. At most 2^19 pixels.
#[no_mangle]
pub extern "C" fn rays_color(
    width: usize,
    height: usize,
    fov: f64,
    lens: i32,
    k1: f64,
    k2: f64,
    k3: f64,
    factor: usize,
    gamma: f64,
    flags: u32,
    seed: u32,
    gpu: bool,
) -> i32 {
    let camera = color_camera(
        (width, height, fov),
        (lens, k1, k2, k3),
        factor,
        gamma,
        flags,
    );
    RAYS.with_borrow_mut(|slot| {
        let (Some(state), Some(camera)) = (slot, camera) else {
            return 0;
        };
        let Some(lighting) = DATA.with_borrow(|data| read_lighting(&state.images, data)) else {
            return 0;
        };
        if gpu {
            let Some(setup) = &state.setup else { return 0 };
            let job = device::color(setup, &state.scene, &state.shot, &camera, &lighting, seed);
            return begin(state, job, Request::Color(camera));
        }
        camera
            .render(&state.scene, &state.shot, &lighting, seed)
            .map_or(0, |pixels| write(pixels, pack_color))
    })
}

/// Render the light of each pixel in each bin of the axis of rays_time_bins
/// on the CPU, [ColorCamera::render_transient]: `count + 1` rows of three
/// values for a pixel, the bin outside the axis last. The shared input holds
/// the lighting and `flags` are the ones of rays_color with a timed
/// integrator. The number of values, or 0 for invalid input or more than 2^20
/// rows.
#[no_mangle]
pub extern "C" fn rays_transient(
    width: usize,
    height: usize,
    fov: f64,
    lens: i32,
    k1: f64,
    k2: f64,
    k3: f64,
    factor: usize,
    flags: u32,
    seed: u32,
) -> i32 {
    let camera = color_camera((width, height, fov), (lens, k1, k2, k3), factor, 1., flags);
    RAYS.with_borrow(|slot| {
        let (Some(state), Some(camera)) = (slot, camera) else {
            return 0;
        };
        let Some(lighting) = DATA.with_borrow(|data| read_lighting(&state.images, data)) else {
            return 0;
        };
        camera
            .render_transient(&state.scene, &state.shot, &lighting, seed)
            .map_or(0, |film| write(film, |v| [v.x, v.y, v.z]))
    })
}

fn pack_color(q: ColorPixel) -> [f64; 10] {
    let (c, a, n) = (q.color, q.albedo, q.normal);
    [c.x, c.y, c.z, q.distance, a.x, a.y, a.z, n.x, n.y, n.z]
}

/// Apply the image in input_buffer to the sensor of the last job. The rows are
/// the ones of the CPU path.
#[no_mangle]
pub extern "C" fn rays_finish() -> i32 {
    let image = INPUT.with_borrow(|bytes| f32_from_bytes(bytes));
    let result = RAYS.with_borrow_mut(|slot| {
        let state = slot.as_mut()?;
        let (scene, shot) = (&state.scene, &state.shot);
        Some(match state.request.take()? {
            Request::Lidar(lidar, beam) => device::lidar_returns(&lidar, beam.0, &image)
                .map(|returns| write_scan(&lidar, beam, returns)),
            Request::Radar(radar, velocity) => {
                device::radar_returns(&radar, scene, shot, velocity, &image)
                    .map(|returns| write(returns, pack_radar))
            }
            Request::Camera(camera) => device::camera_pixels(&camera, scene, &image)
                .map(|pixels| write(pixels, pack_surface)),
            Request::Color(camera) => {
                device::color_pixels(&camera, &image).map(|pixels| write(pixels, pack_color))
            }
        })
    });
    match result {
        None => 0,
        Some(Ok(size)) => size,
        Some(Err(error)) => refuse(error),
    }
}

//! Ray-traced sensors of the world, on the CPU or for the WebGPU driver
//! `ray-tracer.mjs`. The wrapper `raySensors` owns the call order.
use super::{
    geometry::{DATA, INPUT},
    sensors::{decode_beam, decode_lens, pack_lidar, pack_radar, sensor_pose},
    WORLD,
};
use crate::{
    camera::{DepthCamera, Label, SurfacePixel},
    lidar::{Beam, Lidar, LidarWindow, Return, ReturnMode},
    math::{f32_from_bytes, Frame, Quat, Vec3},
    radar::Radar,
    rays::{
        device::{self, Error, Job, Setup, Words},
        Material, Scene, Shot,
    },
    sensor::Formulas,
};
use std::cell::RefCell;

// A sensor of a job that waits for its image.
enum Request {
    Lidar(Lidar, (Beam, Formulas, ReturnMode)),
    Radar(Radar, Vec3),
    Camera(DepthCamera),
}

struct State {
    scene: Scene,
    setup: Option<Setup>,
    // World poses of all bodies at the start of the exposure.
    first: Vec<Frame>,
    time: f64,
    shot: Shot,
    // World velocity of a mounted sensor.
    velocity: Vec3,
    request: Option<Request>,
}

thread_local! {
    static RAYS: RefCell<Option<State>> = const { RefCell::new(None) };
}

// Values in a material row.
const MATERIAL: usize = 4;

fn read_material(v: &[f64; MATERIAL]) -> Option<Material> {
    let id = |v: f64| ((0.0..=65535.).contains(&v) && v.fract() == 0.).then_some(v as u16);
    Some(Material {
        lidar_intensity: v[0],
        radar_backscatter: v[1],
        label: Label {
            class_id: id(v[2])?,
            instance_id: id(v[3])?,
        },
        ..Material::default()
    })
}

/// Take a snapshot of the world. The shared input holds one row of values for
/// each material: one material for all bodies, or one for each body.
#[no_mangle]
pub extern "C" fn rays_create() -> i32 {
    let state = WORLD.with_borrow(|world| {
        let materials = DATA.with_borrow(|data| {
            let (rows, rest) = data.as_chunks::<MATERIAL>();
            if !rest.is_empty() || (rows.len() > 1 && rows.len() != world.bodies().len()) {
                return None;
            }
            rows.iter().map(read_material).collect::<Option<Vec<_>>>()
        })?;
        let window = LidarWindow::capture(world, Frame::IDENTITY, None)?;
        Some(State {
            scene: Scene::from_system(world, materials)?,
            setup: None,
            first: window.frames,
            time: window.time,
            shot: Shot::still(Frame::IDENTITY, window.time, None),
            velocity: Vec3::ZERO,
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
        Some(())
    };
    RAYS.with_borrow_mut(|slot| slot.as_mut().and_then(place).is_some().into())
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
                &[job.rays, job.stride, job.chunk],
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
    let sensor = Lidar::new(width, height, fov, low, high, near, far).zip(decode_beam(
        sample_radius,
        horizontal,
        vertical,
        shape,
        mode,
    ));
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
/// on the CPU or as the job of the entry point `surfaces`.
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
    gpu: bool,
) -> i32 {
    RAYS.with_borrow_mut(|slot| {
        let (Some(state), Some(radar)) = (
            slot,
            Radar::new(width, height, fov, vertical_fov, near, far),
        ) else {
            return 0;
        };
        let velocity = state.velocity + Vec3::new(x, y, z);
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
/// of the entry point `surfaces`.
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
        })
    });
    match result {
        None => 0,
        Some(Ok(size)) => size,
        Some(Err(error)) => refuse(error),
    }
}

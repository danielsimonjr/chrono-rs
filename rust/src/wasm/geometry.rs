//! An instance owns its text input and output arrays. The JS wrapper copies
//! each array before any further Wasm operation can grow linear memory.
use crate::{
    curve::BezierCurve,
    geometry::{
        CachedContact, CollisionMesh, ContactManifold, ManifoldPoint, ScalarContact, TrianglePair,
    },
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};
use std::cell::RefCell;

thread_local! {
    pub(super) static INPUT:RefCell<Vec<u8>>=const {RefCell::new(Vec::new())};
    pub(super) static DATA:RefCell<Vec<f64>>=const {RefCell::new(Vec::new())};
    pub(super) static PATH:RefCell<Option<BezierCurve>>=const {RefCell::new(None)};
}

/// The numbers of DATA, taken for one call instead of copied. Dropping it puts them back, so a rejected call leaves
/// DATA as it was; [Input::publish_within] moves the result into DATA.
pub(super) struct Input(Option<Vec<f64>>);

impl Input {
    pub(super) fn take() -> Self {
        Self(Some(DATA.with_borrow_mut(std::mem::take)))
    }

    /// Publish `numbers` and return their count, or keep the input and return 0 when there are more than `limit`.
    pub(super) fn publish_within(mut self, numbers: Vec<f64>, limit: usize) -> usize {
        if numbers.len() > limit {
            return 0;
        }
        self.0 = None;
        let count = numbers.len();
        DATA.set(numbers);
        count
    }

}

impl std::ops::Deref for Input {
    type Target = [f64];
    fn deref(&self) -> &[f64] {
        self.0.as_deref().unwrap_or_default()
    }
}

impl Drop for Input {
    fn drop(&mut self) {
        if let Some(numbers) = self.0.take() {
            DATA.set(numbers);
        }
    }
}

pub(super) fn index(value: f64) -> Option<usize> {
    let i = value as u32;
    (f64::from(i) == value).then_some(i as usize)
}

// Rigid collision and SCM each have their own geometry size limit.
pub(super) struct Geometry {
    pub(super) vertices: Vec<Vec3>,
    pub(super) triangles: Vec<[usize; 3]>,
}

pub(super) fn read_geometry(
    data: &mut &[f64],
    nv: usize,
    nt: usize,
    limit: usize,
) -> Option<Geometry> {
    if !(3..=limit).contains(&nv) || !(1..=limit).contains(&nt) {
        return None;
    }
    let (xyz, rest) = data.split_at_checked(nv.checked_mul(3)?)?;
    let (indices, rest) = rest.split_at_checked(nt.checked_mul(3)?)?;
    let mut vertices = Vec::new();
    vertices.try_reserve_exact(nv).ok()?;
    for &[x, y, z] in xyz.as_chunks::<3>().0 {
        vertices.push(Vec3::new(x, y, z));
    }
    let mut triangles = Vec::new();
    triangles.try_reserve_exact(nt).ok()?;
    for &[a, b, c] in indices.as_chunks::<3>().0 {
        triangles.push([index(a)?, index(b)?, index(c)?]);
    }
    *data = rest;
    Some(Geometry {
        vertices,
        triangles,
    })
}

pub(super) fn read_surface(
    data: &mut &[f64],
    nv: usize,
    nt: usize,
    limit: usize,
) -> Option<TriangleMesh> {
    let geometry = read_geometry(data, nv, nt, limit)?;
    TriangleMesh::new(geometry.vertices, geometry.triangles).ok()
}

/// Largest shared input buffer of the Wasm boundary, in bytes: the byte input of `input_buffer`, the numbers of
/// `mesh_values` and the texture bytes of `render_bytes`. It holds the largest file that a reader accepts (64 MiB
/// checkpoints and archives) and keeps one buffer well below the 96 MiB of Wasm memory of one call. A larger request
/// returns a null pointer and leaves the previous buffer as it was.
pub(crate) const MAX_INPUT_BYTES: usize = 64 << 20;

#[no_mangle]
pub extern "C" fn input_buffer(len: usize) -> *mut u8 {
    if len > MAX_INPUT_BYTES {
        return std::ptr::null_mut();
    }
    INPUT.with_borrow_mut(|bytes| {
        bytes.clear();
        if bytes.try_reserve_exact(len).is_err() {
            return std::ptr::null_mut();
        }
        bytes.resize(len, 0);
        bytes.as_mut_ptr()
    })
}

#[no_mangle]
pub extern "C" fn output_buffer() -> *const f64 {
    DATA.with_borrow(|data| data.as_ptr())
}

// The final two poses are position and wxyz. Keep the original unit
// vectors and rotations for scalar contact threshold tests.
fn contact_poses(data: &[f64]) -> Option<(Frame, Frame)> {
    let ([a, b], []) = data.as_chunks::<7>() else {
        return None;
    };
    let frame = |&[x, y, z, w, i, j, k]: &[f64; 7]| Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(w, i, j, k),
    };
    Some((frame(a), frame(b)))
}

fn contact_vectors(data: &[f64]) -> [Vec3; 3] {
    let xyz = |i: usize| Vec3::new(data[i], data[i + 1], data[i + 2]);
    [xyz(0), xyz(3), xyz(6)]
}

fn contact_input(data: &[f64]) -> Option<(Frame, Frame, [Vec3; 3])> {
    let (vectors, poses) = data.split_first_chunk::<9>()?;
    let (a, b) = contact_poses(poses)?;
    Some((a, b, contact_vectors(vectors)))
}

fn write_manifold_point(data: &mut Vec<f64>, point: &ManifoldPoint) {
    for v in [point.local_a, point.local_b, point.normal_on_b] {
        data.extend([v.x, v.y, v.z]);
    }
}

fn read_cached_contact(record: &[f64; 10]) -> CachedContact {
    let [local_a, local_b, normal_on_b] = contact_vectors(record);
    let point = ManifoldPoint {
        local_a,
        local_b,
        normal_on_b,
    };
    CachedContact {
        point,
        distance: record[9],
    }
}

// Both queries have the same ABI. Keep the original separated-only export.
macro_rules! triangle_contact_export {
    ($name:ident, $method:ident) => {
        #[no_mangle]
        pub extern "C" fn $name(
            hx: f64,
            hy: f64,
            hz: f64,
            cylinder: u32,
            mesh_first: u32,
            mesh_margin: f64,
            primitive_margin: f64,
            threshold: f64,
        ) -> i32 {
            triangle_contact(
                Vec3::new(hx, hy, hz),
                cylinder,
                mesh_first,
                mesh_margin,
                primitive_margin,
                threshold,
                TrianglePair::$method,
            )
        }
    };
}

triangle_contact_export!(separated_triangle_contact, separated_contact);
triangle_contact_export!(scalar_triangle_contact, scalar_contact);

/// Query one triangle and a box or cylinder. Invalid input is distinct
/// from a valid query without a contact.
fn triangle_contact(
    half: Vec3,
    cylinder: u32,
    mesh_first: u32,
    mesh_margin: f64,
    primitive_margin: f64,
    threshold: f64,
    query: fn(&TrianglePair, f64) -> Option<ScalarContact>,
) -> i32 {
    if cylinder > 1 || mesh_first > 1 {
        return -1;
    }
    DATA.with_borrow_mut(|data| {
        let Some((mesh_frame, primitive_frame, triangle)) = contact_input(data) else {
            return -1;
        };
        let pair = TrianglePair {
            triangle,
            mesh_frame,
            primitive_frame,
            half,
            cylinder: cylinder != 0,
            mesh_first: mesh_first != 0,
            mesh_margin,
            primitive_margin,
        };
        if !pair.valid(threshold) {
            return -1;
        }
        let Some(hit) = query(&pair, threshold) else {
            return 0;
        };
        data.clear();
        for v in [hit.point_a, hit.point_b, hit.normal_on_b] {
            data.extend([v.x, v.y, v.z]);
        }
        data.push(hit.distance);
        10
    })
}

#[no_mangle]
pub extern "C" fn manifold_point_from_world() -> usize {
    DATA.with_borrow_mut(|data| {
        let Some((a, b, [point_a, point_b, normal])) = contact_input(data) else {
            return 0;
        };
        let Some(point) = ManifoldPoint::from_world(a, b, point_a, point_b, normal) else {
            return 0;
        };
        data.clear();
        write_manifold_point(data, &point);
        data.len()
    })
}

/// DATA holds up to four cached points, an optional candidate and two
/// poses. Return the number of result scalars (possibly zero), or -1.
#[no_mangle]
pub extern "C" fn update_contact_manifold(count: usize, has_candidate: u32, threshold: f64) -> i32 {
    if count > 4 || has_candidate > 1 {
        return -1;
    }
    DATA.with_borrow_mut(|data| {
        let size = 10 * (count + has_candidate as usize);
        let Some((records, poses)) = data.split_at_checked(size) else {
            return -1;
        };
        let Some((a, b)) = contact_poses(poses) else {
            return -1;
        };
        let records = records.as_chunks::<10>().0;
        let points: Vec<_> = records[..count].iter().map(read_cached_contact).collect();
        let candidate = records.get(count).map(read_cached_contact);
        let Some(mut manifold) = ContactManifold::from_points(&points) else {
            return -1;
        };
        if manifold.update(a, b, candidate, threshold).is_none() {
            return -1;
        }
        data.clear();
        for cached in manifold.points() {
            write_manifold_point(data, &cached.point);
            data.push(cached.distance);
        }
        data.len() as i32
    })
}

#[no_mangle]
pub extern "C" fn refresh_manifold_point(threshold: f64, report_margin: f64) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some((a, b, [local_a, local_b, normal_on_b])) = contact_input(data) else {
            return 0;
        };
        let point = ManifoldPoint {
            local_a,
            local_b,
            normal_on_b,
        };
        let Some(result) = point.refresh(a, b, threshold, report_margin) else {
            return 0;
        };
        data.clear();
        for v in [result.point_a, result.point_b] {
            data.extend([v.x, v.y, v.z]);
        }
        data.extend([
            result.distance,
            result.transverse_squared,
            f64::from(result.retained),
            f64::from(result.reported),
        ]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn parse_obj() -> usize {
    INPUT.with_borrow(|bytes| {
        let Ok(text) = std::str::from_utf8(bytes) else {
            return 0;
        };
        let Ok(mesh) = TriangleMesh::from_obj(text) else {
            return 0;
        };
        surface_data(&mesh)
    })
}

#[no_mangle]
pub extern "C" fn parse_stl() -> usize {
    INPUT.with_borrow(|bytes| {
        let Ok(mesh) = TriangleMesh::from_stl(bytes) else {
            return 0;
        };
        surface_data(&mesh)
    })
}

#[no_mangle]
pub extern "C" fn parse_collada() -> usize {
    INPUT.with_borrow(|bytes| {
        if bytes.len() > 8 * 1024 * 1024 {
            return 0;
        }
        let Ok(text) = std::str::from_utf8(bytes) else {
            return 0;
        };
        let Ok(mesh) = TriangleMesh::from_collada(text) else {
            return 0;
        };
        surface_data(&mesh)
    })
}

pub(super) fn surface_data(mesh: &TriangleMesh) -> usize {
    surface_data_with_normals(mesh, &mesh.vertex_normals())
}

pub(super) fn surface_data_with_normals(mesh: &TriangleMesh, normals: &[Vec3]) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([
            mesh.vertices().len() as f64,
            mesh.faces().len() as f64,
            mesh.area(),
            mesh.signed_volume(),
            u8::from(mesh.is_closed()) as f64,
        ]);
        for v in mesh.vertices().iter().chain(normals) {
            out.extend([v.x, v.y, v.z]);
        }
        for face in mesh.faces() {
            out.extend(face.map(|i| i as f64));
        }
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn parse_path(closed: bool) -> bool {
    INPUT.with_borrow(|bytes| {
        let Some(path) = std::str::from_utf8(bytes)
            .ok()
            .and_then(|s| BezierCurve::parse(s, closed))
        else {
            return false;
        };
        PATH.with(|p| p.replace(Some(path)));
        true
    })
}

#[no_mangle]
pub extern "C" fn path_query(nearest: bool, x: f64, y: f64, z: f64) -> usize {
    PATH.with_borrow(|p| {
        let Some(path) = p else { return 0 };
        let result = if nearest {
            path.closest_point(Vec3::new(x, y, z))
        } else {
            path.sample(x)
        };
        let Some(s) = result else { return 0 };
        write_path_sample(s, None)
    })
}

fn write_path_sample(s: crate::curve::CurveSample, endpoint: Option<i8>) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([s.segment as f64, s.t, s.curvature().unwrap_or(f64::NAN)]);
        for v in [s.position, s.derivative, s.second_derivative] {
            out.extend([v.x, v.y, v.z]);
        }
        if let Some(flag) = endpoint {
            out.push(f64::from(flag));
            if let Some(axes) = s.tracker_axes() {
                for v in axes {
                    out.extend([v.x, v.y, v.z]);
                }
            }
        }
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn path_archive_load(closed: bool) -> usize {
    let loaded =
        INPUT.with_borrow(|bytes| BezierCurve::from_json(std::str::from_utf8(bytes).ok()?, closed));
    let Some((name, path)) = loaded else { return 0 };
    let n = name.len();
    PATH.with(|p| p.replace(Some(path)));
    INPUT.with(|p| p.replace(name.into_bytes()));
    n
}

#[no_mangle]
pub extern "C" fn path_text(archive: bool) -> usize {
    let text = PATH.with_borrow(|path| {
        let path = path.as_ref()?;
        if archive {
            INPUT.with_borrow(|bytes| path.to_json(std::str::from_utf8(bytes).ok()?))
        } else {
            Some(path.to_text())
        }
    });
    let Some(text) = text else { return 0 };
    let n = text.len();
    INPUT.with(|p| p.replace(text.into_bytes()));
    n
}

#[no_mangle]
pub extern "C" fn path_point_count() -> usize {
    PATH.with_borrow(|path| path.as_ref().map_or(0, |p| p.knots().len()))
}

#[no_mangle]
pub extern "C" fn path_knots() -> usize {
    PATH.with_borrow(|p| {
        let Some(path) = p else { return 0 };
        DATA.with_borrow_mut(|out| {
            out.clear();
            for v in path.knots().iter().flatten() {
                out.extend([v.x, v.y, v.z]);
            }
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn path_set_points() -> bool {
    PATH.with_borrow_mut(|p| {
        let Some(path) = p else { return false };
        DATA.with_borrow(|values| {
            let (rows, tail) = values.as_chunks::<9>();
            tail.is_empty()
                && path
                    .set_points(rows.iter().map(|row| contact_vectors(row)).collect())
                    .is_some()
        })
    })
}

#[no_mangle]
pub extern "C" fn path_seed_segment(x: f64, y: f64, z: f64) -> i32 {
    PATH.with_borrow(|p| p.as_ref()?.seed_segment(Vec3::new(x, y, z)))
        .map_or(-1, |s| s as i32)
}

/// 0 evaluates at local parameter x. 1 projects onto one segment. 2
/// tracks across one adjacent segment and appends the flag and TNB axes.
#[no_mangle]
pub extern "C" fn path_segment(mode: u32, i: usize, x: f64, y: f64, z: f64) -> usize {
    PATH.with_borrow(|p| {
        let path = p.as_ref()?;
        let loc = Vec3::new(x, y, z);
        Some(match mode {
            0 => write_path_sample(path.sample_segment(i, x)?, None),
            1 => write_path_sample(path.project_segment(i, loc)?, None),
            2 => {
                let (s, flag) = path.track_segment(i, loc)?;
                write_path_sample(s, Some(flag))
            }
            _ => return None,
        })
    })
    .unwrap_or(0)
}

/// Read diagnostics returned through the shared input byte buffer.
#[no_mangle]
pub extern "C" fn diagnostic_buffer() -> *const u8 {
    INPUT.with_borrow(|bytes| bytes.as_ptr())
}

/// Decode a raw XYZ WXYZ record without normalizing it. Individual models
/// decide whether to require a unit quaternion or to normalize on input.
pub(super) fn pose([x, y, z, w, i, j, k]: [f64; 7]) -> Frame {
    Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(w, i, j, k),
    }
}

pub(super) fn fields(frame: Frame) -> [f64; 7] {
    let p = frame.position;
    let q = frame.rotation;
    [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
}

/// The buffer holds both triangles followed by both displacements.
#[no_mangle]
pub extern "C" fn triangle_sweep(ra: f64, rb: f64) -> f64 {
    DATA.with_borrow(|data| {
        let (values, tail) = data.as_chunks::<3>();
        let Ok(points) = <&[[f64; 3]; 8]>::try_from(values) else {
            return f64::NAN;
        };
        if !tail.is_empty() {
            return f64::NAN;
        }
        let [a, b, c, d, e, f, u, v] = points.map(|[x, y, z]| Vec3::new(x, y, z));
        match crate::geometry::triangle_sweep([a, b, c], [d, e, f], [u, v], [ra, rb]) {
            Ok(t) => t.unwrap_or(-1.),
            Err(_) => f64::NAN,
        }
    })
}

fn sweep_shapes(
    input: &mut &[f64],
    [nva, nta, nvb, ntb]: [usize; 4],
) -> Option<[CollisionMesh; 2]> {
    let a = CollisionMesh::new(read_surface(input, nva, nta, CollisionMesh::MAX_ELEMENTS)?)?;
    let b = CollisionMesh::new(read_surface(input, nvb, ntb, CollisionMesh::MAX_ELEMENTS)?)?;
    Some([a, b])
}

#[no_mangle]
pub extern "C" fn mesh_sweep(
    nva: usize,
    nta: usize,
    nvb: usize,
    ntb: usize,
    ra: f64,
    rb: f64,
) -> i32 {
    DATA.with_borrow_mut(|data| {
        let read = || {
            let mut input = data.as_slice();
            let [a, b] = sweep_shapes(&mut input, [nva, nta, nvb, ntb])?;
            let (&[ax, ay, az, bx, by, bz], poses) = input.split_first_chunk::<6>()?;
            let (fa, fb) = contact_poses(poses)?;
            a.sweep_translation(
                &b,
                [fa, fb],
                [Vec3::new(ax, ay, az), Vec3::new(bx, by, bz)],
                [ra, rb],
            )
            .ok()
        };
        match read() {
            Some(Some(hit)) => {
                data.clear();
                data.extend([hit.fraction, hit.faces[0] as f64, hit.faces[1] as f64]);
                3
            }
            Some(None) => 0,
            None => -1,
        }
    })
}

#[no_mangle]
pub extern "C" fn rotating_triangle_sweep(ra: f64, rb: f64, tolerance: f64) -> i32 {
    use crate::geometry::{rotating_triangle_sweep, RotationSweepError};
    DATA.with_borrow_mut(|data| {
        let Some((vectors, poses)) = data.split_first_chunk::<30>() else {
            return -1;
        };
        let Some((a, b)) = contact_poses(poses) else {
            return -1;
        };
        let v = |i: usize| Vec3::new(vectors[i], vectors[i + 1], vectors[i + 2]);
        match rotating_triangle_sweep(
            [contact_vectors(vectors), contact_vectors(&vectors[9..])],
            [a, b],
            [v(18), v(21)],
            [v(24), v(27)],
            [ra, rb],
            tolerance,
        ) {
            Ok(Some(interval)) => {
                data.clear();
                data.extend([interval.lower, interval.upper]);
                2
            }
            Ok(None) => 0,
            Err(RotationSweepError::InvalidInput) => -1,
            Err(RotationSweepError::NonConvergence) => -2,
        }
    })
}

#[no_mangle]
pub extern "C" fn rotating_mesh_sweep(
    nva: usize,
    nta: usize,
    nvb: usize,
    ntb: usize,
    ra: f64,
    rb: f64,
    tolerance: f64,
) -> i32 {
    use crate::geometry::RotationSweepError;
    DATA.with_borrow_mut(|data| {
        let mut input = data.as_slice();
        let Some([a, b]) = sweep_shapes(&mut input, [nva, nta, nvb, ntb]) else {
            return -1;
        };
        let Some((vectors, poses)) = input.split_first_chunk::<12>() else {
            return -1;
        };
        let Some((fa, fb)) = contact_poses(poses) else {
            return -1;
        };
        let v = |i: usize| Vec3::new(vectors[i], vectors[i + 1], vectors[i + 2]);
        match a.sweep_rotation(
            &b,
            [fa, fb],
            [v(0), v(3)],
            [v(6), v(9)],
            [ra, rb],
            tolerance,
        ) {
            Ok(Some(hit)) => {
                data.clear();
                data.extend([
                    hit.lower,
                    hit.upper,
                    hit.faces[0] as f64,
                    hit.faces[1] as f64,
                ]);
                4
            }
            Ok(None) => 0,
            Err(RotationSweepError::InvalidInput) => -1,
            Err(RotationSweepError::NonConvergence) => -2,
        }
    })
}

#[no_mangle]
pub extern "C" fn mesh_impact(first: usize, second: usize, dt: f64, tolerance: f64) -> i32 {
    use crate::geometry::RotationSweepError;
    let hit =
        match super::WORLD.with_borrow(|world| world.mesh_impact(first, second, dt, tolerance)) {
            Ok(Some(hit)) => hit,
            Ok(None) => return 0,
            Err(RotationSweepError::InvalidInput) => return -1,
            Err(RotationSweepError::NonConvergence) => return -2,
        };
    DATA.with_borrow_mut(|out| {
        out.clear();
        append_impact(out, hit);
        out.len() as i32
    })
}

fn append_impact(out: &mut Vec<f64>, hit: crate::physics::MeshImpactPrediction) {
    out.extend([
        hit.lower,
        hit.upper,
        hit.faces[0] as f64,
        hit.faces[1] as f64,
    ]);
    for frame in hit.frames {
        let p = frame.position;
        let q = frame.rotation;
        out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
    }
    if let Some(w) = hit.witness {
        for v in [w.point_a, w.point_b, w.normal, w.relative_velocity] {
            out.extend([v.x, v.y, v.z]);
        }
        out.push(w.depth);
    }
}

#[no_mangle]
pub extern "C" fn mesh_pair_step(dt: f64, cap: f64, budget: usize) -> i32 {
    DATA.with_borrow_mut(|out| {
        out.clear();
        if out.try_reserve(36).is_err() {
            return -3;
        }
        let report = match super::WORLD.with_borrow_mut(|w| w.step_mesh_pair(dt, cap, budget)) {
            Ok(report) => report,
            Err(error) => return step_error(error),
        };
        let j = report.impulse;
        out.extend([
            report.steps as f64,
            report.loaded_steps as f64,
            j.x,
            j.y,
            j.z,
        ]);
        if let Some(hit) = report.first {
            append_impact(out, hit);
        }
        out.len() as i32
    })
}

fn step_error(error: crate::physics::MeshStepError) -> i32 {
    use crate::{geometry::RotationSweepError, physics::MeshStepError::*};
    match error {
        InvalidInput | Prediction(RotationSweepError::InvalidInput) => -1,
        Prediction(RotationSweepError::NonConvergence) => -2,
        BudgetExceeded => -3,
        UnsupportedScene => -4,
        TravelLimit => -5,
        Dynamics(_) => -6,
    }
}

#[no_mangle]
pub extern "C" fn mesh_group_step(dt: f64, cap: f64, budget: usize) -> i32 {
    group_step(dt, cap, budget, GroupMode::Free)
}

#[no_mangle]
pub extern "C" fn loaded_mesh_group_step(dt: f64, cap: f64, budget: usize) -> i32 {
    group_step(dt, cap, budget, GroupMode::Loaded)
}

// Header: steps, pair record count, body count. Six doubles per body
// (integrated contact force and torque), followed by the usual pair records.
#[no_mangle]
pub extern "C" fn loaded_mesh_group_balance_step(dt: f64, cap: f64, budget: usize) -> i32 {
    group_step(dt, cap, budget, GroupMode::Balance)
}

enum GroupMode {
    Free,
    Loaded,
    Balance,
}

fn group_step(dt: f64, cap: f64, budget: usize, mode: GroupMode) -> i32 {
    DATA.with_borrow_mut(|out| {
        super::WORLD.with_borrow_mut(|world| {
            use crate::physics::MeshGroupStep;
            let n = world.bodies().len();
            if !(2..=16).contains(&n) {
                return -4;
            }
            if !(1..=4096).contains(&budget) {
                return -1;
            }
            // Reserve before advancing the world. One six-value record per
            // nonzero pair impulse, plus either a prediction or six values
            // per body in the optional impulse balance.
            let slots = (budget * (n * (n - 1) / 2)).min(MeshGroupStep::MAX_IMPULSES);
            out.clear();
            if out.try_reserve(35 + 6 * (slots + n)).is_err() {
                return -3;
            }
            let mut totals = None;
            let result = match mode {
                GroupMode::Free => world.step_mesh_group(dt, cap, budget),
                GroupMode::Loaded => {
                    world
                        .step_loaded_mesh_group(dt, cap, budget)
                        .map(|s| MeshGroupStep {
                            first: None,
                            steps: s.steps,
                            impulses: s.impulses,
                        })
                }
                GroupMode::Balance => world
                    .step_loaded_mesh_group_with_balance(dt, cap, budget)
                    .map(|s| {
                        totals = Some(s.body_impulses);
                        MeshGroupStep {
                            first: None,
                            steps: s.steps,
                            impulses: s.impulses,
                        }
                    }),
            };
            let report = match result {
                Ok(report) => report,
                Err(error) => return step_error(error),
            };
            out.extend([report.steps as f64, report.impulses.len() as f64]);
            if let Some(totals) = totals {
                out.push(n as f64);
                for total in totals {
                    for v in [total.linear, total.angular] {
                        out.extend([v.x, v.y, v.z]);
                    }
                }
            }
            if let Some(first) = report.first {
                out.extend(first.bodies.map(|id| id as f64));
                append_impact(out, first.prediction);
            }
            for entry in report.impulses {
                out.extend(entry.bodies.map(|id| id as f64));
                let j = entry.impulse;
                out.extend([entry.time, j.x, j.y, j.z]);
            }
            out.len() as i32
        })
    })
}

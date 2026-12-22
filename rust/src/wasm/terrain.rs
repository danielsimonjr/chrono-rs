//! Terrain classes of `src/chrono_vehicle/terrain` that stand alone, one
//! instance per module instance. Results go to the shared output buffer.
use super::geometry::{DATA, INPUT};
use crate::geometry::CollisionMesh;
use crate::math::{Frame, Quat, Vec3};
use crate::surface::ConnectedAsset;
use crate::terrain::{RandomSurface, RandomSurfacePreset, Terrain};
use std::cell::RefCell;

thread_local! {
    static RANDOM_SURFACE: RefCell<Option<RandomSurface>> = const { RefCell::new(None) };
    static RIGID: RefCell<Option<Terrain>> = const { RefCell::new(None) };
}

fn output(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

fn with_surface<T>(f: impl FnOnce(&mut RandomSurface) -> Option<T>) -> Option<T> {
    RANDOM_SURFACE.with_borrow_mut(|surface| surface.as_mut().and_then(f))
}

/// `RandomSurfaceTerrain(system, length, width, height, friction)`; friction
/// is rounded to `float` as in the constructor.
#[no_mangle]
pub extern "C" fn random_surface_new(length: f64, width: f64, height: f64, friction: f64) -> bool {
    let surface = RandomSurface::new(length, width, height, friction as f32);
    let ok = surface.is_some();
    if ok {
        RANDOM_SURFACE.set(surface);
    }
    ok
}

#[no_mangle]
pub extern "C" fn random_surface_compiled_quirks(on: bool) -> bool {
    with_surface(|s| {
        s.set_compiled_quirks(on);
        Some(())
    })
    .is_some()
}

/// Generate from a `SurfaceType` index, 0 (FLAT) to 18.
#[no_mangle]
pub extern "C" fn random_surface_preset(preset: u32, track_width: f64) -> bool {
    with_surface(|s| s.initialize_preset(RandomSurfacePreset::from_index(preset)?, track_width))
        .is_some()
}

#[no_mangle]
pub extern "C" fn random_surface_initialize(
    unevenness: f64,
    waviness: f64,
    track_width: f64,
    correlation: bool,
) -> bool {
    with_surface(|s| s.initialize(unevenness, waviness, track_width, correlation)).is_some()
}

#[no_mangle]
pub extern "C" fn random_surface_initialize_iri(
    iri: f64,
    track_width: f64,
    correlation: bool,
) -> bool {
    with_surface(|s| s.initialize_iri(iri, track_width, correlation)).is_some()
}

/// Spectral lines, RMS, IRI (NaN while unset), FFT size, X nodes, friction.
#[no_mangle]
pub extern "C" fn random_surface_summary() -> usize {
    with_surface(|s| {
        Some(output([
            s.spectral_lines() as f64,
            s.rms(),
            s.iri().unwrap_or(f64::NAN),
            s.fft_size() as f64,
            s.nodes() as f64,
            f64::from(s.friction()),
        ]))
    })
    .unwrap_or(0)
}

/// Height and normal below `(x, y)`.
#[no_mangle]
pub extern "C" fn random_surface_query(x: f64, y: f64) -> usize {
    with_surface(|s| {
        let n = s.normal(x, y)?;
        Some(output([s.height(x, y)?, n.x, n.y, n.z]))
    })
    .unwrap_or(0)
}

/// Vertex count, face count, then vertex xyz and normal xyz per vertex,
/// then three vertex indices per face.
#[no_mangle]
pub extern "C" fn random_surface_mesh() -> usize {
    with_surface(|s| {
        let mesh = s.mesh()?;
        let header = [mesh.vertices.len() as f64, mesh.faces.len() as f64];
        let vertices = mesh
            .vertices
            .iter()
            .zip(&mesh.normals)
            .flat_map(|(v, n)| [v.x, v.y, v.z, n.x, n.y, n.z]);
        let faces = mesh.faces.iter().flat_map(|f| f.map(|i| i as f64));
        Some(output(header.into_iter().chain(vertices).chain(faces)))
    })
    .unwrap_or(0)
}

/// Left and right boundary knots, six values per knot pair.
#[no_mangle]
pub extern "C" fn random_surface_curves() -> usize {
    with_surface(|s| {
        Some(output(
            s.curves()?
                .into_iter()
                .flat_map(|(l, r)| [l.x, l.y, l.z, r.x, r.y, r.z]),
        ))
    })
    .unwrap_or(0)
}

/// `FlatTerrain(height, friction)`, or an empty `RigidTerrain` with the
/// float fallback friction 0.8: patches added later sit on this plane.
#[no_mangle]
pub extern "C" fn rigid_terrain_new(height: f64, friction: f64) -> bool {
    let terrain = Terrain::flat(height, friction);
    let ok = terrain.is_some();
    if ok {
        RIGID.set(terrain);
    }
    ok
}

fn with_rigid(f: impl FnOnce(&mut Terrain) -> Option<()>) -> bool {
    RIGID.with_borrow_mut(|t| t.as_mut().and_then(f)).is_some()
}

fn pose(x: f64, y: f64, z: f64, qw: f64, qx: f64, qy: f64, qz: f64) -> Frame {
    Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    }
}

/// `RigidTerrain(system, filename)`: the input buffer holds the JSON text,
/// then NUL-separated pairs of mesh file names and Wavefront texts. Height-map
/// patches are not accepted here. Replaces the current terrain.
#[no_mangle]
pub extern "C" fn rigid_terrain_json() -> bool {
    let terrain = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        let mut parts = text.split('\0');
        let json = parts.next()?;
        let files: Vec<&str> = parts.collect();
        if !files.len().is_multiple_of(2) {
            return None;
        }
        let mesh = |name: &str| {
            let obj = files.chunks(2).find(|pair| pair[0] == name)?[1];
            let limit = CollisionMesh::MAX_ELEMENTS;
            Some(
                ConnectedAsset::read_obj(obj, false, false, limit)
                    .ok()?
                    .mesh,
            )
        };
        Terrain::from_rigid_json(json, mesh, |_| None)
    });
    let ok = terrain.is_some();
    if ok {
        RIGID.set(terrain);
    }
    ok
}

/// Box patch with its top face centre at the pose.
#[no_mangle]
pub extern "C" fn rigid_terrain_box(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    length: f64,
    width: f64,
    friction: f64,
) -> bool {
    with_rigid(|t| t.add_patch(pose(x, y, z, qw, qx, qy, qz), length, width, friction))
}

/// Mesh patch from the Wavefront text in the input buffer.
#[no_mangle]
pub extern "C" fn rigid_terrain_mesh(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    sweep: f64,
    friction: f64,
) -> bool {
    let Some(asset) = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        ConnectedAsset::read_obj(text, false, false, CollisionMesh::MAX_ELEMENTS).ok()
    }) else {
        return false;
    };
    with_rigid(|t| t.add_mesh_patch(pose(x, y, z, qw, qx, qy, qz), asset.mesh, sweep, friction))
}

/// Height-map patch from little-endian 16-bit gray levels in the input
/// buffer, `columns` per image row, top row first. Inputs above the
/// collision-mesh element limit are rejected before they are copied.
#[no_mangle]
pub extern "C" fn rigid_terrain_height_map(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    columns: usize,
    length: f64,
    width: f64,
    h_min: f64,
    h_max: f64,
    sweep: f64,
    friction: f64,
) -> bool {
    let Some(levels) = INPUT.with_borrow(|bytes| {
        (bytes.len() / 2 <= CollisionMesh::MAX_ELEMENTS).then(|| {
            let (pairs, _) = bytes.as_chunks::<2>();
            pairs
                .iter()
                .map(|&b| u16::from_le_bytes(b))
                .collect::<Vec<u16>>()
        })
    }) else {
        return false;
    };
    let frame = pose(x, y, z, qw, qx, qy, qz);
    with_rigid(|t| {
        t.add_height_map_patch(
            frame, columns, &levels, length, width, h_min, h_max, sweep, friction,
        )
    })
}

/// FindPoint flag, then height, point xyz, normal xyz and friction.
#[no_mangle]
pub extern "C" fn rigid_terrain_query(x: f64, y: f64, z: f64) -> usize {
    RIGID
        .with_borrow(|t| {
            let t = t.as_ref()?;
            let loc = Vec3::new(x, y, z);
            let hit = t.find_point(loc)?.is_some();
            let q = t.query(loc)?;
            let (p, n) = (q.point, q.normal);
            Some(output([
                f64::from(u8::from(hit)),
                q.height,
                p.x,
                p.y,
                p.z,
                n.x,
                n.y,
                n.z,
                q.friction,
            ]))
        })
        .unwrap_or(0)
}

//! Terrain classes of `src/chrono_vehicle/terrain` that stand alone, one
//! instance per module instance. Results go to the shared output buffer.
use super::geometry::DATA;
use crate::terrain::{RandomSurface, RandomSurfacePreset};
use std::cell::RefCell;

thread_local! {
    static RANDOM_SURFACE: RefCell<Option<RandomSurface>> = const { RefCell::new(None) };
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

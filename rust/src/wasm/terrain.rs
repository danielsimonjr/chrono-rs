//! Terrain classes of `src/chrono_vehicle/terrain` that stand alone, one
//! instance per module instance. Results go to the shared output buffer.
use super::geometry::{DATA, INPUT};
use crate::geometry::AnyGeometry;
use crate::geometry::CollisionMesh;
use crate::math::{Frame, Quat, Vec3};
use crate::surface::ConnectedAsset;
use crate::terrain::{
    PointCloudOptions, RandomSurface, RandomSurfacePreset, RoadCollision, RoadGround, RoadShape,
    RoadVisual, Terrain,
};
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

/// The arguments of `EnableCollisionMesh`, None when `on` is false.
pub(super) fn road_collision(on: bool, start: f64, radius: f64) -> Option<RoadCollision> {
    on.then(|| RoadCollision {
        start_length: start,
        sweep_radius: radius,
        ..RoadCollision::default()
    })
}

/// A road ground as numbers: the counts of vertices, faces, collision boxes
/// and visual shapes, whether it collides and the sweep radius; the mesh as in
/// [random_surface_mesh]; six values for each box; then for each shape its
/// kind (0 mesh, 1 line, 2 box), color, number of render points, the lengths
/// of its name and of its data, the name in UTF-8 bytes and the data: the
/// knots of a line or the center and lengths of a box.
pub(super) fn road_ground_output(ground: &RoadGround) -> Option<usize> {
    // The collision model must be one that a world accepts.
    ground.bodies()?;
    let xyz = |v: Vec3| [v.x, v.y, v.z];
    let mut out = vec![
        ground.mesh.as_ref().map_or(0, |m| m.vertices.len()) as f64,
        ground.mesh.as_ref().map_or(0, |m| m.faces.len()) as f64,
        ground.boxes.len() as f64,
        ground.shapes.len() as f64,
        f64::from(u8::from(ground.collision.is_some())),
        ground.collision.map_or(0., |c| c.sweep_radius),
    ];
    if let Some(mesh) = &ground.mesh {
        for (v, n) in mesh.vertices.iter().zip(&mesh.normals) {
            out.extend(xyz(*v).into_iter().chain(xyz(*n)));
        }
        out.extend(mesh.faces.iter().flat_map(|f| f.map(|i| i as f64)));
    }
    for lane in &ground.boxes {
        out.extend(xyz(lane.center).into_iter().chain(xyz(lane.lengths)));
    }
    for shape in &ground.shapes {
        let (kind, properties, points, name, data) = match shape {
            RoadShape::Mesh(m) => (0., Some(&m.properties), 0, m.name(), Vec::new()),
            RoadShape::Line(l) => {
                let line = l.line_geometry()?;
                let AnyGeometry::Bezier(Some(curve)) = line.geometry().as_ref() else {
                    return None;
                };
                let knots = curve.path().points().flat_map(xyz).collect();
                let points = l.num_render_points();
                (1., Some(&l.properties), points, l.name(), knots)
            }
            RoadShape::Box(b) => {
                let data = xyz(b.center).into_iter().chain(xyz(b.lengths)).collect();
                (2., None, 0, "", data)
            }
        };
        let color = properties
            .and_then(|p| p.material(0))
            .map_or(Vec3::new(1., 1., 1.), |m| m.diffuse);
        out.push(kind);
        out.extend(xyz(color));
        out.extend([f64::from(points), name.len() as f64, data.len() as f64]);
        out.extend(name.bytes().map(f64::from));
        out.extend(data);
    }
    Some(output(out))
}

/// The ground body of `RandomSurfaceTerrain::Initialize`: visualization 0
/// none, 1 lines, 2 mesh; with `collision` that of `EnableCollisionMesh`.
#[no_mangle]
pub extern "C" fn random_surface_ground(
    visual: u32,
    collision: bool,
    start_length: f64,
    sweep_radius: f64,
) -> usize {
    with_surface(|s| {
        let collision = road_collision(collision, start_length, sweep_radius);
        road_ground_output(&s.ground(RoadVisual::from_index(visual)?, collision)?)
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
            ConnectedAsset::read_obj(obj, true, true, limit).ok()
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
    rigid_terrain_mesh_named(x, y, z, qw, qx, qy, qz, sweep, friction) >= 0
}

/// Mesh patch from `name\0Wavefront text` in the input buffer, with the
/// normals of the file; `name` is the mesh name of the exports. Returns the
/// patch index, -1 when rejected.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn rigid_terrain_mesh_named(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    sweep: f64,
    friction: f64,
) -> i32 {
    let Some((name, asset)) = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        let (name, obj) = text.split_once('\0').unwrap_or(("", text));
        let asset = ConnectedAsset::read_obj(obj, true, true, CollisionMesh::MAX_ELEMENTS).ok()?;
        Some((name.to_owned(), asset))
    }) else {
        return -1;
    };
    let frame = pose(x, y, z, qw, qx, qy, qz);
    rigid_index(|t| t.add_mesh_asset(frame, asset, &name, sweep, friction))
}

fn rigid_index(f: impl FnOnce(&mut Terrain) -> Option<usize>) -> i32 {
    RIGID
        .with_borrow_mut(|t| t.as_mut().and_then(f))
        .and_then(|i| i32::try_from(i).ok())
        .unwrap_or(-1)
}

fn with_rigid_ref<T>(f: impl FnOnce(&Terrain) -> Option<T>) -> Option<T> {
    RIGID.with_borrow(|t| t.as_ref().and_then(f))
}

/// `AddPatch(material, position, length, width, thickness, tiled,
/// max_tile_size)`: `tile` is the maximum tile size of a tiled patch, 0 for
/// one box. Returns the patch index, -1 when rejected.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn rigid_terrain_box_patch(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    length: f64,
    width: f64,
    thickness: f64,
    tile: f64,
    friction: f64,
) -> i32 {
    let frame = pose(x, y, z, qw, qx, qy, qz);
    let tile = (tile != 0.).then_some(tile);
    rigid_index(|t| t.add_box_patch(frame, length, width, thickness, tile, friction))
}

/// The point-cloud patch from little-endian f64 `x, y, height` triples in
/// the input buffer, at most `point_cloud::MAX_POINTS` points. Returns the
/// patch index, -1 when rejected.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn rigid_terrain_point_cloud(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    length: f64,
    width: f64,
    unrefined_resolution: u32,
    heightmap_resolution: u32,
    max_refinements: i32,
    refine_angle_limit: f64,
    smoothing_factor: f64,
    max_edge_length: f64,
    sweep_sphere_radius: f64,
    compiled_quirks: bool,
    friction: f64,
) -> i32 {
    let Some(cloud) = INPUT.with_borrow(|bytes| {
        if bytes.is_empty()
            || !bytes.len().is_multiple_of(24)
            || bytes.len() / 24 > crate::terrain::POINT_CLOUD_MAX_POINTS
        {
            return None;
        }
        let (words, _) = bytes.as_chunks::<8>();
        let v: Vec<f64> = words.iter().map(|&b| f64::from_le_bytes(b)).collect();
        let (triples, _) = v.as_chunks::<3>();
        Some(
            triples
                .iter()
                .map(|&[x, y, z]| Vec3::new(x, y, z))
                .collect::<Vec<Vec3>>(),
        )
    }) else {
        return -1;
    };
    let options = PointCloudOptions {
        max_refinements,
        refine_angle_limit,
        smoothing_factor,
        max_edge_length,
        sweep_sphere_radius,
        compiled_quirks,
    };
    let frame = pose(x, y, z, qw, qx, qy, qz);
    rigid_index(|t| {
        t.add_point_cloud_patch(
            frame,
            &cloud,
            length,
            width,
            unrefined_resolution as usize,
            heightmap_resolution as usize,
            &options,
            friction,
        )
    })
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

/// Patch count, then for patch `i`: PatchType (-1 for the surfaces of the
/// port), name number, friction, visualize, diffuse rgb, texture flag,
/// texture scale x y, radius (NaN for none), thickness, connected flag,
/// ground body (-1 before Initialize), tile count.
#[no_mangle]
pub extern "C" fn rigid_terrain_patch(i: usize) -> usize {
    with_rigid_ref(|t| {
        let p = t.patch(i)?;
        let c = p.color();
        let scale = p.texture().map_or([1., 1.], |x| x.scale.map(f64::from));
        let number: f64 = p.name()[6..].parse().ok()?;
        Some(output([
            t.patches().len() as f64,
            p.kind().map_or(-1., |k| k as u8 as f64),
            number,
            p.friction(),
            f64::from(u8::from(p.visualize())),
            f64::from(c.r),
            f64::from(c.g),
            f64::from(c.b),
            f64::from(u8::from(p.texture().is_some())),
            scale[0],
            scale[1],
            p.radius().unwrap_or(f64::NAN),
            p.thickness(),
            f64::from(u8::from(t.connected_mesh(i)?)),
            p.ground_body().map_or(-1., |b| b as f64),
            p.tiles().len() as f64,
        ]))
    })
    .unwrap_or(0)
}

/// Collision boxes of box patch `i`: center xyz and lengths xyz each.
#[no_mangle]
pub extern "C" fn rigid_terrain_tiles(i: usize) -> usize {
    with_rigid_ref(|t| {
        let tiles = t.patch(i)?.tiles();
        (!tiles.is_empty()).then(|| {
            output(tiles.iter().flat_map(|k| {
                [
                    k.center.x, k.center.y, k.center.z, k.size.x, k.size.y, k.size.z,
                ]
            }))
        })
    })
    .unwrap_or(0)
}

/// `Patch::SetColor`.
#[no_mangle]
pub extern "C" fn rigid_terrain_set_color(i: usize, r: f32, g: f32, b: f32) -> bool {
    with_rigid(|t| {
        t.patch_mut(i)?.set_color(crate::color::Color::new(r, g, b));
        Some(())
    })
}

/// `Patch::SetTexture` with the file name in the input buffer.
#[no_mangle]
pub extern "C" fn rigid_terrain_set_texture(i: usize, scale_x: f32, scale_y: f32) -> bool {
    let Some(name) = INPUT.with_borrow(|b| std::str::from_utf8(b).ok().map(str::to_owned)) else {
        return false;
    };
    with_rigid(|t| {
        t.patch_mut(i)?
            .set_texture(&name, scale_x, scale_y)
            .then_some(())
    })
}

/// The `visualization` flag of patch `i`.
#[no_mangle]
pub extern "C" fn rigid_terrain_set_visualization(i: usize, on: bool) -> bool {
    with_rigid(|t| {
        t.patch_mut(i)?.set_visualization(on);
        Some(())
    })
}

/// Mesh name of a mesh or height-map patch from the input buffer.
#[no_mangle]
pub extern "C" fn rigid_terrain_set_mesh_name(i: usize) -> bool {
    let Some(name) = INPUT.with_borrow(|b| std::str::from_utf8(b).ok().map(str::to_owned)) else {
        return false;
    };
    with_rigid(|t| t.patch_mut(i)?.set_mesh_name(&name).then_some(()))
}

/// `connected_mesh` of a mesh or height-map patch.
#[no_mangle]
pub extern "C" fn rigid_terrain_set_connected(i: usize, connected: bool) -> bool {
    with_rigid(|t| t.set_connected_mesh(i, connected).then_some(()))
}

/// `ChCollisionModel::SetDefaultSuggestedEnvelope` for all mesh and height-map patches, in m.
#[no_mangle]
pub extern "C" fn rigid_terrain_set_envelope(envelope: f64) -> bool {
    with_rigid(|t| t.set_mesh_envelope(envelope).then_some(()))
}

/// `RemovePatch`: a bound ground body leaves collision detection.
#[no_mangle]
pub extern "C" fn rigid_terrain_remove(i: usize) -> bool {
    with_rigid(|t| super::WORLD.with_borrow_mut(|w| t.remove_patch(i, Some(w)).map(|_| ())))
}

/// `SetCollisionFamily`, 0 to 15.
#[no_mangle]
pub extern "C" fn rigid_terrain_collision_family(family: u32) -> bool {
    with_rigid(|t| {
        t.set_collision_family(u8::try_from(family).ok()?)
            .then_some(())
    })
}

/// `UseLocationDependentFriction`.
#[no_mangle]
pub extern "C" fn rigid_terrain_use_friction(on: bool) -> bool {
    with_rigid(|t| {
        t.use_location_dependent_friction(on);
        Some(())
    })
}

/// `Initialize` with the ground bodies in the module's world; returns 1
/// when initialized, 0 when not (no patches), -1 without a terrain.
#[no_mangle]
pub extern "C" fn rigid_terrain_initialize() -> i32 {
    RIGID.with_borrow_mut(|t| {
        t.as_mut().map_or(-1, |t| {
            super::WORLD.with_borrow_mut(|w| i32::from(t.initialize(w)))
        })
    })
}

/// `BindPatch(i)`: false before Initialize.
#[no_mangle]
pub extern "C" fn rigid_terrain_bind(i: usize) -> bool {
    with_rigid(|t| super::WORLD.with_borrow_mut(|w| t.bind_patch(i, w).then_some(())))
}

/// Ground body `id` of the world: position xyz, rotation wxyz, fixed,
/// family, family mask.
#[no_mangle]
pub extern "C" fn rigid_terrain_body(id: usize) -> usize {
    super::WORLD
        .with_borrow(|w| {
            let b = w.body(id)?;
            let (p, q) = (b.position, b.orientation);
            Some(output([
                p.x,
                p.y,
                p.z,
                q.w,
                q.x,
                q.y,
                q.z,
                f64::from(u8::from(b.fixed)),
                f64::from(b.family),
                f64::from(b.mask),
            ]))
        })
        .unwrap_or(0)
}

/// `ExportMeshWavefront` (kind 0) or `ExportMeshPovray` flat (1) or
/// smoothed (2): `name\0text\0` per file in the input buffer, read with
/// `mesh_text`; returns the byte count, 0 on failure.
#[no_mangle]
pub extern "C" fn rigid_terrain_export(kind: u32) -> usize {
    let Some(files) = with_rigid_ref(|t| match kind {
        0 => t.export_mesh_wavefront(),
        1 => t.export_mesh_povray(false),
        2 => t.export_mesh_povray(true),
        _ => None,
    }) else {
        return 0;
    };
    let mut text = String::new();
    for (name, body) in files {
        for part in [name, body] {
            text.push_str(&part);
            text.push('\0');
        }
    }
    let size = text.len();
    if size == 0 || size > super::geometry::MAX_INPUT_BYTES {
        return 0;
    }
    INPUT.with_borrow_mut(|b| {
        b.clear();
        b.extend_from_slice(text.as_bytes());
    });
    size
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

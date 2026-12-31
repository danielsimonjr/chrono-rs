//! SCM grid configuration and diagnostics for the current rigid-body world.
use super::{
    geometry::{index, read_geometry, read_surface, DATA, INPUT},
    WORLD,
};
use crate::{
    color::{Color, Colormap},
    geometry::CollisionMesh,
    math::{Frame, Quat, Vec3},
    scm::{
        ActiveDomain, Backend, Bulldozing, GpuSettings, Grid, HeightMap, Material, Mesh,
        PhasedStep, PlotType, SoilMap, StepTimers, Surface, VisualSettings, MAX_NODE_LEVELS,
    },
    soil::Soil,
    synchrono::messages::NodeLevel,
};

fn take<const N: usize>(data: &mut &[f64]) -> Option<[f64; N]> {
    let (values, rest) = data.split_first_chunk()?;
    *data = rest;
    Some(*values)
}

fn read_soil(data: &mut &[f64]) -> Option<Soil> {
    let [k_phi, k_c, n, cohesion, friction_deg, janosi, elastic, damping] = take(data)?;
    Some(Soil {
        k_phi,
        k_c,
        n,
        cohesion,
        friction_deg,
        janosi,
        elastic,
        damping,
    })
}

// Number of soils, eight coefficients per soil, then one palette index
// per node. The grid checks the exact number of nodes after projection.
fn read_soil_map(mut data: &[f64]) -> Option<SoilMap> {
    let [count] = take(&mut data)?;
    let count = index(count)?;
    if !(1..=262_144).contains(&count) {
        return None;
    }
    let nodes = data.len().checked_sub(count * 8)?;
    if !(1..=262_144).contains(&nodes) {
        return None;
    }
    let mut soils = Vec::new();
    soils.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        soils.push(read_soil(&mut data)?);
    }
    let mut indices = Vec::new();
    indices.try_reserve_exact(nodes).ok()?;
    for &id in data {
        indices.push(index(id)?);
    }
    SoilMap::new(soils, indices)
}

enum Elevation<'a> {
    Flat(usize, usize),
    Heights(usize, usize),
    Map(usize, usize, HeightMap<'a>),
    TerrainMesh(usize, usize, f64),
}

// Header: origin (or mesh center), spacing and the eight soil_step parameters.
// Optional terrain geometry precedes all bodies. Each body supplies its ID,
// mesh sizes, margin and flags, then the optional four material
// parameters, local vertices, triangle indices and optional face radii.
// An optional -1 marker and reference frame (XYZ, WXYZ) follow the bodies.
// Optional bulldozing uses -2 followed by angle, flow, iterations, propagations.
// Optional active domains use -3, a count of 1 to 1024, then for each the
// body ID, box center and box dimensions. A final -4 enables the compiled
// quirks.
// The soil map, if present, starts with a positive count. Heights come last.
// Image pixels use INPUT bytes.
fn grid(mut data: &[f64], count: usize, elevation: Elevation<'_>) -> Option<Grid> {
    let [x, y, z, spacing] = take(&mut data)?;
    let soil = read_soil(&mut data)?;
    if data.len() / 5 < count || !data.iter().all(|v| v.is_finite()) {
        return None;
    }
    let origin = Vec3::new(x, y, z);
    let mut grid = match elevation {
        Elevation::Flat(columns, rows) => Grid::new(origin, columns, rows, spacing, soil)?,
        Elevation::Heights(columns, rows) => {
            let start = data.len().checked_sub(columns.checked_mul(rows)?)?;
            let (bodies, heights) = data.split_at(start);
            data = bodies;
            Grid::from_heights(origin, columns, rows, spacing, soil, heights)?
        }
        Elevation::Map(columns, rows, map) => {
            Grid::from_height_map(origin, columns, rows, spacing, soil, map)?
        }
        Elevation::TerrainMesh(nv, nt, base_height) => {
            let surface = read_surface(&mut data, nv, nt, 262_144)?;
            Grid::from_mesh(origin, spacing, soil, &surface, base_height)?
        }
    };
    for _ in 0..count {
        // Bit 0 retains the original material flag. Bit 1 means one
        // swept radius per triangle follows the connectivity.
        let [id, nv, nt, margin, flags] = take(&mut data)?;
        let per_face = matches!(flags, 2. | 3.);
        let material = match flags {
            0. | 2. => None,
            1. | 3. => {
                let [cohesion, friction_deg, janosi, area_ratio] = take(&mut data)?;
                Some(Material {
                    cohesion,
                    friction_deg,
                    janosi,
                    area_ratio,
                })
            }
            _ => return None,
        };
        let shape = match (index(nv)?, index(nt)?) {
            (0, 0) if margin == 0. && !per_face => None,
            (nv, nt) => {
                let shape = read_geometry(&mut data, nv, nt, 262_144)?;
                let mesh = Mesh::new(shape.vertices, shape.triangles, margin)?;
                Some(if per_face {
                    let (radii, rest) = data.split_at_checked(nt)?;
                    data = rest;
                    mesh.with_face_radii(radii.to_vec())?
                } else {
                    mesh
                })
            }
        };
        grid.add_body(index(id)?, shape, material)?;
    }
    if data.first() == Some(&-1.) {
        let [_, x, y, z, w, i, j, k] = take(&mut data)?;
        // Preserve the supplied quaternion for native validation and replay.
        grid = grid.with_reference_frame(Frame {
            position: Vec3::new(x, y, z),
            rotation: Quat::new(w, i, j, k),
        })?;
    }
    if data.first() == Some(&-2.) {
        let [_, erosion_angle_deg, flow_factor, iterations, propagations] = take(&mut data)?;
        grid = grid.with_bulldozing(Bulldozing {
            erosion_angle_deg,
            flow_factor,
            iterations: index(iterations)?,
            propagations: index(propagations)?,
        })?;
    }
    if data.first() == Some(&-3.) {
        let [_, count] = take(&mut data)?;
        let count = index(count)?;
        if !(1..=1024).contains(&count) || data.len() / 7 < count {
            return None;
        }
        for _ in 0..count {
            let [body, cx, cy, cz, dx, dy, dz] = take(&mut data)?;
            let domain = ActiveDomain {
                body: index(body)?,
                center: Vec3::new(cx, cy, cz),
                dimensions: Vec3::new(dx, dy, dz),
            };
            if !grid.add_active_domain(domain) {
                return None;
            }
        }
    }
    if data.first() == Some(&-4.) {
        data = &data[1..];
        grid.set_compiled_quirks(true);
    }
    if !data.is_empty() && !grid.set_soil_map(Some(read_soil_map(data)?)) {
        return None;
    }
    Some(grid)
}

/// A flat grid, or one from heights, without bodies.
pub(super) fn bare_grid(data: &[f64], columns: usize, rows: usize, heights: bool) -> Option<Grid> {
    let elevation = if heights {
        Elevation::Heights(columns, rows)
    } else {
        Elevation::Flat(columns, rows)
    };
    grid(data, 0, elevation)
}

fn set_grid(count: usize, elevation: Elevation<'_>) -> bool {
    WORLD.with_borrow_mut(|world| {
        if count == 0 || count > world.bodies().len() {
            return false;
        }
        let Some(grid) = DATA.with_borrow(|data| grid(data, count, elevation)) else {
            return false;
        };
        world.set_scm(Some(grid))
    })
}

#[no_mangle]
pub extern "C" fn scm_set(columns: usize, rows: usize, count: usize) -> bool {
    set_grid(count, Elevation::Flat(columns, rows))
}

#[no_mangle]
pub extern "C" fn scm_set_heights(columns: usize, rows: usize, count: usize) -> bool {
    set_grid(count, Elevation::Heights(columns, rows))
}

#[no_mangle]
pub extern "C" fn scm_set_height_map(
    columns: usize,
    rows: usize,
    count: usize,
    width: usize,
    height: usize,
    min: f64,
    max: f64,
) -> bool {
    INPUT.with_borrow(|pixels| {
        let map = HeightMap {
            width,
            height,
            pixels,
            min,
            max,
        };
        set_grid(count, Elevation::Map(columns, rows, map))
    })
}

#[no_mangle]
pub extern "C" fn scm_set_terrain_mesh(
    count: usize,
    nv: usize,
    nt: usize,
    base_height: f64,
) -> bool {
    set_grid(count, Elevation::TerrainMesh(nv, nt, base_height))
}

#[no_mangle]
pub extern "C" fn scm_clear() -> bool {
    WORLD.with_borrow_mut(|world| world.set_scm(None))
}

#[no_mangle]
pub extern "C" fn scm_set_soil_map(present: bool) -> bool {
    let map = if present {
        let Some(map) = DATA.with_borrow(|data| read_soil_map(data)) else {
            return false;
        };
        Some(map)
    } else {
        None
    };
    WORLD.with_borrow_mut(|world| world.set_scm_soil_map(map))
}

#[no_mangle]
pub extern "C" fn scm_soil(column: usize, row: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(soil) = world.scm().and_then(|grid| grid.soil_at(column, row)) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                soil.k_phi,
                soil.k_c,
                soil.n,
                soil.cohesion,
                soil.friction_deg,
                soil.janosi,
                soil.elastic,
                soil.damping,
            ]);
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn scm_grid() -> usize {
    WORLD.with_borrow(|world| {
        let Some(grid) = world.scm() else { return 0 };
        let origin = grid.origin();
        let [columns, rows] = grid.dimensions();
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                origin.x,
                origin.y,
                origin.z,
                columns as f64,
                rows as f64,
                grid.spacing(),
            ]);
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn scm_reference_frame() -> usize {
    WORLD.with_borrow(|world| {
        let Some(grid) = world.scm() else { return 0 };
        let Frame {
            position: p,
            rotation: q,
        } = grid.reference_frame();
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            out.len()
        })
    })
}

// Distinguish an absent grid (-1) from a grid with bulldozing off (0).
#[no_mangle]
pub extern "C" fn scm_bulldozing() -> i32 {
    WORLD.with_borrow(|world| {
        let Some(grid) = world.scm() else { return -1 };
        let Some(settings) = grid.bulldozing() else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                settings.erosion_angle_deg,
                settings.flow_factor,
                settings.iterations as f64,
                settings.propagations as f64,
                grid.erosion_node_count() as f64,
            ]);
            out.len() as i32
        })
    })
}

#[no_mangle]
pub extern "C" fn scm_soil_movement(column: usize, row: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(movement) = world.scm().and_then(|grid| grid.soil_movement(column, row)) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([movement.reference_level, movement.remainder]);
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn scm_world_surface(column: usize, row: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(s) = world.scm().and_then(|grid| grid.world_surface(column, row)) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            for v in [s.position, s.normal, s.initial_position, s.initial_normal] {
                out.extend([v.x, v.y, v.z]);
            }
            out.len()
        })
    })
}

fn surface(query: impl FnOnce(&Grid) -> Option<Surface>) -> usize {
    WORLD.with_borrow(|world| {
        let Some(s) = world.scm().and_then(query) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([s.column as f64, s.row as f64, s.initial_level, s.level]);
            for v in [s.initial_normal, s.normal] {
                out.extend([v.x, v.y, v.z]);
            }
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn scm_surface(column: usize, row: usize) -> usize {
    surface(|grid| grid.surface(column, row))
}

#[no_mangle]
pub extern "C" fn scm_sample(x: f64, y: f64) -> usize {
    surface(|grid| grid.sample(x, y))
}

/// SCMTerrain GetHeight, GetNormal, GetInitHeight, GetInitNormal and
/// GetPoint below a world location: 11 values, or 0 without a grid or for a
/// location that is not finite. The compiled quirks of the grid select the
/// compiled GetPoint.
#[no_mangle]
pub extern "C" fn scm_terrain_query(x: f64, y: f64, z: f64) -> usize {
    WORLD.with_borrow(|world| {
        let Some(q) = world
            .scm()
            .and_then(|grid| grid.terrain_query(Vec3::new(x, y, z)))
        else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.push(q.height);
            out.extend([q.normal.x, q.normal.y, q.normal.z, q.initial_height]);
            for v in [q.initial_normal, q.point] {
                out.extend([v.x, v.y, v.z]);
            }
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn scm_node(column: usize, row: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(cell) = world.scm().and_then(|grid| grid.node(column, row)) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                cell.level,
                cell.history.plastic_sinkage,
                cell.history.yield_pressure,
                cell.history.shear_displacement,
                cell.stress.pressure,
                cell.stress.shear,
                cell.stress.elastic_sinkage,
                cell.stress.plastic_flow,
                cell.body.map_or(-1., |id| id as f64),
            ]);
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn scm_load(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(load) = world.scm_load(id) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            for v in [load.force, load.torque] {
                out.extend([v.x, v.y, v.z]);
            }
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn scm_stats() -> usize {
    WORLD.with_borrow(|world| {
        let Some(grid) = world.scm() else { return 0 };
        let stats = grid.stats();
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                stats.hits as f64,
                stats.patches as f64,
                stats.active as f64,
                stats.ray_casts as f64,
                grid.deformed_node_count() as f64,
            ]);
            out.len()
        })
    })
}

// Change the installed grid between steps; a rejected change keeps it.
fn edit(change: impl FnOnce(&mut Grid) -> bool) -> bool {
    WORLD.with_borrow_mut(|world| {
        let Some(mut grid) = world.scm().cloned() else {
            return false;
        };
        change(&mut grid) && world.set_scm(Some(grid))
    })
}

/// SCMTerrain::SetTestHeight in metres.
#[no_mangle]
pub extern "C" fn scm_set_test_height(offset: f64) -> bool {
    edit(|grid| grid.set_test_height(offset))
}

/// SCMTerrain::SetBoundary; false for a rejected box or without a grid.
#[no_mangle]
pub extern "C" fn scm_set_boundary(x0: f64, y0: f64, z0: f64, x1: f64, y1: f64, z1: f64) -> bool {
    edit(|grid| grid.set_boundary(Vec3::new(x0, y0, z0), Vec3::new(x1, y1, z1)))
}

/// SCMTerrain::SetCosimulationMode.
#[no_mangle]
pub extern "C" fn scm_set_cosimulation(on: bool) -> bool {
    edit(|grid| {
        grid.set_cosimulation_mode(on);
        true
    })
}

/// Test height, co-simulation flag, then the boundary flag and box (8 values).
#[no_mangle]
pub extern "C" fn scm_settings() -> usize {
    WORLD.with_borrow(|world| {
        let Some(grid) = world.scm() else { return 0 };
        let [min, max] = grid.boundary().unwrap_or([Vec3::ZERO; 2]);
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                grid.test_height(),
                f64::from(u8::from(grid.cosimulation_mode())),
                f64::from(u8::from(grid.boundary().is_some())),
            ]);
            out.extend([min.x, min.y, min.z, max.x, max.y, max.z]);
            out.len()
        })
    })
}

/// SCMTerrain::SetRayCastBackend and SetContactForceBackend: 0 AUTO, 1 CPU,
/// 2 GPU. The module casts and loads every step on the CPU.
#[no_mangle]
pub extern "C" fn scm_set_backend(ray_cast: u32, contact_force: u32) -> bool {
    let [Some(ray), Some(force)] = [ray_cast, contact_force].map(Backend::from_index) else {
        return false;
    };
    edit(|grid| {
        grid.set_ray_cast_backend(ray);
        grid.set_contact_force_backend(force);
        true
    })
}

/// SCMTerrain::SetGpuSettings.
#[no_mangle]
pub extern "C" fn scm_set_gpu_settings(
    min_hits: usize,
    reserve_hits: usize,
    asynchronous: bool,
    profile: bool,
    raycast_fp64: bool,
) -> bool {
    edit(|grid| {
        grid.set_gpu_settings(GpuSettings {
            min_hits,
            reserve_hits,
            asynchronous,
            profile,
            raycast_fp64,
        });
        true
    })
}

// Fill the value buffer from the installed grid.
fn put<const N: usize>(values: impl FnOnce(&Grid) -> [f64; N]) -> usize {
    WORLD.with_borrow(|world| {
        let Some(grid) = world.scm() else { return 0 };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend(values(grid));
            N
        })
    })
}

/// The two back-ends, the five GPU settings,
/// SCMTerrain::GetNumContactForceGpuSteps and GetNumRaycastGpuSteps (9 values).
#[no_mangle]
pub extern "C" fn scm_backend() -> usize {
    put(|grid| {
        let g = grid.gpu_settings();
        let flag = |on: bool| f64::from(u8::from(on));
        [
            f64::from(grid.ray_cast_backend() as u32),
            f64::from(grid.contact_force_backend() as u32),
            g.min_hits as f64,
            g.reserve_hits as f64,
            flag(g.asynchronous),
            flag(g.profile),
            flag(g.raycast_fp64),
            grid.contact_force_gpu_steps() as f64,
            grid.ray_cast_gpu_steps() as f64,
        ]
    })
}

thread_local! {
    static PHASED: std::cell::RefCell<Option<PhasedStep>> = const { std::cell::RefCell::new(None) };
}

/// Prepare the soil work of a step of `dt` seconds on copies.
#[no_mangle]
pub extern "C" fn scm_phases_begin(dt: f64) -> bool {
    let step = WORLD.with_borrow(|world| PhasedStep::new(world, dt));
    let ok = step.is_some();
    PHASED.set(step);
    ok
}

/// Do the next phase of the work of `scm_phases_begin`.
#[no_mangle]
pub extern "C" fn scm_phase() -> bool {
    PHASED.with_borrow_mut(|step| step.as_mut().is_some_and(PhasedStep::advance))
}

/// Free the copies of `scm_phases_begin`.
#[no_mangle]
pub extern "C" fn scm_phases_end() {
    PHASED.set(None);
}

/// Set the step timers from the value buffer, in seconds: the time of each
/// phase of `scm_phase` (9 values), or the timers in the order of
/// `scm_timers` (10 values).
#[no_mangle]
pub extern "C" fn scm_set_timers() -> bool {
    let timers = DATA.with_borrow(|data| {
        if let Ok(phases) = <[f64; PhasedStep::PHASES]>::try_from(data.as_slice()) {
            return Some(PhasedStep::timers(phases));
        }
        let [active_domains, ray_testing, ray_casting, contact_patches, contact_forces, bulldozing, bulldozing_boundary, bulldozing_domain, bulldozing_erosion, visualization] =
            <[f64; 10]>::try_from(data.as_slice()).ok()?;
        Some(StepTimers {
            active_domains,
            ray_testing,
            ray_casting,
            contact_patches,
            contact_forces,
            bulldozing,
            bulldozing_boundary,
            bulldozing_domain,
            bulldozing_erosion,
            visualization,
        })
    });
    timers.is_some_and(|t| edit(|grid| grid.set_step_timers(t)))
}

/// SCMTerrain::GetTimer..., in seconds, then the three parts of bulldozing
/// before the visualization (10 values).
#[no_mangle]
pub extern "C" fn scm_timers() -> usize {
    put(|grid| {
        let t = grid.step_timers();
        [
            t.active_domains,
            t.ray_testing,
            t.ray_casting,
            t.contact_patches,
            t.contact_forces,
            t.bulldozing,
            t.bulldozing_boundary,
            t.bulldozing_domain,
            t.bulldozing_erosion,
            t.visualization,
        ]
    })
}

/// SCMTerrain::PrintStepStatistics: the byte length of the text in the input
/// buffer, zero without a grid.
#[no_mangle]
pub extern "C" fn scm_statistics() -> usize {
    let Some(text) = WORLD.with_borrow(|world| world.scm().map(Grid::step_statistics)) else {
        return 0;
    };
    let n = text.len();
    INPUT.set(text.into_bytes());
    n
}

// World vertices and triangles, then the velocity of each vertex.
fn read_deformable(nv: usize, nt: usize) -> Option<(CollisionMesh, Vec<Vec3>)> {
    DATA.with_borrow(|data| {
        let mut data = data.as_slice();
        let geometry = read_geometry(&mut data, nv, nt, CollisionMesh::MAX_ELEMENTS)?;
        let (velocities, []) = data.as_chunks::<3>() else {
            return None;
        };
        let velocities = velocities.iter().map(|&[x, y, z]| Vec3::new(x, y, z));
        let mesh = CollisionMesh::from_nodes(geometry.vertices, geometry.triangles)?;
        Some((mesh, velocities.collect()))
    })
}

/// Add a deformable surface with its nodes at rest: its index, or -1.
#[no_mangle]
pub extern "C" fn scm_add_surface(nv: usize, nt: usize, sweep: f64) -> i32 {
    let Some((mesh, _)) = read_deformable(nv, nt) else {
        return -1;
    };
    let mut index = None;
    let ok = edit(|grid| {
        index = grid.add_surface(mesh, sweep, None);
        index.is_some()
    });
    index.filter(|_| ok).map_or(-1, |i| i as i32)
}

/// Set the vertices, with the same triangles, and the vertex velocities of a
/// deformable surface.
#[no_mangle]
pub extern "C" fn scm_move_surface(surface: usize, nv: usize, nt: usize) -> bool {
    read_deformable(nv, nt).is_some_and(|(mesh, v)| edit(|g| g.move_surface(surface, mesh, &v)))
}

/// SCMTerrain::GetContactForceNode: 3 values, zero for a node without a load
/// and for no such node.
#[no_mangle]
pub extern "C" fn scm_surface_force(surface: usize, node: usize) -> usize {
    let force = WORLD.with_borrow(|world| world.scm()?.surface_force(surface, node));
    let Some(f) = force else { return 0 };
    put(|_| [f.x, f.y, f.z])
}

/// SCMTerrain::GetModifiedNodes as lattice X, Y and level triples.
#[no_mangle]
pub extern "C" fn scm_modified_nodes(all: bool) -> usize {
    WORLD.with_borrow(|world| {
        let Some(nodes) = world.scm().and_then(|grid| grid.modified_nodes(all)) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            for n in nodes {
                out.extend([f64::from(n.x), f64::from(n.y), n.level]);
            }
            out.len()
        })
    })
}

/// SCMTerrain::SetModifiedNodes from `count` lattice X, Y and level
/// triples in the value buffer.
#[no_mangle]
pub extern "C" fn scm_set_modified_nodes(count: usize) -> bool {
    if count > MAX_NODE_LEVELS {
        return false;
    }
    let Some(nodes) = DATA.with_borrow(|data| {
        if data.len() != count.checked_mul(3)? {
            return None;
        }
        let lattice =
            |v: f64| (v.fract() == 0. && v.abs() <= f64::from(i32::MAX)).then_some(v as i32);
        data.as_chunks::<3>()
            .0
            .iter()
            .map(|&[x, y, level]| {
                Some(NodeLevel {
                    x: lattice(x)?,
                    y: lattice(y)?,
                    level,
                })
            })
            .collect::<Option<Vec<_>>>()
    }) else {
        return false;
    };
    edit(|grid| grid.set_modified_nodes(&nodes))
}

/// Create or drop the visualization mesh.
#[no_mangle]
pub extern "C" fn scm_enable_visualization(on: bool) -> bool {
    edit(|grid| {
        grid.enable_visualization_mesh(on);
        true
    })
}

/// Mesh settings from 11 values: plot type, range, colour map index, RGB,
/// wireframe, texture flag and scales; the texture name is the input text.
#[no_mangle]
pub extern "C" fn scm_set_visual() -> bool {
    let Some(settings) = DATA.with_borrow(|d| {
        let &[plot, min, max, colormap, r, g, b, wireframe, texture, sx, sy] = d.as_slice() else {
            return None;
        };
        let flag = |v: f64| match v {
            0. => Some(false),
            1. => Some(true),
            _ => None,
        };
        let texture = if flag(texture)? {
            let name = INPUT.with_borrow(|b| String::from_utf8(b.clone()).ok())?;
            Some((name, sx as f32, sy as f32))
        } else {
            None
        };
        Some(VisualSettings {
            plot: PlotType::from_index(u32::try_from(index(plot)?).ok()?)?,
            min,
            max,
            colormap: *Colormap::ALL.get(index(colormap)?)?,
            color: Color::new(r as f32, g as f32, b as f32),
            texture,
            wireframe: flag(wireframe)?,
        })
    }) else {
        return false;
    };
    edit(|grid| grid.set_visual_settings(settings))
}

/// The 11 mesh settings of [scm_set_visual] and the byte length of the
/// texture name, which goes to the input buffer. Zero without a mesh.
#[no_mangle]
pub extern "C" fn scm_visual() -> usize {
    WORLD.with_borrow(|world| {
        let Some(s) = world.scm().and_then(|grid| grid.visual_settings()) else {
            return 0;
        };
        let (name, sx, sy) = s.texture.clone().unwrap_or_default();
        INPUT.with_borrow_mut(|b| {
            b.clear();
            b.extend_from_slice(name.as_bytes());
        });
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                f64::from(s.plot as u8),
                s.min,
                s.max,
                f64::from(s.colormap as u8),
                f64::from(s.color.r),
                f64::from(s.color.g),
                f64::from(s.color.b),
                f64::from(u8::from(s.wireframe)),
                f64::from(u8::from(s.texture.is_some())),
                f64::from(sx),
                f64::from(sy),
                name.len() as f64,
            ]);
            out.len()
        })
    })
}

/// Vertices of the visualization mesh, 11 values each: world position,
/// normal, RGB and UV. Faces follow from the grid dimensions.
#[no_mangle]
pub extern "C" fn scm_visual_mesh() -> usize {
    WORLD.with_borrow(|world| {
        let Some(mesh) = world.scm().and_then(Grid::visualization_mesh) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            if out.try_reserve_exact(mesh.colors.len() * 11).is_err() {
                return 0;
            }
            for (i, p) in mesh.mesh.vertices().iter().enumerate() {
                let (n, c, uv) = (mesh.normals[i], mesh.colors[i], mesh.uv[i]);
                out.extend([p.x, p.y, p.z, n.x, n.y, n.z]);
                out.extend(c.map(f64::from));
                out.extend(uv);
            }
            out.len()
        })
    })
}

/// SCMTerrain::WriteMesh: OBJ text in the input buffer, its byte length
/// returned; zero without a mesh or past MAX_MESH_ELEMENTS.
#[no_mangle]
pub extern "C" fn scm_write_mesh() -> usize {
    let Some(text) = WORLD.with_borrow(|world| world.scm().and_then(Grid::write_mesh)) else {
        return 0;
    };
    INPUT.with_borrow_mut(|b| {
        b.clear();
        b.extend_from_slice(text.as_bytes());
    });
    text.len()
}

/// SCMTerrain::RemoveActiveDomain: the number of domains of the body removed.
#[no_mangle]
pub extern "C" fn scm_remove_active_domains(body: usize) -> usize {
    let mut removed = 0;
    edit(|grid| {
        removed = grid.remove_active_domains(body);
        true
    });
    removed
}

/// Active domains, 7 values each: body, centre and dimensions.
#[no_mangle]
pub extern "C" fn scm_active_domains() -> usize {
    WORLD.with_borrow(|world| {
        let Some(grid) = world.scm() else { return 0 };
        DATA.with_borrow_mut(|out| {
            out.clear();
            for d in grid.active_domains() {
                out.push(d.body as f64);
                out.extend([d.center.x, d.center.y, d.center.z]);
                out.extend([d.dimensions.x, d.dimensions.y, d.dimensions.z]);
            }
            out.len()
        })
    })
}

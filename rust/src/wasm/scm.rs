//! SCM grid configuration and diagnostics for the current rigid-body world.
use super::{
    geometry::{index, read_geometry, read_surface, DATA, INPUT},
    WORLD,
};
use crate::{
    math::{Frame, Quat, Vec3},
    scm::{ActiveDomain, Bulldozing, Grid, HeightMap, Material, Mesh, SoilMap, Surface},
    soil::Soil,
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
// mesh sizes, margin and material flag, then the optional four material
// parameters followed by local vertices and triangle indices.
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
    if count == 0 || data.len() / 5 < count || !data.iter().all(|v| v.is_finite()) {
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
        let [id, nv, nt, margin, override_material] = take(&mut data)?;
        let material = match override_material {
            0. => None,
            1. => {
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
            (0, 0) if margin == 0. => None,
            (nv, nt) => {
                let shape = read_geometry(&mut data, nv, nt, 262_144)?;
                Some(Mesh::new(shape.vertices, shape.triangles, margin)?)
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

fn set_grid(count: usize, elevation: Elevation<'_>) -> bool {
    WORLD.with_borrow_mut(|world| {
        if count > world.bodies().len() {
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
            out.extend([stats.hits as f64, stats.patches as f64, stats.active as f64]);
            out.len()
        })
    })
}

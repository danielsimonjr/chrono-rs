//! SCM grid configuration and diagnostics for the current rigid-body world.
use super::{
    geometry::{DATA, INPUT},
    WORLD,
};
use crate::{
    math::Vec3,
    scm::{Grid, HeightMap, Material, Mesh, Surface},
    soil::Soil,
};

fn index(value: f64) -> Option<usize> {
    let i = value as u32;
    (f64::from(i) == value).then_some(i as usize)
}

fn take<const N: usize>(data: &mut &[f64]) -> Option<[f64; N]> {
    let (values, rest) = data.split_first_chunk()?;
    *data = rest;
    Some(*values)
}

fn mesh(data: &mut &[f64], nv: usize, nt: usize, margin: f64) -> Option<Mesh> {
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
    Mesh::new(vertices, triangles, margin)
}

enum Elevation<'a> {
    Flat,
    Heights,
    Map(HeightMap<'a>),
}

// Header: origin, spacing and the eight soil_step parameters. Each body
// supplies its ID, mesh sizes, margin and material flag, then the optional
// four material parameters followed by local vertices and triangle indices.
// Explicit heights follow all body records. Image pixels use INPUT bytes.
fn grid(
    mut data: &[f64],
    columns: usize,
    rows: usize,
    count: usize,
    elevation: Elevation<'_>,
) -> Option<Grid> {
    let [x, y, z, spacing] = take(&mut data)?;
    let [k_phi, k_c, n, cohesion, friction_deg, janosi, elastic, damping] = take(&mut data)?;
    if count == 0 || data.len() / 5 < count || !data.iter().all(|v| v.is_finite()) {
        return None;
    }
    let soil = Soil {
        k_phi,
        k_c,
        n,
        cohesion,
        friction_deg,
        janosi,
        elastic,
        damping,
    };
    let origin = Vec3::new(x, y, z);
    let mut grid = match elevation {
        Elevation::Flat => Grid::new(origin, columns, rows, spacing, soil)?,
        Elevation::Heights => {
            let start = data.len().checked_sub(columns.checked_mul(rows)?)?;
            let (bodies, heights) = data.split_at(start);
            data = bodies;
            Grid::from_heights(origin, columns, rows, spacing, soil, heights)?
        }
        Elevation::Map(map) => Grid::from_height_map(origin, columns, rows, spacing, soil, map)?,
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
            (nv @ 3..=262_144, nt @ 1..=262_144) => Some(mesh(&mut data, nv, nt, margin)?),
            _ => return None,
        };
        grid.add_body(index(id)?, shape, material)?;
    }
    data.is_empty().then_some(grid)
}

fn set_grid(columns: usize, rows: usize, count: usize, elevation: Elevation<'_>) -> bool {
    WORLD.with_borrow_mut(|world| {
        if count > world.bodies().len() {
            return false;
        }
        let Some(grid) = DATA.with_borrow(|data| grid(data, columns, rows, count, elevation))
        else {
            return false;
        };
        world.set_scm(Some(grid))
    })
}

#[no_mangle]
pub extern "C" fn scm_set(columns: usize, rows: usize, count: usize) -> bool {
    set_grid(columns, rows, count, Elevation::Flat)
}

#[no_mangle]
pub extern "C" fn scm_set_heights(columns: usize, rows: usize, count: usize) -> bool {
    set_grid(columns, rows, count, Elevation::Heights)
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
        set_grid(columns, rows, count, Elevation::Map(map))
    })
}

#[no_mangle]
pub extern "C" fn scm_clear() -> bool {
    WORLD.with_borrow_mut(|world| world.set_scm(None))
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

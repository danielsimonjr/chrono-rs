//! Simulation units and the subdomain partition of the granular solver.
use super::geometry::{DATA, INPUT};
use crate::{
    dem::{
        units::{LocalPosition, MemoryCounts, SimulationUnits, UnitSettings},
        Material,
    },
    math::Vec3,
};
use std::cell::RefCell;

thread_local! {
    static UNITS: RefCell<Option<SimulationUnits>> = const { RefCell::new(None) };
}

/// ParseJSON of ChDemJsonParser.h on the settings text in INPUT (at most
/// `dem::json::MAX_TEXT` bytes) from value-initialized parameters. Writes
/// the 42 values of `SimulationParameters::values` and returns their count,
/// or 0 for a rejected text, with the output buffer unchanged. `quirks` 1
/// wraps a negative psi factor as the C++ does, 0 rejects it; another value
/// returns 0.
#[no_mangle]
pub extern "C" fn dem_parse_json(quirks: u32) -> usize {
    if quirks > 1 {
        return 0;
    }
    let values = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        let mut params = crate::dem::json::SimulationParameters::default();
        crate::dem::json::parse_json_with(text, &mut params, quirks == 1).ok()?;
        Some(params.values())
    });
    let Some(values) = values else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(values);
        out.len()
    })
}

/// MeshSphericalDecomposition of ChDemSphereDecomp.h on the OBJ text in
/// INPUT (at most `dem::json::MAX_TEXT` bytes), scaled by `s` and moved by
/// `o`, with spheres of radius `radius`. Writes three values per centre and
/// returns the count of values, or 0 for a rejected mesh, more than
/// `dem::decomp::MAX_SPHERES` centres (rows that would not end in the C++)
/// or a last row that would not end.
#[no_mangle]
pub extern "C" fn dem_sphere_decomposition(
    radius: f32,
    sx: f32,
    sy: f32,
    sz: f32,
    ox: f32,
    oy: f32,
    oz: f32,
) -> usize {
    let points = INPUT.with_borrow(|bytes| {
        if bytes.len() > crate::dem::json::MAX_TEXT {
            return None;
        }
        let mesh = crate::surface::TriangleMesh::from_obj(std::str::from_utf8(bytes).ok()?).ok()?;
        let vertices: Vec<[f64; 3]> = mesh.vertices().iter().map(|v| [v.x, v.y, v.z]).collect();
        crate::dem::decomp::sphere_decomposition(
            &vertices,
            mesh.faces(),
            [sx, sy, sz],
            [ox, oy, oz],
            radius,
            crate::dem::decomp::MAX_SPHERES,
        )
    });
    let Some(points) = points else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        if out.try_reserve_exact(3 * points.len()).is_err() {
            return 0;
        }
        out.extend(points.iter().flatten().map(|&c| f64::from(c)));
        out.len()
    })
}

// Inputs in the order of the rows of dem-units.csv, then compiled_quirks.
const INPUTS: usize = 40;

fn settings(c: &[f64]) -> Option<UnitSettings> {
    let flag = |v: f64| (v == 0. || v == 1.).then_some(v == 1.);
    let count =
        |v: f64| (v.fract() == 0. && (1.0..=u32::MAX as f64).contains(&v)).then_some(v as u32);
    let v = |k: usize| Vec3::new(c[k], c[k + 1], c[k + 2]);
    let material = |k: usize| Material {
        young: c[k],
        poisson: c[k + 2],
        restitution: c[k + 4],
    };
    let mesh = Material {
        young: c[37],
        poisson: c[38],
        restitution: 0.,
    };
    Some(UnitSettings {
        radius: c[0],
        density: c[1],
        size: v(2),
        origin: v(5),
        gravity: v(8),
        step: c[11],
        psi: (count(c[12])?, count(c[13])?, c[14]),
        min_length: flag(c[15])?,
        material_law: flag(c[16])?,
        normal_stiffness: [c[17], c[18]],
        tangential: [c[19], c[20]],
        normal_damping: [c[21], c[22]],
        tangential_damping: [c[23], c[24]],
        materials: [material(25), material(26)],
        cohesion: c[31],
        adhesion: c[32],
        rolling: [c[33], c[34]],
        mesh: flag(c[35])?.then_some((c[36], mesh)),
        compiled_quirks: flag(c[39])?,
    })
}

/// Derive the units from 40 little-endian doubles in the input buffer. Writes
/// the six conversion factors, the SU parameters and the partition, as in
/// `rust/tests/dem-units.csv`, and returns their count, or 0. A rejected input
/// keeps the units of the last accepted call for `dem_units_local`.
#[no_mangle]
pub extern "C" fn dem_units() -> usize {
    let units = INPUT.with_borrow(|input| {
        let words: Vec<f64> = (input.as_chunks::<8>().0.iter())
            .map(|b| f64::from_le_bytes(*b))
            .collect();
        if input.len() != 8 * INPUTS || !words.iter().all(|v| v.is_finite()) {
            return None;
        }
        SimulationUnits::new(&settings(&words)?)
    });
    let Some(u) = units else { return 0 };
    UNITS.with(|slot| slot.replace(Some(u)));
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([u.mass, u.time, u.length, u.velocity, u.force, u.torque]);
        out.extend([u.step as f64, u.radius as f64]);
        out.extend(u.gravity.map(f64::from));
        out.extend([u.cohesion, u.adhesion].map(f64::from));
        for pair in [
            u.normal_stiffness,
            u.tangential_stiffness,
            u.normal_damping,
            u.tangential_damping,
            u.young,
            u.shear,
            u.restitution,
            u.rolling,
        ] {
            out.extend(pair.map(f64::from));
        }
        out.push(u.subdomain_count().map_or(0., f64::from));
        out.extend(u.subdomains.map(f64::from));
        out.extend(u.subdomain_size.map(f64::from));
        out.extend(u.frame.map(|n| n as f64));
        out.extend(u.extent().map(|n| n as f64));
        out.push(u.inertia_by_radius as f64);
        out.len()
    })
}

/// Owner subdomain and SU offset of a user position, the position that
/// `GetParticlePosition` returns and the coordinates of the query kernels.
/// Returns 10, or 0 outside the big domain or before a successful `dem_units`.
#[no_mangle]
pub extern "C" fn dem_units_local(x: f64, y: f64, z: f64) -> usize {
    let found = UNITS.with_borrow(|slot| {
        let units = slot.as_ref()?;
        let local = units.local(Vec3::new(x, y, z))?;
        let query = [0, 1, 2].map(|axis| units.coordinate(local, axis));
        Some((
            local,
            units.position(local)?,
            query.map(Option::unwrap_or_default),
        ))
    });
    let Some((LocalPosition { subdomain, offset }, back, query)) = found else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.push(subdomain as f64);
        out.extend(offset.map(f64::from));
        out.extend(back.map(f64::from));
        out.extend(query.map(f64::from));
        out.len()
    })
}

/// `EstimateMemUsage` (bytes) for `grains` of the units of [dem_units]:
/// friction mode 0 to 2, flags 1 recording, 2 rolling, 4 Chung, and the
/// triangles of a mesh system or -1. Returns -1 for invalid input.
#[no_mangle]
pub extern "C" fn dem_units_memory(grains: u32, friction: u32, flags: u32, triangles: i64) -> f64 {
    use crate::dem::json::FrictionMode as F;
    let Some(&friction) = [F::Frictionless, F::SingleStep, F::MultiStep].get(friction as usize)
    else {
        return -1.;
    };
    if flags > 7 || triangles < -1 || triangles > i64::from(u32::MAX) {
        return -1.;
    }
    let counts = MemoryCounts {
        grains,
        friction,
        recording: flags & 1 != 0,
        rolling: flags & 2 != 0,
        chung: flags & 4 != 0,
        triangles: u32::try_from(triangles).ok(),
    };
    UNITS.with_borrow(|slot| {
        (slot.as_ref())
            .and_then(|units| units.memory_estimate(&counts))
            .map_or(-1., |bytes| bytes as f64)
    })
}

/// `figureOutTouchedSD` on a grid of `nx` x `ny` x `nz` subdomains with
/// edges `sx`, `sy`, `sz` (SU) for a grain of radius `r` (SU) in the owner
/// triplet (`ox`, `oy`, `oz`) at SU offset (`x`, `y`, `z`): writes the
/// eight slots of the C++ array, -1 for an unused slot or a neighbor outside
/// the grid, and returns 8. Returns 0 for an offset outside `i32`.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn dem_touched_subdomains(
    nx: u32,
    ny: u32,
    nz: u32,
    sx: u32,
    sy: u32,
    sz: u32,
    r: u32,
    ox: u32,
    oy: u32,
    oz: u32,
    x: f64,
    y: f64,
    z: f64,
) -> usize {
    let Some(offset) = local_offset([x, y, z]) else {
        return 0;
    };
    let slots =
        crate::dem::units::touched_subdomains([nx, ny, nz], [sx, sy, sz], r, [ox, oy, oz], offset);
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(slots.map(|s| s.map_or(-1., f64::from)));
        out.len()
    })
}

// An SU offset given as a double, which must hold an i32 exactly.
fn local_offset(values: [f64; 3]) -> Option<[i32; 3]> {
    let mut offset = [0; 3];
    for (o, v) in offset.iter_mut().zip(values) {
        if v.fract() != 0. || !(f64::from(i32::MIN)..=f64::from(i32::MAX)).contains(&v) {
            return None;
        }
        *o = v as i32;
    }
    Some(offset)
}

/// The most grains that one `dem_units_occupancy` call reads.
pub const MAX_OCCUPANCY_GRAINS: usize = 1 << 16;

/// `getNumberOfSpheresTouchingEachSD` for `count` grains, each written
/// to the value buffer as owner subdomain and SU offset (4 values). Writes
/// the occupied subdomains and their grain counts as pairs in ID order and
/// returns the number of values. Returns -1 for an invalid grain, before a
/// successful `dem_units`, for a count above [MAX_OCCUPANCY_GRAINS] or a
/// buffer of another size, and -2 when a subdomain holds more than
/// `MAX_COUNT_OF_SPHERES_PER_SD` grains, with that subdomain and its count
/// written instead.
#[no_mangle]
pub extern "C" fn dem_units_occupancy(count: usize) -> i64 {
    if count > MAX_OCCUPANCY_GRAINS {
        return -1;
    }
    let grains = DATA.with_borrow(|data| {
        if data.len() != 4 * count {
            return None;
        }
        data.as_chunks::<4>()
            .0
            .iter()
            .map(|&[sd, x, y, z]| {
                let subdomain = (sd.fract() == 0. && (0. ..=f64::from(u32::MAX)).contains(&sd))
                    .then_some(sd as u32)?;
                Some(LocalPosition {
                    subdomain,
                    offset: local_offset([x, y, z])?,
                })
            })
            .collect::<Option<Vec<_>>>()
    });
    let Some(grains) = grains else { return -1 };
    let result = UNITS.with_borrow(|slot| slot.as_ref().map(|u| u.subdomain_occupancy(&grains)));
    DATA.with_borrow_mut(|out| match result {
        Some(Ok(counts)) => {
            out.clear();
            out.extend(
                counts
                    .into_iter()
                    .flat_map(|(sd, n)| [f64::from(sd), f64::from(n)]),
            );
            out.len() as i64
        }
        Some(Err(crate::dem::units::OccupancyError::Crowded { subdomain, count })) => {
            out.clear();
            out.extend([f64::from(subdomain), f64::from(count)]);
            -2
        }
        _ => -1,
    })
}

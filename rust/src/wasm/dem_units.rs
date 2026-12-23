//! Simulation units and the subdomain partition of the granular solver.
use super::geometry::{DATA, INPUT};
use crate::{
    dem::{
        units::{LocalPosition, SimulationUnits, UnitSettings},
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

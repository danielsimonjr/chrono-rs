//! `CRMTerrain` with a moving patch (`terrain::crm`).
use super::sph::publish;
use crate::{
    math::Vec3,
    sph::{dynamics::Marker, relocator::DefaultProperties},
    terrain::crm::CrmTerrain,
};
use std::cell::RefCell;

thread_local! {
    static TERRAIN: RefCell<Option<CrmTerrain>> = const { RefCell::new(None) };
}

/// `ConstructMovingPatch` and `Initialize` with `layers` boundary layers: replaces the patch of
/// the instance. `compiled_quirks` keeps the index update of the C++. Returns the number of SPH
/// particles, or -1 for a rejected patch (at most `sph::problem::MAX_POINTS` grid points), which
/// keeps the previous patch.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn crm_patch_create(
    spacing: f64,
    layers: usize,
    rho0: f64,
    mu0: f64,
    x: f64,
    y: f64,
    z: f64,
    buffer: f64,
    shift: f64,
    compiled_quirks: bool,
) -> i32 {
    let props = DefaultProperties { rho0, mu0 };
    match CrmTerrain::moving_patch(spacing, layers, props, Vec3::new(x, y, z), buffer, shift) {
        Ok(mut t) => {
            t.set_compiled_quirks(compiled_quirks);
            let n = t.particles().len() as i32;
            TERRAIN.with_borrow_mut(|slot| *slot = Some(t));
            n
        }
        Err(_) => -1,
    }
}

/// `Synchronize` with the X position (m) of the monitored body: 1 when the patch moved, 0 when
/// it did not, -1 without a patch.
#[no_mangle]
pub extern "C" fn crm_patch_synchronize(body_x: f64) -> i32 {
    TERRAIN.with_borrow_mut(|slot| match slot {
        Some(t) => i32::from(t.synchronize(body_x)),
        None => -1,
    })
}

/// Set the state of particle `i` as the dynamics leave it: position (m), velocity (m/s),
/// density, pressure, viscosity and the diagonal and off-diagonal stress (Pa). Returns 1, or
/// -1 (state unchanged) without a patch, for an index past the end or a non-finite value.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn crm_patch_set_particle(
    i: usize,
    x: f64,
    y: f64,
    z: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    rho: f64,
    pressure: f64,
    mu: f64,
    t0: f64,
    t1: f64,
    t2: f64,
    t3: f64,
    t4: f64,
    t5: f64,
) -> i32 {
    let m = Marker {
        position: Vec3::new(x, y, z),
        velocity: Vec3::new(vx, vy, vz),
        rho_pres_mu: [rho, pressure, mu, 0.],
    };
    let tau = [Vec3::new(t0, t1, t2), Vec3::new(t3, t4, t5)];
    TERRAIN.with_borrow_mut(
        |slot| match slot.as_mut().map(|t| t.set_particle(i, m, tau)) {
            Some(true) => 1,
            _ => -1,
        },
    )
}

/// Publish the patch: moved flag, rear, front and shift indices, the rear and front boxes, the
/// destination grid box, the computational domain, the particle and marker counts, then 16
/// values per particle (position, velocity, density, pressure, viscosity, code, stress) and 7 per
/// marker (position, density, pressure, viscosity, code). Returns the number of values, or -1
/// without a patch.
#[no_mangle]
pub extern "C" fn crm_patch_state() -> i32 {
    let out = TERRAIN.with_borrow(|slot| {
        let t = slot.as_ref()?;
        let p = t.patch();
        let mut out = Vec::new();
        out.try_reserve_exact(32 + 16 * t.particles().len() + 7 * t.markers().len())
            .ok()?;
        out.extend([
            f64::from(u8::from(t.patch_moved())),
            f64::from(p.rear),
            f64::from(p.front),
            f64::from(p.shift),
        ]);
        for b in [p.rear_box, p.front_box] {
            out.extend([b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]);
        }
        out.extend(
            p.front_grid
                .min
                .iter()
                .chain(&p.front_grid.max)
                .map(|&v| f64::from(v)),
        );
        let d = t.domain().0;
        out.extend([d.min.x, d.min.y, d.min.z, d.max.x, d.max.y, d.max.z]);
        out.extend([t.particles().len() as f64, t.markers().len() as f64]);
        for (m, tau) in t.particles().iter().zip(t.particle_stress()) {
            out.extend([
                m.position.x,
                m.position.y,
                m.position.z,
                m.velocity.x,
                m.velocity.y,
                m.velocity.z,
            ]);
            out.extend(m.rho_pres_mu);
            out.extend([tau[0].x, tau[0].y, tau[0].z, tau[1].x, tau[1].y, tau[1].z]);
        }
        for m in t.markers() {
            out.extend([m.position.x, m.position.y, m.position.z]);
            out.extend(m.rho_pres_mu);
        }
        Some(out)
    });
    match out {
        Some(v) => publish(v) as i32,
        None => -1,
    }
}

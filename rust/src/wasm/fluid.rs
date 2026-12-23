use super::{geometry::DATA, WORLD};
use crate::{
    fluid::{
        DensityMethod, Diagnostic, Fluid, Integrator, Piston, Shifting, StepLimits, SurfaceGrid,
    },
    fsi::Coupling,
    math::{Frame, Quat, Vec3},
    sph::{Eos, Kernel},
};
use std::cell::RefCell;

thread_local! {
    pub(super) static FLUID: RefCell<Option<Fluid>> = const {RefCell::new(None)};
}

#[no_mangle]
pub extern "C" fn fluid_init(
    h: f64,
    mass: f64,
    rho: f64,
    speed: f64,
    viscosity: f64,
    x: f64,
    y: f64,
    z: f64,
    kernel: usize,
    eos: usize,
    base: f64,
) -> bool {
    let Some(mut fluid) = Fluid::new(h, mass, rho, speed, viscosity, Vec3::new(x, y, z)) else {
        return false;
    };
    let Some(&k) = [
        Kernel::CubicSpline,
        Kernel::Quadratic,
        Kernel::QuinticSpline,
        Kernel::Wendland,
    ]
    .get(kernel) else {
        return false;
    };
    let Some(&e) = [Eos::Isothermal, Eos::Tait].get(eos) else {
        return false;
    };
    if fluid.configure(k, e, base).is_err() {
        return false;
    }
    FLUID.with(|f| f.replace(Some(fluid)));
    true
}

#[no_mangle]
pub extern "C" fn fluid_stabilization(delta_sph: f64, xsph: f64) -> bool {
    FLUID.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|fluid| fluid.set_stabilization(delta_sph, xsph))
    })
}

#[no_mangle]
pub extern "C" fn fluid_consistency(spacing: f64) -> bool {
    FLUID.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|fluid| fluid.set_consistency(Some(spacing)))
    })
}

fn shifting(method: Shifting) -> bool {
    FLUID.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|fluid| fluid.set_shifting(Some(method)))
    })
}

#[no_mangle]
pub extern "C" fn fluid_ppst(spacing: f64, push: f64, pull: f64) -> bool {
    shifting(Shifting::Ppst {
        spacing,
        push,
        pull,
    })
}

#[no_mangle]
pub extern "C" fn fluid_diffusion_shifting(
    spacing: f64,
    coefficient: f64,
    lower: f64,
    upper: f64,
) -> bool {
    shifting(Shifting::Diffusion {
        spacing,
        coefficient,
        lower,
        upper,
    })
}

#[no_mangle]
pub extern "C" fn fluid_artificial_viscosity(alpha: f64) -> bool {
    FLUID.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|fluid| fluid.set_artificial_viscosity(Some(alpha)))
    })
}

#[no_mangle]
pub extern "C" fn fluid_periodic_domain(
    xmin: f64,
    ymin: f64,
    zmin: f64,
    xmax: f64,
    ymax: f64,
    zmax: f64,
    x: u32,
    y: u32,
    z: u32,
) -> bool {
    if x > 1 || y > 1 || z > 1 {
        return false;
    }
    let min = Vec3::new(xmin, ymin, zmin);
    let max = Vec3::new(xmax, ymax, zmax);
    let axes = [x != 0, y != 0, z != 0];
    FLUID.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|fluid| fluid.set_periodic_domain(min, max, axes))
    })
}

fn density_method(code: u32) -> Option<DensityMethod> {
    match code {
        0 => Some(DensityMethod::Shepard),
        1 => Some(DensityMethod::Summation),
        _ => None,
    }
}

#[no_mangle]
pub extern "C" fn fluid_density_schedule(method: u32, interval: u32) -> bool {
    let Some(method) = density_method(method) else {
        return false;
    };
    FLUID.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|fluid| fluid.set_density_reinitialization(Some((method, interval))))
    })
}

pub(super) fn reinitialize<E>(
    code: u32,
    apply: impl FnOnce(&mut Fluid, DensityMethod) -> Result<usize, E>,
) -> i32 {
    FLUID
        .with_borrow_mut(|slot| {
            let count = apply(slot.as_mut()?, density_method(code)?).ok()?;
            i32::try_from(count).ok()
        })
        .unwrap_or(-1)
}

#[no_mangle]
pub extern "C" fn fluid_reinitialize_density(method: u32) -> i32 {
    reinitialize(method, Fluid::reinitialize_density)
}

// Return the number of records, including zero for an empty selection.
fn write_records<T, const N: usize>(records: Vec<T>, encode: fn(T) -> [f64; N]) -> i32 {
    let Ok(count) = i32::try_from(records.len()) else {
        return -1;
    };
    let Some(len) = records.len().checked_mul(N) else {
        return -1;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        if out.try_reserve_exact(len).is_err() {
            return -1;
        }
        for record in records {
            out.extend(encode(record));
        }
        count
    })
}

pub(super) fn diagnostics<E>(
    evaluate: impl FnOnce(&mut Fluid) -> Result<Vec<Diagnostic>, E>,
) -> i32 {
    let Some(rows) = FLUID.with_borrow_mut(|slot| evaluate(slot.as_mut()?).ok()) else {
        return -1;
    };
    write_records(rows, |d| {
        let a = d.acceleration;
        let f = d.force;
        [
            a.x,
            a.y,
            a.z,
            f.x,
            f.y,
            f.z,
            d.density_rate,
            d.position_divergence,
            f64::from(d.free_surface),
            d.fluid_neighbors as f64,
            d.boundary_neighbors as f64,
            d.summed_density,
            d.shepard_density,
        ]
    })
}

#[no_mangle]
pub extern "C" fn fluid_diagnostics(spacing: f64, threshold: f64) -> i32 {
    diagnostics(|fluid| fluid.diagnostics(spacing, threshold))
}

#[no_mangle]
pub extern "C" fn fluid_find_particles_in_box(
    cx: f64,
    cy: f64,
    cz: f64,
    sx: f64,
    sy: f64,
    sz: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
) -> i32 {
    let frame = Frame {
        position: Vec3::new(cx, cy, cz),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    let size = Vec3::new(sx, sy, sz);
    let Some(ids) =
        FLUID.with_borrow(|slot| slot.as_ref()?.find_particles_in_box(frame, size).ok())
    else {
        return -1;
    };
    write_records(ids, |id| [id as f64])
}

#[no_mangle]
pub extern "C" fn fluid_particle(
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
    density: f64,
) -> i32 {
    FLUID.with_borrow_mut(|f| {
        f.as_mut()
            .and_then(|s| s.add_particle(Vec3::new(x, y, z), Vec3::new(u, v, w), density))
            .map_or(-1, |i| i as i32)
    })
}

pub(super) fn fixed_step<E>(advance: impl FnOnce(&mut Fluid) -> Result<(), E>) -> bool {
    FLUID.with_borrow_mut(|slot| slot.as_mut().is_some_and(|fluid| advance(fluid).is_ok()))
}

fn integrator(euler: bool) -> Integrator {
    if euler {
        Integrator::Euler
    } else {
        Integrator::Midpoint
    }
}

#[no_mangle]
pub extern "C" fn fluid_step(dt: f64, euler: bool) -> bool {
    fixed_step(|fluid| fluid.step_with(dt, integrator(euler)))
}

// Input triples are rest points on the piston followed by fixed wall points.
#[no_mangle]
pub extern "C" fn fluid_step_piston(
    dt: f64,
    delay: f64,
    stroke: f64,
    frequency: f64,
    moving: usize,
) -> usize {
    run_piston(
        dt,
        Piston {
            delay,
            stroke,
            frequency,
        },
        moving,
        false,
        None,
    )
}

#[no_mangle]
pub extern "C" fn fluid_step_tank(
    dt: f64,
    delay: f64,
    stroke: f64,
    frequency: f64,
    moving: usize,
    x_min: f64,
    width: f64,
    bins: usize,
    spacing: f64,
    threshold: f64,
) -> usize {
    if bins > SurfaceGrid::MAX_BINS {
        return 0;
    }
    let grid = (bins > 0).then_some(SurfaceGrid {
        x_min,
        width,
        bins,
        spacing,
        threshold,
    });
    run_piston(
        dt,
        Piston {
            delay,
            stroke,
            frequency,
        },
        moving,
        true,
        grid,
    )
}

fn run_piston(
    dt: f64,
    piston: Piston,
    moving: usize,
    tank: bool,
    grid: Option<SurfaceGrid>,
) -> usize {
    DATA.with_borrow_mut(|data| {
        if moving == 0
            || moving > data.len() / 3
            || data.len() / 3 > crate::bce::MAX_MARKERS
            || !data.len().is_multiple_of(3)
        {
            return 0;
        }
        let mut points = Vec::new();
        if points.try_reserve_exact(data.len() / 3).is_err()
            || data
                .try_reserve(15 + 2 * grid.map_or(0, |g| g.bins))
                .is_err()
        {
            return 0;
        }
        points.extend(
            data.as_chunks::<3>()
                .0
                .iter()
                .map(|&[x, y, z]| Vec3::new(x, y, z)),
        );
        let (moving, fixed) = points.split_at(moving);
        let Some(step) = FLUID.with_borrow_mut(|slot| {
            slot.as_mut()?
                .step_wave_tank(dt, piston, moving, fixed, grid)
                .ok()
        }) else {
            return 0;
        };
        let m = step.piston.motion;
        let f = step.piston.force;
        let j = step.piston.impulse;
        data.clear();
        data.extend([
            m.position.x,
            m.velocity.x,
            m.acceleration.x,
            f.x,
            f.y,
            f.z,
            j.x,
            j.y,
            j.z,
        ]);
        if tank {
            let f = step.fixed_force;
            let j = step.fixed_impulse;
            data.extend([f.x, f.y, f.z, j.x, j.y, j.z]);
            for bin in step.surface {
                data.extend([bin.count as f64, bin.height.unwrap_or_default()]);
            }
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn fluid_step_symplectic(dt: f64) -> bool {
    fixed_step(|fluid| fluid.step_with(dt, Integrator::Symplectic))
}

// Export the same three values for standalone and marker-aware estimates.
// The acceleration limit may be positive infinity.
pub(super) fn fluid_limits<E>(estimate: impl FnOnce(&mut Fluid) -> Result<StepLimits, E>) -> usize {
    let Some(limits) = FLUID.with_borrow_mut(|slot| estimate(slot.as_mut()?).ok()) else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([limits.courant, limits.acceleration, limits.recommended]);
        out.len()
    })
}

pub(super) fn adaptive_step<E>(advance: impl FnOnce(&mut Fluid) -> Result<f64, E>) -> f64 {
    FLUID.with_borrow_mut(|slot| {
        slot.as_mut()
            .and_then(|fluid| advance(fluid).ok())
            .unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn fluid_time_step_limits() -> usize {
    fluid_limits(Fluid::time_step_limits)
}

#[no_mangle]
pub extern "C" fn fluid_step_adaptive(max_dt: f64, euler: bool) -> f64 {
    adaptive_step(|fluid| fluid.step_adaptive_with(max_dt, integrator(euler)))
}

#[no_mangle]
pub extern "C" fn fluid_step_symplectic_adaptive(max_dt: f64) -> f64 {
    adaptive_step(|fluid| fluid.step_adaptive_with(max_dt, Integrator::Symplectic))
}

#[no_mangle]
pub extern "C" fn fluid_read(id: usize, i: usize) -> f64 {
    FLUID.with_borrow(|f| {
        let Some(p) = f.as_ref().and_then(|s| s.particle(id)) else {
            return f64::NAN;
        };
        let (x, v) = (p.position, p.velocity);
        [x.x, x.y, x.z, v.x, v.y, v.z, p.density, p.pressure]
            .get(i)
            .copied()
            .unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn fluid_time() -> f64 {
    FLUID.with_borrow(|f| f.as_ref().map_or(f64::NAN, Fluid::time))
}

thread_local! {
    pub(super) static COUPLING:RefCell<Coupling>=RefCell::new(Coupling::default());
}

#[no_mangle]
pub extern "C" fn attach_marker(id: usize, x: f64, y: f64, z: f64) -> bool {
    WORLD.with_borrow(|s| {
        COUPLING.with_borrow_mut(|c| c.attach(s, id, &[Vec3::new(x, y, z)]).is_ok())
    })
}

#[no_mangle]
pub extern "C" fn coupled_step(dt: f64) -> bool {
    WORLD.with_borrow_mut(|world| {
        fixed_step(|fluid| COUPLING.with_borrow_mut(|c| c.step(fluid, world, dt)))
    })
}

#[no_mangle]
pub extern "C" fn coupled_step_symplectic(dt: f64) -> bool {
    WORLD.with_borrow_mut(|world| {
        fixed_step(|fluid| COUPLING.with_borrow_mut(|c| c.step_symplectic(fluid, world, dt)))
    })
}

#[no_mangle]
pub extern "C" fn coupled_reinitialize_density(method: u32) -> i32 {
    WORLD.with_borrow(|world| {
        reinitialize(method, |fluid, method| {
            COUPLING.with_borrow_mut(|c| c.reinitialize_density(fluid, world, method))
        })
    })
}

#[no_mangle]
pub extern "C" fn coupled_diagnostics(spacing: f64, threshold: f64) -> i32 {
    WORLD.with_borrow(|world| {
        diagnostics(|fluid| {
            COUPLING.with_borrow_mut(|c| c.fluid_diagnostics(fluid, world, spacing, threshold))
        })
    })
}

#[no_mangle]
pub extern "C" fn coupled_fluid_time_step_limits() -> usize {
    WORLD.with_borrow(|world| {
        fluid_limits(|fluid| COUPLING.with_borrow_mut(|c| c.fluid_time_step_limits(fluid, world)))
    })
}

#[no_mangle]
pub extern "C" fn coupled_step_adaptive(max_dt: f64) -> f64 {
    WORLD.with_borrow_mut(|world| {
        adaptive_step(|fluid| COUPLING.with_borrow_mut(|c| c.step_adaptive(fluid, world, max_dt)))
    })
}

#[no_mangle]
pub extern "C" fn coupled_step_symplectic_adaptive(max_dt: f64) -> f64 {
    WORLD.with_borrow_mut(|world| {
        adaptive_step(|fluid| {
            COUPLING.with_borrow_mut(|c| c.step_symplectic_adaptive(fluid, world, max_dt))
        })
    })
}

#[no_mangle]
pub extern "C" fn fluid_load(id: usize, i: usize) -> f64 {
    COUPLING.with_borrow(|c| {
        let Some(l) = c.load(id) else { return f64::NAN };
        let (f, t) = (l.force, l.torque);
        [f.x, f.y, f.z, t.x, t.y, t.z]
            .get(i)
            .copied()
            .unwrap_or(f64::NAN)
    })
}

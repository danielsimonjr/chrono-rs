use super::{geometry::DATA, WORLD};
use crate::{
    fluid::{Fluid, Integrator, Shifting, StepLimits},
    fsi::Coupling,
    math::Vec3,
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

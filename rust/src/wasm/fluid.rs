use crate::sph::{Eos, Kernel};
use crate::{fluid::Fluid, math::Vec3};
use std::cell::RefCell;

thread_local! {
    static FLUID: RefCell<Option<Fluid>> = const {RefCell::new(None)};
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

#[no_mangle]
pub extern "C" fn fluid_step(dt: f64, euler: bool) -> bool {
    FLUID.with_borrow_mut(|f| {
        f.as_mut().is_some_and(|s| {
            if euler {
                s.step_euler(dt).is_ok()
            } else {
                s.step(dt).is_ok()
            }
        })
    })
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

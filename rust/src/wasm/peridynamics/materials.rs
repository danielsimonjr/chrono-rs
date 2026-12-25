//! Constructor values, moduli and scalar functions of the materials.
use super::{flag, view::write, MODEL};
use crate::peridynamics::{
    influence, volume_correction, LinearElastic, LinearLimits, Liquid, Material, NodeAttributes,
    Springs,
};

/// The constructor values: node volume (m³), horizon, collision radius,
/// volume size (m), mass (kg) and the flags is_requiring_bonds, is_boundary,
/// is_fluid and is_colliding; bond-based young (Pa), damping (s) and stretch
/// limit; linear elastic young (Pa), Poisson's ratio, bulk damping (Pa s/m)
/// and stretch limit; liquid density (kg/m³), viscosity (Pa s) and pressure
/// stiffness (m²/s²); springs stiffness (N/m), damping (N s/m) and the
/// stretch limit of the breakable ones. Returns the count.
#[no_mangle]
pub extern "C" fn peri_defaults() -> i32 {
    let node = NodeAttributes::default();
    let brittle = Material::default();
    let (linear, limits) = (LinearElastic::default(), LinearLimits::default());
    let liquid = Liquid::default();
    let springs = Springs::breakable();
    let bit = |on: bool| f64::from(u8::from(on));
    let values = [
        node.volume,
        node.horizon,
        node.collision_radius,
        node.volume_size,
        node.mass,
        bit(node.is_requiring_bonds),
        bit(node.is_boundary),
        bit(node.is_fluid),
        bit(node.is_colliding),
        brittle.young,
        brittle.damping,
        brittle.max_stretch,
        linear.young,
        linear.poisson,
        limits.bulk_damping,
        limits.max_stretch,
        liquid.density,
        liquid.viscosity,
        liquid.pressure_stiffness,
        springs.stiffness,
        springs.damping,
        springs.max_stretch.unwrap_or(-1.),
    ];
    write(values.len(), values.into_iter())
}

/// Young's modulus (Pa), Poisson's ratio, bulk and shear modulus (Pa) of two
/// of them by `kind`: 0 the bulk modulus `a` alone (Poisson's ratio 1/4),
/// 1 young and poisson, 2 young and shear, 3 bulk and shear. Returns 4, or
/// -1 for invalid moduli.
#[no_mangle]
pub extern "C" fn peri_moduli(kind: u32, a: f64, b: f64) -> i32 {
    let law = match kind {
        0 => Material::from_bulk(a, 1.).map(|m| LinearElastic {
            young: m.young,
            density: 1.,
            poisson: 0.25,
        }),
        1 => Ok(LinearElastic {
            young: a,
            density: 1.,
            poisson: b,
        }),
        2 => LinearElastic::from_shear(a, 1., b),
        3 => LinearElastic::from_moduli(a, b, 1.),
        _ => return -1,
    };
    match law.and_then(|l| Ok((l, l.moduli()?))) {
        Ok((l, (bulk, shear))) => write(4, [l.young, l.poisson, bulk, shear].into_iter()),
        Err(_) => -1,
    }
}

/// [volume_correction] of lengths in m, NaN for invalid input.
#[no_mangle]
pub extern "C" fn peri_volume_correction(distance: f64, horizon: f64, volume_size: f64) -> f64 {
    volume_correction(distance, horizon, volume_size).unwrap_or(f64::NAN)
}

/// [influence] of lengths in m, NaN for invalid input.
#[no_mangle]
pub extern "C" fn peri_influence(rest: f64, horizon: f64) -> f64 {
    influence(rest, horizon).unwrap_or(f64::NAN)
}

/// [crate::peridynamics::System::set_linear_limits]. Returns 0, or -1 with
/// the network unchanged.
#[no_mangle]
pub extern "C" fn peri_linear_limits(
    part: u32,
    bulk_damping: f64,
    max_stretch: f64,
    compiled_quirks: i32,
) -> i32 {
    MODEL.with_borrow_mut(|slot| {
        let (Some(model), Some(compiled_quirks)) = (slot, flag(compiled_quirks.into())) else {
            return -1;
        };
        let limits = LinearLimits {
            bulk_damping,
            max_stretch,
            compiled_quirks,
        };
        model
            .set_linear_limits(part as usize, limits)
            .map_or(-1, |()| 0)
    })
}

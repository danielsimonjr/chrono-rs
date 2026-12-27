//! `CheckSPHParameters`, `SetContainerDim` and `AddBoxSPH` of `ChFsiFluidSystemSPH` (`sph::check`,
//! `sph::run::System::add_box_sph`).
use super::{
    geometry::{index, DATA},
    mesh_io::text,
    sph::publish,
    sph_run,
};
use crate::{
    math::Vec3,
    sph::{
        boundary::Problem,
        check::{container_domain, Checked},
        crm::{Rheology, Viscosity},
        problem::ParticleProperties,
        run::System,
        shifting::Method,
        Kernel,
    },
};

/// Numbers of the input block of [sph_check].
const VALUES: usize = 24;

fn checked(v: &[f64]) -> Option<Checked> {
    let v: &[f64; VALUES] = v.try_into().ok()?;
    if !v.iter().all(|x| x.is_finite()) {
        return None;
    }
    let pick = |x: f64, n: usize| index(x).filter(|&i| i < n);
    let on = |x: f64| pick(x, 2).map(|i| i == 1);
    let p = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
    Some(Checked {
        problem: [Problem::Cfd, Problem::Crm][pick(v[0], 2)?],
        implicit: on(v[1])?,
        non_newtonian: on(v[2])?,
        viscosity: [
            Viscosity::Laminar,
            Viscosity::ArtificialUnilateral,
            Viscosity::ArtificialBilateral,
        ][pick(v[3], 3)?],
        mu0: v[4],
        rheology: [Rheology::MuOfI, Rheology::Mcc][pick(v[5], 2)?],
        mcc: [v[6], v[7], v[8], v[9]],
        domain: (p(10), p(13)),
        h: v[16],
        d0_multiplier: v[17],
        kernel: [
            Kernel::Quadratic,
            Kernel::CubicSpline,
            Kernel::QuinticSpline,
            Kernel::Wendland,
        ][pick(v[18], 4)?],
        num_bce_layers: u32::try_from(index(v[19])?).ok()?,
        shifting_method: match pick(v[20], 6)? {
            0 => None,
            m => Some(
                [
                    Method::Ppst,
                    Method::Xsph,
                    Method::PpstXsph,
                    Method::Diffusion,
                    Method::DiffusionXsph,
                ][m - 1],
            ),
        },
        shifting: [v[21], v[22], v[23]],
    })
}

/// The warnings in the byte buffer with a NUL byte after each and their length, or the message of the
/// exception with its negative length.
fn answer(result: Result<Vec<String>, String>) -> i32 {
    match result {
        Ok(warnings) => text(warnings.iter().map(|w| format!("{w}\0")).collect()),
        Err(message) => -text(message),
    }
}

/// `CheckSPHParameters` of the input block (`mesh_values`): problem (0 CFD, 1 CRM), implicit and
/// non-Newtonian flags, viscosity method (0 laminar, 1 unilateral, 2 bilateral), laminar viscosity (Pa s),
/// rheology (0 mu(I), 1 Cam-Clay), M, kappa, lambda and v_lambda, the minimum and maximum corner of the domain
/// (m), the kernel length (m) and its ratio to the spacing, the kernel (0..3), the boundary layers, the shifting
/// method (0 none, 1 PPST, 2 XSPH, 3 PPST_XSPH, 4 DIFFUSION, 5 DIFFUSION_XSPH), its XSPH coefficient, push and
/// pull. Gives the text of [answer], or -1 for another block.
#[no_mangle]
pub extern "C" fn sph_check() -> i32 {
    DATA.with_borrow(|d| checked(d))
        .map_or(-1, |c| answer(c.check()))
}

/// [sph_check] of the SPH system of the instance with its own number of boundary layers, or -1 without one.
#[no_mangle]
pub extern "C" fn sph_run_check() -> i32 {
    sph_run::run_mut(|s| s.check_parameters()).map_or(-1, answer)
}

/// Publish the corners (m) of the default domain of a container of the size `(x, y, z)` (m) with the
/// kernel length `h` (m): `SetContainerDim` and `Initialize`. Returns 6, or -1 for a refused size.
#[no_mangle]
pub extern "C" fn sph_container_domain(x: f64, y: f64, z: f64, h: f64) -> i32 {
    container_domain(Vec3::new(x, y, z), h).map_or(-1, |(a, b)| {
        publish(vec![a.x, a.y, a.z, b.x, b.y, b.z]) as i32
    })
}

/// `AddBoxSPH` in the SPH system of the instance: the input block (`mesh_values`) is the center and the half
/// dimensions of the box (m), the depth-pressure flag with its zero height (m) and the initial velocity (m/s); the
/// other properties are those of the system. Returns the number of particles added, or -1, unchanged, without a
/// system, after its first step or for refused input.
#[no_mangle]
pub extern "C" fn sph_run_add_box() -> i32 {
    let input = DATA.with_borrow(|d| <[f64; 11]>::try_from(d.as_slice()).ok());
    let Some(v) = input.filter(|v| v.iter().all(|x| x.is_finite())) else {
        return -1;
    };
    let p = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
    let add = |s: &mut System| {
        let c = *s.config();
        let mcc = c.problem == Problem::Crm && c.granular.rheology == Rheology::Mcc;
        let props = ParticleProperties {
            density: c.rho0,
            viscosity: c.mu0,
            sound_speed: c.sound_speed,
            gravity: c.gravity,
            zero_height: (v[6] != 0.).then_some(v[7]),
            velocity: Some(p(8)),
            mcc_spacing: mcc.then_some(c.d0),
            base_pressure: c.base_pressure,
        };
        s.add_box_sph(p(0), p(3), &props)
    };
    sph_run::run_mut(add).flatten().map_or(-1, |n| n as i32)
}

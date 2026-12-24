use super::geometry::DATA;
use crate::slew::SlewingBeam;

#[no_mangle]
pub extern "C" fn slewing_beam(
    elements: usize,
    length: f64,
    axial_rigidity: f64,
    bending_rigidity: f64,
    mass_per_length: f64,
    inertia_per_length: f64,
    damping: f64,
    hub_inertia: f64,
    spinup: f64,
    speed: f64,
    dt: f64,
    steps: usize,
) -> usize {
    let beam = SlewingBeam {
        elements,
        length,
        axial_rigidity,
        bending_rigidity,
        mass_per_length,
        inertia_per_length,
        damping,
        hub_inertia,
        spinup,
        speed,
    };
    let Some(samples) = beam.simulate(dt, steps) else {
        return 0;
    };
    DATA.with_borrow_mut(|d| {
        d.clear();
        if d.try_reserve_exact(6 * samples.len()).is_err() {
            return 0;
        }
        for s in samples {
            d.extend([
                s.time,
                s.hub_angle,
                s.axial,
                s.transverse,
                s.rotation,
                s.torque,
            ]);
        }
        d.len()
    })
}

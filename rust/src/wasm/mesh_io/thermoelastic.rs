use super::{text, Vec3, DATA, MODEL};
use crate::thermoelastic::{Loads, Material, State};

#[no_mangle]
pub extern "C" fn mesh_thermoelastic(
    density: f64,
    young: f64,
    poisson: f64,
    expansion: f64,
    reference_temperature: f64,
    conductivity: f64,
    specific_heat: f64,
    dt: f64,
    tolerance: f64,
    max_iterations: usize,
) -> i32 {
    let material = Material {
        density,
        young,
        poisson,
        expansion,
        reference_temperature,
        conductivity,
        specific_heat,
    };
    MODEL.with_borrow(|mesh| {
        DATA.with_borrow_mut(|data| {
            let n = mesh.points.len();
            if !(4..=4096).contains(&n)
                || !(1..=16384).contains(&mesh.tetrahedra.len())
                || data.len() != 14 * n
                || !data.iter().all(|x| x.is_finite())
                || !(1..=256).contains(&max_iterations)
            {
                return -text("invalid thermoelastic input or mesh size".into());
            }
            let mut state = State {
                temperature: Vec::with_capacity(n),
                displacement: Vec::with_capacity(n),
                velocity: Vec::with_capacity(n),
            };
            let mut fixed = Vec::with_capacity(n);
            let mut prescribed = Vec::with_capacity(n);
            let mut heat = Vec::with_capacity(n);
            let mut forces = Vec::with_capacity(n);
            for &[t, dx, dy, dz, vx, vy, vz, clamp, set, value, q, fx, fy, fz] in
                data.as_chunks::<14>().0
            {
                if !matches!(clamp, 0. | 1.) || !matches!(set, 0. | 1.) {
                    return -text("invalid thermoelastic boundary flags".into());
                }
                state.temperature.push(t);
                state.displacement.push(Vec3::new(dx, dy, dz));
                state.velocity.push(Vec3::new(vx, vy, vz));
                fixed.push(clamp == 1.);
                prescribed.push((set == 1.).then_some(value));
                heat.push(q);
                forces.push(Vec3::new(fx, fy, fz));
            }
            let loads = Loads {
                fixed: &fixed,
                prescribed: &prescribed,
                heat: &heat,
                forces: &forces,
            };
            match material.step(mesh, &state, loads, dt, tolerance, max_iterations) {
                Ok(r) => {
                    data.clear();
                    data.push(r.iterations as f64);
                    data.extend(r.state.temperature);
                    data.extend(r.heat_reactions);
                    for v in r
                        .state
                        .displacement
                        .into_iter()
                        .chain(r.state.velocity)
                        .chain(r.reactions)
                        .chain(r.flux)
                    {
                        data.extend([v.x, v.y, v.z]);
                    }
                    data.extend(r.stress.into_iter().flatten());
                    data.len() as i32
                }
                Err(e) => -text(format!("thermoelastic step failed: {e:?}")),
            }
        })
    })
}

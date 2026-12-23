//! Current-neighborhood liquid forces based on ChMatterPeriLiquid.
use super::*;
use std::f64::consts::PI;

pub(super) fn evaluate(model: &System, law: &Liquid, horizon: f64) -> Result<Response, Error> {
    let nodes = &model.nodes;
    let positions: Vec<_> = nodes.iter().map(|node| node.position).collect();
    let mut grid = NeighborGrid::default();
    let pairs = grid
        .search(&positions, horizon, false, PAIR_LIMIT)
        .ok_or(Error::NumericalFailure)?;
    if law.compiled_quirks {
        return compiled(nodes, &positions, pairs, law, horizon);
    }

    // Write poly6 as W(0) * (1 - (r/h)^2)^3. Node volume remains
    // the reference volume, so its mass stays fixed throughout the flow.
    let h3 = horizon.powi(3);
    let w0 = (315. / (64. * PI)) / h3;
    let mass = |i: usize| nodes[i].volume * law.density;
    let mut liquid: Vec<_> = (0..nodes.len())
        .map(|i| LiquidState {
            density: mass(i) * w0,
            pressure: 0.,
            volume: 0.,
        })
        .collect();
    for &(i, j) in pairs {
        let r = (positions[j] - positions[i]).norm();
        if r == 0. || !r.is_finite() {
            return Err(Error::NumericalFailure);
        }
        let weight = w0 * (1. - (r / horizon).powi(2)).powi(3);
        liquid[i].density += mass(j) * weight;
        liquid[j].density += mass(i) * weight;
    }
    for (i, state) in liquid.iter_mut().enumerate() {
        state.pressure = law.pressure_stiffness * (state.density - law.density);
        state.volume = mass(i) / state.density;
        if !state.density.is_finite()
            || state.density <= 0.
            || !state.pressure.is_finite()
            || !state.volume.is_finite()
            || state.volume <= 0.
        {
            return Err(Error::NumericalFailure);
        }
    }

    let mut forces = vec![Vec3::ZERO; nodes.len()];
    for &(i, j) in pairs {
        let delta = positions[j] - positions[i];
        let r = delta.norm();
        let gap = horizon - r;
        let pressure = 0.5 * liquid[i].pressure + 0.5 * liquid[j].pressure;
        let viscous = (nodes[j].velocity - nodes[i].velocity) * law.viscosity;
        // Scale both current volumes by h^3 to avoid forming h^6.
        let scale = (liquid[i].volume / h3) * (liquid[j].volume / h3) * (45. / PI) * gap;
        let force = (viscous - (delta / r) * (gap * pressure)) * scale;
        forces[i] += force;
        forces[j] -= force;
    }
    if forces.iter().any(|f| !f.is_finite()) {
        return Err(Error::NumericalFailure);
    }
    Ok(Response {
        forces,
        liquid,
        fields: Vec::new(),
        fractures: Vec::new(),
        breaks: Vec::new(),
        elastic_energy: 0.,
    })
}

/// ChMatterPeriLiquid::ComputeForces term by term, with the C++ kernels.
/// Each pair runs with the lower index as node A.
fn compiled(
    nodes: &[Node],
    positions: &[Vec3],
    pairs: &[(usize, usize)],
    law: &Liquid,
    h: f64,
) -> Result<Response, Error> {
    let poly6 = 315.0 / (64.0 * PI * h.powi(9));
    let spiky = 45.0 / (PI * h.powi(6));
    let mass = |i: usize| nodes[i].volume * law.density;
    let mut liquid = vec![LiquidState::default(); nodes.len()];
    for &(i, j) in pairs {
        let r = (positions[j] - positions[i]).norm();
        if r == 0. || !r.is_finite() {
            return Err(Error::NumericalFailure);
        }
        if r < h {
            let w = poly6 * (h * h - r * r).powi(3);
            liquid[i].density += mass(i) * w;
            liquid[j].density += mass(j) * w;
        }
    }
    for (i, state) in liquid.iter_mut().enumerate() {
        state.volume = if state.density != 0. {
            mass(i) / state.density
        } else {
            0.
        };
        state.pressure = law.pressure_stiffness * (state.density - law.density);
    }
    let mut forces = vec![Vec3::ZERO; nodes.len()];
    for &(i, j) in pairs {
        let (a, b) = (i.min(j), i.max(j));
        let r_ba = positions[b] - positions[a];
        let r = r_ba.norm();
        if r >= h {
            continue;
        }
        let (va, vb) = (liquid[a].volume, liquid[b].volume);
        let gradient = r_ba * (-spiky * (h - r).powi(2));
        let average = 0.5 * (liquid[a].pressure + liquid[b].pressure);
        let pressure = gradient * va * average * vb;
        forces[a] += pressure / va;
        forces[b] -= pressure / vb;
        let w = spiky * (h - r);
        let viscous = (nodes[a].velocity - nodes[b].velocity) * (va * law.viscosity * va * w);
        forces[a] += viscous / va;
        forces[b] -= viscous / vb;
    }
    if liquid
        .iter()
        .any(|l| !l.density.is_finite() || !l.pressure.is_finite())
        || forces.iter().any(|f| !f.is_finite())
    {
        return Err(Error::NumericalFailure);
    }
    Ok(Response {
        forces,
        liquid,
        fields: Vec::new(),
        fractures: Vec::new(),
        breaks: Vec::new(),
        elastic_energy: 0.,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pair() -> (System, Liquid) {
        let law = Liquid {
            compiled_quirks: false,
            density: 2.,
            viscosity: 3.,
            pressure_stiffness: 4.,
        };
        let nodes = [4., 8.]
            .into_iter()
            .enumerate()
            .map(|(i, volume)| Node {
                position: Vec3::X * (2. * i as f64),
                velocity: Vec3::Y * (2. * i as f64),
                volume,
                fixed: false,
                boundary: false,
            })
            .collect();
        let model = System::new_liquid(nodes, law, 2., Vec3::ZERO).unwrap();
        (model, law)
    }

    #[test]
    fn moving_unequal_masses_change_density_and_exchange_momentum() {
        let (mut model, law) = pair();
        let outside = evaluate(&model, &law, 2.).unwrap();
        let kernel = |r: f64| 315. * (4. - r * r).powi(3) / (64. * PI * 512.);
        assert_eq!(outside.forces, [Vec3::ZERO; 2]);
        assert!((outside.liquid[0].density - 8. * kernel(0.)).abs() < 1e-14);
        assert!((outside.liquid[1].density - 16. * kernel(0.)).abs() < 1e-14);
        assert!(model.bonds.is_empty());

        model.nodes[1].position.x = 0.5;
        let response = evaluate(&model, &law, 2.).unwrap();
        let a = 8. * kernel(0.) + 16. * kernel(0.5);
        let b = 16. * kernel(0.) + 8. * kernel(0.5);
        let va = 8. / a;
        let vb = 16. / b;
        assert!((response.liquid[0].density - a).abs() < 1e-14);
        assert!((response.liquid[1].volume - vb).abs() < 1e-14);
        let p = 4. * ((a + b) / 2. - 2.);
        let scale = va * vb * 45. / (PI * 64.);
        let expected = Vec3::new(-2.25 * p, 1.5 * 6., 0.) * scale;
        assert!((response.forces[0] - expected).norm() < 1e-12);
        assert_eq!(response.forces[0], -response.forces[1]);
        assert!(response.forces[1].dot(model.nodes[1].velocity) < 0.);
    }

    #[test]
    fn rejects_coincident_particles_and_overflow() {
        let (mut model, mut law) = pair();
        model.nodes[1].position = Vec3::ZERO;
        assert!(matches!(
            evaluate(&model, &law, 2.),
            Err(Error::NumericalFailure)
        ));
        model.nodes[1].position = Vec3::X;
        law.viscosity = f64::MAX;
        assert!(matches!(
            evaluate(&model, &law, 2.),
            Err(Error::NumericalFailure)
        ));
    }
}

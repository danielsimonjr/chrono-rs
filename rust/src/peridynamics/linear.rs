//! Ordinary state-based elasticity from ChMatterPeriLinearElastic::ComputeForces.
use super::*;
use std::f64::consts::PI;

pub(super) fn evaluate(
    model: &System,
    law: &LinearLaw,
    record: &mut impl FnMut(usize, f64),
) -> Result<Response, Error> {
    let mut forces = vec![Vec3::ZERO; model.nodes.len()];
    let mut fields = vec![LinearState::default(); model.nodes.len()];
    let mut breaks = Vec::new();
    let elastic_energy = group(
        model,
        [law.bulk, law.shear],
        law.horizon,
        model.linear_limits(0).unwrap_or_default(),
        &model.bonds,
        0,
        &mut forces,
        &mut fields,
        &mut breaks,
        record,
    )?;
    Ok(Response {
        liquid: Vec::new(),
        forces,
        fractures: breaks.clone(),
        breaks,
        elastic_energy,
        fields,
    })
}

/// Weight of a neighbor of volume `volume` at rest length `rest` (m) in the
/// weighted volume m: the influence horizon/rest times rest² times the
/// volume, as ChMatterPeriLinearElastic::ComputeForces accumulates it.
pub(super) fn weight(horizon: f64, rest: f64, volume: f64) -> f64 {
    horizon * rest * volume
}

/// ChMatterPeriLinearElastic::ComputeForces of one matter with bulk and
/// shear moduli (Pa) and horizon (m) on its bonds: the weighted volume and
/// dilatation of each node of `fields` (zero on entry) come from these bonds
/// alone, whose global indices start at `start`, forces add to `forces`, and
/// the elastic energy (J) is returned. A bond beyond the stretch limit still
/// counts and is listed in `breaks`.
#[allow(clippy::too_many_arguments)]
pub(super) fn group(
    model: &System,
    [bulk, shear]: [f64; 2],
    horizon: f64,
    limits: LinearLimits,
    bonds: &[Bond],
    start: usize,
    forces: &mut [Vec3],
    fields: &mut [LinearState],
    breaks: &mut Vec<usize>,
    record: &mut impl FnMut(usize, f64),
) -> Result<f64, Error> {
    let nodes = &model.nodes;
    // The horizon of node A, the lower index, with node horizons.
    let reach = |bond: &Bond| {
        model
            .horizons
            .as_ref()
            .map_or(horizon, |h| h[bond.a.min(bond.b)])
    };
    let mut members = vec![false; nodes.len()];
    for bond in bonds.iter().filter(|b| !b.broken) {
        for (i, j) in [(bond.a, bond.b), (bond.b, bond.a)] {
            fields[i].weighted_volume += weight(reach(bond), bond.rest, nodes[j].volume);
            members[i] = true;
        }
    }
    // The influence function is horizon/rest inside the reference family.
    // Consequently omega * rest is constant across all bonds.
    for bond in bonds.iter().filter(|b| !b.broken) {
        let a = &nodes[bond.a];
        let b = &nodes[bond.b];
        let length = (b.position - a.position).norm();
        if length == 0. || !length.is_finite() {
            return Err(Error::NumericalFailure);
        }
        let weighted_extension = reach(bond) * (length - bond.rest);
        fields[bond.a].dilatation += weighted_extension * b.volume;
        fields[bond.b].dilatation += weighted_extension * a.volume;
    }
    for (field, _) in fields.iter_mut().zip(&members).filter(|(_, m)| **m) {
        if field.weighted_volume > 0. {
            field.dilatation = 3. * field.dilatation / field.weighted_volume;
        }
        field.elastic_energy = 0.25 * bulk * field.dilatation * field.dilatation;
    }
    for (offset, bond) in bonds.iter().enumerate().filter(|(_, b)| !b.broken) {
        let a = &nodes[bond.a];
        let b = &nodes[bond.b];
        let delta = b.position - a.position;
        let length = delta.norm();
        let extension = length - bond.rest;
        let horizon = reach(bond);
        let omega = horizon / bond.rest;
        // Accumulate shear energy density at each endpoint. Both terms in
        // the energy have the same half-weight as Chrono's averaged traction.
        let traction = |field: &mut LinearState, neighbor_volume: f64| {
            let theta = field.dilatation;
            let dev = extension - theta * bond.rest / 3.;
            let shear = 15. * shear * dev * omega / field.weighted_volume;
            field.elastic_energy += 0.25 * shear * dev * neighbor_volume;
            3. * bulk * theta * horizon / field.weighted_volume + shear
        };
        let ta = traction(&mut fields[bond.a], b.volume);
        let tb = traction(&mut fields[bond.b], a.volume);
        let mut density = 0.5 * ta + 0.5 * tb;
        if !limits.compiled_quirks {
            if limits.bulk_damping > 0. {
                let speed = (delta / length).dot(b.velocity - a.velocity);
                let h2 = horizon * horizon;
                density += 0.5 * (18. * limits.bulk_damping / (PI * h2 * h2)) * speed;
            }
            if extension / bond.rest > limits.max_stretch {
                breaks.push(start + offset);
            }
        }
        let tension = density * a.volume * b.volume;
        record(start + offset, tension);
        let force = (delta / length) * tension;
        forces[bond.a] += force;
        forces[bond.b] -= force;
    }
    let mut elastic_energy = 0.;
    for ((field, node), _) in fields
        .iter_mut()
        .zip(nodes)
        .zip(&members)
        .filter(|(_, m)| **m)
    {
        field.elastic_energy *= node.volume;
        elastic_energy += field.elastic_energy;
    }
    if !elastic_energy.is_finite() || forces.iter().any(|f| !f.is_finite()) {
        return Err(Error::NumericalFailure);
    }
    Ok(elastic_energy)
}

/// [group] of part `k` of a composite system, with its fields per node.
pub(super) fn part(
    model: &System,
    k: usize,
    forces: &mut [Vec3],
    breaks: &mut Vec<usize>,
    record: &mut impl FnMut(usize, f64),
) -> Result<(f64, Vec<LinearState>), Error> {
    let part = model.parts().get(k).ok_or(Error::InvalidInput)?;
    let Matter::Linear(law) = part.matter else {
        return Err(Error::InvalidInput);
    };
    let (bulk, shear) = LinearElastic { density: 1., ..law }.moduli()?;
    let start = model.bonds.partition_point(|b| b.material < k);
    let end = model.bonds.partition_point(|b| b.material <= k);
    let mut fields = vec![LinearState::default(); model.nodes.len()];
    let energy = group(
        model,
        [bulk, shear],
        part.horizon.unwrap_or(model.horizon),
        model.linear_limits(k).unwrap_or_default(),
        &model.bonds[start..end],
        start,
        forces,
        &mut fields,
        breaks,
        record,
    )?;
    Ok((energy, fields))
}

impl System {
    /// Weighted volume, dilatation and energy of each node in the linear
    /// elastic part `part` (0 for a system of one law), zero for a node
    /// without a bond of the part. Rejected for another kind of part.
    pub fn linear_states(&self, part: usize) -> Result<Vec<LinearState>, Error> {
        match &self.law {
            Law::Linear(_) if part == 0 => Ok(self.response.fields.clone()),
            Law::Composite(..) => {
                let mut unused = vec![Vec3::ZERO; self.nodes.len()];
                Ok(self::part(self, part, &mut unused, &mut Vec::new(), &mut |_, _| {})?.1)
            }
            _ => Err(Error::InvalidInput),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn evaluate(model: &System, law: &LinearLaw) -> Result<Response, Error> {
        super::evaluate(model, law, &mut |_, _| {})
    }

    fn chain() -> (System, LinearLaw) {
        let nodes = [0., 1., 2., 5.]
            .into_iter()
            .map(|x| Node {
                position: Vec3::X * x,
                velocity: Vec3::X * x,
                volume: 1.,
                fixed: false,
                boundary: false,
            })
            .collect();
        let material = Material {
            young: 10.,
            density: 1.,
            damping: 1.,
            max_stretch: 0.01,
        };
        let model = System::new(nodes, material, 1.5, Vec3::ZERO).unwrap();
        let law = LinearLaw {
            density: 1.,
            bulk: 8.,
            shear: 4.,
            horizon: 1.5,
            weighted_volume: vec![1.5, 3., 1.5, 0.],
        };
        (model, law)
    }

    #[test]
    fn uniform_expansion_has_only_bulk_energy() {
        let (mut model, law) = chain();
        model.nodes[1].position.x = 1.25;
        model.nodes[2].position.x = 2.5;
        let response = evaluate(&model, &law).unwrap();
        for field in &response.fields[..3] {
            assert_eq!(field.dilatation, 0.75);
            assert_eq!(field.elastic_energy, 1.125);
        }
        assert_eq!(response.fields[3].dilatation, 0.);
        assert_eq!(response.fields[3].elastic_energy, 0.);
        assert_eq!(response.elastic_energy, 3.375);
        assert_eq!(
            response.forces,
            [Vec3::X * 13.5, Vec3::ZERO, Vec3::X * -13.5, Vec3::ZERO]
        );
        assert!(response.fractures.is_empty() && response.breaks.is_empty());
    }

    #[test]
    fn opposite_extensions_induce_deviatoric_energy_at_center() {
        let (mut model, law) = chain();
        model.nodes[1].position.x = 1.25;
        let response = evaluate(&model, &law).unwrap();
        assert_eq!(response.fields[1].dilatation, 0.);
        assert_eq!(response.fields[1].elastic_energy, 15. / 16.);
        assert_eq!(response.elastic_energy, 3.1875);
        assert_eq!(response.forces[1], Vec3::X * -25.5);
        for invalid in [0., f64::INFINITY, f64::NAN] {
            model.nodes[1].position.x = invalid;
            assert!(matches!(
                evaluate(&model, &law),
                Err(Error::NumericalFailure)
            ));
        }
    }

    #[test]
    fn heterogeneous_bonds_follow_negative_energy_gradient() {
        let (mut model, mut law) = chain();
        model.nodes[0].volume = 3.;
        model.nodes[1].volume = 2.;
        model.nodes[1].position.y = 0.2;
        model.bonds[1].rest = 1.25;
        law.weighted_volume = vec![3., 1.5 * (3. + 1.25), 3.75, 0.];
        let force = evaluate(&model, &law).unwrap().forces[1];
        let mut energy = |y| {
            model.nodes[1].position.y = y;
            evaluate(&model, &law).unwrap().elastic_energy
        };
        let h = 1e-5;
        let gradient = (energy(0.2 + h) - energy(0.2 - h)) / (2. * h);
        assert!((gradient + force.y).abs() < 1e-7);
    }
}

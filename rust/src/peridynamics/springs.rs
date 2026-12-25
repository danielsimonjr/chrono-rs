//! Axial springs and dashpots following ChMatterPeriSprings.
use super::*;

pub(super) fn evaluate(
    model: &System,
    law: &Springs,
    record: &mut impl FnMut(usize, f64),
) -> Result<Response, Error> {
    let mut forces = vec![Vec3::ZERO; model.nodes.len()];
    let mut breaks = Vec::new();
    let mut elastic_energy = 0.;
    group(
        model,
        law,
        &model.bonds,
        0,
        &mut forces,
        &mut breaks,
        &mut elastic_energy,
        record,
    )?;
    if !elastic_energy.is_finite() || forces.iter().any(|f| !f.is_finite()) {
        return Err(Error::NumericalFailure);
    }
    Ok(Response {
        liquid: Vec::new(),
        forces,
        fields: Vec::new(),
        fractures: breaks.clone(),
        breaks,
        elastic_energy,
    })
}

/// The springs of one matter on its bonds, whose global indices start at
/// `start`: forces add to `forces`, and a spring beyond its stretch limit
/// is listed in `breaks`.
#[allow(clippy::too_many_arguments)]
pub(super) fn group(
    model: &System,
    law: &Springs,
    bonds: &[Bond],
    start: usize,
    forces: &mut [Vec3],
    breaks: &mut Vec<usize>,
    elastic_energy: &mut f64,
    record: &mut impl FnMut(usize, f64),
) -> Result<(), Error> {
    for (offset, bond) in bonds.iter().enumerate() {
        let index = start + offset;
        if bond.broken {
            continue;
        }
        let a = &model.nodes[bond.a];
        let b = &model.nodes[bond.b];
        let delta = b.position - a.position;
        let length = delta.norm();
        if length == 0. || !length.is_finite() {
            return Err(Error::NumericalFailure);
        }
        let extension = length - bond.rest;
        if model.compiled_quirks && law.max_stretch.is_some() {
            // ChMatterPeriSpringsBreakable::ComputeForces as compiled.
            let direction = delta / length;
            let speed = direction.dot(b.velocity - a.velocity);
            let tension = law.stiffness * extension + law.damping * speed;
            forces[bond.b] -= direction * (tension / b.volume);
            forces[bond.a] += direction * (tension / a.volume);
            let stretch = extension / bond.rest;
            if !stretch.is_finite() {
                return Err(Error::NumericalFailure);
            }
            if law.max_stretch.is_some_and(|limit| stretch > limit) {
                forces[bond.a] = Vec3::ZERO;
                forces[bond.b] = Vec3::ZERO;
                breaks.push(index);
            } else {
                record(index, tension);
                *elastic_energy += 0.5 * law.stiffness * extension * extension;
            }
            continue;
        }
        if let Some(limit) = law.max_stretch {
            let stretch = extension / bond.rest;
            if !stretch.is_finite() {
                return Err(Error::NumericalFailure);
            }
            if stretch > limit {
                // Discard only this spring. Other bonds may still load either end.
                breaks.push(index);
                continue;
            }
        }
        let direction = delta / length;
        let speed = direction.dot(b.velocity - a.velocity);
        let tension = law.stiffness * extension + law.damping * speed;
        record(index, tension);
        // Response stores nodal forces in newtons, including for breakable springs.
        let force = direction * tension;
        forces[bond.a] += force;
        forces[bond.b] -= force;
        *elastic_energy += 0.5 * law.stiffness * extension * extension;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn evaluate(model: &System, law: &Springs) -> Result<Response, Error> {
        super::evaluate(model, law, &mut |_, _| {})
    }

    fn chain(max_stretch: Option<f64>) -> (System, Springs) {
        let nodes = (0..3)
            .map(|i| Node {
                position: Vec3::X * i as f64,
                velocity: Vec3::ZERO,
                volume: (i + 1) as f64,
                fixed: false,
                boundary: false,
            })
            .collect();
        let law = Springs {
            density: 1.,
            stiffness: 16.,
            damping: 2.,
            max_stretch,
        };
        let model = System::new_springs(nodes, law, 1.1, Vec3::ZERO).unwrap();
        (model, law)
    }

    #[test]
    fn only_current_axial_speed_contributes_to_damping() {
        let (mut model, law) = chain(None);
        model.nodes[1].position = Vec3::Y * 0.75;
        model.nodes[2].position = Vec3::Y * 2.;
        model.nodes[1].velocity = Vec3::new(100., 0.5, 0.);
        let response = evaluate(&model, &law).unwrap();
        assert_eq!(
            response.forces,
            [-3. * Vec3::Y, 6. * Vec3::Y, -3. * Vec3::Y]
        );
        assert_eq!(response.elastic_energy, 1.);
        assert!(response.breaks.is_empty() && response.fractures.is_empty());
    }

    #[test]
    fn breaking_one_bond_preserves_neighbor_at_limit() {
        let (mut model, law) = chain(Some(0.125));
        model.nodes[1].position.x = 1.125;
        model.nodes[2].position.x = 2.375;
        let response = evaluate(&model, &law).unwrap();
        assert_eq!(response.breaks, [1]);
        assert_eq!(response.fractures, [1]);
        assert_eq!(response.forces, [2. * Vec3::X, -2. * Vec3::X, Vec3::ZERO]);
        assert_eq!(response.elastic_energy, 0.125);
        assert!(!model.bonds[1].broken);
        model.nodes[2].position.x = 1.125;
        assert!(matches!(
            evaluate(&model, &law),
            Err(Error::NumericalFailure)
        ));
        model.bonds[1].broken = true;
        let next = evaluate(&model, &law).unwrap();
        assert_eq!(next.forces, response.forces);
        assert!(next.breaks.is_empty() && next.fractures.is_empty());
    }
}

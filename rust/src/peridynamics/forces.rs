//! Bond forces following ChMatterPeriBB::ComputeForces.
use super::*;

pub(super) fn evaluate(model: &System) -> Result<Response, Error> {
    // A node's family includes itself. Every bond in this evaluation sees
    // the same intact neighborhood, including bonds about to break.
    let mut family: Vec<_> = model.nodes.iter().map(|node| node.volume).collect();
    for bond in &model.bonds {
        if !bond.broken {
            family[bond.a] += model.nodes[bond.b].volume;
            family[bond.b] += model.nodes[bond.a].volume;
        }
    }
    if family.iter().any(|v| !v.is_finite() || *v <= 0.) {
        return Err(Error::NumericalFailure);
    }
    let mut forces = vec![Vec3::ZERO; model.nodes.len()];
    let mut fractures = Vec::new();
    let mut elastic_energy = 0.;
    let material = &model.material;
    for (index, bond) in model.bonds.iter().enumerate() {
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
        let direction = delta / length;
        let extension = length - bond.rest;
        let stretch = extension / bond.rest;
        let speed = direction.dot(b.velocity - a.velocity);

        // Ganzenmueller's modified PMB model. With nu=1/4, 9 K = 6 E.
        // Combine the volume weights with the normalization before
        // multiplying by the modulus, avoiding the product Va * Vb.
        let weight =
            (a.volume / family[bond.a]) * b.volume + (b.volume / family[bond.b]) * a.volume;
        let stiffness = 6. * (material.young / bond.rest) * (weight / bond.rest);
        let tension = stiffness * (extension + material.damping * speed);
        if !stretch.is_finite() || !tension.is_finite() {
            return Err(Error::NumericalFailure);
        }
        let force = direction * tension;
        forces[bond.a] += force;
        forces[bond.b] -= force;
        elastic_energy += 0.5 * stiffness * extension * extension;
        if stretch > material.max_stretch {
            fractures.push(index);
        }
    }
    if !elastic_energy.is_finite() || forces.iter().any(|f| !f.is_finite()) {
        return Err(Error::NumericalFailure);
    }
    Ok(Response {
        forces,
        fractures,
        elastic_energy,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn chain() -> System {
        let nodes = (0..3)
            .map(|i| Node {
                position: Vec3::X * i as f64,
                velocity: Vec3::ZERO,
                volume: (i + 1) as f64,
                fixed: false,
                boundary: false,
            })
            .collect();
        let material = Material {
            young: 10.,
            density: 1.,
            damping: 0.2,
            max_stretch: 0.125,
        };
        System::new(nodes, material, 1.1, Vec3::ZERO).unwrap()
    }

    #[test]
    fn newly_fractured_bond_contributes_until_the_next_evaluation() {
        let mut model = chain();
        model.nodes[1].position.x = 1.25;
        model.nodes[2].position.x = 2.375;
        // Family volumes 3, 6, 5 give stiffnesses 60 and 132 N/m.
        // Only the first bond exceeds the threshold. Equality is intact.
        let response = evaluate(&model).unwrap();
        assert_eq!(response.fractures, [0]);
        assert_eq!(
            response.forces,
            [15. * Vec3::X, 1.5 * Vec3::X, -16.5 * Vec3::X]
        );
        assert_eq!(response.elastic_energy, 2.90625);
        assert!(!model.bonds[0].broken);
        model.bonds[0].broken = true;
        // Both remaining family volumes are 5, so the stiffness is 144.
        let next = evaluate(&model).unwrap();
        assert!(next.fractures.is_empty());
        assert_eq!(next.forces[0], Vec3::ZERO);
        assert!((next.forces[1] - 18. * Vec3::X).norm() < 1e-12);
        assert_eq!(next.forces[1], -next.forces[2]);
        assert!((next.elastic_energy - 1.125).abs() < 1e-12);
    }

    #[test]
    fn only_axial_speed_dissipates_and_compression_never_breaks() {
        let mut model = chain();
        model.bonds[1].broken = true;
        model.nodes[1].position = 0.5 * Vec3::Y;
        model.nodes[1].velocity = Vec3::new(30., -0.25, 7.);
        let response = evaluate(&model).unwrap();
        // k=80 N/m, extension=-0.5 m, damping speed contribution=-0.05 m.
        assert_eq!(response.forces, [-44. * Vec3::Y, 44. * Vec3::Y, Vec3::ZERO]);
        assert_eq!(response.elastic_energy, 10.);
        assert!(response.fractures.is_empty());
        model.nodes[1].position = Vec3::ZERO;
        assert!(matches!(evaluate(&model), Err(Error::NumericalFailure)));
        model.bonds[0].broken = true;
        assert_eq!(evaluate(&model).unwrap().forces, [Vec3::ZERO; 3]);
    }
}

//! Bond forces following ChMatterPeriBB and ChMatterPeriBBimplicit.
use super::*;
use std::borrow::Cow;

// Explicit forces and implicit compliance share the same normalization.
pub(super) fn family(model: &System) -> Result<Cow<'_, [f64]>, Error> {
    match &model.reference_family {
        Some(volumes) => Ok(Cow::Borrowed(volumes)),
        None => intact_volumes(model).map(Cow::Owned),
    }
}

pub(super) fn intact_volumes(model: &System) -> Result<Vec<f64>, Error> {
    // A node's family includes itself. Every bond in this evaluation sees
    // the same intact neighborhood, including bonds about to break.
    let mut family: Vec<_> = model.nodes.iter().map(|node| node.volume).collect();
    for bond in &model.bonds {
        if !bond.broken && !bond.fractured {
            family[bond.a] += model.nodes[bond.b].volume;
            family[bond.b] += model.nodes[bond.a].volume;
        }
    }
    if family.iter().any(|v| !v.is_finite() || *v <= 0.) {
        return Err(Error::NumericalFailure);
    }
    Ok(family)
}

pub(super) fn stiffness(model: &System, bond: &Bond, family: &[f64], young: f64) -> f64 {
    // Ganzenmueller's modified PMB model. With nu=1/4, 9 K = 6 E.
    // Combine the volume weights with the normalization before
    // multiplying by the modulus, avoiding the product Va * Vb.
    let a = model.nodes[bond.a].volume;
    let b = model.nodes[bond.b].volume;
    let weight = (a / family[bond.a]) * b + (b / family[bond.b]) * a;
    6. * (young / bond.rest) * (weight / bond.rest)
}

pub(super) fn evaluate(model: &System) -> Result<Response, Error> {
    let material = match &model.law {
        Law::Linear(law) => return linear::evaluate(model, law),
        Law::Springs(law) => return springs::evaluate(model, law),
        Law::Liquid(law, horizon) => return liquid::evaluate(model, law, *horizon),
        Law::Brittle(law) => law,
    };
    let family = family(model)?;
    let mut breaks = Vec::new();
    let mut forces = vec![Vec3::ZERO; model.nodes.len()];
    let mut fractures = Vec::new();
    let mut elastic_energy = 0.;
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

        if !stretch.is_finite() || !speed.is_finite() {
            return Err(Error::NumericalFailure);
        }
        let new_fracture = !bond.fractured && stretch > material.max_stretch;
        if new_fracture {
            fractures.push(index);
        }
        if let Some(options) = model.implicit {
            if stretch > options.break_stretch {
                breaks.push(index);
                continue;
            }
        } else if new_fracture {
            // Explicit bonds exert one final force in the breaking step.
            breaks.push(index);
        }
        let k = stiffness(model, bond, &family, material.young);
        let mut tension = k * (extension + material.damping * speed);
        if !tension.is_finite() {
            return Err(Error::NumericalFailure);
        }
        let mut elastic_extension = extension;
        if model.implicit.is_some() && (bond.fractured || new_fracture) {
            // Unilateral bonds cannot sustain tension or store tensile energy.
            tension = tension.min(0.);
            elastic_extension = extension.min(0.);
        }
        let force = direction * tension;
        forces[bond.a] += force;
        forces[bond.b] -= force;
        elastic_energy += 0.5 * k * elastic_extension * elastic_extension;
    }
    if !elastic_energy.is_finite() || forces.iter().any(|f| !f.is_finite()) {
        return Err(Error::NumericalFailure);
    }
    Ok(Response {
        liquid: Vec::new(),
        fields: Vec::new(),
        forces,
        fractures,
        breaks,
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
        assert_eq!(response.breaks, response.fractures);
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
    fn reference_volumes_keep_neighbor_energy_at_fixed_extension() {
        let mut model = chain();
        assert_eq!(model.normalization(), Normalization::Intact);
        let initial = model.clone();
        model.set_normalization(Normalization::Reference).unwrap();
        assert_eq!(model.normalization(), Normalization::Reference);
        model.set_normalization(Normalization::Intact).unwrap();
        assert_eq!(initial, model);
        model.set_normalization(Normalization::Reference).unwrap();
        model.nodes[2].position.x = 2.125;
        let before = evaluate(&model).unwrap();
        // Removing the unstretched bond 0–1 leaves the energy of 1–2
        // unchanged. Both normalization rules agree before the deletion.
        model.bonds[0].broken = true;
        model.bonds[0].fractured = true;
        let after = evaluate(&model).unwrap();
        assert_eq!(before, after);
        assert_eq!(after.elastic_energy, 0.5 * 132. * 0.125 * 0.125);
        assert!(matches!(family(&model), Ok(Cow::Borrowed(_))));
    }

    fn damaged_pair() -> System {
        let mut model = chain();
        model.implicit = Some(Implicit {
            break_stretch: 0.25,
            tolerance: 1e-10,
            max_iterations: 50,
        });
        model.bonds[1].broken = true;
        model
    }

    #[test]
    fn fracture_is_unilateral_and_excluded_from_later_family_volumes() {
        let mut model = damaged_pair();
        model.nodes[1].position.x = 1.25;
        let pending = evaluate(&model).unwrap();
        assert_eq!(pending.fractures, [0]);
        assert!(pending.breaks.is_empty());
        assert_eq!(pending.forces, [Vec3::ZERO; 3]);
        assert_eq!(pending.elastic_energy, 0.);
        assert_eq!(family(&model).unwrap().as_ref(), &[3., 3., 3.]);

        model.bonds[0].fractured = true;
        assert_eq!(family(&model).unwrap().as_ref(), &[1., 2., 3.]);
        model.nodes[1].position.x = 0.75;
        // The damaged pair uses its new family volumes, giving k=180.
        let closing = evaluate(&model).unwrap();
        assert_eq!(closing.forces, [-45. * Vec3::X, 45. * Vec3::X, Vec3::ZERO]);
        assert_eq!(closing.elastic_energy, 5.625);
        assert!(closing.fractures.is_empty());
        assert!(closing.breaks.is_empty());

        // Viscous unloading cannot pull the faces back together.
        model.nodes[1].velocity = 2. * Vec3::X;
        let unloading = evaluate(&model).unwrap();
        assert_eq!(unloading.forces, [Vec3::ZERO; 3]);
        assert_eq!(unloading.elastic_energy, 5.625);
    }

    #[test]
    fn pending_break_removes_even_a_compressive_damping_force() {
        let mut model = damaged_pair();
        model.nodes[1].position.x = 1.5;
        model.nodes[1].velocity = -4. * Vec3::X;
        for prior in [false, true] {
            model.bonds[0].fractured = prior;
            let response = evaluate(&model).unwrap();
            assert_eq!(response.breaks, [0]);
            assert_eq!(response.fractures.is_empty(), prior);
            assert_eq!(response.forces, [Vec3::ZERO; 3]);
            assert_eq!(response.elastic_energy, 0.);
        }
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

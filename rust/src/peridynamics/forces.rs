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
    intact_volumes_of(model, 0, &model.bonds)
}

/// Family volumes over the intact bonds of `part` (all bonds for one law).
pub(super) fn intact_volumes_of(
    model: &System,
    part: usize,
    bonds: &[Bond],
) -> Result<Vec<f64>, Error> {
    // A node's family includes itself. Every bond in this evaluation sees
    // the same intact neighborhood, including bonds about to break.
    let mut family: Vec<_> = model.nodes.iter().map(|node| node.volume).collect();
    for bond in bonds {
        if !bond.broken && !bond.fractured {
            family[bond.a] += model.nodes[bond.b].volume;
            family[bond.b] += model.nodes[bond.a].volume;
        }
    }
    for leak in model.leaks.iter().filter(|l| l.part == part) {
        family[leak.node] += leak.volume;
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
    evaluate_with(model, &mut |_, _| {})
}

/// [evaluate], reporting to `record` the index and the axial force (N,
/// positive in tension) of each bond that is not broken and stays so.
pub(super) fn evaluate_with(
    model: &System,
    record: &mut impl FnMut(usize, f64),
) -> Result<Response, Error> {
    match &model.law {
        Law::Linear(law) => linear::evaluate(model, law, record),
        Law::Springs(law) => springs::evaluate(model, law, record),
        Law::Liquid(law, horizon) => liquid::evaluate(model, law, *horizon),
        Law::Brittle(law) => brittle(model, law, record),
        Law::Composite(parts, _) => composite(model, parts, record),
    }
}

impl System {
    /// Force density of each bond in bond order: its axial force over the
    /// product of the two node volumes (N/m⁶, positive in tension) in the
    /// current state, zero for a bond that is broken or about to break. This
    /// is `F_density` of ChMatterPeriBB, `force_density_val` of
    /// ChMatterPeriBBimplicit and `F_per_bond` of ChMatterPeriLinearElastic,
    /// which the C++ holds from the start of the last step.
    /// `compiled_quirks` gives the compiled members: ChMatterPeriBBimplicit
    /// computes the value in a local variable and stores only zeros
    /// (ChMatterPeriBBimplicit.cpp:87, 111) and ChMatterPeriLinearElastic
    /// never writes it.
    pub fn force_densities(&self, compiled_quirks: bool) -> Result<Vec<f64>, Error> {
        let mut densities = vec![0.; self.bonds.len()];
        evaluate_with(self, &mut |i, tension| {
            let bond = &self.bonds[i];
            let silent = compiled_quirks
                && matches!(
                    self.matter_kind(bond.material),
                    Some(MatterKind::Implicit | MatterKind::Linear)
                );
            if !silent {
                let volumes = self.nodes[bond.a].volume * self.nodes[bond.b].volume;
                densities[i] = tension / volumes;
            }
        })?;
        if densities.iter().any(|d| !d.is_finite()) {
            return Err(Error::NumericalFailure);
        }
        Ok(densities)
    }
}

/// The matters of a composite system in part order, as
/// ChPeridynamics::IntLoadResidual_F calls their ComputeForces: each on its
/// own contiguous bonds (a liquid on its current neighbors), all adding to
/// the same node forces.
fn composite(
    model: &System,
    parts: &[Part],
    record: &mut impl FnMut(usize, f64),
) -> Result<Response, Error> {
    let n = model.nodes.len();
    let mut forces = vec![Vec3::ZERO; n];
    for leak in &model.leaks {
        forces[leak.node] = leak.force;
    }
    let mut fractures = Vec::new();
    let mut breaks = Vec::new();
    let mut elastic_energy = 0.;
    let mut liquid = Vec::new();
    for (k, part) in parts.iter().enumerate() {
        let start = model.bonds.partition_point(|b| b.material < k);
        let end = model.bonds.partition_point(|b| b.material <= k);
        let group = &model.bonds[start..end];
        let horizon = part.horizon.unwrap_or(model.horizon);
        match &part.matter {
            Matter::Brittle(material) => {
                let family = intact_volumes_of(model, k, group)?;
                brittle_group(
                    model,
                    material,
                    None,
                    &family,
                    group,
                    start,
                    &mut forces,
                    &mut fractures,
                    &mut breaks,
                    &mut elastic_energy,
                    record,
                )?;
            }
            Matter::Implicit {
                material,
                break_stretch,
            } => {
                // ChMatterPeriBBimplicit::ComputeForces only updates the
                // bond states: its bonds act as constraints of the step.
                let family = intact_volumes_of(model, k, group)?;
                let mut unused = vec![Vec3::ZERO; n];
                brittle_group(
                    model,
                    material,
                    Some(*break_stretch),
                    &family,
                    group,
                    start,
                    &mut unused,
                    &mut fractures,
                    &mut breaks,
                    &mut elastic_energy,
                    record,
                )?;
            }
            Matter::Linear(_) => {
                let first = breaks.len();
                elastic_energy += linear::part(model, k, &mut forces, &mut breaks, record)?.0;
                fractures.extend_from_slice(&breaks[first..]);
            }
            Matter::Springs(law) => {
                let first = breaks.len();
                springs::group(
                    model,
                    law,
                    group,
                    start,
                    &mut forces,
                    &mut breaks,
                    &mut elastic_energy,
                    record,
                )?;
                fractures.extend_from_slice(&breaks[first..]);
            }
            Matter::Liquid(law) => {
                if liquid.is_empty() {
                    liquid = vec![LiquidState::default(); n];
                }
                let mut members = part.nodes.clone();
                members.sort_unstable();
                liquid::group(model, law, horizon, &members, &mut forces, &mut liquid)?;
            }
        }
    }
    if !elastic_energy.is_finite() || forces.iter().any(|f| !f.is_finite()) {
        return Err(Error::NumericalFailure);
    }
    Ok(Response {
        liquid,
        fields: Vec::new(),
        forces,
        fractures,
        breaks,
        elastic_energy,
    })
}

/// ChMatterPeriBB::ComputeForces of a system of one law with [family],
/// which also honors [Normalization::Reference].
fn brittle(
    model: &System,
    material: &Material,
    record: &mut impl FnMut(usize, f64),
) -> Result<Response, Error> {
    let mut breaks = Vec::new();
    let mut forces = vec![Vec3::ZERO; model.nodes.len()];
    let mut fractures = Vec::new();
    let mut elastic_energy = 0.;
    let family = family(model)?;
    brittle_group(
        model,
        material,
        model.implicit.map(|o| o.break_stretch),
        &family,
        &model.bonds,
        0,
        &mut forces,
        &mut fractures,
        &mut breaks,
        &mut elastic_energy,
        record,
    )?;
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

/// The bonds of one bond-based matter, explicit or, with the break stretch
/// `implicit`, implicit (fractured bonds only push).
#[allow(clippy::too_many_arguments)]
fn brittle_group(
    model: &System,
    material: &Material,
    implicit: Option<f64>,
    family: &[f64],
    group: &[Bond],
    start: usize,
    forces: &mut [Vec3],
    fractures: &mut Vec<usize>,
    breaks: &mut Vec<usize>,
    elastic_energy: &mut f64,
    record: &mut impl FnMut(usize, f64),
) -> Result<(), Error> {
    for (offset, bond) in group.iter().enumerate() {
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
        if let Some(break_stretch) = implicit {
            if stretch > break_stretch {
                breaks.push(index);
                continue;
            }
        } else if new_fracture {
            // Explicit bonds exert one final force in the breaking step.
            breaks.push(index);
        }
        let k = stiffness(model, bond, family, material.young);
        let mut tension = k * (extension + material.damping * speed);
        if !tension.is_finite() {
            return Err(Error::NumericalFailure);
        }
        let mut elastic_extension = extension;
        if implicit.is_some() && (bond.fractured || new_fracture) {
            // Unilateral bonds cannot sustain tension or store tensile energy.
            tension = tension.min(0.);
            elastic_extension = extension.min(0.);
        }
        if implicit.is_some() || !new_fracture {
            record(index, tension);
        }
        let force = direction * tension;
        forces[bond.a] += force;
        forces[bond.b] -= force;
        *elastic_energy += 0.5 * k * elastic_extension * elastic_extension;
    }
    Ok(())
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

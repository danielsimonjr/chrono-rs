use super::DATA;
use crate::beam::{
    cosserat::{Axes, Damping, Inertia, Law, Material, Plasticity, Section, Simple},
    euler::Shape,
};
use crate::fea::sections::CosseratSection;
use std::cell::RefCell;

thread_local! {
    pub(super) static SECTION:RefCell<Option<Section>>=const{RefCell::new(None)};
    static BEAM_SECTION:RefCell<Option<CosseratSection>>=const{RefCell::new(None)};
}

fn parse_damping(law: &[f64]) -> Option<Damping> {
    match law {
        &[beta] => Some(Damping::Rayleigh(beta)),
        _ => Some(Damping::Linear(law.try_into().ok()?)),
    }
}

// Six axes values, elasticity parameters, then one Rayleigh coefficient
// or six diagonal damping coefficients in local section coordinates.
fn parse(kind: u32, data: &[f64]) -> Option<Section> {
    let (&[rotation, cy, cz, shear_rotation, sy, sz], rest) = data.split_first_chunk::<6>()?;
    let axes = Axes {
        rotation,
        centroid: [cy, cz],
        shear_rotation,
        shear_center: [sy, sz],
    };
    let n = match kind {
        0 => 3,
        1 => 4,
        2 => 6,
        3 => 36,
        4 => 8,
        5 => 0,
        _ => return None,
    };
    let (parameters, law) = rest.split_at_checked(n)?;
    let damping = parse_damping(law)?;
    match (kind, parameters) {
        (0, &[diameter, young, shear]) => {
            Section::solid(Shape::Circular { diameter }, young, shear, axes, damping)
        }
        (1, &[width_y, width_z, young, shear]) => Section::solid(
            Shape::Rectangular { width_y, width_z },
            young,
            shear,
            axes,
            damping,
        ),
        (2, p) => Section::principal(p.try_into().ok()?, axes, damping),
        (3, p) => Section::full(p.as_chunks::<6>().0.try_into().ok()?, axes, damping),
        (4, &[iyy, izz, j, shear, young, area, ks_y, ks_z]) => Section::simple(
            Simple::new(iyy, izz, j, shear, young, area, ks_y, ks_z),
            axes,
            damping,
        ),
        // The default of the generic laws: no axes, no damping.
        (5, []) if data[..6].iter().all(|&x| x == 0.) && law == [0.] => Some(Section::default()),
        _ => None,
    }
}

fn parse_mesh(shape: u32, nv: usize, nt: usize, nm: usize, data: &[f64]) -> Option<Section> {
    if nv > Section::MAX_MESH_ITEMS || nt > Section::MAX_MESH_ITEMS || nm > Section::MAX_MESH_ITEMS
    {
        return None;
    }
    let (mat, rest) = data.split_at_checked(nm * 2)?;
    let materials = mat
        .as_chunks::<2>()
        .0
        .iter()
        .map(|&[young, shear]| Material { young, shear })
        .collect::<Vec<_>>();
    if shape != 0 {
        if nv != 0 || nt != 0 || nm != 1 {
            return None;
        }
        let (shape, law) = match (shape, rest) {
            (1, &[diameter, ref law @ ..]) => (Shape::Circular { diameter }, law),
            (2, &[width_y, width_z, ref law @ ..]) => {
                (Shape::Rectangular { width_y, width_z }, law)
            }
            _ => return None,
        };
        return Section::mesh_solid(shape, materials[0], parse_damping(law)?);
    }
    let (vertices, rest) = rest.split_at_checked(nv * 2)?;
    let (indices, law) = rest.split_at_checked(nt * 3)?;
    let damping = parse_damping(law)?;
    if !indices
        .iter()
        .all(|&id| id >= 0. && id < nv as f64 && id.fract() == 0.)
    {
        return None;
    }
    let triangles = indices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|row| row.map(|id| id as usize))
        .collect::<Vec<_>>();
    Section::mesh(vertices.as_chunks::<2>().0, &triangles, &materials, damping)
}

#[no_mangle]
pub extern "C" fn cosserat_mesh(shape: u32, nv: usize, nt: usize, nm: usize) -> usize {
    install(|data| parse_mesh(shape, nv, nt, nm, data))
}

#[no_mangle]
pub extern "C" fn cosserat_section(kind: u32) -> usize {
    install(|data| parse(kind, data))
}

fn install(create: impl FnOnce(&[f64]) -> Option<Section>) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some(section) = create(data) else {
            return 0;
        };
        data.clear();
        for m in [section.stiffness(), section.damping(), section.transform()] {
            data.extend_from_slice(m.as_flattened());
        }
        write_law(data, &section);
        SECTION.with_borrow_mut(|slot| *slot = Some(section));
        data.len()
    })
}

// Stored inputs: law kind (0 simple, 1 rigidities, 2 matrix, 3 mesh), the
// eight simple values in C++ constructor order (zeros otherwise), six axes
// values, damping kind (0 Rayleigh, 1 linear) and six coefficients.
fn write_law(data: &mut Vec<f64>, section: &Section) {
    let (kind, simple) = match section.law() {
        Law::Simple(s) => (
            0.,
            [s.iyy, s.izz, s.j, s.shear, s.young, s.area, s.ks_y, s.ks_z],
        ),
        Law::Rigidities(_) => (1., [0.; 8]),
        Law::Matrix(_) => (2., [0.; 8]),
        Law::Mesh => (3., [0.; 8]),
    };
    data.push(kind);
    data.extend(simple);
    let a = section.axes();
    data.extend([
        a.rotation,
        a.centroid[0],
        a.centroid[1],
        a.shear_rotation,
        a.shear_center[0],
        a.shear_center[1],
    ]);
    match section.damping_law() {
        Damping::Rayleigh(beta) => data.extend([0., beta, 0., 0., 0., 0., 0.]),
        Damping::Linear(d) => {
            data.push(1.);
            data.extend(d);
        }
    }
}

/// `ChElasticityCosseratSimple` operations on the eight values in C++
/// constructor order: 0 the default (no input), 1 `SetAsRectangularSection`
/// [width_y, width_z], 2 `SetAsCircularSection` [diameter], 3
/// `SetShearModulusFromPoisson` [ratio]. Returns the eight values; 0 when
/// rejected.
#[no_mangle]
pub extern "C" fn cosserat_simple(op: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        let law = if op == 0 {
            data.is_empty().then(Simple::default)
        } else {
            data.split_first_chunk::<8>()
                .and_then(|(&[iyy, izz, j, g, e, a, ky, kz], args)| {
                    let mut law = Simple::new(iyy, izz, j, g, e, a, ky, kz);
                    match (op, args) {
                        (1, &[y, z]) => law.set_as_rectangular_section(y, z),
                        (2, &[d]) => law.set_as_circular_section(d),
                        (3, &[nu]) => law.set_shear_modulus_from_poisson(nu),
                        _ => None,
                    }
                    .map(|()| law)
                })
        };
        let Some(s) = law else {
            return 0;
        };
        data.clear();
        data.extend([s.iyy, s.izz, s.j, s.shear, s.young, s.area, s.ks_y, s.ks_z]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn cosserat_resultants() -> usize {
    DATA.with_borrow_mut(|data| {
        let (&[strain, rate], []) = data.as_chunks::<6>() else {
            return 0;
        };
        let Some(s) = SECTION.with_borrow(|slot| slot.as_ref()?.evaluate(strain, rate)) else {
            return 0;
        };
        data.clear();
        for v in [s.force, s.torque, s.damping_force, s.damping_torque] {
            data.extend([v.x, v.y, v.z]);
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn cosserat_vertex_stresses() -> usize {
    DATA.with_borrow_mut(|data| {
        let Some(stresses) = SECTION.with_borrow(|slot| {
            slot.as_ref()?
                .vertex_stresses(data.as_slice().try_into().ok()?)
        }) else {
            return 0;
        };
        data.clear();
        for v in stresses {
            data.extend([v.x, v.y, v.z]);
        }
        data.len()
    })
}

pub(super) fn read_inertia(kind: u32, properties: &[f64]) -> Option<Inertia> {
    match (kind, properties) {
        (0, &[rho, diameter]) => Inertia::solid(Shape::Circular { diameter }, rho),
        (1, &[rho, width_y, width_z]) => {
            Inertia::solid(Shape::Rectangular { width_y, width_z }, rho)
        }
        (2, &[rho, area, iyy, izz]) => Inertia::uniform(rho, area, iyy, izz),
        (3, &[mu, y, z, yy, zz, yz]) => Inertia::from_reference(mu, [y, z], [yy, zz, yz]),
        (4, &[mu, y, z, yy, zz, angle]) => Inertia::from_principal(mu, [y, z], [yy, zz, angle]),
        (5, []) => Some(Inertia::default()),
        (6, []) => {
            let [rho, area, iyy, izz] = Inertia::UNIFORM_DEFAULT;
            Inertia::uniform(rho, area, iyy, izz)
        }
        // A mass-reference inertia, then SetInertiasPerUnitLength.
        (7, &[mu, y, z, yy, zz, angle, ryy, rzz, ryz, quirks]) if quirks == 0. || quirks == 1. => {
            let mut inertia = Inertia::from_principal(mu, [y, z], [yy, zz, angle])?;
            inertia.set_inertias_per_unit_length([ryy, rzz, ryz], quirks == 1.)?;
            Some(inertia)
        }
        _ => None,
    }
}

// Geometry or mass properties followed by omega, angular acceleration
// and linear acceleration. Flags request damping, stiffness and forward
// differences respectively.
#[no_mangle]
pub extern "C" fn cosserat_inertia(kind: u32, flags: u32) -> usize {
    use crate::{beam::cosserat::InertiaOptions, math::Vec3};
    if flags > 7 {
        return 0;
    }
    DATA.with_borrow_mut(|data| {
        let Some((properties, &[wx, wy, wz, ax, ay, az, x, y, z])) = data.split_last_chunk::<9>()
        else {
            return 0;
        };
        let Some(model) = read_inertia(kind, properties) else {
            return 0;
        };
        let options = InertiaOptions {
            damping: flags & 1 != 0,
            stiffness: flags & 2 != 0,
            numerical: flags & 4 != 0,
        };
        let Some(r) = model.evaluate(
            Vec3::new(wx, wy, wz),
            Vec3::new(ax, ay, az),
            Vec3::new(x, y, z),
            options,
        ) else {
            return 0;
        };
        let mass = model.section_mass();
        let Some(transverse) = mass.transverse_inertia_per_length else {
            return 0;
        };
        data.clear();
        data.push(mass.mass_per_length);
        data.extend(model.reference());
        data.extend(model.principal());
        data.push(mass.polar_inertia_per_length);
        data.extend(mass.mass_center);
        data.extend(transverse);
        let uniform = [model.density(), model.area(), model.iyy(), model.izz()];
        data.push(f64::from(u8::from(uniform[0].is_some())));
        data.extend(uniform.map(|x| x.unwrap_or(0.)));
        super::write_inertia(data, r);
        data.len()
    })
}

pub(super) fn read_plasticity(parameters: &[f64; 20]) -> Option<Plasticity> {
    let (&[yield_limits, isotropic, kinematic], &[tolerance, budget]) =
        parameters.as_slice().as_chunks::<6>()
    else {
        return None;
    };
    let law = Plasticity {
        yield_limits,
        isotropic,
        kinematic,
        tolerance,
        max_iterations: budget as usize,
    };
    if budget.fract() != 0. || !law.is_valid() {
        return None;
    }
    Some(law)
}

// Input is three hardening vectors, tolerance, iteration budget, and the
// 13-entry history. Trial (mode 1) and tangent calls append six total
// strains; mode 2 is the documented tangent, mode 3 the compiled one.
// The caller owns each history, allowing many points per elastic section.
#[no_mangle]
pub extern "C" fn cosserat_plastic(mode: u32) -> usize {
    use crate::beam::cosserat::PlasticState;
    DATA.with_borrow_mut(|data| {
        let Some((parameters, rest)) = data.split_first_chunk::<20>() else {
            return 0;
        };
        let Some((&block, tail)) = rest.split_first_chunk::<13>() else {
            return 0;
        };
        let Some(law) = read_plasticity(parameters) else {
            return 0;
        };
        let Some(state) = PlasticState::from_checkpoint(block) else {
            return 0;
        };
        if mode == 0 {
            if !tail.is_empty() {
                return 0;
            }
            data.clear();
            data.extend(state.checkpoint());
            return data.len();
        }
        let Ok(strain) = tail.try_into() else {
            return 0;
        };
        SECTION.with_borrow(|slot| {
            let Some(section) = slot else {
                return 0;
            };
            match mode {
                1 => {
                    let Some(r) = law.trial(section, state, strain) else {
                        return 0;
                    };
                    data.clear();
                    data.extend(r.stress);
                    data.extend(r.elastic);
                    data.extend(r.state.checkpoint());
                }
                2 | 3 => {
                    let Some(k) = law.stiffness(section, state, strain, mode == 3) else {
                        return 0;
                    };
                    data.clear();
                    data.extend_from_slice(k.as_flattened());
                }
                _ => return 0,
            }
            data.len()
        })
    })
}

/// Installs a `ChBeamSectionCosserat`. Mode 0: `EasyRectangular` [width_y,
/// width_z, E, G, density]; 1: `EasyCircular` [diameter, E, G, density];
/// 2: the installed section with an inertia [kind, properties...] of
/// `cosserat_inertia`; 3: the same followed by the twenty values of a
/// plasticity of `cosserat_plastic`. Returns mass per length, Jyy, Jzz, a plasticity flag
/// and the drawing profile in the layout of `section_shape`.
#[no_mangle]
pub extern "C" fn cosserat_beam_section(mode: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        let built = match (mode, data.as_slice()) {
            (0, &[y, z, e, g, rho]) => CosseratSection::easy_rectangular(y, z, e, g, rho),
            (1, &[d, e, g, rho]) => CosseratSection::easy_circular(d, e, g, rho),
            (2 | 3, [kind, rest @ ..]) if kind.fract() == 0. && (0. ..=7.).contains(kind) => {
                (|| {
                    let (properties, plasticity) = if mode == 3 {
                        let (head, law) = rest.split_last_chunk::<20>()?;
                        (head, Some(read_plasticity(law)?))
                    } else {
                        (rest, None)
                    };
                    let inertia = read_inertia(*kind as u32, properties)?;
                    let elasticity = SECTION.with_borrow(|slot| slot.clone())?;
                    CosseratSection::new(inertia, elasticity, plasticity)
                })()
            }
            _ => None,
        };
        let Some(section) = built else {
            return 0;
        };
        data.clear();
        let reference = section.inertia().reference();
        data.extend([
            section.inertia().section_mass().mass_per_length,
            reference[0],
            reference[1],
            f64::from(u8::from(section.plasticity().is_some())),
        ]);
        crate::wasm::fea_sections::push_shape(data, section.base().draw_shape());
        BEAM_SECTION.with_borrow_mut(|slot| *slot = Some(section));
        data.len()
    })
}

/// On the installed beam section: mode 0 `ComputeStress` [strain6] or
/// [strain6, history13] returning stress6 and, with a history, the new
/// history13; mode 1 `ComputeStiffnessMatrix` with the same input
/// returning the 6x6 tangent row major; mode 2 the same with
/// `compiled_quirks`.
#[no_mangle]
pub extern "C" fn cosserat_beam_stress(mode: u32) -> usize {
    use crate::beam::cosserat::PlasticState;
    DATA.with_borrow_mut(|data| {
        let Some((&strain, rest)) = data.split_first_chunk::<6>() else {
            return 0;
        };
        let state = match rest {
            [] => None,
            _ => match rest.try_into().ok().and_then(PlasticState::from_checkpoint) {
                Some(s) => Some(s),
                None => return 0,
            },
        };
        BEAM_SECTION.with_borrow(|slot| {
            let Some(section) = slot else {
                return 0;
            };
            match mode {
                0 => {
                    let Some((stress, next)) = section.stress(strain, state) else {
                        return 0;
                    };
                    data.clear();
                    data.extend(stress);
                    if let Some(next) = next {
                        data.extend(next.checkpoint());
                    }
                }
                1 | 2 => {
                    let Some(k) = section.stiffness(strain, state, mode == 2) else {
                        return 0;
                    };
                    data.clear();
                    data.extend_from_slice(k.as_flattened());
                }
                _ => return 0,
            }
            data.len()
        })
    })
}

//! WebAssembly exports of the continuum materials (`crate::fea::elements::continuum`): `ChContinuumElastic`,
//! `ChContinuumPlasticVonMises` and `ChContinuumDruckerPrager` by handle, with their laws, setters and archives.
//! Arguments arrive in `mesh_values` and results leave there, as in `geometry`; archives travel as text.

use super::geometry::{index, Input, INPUT};
use crate::fea::elements::continuum::Voigt;
use crate::fea::elements::{
    ContinuumDruckerPrager, ContinuumElastic, ContinuumElastoplastic, ContinuumMaterial,
    ContinuumVonMises,
};
use std::cell::RefCell;

/// Materials held by one instance.
const MAX_MATERIALS: usize = 4096;

#[derive(Clone, Copy)]
enum Continuum {
    Base(ContinuumMaterial),
    Elastic(ContinuumElastic),
    VonMises(ContinuumVonMises),
    Drucker(ContinuumDruckerPrager),
}

thread_local! {
    static MATERIALS: RefCell<Vec<Continuum>> = const { RefCell::new(Vec::new()) };
}

impl Continuum {
    fn elastic(&self) -> Option<&ContinuumElastic> {
        match self {
            Self::Base(_) => None,
            Self::Elastic(e) => Some(e),
            Self::VonMises(m) => Some(m.elastic()),
            Self::Drucker(m) => Some(m.elastic()),
        }
    }

    fn elastic_mut(&mut self) -> Option<&mut ContinuumElastic> {
        match self {
            Self::Base(_) => None,
            Self::Elastic(e) => Some(e),
            Self::VonMises(m) => Some(m.elastic_mut()),
            Self::Drucker(m) => Some(m.elastic_mut()),
        }
    }

    fn plastic(&self) -> Option<&dyn ContinuumElastoplastic> {
        match self {
            Self::Base(_) | Self::Elastic(_) => None,
            Self::VonMises(m) => Some(m),
            Self::Drucker(m) => Some(m),
        }
    }

    fn archive_json(&self, name: &str) -> Option<String> {
        match self {
            Self::Base(m) => m.archive_json(name),
            Self::Elastic(e) => e.archive_json(name),
            Self::VonMises(m) => m.archive_json(name),
            Self::Drucker(m) => m.archive_json(name),
        }
    }

    fn read_archive(&mut self, text: &str, name: &str) -> Option<()> {
        match self {
            Self::Base(m) => m.read_archive(text, name),
            Self::Elastic(e) => e.read_archive(text, name),
            Self::VonMises(m) => m.read_archive(text, name),
            Self::Drucker(m) => m.read_archive(text, name),
        }
    }
}

fn tensors<const N: usize>(input: &[f64]) -> Option<[Voigt; N]> {
    (input.len() == 6 * N && input.iter().all(|x| x.is_finite())).then_some(())?;
    let (chunks, _) = input.as_chunks::<6>();
    let mut out = [[0.; 6]; N];
    out.copy_from_slice(chunks);
    Some(out)
}

/// A material from `[kind, values...]`: 0 elastic (E, ν, ρ), 1 Von Mises (E, ν, ρ, elastic yield, plastic yield),
/// 2 Drucker-Prager (E, ν, ρ, elastic yield, α, dilatancy), 3 the base class (ρ). A kind alone gives the defaults of C++.
/// Returns its handle, or -1 when refused or full.
#[no_mangle]
pub extern "C" fn continuum_create() -> i32 {
    let input = Input::take();
    let material = match input.split_first() {
        Some((0., [])) => Some(Continuum::Elastic(ContinuumElastic::default())),
        Some((1., [])) => Some(Continuum::VonMises(ContinuumVonMises::default())),
        Some((2., [])) => Some(Continuum::Drucker(ContinuumDruckerPrager::default())),
        Some((3., [])) => Some(Continuum::Base(ContinuumMaterial::default())),
        Some((3., &[r])) => ContinuumMaterial::new(r).map(Continuum::Base),
        Some((0., &[e, v, r])) => ContinuumElastic::new(e, v, r).map(Continuum::Elastic),
        Some((1., &[e, v, r, ey, py])) => {
            ContinuumVonMises::new(e, v, r, ey, py).map(Continuum::VonMises)
        }
        Some((2., &[e, v, r, ey, a, d])) => {
            ContinuumDruckerPrager::new(e, v, r, ey, a, d).map(Continuum::Drucker)
        }
        _ => None,
    };
    let Some(material) = material else {
        return -1;
    };
    MATERIALS.with_borrow_mut(|list| {
        if list.len() >= MAX_MATERIALS {
            return -1;
        }
        list.push(material);
        (list.len() - 1) as i32
    })
}

/// Drop every material; handles start again from 0.
#[no_mangle]
pub extern "C" fn continuum_clear() {
    MATERIALS.with_borrow_mut(Vec::clear);
}

fn elastic_values(e: &ContinuumElastic) -> Vec<f64> {
    let mut out = vec![
        e.density(),
        e.young_modulus(),
        e.poisson_ratio(),
        e.shear_modulus(),
        e.lame_first_param(),
        e.bulk_modulus(),
        e.p_wave_modulus(),
        e.rayleigh_damping_alpha(),
        e.rayleigh_damping_beta(),
    ];
    out.extend(e.stress_strain_matrix().iter().flatten());
    out
}

fn set_elastic(e: &mut ContinuumElastic, code: f64, value: f64) -> Option<()> {
    match index(code)? {
        0 => e.set_density(value),
        1 => e.set_young_modulus(value),
        2 => e.set_poisson_ratio(value),
        3 => e.set_shear_modulus(value),
        4 => e.set_rayleigh_damping_alpha(value),
        5 => e.set_rayleigh_damping_beta(value),
        _ => None,
    }
}

fn plastic_values(m: &Continuum) -> Option<Vec<f64>> {
    match m {
        Continuum::Base(_) | Continuum::Elastic(_) => None,
        Continuum::VonMises(v) => Some(vec![
            v.elastic_yield(),
            v.plastic_yield(),
            v.plastic_flow_rate(),
        ]),
        Continuum::Drucker(d) => Some(vec![
            d.elastic_yield(),
            d.internal_friction(),
            d.dilatancy(),
            d.hardening_limit(),
            d.hardening_speed(),
            d.plastic_flow_rate(),
        ]),
    }
}

fn set_plastic(m: &mut Continuum, code: f64, value: f64) -> Option<()> {
    match (m, index(code)?) {
        (Continuum::VonMises(v), 0) => v.set_elastic_yield(value),
        (Continuum::VonMises(v), 1) => v.set_plastic_yield(value),
        (Continuum::VonMises(v), 2) => v.set_plastic_flow_rate(value),
        (Continuum::Drucker(d), 0) => d.set_elastic_yield(value),
        (Continuum::Drucker(d), 1) => d.set_internal_friction(value),
        (Continuum::Drucker(d), 2) => d.set_dilatancy(value),
        (Continuum::Drucker(d), 3) => d.set_hardening_limit(value),
        (Continuum::Drucker(d), 4) => d.set_hardening_speed(value),
        (Continuum::Drucker(d), 5) => d.set_plastic_flow_rate(value),
        _ => None,
    }
}

fn operate(m: &mut Continuum, op: u32, input: &[f64]) -> Option<Vec<f64>> {
    Some(match (op, input) {
        (0, []) => match m {
            Continuum::Base(b) => vec![b.density()],
            _ => elastic_values(m.elastic()?),
        },
        (1, &[code, value]) => {
            match m {
                Continuum::Base(b) if code == 0. => b.set_density(value)?,
                _ => set_elastic(m.elastic_mut()?, code, value)?,
            }
            vec![1.]
        }
        (2, _) => m
            .elastic()?
            .compute_elastic_stress(tensors::<1>(input)?[0])
            .to_vec(),
        (3, _) => m
            .elastic()?
            .compute_elastic_strain(tensors::<1>(input)?[0])
            .to_vec(),
        (4, _) => vec![m.plastic()?.compute_yield_function(tensors::<1>(input)?[0])],
        (5, _) => m
            .plastic()?
            .compute_plastic_strain_flow(tensors::<1>(input)?[0])
            .to_vec(),
        (6, _) => {
            let [inc, el, pl] = tensors::<3>(input)?;
            m.plastic()?.compute_return_mapping(inc, el, pl).to_vec()
        }
        (7, []) => plastic_values(m)?,
        (8, &[code, value]) => {
            set_plastic(m, code, value)?;
            vec![1.]
        }
        (9, &[phi, cohesion, inner]) => {
            let Continuum::Drucker(d) = m else {
                return None;
            };
            (inner == 0. || inner == 1.).then_some(())?;
            d.set_from_mohr_coulomb(phi, cohesion, inner == 1.)?;
            vec![1.]
        }
        (10, []) => vec![match m {
            Continuum::Elastic(_) => 0.,
            Continuum::VonMises(_) => 1.,
            Continuum::Drucker(_) => 2.,
            Continuum::Base(_) => 3.,
        }],
        (11, &[on]) if on == 0. || on == 1. => {
            m.elastic_mut()?.set_compiled_quirks(on == 1.);
            vec![1.]
        }
        (12, _) => {
            let (rows, []) = input.as_chunks::<6>() else {
                return None;
            };
            m.elastic_mut()?
                .set_stress_strain_matrix(rows.try_into().ok()?)?;
            vec![1.]
        }
        _ => return None,
    })
}

/// Operation `op` on material `handle` with its arguments in `mesh_values`; returns the count of published values,
/// or 0 when refused, with the material unchanged. 0 getters `[ρ, E, ν, G, λ, K, M, α, β, D (36)]`; 1 `[code, value]`
/// sets ρ, E, ν, G, α or β (codes 0 to 5); 2 stress of a strain; 3 strain of a stress; 4 yield function of a stress;
/// 5 plastic strain flow of a strain; 6 return mapping of `[increment, last elastic, last plastic]`; 7 plastic getters
/// (Von Mises: elastic yield, plastic yield, flow rate; Drucker-Prager: elastic yield, α, dilatancy, hardening limit,
/// hardening speed, flow rate); 8 `[code, value]` sets one of those in that order; 9 `[phi, cohesion, inner]`
/// `SetFromMohrCoulomb`; 10 the kind (0 elastic, 1 Von Mises, 2 Drucker-Prager, 3 base); 11 `[on]` the compiled quirks;
/// 12 writes the 36 entries of the stress-strain matrix. The base class has the density of 0 and 1 only.
#[no_mangle]
pub extern "C" fn continuum_op(handle: u32, op: u32) -> usize {
    let input = Input::take();
    MATERIALS.with_borrow_mut(|list| {
        let Some(m) = list.get_mut(handle as usize) else {
            return 0;
        };
        let mut trial = *m;
        let Some(out) = operate(&mut trial, op, &input) else {
            return 0;
        };
        let count = input.publish_within(out, 45);
        if count > 0 {
            *m = trial;
        }
        count
    })
}

/// `ArchiveOut` of material `handle` under the name in the text input; returns the byte count of the JSON left in
/// the text buffer, or 0.
#[no_mangle]
pub extern "C" fn continuum_archive(handle: u32) -> usize {
    INPUT.with_borrow_mut(|text| {
        let Ok(name) = std::str::from_utf8(text) else {
            return 0;
        };
        let Some(json) =
            MATERIALS.with_borrow(|list| list.get(handle as usize)?.archive_json(name))
        else {
            return 0;
        };
        *text = json.into_bytes();
        text.len()
    })
}

/// `ArchiveIn` of material `handle` from the text input: the name (`name_len` bytes, 1 to 64) then the JSON text
/// (at most 64 KiB). False, with the material unchanged, when refused.
#[no_mangle]
pub extern "C" fn continuum_read_archive(handle: u32, name_len: usize) -> bool {
    INPUT.with_borrow(|bytes| {
        if !(1..=64).contains(&name_len) || bytes.len() <= name_len || bytes.len() > (1 << 16) + 64
        {
            return false;
        }
        let (Ok(name), Ok(text)) = (
            std::str::from_utf8(&bytes[..name_len]),
            std::str::from_utf8(&bytes[name_len..]),
        ) else {
            return false;
        };
        MATERIALS.with_borrow_mut(|list| {
            list.get_mut(handle as usize)
                .is_some_and(|m| m.read_archive(text, name).is_some())
        })
    })
}

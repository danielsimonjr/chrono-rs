//! Host half of the SCM contact kernel on a GPU, without any graphics API.
//!
//! `rust/gpu/shaders/scm.wgsl` is the device half: one invocation per hit
//! node evaluates [Node::step], the per-node part of
//! `SCMLoader::ComputeContactForcesGpu` (the `HitInput` to `HitOutput`
//! kernel of `src/chrono_vehicle/terrain/SCMTerrainGpu.cpp`): Bekker–Wong
//! pressure, the elastic and plastic split, unloading, damping and the
//! Mohr–Coulomb and Janosi shear. This module checks the f32 range, packs the
//! hits and checks the readback. The native driver in `rust/gpu/src/scm.rs`
//! and the browser driver in `rust/web/scm-gpu.mjs` only allocate buffers and
//! record commands. The ray cast and the body force reduction stay on the CPU.
//!
//! A driver
//!
//! 1. writes [Setup::parameters] to a uniform buffer of [PARAMETERS] floats and
//!    [Setup::hits] to a storage buffer (binding 1),
//! 2. dispatches `soilContact` over [Setup::groups] workgroups, writing
//!    [OUTPUTS] floats per hit to binding 2,
//! 3. passes the readback to [unpack].
use super::{Contact, Error, Node, Soil, Stress};
use crate::dem::device::DeviceError;

/// Floats in the uniform parameter block: Bekker k_phi, k_c and n, cohesion,
/// tangent of the friction angle, Janosi shear scale, the unloading stiffness
/// max(elastic, k_phi), damping, the step and the hit count, then padding.
pub const PARAMETERS: usize = 12;

/// Floats per hit in the input: sinkage, normal speed, slip speed, patch area
/// and perimeter, then the plastic sinkage, yield pressure and shear
/// displacement of the node.
pub const INPUTS: usize = 8;

/// Floats per hit in the output: pressure, shear, elastic sinkage, plastic
/// flow, then the new plastic sinkage, yield pressure and shear displacement,
/// and 1 for contact or 0 for separation.
pub const OUTPUTS: usize = 8;

/// Hits per workgroup.
pub const WORKGROUP: usize = 64;

/// Largest hit count of one dispatch: the node limit of [crate::scm::Grid].
/// The buffers then take 8 MiB each.
pub const MAX_HITS: usize = 1 << 18;

/// The inputs of the shader in f32, ready to upload.
#[derive(Clone, Debug, PartialEq)]
pub struct Setup {
    pub count: usize,
    pub parameters: [f32; PARAMETERS],
    /// [INPUTS] floats per hit.
    pub hits: Vec<f32>,
}

impl Setup {
    /// Workgroups of one dispatch.
    pub fn groups(&self) -> usize {
        self.count.div_ceil(WORKGROUP)
    }
}

fn narrow(x: f64, what: &'static str) -> Result<f32, DeviceError> {
    let y = x as f32;
    // A nonzero value must stay normal: a device may flush subnormals to zero.
    if !y.is_finite() || (x != 0. && y.abs() < f32::MIN_POSITIVE) {
        Err(DeviceError::Range(what))
    } else {
        Ok(y)
    }
}

/// Pack one step of `dt` seconds for the nodes of `hits`, each with its
/// history and contact. The checks of [Node::step] apply to every hit; values
/// without a normal f32 approximation and more than [MAX_HITS] hits fail.
pub fn pack(soil: &Soil, dt: f64, hits: &[(Node, Contact)]) -> Result<Setup, DeviceError> {
    if hits.is_empty() || hits.len() > MAX_HITS {
        return Err(DeviceError::Size("SCM hit count"));
    }
    // Node::step validates without changing the copy that it advances.
    let invalid = |e| match e {
        Error::InvalidSoil => DeviceError::Range("SCM soil"),
        Error::InvalidContact | Error::Overflow => DeviceError::Range("SCM contact"),
        Error::InvalidHistory => DeviceError::Range("SCM node history"),
    };
    let soil_values = [
        soil.k_phi,
        soil.k_c,
        soil.n,
        soil.cohesion,
        soil.friction_deg.to_radians().tan(),
        soil.janosi,
        soil.elastic.max(soil.k_phi),
        soil.damping,
        dt,
    ];
    let mut parameters = [0.; PARAMETERS];
    for (p, &v) in parameters.iter_mut().zip(&soil_values) {
        *p = narrow(v, "SCM soil or step")?;
    }
    parameters[9] = hits.len() as f32;
    let mut packed = Vec::new();
    packed
        .try_reserve_exact(INPUTS * hits.len())
        .map_err(|_| DeviceError::Size("SCM hit count"))?;
    for (node, contact) in hits {
        let mut copy = *node;
        copy.step(soil, *contact, dt).map_err(invalid)?;
        for v in [
            contact.sinkage,
            contact.normal_speed,
            contact.slip_speed,
            contact.patch_area,
            contact.patch_perimeter,
            node.plastic_sinkage,
            node.yield_pressure,
            node.shear_displacement,
        ] {
            packed.push(narrow(v, "SCM hit")?);
        }
    }
    Ok(Setup {
        count: hits.len(),
        parameters,
        hits: packed,
    })
}

/// The new history and the stresses of each hit from the first
/// [OUTPUTS] `count` floats of the output buffer. A separated hit keeps its
/// history from `hits` and gets zero stresses, as [Node::step] gives. A
/// non-finite value fails.
pub fn unpack(
    readback: &[f32],
    hits: &[(Node, Contact)],
) -> Result<Vec<(Node, Stress)>, DeviceError> {
    let values = readback
        .get(..OUTPUTS * hits.len())
        .ok_or(DeviceError::Size("SCM contact readback"))?;
    if !values.iter().all(|x| x.is_finite()) {
        return Err(DeviceError::NonFinite);
    }
    Ok(values
        .as_chunks::<OUTPUTS>()
        .0
        .iter()
        .zip(hits)
        .map(|(o, (node, _))| {
            if o[7] == 0. {
                return (*node, Stress::default());
            }
            let v = o.map(f64::from);
            let node = Node {
                plastic_sinkage: v[4],
                yield_pressure: v[5],
                shear_displacement: v[6],
            };
            let stress = Stress {
                pressure: v[0],
                shear: v[1],
                elastic_sinkage: v[2],
                plastic_flow: v[3],
            };
            (node, stress)
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn contact(sinkage: f64) -> Contact {
        Contact {
            sinkage,
            normal_speed: -0.1,
            slip_speed: 0.2,
            patch_area: 0.04,
            patch_perimeter: 0.8,
        }
    }

    #[test]
    fn packs_soil_step_and_hits_in_f32() {
        let soil = Soil::default();
        let node = Node {
            plastic_sinkage: 0.001,
            yield_pressure: 1e3,
            shear_displacement: 0.002,
        };
        let s = pack(&soil, 1e-3, &[(node, contact(0.01)); 65]).unwrap();
        assert_eq!((s.count, s.groups(), s.hits.len()), (65, 2, 65 * INPUTS));
        assert_eq!(s.parameters[6], 5e7);
        assert_eq!(s.parameters[4], 20f64.to_radians().tan() as f32);
        assert_eq!((s.parameters[8], s.parameters[9]), (1e-3, 65.));
        assert_eq!(
            &s.hits[..8],
            &[0.01, -0.1, 0.2, 0.04, 0.8, 0.001, 1e3, 0.002]
        );
    }

    #[test]
    fn rejects_hits_that_the_cpu_rejects_or_f32_cannot_hold() {
        let soil = Soil::default();
        let ok = (Node::default(), contact(0.01));
        assert_eq!(
            pack(&soil, 1e-3, &[]),
            Err(DeviceError::Size("SCM hit count"))
        );
        let many = vec![ok; MAX_HITS + 1];
        assert_eq!(
            pack(&soil, 1e-3, &many),
            Err(DeviceError::Size("SCM hit count"))
        );
        assert!(pack(&soil, 1e-3, &many[..MAX_HITS]).is_ok());
        let bad_soil = Soil { janosi: 0., ..soil };
        assert!(pack(&bad_soil, 1e-3, &[ok]).is_err());
        assert!(pack(&soil, 0., &[ok]).is_err());
        assert!(pack(&soil, 1e-3, &[(Node::default(), contact(1e300))]).is_err());
        assert!(pack(&soil, 1e-3, &[(Node::default(), contact(1e-300))]).is_err());
        let history = Node {
            yield_pressure: -1.,
            ..Node::default()
        };
        assert!(pack(&soil, 1e-3, &[(history, contact(0.01))]).is_err());
    }

    #[test]
    fn unpacks_contacts_and_keeps_separated_history() {
        let kept = Node {
            plastic_sinkage: 0.5,
            ..Node::default()
        };
        let hits = [(Node::default(), contact(0.01)), (kept, contact(0.01))];
        let mut out = [1., 2., 3., 4., 5., 6., 7., 1.].to_vec();
        out.extend([0.; OUTPUTS]);
        let r = unpack(&out, &hits).unwrap();
        assert_eq!(r[0].1.pressure, 1.);
        assert_eq!(r[0].0.shear_displacement, 7.);
        assert_eq!(r[1], (kept, Stress::default()));
        assert!(unpack(&out[..15], &hits).is_err());
        out[3] = f32::NAN;
        assert_eq!(unpack(&out, &hits), Err(DeviceError::NonFinite));
    }
}

//! Mass properties, pressure loads and internal forces of a tire mesh:
//! `ChMesh::ComputeMassProperties` with the `ComputeNodalMass` lumping of the
//! elements, the `ChLoaderPressure` loads of `ChANCFTire::CreatePressureLoad`
//! and `ChReissnerTire::CreatePressureLoad` (two Gauss points per direction,
//! `SetPressure(-p)`), and the `ComputeInternalForces` of the shells.
//!
//! Generalised forces are listed node by node with the coordinates of
//! [`TireMesh::offsets`]: force (N) and slope force (N m) of the 4-node ANCF
//! nodes, then the curvature force (N m²) of the 8-node ones, or force and
//! torque (N m) of the Reissner nodes.

use super::{Error, LayerMaterial, NodeKind, Region, Shell, TireElement, TireMesh, TireNode};
use crate::hexa;
use crate::math::Vec3;
use crate::quadrature::GaussLegendre;
use crate::shell_ancf::{self, Layer as AncfLayer};
use crate::shell_ancf_3833::{self, Method};
use crate::shell_reissner::{self, Layer as ReissnerLayer, Node as ReissnerNode};
use std::f64::consts::PI;

/// Result of `ChMesh::ComputeMassProperties`: the mass (kg), the centre of
/// mass (m) and the inertia tensor about the origin of the absolute frame
/// (kg m²), with the lumped node masses and the mass of every element.
#[derive(Clone, Debug, PartialEq)]
pub struct MassProperties {
    pub mass: f64,
    pub com: Vec3,
    pub inertia: [[f64; 3]; 3],
    pub node_masses: Vec<f64>,
    pub element_masses: Vec<f64>,
}

/// An element of the shell type of the mesh.
enum Shell3 {
    Ancf4(Box<shell_ancf::Element>),
    Ancf8(Box<shell_ancf_3833::Element>),
    Reissner(Box<shell_reissner::Element>),
}

fn radians(degrees: f64) -> f64 {
    // CH_DEG_TO_RAD * angle, with CH_DEG_TO_RAD = CH_PI / 180.
    (PI / 180.) * degrees
}

fn ancf_layers(
    materials: &[LayerMaterial],
    element: &TireElement,
) -> Result<Vec<AncfLayer>, Error> {
    element
        .layers
        .iter()
        .map(|l| match materials.get(l.material) {
            Some(LayerMaterial::Ancf(m)) => Ok(AncfLayer {
                thickness: l.thickness,
                angle: radians(l.angle_deg),
                material: **m,
            }),
            _ => Err(Error::InvalidMaterial),
        })
        .collect()
}

fn ancf4_coordinates(nodes: &[TireNode], ids: &[usize]) -> [f64; 24] {
    let mut x = [0.; 24];
    for (k, &id) in ids.iter().enumerate() {
        let n = &nodes[id];
        x[6 * k..6 * k + 6].copy_from_slice(&[
            n.position.x,
            n.position.y,
            n.position.z,
            n.slope.x,
            n.slope.y,
            n.slope.z,
        ]);
    }
    x
}

fn ancf4_velocities(nodes: &[TireNode], ids: &[usize]) -> [f64; 24] {
    let mut v = [0.; 24];
    for (k, &id) in ids.iter().enumerate() {
        let n = &nodes[id];
        v[6 * k..6 * k + 6].copy_from_slice(&[
            n.velocity.x,
            n.velocity.y,
            n.velocity.z,
            n.slope_velocity.x,
            n.slope_velocity.y,
            n.slope_velocity.z,
        ]);
    }
    v
}

fn ancf8_coordinates(nodes: &[TireNode], ids: &[usize], velocity: bool) -> Vec<f64> {
    let mut x = Vec::with_capacity(72);
    for &id in ids {
        let n = &nodes[id];
        let parts = if velocity {
            [n.velocity, n.slope_velocity, n.curvature_velocity]
        } else {
            [n.position, n.slope, n.curvature]
        };
        for p in parts {
            x.extend([p.x, p.y, p.z]);
        }
    }
    x
}

fn reissner_nodes(nodes: &[TireNode], ids: &[usize]) -> [ReissnerNode; 4] {
    std::array::from_fn(|k| {
        let n = &nodes[ids[k]];
        let mut node = ReissnerNode::new(n.position, n.rotation);
        node.velocity = n.velocity;
        node.angular_velocity = n.angular_velocity;
        node
    })
}

/// The layer materials of the mesh. With `compiled_quirks` the Reissner
/// materials carry the damping matrix of their first use, as the shared
/// `ChDampingReissnerRayleigh` of the C++ tires keeps it
/// (`ChMaterialShellReissner.cpp:615`): the first layer, in element and layer
/// order, that uses the material fixes the matrix for all others.
fn layer_materials(mesh: &TireMesh, compiled_quirks: bool) -> Vec<LayerMaterial> {
    let mut materials = mesh.materials.clone();
    if !compiled_quirks || mesh.shell != Shell::Reissner {
        return materials;
    }
    let mut primed = vec![false; materials.len()];
    for element in shells(mesh) {
        let total: f64 = element.layers.iter().map(|l| l.thickness).sum();
        let mut z = -0.5 * total;
        for l in &element.layers {
            let (z0, z1) = (z, z + l.thickness);
            z = z1;
            if let (Some(LayerMaterial::Reissner(m)), Some(false)) =
                (materials.get_mut(l.material), primed.get(l.material))
            {
                m.damping_matrix(z0, z1, radians(l.angle_deg));
                primed[l.material] = true;
            }
        }
    }
    materials
}

/// Build the shell element `index` in the reference state of the mesh, as
/// `SetupInitial` does, with the layer materials `materials`.
fn shell(
    mesh: &TireMesh,
    element: &TireElement,
    materials: &[LayerMaterial],
) -> Result<Shell3, Error> {
    let ids = &element.nodes;
    match mesh.shell {
        Shell::Ancf4 => {
            let x = ancf4_coordinates(&mesh.nodes, ids);
            let layers = ancf_layers(materials, element)?;
            let [lx, ly] = element.lengths;
            shell_ancf::Element::new(&x, lx, ly, &layers, mesh.alpha)
                .map(|e| Shell3::Ancf4(Box::new(e)))
                .map_err(|_| Error::Element)
        }
        Shell::Ancf8 => {
            let x = ancf8_coordinates(&mesh.nodes, ids, false);
            let layers = ancf_layers(materials, element)?;
            shell_ancf_3833::new(&x, &layers, mesh.alpha, 0., Method::ContInt)
                .map(|e| Shell3::Ancf8(Box::new(e)))
                .map_err(|_| Error::Element)
        }
        Shell::Reissner => {
            let layers = element
                .layers
                .iter()
                .map(|l| match materials.get(l.material) {
                    Some(LayerMaterial::Reissner(m)) => Ok(ReissnerLayer {
                        thickness: l.thickness,
                        angle: radians(l.angle_deg),
                        material: (**m).clone(),
                    }),
                    _ => Err(Error::InvalidMaterial),
                })
                .collect::<Result<Vec<_>, _>>()?;
            let nodes = reissner_nodes(&mesh.nodes, ids);
            shell_reissner::Element::new(&nodes, layers, None)
                .map(|e| Shell3::Reissner(Box::new(e)))
                .map_err(|_| Error::Element)
        }
    }
}

fn shells(mesh: &TireMesh) -> impl Iterator<Item = &TireElement> {
    mesh.elements.iter().filter(|e| e.region != Region::Lug)
}

/// Node masses that `ComputeNodalMass` adds for one element, in node order.
fn nodal_masses(
    mesh: &TireMesh,
    element: &TireElement,
    compiled_quirks: bool,
) -> Result<Vec<f64>, Error> {
    Ok(match shell(mesh, element, &mesh.materials)? {
        Shell3::Ancf4(e) => {
            // ChElementShellANCF_3423::ComputeNodalMass: the diagonal entry first.
            let m = e.mass_matrix();
            (0..4)
                .map(|k| {
                    let r = 6 * k;
                    let mut sum = m[r][r];
                    for j in (0..4).filter(|&j| j != k) {
                        sum += m[r][6 * j];
                    }
                    sum
                })
                .collect()
        }
        Shell3::Ancf8(e) => {
            // ChElementShellANCF_3833::ComputeNodalMass: the position shapes in order.
            let m = e.mass_matrix();
            let n = 72;
            (0..8)
                .map(|k| {
                    let mut sum = 0.;
                    for j in 0..8 {
                        sum += m[9 * k * n + 9 * j];
                    }
                    sum
                })
                .collect()
        }
        Shell3::Reissner(mut e) => {
            if compiled_quirks {
                vec![0.; 4]
            } else {
                let nodes = reissner_nodes(&mesh.nodes, &element.nodes);
                e.internal_forces(&nodes).map_err(|_| Error::Element)?;
                let m = e.mass_matrix(&nodes).map_err(|_| Error::Element)?;
                (0..4).map(|k| m[6 * k][6 * k]).collect()
            }
        }
    })
}

/// Node masses of a lug `ChElementHexaCorot_8`: none as compiled (the class
/// does not override `ComputeNodalMass`), otherwise its lumped mass `V rho / 8`
/// on each node, as `ComputeKRMmatricesGlobal` lumps it. A lug with a
/// non-positive Jacobian (zero height, inverted) is refused with
/// [`Error::Element`]; the compiled mode does not look at the lugs.
fn lug_masses(
    mesh: &TireMesh,
    element: &TireElement,
    compiled_quirks: bool,
) -> Result<Vec<f64>, Error> {
    if compiled_quirks {
        return Ok(vec![0.; element.nodes.len()]);
    }
    let [young, poisson, density, _] = mesh.lug_material.ok_or(Error::InvalidMaterial)?;
    let material =
        hexa::Material::new(young, poisson, density).map_err(|_| Error::InvalidMaterial)?;
    let positions = element
        .nodes
        .iter()
        .map(|&n| mesh.nodes.get(n).map(|n| n.position))
        .collect::<Option<Vec<Vec3>>>()
        .ok_or(Error::InvalidInput)?;
    let lug = hexa::Element::new(hexa::Kind::Hexa8, &positions, material, None)
        .map_err(|_| Error::Element)?;
    Ok(vec![lug.lumped_node_mass(); element.nodes.len()])
}

/// `ChMesh::ComputeMassProperties` of the mesh in its current node positions.
/// `element_masses` lists the shells, then the lugs, in element order.
pub fn mass_properties(mesh: &TireMesh, compiled_quirks: bool) -> Result<MassProperties, Error> {
    check_mesh(mesh)?;
    let mut node_masses = vec![0.; mesh.nodes.len()];
    let mut element_masses = Vec::with_capacity(mesh.elements.len());
    for element in shells(mesh) {
        let masses = nodal_masses(mesh, element, compiled_quirks)?;
        let mut total = 0.;
        for (k, m) in masses.iter().enumerate() {
            node_masses[element.nodes[k]] += m;
            total += m;
        }
        element_masses.push(total);
    }
    for element in mesh.elements.iter().filter(|e| e.region == Region::Lug) {
        let masses = lug_masses(mesh, element, compiled_quirks)?;
        let mut total = 0.;
        for (k, m) in masses.iter().enumerate() {
            node_masses[element.nodes[k]] += m;
            total += m;
        }
        element_masses.push(total);
    }
    let mut mass = 0.;
    let mut weighted = Vec3::ZERO;
    let [mut jxx, mut jyy, mut jzz, mut jxy, mut jyz, mut jxz] = [0.; 6];
    for (node, &mm) in mesh.nodes.iter().zip(&node_masses) {
        let p = node.position;
        mass += mm;
        weighted += mm * p;
        jxx += mm * (p.y * p.y + p.z * p.z);
        jyy += mm * (p.x * p.x + p.z * p.z);
        jzz += mm * (p.x * p.x + p.y * p.y);
        jxy += mm * p.x * p.y;
        jyz += mm * p.y * p.z;
        jxz += mm * p.x * p.z;
    }
    let com = if mass != 0. {
        weighted / mass
    } else {
        Vec3::ZERO
    };
    Ok(MassProperties {
        mass,
        com,
        inertia: [[jxx, -jxy, -jxz], [-jxy, jyy, -jyz], [-jxz, -jyz, jzz]],
        node_masses,
        element_masses,
    })
}

/// The element connectivity of a mesh: node indices in range, four nodes
/// per 4-node shell, eight per 8-node shell and per lug, of the node kinds
/// of the shell type. The fields of [`TireMesh`] are public, so a mesh may
/// not come from [`super::TireSpec::build`].
fn check_mesh(mesh: &TireMesh) -> Result<(), Error> {
    let shell_kind = match mesh.shell {
        Shell::Ancf4 => NodeKind::Slope,
        Shell::Ancf8 => NodeKind::SlopeCurvature,
        Shell::Reissner => NodeKind::Frame,
    };
    let valid = mesh.elements.iter().all(|e| {
        let (count, kind) = match (e.region, mesh.shell) {
            (Region::Lug, _) => (8, NodeKind::Point),
            (_, Shell::Ancf8) => (8, shell_kind),
            _ => (4, shell_kind),
        };
        e.nodes.len() == count
            && e.nodes
                .iter()
                .all(|&n| mesh.nodes.get(n).is_some_and(|n| n.kind == kind))
    });
    valid.then_some(()).ok_or(Error::InvalidInput)
}

fn check_state(mesh: &TireMesh, state: &[TireNode]) -> Result<(), Error> {
    check_mesh(mesh)?;
    let valid = state.len() == mesh.nodes.len()
        && state.iter().zip(&mesh.nodes).all(|(s, n)| {
            s.kind == n.kind
                && [
                    s.position,
                    s.slope,
                    s.curvature,
                    s.velocity,
                    s.slope_velocity,
                    s.curvature_velocity,
                    s.angular_velocity,
                ]
                .iter()
                .all(|v| v.is_finite())
                && s.rotation.is_finite()
        });
    valid.then_some(()).ok_or(Error::InvalidInput)
}

fn scatter(out: &mut [f64], offsets: &[usize], mesh: &TireMesh, ids: &[usize], f: &[f64]) {
    let mut at = 0;
    for &id in ids {
        let n = mesh.nodes[id].kind.coordinates();
        for c in 0..n {
            out[offsets[id] + c] += f[at + c];
        }
        at += n;
    }
}

/// Generalised forces of the pressure loads of `CreatePressureLoad` for the
/// node state `state` (pressure in pascals, positive inflates). Lug nodes get no load.
/// A load that overflows is refused with [`Error::Element`].
pub fn pressure_forces(
    mesh: &TireMesh,
    state: &[TireNode],
    pressure: f64,
) -> Result<Vec<f64>, Error> {
    check_state(mesh, state)?;
    if !pressure.is_finite() {
        return Err(Error::InvalidInput);
    }
    let (offsets, total) = mesh.offsets();
    let mut out = vec![0.; total];
    for element in shells(mesh) {
        let ids = &element.nodes;
        let shell = shell(mesh, element, &mesh.materials)?;
        let size = ids.len() * mesh.nodes[ids[0]].kind.coordinates();
        let mut q = vec![0.; size];
        // ChLoaderUVdistributed::ComputeQ with ChLoaderPressure::ComputeF and
        // SetPressure(-p): F = p n.
        let rule = GaussLegendre::new(2).ok_or(Error::InvalidInput)?;
        for &[u, wu] in rule.points() {
            for &[v, wv] in rule.points() {
                let (nf, det) = match &shell {
                    Shell3::Ancf4(e) => {
                        let x = ancf4_coordinates(state, ids);
                        let n = e.normal(u, v, &x).map_err(|_| Error::Element)?;
                        let f = [
                            pressure * n[0],
                            pressure * n[1],
                            pressure * n[2],
                            0.,
                            0.,
                            0.,
                        ];
                        let (nf, det) = e.surface_load(&x, u, v, &f).map_err(|_| Error::Element)?;
                        (nf.to_vec(), det)
                    }
                    Shell3::Ancf8(e) => {
                        let x = ancf8_coordinates(state, ids, false);
                        let n = e.normal(&x, u, v).map_err(|_| Error::Element)?;
                        let f = [
                            pressure * n[0],
                            pressure * n[1],
                            pressure * n[2],
                            0.,
                            0.,
                            0.,
                        ];
                        e.load(&x, [u, v, 0.], &f, true)
                            .map_err(|_| Error::Element)?
                    }
                    Shell3::Reissner(e) => {
                        let nodes = reissner_nodes(state, ids);
                        let n = e.normal(&nodes, u, v);
                        let f = [pressure * n.x, pressure * n.y, pressure * n.z, 0., 0., 0.];
                        let (nf, det) = e.nodal_load(u, v, &f, false);
                        (nf.to_vec(), det)
                    }
                };
                let scale = det * wu * wv;
                for (acc, value) in q.iter_mut().zip(&nf) {
                    *acc += value * scale;
                }
            }
        }
        scatter(&mut out, &offsets, mesh, ids, &q);
    }
    if out.iter().all(|v| v.is_finite()) {
        Ok(out)
    } else {
        Err(Error::Element)
    }
}

/// Internal forces `ComputeInternalForces` of the shells for the node state
/// `state` (positions and velocities), assembled per node. Lug nodes get none.
/// `compiled_quirks` shares the Reissner damping matrices as compiled (see
/// [`crate::tire_fea`]); the default damps every layer with its own stiffness.
pub fn internal_forces(
    mesh: &TireMesh,
    state: &[TireNode],
    compiled_quirks: bool,
) -> Result<Vec<f64>, Error> {
    check_state(mesh, state)?;
    let (offsets, total) = mesh.offsets();
    let mut out = vec![0.; total];
    let materials = layer_materials(mesh, compiled_quirks);
    for element in shells(mesh) {
        let ids = &element.nodes;
        let f = match shell(mesh, element, &materials)? {
            Shell3::Ancf4(mut e) => e
                .internal_forces(
                    &ancf4_coordinates(state, ids),
                    &ancf4_velocities(state, ids),
                )
                .map_err(|_| Error::Element)?
                .to_vec(),
            Shell3::Ancf8(mut e) => e
                .internal_forces(
                    &ancf8_coordinates(state, ids, false),
                    &ancf8_coordinates(state, ids, true),
                )
                .map_err(|_| Error::Element)?,
            Shell3::Reissner(mut e) => e
                .internal_forces(&reissner_nodes(state, ids))
                .map_err(|_| Error::Element)?
                .to_vec(),
        };
        scatter(&mut out, &offsets, mesh, ids, &f);
    }
    if out.iter().all(|v| v.is_finite()) {
        Ok(out)
    } else {
        Err(Error::Element)
    }
}

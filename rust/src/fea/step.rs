//! One mesh for every node type of Chrono's FEA: `ChNodeFEAxyz` (tetrahedra), `ChNodeFEAxyzD` (ANCF shells
//! `ChElementShellANCF_3423`), `ChNodeFEAxyzDD` (ANCF shells `ChElementShellANCF_3833` and the other solid-kit ANCF
//! elements), `ChNodeFEAxyzrot` (`ChElementShellReissner4`) and rigid bodies (`ChBody`, rotation nodes with a mass),
//! advanced together by the linearized implicit Euler step of [`crate::ancf_core::Mesh`] with its links.
//!
//! [`Element`] wraps each element type behind the one interface of the mesh:
//! - [`Element::Tetra`]: `ChElementTetraCorot_4` with Rayleigh damping, the corotated stiffness frozen at the start
//!   of each solve, a lumped mass, and the gravity of `ChLoaderGravity` with one point (a quarter of the mass at each
//!   node), as `ChMesh` applies it automatically;
//! - [`Element::ShellAncf`] and [`Element::Solid`]: the ANCF elements, with their own gravity;
//! - [`Element::Hexa`]: `ChElementHexaCorot_8` and `ChElementHexaCorot_20` with Rayleigh damping, the corotated
//!   matrices of the positions of the last force evaluation, a lumped mass and the gravity of `ChLoaderGravity` with
//!   one point per axis, as `ChMesh` applies it automatically;
//! - [`Element::Bar`]: `ChElementBar`, the axial bar of [`crate::fea::Mesh`] with its viscous force, its geometric
//!   stiffness and a lumped mass. It has no weight, as in Chrono, where it is no `ChLoadableUVW`;
//! - [`Element::Cable`]: `ChElementCableANCF`, with its own gravity;
//! - [`Element::Euler`]: `ChElementBeamEuler` with its lumped mass and the gravity `M g` of `ComputeGravityForces`;
//! - [`Element::Iga`]: `ChElementBeamIGA` with its mass matrix, also in its weight `M g`;
//! - [`Element::Reissner`]: the Reissner shell, whose nodes have the position and rotation (seven coordinates) and
//!   the velocity and angular velocity in the node frame (six), with the gravity of
//!   [`shell_reissner::Element::gravity_forces`]: its weight by default, twice its weight as compiled
//!   ([`ReissnerShell::with_compiled_quirks`]).
//!
//! Units: metres, kilograms, seconds, newtons, pascals.
use super::contact::mesh_surface::SurfaceElement;
use crate::ancf_core::{self, solid::Solid, Element as MeshElement, Error};
use crate::beam::{
    ancf::{CableElement, CableSection},
    cosserat::iga::MeshIga,
    euler::EulerBeam,
};
use crate::fea::{self, Bar, BarState};
use crate::hexa;
use crate::math::{Quat, Vec3};
use crate::shell_reissner::{self, Matrices, Node};
use crate::tetra::{Rayleigh, Tetra};

/// A mesh of mixed elements, nodes and rigid bodies.
pub type Mesh = ancf_core::Mesh<Element>;

/// One element of a mixed mesh.
#[derive(Clone, Debug)]
pub enum Element {
    /// `ChElementTetraCorot_4` on four `ChNodeFEAxyz` nodes.
    Tetra(Box<CorotTetra>),
    /// `ChElementHexaCorot_8` on eight or `ChElementHexaCorot_20` on twenty `ChNodeFEAxyz` nodes.
    Hexa(Box<CorotHexa>),
    /// `ChElementBar` on two `ChNodeFEAxyz` nodes.
    Bar(Box<AxialBar>),
    /// `ChElementShellANCF_3423` on four `ChNodeFEAxyzD` nodes.
    ShellAncf(Box<crate::shell_ancf::Element>),
    /// An ANCF element of the solid kit (`ChElementShellANCF_3833` on eight `ChNodeFEAxyzDD` nodes and the others).
    Solid(Box<Solid>),
    /// `ChElementShellReissner4` on four `ChNodeFEAxyzrot` nodes.
    Reissner(Box<ReissnerShell>),
    /// `ChElementCableANCF` on two `ChNodeFEAxyzD` nodes.
    Cable(Box<AncfCable>),
    /// `ChElementBeamEuler` on two `ChNodeFEAxyzrot` nodes.
    Euler(Box<EulerBeam>),
    /// `ChElementBeamIGA` on its two to twenty control `ChNodeFEAxyzrot` nodes.
    Iga(Box<MeshIga>),
}

/// `ChElementCableANCF` with the state of its last force evaluation.
#[derive(Clone, Debug)]
pub struct AncfCable {
    cable: CableElement,
    state: Option<([Vec3; 4], [Vec3; 4])>,
}

impl AncfCable {
    /// A cable on the reference coordinates `[position A, slope A, position B, slope B]`; the errors of
    /// [`CableElement::new`].
    pub fn new(section: &CableSection, reference: [Vec3; 4]) -> Result<Self, Error> {
        let cable = CableElement::new(section, reference).ok_or(Error::InvalidInput)?;
        Ok(Self { cable, state: None })
    }

    /// The element, for its section frames, strains and lengths.
    pub fn cable(&self) -> &CableElement {
        &self.cable
    }
}

/// `ChElementTetraCorot_4` with Rayleigh damping, as the mesh steps it.
#[derive(Clone, Debug)]
pub struct CorotTetra {
    tetra: Tetra,
    reference: [Vec3; 4],
    damping: Rayleigh,
    frozen: Option<[[f64; 12]; 12]>,
}

impl CorotTetra {
    /// A tetrahedron on the reference positions (m) with density (kg/m³), Young's modulus (Pa), Poisson's ratio and
    /// Rayleigh damping.
    pub fn new(
        reference: [Vec3; 4],
        density: f64,
        young: f64,
        poisson: f64,
        damping: Rayleigh,
    ) -> Result<Self, Error> {
        damping.validate().map_err(|_| Error::InvalidMaterial)?;
        let tetra =
            Tetra::new(reference, density, young, poisson).map_err(|_| Error::InvalidMaterial)?;
        Ok(Self {
            tetra,
            reference,
            damping,
            frozen: None,
        })
    }
}

/// `ChElementHexaCorot_8` or `ChElementHexaCorot_20` with Rayleigh damping, as the mesh steps it: the positions of
/// the last force evaluation give the corotated stiffness of the step.
#[derive(Clone, Debug)]
pub struct CorotHexa {
    element: hexa::Element,
    positions: Option<Vec<Vec3>>,
}

impl CorotHexa {
    /// Wrap an element set up on the reference positions of its nodes.
    pub fn new(element: hexa::Element) -> Self {
        Self {
            element,
            positions: None,
        }
    }

    /// The wrapped element.
    pub fn element(&self) -> &hexa::Element {
        &self.element
    }
}

/// `ChElementBar` as the mesh steps it: the state of the last force evaluation gives the matrices of the step.
#[derive(Clone, Debug)]
pub struct AxialBar {
    bar: Bar,
    nodes: Option<[fea::Node; 2]>,
}

impl AxialBar {
    /// A bar between the reference positions of its nodes (m) with a section area (m²), density (kg/m³), Young's
    /// modulus (Pa) and the ratio of damping to stiffness (s, `SetRayleighDamping`, not negative).
    pub fn new(
        reference: [Vec3; 2],
        area: f64,
        density: f64,
        young: f64,
        damping: f64,
    ) -> Result<Self, Error> {
        let rest = fea::chrono_length(reference[1] - reference[0]);
        if !rest.is_finite() {
            return Err(Error::InvalidInput);
        }
        if rest == 0. {
            return Err(Error::InvalidGeometry);
        }
        Ok(Self {
            bar: Bar::new([0, 1], rest, area, density, young, damping).map_err(from_bar)?,
            nodes: None,
        })
    }

    /// Length, strain, stress, force and mass of the bar at the positions (m) and velocities (m/s) of its nodes.
    pub fn state(&self, positions: [Vec3; 2], velocities: [Vec3; 2]) -> Result<BarState, Error> {
        let nodes = bar_nodes(positions, velocities);
        Ok(self.bar.evaluate(&nodes).map_err(from_bar)?.1)
    }
}

/// The nodes of a bar as [`Bar`] reads them: only the position and the velocity enter.
fn bar_nodes(positions: [Vec3; 2], velocities: [Vec3; 2]) -> [fea::Node; 2] {
    std::array::from_fn(|i| fea::Node {
        reference: positions[i],
        position: positions[i],
        velocity: velocities[i],
        load: Vec3::ZERO,
        fixed: false,
        mass: 0.,
    })
}

fn from_bar(e: fea::Error) -> Error {
    match e {
        fea::Error::InvalidBar => Error::InvalidMaterial,
        fea::Error::DegenerateBar => Error::Degenerate,
        _ => Error::NumericalFailure,
    }
}

/// The error of the hexahedron as an error of the mesh.
pub(crate) fn from_hexa(e: hexa::Error) -> Error {
    match e {
        hexa::Error::InvalidMaterial => Error::InvalidMaterial,
        hexa::Error::InvalidGeometry => Error::InvalidGeometry,
        hexa::Error::InvalidRule | hexa::Error::InvalidInput => Error::InvalidInput,
        hexa::Error::Degenerate => Error::Degenerate,
        hexa::Error::NumericalFailure => Error::NumericalFailure,
        hexa::Error::SolveFailed => Error::SolveFailed,
    }
}

/// The error of the mesh as an error of the hexahedron.
pub(crate) fn to_hexa(e: Error) -> hexa::Error {
    match e {
        Error::InvalidMaterial => hexa::Error::InvalidMaterial,
        Error::InvalidGeometry | Error::InvalidLayer => hexa::Error::InvalidGeometry,
        Error::InvalidInput | Error::NotEvaluated => hexa::Error::InvalidInput,
        Error::Degenerate => hexa::Error::Degenerate,
        Error::NumericalFailure => hexa::Error::NumericalFailure,
        Error::SolveFailed => hexa::Error::SolveFailed,
    }
}

/// `ChElementShellReissner4` as the mesh steps it: the matrices of the state of the last force evaluation are kept.
#[derive(Clone, Debug)]
pub struct ReissnerShell {
    element: shell_reissner::Element,
    matrices: Option<Matrices>,
    compiled_quirks: bool,
}

impl ReissnerShell {
    /// Wrap an element set up on its reference nodes.
    pub fn new(element: shell_reissner::Element) -> Self {
        Self {
            element,
            matrices: None,
            compiled_quirks: false,
        }
    }

    /// The same element with the compiled gravity of Chrono, twice the weight
    /// ([`shell_reissner::Element::gravity_forces`]).
    pub fn with_compiled_quirks(mut self, compiled_quirks: bool) -> Self {
        self.compiled_quirks = compiled_quirks;
        self
    }

    /// The wrapped element.
    pub fn element(&self) -> &shell_reissner::Element {
        &self.element
    }
}

/// The error of the Reissner shell as an error of the mesh.
pub(crate) fn from_reissner(e: shell_reissner::Error) -> Error {
    match e {
        shell_reissner::Error::InvalidMaterial => Error::InvalidMaterial,
        shell_reissner::Error::InvalidLayer => Error::InvalidLayer,
        shell_reissner::Error::InvalidGeometry => Error::InvalidGeometry,
        shell_reissner::Error::InvalidInput => Error::InvalidInput,
        shell_reissner::Error::Degenerate => Error::Degenerate,
        shell_reissner::Error::NumericalFailure => Error::NumericalFailure,
        shell_reissner::Error::SolveFailed => Error::SolveFailed,
    }
}

/// The error of the mesh as an error of the Reissner shell.
pub(crate) fn to_reissner(e: Error) -> shell_reissner::Error {
    match e {
        Error::InvalidMaterial => shell_reissner::Error::InvalidMaterial,
        Error::InvalidLayer => shell_reissner::Error::InvalidLayer,
        Error::InvalidGeometry => shell_reissner::Error::InvalidGeometry,
        Error::InvalidInput | Error::NotEvaluated => shell_reissner::Error::InvalidInput,
        Error::Degenerate => shell_reissner::Error::Degenerate,
        Error::NumericalFailure => shell_reissner::Error::NumericalFailure,
        Error::SolveFailed => shell_reissner::Error::SolveFailed,
    }
}

/// The Reissner node of seven position and six velocity coordinates.
pub(crate) fn reissner_node(x: &[f64], v: &[f64]) -> Node {
    Node {
        position: Vec3::new(x[0], x[1], x[2]),
        rotation: Quat::new(x[3], x[4], x[5], x[6]),
        velocity: Vec3::new(v[0], v[1], v[2]),
        angular_velocity: Vec3::new(v[3], v[4], v[5]),
    }
}

fn vec3s<const N: usize>(a: &[f64]) -> [Vec3; N] {
    std::array::from_fn(|i| Vec3::new(a[3 * i], a[3 * i + 1], a[3 * i + 2]))
}

fn flatten<const N: usize>(a: [Vec3; N]) -> Vec<f64> {
    a.iter().flat_map(|v| [v.x, v.y, v.z]).collect()
}

/// A shell with its current coordinates, as `ChLoaderPressure` reads it.
pub(crate) enum PressureShell<'a> {
    /// `ChElementShellANCF_3423` and its 24 coordinates.
    Ancf4(&'a crate::shell_ancf::Element, &'a [f64; 24]),
    /// `ChElementShellANCF_3833` and its 72 coordinates.
    Ancf8(&'a Solid, &'a [f64]),
    /// `ChElementShellReissner4` and its nodes.
    Reissner(&'a shell_reissner::Element, &'a [Node; 4]),
}

/// `ComputeNF` of a shell at the surface coordinates `(u, v)` for the field load `f` (force, then torque): `N^T f` and
/// `detJ`.
fn shell_nf(shell: &PressureShell, u: f64, v: f64, f: &[f64; 6]) -> Result<(Vec<f64>, f64), Error> {
    Ok(match shell {
        PressureShell::Ancf4(e, x) => {
            let (nf, det) = e.surface_load(x, u, v, f)?;
            (nf.to_vec(), det)
        }
        PressureShell::Ancf8(e, x) => e.load(x, [u, v, 0.], f, true)?,
        PressureShell::Reissner(e, _) => {
            let (nf, det) = e.nodal_load(u, v, f, false);
            (nf.to_vec(), det)
        }
    })
}

/// `ChLoaderUVatomic::ComputeQ` of `ChLoaderForceOnSurface`: `N(u, v)^T F` for the world force `force` at `(u, v)`.
pub(crate) fn surface_point_load(
    shell: PressureShell,
    u: f64,
    v: f64,
    force: [f64; 3],
) -> Result<Vec<f64>, Error> {
    let (q, _) = shell_nf(&shell, u, v, &[force[0], force[1], force[2], 0., 0., 0.])?;
    if q.iter().all(|a| a.is_finite()) {
        Ok(q)
    } else {
        Err(Error::NumericalFailure)
    }
}

/// Generalized load of `ChLoaderPressure` with the pressure `pressure` (Pa) on a shell:
/// `ChLoaderUVdistributed::ComputeQ` over `points` x `points` Gauss points of `F = -pressure n`, `n` the unit
/// normal of the current mid-surface (`ComputeNormal`), times the area factor of `ComputeNF`. A non-stiff load
/// (`IsStiff` false, the default) adds no Jacobian.
pub(crate) fn pressure_load(
    shell: PressureShell,
    pressure: f64,
    points: usize,
) -> Result<Vec<f64>, Error> {
    let rule = crate::quadrature::GaussLegendre::new(points).ok_or(Error::InvalidInput)?;
    let force = |n: [f64; 3]| {
        [
            -pressure * n[0],
            -pressure * n[1],
            -pressure * n[2],
            0.,
            0.,
            0.,
        ]
    };
    let mut q: Vec<f64> = Vec::new();
    for &[u, wu] in rule.points() {
        for &[v, wv] in rule.points() {
            let normal = match &shell {
                PressureShell::Ancf4(e, x) => e.normal(u, v, x)?,
                PressureShell::Ancf8(e, x) => e.normal(x, u, v)?,
                PressureShell::Reissner(e, nodes) => {
                    let n = e.normal(nodes, u, v);
                    [n.x, n.y, n.z]
                }
            };
            let (nf, det) = shell_nf(&shell, u, v, &force(normal))?;
            q.resize(nf.len(), 0.);
            let scale = det * wu * wv;
            for (acc, value) in q.iter_mut().zip(&nf) {
                *acc += value * scale;
            }
        }
    }
    if q.iter().all(|a| a.is_finite()) {
        Ok(q)
    } else {
        Err(Error::NumericalFailure)
    }
}

impl ancf_core::Element for Element {
    fn keep_reference(&mut self, x: &[f64], v: &[f64]) -> Result<bool, Error> {
        match self {
            Self::Bar(_) | Self::Euler(_) | Self::Iga(_) | Self::ShellAncf(_) => Ok(true),
            Self::Tetra(t) => {
                let volume = crate::tetra::shape_gradients(vec3s(x))
                    .ok_or(Error::NumericalFailure)?
                    .0;
                let kept = t.tetra.clone().with_volume(volume);
                t.tetra = kept.map_err(|_| Error::NumericalFailure)?;
                t.frozen = None;
                Ok(true)
            }
            Self::Hexa(_) => Err(Error::InvalidInput),
            Self::Cable(c) => {
                c.state = None;
                if c.cable.set_neutral_state(vec3s(x), vec3s(v)) {
                    Ok(true)
                } else {
                    Err(Error::NumericalFailure)
                }
            }
            _ => Ok(false),
        }
    }

    fn internal_state(&self) -> Vec<f64> {
        match self {
            Self::ShellAncf(e) => MeshElement::internal_state(&**e),
            _ => Vec::new(),
        }
    }

    fn load_internal_state(&mut self, block: &[f64]) -> Result<(), Error> {
        match self {
            Self::ShellAncf(e) => MeshElement::load_internal_state(&mut **e, block),
            _ if block.is_empty() => Ok(()),
            _ => Err(Error::InvalidInput),
        }
    }

    fn node_count(&self) -> usize {
        match self {
            Self::Tetra(_) | Self::Reissner(_) => 4,
            Self::Hexa(h) => h.element.kind().nodes(),
            Self::Bar(_) | Self::Cable(_) | Self::Euler(_) => 2,
            Self::Iga(e) => e.beam().basis().degree() + 1,
            Self::ShellAncf(e) => MeshElement::node_count(&**e),
            Self::Solid(e) => MeshElement::node_count(&**e),
        }
    }

    fn node_dofs(&self) -> usize {
        match self {
            Self::Tetra(_) | Self::Hexa(_) | Self::Bar(_) => 3,
            Self::Cable(_) => 6,
            Self::Reissner(_) | Self::Euler(_) | Self::Iga(_) => 7,
            Self::ShellAncf(e) => MeshElement::node_dofs(&**e),
            Self::Solid(e) => MeshElement::node_dofs(&**e),
        }
    }

    fn slot_dofs(&self, slot: usize) -> usize {
        match self {
            Self::ShellAncf(e) => MeshElement::slot_dofs(&**e, slot),
            Self::Solid(e) => MeshElement::slot_dofs(&**e, slot),
            _ => self.node_dofs(),
        }
    }

    fn slot_rotates(&self, _slot: usize) -> bool {
        matches!(self, Self::Reissner(_) | Self::Euler(_) | Self::Iga(_))
    }

    fn surface_element(&self, ids: &[usize]) -> SurfaceElement {
        let hexahedron = || ids.first_chunk().map(|n| SurfaceElement::Hexahedron(*n));
        match self {
            Self::Tetra(_) => ids.first_chunk().map(|n| SurfaceElement::Tetrahedron(*n)),
            Self::Hexa(_) => hexahedron(),
            Self::ShellAncf(_) | Self::Reissner(_) => Some(SurfaceElement::Shell),
            Self::Solid(e) => match (MeshElement::node_count(&**e), MeshElement::node_dofs(&**e)) {
                // ChElementHexaANCF_3843, the shells 3443 and 3833, and the beams 3243 and 3333.
                (8, 12) => hexahedron(),
                (4 | 8, _) => Some(SurfaceElement::Shell),
                _ => None,
            },
            Self::Bar(_) | Self::Cable(_) | Self::Euler(_) | Self::Iga(_) => None,
        }
        .unwrap_or(SurfaceElement::Other)
    }

    fn reports_nodal_mass(&self) -> bool {
        match self {
            Self::Tetra(_) | Self::Bar(_) | Self::ShellAncf(_) | Self::Euler(_) | Self::Iga(_) => {
                true
            }
            Self::Solid(e) => MeshElement::reports_nodal_mass(&**e),
            Self::Reissner(_) | Self::Cable(_) | Self::Hexa(_) => false,
        }
    }

    fn uses_accelerations(&self) -> bool {
        matches!(self, Self::Euler(_) | Self::Iga(_))
    }

    fn set_accelerations(&mut self, a: &[f64]) {
        match self {
            Self::Euler(e) => e.set_accelerations(a),
            Self::Iga(e) => e.set_accelerations(a),
            _ => {}
        }
    }

    fn internal_forces(&mut self, x: &[f64], v: &[f64]) -> Result<Vec<f64>, Error> {
        match self {
            Self::Tetra(t) => {
                if x.len() != 12 || v.len() != 12 {
                    return Err(Error::InvalidInput);
                }
                let (positions, velocities) = (vec3s::<4>(x), vec3s::<4>(v));
                let (state, frozen) = t
                    .tetra
                    .frozen_response(positions, t.reference)
                    .map_err(|_| Error::NumericalFailure)?;
                let (damping, _) = t
                    .tetra
                    .rayleigh_tangent(positions, velocities, t.damping, 0., 0.)
                    .map_err(|_| Error::NumericalFailure)?;
                t.frozen = Some(frozen);
                Ok(flatten(std::array::from_fn::<Vec3, 4, _>(|i| {
                    state.forces[i] + damping[i]
                })))
            }
            Self::Hexa(h) => {
                let n = h.element.kind().dofs();
                if x.len() != n || v.len() != n {
                    return Err(Error::InvalidInput);
                }
                let (positions, velocities) = (point_list(x), point_list(v));
                let state = h
                    .element
                    .corotated(&positions, &velocities)
                    .map_err(from_hexa)?;
                h.positions = Some(positions);
                Ok(state.forces.iter().flat_map(|f| [f.x, f.y, f.z]).collect())
            }
            Self::Bar(b) => {
                if x.len() != 6 || v.len() != 6 {
                    return Err(Error::InvalidInput);
                }
                let nodes = bar_nodes(vec3s(x), vec3s(v));
                let (axis, state) = b.bar.evaluate(&nodes).map_err(from_bar)?;
                b.nodes = Some(nodes);
                Ok(flatten([axis * state.force, -axis * state.force]))
            }
            Self::ShellAncf(e) => MeshElement::internal_forces(&mut **e, x, v),
            Self::Solid(e) => MeshElement::internal_forces(&mut **e, x, v),
            Self::Reissner(s) => {
                if x.len() != 28 || v.len() != 24 {
                    return Err(Error::InvalidInput);
                }
                let nodes: [Node; 4] =
                    std::array::from_fn(|i| reissner_node(&x[7 * i..], &v[6 * i..]));
                let forces = s.element.internal_forces(&nodes).map_err(from_reissner)?;
                s.matrices = Some(s.element.matrices(&nodes).map_err(from_reissner)?);
                Ok(forces.to_vec())
            }
            Self::Cable(c) => {
                if x.len() != 12 || v.len() != 12 {
                    return Err(Error::InvalidInput);
                }
                let (q, w) = (vec3s::<4>(x), vec3s::<4>(v));
                let f = c.cable.internal_forces(q, w);
                c.state = Some((q, w));
                Ok(f.ok_or(Error::NumericalFailure)?.to_vec())
            }
            Self::Euler(e) => e.internal_forces(x, v),
            Self::Iga(e) => e.internal_forces(x, v),
        }
    }

    fn krm(&self, k: f64, r: f64, m: f64) -> Result<Vec<f64>, Error> {
        if ![k, r, m].iter().all(|f| f.is_finite()) {
            return Err(Error::InvalidInput);
        }
        match self {
            Self::Tetra(t) => {
                let frozen = t.frozen.as_ref().ok_or(Error::NotEvaluated)?;
                let stiffness = k + r * t.damping.beta;
                let mass = (m + r * t.damping.alpha) * t.tetra.nodal_mass();
                let mut h = Vec::with_capacity(144);
                for (i, row) in frozen.iter().enumerate() {
                    h.extend(
                        row.iter()
                            .enumerate()
                            .map(|(j, a)| stiffness * a + if i == j { mass } else { 0. }),
                    );
                }
                Ok(h)
            }
            Self::Hexa(h) => {
                let positions = h.positions.as_ref().ok_or(Error::NotEvaluated)?;
                h.element.krm(positions, k, r, m).map_err(from_hexa)
            }
            Self::Bar(b) => {
                let nodes = b.nodes.as_ref().ok_or(Error::NotEvaluated)?;
                let h = b.bar.krm(nodes, k, r, m).map_err(from_bar)?;
                Ok(h.concat())
            }
            Self::ShellAncf(e) => MeshElement::krm(&**e, k, r, m),
            Self::Solid(e) => MeshElement::krm(&**e, k, r, m),
            Self::Reissner(s) => {
                let x = s.matrices.as_ref().ok_or(Error::NotEvaluated)?;
                let mut h = Vec::with_capacity(576);
                for i in 0..24 {
                    h.extend(
                        (0..24).map(|j| {
                            k * x.stiffness[i][j] + r * x.damping[i][j] + m * x.mass[i][j]
                        }),
                    );
                }
                Ok(h)
            }
            Self::Cable(c) => {
                let (q, w) = c.state.ok_or(Error::NotEvaluated)?;
                let h = c.cable.krm(q, w, k, r, m);
                Ok(h.ok_or(Error::NumericalFailure)?.concat())
            }
            Self::Euler(e) => e.krm(k, r, m),
            Self::Iga(e) => e.krm(k, r, m),
        }
    }

    fn surface_force(&self, x: &[f64], u: f64, v: f64, force: [f64; 3]) -> Result<Vec<f64>, Error> {
        match self {
            Self::ShellAncf(e) => {
                let x: &[f64; 24] = x.try_into().map_err(|_| Error::InvalidInput)?;
                surface_point_load(PressureShell::Ancf4(e, x), u, v, force)
            }
            Self::Solid(e)
                if MeshElement::node_count(&**e) == 8 && MeshElement::node_dofs(&**e) == 9 =>
            {
                surface_point_load(PressureShell::Ancf8(e, x), u, v, force)
            }
            Self::Reissner(s) => {
                if x.len() != 28 {
                    return Err(Error::InvalidInput);
                }
                let nodes: [Node; 4] =
                    std::array::from_fn(|i| reissner_node(&x[7 * i..], &[0.; 6]));
                surface_point_load(PressureShell::Reissner(&s.element, &nodes), u, v, force)
            }
            _ => Err(Error::InvalidInput),
        }
    }

    fn face_pressure_forces(
        &self,
        x: &[f64],
        face: usize,
        pressure: f64,
        points: usize,
        compiled_quirks: bool,
    ) -> Result<Vec<f64>, Error> {
        if let Self::Hexa(h) = self {
            let positions = point_list(x);
            let jacobian = if compiled_quirks {
                hexa::Jacobian::Chrono
            } else {
                hexa::Jacobian::Exact
            };
            let q = h
                .element
                .face_pressure(face, &positions, pressure, points, jacobian)
                .map_err(from_hexa)?;
            return Ok(q.iter().flat_map(|f| [f.x, f.y, f.z]).collect());
        }
        let Self::Tetra(_) = self else {
            return Err(Error::InvalidInput);
        };
        if x.len() != 12 {
            return Err(Error::InvalidInput);
        }
        let positions = std::array::from_fn(|i| Vec3::new(x[3 * i], x[3 * i + 1], x[3 * i + 2]));
        let load = crate::element_load::Pressure {
            pressure,
            points,
            stiff: false,
            compiled_quirks,
        };
        let q = load
            .tetra_face_forces(positions, face)
            .map_err(|_| Error::InvalidInput)?;
        Ok(q.iter().flat_map(|f| [f.x, f.y, f.z]).collect())
    }

    fn pressure_forces(&self, x: &[f64], pressure: f64, points: usize) -> Result<Vec<f64>, Error> {
        match self {
            Self::ShellAncf(e) => {
                let x: &[f64; 24] = x.try_into().map_err(|_| Error::InvalidInput)?;
                pressure_load(PressureShell::Ancf4(e, x), pressure, points)
            }
            Self::Solid(e)
                if MeshElement::node_count(&**e) == 8 && MeshElement::node_dofs(&**e) == 9 =>
            {
                pressure_load(PressureShell::Ancf8(e, x), pressure, points)
            }
            Self::Reissner(s) => {
                if x.len() != 28 {
                    return Err(Error::InvalidInput);
                }
                let nodes: [Node; 4] =
                    std::array::from_fn(|i| reissner_node(&x[7 * i..], &[0.; 6]));
                pressure_load(
                    PressureShell::Reissner(&s.element, &nodes),
                    pressure,
                    points,
                )
            }
            _ => Err(Error::InvalidInput),
        }
    }

    fn gravity_forces(&self, g: [f64; 3]) -> Result<Vec<f64>, Error> {
        match self {
            Self::Tetra(t) => {
                let w = Vec3::new(g[0], g[1], g[2]) * t.tetra.nodal_mass();
                Ok(flatten([w; 4]))
            }
            Self::Hexa(h) => {
                let w = h
                    .element
                    .gravity_forces(Vec3::new(g[0], g[1], g[2]), 1)
                    .map_err(from_hexa)?;
                Ok(w.iter().flat_map(|f| [f.x, f.y, f.z]).collect())
            }
            Self::Bar(_) => Ok(vec![0.; 6]),
            Self::ShellAncf(e) => MeshElement::gravity_forces(&**e, g),
            Self::Solid(e) => MeshElement::gravity_forces(&**e, g),
            Self::Reissner(s) => {
                let g = Vec3::new(g[0], g[1], g[2]);
                Ok(s.element.gravity_forces(g, s.compiled_quirks).to_vec())
            }
            Self::Cable(c) => {
                let f = c.cable.gravity_forces(Vec3::new(g[0], g[1], g[2]));
                Ok(f.ok_or(Error::NumericalFailure)?.to_vec())
            }
            Self::Euler(e) => e.gravity_forces(g),
            Self::Iga(e) => e.gravity_forces(g),
        }
    }
}

/// Points of a flat coordinate list, three values each.
fn point_list(a: &[f64]) -> Vec<Vec3> {
    a.as_chunks::<3>()
        .0
        .iter()
        .map(|&[x, y, z]| Vec3::new(x, y, z))
        .collect()
}

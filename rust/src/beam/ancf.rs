//! Three-dimensional chains of `ChElementCableANCF` elements with a
//! consistent mass matrix and linearized implicit Euler dynamics.
//!
//! Each node has a world position and a material derivative of position
//! (slope), both with three unrestricted Cartesian components. Slopes are
//! not rotations and must not be normalized during integration.

use super::chain::{self, Equation};
use crate::{
    math::{Quat, Vec3},
    mbd_matrix::Matrix33,
    quadrature::GaussLegendre,
};

/// Uniform circular section. Damping is the strain-rate multiplier passed
/// to `ChElementCableANCF::SetAlphaDamp`.
#[derive(Clone, Copy, Debug)]
pub struct Section {
    pub diameter: f64,
    pub density: f64,
    pub young: f64,
    pub damping: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Node {
    pub position: Vec3,
    pub slope: Vec3,
    /// Hold position and slope at their initial values.
    pub fixed: bool,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct State {
    pub position: Vec3,
    pub slope: Vec3,
    pub velocity: Vec3,
    pub slope_rate: Vec3,
    /// Last world support force on this node. Zero at free nodes.
    pub reaction: Vec3,
    /// Generalized support force conjugate to slope (not a torque).
    pub slope_reaction: Vec3,
}

type Block = [Vec3; 4];

#[derive(Clone, Debug)]
pub(crate) struct Element {
    length: f64,
    axial: f64,
    bending: f64,
    damping: f64,
    mass: [[f64; 4]; 4],
    gravity: [f64; 4],
    reference: Block,
}

#[derive(Clone, Debug)]
pub(crate) struct Rules {
    axial: GaussLegendre,
    bending: GaussLegendre,
}

impl Rules {
    pub(crate) fn new() -> Option<Self> {
        Some(Self {
            axial: GaussLegendre::new(5)?,
            bending: GaussLegendre::new(3)?,
        })
    }
}

fn interpolate(d: Block, n: [f64; 4]) -> Vec3 {
    d[0] * n[0] + d[1] * n[1] + d[2] * n[2] + d[3] * n[3]
}

fn coordinates(states: &[State]) -> (Block, Block) {
    let a = states[0];
    let b = states[1];
    (
        [a.position, a.slope, b.position, b.slope],
        [a.velocity, a.slope_rate, b.velocity, b.slope_rate],
    )
}

impl Element {
    pub(crate) fn at_rest(section: Section, states: &[State], rules: &Rules) -> Option<Self> {
        Self::new(section, coordinates(states).0, rules)
    }

    pub(crate) fn validate(&self, states: &[State], rules: &Rules) -> Option<()> {
        let (q, v) = coordinates(states);
        self.force(q, v, rules)?;
        Some(())
    }

    pub(crate) fn equation(
        &self,
        states: &[State],
        rules: &Rules,
        dt: f64,
        gravity: Vec3,
    ) -> Option<Equation> {
        let (q, v) = coordinates(states);
        let f = self.force(q, v, rules)?;
        let tangent = self.tangent(q, v, f, rules, dt)?;
        let rhs = std::array::from_fn(|i| {
            interpolate(v, self.mass[i]) + (f[i] + gravity * self.gravity[i]) * dt
        });
        Some(Equation { tangent, rhs })
    }

    fn new(section: Section, q: Block, rules: &Rules) -> Option<Self> {
        Self::from_section(&CableSection::circular(section), q, rules)
    }

    // ChElementCableANCF::SetupInitial and ComputeMassMatrix, in the
    // compiled operation order.
    fn from_section(section: &CableSection, q: Block, rules: &Rules) -> Option<Self> {
        let l = (q[2] - q[0]).norm_squared().sqrt();
        let axial = section.young * section.area * l;
        let bending = section.young * section.inertia * l;
        let m = section.density * section.area * l;
        let ml = m * l;
        let ml2 = ml * l;
        let mass = l * section.area * section.density;
        if ![axial, bending, m, ml, ml2].iter().all(|x| x.is_normal()) {
            return None;
        }
        let mut element = Self {
            length: l,
            axial,
            bending,
            damping: if section.alpha.abs() > 1e-10 {
                section.alpha
            } else {
                0.
            },
            mass: [
                [
                    13. / 35. * m,
                    11. / 210. * ml,
                    9. / 70. * m,
                    -13. / 420. * ml,
                ],
                [
                    11. / 210. * ml,
                    1. / 105. * ml2,
                    13. / 420. * ml,
                    -1. / 140. * ml2,
                ],
                [
                    9. / 70. * m,
                    13. / 420. * ml,
                    13. / 35. * m,
                    -11. / 210. * ml,
                ],
                [
                    -13. / 420. * ml,
                    -1. / 140. * ml2,
                    -11. / 210. * ml,
                    1. / 105. * ml2,
                ],
            ],
            gravity: [
                (1. / 2.) * mass,
                (1. / 12.) * mass * l,
                (1. / 2.) * mass,
                -(1. / 12.) * mass * l,
            ],
            reference: [Vec3::ZERO; 4],
        };
        // SetupInitial subtracts the force of the original configuration,
        // including for cables whose starting centerline is curved.
        element.reference = element.force(q, [Vec3::ZERO; 4], rules)?;
        Some(element)
    }

    fn force(&self, q: Block, v: Block, rules: &Rules) -> Option<Block> {
        let mut axial = [Vec3::ZERO; 4];
        let mut bending = axial;
        let l = self.length;
        for &[point, weight] in rules.axial.points() {
            let n = cable_shape_derivatives(0.5 * (1. + point), l);
            let t = interpolate(q, n);
            let strain = 0.5 * (t.norm_squared() - 1.) + self.damping * t.dot(interpolate(v, n));
            for i in 0..4 {
                axial[i] += t * n[i] * strain * weight;
            }
        }
        for &[point, weight] in rules.bending.points() {
            let x = 0.5 * (1. + point);
            let n = cable_shape_derivatives(x, l);
            let nn = cable_shape_derivatives2(x, l);
            let t = interpolate(q, n);
            let u = interpolate(q, nn);
            let cross = t.cross(u);
            let f = cross.norm_squared().sqrt();
            let speed = t.norm_squared().sqrt();
            let g = speed.powf(3.);
            if !g.is_normal() {
                return None;
            }
            // Differentiate curvature f/g = |t × u| / |t|³. Chrono defines
            // the gradient of the numerator to be zero on a straight line.
            let direction = if f == 0. { Vec3::ZERO } else { cross / f };
            let grad: Block = std::array::from_fn(|i| {
                let df = u.cross(direction) * n[i] + direction.cross(t) * nn[i];
                let dg = t * (3. * speed * n[i]);
                (df * g - dg * f) / (g * g)
            });
            let rate = grad.iter().zip(v).map(|(a, b)| a.dot(b)).sum::<f64>();
            let curvature = f / g + self.damping * rate;
            for i in 0..4 {
                bending[i] += grad[i] * curvature * weight;
            }
        }
        let result: Block = std::array::from_fn(|i| {
            axial[i] * (-0.5 * self.axial) - bending[i] * (0.5 * self.bending) - self.reference[i]
        });
        result.iter().all(|x| x.is_finite()).then_some(result)
    }

    // Chrono uses forward differences, including for damping. Retain the
    // nonsymmetric matrix, since the geometric tangent need not be SPD.
    fn tangent(
        &self,
        q: Block,
        v: Block,
        force: Block,
        rules: &Rules,
        dt: f64,
    ) -> Option<[[f64; 12]; 12]> {
        self.krm(q, v, force, rules, [dt * dt, dt, 1.])
    }

    // ChElementCableANCF::ComputeKRMmatricesGlobal with the factors of K, R
    // and M.
    fn krm(
        &self,
        mut q: Block,
        mut v: Block,
        force: Block,
        rules: &Rules,
        [kfactor, rfactor, mfactor]: [f64; 3],
    ) -> Option<[[f64; 12]; 12]> {
        const H: f64 = 1e-8;
        let mut matrix = [[0.; 12]; 12];
        for (velocity, scale) in [(false, kfactor), (true, rfactor)] {
            if velocity && self.damping == 0. {
                break;
            }
            for j in 0..12 {
                let field = if velocity { &mut v } else { &mut q };
                field[j / 3][j % 3] += H;
                let next = self.force(q, v, rules)?;
                let field = if velocity { &mut v } else { &mut q };
                field[j / 3][j % 3] -= H;
                for (i, row) in matrix.iter_mut().enumerate() {
                    row[j] += (force[i / 3][i % 3] - next[i / 3][i % 3]) * (1. / H) * scale;
                }
            }
        }
        for (i, row) in matrix.iter_mut().enumerate() {
            for j in 0..4 {
                row[3 * j + i % 3] += mfactor * self.mass[i / 3][j];
            }
        }
        matrix
            .iter()
            .flatten()
            .all(|x| x.is_finite())
            .then_some(matrix)
    }
}

/// `ChBeamSectionCableANCF`: a cable section without torsional stiffness,
/// with the same bending inertia about both section axes. SI units: area in
/// m², inertia in m⁴, Young's modulus in Pa, density in kg/m³.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CableSection {
    pub area: f64,
    /// Second moment of area about Y and about Z.
    pub inertia: f64,
    pub young: f64,
    pub density: f64,
    /// `SetRayleighDamping`. Stored as in Chrono, where
    /// `ChElementCableANCF` never reads it; use [`CableSection::alpha`].
    pub rayleigh_damping: f64,
    /// Strain-rate damping multiplier in s, `ChElementCableANCF::SetAlphaDamp`.
    /// Chrono enables damping when `|alpha| > 1e-10`, so a negative value
    /// gives negative damping, as compiled.
    pub alpha: f64,
}

impl Default for CableSection {
    /// The constructor defaults: E = 1e7 Pa, 1000 kg/m³, Rayleigh ratio 0.01
    /// and a diameter of 0.01 m. Alpha is the element default 0.
    fn default() -> Self {
        Self {
            young: 1e7,
            density: 1000.,
            rayleigh_damping: 0.01,
            alpha: 0.,
            ..Self::with_diameter(0.01)
        }
    }
}

impl CableSection {
    /// `SetDiameter`: area and inertia of a full circle; other fields are the
    /// defaults.
    pub fn with_diameter(diameter: f64) -> Self {
        let r = 0.5 * diameter;
        Self {
            area: std::f64::consts::PI * r.powi(2),
            inertia: (std::f64::consts::PI / 4.0) * r.powi(4),
            young: 1e7,
            density: 1000.,
            rayleigh_damping: 0.01,
            alpha: 0.,
        }
    }

    fn circular(section: Section) -> Self {
        Self {
            young: section.young,
            density: section.density,
            alpha: section.damping,
            ..Self::with_diameter(section.diameter)
        }
    }

    fn valid(&self) -> bool {
        [self.area, self.inertia, self.young, self.density]
            .iter()
            .all(|&x| x.is_finite() && x > 0.)
            && self.rayleigh_damping.is_finite()
            && self.alpha.is_finite()
    }
}

/// `ChElementCableANCF`: one two-node cable element. Coordinates are
/// ordered position A, slope A, position B, slope B (12 values); the
/// reference configuration fixes the rest length and the force that
/// `SetupInitial` subtracts.
#[derive(Clone, Debug)]
pub struct CableElement {
    element: Element,
    rules: Rules,
    section: CableSection,
    reference: [Vec3; 4],
    compiled_quirks: bool,
}

/// Cubic Hermite shape functions of `ChElementCableANCF::ShapeFunctions`,
/// at `xi` in 0..1 for an element of length `l`.
pub fn cable_shape(xi: f64, l: f64) -> [f64; 4] {
    [
        1. - 3. * xi.powi(2) + 2. * xi.powf(3.),
        l * (xi - 2. * xi.powi(2) + xi.powf(3.)),
        3. * xi.powi(2) - 2. * xi.powf(3.),
        l * (-xi.powi(2) + xi.powf(3.)),
    ]
}

/// `ShapeFunctionsDerivatives`: derivatives with respect to arc length.
pub fn cable_shape_derivatives(xi: f64, l: f64) -> [f64; 4] {
    let a = (6.0 * xi.powi(2) - 6.0 * xi) / l;
    [
        a,
        1.0 - 4.0 * xi + 3.0 * xi.powi(2),
        -a,
        -2.0 * xi + 3.0 * xi.powi(2),
    ]
}

/// `ShapeFunctionsDerivatives2`: second derivatives with respect to arc length.
pub fn cable_shape_derivatives2(xi: f64, l: f64) -> [f64; 4] {
    [
        (12. * xi - 6.) / l.powi(2),
        (-4. + 6. * xi) / l,
        (6. - 12. * xi) / l.powi(2),
        (-2. + 6. * xi) / l,
    ]
}

impl CableElement {
    /// Reference coordinates `[position A, slope A, position B, slope B]`.
    /// Rejects a section whose area, inertia, modulus or density is not
    /// positive and finite, non-finite coordinates and coincident end points.
    pub fn new(section: &CableSection, reference: [Vec3; 4]) -> Option<Self> {
        if !section.valid() || !reference.iter().all(|x| x.is_finite()) {
            return None;
        }
        let rules = Rules::new()?;
        let element = Element::from_section(section, reference, &rules)?;
        Some(Self {
            element,
            rules,
            section: *section,
            reference,
            compiled_quirks: false,
        })
    }

    /// The section of the element (`GetSection`).
    pub fn section(&self) -> &CableSection {
        &self.section
    }

    /// Return the compiled result of [`CableElement::section_force_torque`] in place of the documented one.
    pub fn with_compiled_quirks(mut self, on: bool) -> Self {
        self.compiled_quirks = on;
        self
    }

    /// Mass per unit length in kg/m, `GetDensity` (area times density).
    pub fn linear_density(&self) -> f64 {
        self.section.area * self.section.density
    }

    /// Distance between the two end points in m, `GetCurrLength`.
    pub fn current_length(q: [Vec3; 4]) -> f64 {
        (q[2] - q[0]).norm_squared().sqrt()
    }

    /// Distance between the two end points of the reference coordinates in m.
    pub fn reference_length(&self) -> f64 {
        Self::current_length(self.reference)
    }

    /// Rest length in m (`GetRestLength`): the reference length, or the one of
    /// [`CableElement::set_rest_length`].
    pub fn rest_length(&self) -> f64 {
        self.element.length
    }

    /// Set the rest length in m (`SetRestLength`), for example for a cable that is stretched when it is built. The
    /// strains and the shape functions use it. The mass and gravity terms and the reference force that
    /// [`CableElement::internal_forces`] subtracts keep the values of the reference coordinates, as compiled. Returns
    /// false, with the element unchanged, for a length that is not positive and finite or whose stiffness overflows.
    pub fn set_rest_length(&mut self, length: f64) -> bool {
        let s = &self.section;
        let axial = s.young * s.area * length;
        let bending = s.young * s.inertia * length;
        // The second derivatives divide by the square of the length.
        let square = length * length;
        if !(length > 0.
            && [length, square, axial, bending]
                .iter()
                .all(|x| x.is_normal()))
        {
            return false;
        }
        self.element.length = length;
        self.element.axial = axial;
        self.element.bending = bending;
        true
    }

    /// Subtract the forces of the state `q`, `v` from the internal forces from now on, as a second `SetupInitial` does; the
    /// lengths, the mass and the gravity stay. False, with the element unchanged, for a state without a finite force.
    pub(crate) fn set_neutral_state(&mut self, q: [Vec3; 4], v: [Vec3; 4]) -> bool {
        let old = std::mem::replace(&mut self.element.reference, [Vec3::ZERO; 4]);
        let force = self.element.force(q, v, &self.rules);
        self.element.reference = force.unwrap_or(old);
        force.is_some()
    }

    /// Whether strain-rate damping is active.
    pub fn uses_damping(&self) -> bool {
        self.element.damping != 0.
    }

    /// Generalized internal forces in N (and N·m for the slope rows), with
    /// the reference force subtracted (`ComputeInternalForces`).
    pub fn internal_forces(&self, q: [Vec3; 4], v: [Vec3; 4]) -> Option<[f64; 12]> {
        if !q.iter().chain(&v).all(|x| x.is_finite()) {
            return None;
        }
        let f = self.element.force(q, v, &self.rules)?;
        Some(std::array::from_fn(|i| f[i / 3][i % 3]))
    }

    /// `Kfactor K + Rfactor R + Mfactor M` by forward differences with step
    /// 1e-8, as `ComputeKRMmatricesGlobal`. Row-major, 12 x 12.
    pub fn krm(
        &self,
        q: [Vec3; 4],
        v: [Vec3; 4],
        kfactor: f64,
        rfactor: f64,
        mfactor: f64,
    ) -> Option<[[f64; 12]; 12]> {
        if ![kfactor, rfactor, mfactor].iter().all(|x| x.is_finite())
            || !q.iter().chain(&v).all(|x| x.is_finite())
        {
            return None;
        }
        let f = self.element.force(q, v, &self.rules)?;
        self.element
            .krm(q, v, f, &self.rules, [kfactor, rfactor, mfactor])
    }

    /// Consistent mass matrix in kg (`ComputeMmatrixGlobal`).
    pub fn mass_matrix(&self) -> [[f64; 12]; 12] {
        let mut m = [[0.; 12]; 12];
        for (i, row) in m.iter_mut().enumerate() {
            for j in 0..4 {
                row[3 * j + i % 3] = self.element.mass[i / 3][j];
            }
        }
        m
    }

    /// Generalized gravity force for acceleration `g` in m/s²
    /// (`ComputeGravityForces`).
    pub fn gravity_forces(&self, g: Vec3) -> Option<[f64; 12]> {
        let out: [f64; 12] = std::array::from_fn(|i| {
            let c = [g.x, g.y, g.z][i % 3];
            self.element.gravity[i / 3] * c
        });
        out.iter().all(|x| x.is_finite()).then_some(out)
    }

    fn xi(eta: f64) -> Option<f64> {
        (eta.is_finite() && (-1. ..=1.).contains(&eta)).then_some((eta + 1.0) * 0.5)
    }

    /// Point and section rotation at `eta` in -1..1
    /// (`EvaluateSectionFrame`). The section X axis is the tangent; Y is
    /// the world Y direction made orthogonal to it.
    pub fn section_frame(&self, eta: f64, q: [Vec3; 4]) -> Option<(Vec3, Quat)> {
        let xi = Self::xi(eta)?;
        let l = self.rest_length();
        let point = interpolate(q, cable_shape(xi, l));
        let dx = interpolate(q, cable_shape_derivatives(xi, l));
        let dx = dx / dx.norm_squared().sqrt();
        if !point.is_finite() || !dx.is_finite() {
            return None;
        }
        let rotation = Matrix33::from_raw_axis(0, dx, Some(Vec3::Y))?.quaternion()?;
        Some((point, rotation))
    }

    /// Velocity of the section at `eta` (`EvaluateSectionVelocity`). The
    /// angular velocity is always zero in Chrono and is omitted.
    pub fn section_velocity(&self, eta: f64, v: [Vec3; 4]) -> Option<Vec3> {
        let n = cable_shape(Self::xi(eta)?, self.rest_length());
        let out = interpolate(v, n);
        out.is_finite().then_some(out)
    }

    /// `EvaluateSectionStrain`: `|r'|² - 1` (twice the Green axial strain)
    /// and the curvature `|r' × r''| / |r'|³` in 1/m. Chrono leaves the
    /// third component of its output untouched; it is not returned.
    pub fn section_strain(&self, eta: f64, q: [Vec3; 4]) -> Option<[f64; 2]> {
        let xi = Self::xi(eta)?;
        let l = self.rest_length();
        let rx = interpolate(q, cable_shape_derivatives(xi, l));
        let rxx = interpolate(q, cable_shape_derivatives2(xi, l));
        let f = rx.cross(rxx).norm_squared().sqrt();
        let g = rx.norm_squared().sqrt().powf(3.);
        let out = [rx.norm_squared() - 1.0, f / g];
        out.iter().all(|x| x.is_finite()).then_some(out)
    }

    /// Elastic force in N (traction x, shear y, shear z) and moment in N·m (torsion x, bending y, bending z) of the section
    /// at `eta`, in the axes of [`CableElement::section_frame`] (`EvaluateSectionForceTorque`). Both follow from the strain
    /// energy of the element, `E A strain^2 / 2 + E I curvature^2 / 2` for each metre of the reference length, with the
    /// strain and the curvature measured from the reference coordinates: the moment is
    /// `M = E I curvature / |r'|` about the axis `r' x r''`, and the traction `E A strain |r'| - M . curvature`, with the
    /// whole curvature in the last term. They do the work of [`CableElement::internal_forces`]. A cable has no shear force and no torsion. `incoming` holds
    /// the values of the two output arguments before the call: the compiled body is empty ("To be completed"), so
    /// [`CableElement::with_compiled_quirks`] returns them unchanged.
    pub fn section_force_torque(
        &self,
        eta: f64,
        q: [Vec3; 4],
        incoming: [Vec3; 2],
    ) -> Option<[Vec3; 2]> {
        let xi = Self::xi(eta)?;
        if self.compiled_quirks {
            return Some(incoming);
        }
        let strains = |q: [Vec3; 4], l: f64| -> Option<(f64, f64, Vec3)> {
            let rx = interpolate(q, cable_shape_derivatives(xi, l));
            let rxx = interpolate(q, cable_shape_derivatives2(xi, l));
            let speed = rx.norm_squared().sqrt();
            let (_, rotation) = self.section_frame(eta, q)?;
            let curvature = rotation.conjugate().rotate(rx.cross(rxx)) / speed.powf(3.);
            Some((0.5 * (rx.norm_squared() - 1.), speed, curvature))
        };
        let ((e, speed, k), (e0, _, k0)) = (
            strains(q, self.rest_length())?,
            strains(self.reference, self.reference_length())?,
        );
        let s = &self.section;
        let bending = (k - k0) * (s.young * s.inertia / speed);
        let torque = Vec3::new(0., bending.y, bending.z);
        // A stretch at a constant turn for each metre of the reference lowers the curvature.
        let axial = s.young * s.area * (e - e0) * speed - torque.dot(k);
        let force = Vec3::new(axial, 0., 0.);
        (force.is_finite() && torque.is_finite()).then_some([force, torque])
    }

    /// `ComputeNF` for a line load: the generalized load of the force
    /// density `force` at `u` in -1..1 and the Jacobian `L / 2`. With
    /// `volume`, the three-coordinate variant, whose Jacobian is `L / 8`.
    pub fn load(&self, u: f64, force: Vec3, volume: bool) -> Option<([f64; 12], f64)> {
        if !u.is_finite() || !force.is_finite() {
            return None;
        }
        let n = cable_shape((u + 1.) * 0.5, self.rest_length());
        let q: [f64; 12] = std::array::from_fn(|i| n[i / 3] * [force.x, force.y, force.z][i % 3]);
        let mut det = self.rest_length() / 2.0;
        if volume {
            det /= 4.0;
        }
        q.iter().all(|x| x.is_finite()).then_some((q, det))
    }
}

/// A chain of 2–512 nodes, initially at rest. Elements join consecutive
/// nodes in the given order. The reference state and topology are fixed.
pub struct Cable {
    nodes: Vec<State>,
    elements: Vec<Element>,
    rules: Rules,
    active: Vec<Option<usize>>,
    dofs: usize,
    time: f64,
}

impl Cable {
    pub const MAX_NODES: usize = 512;

    /// Every slope must be nonzero. Element lengths are initial chord lengths.
    pub fn new(nodes: &[Node], section: Section) -> Option<Self> {
        if !(2..=Self::MAX_NODES).contains(&nodes.len())
            || ![section.diameter, section.young, section.density]
                .iter()
                .all(|&x| x.is_finite() && x > 0.)
            || !section.damping.is_finite()
            || section.damping < 0.
        {
            return None;
        }
        let mut states = Vec::with_capacity(nodes.len());
        let mut active = Vec::with_capacity(nodes.len());
        let mut dofs = 0;
        for n in nodes {
            if !n.position.is_finite() || !n.slope.norm_squared().is_normal() {
                return None;
            }
            states.push(State {
                position: n.position,
                slope: n.slope,
                ..State::default()
            });
            active.push(if n.fixed {
                None
            } else {
                dofs += 6;
                Some(dofs - 6)
            });
        }
        let rules = Rules::new()?;
        let elements = states
            .windows(2)
            .map(|pair| Element::at_rest(section, pair, &rules))
            .collect::<Option<_>>()?;
        Some(Self {
            nodes: states,
            elements,
            rules,
            active,
            dofs,
            time: 0.,
        })
    }

    pub fn nodes(&self) -> &[State] {
        &self.nodes
    }
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Advance one linearized implicit Euler step. Apply uniform gravity
    /// and either no nodal loads or one world force per node. Invalid input,
    /// singular systems and nonfinite solutions leave the cable unchanged.
    pub fn step(&mut self, dt: f64, gravity: Vec3, loads: &[Vec3]) -> Option<()> {
        let time = self.time + dt;
        if !dt.is_finite()
            || !time.is_finite()
            || time <= self.time
            || !gravity.is_finite()
            || (!loads.is_empty() && loads.len() != self.nodes.len())
            || loads.iter().any(|f| !f.is_finite())
        {
            return None;
        }
        // (M - dt*dF/dv - dt²*dF/dq) v_new = M v_old + dt F.
        // Keep eliminated rows for support reaction recovery.
        let mut rhs = vec![Vec3::ZERO; 2 * self.nodes.len()];
        for (i, &load) in loads.iter().enumerate() {
            rhs[2 * i] = load * dt;
        }
        let equations = self
            .elements
            .iter()
            .enumerate()
            .map(|(e, element)| element.equation(&self.nodes[e..], &self.rules, dt, gravity));
        let velocity = chain::solve(&self.active, self.dofs, &mut rhs, equations)?;
        let mut next = self.nodes.clone();
        for (i, state) in next.iter_mut().enumerate() {
            if let Some(j) = self.active[i] {
                let vec = |k: usize| Vec3::new(velocity[k], velocity[k + 1], velocity[k + 2]);
                state.velocity = vec(j);
                state.slope_rate = vec(j + 3);
                state.position += state.velocity * dt;
                state.slope += state.slope_rate * dt;
                if !state.position.is_finite() || !state.slope.norm_squared().is_normal() {
                    return None;
                }
            } else {
                state.reaction = -rhs[2 * i] / dt;
                state.slope_reaction = -rhs[2 * i + 1] / dt;
                if !state.reaction.is_finite() || !state.slope_reaction.is_finite() {
                    return None;
                }
            }
        }
        for (element, pair) in self.elements.iter().zip(next.windows(2)) {
            element.validate(pair, &self.rules)?;
        }
        self.nodes = next;
        self.time = time;
        Some(())
    }
}

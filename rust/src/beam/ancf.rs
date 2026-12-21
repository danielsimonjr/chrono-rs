//! Three-dimensional chains of `ChElementCableANCF` elements with a
//! consistent mass matrix and linearized implicit Euler dynamics.
//!
//! Each node has a world position and a material derivative of position
//! (slope), both with three unrestricted Cartesian components. Slopes are
//! not rotations and must not be normalized during integration.

use crate::{linear::CsrMatrix, math::Vec3, quadrature::GaussLegendre};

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

pub(crate) struct Element {
    length: f64,
    axial: f64,
    bending: f64,
    damping: f64,
    mass: [[f64; 4]; 4],
    gravity: [f64; 4],
    reference: Block,
}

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

pub(crate) struct Equation {
    pub tangent: [[f64; 12]; 12],
    pub rhs: [Vec3; 4],
}

fn interpolate(d: Block, n: [f64; 4]) -> Vec3 {
    d[0] * n[0] + d[1] * n[1] + d[2] * n[2] + d[3] * n[3]
}

fn derivative(x: f64, l: f64) -> [f64; 4] {
    let xx = x * x;
    let a = (6. * xx - 6. * x) / l;
    [a, 1. - 4. * x + 3. * xx, -a, -2. * x + 3. * xx]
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
        let l = (q[2] - q[0]).norm_squared().sqrt();
        let radius = 0.5 * section.diameter;
        let area = std::f64::consts::PI * radius.powi(2);
        let moment = std::f64::consts::FRAC_PI_4 * radius.powi(4);
        let axial = section.young * area * l;
        let bending = section.young * moment * l;
        let m = section.density * area * l;
        let ml = m * l;
        let ml2 = ml * l;
        if ![axial, bending, m, ml, ml2].iter().all(|x| x.is_normal()) {
            return None;
        }
        let mut element = Self {
            length: l,
            axial,
            bending,
            damping: if section.damping > 1e-10 {
                section.damping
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
            gravity: [m / 2., ml / 12., m / 2., -ml / 12.],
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
            let n = derivative(0.5 * (1. + point), l);
            let t = interpolate(q, n);
            let strain = 0.5 * (t.norm_squared() - 1.) + self.damping * t.dot(interpolate(v, n));
            for i in 0..4 {
                axial[i] += t * n[i] * strain * weight;
            }
        }
        for &[point, weight] in rules.bending.points() {
            let x = 0.5 * (1. + point);
            let n = derivative(x, l);
            let a = (12. * x - 6.) / (l * l);
            let nn = [a, (-4. + 6. * x) / l, -a, (-2. + 6. * x) / l];
            let t = interpolate(q, n);
            let u = interpolate(q, nn);
            let cross = t.cross(u);
            let f = cross.norm_squared().sqrt();
            let speed = t.norm_squared().sqrt();
            let g = speed.powi(3);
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
        mut q: Block,
        mut v: Block,
        force: Block,
        rules: &Rules,
        dt: f64,
    ) -> Option<[[f64; 12]; 12]> {
        const H: f64 = 1e-8;
        let mut matrix = [[0.; 12]; 12];
        for (velocity, scale) in [(false, dt * dt), (true, dt)] {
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
                row[3 * j + i % 3] += self.mass[i / 3][j];
            }
        }
        Some(matrix)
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
        let mut entries = Vec::new();
        let mut constrained = Vec::new();
        for (e, element) in self.elements.iter().enumerate() {
            let Equation {
                tangent,
                rhs: local,
            } = element.equation(&self.nodes[e..], &self.rules, dt, gravity)?;
            for i in 0..4 {
                rhs[2 * e + i] += local[i];
            }
            for (i, row) in tangent.iter().enumerate() {
                for (j, &value) in row.iter().enumerate() {
                    if !value.is_finite() {
                        return None;
                    }
                    if value == 0. {
                        continue;
                    }
                    if let Some(col) = self.active[e + j / 6] {
                        let c = col + j % 6;
                        if let Some(r) = self.active[e + i / 6] {
                            entries.push((r + i % 6, c, value));
                        } else {
                            constrained.push((6 * e + i, c, value));
                        }
                    }
                }
            }
        }
        let mut velocity = vec![0.; self.dofs];
        for (node, &offset) in self.active.iter().enumerate() {
            if let Some(i) = offset {
                for j in 0..6 {
                    velocity[i + j] = rhs[2 * node + j / 3][j % 3];
                }
            }
        }
        if self.dofs > 0 {
            velocity = CsrMatrix::from_triplets(self.dofs, entries)
                .ok()?
                .factor_lu_with_limit(64 * self.dofs)
                .ok()?
                .solve(&velocity)
                .ok()?;
        }
        for (row, col, value) in constrained {
            rhs[row / 3][row % 3] -= value * velocity[col];
        }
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

use super::{Element, Factors, Member, MemberOptions, MemberSection, Response, State};
use crate::{
    ancf_core::Error,
    math::{Frame, Quat, Vec3},
};

/// `ChElementBeamEuler` between two `ChNodeFEAxyzrot` nodes of a [`crate::fea::step::Mesh`], the element of [`super::Motion`]
/// with the state of its last force evaluation. Element coordinates: position (m) and unit quaternion of each node, then
/// world velocity (m/s) and local angular velocity (rad/s) of each node.
#[derive(Clone, Debug)]
pub struct EulerBeam {
    element: Element,
    accelerations: [(Vec3, Vec3); 2],
    state: Option<([State; 2], Response)>,
}

fn vector(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

impl EulerBeam {
    /// The beam that `ChBuilderBeamEuler` makes between two nodes at the frames `nodes`: `up` sets the Y axis of the
    /// section. Refuses a section without positive finite rigidities, coincident nodes and an `up` along the beam.
    pub fn new(nodes: [Frame; 2], up: Vec3, section: MemberSection) -> Result<Self, Error> {
        let finite = |f: &Frame| {
            f.position.is_finite()
                && f.rotation.is_finite()
                && (f.rotation.norm() - 1.).abs() <= 1e-9
        };
        if !nodes.iter().all(finite) || !up.is_finite() {
            return Err(Error::InvalidInput);
        }
        let states = nodes.map(|f| State {
            position: f.position,
            rotation: f.rotation,
            velocity: Vec3::ZERO,
            spin: Vec3::ZERO,
            reaction: Default::default(),
        });
        let member = Member {
            nodes: [0, 1],
            up,
            section,
        };
        Ok(Self {
            element: Element::new(&states, member, false).ok_or(Error::InvalidInput)?,
            accelerations: [(Vec3::ZERO, Vec3::ZERO); 2],
            state: None,
        })
    }

    /// `SetDisableCorotate`, `SetUseGeometricStiffness`, `SetForceSymmetricStiffness` and `SetUseNumericalDiffForKR`.
    pub fn with_options(mut self, options: MemberOptions) -> Self {
        self.element.options = options;
        self
    }

    /// `SetNodeAreferenceRot` and `SetNodeBreferenceRot`: the rotation of each node relative to the element axes.
    /// [`EulerBeam::new`] sets those of the reference frames of the nodes. None for a rotation that is not a unit
    /// quaternion (to 1e-9).
    pub fn with_node_rotations(mut self, ends: [Quat; 2]) -> Option<Self> {
        let unit = |q: &Quat| q.is_finite() && (q.norm() - 1.).abs() <= 1e-9;
        ends.iter().all(unit).then_some(())?;
        self.element.ends = ends;
        Some(self)
    }

    /// Rest length in m (`GetRestLength`).
    pub fn rest_length(&self) -> f64 {
        self.element.length
    }

    pub(crate) fn set_accelerations(&mut self, a: &[f64]) {
        for (i, node) in self.accelerations.iter_mut().enumerate() {
            *node = (vector(&a[6 * i..]), vector(&a[6 * i + 3..]));
        }
    }

    pub(crate) fn internal_forces(&mut self, x: &[f64], v: &[f64]) -> Result<Vec<f64>, Error> {
        if x.len() != 14 || v.len() != 12 {
            return Err(Error::InvalidInput);
        }
        let nodes: [State; 2] = std::array::from_fn(|i| {
            let (x, v) = (&x[7 * i..], &v[6 * i..]);
            State {
                position: vector(x),
                rotation: Quat::new(x[3], x[4], x[5], x[6]),
                velocity: vector(v),
                spin: vector(&v[3..]),
                reaction: Default::default(),
            }
        });
        let response = self
            .element
            .response(&nodes)
            .ok_or(Error::NumericalFailure)?;
        let loads = response.internal.iter().flat_map(|l| [l.force, l.torque]);
        let f = loads.flat_map(|v| [v.x, v.y, v.z]).collect();
        self.state = Some((nodes, response));
        Ok(f)
    }

    pub(crate) fn krm(&self, k: f64, r: f64, m: f64) -> Result<Vec<f64>, Error> {
        let (nodes, response) = self.state.as_ref().ok_or(Error::NotEvaluated)?;
        let factors = Factors { k, r, m, dt: None };
        let sum = self
            .element
            .matrices(nodes, response, &self.accelerations, factors)
            .ok_or(Error::NumericalFailure)?;
        Ok(sum.0.concat())
    }

    /// `ComputeGravityForces`: the mass matrix times the acceleration `g` of both nodes.
    pub(crate) fn gravity_forces(&self, g: [f64; 3]) -> Result<Vec<f64>, Error> {
        let mass = self.krm(0., 0., 1.)?;
        Ok((0..12)
            .map(|i| {
                (0..2)
                    .map(|n| (0..3).map(|a| mass[12 * i + 6 * n + a] * g[a]).sum::<f64>())
                    .sum()
            })
            .collect())
    }
}

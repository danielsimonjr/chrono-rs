//! `ChElementBeamIGA` as an element of [`crate::fea::step::Mesh`].
use super::{Acceleration, Iga, Krm, Load, Node};
use crate::{
    ancf_core::Error,
    math::{Frame, Quat, Vec3},
};

/// A span between `ChNodeFEAxyzrot` control nodes with the state of its last force evaluation. Element coordinates:
/// position (m) and unit quaternion of each node, then world velocity (m/s) and local angular velocity (rad/s) of each.
#[derive(Clone, Debug)]
pub struct MeshIga {
    beam: Iga,
    accelerations: Vec<Acceleration>,
    state: Option<Vec<Node>>,
}

fn vector(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn flat(loads: &[Load]) -> Vec<f64> {
    let vectors = loads.iter().flat_map(|l| [l.force, l.torque]);
    vectors.flat_map(|v| [v.x, v.y, v.z]).collect()
}

impl MeshIga {
    /// The span `beam` in a mesh.
    pub fn new(beam: Iga) -> Self {
        let n = beam.basis().degree() + 1;
        Self {
            beam,
            accelerations: vec![Acceleration::default(); n],
            state: None,
        }
    }

    /// The span, with the plastic state of the last accepted force evaluation.
    pub fn beam(&self) -> &Iga {
        &self.beam
    }

    pub(crate) fn set_accelerations(&mut self, a: &[f64]) {
        for (node, a) in self.accelerations.iter_mut().zip(a.as_chunks::<6>().0) {
            (node.linear, node.angular) = (vector(a), vector(&a[3..]));
        }
    }

    pub(crate) fn internal_forces(&mut self, x: &[f64], v: &[f64]) -> Result<Vec<f64>, Error> {
        let n = self.accelerations.len();
        if x.len() != 7 * n || v.len() != 6 * n {
            return Err(Error::InvalidInput);
        }
        let nodes: Vec<Node> = (x.as_chunks::<7>().0.iter())
            .zip(v.as_chunks::<6>().0)
            .map(|(x, v)| Node {
                frame: Frame::new(vector(x), Quat::new(x[3], x[4], x[5], x[6])),
                velocity: vector(v),
                spin: vector(&v[3..]),
            })
            .collect();
        let response = self.beam.advance(&nodes).ok_or(Error::NumericalFailure)?;
        self.state = Some(nodes);
        Ok(flat(&response.loads))
    }

    pub(crate) fn krm(&self, k: f64, r: f64, m: f64) -> Result<Vec<f64>, Error> {
        let nodes = self.state.as_ref().ok_or(Error::NotEvaluated)?;
        let factors = Krm {
            stiffness: k,
            damping: r,
            mass: m,
            ..Default::default()
        };
        let sum = self.beam.krm(nodes, &self.accelerations, factors);
        sum.ok_or(Error::NumericalFailure)
    }

    pub(crate) fn gravity_forces(&self, g: [f64; 3]) -> Result<Vec<f64>, Error> {
        let nodes = self.state.as_ref().ok_or(Error::NotEvaluated)?;
        let loads = self.beam.gravity(nodes, vector(&g));
        Ok(flat(&loads.ok_or(Error::NumericalFailure)?))
    }
}

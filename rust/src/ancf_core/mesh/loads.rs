//! Node-to-body loads of a mixed mesh, as `ChLoadCustomMultiple` loads in a `ChLoadContainer`: the spring of
//! `ChLoadNodeXYZBodySpring` and the bushing of `ChLoadNodeXYZBodyBushing` between an additive node
//! (`ChNodeFEAxyz`, or a node with slopes such as `ChNodeFEAxyzD`) and a body, and the bushings of `ChLoadNodeXYZRotBody*` between a
//! rotation node and a body ([`crate::fea::node_load::NodeBushing`]). Each step evaluates the generalized force `Q`
//! at its start (`ChLoadBase::Update`) and, for a stiff load, the Jacobians `K = -dQ/dx` and `R = -dQ/dv` by the
//! backward differences of `ChLoadCustomMultiple::ComputeJacobian` with increments of 1e-8 (positions by the state
//! increment of each node, rotations by a local rotation vector).
use super::{Error, MeshNode};
use crate::beam::euler::State;
use crate::fea::node_load::{node_state, NodeBushing, NodeBushingLaw, Partner};
use crate::functions::Interpolator;
use crate::math::{Frame, Quat, Vec3};
use crate::shell_reissner::advance_rotation;

/// The most node-to-body loads of one mesh.
pub const MAX_BODY_LOADS: usize = 4096;

/// `ChLoadCustomMultiple::ComputeJacobian` increment.
const DELTA: f64 = 1e-8;

#[derive(Clone, Debug)]
pub(super) enum Kind {
    /// `ChLoadNodeXYZBodySpring`: application point in body axes (m), stiffness (N/m), damping (N s/m), rest
    /// length (m).
    Spring {
        application: Vec3,
        stiffness: f64,
        damping: f64,
        rest: f64,
    },
    /// `ChLoadNodeXYZBodyBushing`: application frame in body axes, the force on each local axis as a function of
    /// the local displacement (`ChFunctionInterp`, `None` for the default `ChFunctionConst` of 0 N) and the damping
    /// of each axis (N s/m).
    XyzBushing {
        application: Frame,
        forces: Box<[Option<Interpolator>; 3]>,
        damping: Vec3,
    },
    Bushing(Box<NodeBushing>),
}

#[derive(Clone, Debug)]
pub(super) struct BodyLoad {
    pub node: usize,
    pub body: usize,
    pub stiff: bool,
    pub kind: Kind,
    /// `GetForce` and `GetTorque` at the last evaluation, in the axes of the application frame on the body.
    pub output: (Vec3, Vec3),
}

/// The pose and motion of a node as a rigid frame: position, rotation, velocity and angular velocity in node axes.
#[derive(Clone, Copy)]
struct Pose {
    p: Vec3,
    q: Quat,
    v: Vec3,
    w: Vec3,
}

impl Pose {
    fn of(node: &MeshNode) -> Self {
        let p = Vec3::new(node.x[0], node.x[1], node.x[2]);
        let v = Vec3::new(node.v[0], node.v[1], node.v[2]);
        if node.rotates {
            Self {
                p,
                q: node.rotation(),
                v,
                w: Vec3::new(node.v[3], node.v[4], node.v[5]),
            }
        } else {
            Self {
                p,
                q: Quat::IDENTITY,
                v,
                w: Vec3::ZERO,
            }
        }
    }

    fn state(self) -> State {
        node_state(self.p, self.q, self.v, self.w)
    }

    /// `LoadableStateIncrement` and the velocity increment of coordinate `i` by `delta`. The slope coordinates of an
    /// additive node (`i >= 3` without a rotation) do not enter the pose and leave it unchanged.
    fn incremented(mut self, i: usize, delta: f64, velocity: bool, rotates: bool) -> Self {
        if i >= 3 && !rotates {
            return self;
        }
        let mut d = [0.; 3];
        d[i % 3] = delta;
        let d = Vec3::new(d[0], d[1], d[2]);
        match (velocity, i < 3) {
            (false, true) => self.p += d,
            (false, false) => self.q = advance_rotation(self.q, d),
            (true, true) => self.v += d,
            (true, false) => self.w += d,
        }
        self
    }
}

fn rotate_back(q: Quat, v: Vec3) -> Vec3 {
    q.conjugate().rotate(v)
}

/// `ChVector3::Normalize`: the reciprocal of the plain length `sqrt(v . v)` scales the vector, and a vector shorter
/// than the smallest normal double becomes the x axis.
pub(crate) fn chrono_normalized(v: Vec3) -> Vec3 {
    let length = v.norm_squared().sqrt();
    if length < f64::MIN_POSITIVE {
        Vec3::X
    } else {
        v * (1. / length)
    }
}

impl BodyLoad {
    /// `ChLoadNodeXYZBodySpring` on the additive node `node` (3 coordinates, or 6, 9 or 12 with its slopes) and the
    /// body `body`. The force acts on the position rows of the node, and its opposite and torque on the rows of the
    /// body, which follow all coordinates of the node. The compiled `ChLoadNodeXYZBody::ComputeQ` assumes three node
    /// coordinates: it reads the body pose at offset 3 of the state (ChLoadsNodeXYZ.cpp:192-193, also in the update
    /// of every step, ChLoad.cpp:39-45), which for a node with slopes is the slope, the body position and the first
    /// quaternion entry, and writes the body rows at the offsets 3 and 6 (ChLoadsNodeXYZ.cpp:220-224). That result
    /// is not ported: `compiled_quirks` is refused on a node with slopes and changes nothing on an xyz node.
    pub(super) fn spring(
        nodes: &[MeshNode],
        node: usize,
        body: usize,
        application: Option<[f64; 3]>,
        [stiffness, damping, rest]: [f64; 3],
        stiff: bool,
        compiled_quirks: bool,
    ) -> Result<Self, Error> {
        let (a, b) = (
            nodes.get(node).ok_or(Error::InvalidInput)?,
            nodes.get(body).ok_or(Error::InvalidInput)?,
        );
        let finite = [stiffness, damping, rest].iter().all(|x| x.is_finite())
            && application.is_none_or(|p| p.iter().all(|x| x.is_finite()));
        let additive = !a.rotates && a.v.len() >= 3 && a.v.len() % 3 == 0 && a.x.len() == a.v.len();
        let refused_quirk = compiled_quirks && a.v.len() > 3;
        if !additive || !b.rotates || (a.fixed && b.fixed) || !finite || refused_quirk {
            return Err(Error::InvalidInput);
        }
        let pb = Pose::of(b);
        let application = match application {
            Some(p) => Vec3::new(p[0], p[1], p[2]),
            None => rotate_back(pb.q, Pose::of(a).p - pb.p),
        };
        Ok(Self {
            node,
            body,
            stiff,
            kind: Kind::Spring {
                application,
                stiffness,
                damping,
                rest,
            },
            output: (Vec3::ZERO, Vec3::ZERO),
        })
    }

    /// `ChLoadNodeXYZBodyBushing` on the additive node `node` and the body `body`, with the coordinates of the node
    /// as in [`Self::spring`]. The application frame defaults to that of the constructor: at the node, with world
    /// axes, in body coordinates.
    pub(super) fn xyz_bushing(
        nodes: &[MeshNode],
        node: usize,
        body: usize,
        application: Option<Frame>,
        forces: [Option<Interpolator>; 3],
        damping: [f64; 3],
        stiff: bool,
    ) -> Result<Self, Error> {
        let (a, b) = (
            nodes.get(node).ok_or(Error::InvalidInput)?,
            nodes.get(body).ok_or(Error::InvalidInput)?,
        );
        let unit = application
            .is_none_or(|f| (f.rotation.norm() - 1.).abs() <= 1e-9 && f.position.is_finite());
        let additive = !a.rotates && a.v.len() >= 3 && a.v.len() % 3 == 0 && a.x.len() == a.v.len();
        if !additive
            || !b.rotates
            || (a.fixed && b.fixed)
            || !unit
            || !damping.iter().all(|d| d.is_finite())
        {
            return Err(Error::InvalidInput);
        }
        let pb = Pose::of(b);
        let application = application.unwrap_or(Frame {
            position: rotate_back(pb.q, Pose::of(a).p - pb.p),
            rotation: pb.q.conjugate(),
        });
        Ok(Self {
            node,
            body,
            stiff,
            kind: Kind::XyzBushing {
                application,
                forces: Box::new(forces),
                damping: Vec3::new(damping[0], damping[1], damping[2]),
            },
            output: (Vec3::ZERO, Vec3::ZERO),
        })
    }

    pub(super) fn bushing(
        nodes: &[MeshNode],
        node: usize,
        body: usize,
        law: NodeBushingLaw,
        frame: Frame,
    ) -> Result<Self, Error> {
        let (a, b) = (
            nodes.get(node).ok_or(Error::InvalidInput)?,
            nodes.get(body).ok_or(Error::InvalidInput)?,
        );
        let unit = (frame.rotation.norm() - 1.).abs() <= 1e-9 && frame.position.is_finite();
        if !a.rotates
            || !b.rotates
            || node == body
            || (a.fixed && b.fixed)
            || !unit
            || matches!(law, NodeBushingLaw::Plastic { .. })
        {
            return Err(Error::InvalidInput);
        }
        let bushing = NodeBushing::new(
            law,
            frame,
            &Pose::of(a).state(),
            Partner::Node(&Pose::of(b).state()),
        )
        .ok_or(Error::InvalidInput)?;
        Ok(Self {
            node,
            body,
            stiff: true,
            kind: Kind::Bushing(Box::new(bushing)),
            output: (Vec3::ZERO, Vec3::ZERO),
        })
    }

    /// `Q` (node A with its `na` coordinates, then the body: world force, then torque in the axes of each) and
    /// `GetForce`, `GetTorque`.
    fn q(&self, a: Pose, b: Pose, na: usize) -> Option<(Vec<f64>, (Vec3, Vec3))> {
        match &self.kind {
            Kind::Spring {
                application,
                stiffness,
                damping,
                rest,
            } => {
                // frame_Bw = loc_application_B >> bodycoordB, rel_AB = frame_Aw >> frame_Bw^-1.
                let arm = b.q.rotate(*application);
                let pw = b.p + arm;
                let omega = b.q.rotate(b.w);
                let vw = b.v + omega.cross(arm);
                let relative = rotate_back(b.q, a.p - pw);
                let relative_v = rotate_back(b.q, a.v - vw - omega.cross(a.p - pw));
                let direction = chrono_normalized(relative);
                let d = relative.norm_squared().sqrt() - rest;
                let d_dt = relative_v.dot(direction);
                let local = direction * (-stiffness * d - damping * d_dt);
                let force = b.q.rotate(local);
                let torque = rotate_back(b.q, (pw - b.p).cross(force));
                let mut q = vec![0.; na + 6];
                for (k, v) in [(0, force), (na, -force), (na + 3, -torque)] {
                    q[k..k + 3].copy_from_slice(&[v.x, v.y, v.z]);
                }
                Some((q, (local, Vec3::ZERO)))
            }
            Kind::XyzBushing {
                application,
                forces,
                damping,
            } => {
                // frame_Bw = loc_application_B >> bodycoordB, rel_AB = frame_Aw >> frame_Bw^-1.
                let arm = b.q.rotate(application.position);
                let pw = b.p + arm;
                let axes = b.q * application.rotation;
                let omega = b.q.rotate(b.w);
                let vw = b.v + omega.cross(arm);
                let relative = rotate_back(axes, a.p - pw);
                let relative_v = rotate_back(axes, a.v - vw - omega.cross(a.p - pw));
                let f = |i: usize, x: f64| forces[i].as_ref().map_or(0., |t| t.value_slope(x).0);
                let local = Vec3::new(
                    f(0, relative.x) - damping.x * relative_v.x,
                    f(1, relative.y) - damping.y * relative_v.y,
                    f(2, relative.z) - damping.z * relative_v.z,
                );
                let force = axes.rotate(local);
                let torque = rotate_back(b.q, (pw - b.p).cross(force));
                let mut q = vec![0.; na + 6];
                for (k, v) in [(0, force), (na, -force), (na + 3, -torque)] {
                    q[k..k + 3].copy_from_slice(&[v.x, v.y, v.z]);
                }
                Some((q, (local, Vec3::ZERO)))
            }
            Kind::Bushing(bushing) => {
                let e = bushing.response(&a.state(), Partner::Node(&b.state()))?;
                Some((e.q.to_vec(), (e.force, e.torque)))
            }
        }
    }

    fn dofs(nodes: &[MeshNode], id: usize) -> usize {
        nodes[id].v.len()
    }

    /// `Q` at the current state, the stiff Jacobians `K` and `R` (rows and columns node A then body, row-major) when
    /// the load is stiff, and the outputs.
    pub(super) fn evaluate(&self, nodes: &[MeshNode]) -> Result<Evaluation, Error> {
        let (a, b) = (Pose::of(&nodes[self.node]), Pose::of(&nodes[self.body]));
        let na = Self::dofs(nodes, self.node);
        let rotates = nodes[self.node].rotates;
        let (q0, output) = self.q(a, b, na).ok_or(Error::NumericalFailure)?;
        let n = q0.len();
        let (k, r) = if self.stiff {
            backward_jacobians(&q0, n, true, |col, velocity| {
                let (pa, pb) = if col < na {
                    (a.incremented(col, DELTA, velocity, rotates), b)
                } else {
                    (a, b.incremented(col - na, DELTA, velocity, true))
                };
                self.q(pa, pb, na).map(|(q, _)| q)
            })
            .ok_or(Error::NumericalFailure)?
        } else {
            (Vec::new(), Vec::new())
        };
        if q0.iter().chain(&k).chain(&r).all(|x| x.is_finite()) {
            Ok(Evaluation {
                q: q0,
                k,
                r,
                output,
            })
        } else {
            Err(Error::NumericalFailure)
        }
    }
}

/// `K = -dQ/dx` and `R = -dQ/dv` of `ChLoad::ComputeJacobian` and `ChLoadCustomMultiple::ComputeJacobian`: each
/// column is `(Q1 - Q0) * (-1 / 1e-8)` with `Q1 = q(column, velocity)` evaluated after an increment of 1e-8 of that
/// position-level (`velocity` false) or velocity-level coordinate, row-major `n x n`. Without `rates`, `R` is left
/// empty for a load that does not depend on velocities, whose differences would vanish.
pub(super) fn backward_jacobians(
    q0: &[f64],
    n: usize,
    rates: bool,
    mut q: impl FnMut(usize, bool) -> Option<Vec<f64>>,
) -> Option<(Vec<f64>, Vec<f64>)> {
    let mut k = vec![0.; n * n];
    let mut r = if rates { vec![0.; n * n] } else { Vec::new() };
    for (matrix, velocity) in [(&mut k, false), (&mut r, true)] {
        if matrix.is_empty() {
            continue;
        }
        for col in 0..n {
            let q1 = q(col, velocity)?;
            if q1.len() != q0.len() || q0.len() != n {
                return None;
            }
            for row in 0..n {
                matrix[row * n + col] = (q1[row] - q0[row]) * (-1.0 / DELTA);
            }
        }
    }
    Some((k, r))
}

/// `ChLoad<ChLoaderPressure>` on face `face` of a solid element, with `SetStiff` (`stiff`).
#[derive(Clone, Debug)]
pub(super) struct FacePressure {
    pub element: usize,
    pub face: usize,
    pub pressure: f64,
    pub points: usize,
    pub stiff: bool,
    pub compiled_quirks: bool,
}

impl FacePressure {
    /// `Q` at the element coordinates `x` (positions of additive nodes) and, when stiff, `K` by
    /// [`backward_jacobians`] with additive increments. `ChTetrahedronFace::ComputeNF` and `ComputeNormal` read the
    /// stored node positions and ignore the perturbed state (ChTetrahedronFace.h:139-141, 161-163), so the compiled
    /// differences vanish and a stiff face pressure adds no Jacobian: `compiled_quirks` gives that, the default the
    /// Jacobian of the load.
    pub(super) fn evaluate(
        &self,
        x: &[f64],
        q: impl Fn(&[f64]) -> Result<Vec<f64>, Error>,
    ) -> Result<(Vec<f64>, Vec<f64>), Error> {
        let q0 = q(x)?;
        let k = if self.stiff && !self.compiled_quirks {
            let mut moved = x.to_vec();
            backward_jacobians(&q0, x.len(), false, |col, _| {
                moved[col] = x[col] + DELTA;
                let q1 = q(&moved).ok();
                moved[col] = x[col];
                q1
            })
            .ok_or(Error::NumericalFailure)?
            .0
        } else {
            Vec::new()
        };
        if q0.iter().chain(&k).all(|a| a.is_finite()) {
            Ok((q0, k))
        } else {
            Err(Error::NumericalFailure)
        }
    }
}

/// One evaluation of a node-to-body load.
pub(super) struct Evaluation {
    pub q: Vec<f64>,
    pub k: Vec<f64>,
    pub r: Vec<f64>,
    pub output: (Vec3, Vec3),
}

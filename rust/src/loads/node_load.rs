//! The load objects of ChLoadsNodeXYZ.h: a force on one ChNodeXYZ (`ChLoadNodeXYZForce`), between two
//! (`ChLoadNodeXYZNodeXYZ`) and between a node and a body (`ChLoadNodeXYZBody`), with the force law of a predefined class
//! or of the caller. [NodeLoad] is their `ComputeQ` on the hooks of [LoadCustom].
use super::{
    BodyLoadable, ElementLoadable, LoadCustom, LoadModel, Loadable, Modulation, Nf, NodeBushing,
    NodeSpring,
};
use crate::{
    fea::elements::{FeaNode, NodeKind},
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
};
use std::{fmt, sync::Arc};

/// A `ComputeForce` of the caller: the force in N for a position in m and a velocity in m/s. See [NodeLaw::Custom].
pub type NodeForceFn = Arc<dyn Fn(Vec3, Vec3) -> Vec3 + Send + Sync>;

/// The `ComputeForce` of a [NodeLoad].
#[derive(Clone)]
pub enum NodeLaw {
    /// `ChLoadNodeXYZForceAbs`: a force in N, in world axes, times a modulation of the time in s. For one node only.
    Absolute { base: Vec3, modulation: Modulation },
    /// `ChLoadNodeXYZNodeXYZSpring` and `ChLoadNodeXYZBodySpring`. Not for one node.
    Spring(NodeSpring),
    /// `ChLoadNodeXYZNodeXYZBushing` and `ChLoadNodeXYZBodyBushing`. Not for one node.
    Bushing(NodeBushing),
    /// A derived class. For one node: the force in world axes from its position and velocity. For two nodes: the force
    /// on A in world axes from the position and velocity of A relative to B. For a node and a body: the force on the
    /// node from its position and velocity relative to the application frame, all in the axes of that frame.
    Custom(NodeForceFn),
}

impl fmt::Debug for NodeLaw {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Absolute { base, modulation } => f
                .debug_struct("Absolute")
                .field("base", base)
                .field("modulation", modulation)
                .finish(),
            Self::Spring(s) => s.fmt(f),
            Self::Bushing(b) => b.fmt(f),
            Self::Custom(_) => f.write_str("Custom"),
        }
    }
}

/// A participant of a [NodeLoad]: a ChNodeFEAxyz or a ChBody.
#[derive(Clone, Debug)]
pub enum NodeLoadable {
    Node(ElementLoadable),
    Body(BodyLoadable),
}

impl NodeLoadable {
    /// A node of a position alone, for a pair or a body. None for a node with gradients, whose further coordinates the C++ `ComputeQ` of
    /// these classes takes for those of the second participant (ChLoadsNodeXYZ.cpp:122-144, :252-262).
    pub fn node(node: FeaNode) -> Option<Self> {
        (node.kind() == NodeKind::Xyz).then_some(())?;
        ElementLoadable::node(node).map(Self::Node)
    }

    fn object(&self) -> &dyn Loadable {
        match self {
            Self::Node(n) => n,
            Self::Body(b) => b,
        }
    }
}

impl Loadable for NodeLoadable {
    fn loadable_num_coords_pos_level(&self) -> usize {
        self.object().loadable_num_coords_pos_level()
    }
    fn loadable_num_coords_vel_level(&self) -> usize {
        self.object().loadable_num_coords_vel_level()
    }
    fn loadable_state_block_x(&self) -> Vec<f64> {
        self.object().loadable_state_block_x()
    }
    fn loadable_state_block_w(&self) -> Vec<f64> {
        self.object().loadable_state_block_w()
    }
    fn loadable_state_increment(&self, x: &[f64], dw: &[f64]) -> Option<Vec<f64>> {
        self.object().loadable_state_increment(x, dw)
    }
    fn num_field_coords(&self) -> usize {
        self.object().num_field_coords()
    }
    fn num_sub_blocks(&self) -> usize {
        self.object().num_sub_blocks()
    }
    fn sub_block_offset(&self, block: usize) -> usize {
        self.object().sub_block_offset(block)
    }
    fn sub_block_size(&self, block: usize) -> usize {
        self.object().sub_block_size(block)
    }
    fn is_sub_block_active(&self, block: usize) -> bool {
        self.object().is_sub_block_active(block)
    }
    fn is_sub_block_fixed(&self, block: usize) -> bool {
        self.object().is_sub_block_fixed(block)
    }
    fn density(&self) -> f64 {
        self.object().density()
    }
    fn compute_nf_uvw(&self, at: Vec3, f: &[f64], x: Option<&[f64]>) -> Nf {
        self.object().compute_nf_uvw(at, f, x)
    }
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn quat(v: &[f64]) -> Quat {
    Quat::new(v[0], v[1], v[2], v[3])
}

/// The `ComputeQ` of the three base classes.
#[derive(Clone, Debug)]
struct NodeModel {
    law: NodeLaw,
    /// `m_scale` of ChLoadNodeXYZForceAbs: 1 until the first update.
    scale: f64,
    stiff: bool,
    /// `loc_application_B`, for a node and a body.
    application: Option<Frame>,
}

impl NodeModel {
    fn force(&self, position: Vec3, velocity: Vec3) -> Option<Vec3> {
        let f = match &self.law {
            NodeLaw::Absolute { base, .. } => *base * self.scale,
            NodeLaw::Spring(spring) => spring.force(position, velocity)?,
            NodeLaw::Bushing(bushing) => bushing.force(position, velocity)?,
            NodeLaw::Custom(law) => law(position, velocity),
        };
        f.is_finite().then_some(f)
    }

    /// `frame_Bw`: the application frame `local` on a body at the state `x`, `w` (world velocity, angular velocity in
    /// body axes), without accelerations.
    fn absolute_frame(local: Frame, x: &[f64], w: &[f64]) -> MovingFrame {
        let rotation = quat(&x[3..]).normalized();
        let arm = rotation.rotate(local.position);
        let spin = rotation.rotate(vec3(&w[3..]));
        MovingFrame {
            frame: Frame {
                position: vec3(x) + arm,
                rotation: rotation * local.rotation,
            },
            velocity: vec3(w) + spin.cross(arm),
            angular_velocity: spin,
            ..MovingFrame::default()
        }
    }
}

impl LoadModel<NodeLoadable> for NodeModel {
    fn clone_model(&self) -> Box<dyn LoadModel<NodeLoadable>> {
        Box::new(self.clone())
    }

    fn is_stiff(&self) -> bool {
        self.stiff
    }

    fn supports_checkpoint(&self) -> bool {
        true
    }

    fn compute_q(&self, on: &[NodeLoadable], x: &[f64], w: &[f64], q: &mut [f64]) -> Option<()> {
        let (position, velocity) = (vec3(x), vec3(w));
        let mut set = |at: usize, v: Vec3| q[at..at + 3].copy_from_slice(&[v.x, v.y, v.z]);
        if let Some(local) = self.application {
            let body = &x[3..];
            let b = Self::absolute_frame(local, body, &w[3..]);
            let axes = b.frame.rotation;
            let offset = position - b.frame.position;
            // Differentiate R_B^T (p_A - p_B), including the moving axes.
            let rate = velocity - b.velocity - b.angular_velocity.cross(offset);
            let back = axes.conjugate();
            let force = axes.rotate(self.force(back.rotate(offset), back.rotate(rate))?);
            let torque = (b.frame.position - vec3(body)).cross(force);
            let rotation = quat(&body[3..]).normalized();
            set(0, force);
            set(3, -force);
            set(6, -rotation.conjugate().rotate(torque));
        } else if on.len() == 2 {
            let force = self.force(position - vec3(&x[3..]), velocity - vec3(&w[3..]))?;
            set(0, force);
            set(3, -force);
        } else {
            set(0, self.force(position, velocity)?);
        }
        Some(())
    }
}

/// A load of ChLoadsNodeXYZ.h on one node, two nodes or a node and a body, with its Jacobians when it is stiff. `clone`
/// is the C++ `Clone`: a load of the same law on the same participants.
#[derive(Clone, Debug)]
pub struct NodeLoad {
    load: LoadCustom<NodeLoadable>,
    model: NodeModel,
}

impl NodeLoad {
    fn new(on: Vec<NodeLoadable>, law: NodeLaw, application: Option<Frame>) -> Option<Self> {
        let model = NodeModel {
            law,
            scale: 1.,
            stiff: false,
            application,
        };
        Self::valid(&model, on.len()).then_some(())?;
        Some(Self {
            load: LoadCustom::new(on, Box::new(model.clone()))?,
            model,
        })
    }

    fn valid(model: &NodeModel, participants: usize) -> bool {
        let one = participants == 1;
        let law = match model.law {
            NodeLaw::Absolute { base, modulation } => {
                one && base.is_finite() && modulation.value(0.).is_some()
            }
            NodeLaw::Custom(_) => true,
            // The coefficients are refused as in an evaluation.
            NodeLaw::Spring(_) | NodeLaw::Bushing(_) => {
                !one && model.force(Vec3::X, Vec3::ZERO).is_some()
            }
        };
        let frame = model.application.is_none_or(|f| {
            f.position.is_finite()
                && f.rotation.is_finite()
                && (f.rotation.norm() - 1.).abs() < 1e-9
        });
        law && frame
    }

    /// `ChLoadNodeXYZForce(node)` and `ChLoadNodeXYZForceAbs(node, force)`. The node can have gradients, which take no
    /// load. None for a node without a position and for a spring or bushing law.
    pub fn on_node(node: FeaNode, law: NodeLaw) -> Option<Self> {
        let node = NodeLoadable::Node(ElementLoadable::node(node)?);
        Self::new(vec![node], law, None)
    }

    /// `ChLoadNodeXYZNodeXYZ(nodeA, nodeB)`: the force acts on `a` and its opposite on `b`. None for nodes with
    /// gradients, invalid coefficients and an absolute force.
    pub fn between_nodes(a: FeaNode, b: FeaNode, law: NodeLaw) -> Option<Self> {
        Self::new(
            vec![NodeLoadable::node(a)?, NodeLoadable::node(b)?],
            law,
            None,
        )
    }

    /// `ChLoadNodeXYZBody(node, body)`: the force acts on the node and its opposite on the body, at the application frame.
    /// As in C++ that frame starts at the node, with the world axes.
    pub fn on_body(node: FeaNode, body: BodyLoadable, law: NodeLaw) -> Option<Self> {
        let x = body.loadable_state_block_x();
        let frame = Frame {
            position: vec3(&x),
            rotation: quat(&x[3..]).normalized(),
        };
        let start = Frame {
            position: node.value(0)?,
            rotation: Quat::IDENTITY,
        };
        let on = vec![NodeLoadable::node(node)?, NodeLoadable::Body(body)];
        Self::new(on, law, Some(frame.inverse() * start))
    }

    fn set_model(&mut self, model: NodeModel) -> Option<()> {
        Self::valid(&model, self.load.loadables().len()).then_some(())?;
        self.load.set_model(Box::new(model.clone()));
        self.model = model;
        Some(())
    }

    /// The law: `GetStiffness`, `GetDamping` and `GetRestLength` are fields of a [NodeSpring], `GetDamping` of a
    /// [NodeBushing].
    pub fn law(&self) -> &NodeLaw {
        &self.model.law
    }

    /// `SetForceBase`, `SetModulationFunction`, `SetStiffness`, `SetDamping`, `SetRestLength` and `SetFunctionForceX` to
    /// `Z`. None with the load kept for a law that the constructor refuses.
    pub fn set_law(&mut self, law: NodeLaw) -> Option<()> {
        self.set_model(NodeModel {
            law,
            ..self.model.clone()
        })
    }

    /// `IsStiff`: false until [Self::set_stiff].
    pub fn is_stiff(&self) -> bool {
        self.load.is_stiff()
    }

    /// `SetStiff`: an update also forms the Jacobians by differences.
    pub fn set_stiff(&mut self, stiff: bool) {
        self.model.stiff = stiff;
        self.load.set_model(Box::new(self.model.clone()));
    }

    /// `SupportsCheckpoint`: true. A clone of the load restores it.
    pub fn supports_checkpoint(&self) -> bool {
        self.load.supports_checkpoint()
    }

    /// `compiled_quirks` of the hooks ([LoadCustom::set_compiled_quirks]), and [Self::force] in the axes that the compiled
    /// `ChLoadNodeXYZBody::GetForce` has.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.load.set_compiled_quirks(on);
    }

    /// `ChLoadNodeXYZBody::GetNode`, or node A.
    pub fn node(&self) -> Option<&FeaNode> {
        match self.load.loadables().first()? {
            NodeLoadable::Node(n) => n.nodes().first(),
            NodeLoadable::Body(_) => None,
        }
    }

    /// Node B of a load between two nodes.
    pub fn node_b(&self) -> Option<&FeaNode> {
        match self.load.loadables().get(1)? {
            NodeLoadable::Node(n) => n.nodes().first(),
            NodeLoadable::Body(_) => None,
        }
    }

    /// `ChLoadNodeXYZBody::GetBody`.
    pub fn body(&self) -> Option<&BodyLoadable> {
        match self.load.loadables().get(1)? {
            NodeLoadable::Body(b) => Some(b),
            NodeLoadable::Node(_) => None,
        }
    }

    /// Move the participants: as many as before, of the same kinds.
    pub fn set_loadables(&mut self, on: Vec<NodeLoadable>) -> Option<()> {
        // A node class has its number of coordinates, and a body has no nodes.
        let kind = |l: &NodeLoadable| match l {
            NodeLoadable::Node(n) => (n.nodes().len(), n.loadable_num_coords_pos_level()),
            NodeLoadable::Body(b) => (0, b.loadable_num_coords_pos_level()),
        };
        let own = self.load.loadables().iter().map(kind);
        on.iter().map(kind).eq(own).then_some(())?;
        self.load.set_loadables(on)
    }

    /// `GetApplicationFrameB`: the application frame in the axes of the body.
    pub fn application_frame_b(&self) -> Option<Frame> {
        self.model.application
    }

    /// `SetApplicationFrameB`. None with the load kept for a load without a body, a non-finite frame and a rotation that
    /// is not a unit quaternion.
    pub fn set_application_frame_b(&mut self, frame: Frame) -> Option<()> {
        self.model.application?;
        self.set_model(NodeModel {
            application: Some(frame),
            ..self.model.clone()
        })
    }

    /// `GetAbsoluteFrameB`: the application frame in world axes with its velocities, at the state of the body.
    pub fn absolute_frame_b(&self) -> Option<MovingFrame> {
        let body = self.body()?;
        let (x, w) = (body.loadable_state_block_x(), body.loadable_state_block_w());
        Some(NodeModel::absolute_frame(self.model.application?, &x, &w))
    }

    /// `ChLoadBase::Update(time)`: the modulation of an absolute force at the time in s, `Q` at the state of the
    /// participants and the Jacobians of a stiff load. None with the load unchanged when the time is not finite or the law
    /// or a result is refused.
    pub fn update(&mut self, time: f64) -> Option<()> {
        time.is_finite().then_some(())?;
        let mut next = self.clone();
        if let NodeLaw::Absolute { modulation, .. } = next.model.law {
            next.model.scale = modulation.value(time)?;
            next.load.set_model(Box::new(next.model.clone()));
        }
        next.load.update()?;
        *self = next;
        Some(())
    }

    /// `GetForce`: the force on the node (node A) in world axes, as the header of all these classes says: the last
    /// computed one, and for an absolute force the base times the current modulation. With
    /// [Self::set_compiled_quirks] the force between a node and a body is in the axes of the application frame, the
    /// value that the compiled class returns (ChLoadsNodeXYZ.h:309).
    pub fn force(&self) -> Vec3 {
        match (&self.model.law, self.load.compiled_quirks()) {
            (NodeLaw::Absolute { base, .. }, _) => *base * self.model.scale,
            (_, true) => self.local_force(),
            _ => vec3(self.load.q()),
        }
    }

    /// The last computed force on the node in the axes of the application frame, or in world axes without a body.
    pub fn local_force(&self) -> Vec3 {
        let force = vec3(self.load.q());
        match self.absolute_frame_b() {
            Some(b) => b.frame.rotation.conjugate().rotate(force),
            None => force,
        }
    }

    /// The load with its hooks: `Q`, the Jacobians and the residual, mass and KRM terms.
    pub fn load(&self) -> &LoadCustom<NodeLoadable> {
        &self.load
    }
}

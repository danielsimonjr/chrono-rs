//! ChTimestepperExplicitProjected with node links and prescribed surfaces.
mod bullet;
mod mobile;
#[cfg(target_arch = "wasm32")]
pub(crate) use bullet::sum_triangle_reactions;
pub use bullet::{triangle_reactions, BulletHistory, TriangleContact, TriangleImpact};
pub use mobile::{
    CoupledContacts, MultipleContacts, RigidContact, RigidHistory, RigidMesh, RigidPairContact,
    RigidTriangle, RigidTriangleHistory, StackContacts, SurfaceCompliance, SurfaceMaterial,
    SurfaceResistance,
};
mod edge_selection;
pub use edge_selection::SweptMixedContacts;
mod selection;
mod surface_pair;
use super::{Error, ExplicitMethod, Mesh, Vec3};
use crate::geometry::{triangle_projection, TriangleProjection};
use crate::solver::{ChronoPsor, Constraint, SolveError};
pub use selection::{ContactSettings, MixedContacts};

/// Velocity projection after an unconstrained explicit structural step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Projection {
    /// Fraction of the predicted separation to recover, in [0, 1].
    pub stabilization: f64,
    /// Absolute recovery limit on each axis (m/s). Zero disables gap recovery.
    pub max_recovery_speed: f64,
    /// Each step constructs new constraints with zero initial impulses.
    pub solver: ChronoPsor,
}

impl Default for Projection {
    fn default() -> Self {
        Self {
            stabilization: 0.8,
            max_recovery_speed: 0.,
            solver: ChronoPsor::default(),
        }
    }
}

/// A stationary plane acting on a free node. The allowed half-space is
/// dot(unit normal, position) >= offset. Friction is the sliding coefficient.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NodePlane {
    pub node: usize,
    pub normal: Vec3,
    pub offset: f64,
    pub friction: f64,
}

/// A plane with prescribed world velocity and Newton restitution.
/// Supply the current offset at the beginning of every step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneContact {
    pub plane: NodePlane,
    pub velocity: Vec3,
    /// Coefficient of restitution in [0, 1].
    pub restitution: f64,
    /// Minimum rebound speed in m/s. Equality selects settling.
    pub bounce_threshold: f64,
}

impl From<NodePlane> for PlaneContact {
    fn from(plane: NodePlane) -> Self {
        Self {
            plane,
            velocity: Vec3::ZERO,
            restitution: 0.,
            bounce_threshold: 0.1,
        }
    }
}

/// A free node with spherical contact radius against one fixed, two-sided
/// triangle. Supply the three vertices in world coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NodeTriangle {
    pub node: usize,
    pub vertices: [Vec3; 3],
    pub radius: f64,
    pub friction: f64,
}

/// Spherical contact with a face defined by three other nodes of this mesh.
/// Free face nodes participate in the impulse solve. Fixed vertices act as supports.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NodeFace {
    pub node: usize,
    pub face: [usize; 3],
    pub radius: f64,
    pub friction: f64,
}

/// A node and deformable face with Newton restitution.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceContact {
    pub pair: NodeFace,
    /// Restitution coefficient in [0, 1].
    pub restitution: f64,
    /// Minimum outgoing normal speed required to trigger bounce.
    pub bounce_threshold: f64,
}

impl From<NodeFace> for FaceContact {
    fn from(pair: NodeFace) -> Self {
        Self {
            pair,
            restitution: 0.,
            bounce_threshold: 0.1,
        }
    }
}

/// Two rounded structural edges with Newton restitution.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgeContact {
    pub pair: EdgePair,
    /// Restitution coefficient in [0, 1].
    pub restitution: f64,
    /// Minimum outgoing normal speed required to trigger bounce.
    pub bounce_threshold: f64,
}

impl From<EdgePair> for EdgeContact {
    fn from(pair: EdgePair) -> Self {
        Self {
            pair,
            restitution: 0.,
            bounce_threshold: 0.1,
        }
    }
}

/// A contact between two segments with independently specified sweep radii.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SweptEdgeContact {
    pub first: [usize; 2],
    pub second: [usize; 2],
    /// Radii in metres, ordered like the segments. One may be zero.
    pub radii: [f64; 2],
    pub friction: f64,
    /// Restitution coefficient in [0, 1].
    pub restitution: f64,
    /// Minimum outgoing normal speed required to trigger bounce.
    pub bounce_threshold: f64,
}

impl From<EdgeContact> for SweptEdgeContact {
    fn from(contact: EdgeContact) -> Self {
        let EdgePair {
            first,
            second,
            radius,
            friction,
        } = contact.pair;
        let half = radius * 0.5;
        Self {
            first,
            second,
            radii: [half, radius - half],
            friction,
            restitution: contact.restitution,
            bounce_threshold: contact.bounce_threshold,
        }
    }
}

impl Target for SweptEdgeContact {
    fn contact(&self, mesh: &Mesh) -> Result<Option<Hit>, Error> {
        let [a, b] = self.radii;
        if a < 0. || b < 0. {
            return Err(Error::InvalidProjection);
        }
        let pair = EdgePair {
            first: self.first,
            second: self.second,
            radius: a + b,
            friction: self.friction,
        };
        impact(
            || pair.query_with_radii(mesh, false, self.radii),
            self.restitution,
            self.bounce_threshold,
        )
    }
}

fn validate_impact(restitution: f64, bounce_threshold: f64) -> Result<(), Error> {
    if !(0.0..=1.0).contains(&restitution) || !bounce_threshold.is_finite() || bounce_threshold < 0.
    {
        return Err(Error::InvalidProjection);
    }
    Ok(())
}

fn impact(
    query: impl FnOnce() -> Result<Option<Hit>, Error>,
    restitution: f64,
    bounce_threshold: f64,
) -> Result<Option<Hit>, Error> {
    validate_impact(restitution, bounce_threshold)?;
    Ok(query()?.map(|mut hit| {
        hit.restitution = restitution;
        hit.bounce_threshold = bounce_threshold;
        hit
    }))
}

impl Target for FaceContact {
    fn contact(&self, mesh: &Mesh) -> Result<Option<Hit>, Error> {
        impact(
            || self.pair.contact(mesh),
            self.restitution,
            self.bounce_threshold,
        )
    }
}

impl Target for EdgeContact {
    fn contact(&self, mesh: &Mesh) -> Result<Option<Hit>, Error> {
        impact(
            || self.pair.contact(mesh),
            self.restitution,
            self.bounce_threshold,
        )
    }
}

// ChContactSegmentXYZ::GetContactPointSpeed measures the original surface
// point against the predicted line. Its parameter can lie beyond an endpoint.
fn edge_speed(a: &super::Node, b: &super::Node, witness: Vec3) -> Result<Vec3, Error> {
    let axis = b.position - a.position;
    let length = super::chrono_length(axis);
    if !length.is_finite() || length == 0. {
        return Err(Error::InvalidProjection);
    }
    let t = (witness - a.position).dot(super::direction(axis, length)) / length;
    Ok(a.velocity * (1. - t) + b.velocity * t)
}

// ChContactTriangleXYZ evaluates incoming witnesses on the predicted face.
fn face_speed(nodes: [&super::Node; 3], witness: Vec3) -> Result<Vec3, Error> {
    let [a, b, c] = face_weights(nodes.map(|node| node.position), witness)?;
    Ok(nodes[0].velocity * a + nodes[1].velocity * b + nodes[2].velocity * c)
}

fn face_weights([a, b, c]: [Vec3; 3], witness: Vec3) -> Result<[f64; 3], Error> {
    let cross = (b - a).cross(c - a);
    let length = super::chrono_length(cross);
    if length < 1e-10 {
        return Err(Error::InvalidProjection);
    }
    let normal = super::direction(cross, length);
    let point = witness - normal * (witness - a).dot(normal);
    let [u, v] = crate::geometry::triangle_uv([a, b, c], point);
    let weights = [1. - u - v, u, v];
    if weights.iter().any(|w| !w.is_finite()) {
        return Err(Error::InvalidProjection);
    }
    Ok(weights)
}

/// Rounded segments on four distinct structural nodes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgePair {
    pub first: [usize; 2],
    pub second: [usize; 2],
    /// Sum of the two sweep radii, in metres.
    pub radius: f64,
    pub friction: f64,
}

impl Target for EdgePair {
    fn contact(&self, mesh: &Mesh) -> Result<Option<Hit>, Error> {
        self.query(mesh, false)
    }
}

impl EdgePair {
    fn query(&self, mesh: &Mesh, skip_immobile: bool) -> Result<Option<Hit>, Error> {
        let half = self.radius * 0.5;
        self.query_with_radii(mesh, skip_immobile, [half, self.radius - half])
    }

    fn query_with_radii(
        &self,
        mesh: &Mesh,
        skip_immobile: bool,
        radii: [f64; 2],
    ) -> Result<Option<Hit>, Error> {
        let [i, j] = self.first;
        let [k, l] = self.second;
        if i == j
            || k == l
            || self.first.contains(&k)
            || self.first.contains(&l)
            || !self.radius.is_finite()
            || self.radius <= 0.
            || !self.friction.is_finite()
            || self.friction < 0.
        {
            return Err(Error::InvalidProjection);
        }
        let ids = [i, j, k, l];
        let [a, b, c, d] = ids.map(|id| mesh.node(id).ok_or(Error::InvalidNode));
        let nodes = [a?, b?, c?, d?];
        if nodes.iter().all(|node| node.fixed) {
            if skip_immobile {
                return Ok(None);
            }
            return Err(Error::InvalidProjection);
        }
        let [a, b, c, d] = nodes.map(|node| node.position);
        let [u, v] = super::edge::parameters([a, b], [c, d])?;
        let p = a + (b - a) * u;
        let q = c + (d - c) * v;
        let delta = p - q;
        let distance = super::chrono_length(delta);
        if !distance.is_finite() {
            return Err(Error::NonFinite);
        }
        if distance > self.radius {
            return Ok(None);
        }
        if distance == 0. {
            return Err(Error::InvalidProjection);
        }
        let normal = super::direction(delta, distance);
        // ChContactSegmentXYZ::ComputeUfromP projects the surface witness
        // back onto each segment. For interior pairs the normal is orthogonal
        // to both axes. Preserve each offset for the predicted speed query.
        let witnesses = [p - normal * radii[0], q + normal * radii[1]];
        let (u, v) = if u > 0. && u < 1. && v > 0. && v < 1. {
            let parameter = |axis: Vec3, offset: Vec3, original: f64| {
                let length = super::chrono_length(axis);
                let t = offset.dot(super::direction(axis, length)) / length;
                if t > 0. && t < 1. && (t - original).abs() <= 32. * f64::EPSILON {
                    t
                } else {
                    original
                }
            };
            (
                parameter(b - a, witnesses[0] - a, u),
                parameter(d - c, witnesses[1] - c, v),
            )
        } else {
            (u, v)
        };
        // The two centre lines must define a normal and at least one
        // participating endpoint must be able to respond to the impulse.
        let weights = [1. - u, u, v - 1., -v];
        if nodes
            .iter()
            .zip(weights)
            .all(|(node, w)| node.fixed || w == 0.)
        {
            if skip_immobile {
                return Ok(None);
            }
            return Err(Error::InvalidProjection);
        }
        Ok(Some(Hit {
            interface: Default::default(),
            participants: Participants::Edges {
                ids,
                weights,
                witnesses,
            },
            axes: crate::math::contact_axes(normal),
            gap: distance - self.radius,
            friction: self.friction,
            velocity: Vec3::ZERO,
            restitution: 0.,
            bounce_threshold: 0.,
        }))
    }
}

enum Participants {
    Bodies {
        bodies: [usize; 2],
        witnesses: [Vec3; 2],
        frames: [crate::math::Frame; 2],
    },
    Rigid {
        body_index: usize,
        witnesses: [Vec3; 2],
        face: [(usize, f64); 3],
        arm: Vec3,
        rotation: crate::math::Quat,
    },
    Triangles {
        nodes: [(usize, f64); 6],
        witnesses: [Vec3; 2],
    },
    Node(usize),
    Face {
        node: usize,
        support: [(usize, f64); 3],
        witness: Vec3,
    },
    Edges {
        ids: [usize; 4],
        weights: [f64; 4],
        witnesses: [Vec3; 2],
    },
}

#[derive(Clone, Copy, Default)]
struct Interface {
    resistance: SurfaceResistance,
    compliance: crate::physics::ContactCompliance,
    cohesion: f64,
}

// Sliding and rolling contact lists retain independent normal/tangent terms.
type ConstraintSlots = [Vec<[f64; 2]>; 2];

struct Hit {
    interface: Interface,
    participants: Participants,
    axes: [Vec3; 3],
    gap: f64,
    friction: f64,
    velocity: Vec3,
    restitution: f64,
    bounce_threshold: f64,
}

trait Target {
    fn contact(&self, mesh: &Mesh) -> Result<Option<Hit>, Error>;
}

impl Target for NodePlane {
    fn contact(&self, mesh: &Mesh) -> Result<Option<Hit>, Error> {
        PlaneContact::from(*self).contact(mesh)
    }
}

impl Target for PlaneContact {
    fn contact(&self, mesh: &Mesh) -> Result<Option<Hit>, Error> {
        let plane = self.plane;
        let node = mesh.node(plane.node).ok_or(Error::InvalidNode)?;
        let length = plane.normal.norm();
        if node.fixed
            || !length.is_finite()
            || length == 0.
            || !plane.offset.is_finite()
            || !plane.friction.is_finite()
            || plane.friction < 0.
            || !self.velocity.is_finite()
            || !(0.0..=1.0).contains(&self.restitution)
            || !self.bounce_threshold.is_finite()
            || self.bounce_threshold < 0.
        {
            return Err(Error::InvalidProjection);
        }
        let axes = crate::math::contact_axes(plane.normal / length);
        let gap = axes[0].dot(node.position) - plane.offset;
        if !gap.is_finite() {
            return Err(Error::NonFinite);
        }
        Ok((gap <= 0.).then_some(Hit {
            interface: Default::default(),
            participants: Participants::Node(plane.node),
            axes,
            gap,
            friction: plane.friction,
            velocity: self.velocity,
            restitution: self.restitution,
            bounce_threshold: self.bounce_threshold,
        }))
    }
}

impl Target for NodeTriangle {
    fn contact(&self, mesh: &Mesh) -> Result<Option<Hit>, Error> {
        Ok(self.query(mesh)?.map(|w| w.hit))
    }
}

struct Witness {
    hit: Hit,
    point: Vec3,
    feature: Option<[usize; 2]>,
}

impl NodeTriangle {
    fn query(&self, mesh: &Mesh) -> Result<Option<Witness>, Error> {
        let node = mesh.node(self.node).ok_or(Error::InvalidNode)?;
        let [a, b, c] = self.vertices;
        let cross = (b - a).cross(c - a);
        let length = super::chrono_length(cross);
        if node.fixed
            || !length.is_finite()
            || length == 0.
            || !self.radius.is_finite()
            || self.radius <= 0.
            || !self.friction.is_finite()
            || self.friction < 0.
        {
            return Err(Error::InvalidProjection);
        }
        let face = super::direction(cross, length);
        let projection =
            triangle_projection(&self.vertices, node.position, face).ok_or(Error::NonFinite)?;
        let (distance, normal, delta, feature) = match projection {
            TriangleProjection::Face(h) => {
                (h.abs(), if h < 0. { -face } else { face }, face * h, None)
            }
            TriangleProjection::Boundary(key, delta) => {
                let d = super::chrono_length(delta);
                let normal = if d == 0. {
                    face
                } else {
                    super::direction(delta, d)
                };
                (d, normal, delta, Some(key))
            }
        };
        if !distance.is_finite() {
            return Err(Error::NonFinite);
        }
        if distance > self.radius {
            return Ok(None);
        }
        Ok(Some(Witness {
            hit: Hit {
                interface: Default::default(),
                participants: Participants::Node(self.node),
                axes: crate::math::contact_axes(normal),
                gap: distance - self.radius,
                friction: self.friction,
                velocity: Vec3::ZERO,
                restitution: 0.,
                bounce_threshold: 0.,
            },
            point: node.position - delta,
            feature,
        }))
    }
}

impl Target for NodeFace {
    fn contact(&self, mesh: &Mesh) -> Result<Option<Hit>, Error> {
        let [i, j, k] = self.face;
        if self.face.contains(&self.node) || i == j || j == k || i == k {
            return Err(Error::InvalidProjection);
        }
        let [a, b, c] = self
            .face
            .map(|id| mesh.node(id).map(|n| n.position).ok_or(Error::InvalidNode));
        let vertices = [a?, b?, c?];
        let [a, b, c] = vertices;
        let cross = (b - a).cross(c - a);
        let length = super::chrono_length(cross);
        // ChUtilsGeometry::PointTrianglePlaneDistance rejects smaller faces.
        if length < 1e-10 {
            return Err(Error::InvalidProjection);
        }
        let triangle = NodeTriangle {
            node: self.node,
            vertices,
            radius: self.radius,
            friction: self.friction,
        };
        let Some(Witness {
            mut hit,
            point: witness,
            ..
        }) = triangle.query(mesh)?
        else {
            return Ok(None);
        };
        // ChContactTriangleXYZ projects the collision witness onto the
        // incoming face before computing the three Jacobian weights.
        let [w, u, v] = face_weights(vertices, witness)?;
        hit.participants = Participants::Face {
            node: self.node,
            support: [(i, w), (j, u), (k, v)],
            witness,
        };
        Ok(Some(hit))
    }
}

const NO_EDGES: &[EdgePair] = &[];

impl Mesh {
    pub(crate) fn validate_links(&self, links: &[[usize; 2]]) -> Result<(), Error> {
        for &[a, b] in links {
            let first = self.node(a).ok_or(Error::InvalidNode)?;
            let second = self.node(b).ok_or(Error::InvalidNode)?;
            if a == b || (first.fixed && second.fixed) {
                return Err(Error::InvalidProjection);
            }
        }
        Ok(())
    }

    /// Advance with coincidence links supplied as ordered node pairs.
    /// Returns the reaction force on the first node of each pair, in world axes.
    /// The second receives the opposite force. At most one endpoint can be fixed.
    /// Resupply the links each step. Only cold starts are supported.
    /// Failed predictions and projections leave the accepted state unchanged.
    pub fn step_projected(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        self.step_projected_contacts(dt, method, links, &[], settings)
    }

    /// Project bilateral links followed by unilateral contacts with fixed planes.
    /// Detect contacts on the incoming state, then solve the normal and both
    /// friction rows together using the predicted velocities. Return world
    /// forces for the links followed by each plane, including zeros for gaps.
    pub fn step_projected_contacts(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        planes: &[NodePlane],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        self.project(dt, method, links, planes, NO_EDGES, settings)
    }

    /// As [Self::step_projected_contacts] with prescribed plane velocities
    /// and optional restitution. The reported forces act on the nodes.
    pub fn step_projected_surfaces(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        surfaces: &[PlaneContact],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        self.project(dt, method, links, surfaces, NO_EDGES, settings)
    }

    /// Solve links followed by fixed triangle contacts, in input order.
    /// At zero distance the vertex winding determines the normal. Each
    /// pair has its own force slot, even if adjacent faces share an edge.
    pub fn step_projected_triangles(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        triangles: &[NodeTriangle],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        self.project(dt, method, links, triangles, NO_EDGES, settings)
    }

    /// Project spherical contacts against deforming mesh faces. Supply the
    /// candidate pairs each step. Returns the force on the first node of
    /// each link followed by the force on each spherical node in input order.
    pub fn step_projected_faces(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        faces: &[NodeFace],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        self.project(dt, method, links, faces, NO_EDGES, settings)
    }

    /// Like [Self::step_projected_faces] with per-pair rebound settings.
    pub fn step_projected_face_impacts(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        faces: &[FaceContact],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        self.project(dt, method, links, faces, NO_EDGES, settings)
    }

    /// Resolve explicit edge pairs with friction and zero restitution.
    /// Link forces precede the total world force on each first edge.
    /// Coincident closest points have no unique normal and reject the step.
    pub fn step_projected_edges(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        edges: &[EdgePair],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        self.step_projected_mixed(dt, method, links, &[], edges, settings)
    }

    /// Resolve node-face and edge-edge contacts in one projected step.
    ///
    /// All contacts use the same incoming configuration and free prediction.
    /// Each solver sweep processes links, faces, then edges in input order.
    /// The returned world forces follow that order, including zero entries for
    /// separated pairs. Face forces act on the spherical node and edge forces
    /// on the first segment. Any invalid pair rejects the entire step.
    pub fn step_projected_mixed(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        faces: &[FaceContact],
        edges: &[EdgePair],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        self.project(dt, method, links, faces, edges, settings)
    }

    /// Like [Self::step_projected_edges] with per-pair rebound settings.
    pub fn step_projected_edge_impacts(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        edges: &[EdgeContact],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        self.step_projected_mixed_impacts(dt, method, links, &[], edges, settings)
    }

    /// Like [Self::step_projected_mixed] with restitution on both contact types.
    /// Edge speed uses the incoming surface points with half the combined
    /// radius assigned to each segment.
    pub fn step_projected_mixed_impacts(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        faces: &[FaceContact],
        edges: &[EdgeContact],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        self.project(dt, method, links, faces, edges, settings)
    }

    /// Like [Self::step_projected_edge_impacts] with a radius per segment.
    pub fn step_projected_swept_edges(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        edges: &[SweptEdgeContact],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        self.step_projected_swept_mixed(dt, method, links, &[], edges, settings)
    }

    /// Like [Self::step_projected_mixed_impacts] with a radius per segment.
    /// The sum determines contact activation. Each radius locates its own
    /// surface point for the predicted relative speed.
    pub fn step_projected_swept_mixed(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        faces: &[FaceContact],
        edges: &[SweptEdgeContact],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        self.project(dt, method, links, faces, edges, settings)
    }

    fn project<P: Target, E: Target>(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        targets: &[P],
        edges: &[E],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        self.project_coupled(dt, method, links, (targets, edges), settings, &mut [])
    }

    fn project_coupled<P: Target, E: Target>(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        targets: (&[P], &[E]),
        settings: Projection,
        rigid: &mut [mobile::Motion],
    ) -> Result<Vec<Vec3>, Error> {
        self.project_coupled_fixed(
            dt,
            method,
            links,
            targets,
            settings,
            rigid,
            &[],
            &mut Default::default(),
        )
        .map(|(forces, _)| forces)
    }

    #[allow(clippy::too_many_arguments)]
    fn project_coupled_fixed<P: Target, E: Target>(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        (targets, edges): (&[P], &[E]),
        settings: Projection,
        rigid: &mut [mobile::Motion],
        fixed: &[bool],
        slots: &mut ConstraintSlots,
    ) -> Result<(Vec<Vec3>, Vec<Vec3>), Error> {
        if !fixed.is_empty() && fixed.len() != rigid.len() {
            return Err(Error::InvalidProjection);
        }
        let limit = settings.max_recovery_speed;
        if !limit.is_finite()
            || limit < 0.
            || !(0. ..=1.).contains(&settings.stabilization)
            || settings.solver.warm_start
            || !settings.solver.valid()
        {
            return Err(Error::InvalidProjection);
        }
        self.validate_links(links)?;
        let mut contacts = Vec::new();
        let pair_count = targets.len() + edges.len();
        // ChContactContainerNSC injects constraints in callback order.
        // Keep the original index even when earlier pairs have separated.
        let hits = targets
            .iter()
            .map(|p| p.contact(self))
            .chain(edges.iter().map(|p| p.contact(self)));
        for (index, result) in hits.enumerate() {
            if let Some(hit) = result? {
                contacts.push((index, hit));
            }
        }
        if links.is_empty() && contacts.is_empty() {
            self.step_with(dt, method)?;
            *slots = Default::default();
            return Ok((vec![Vec3::ZERO; pair_count], Vec::new()));
        }
        let time = self.predict(dt, method)?;
        let scale = settings.stabilization / dt;
        if !scale.is_finite() || !dt.recip().is_finite() {
            return Err(Error::NonFinite);
        }
        // Pack the active degrees of freedom in node order. Internal and
        // external forces have already been included in the predicted velocity.
        let mut offsets = vec![None; self.next.len()];
        let mut mass = Vec::new();
        let mut rhs = Vec::new();
        // Contact IDs retain registration order even when a prescribed
        // support between two moving bodies contributes no solver variables.
        let mut body_offsets = vec![None; rigid.len()];
        for (id, body) in rigid.iter().enumerate() {
            if fixed.is_empty() || !fixed[id] {
                body_offsets[id] = Some(mass.len());
                body.pack(&mut mass, &mut rhs);
            }
        }
        let node_start = mass.len();
        for (offset, node) in offsets.iter_mut().zip(&self.next) {
            if !node.fixed {
                *offset = Some(mass.len());
                mass.extend([node.mass; 3]);
                let p = node.velocity * node.mass;
                rhs.extend([p.x, p.y, p.z]);
            }
        }
        let mut rows = Vec::with_capacity(3 * (links.len() + contacts.len()));
        for &[a, b] in links {
            let gap = self.next[a].position - self.next[b].position;
            if !gap.is_finite() {
                return Err(Error::NonFinite);
            }
            for (axis, distance) in [gap.x, gap.y, gap.z].into_iter().enumerate() {
                let mut jacobian = Vec::with_capacity(2);
                for (id, sign) in [(a, 1.), (b, -1.)] {
                    if let Some(base) = offsets[id] {
                        jacobian.push((base + axis, sign));
                    }
                }
                rows.push(Constraint::bilateral(
                    jacobian,
                    (distance * scale).clamp(-limit, limit),
                ));
            }
        }
        let joint_rows = rows.len();
        let mut friction = Vec::with_capacity(contacts.len());
        let mut next_slots = ConstraintSlots::default();
        let mut counts = [0usize; 2];
        for (_, surface) in &contacts {
            let gap = surface.gap;
            let jacobian = |v: Vec3| {
                let mut row = Vec::with_capacity(match surface.participants {
                    Participants::Node(_) => 3,
                    Participants::Rigid { .. } => 15,
                    Participants::Triangles { .. } => 18,
                    _ => 12,
                });
                let mut add = |id: usize, w: Vec3| {
                    if let Some(index) = offsets[id] {
                        row.extend([(index, w.x), (index + 1, w.y), (index + 2, w.z)]);
                    }
                };
                match surface.participants {
                    Participants::Bodies {
                        bodies,
                        witnesses,
                        frames,
                    } => {
                        for i in 0..2 {
                            let Some(base) = body_offsets[bodies[i]] else {
                                continue;
                            };
                            let dir = if i == 0 { -v } else { v };
                            let inv = frames[i].rotation.conjugate();
                            let arm = inv.rotate(witnesses[i] - frames[i].position);
                            let torque = arm.cross(inv.rotate(dir));
                            row.extend([
                                (base, dir.x),
                                (base + 1, dir.y),
                                (base + 2, dir.z),
                                (base + 3, torque.x),
                                (base + 4, torque.y),
                                (base + 5, torque.z),
                            ]);
                        }
                    }
                    Participants::Node(id) => add(id, v),
                    Participants::Rigid {
                        body_index,
                        face,
                        arm,
                        rotation,
                        ..
                    } => {
                        for (id, weight) in face {
                            add(id, v * weight);
                        }
                        let Some(base) = body_offsets[body_index] else {
                            return row;
                        };
                        let torque = arm.cross(rotation.conjugate().rotate(-v));
                        row.extend([
                            (base, -v.x),
                            (base + 1, -v.y),
                            (base + 2, -v.z),
                            (base + 3, torque.x),
                            (base + 4, torque.y),
                            (base + 5, torque.z),
                        ]);
                    }
                    Participants::Triangles { nodes, .. } => {
                        for (id, weight) in nodes {
                            add(id, v * weight);
                        }
                    }
                    Participants::Face { node, support, .. } => {
                        add(node, v);
                        for (id, weight) in support {
                            add(id, -v * weight);
                        }
                    }
                    Participants::Edges { ids, weights, .. } => {
                        for (id, weight) in ids.into_iter().zip(weights) {
                            add(id, v * weight);
                        }
                    }
                }
                row
            };
            let [n, u, v] = surface.axes;
            let witness_speed = |id: usize, p: Vec3, predicted: bool| -> Result<Vec3, Error> {
                let body = rigid.get(id).ok_or(Error::InvalidProjection)?;
                // Dynamic poses are already predicted. Prescribed poses
                // remain at the start of the step for the Jacobian. Spin
                // about a constant local axis leaves world omega unchanged.
                let center = if predicted && body_offsets[id].is_none() {
                    body.position + body.velocity * dt
                } else {
                    body.position
                };
                let local = body.rotation.conjugate().rotate(p - center);
                Ok(body.velocity + body.rotation.rotate(body.angular_velocity.cross(local)))
            };
            // Rows measure B minus A. Move the omitted terms to the target
            // with opposite signs, using the same witnesses for all axes.
            let prescribed = |id: usize, p: Vec3| {
                if body_offsets
                    .get(id)
                    .ok_or(Error::InvalidProjection)?
                    .is_none()
                {
                    witness_speed(id, p, false)
                } else {
                    Ok(Vec3::ZERO)
                }
            };
            let support_velocity = match surface.participants {
                Participants::Bodies {
                    bodies: [a, b],
                    witnesses: [p, q],
                    ..
                } => prescribed(a, p)? - prescribed(b, q)?,
                Participants::Rigid {
                    body_index,
                    witnesses: [p, _],
                    ..
                } => prescribed(body_index, p)?,
                _ => surface.velocity,
            };
            if !support_velocity.is_finite() {
                return Err(Error::NonFinite);
            }
            // Restitution uses predicted velocities at the incoming witness.
            // The impulse Jacobian retains the incoming weights.
            let rebound = if surface.restitution == 0. {
                0.
            } else {
                let speed = |id, point| witness_speed(id, point, true);
                let relative = match surface.participants {
                    Participants::Bodies {
                        bodies: [a, b],
                        witnesses: [p, q],
                        ..
                    } => speed(b, q)? - speed(a, p)?,
                    Participants::Rigid {
                        body_index,
                        face,
                        witnesses: [p, q],
                        ..
                    } => face_speed(face.map(|(id, _)| &self.next[id]), q)? - speed(body_index, p)?,
                    Participants::Node(id) => self.next[id].velocity - surface.velocity,
                    Participants::Triangles {
                        nodes,
                        witnesses: [p, q],
                    } => {
                        let [a, b, c, d, e, f] = nodes.map(|(id, _)| &self.next[id]);
                        face_speed([d, e, f], q)? - face_speed([a, b, c], p)?
                    }
                    Participants::Face {
                        node,
                        support,
                        witness,
                    } => {
                        self.next[node].velocity
                            - face_speed(support.map(|(id, _)| &self.next[id]), witness)?
                    }
                    Participants::Edges {
                        ids: [a, b, c, d],
                        witnesses: [p, q],
                        ..
                    } => {
                        edge_speed(&self.next[a], &self.next[b], p)?
                            - edge_speed(&self.next[c], &self.next[d], q)?
                    }
                };
                -relative.dot(n) * surface.restitution
            };
            if !rebound.is_finite() {
                return Err(Error::NonFinite);
            }
            let Interface {
                compliance: law,
                cohesion,
                resistance,
            } = surface.interface;
            // ChContactContainerNSC reuses sliding constraints in callback
            // order. ChContactNSC only writes their diagonal terms when a
            // compliant contact settles, even with warm starting disabled.
            let list = usize::from(resistance.active());
            let slot = counts[list];
            counts[list] += 1;
            let [mut normal, mut tangent] = slots[list].get(slot).copied().unwrap_or_default();
            let target = if rebound > surface.bounce_threshold && gap < rebound * dt {
                rebound
            } else if law.normal > 0. {
                // Zero stabilization gives infinite h and clears both terms.
                let h = scale.recip();
                let factor = (h * (h + law.damping)).recip();
                normal = law.normal * factor;
                tangent = law.tangential * factor;
                (-gap * (h + law.damping).recip()).min(limit)
            } else if cohesion > 0. {
                // A cohesive rigid contact can resist separation within
                // the collision envelope without trying to close the gap.
                (-gap * scale).clamp(0., limit)
            } else {
                (-gap * scale).min(limit)
            };
            let bias = -target - n.dot(support_velocity);
            let mut row = if cohesion > 0. {
                // Chrono shifts the friction cone by an impulse, not a force.
                Constraint::bounded(jacobian(n), bias, -cohesion, f64::INFINITY)
            } else {
                Constraint::unilateral(jacobian(n), bias)
            };
            row.compliance = normal;
            rows.push(row);
            for axis in [u, v] {
                let mut row = Constraint::bilateral(jacobian(axis), -axis.dot(support_velocity));
                row.compliance = tangent;
                rows.push(row);
            }
            if normal != 0. || tangent != 0. {
                next_slots[list].resize(slot, [0.; 2]);
                next_slots[list].push([normal, tangent]);
            }
            if resistance.active() {
                let Participants::Bodies { bodies, frames, .. } = surface.participants else {
                    return Err(Error::InvalidProjection);
                };
                // ChContactNSCrolling always uses the physical time step for
                // angular compliance, including during restitution.
                let factor = (dt * (dt + law.damping)).recip();
                for (axis, compliance) in [
                    (n, resistance.spinning_compliance),
                    (u, resistance.rolling_compliance),
                    (v, resistance.rolling_compliance),
                ] {
                    let mut angular = Vec::with_capacity(6);
                    let mut bias = 0.;
                    for (i, id) in bodies.into_iter().enumerate() {
                        let local = frames[i].rotation.conjugate().rotate(if i == 0 {
                            -axis
                        } else {
                            axis
                        });
                        if let Some(base) = body_offsets[id] {
                            angular.extend([
                                (base + 3, local.x),
                                (base + 4, local.y),
                                (base + 5, local.z),
                            ]);
                        } else {
                            bias += local.dot(rigid[id].angular_velocity);
                        }
                    }
                    let mut row = Constraint::bilateral(angular, bias);
                    row.compliance = compliance * factor;
                    rows.push(row);
                }
            }
            friction.push([surface.friction, resistance.rolling, resistance.spinning]);
        }
        let solved = settings
            .solver
            .solve_lumped_resistance(&mass, &rhs, &mut rows, joint_rows, &friction)
            .map_err(|e| match e {
                SolveError::InvalidSettings => Error::InvalidProjection,
                _ => Error::NonFinite,
            })?;
        for (body, offset) in rigid.iter_mut().zip(body_offsets) {
            if let Some(base) = offset {
                body.correct(dt, &solved.velocity[base..base + 6])?;
            }
        }
        for (node, v) in self
            .next
            .iter_mut()
            .filter(|n| !n.fixed)
            .zip(solved.velocity[node_start..].as_chunks::<3>().0)
        {
            let corrected = Vec3::new(v[0], v[1], v[2]);
            node.position += (corrected - node.velocity) * dt;
            node.velocity = corrected;
            if !node.position.is_finite() {
                return Err(Error::NonFinite);
            }
        }
        let mut reactions = vec![Vec3::ZERO; links.len() + pair_count];
        let (link_rows, contact_rows) = rows.split_at(joint_rows);
        for (out, [x, y, z]) in reactions.iter_mut().zip(link_rows.as_chunks::<3>().0) {
            *out = Vec3::new(x.lambda, y.lambda, z.lambda) * dt.recip();
        }
        let mut torques = if counts[1] == 0 {
            Vec::new()
        } else {
            vec![Vec3::ZERO; pair_count]
        };
        let mut triples = contact_rows.as_chunks::<3>().0.iter();
        for (index, hit) in contacts {
            let [n, u, v] = hit.axes;
            let mut reaction = || {
                let [a, b, c] = triples.next().expect("one triple per contact block");
                (n * a.lambda + u * b.lambda + v * c.lambda) * dt.recip()
            };
            reactions[links.len() + index] = reaction();
            if hit.interface.resistance.active() {
                torques[index] = reaction();
            }
        }
        if reactions
            .iter()
            .chain(&torques)
            .any(|force| !force.is_finite())
        {
            return Err(Error::NonFinite);
        }
        self.commit(time)?;
        *slots = next_slots;
        Ok((reactions, torques))
    }
}

//! The object interface of `ChLoadBodyMesh`: a triangle mesh fixed to a body, with a `ChLoadBodyForce` at each loaded
//! vertex.
//!
//! The rigid step applies the forces through [LinkLoad::Mesh]. [BodyMeshLoad] is the same load as a `ChLoadBase`: the
//! states, `Q`, the Jacobians and the hooks of its forces, which are [LoadCustom] objects with the model [BodyForceLoad].
use super::{BodyLoadable, LinkLoad, LoadContainer, LoadCustom, LoadModel, Loadable};
use crate::{
    math::{Quat, Vec3},
    physics::System,
};

/// The `ComputeQ` of a `ChLoadBodyForce`: a force (N) at a point (m) of one body.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyForceLoad {
    pub force: Vec3,
    /// The force is in body axes (`local_force`), and else in world axes.
    pub local_force: bool,
    pub point: Vec3,
    /// The point is in the body frame (`local_point`), and else in the world frame.
    pub local_point: bool,
    /// The value of the modulation (`m_scale`), 1 without one.
    pub scale: f64,
    /// Off (the default): a local force and point follow the body to the state `x` of the evaluation, as the header
    /// documents. On: they stay where the body itself has them, as compiled (ChLoadsBody.cpp:39-68), so the `K` that
    /// `ChLoadCustom::ComputeJacobian` takes by differences is that of a force that does not turn, at a fixed point.
    pub compiled_quirks: bool,
}

impl BodyForceLoad {
    /// A force in world axes at a point of the body, as `ChLoadBodyMesh::InputSimpleForces` makes it.
    pub fn at_vertex(force: Vec3, point: Vec3) -> Self {
        Self {
            force,
            local_force: false,
            point,
            local_point: true,
            scale: 1.,
            compiled_quirks: false,
        }
    }

    /// `ChLoadBodyForce::GetForce`: the force with the modulation, in the axes of [Self::force].
    pub fn scaled_force(&self) -> Vec3 {
        self.force * self.scale
    }
}

impl LoadModel for BodyForceLoad {
    fn clone_model(&self) -> Box<dyn LoadModel> {
        Box::new(*self)
    }
    /// `ChLoadBodyForce::SupportsCheckpoint`: true.
    fn supports_checkpoint(&self) -> bool {
        true
    }
    fn compute_q(
        &self,
        loadables: &[BodyLoadable],
        x: &[f64],
        _: &[f64],
        q: &mut [f64],
    ) -> Option<()> {
        let [body] = loadables else { return None };
        if !body.is_sub_block_active(0) {
            return Some(());
        }
        let own = body.loadable_state_block_x();
        let at = if self.compiled_quirks { &own[..] } else { x };
        let &[px, py, pz, e0, e1, e2, e3] = at else {
            return None;
        };
        let turn = |v: Vec3| Quat::new(e0, e1, e2, e3).rotate(v);
        let mut force = self.scaled_force();
        if self.local_force {
            force = turn(force);
        }
        let mut point = self.point;
        if self.local_point {
            point = Vec3::new(px, py, pz) + turn(point);
        }
        let f = [force.x, force.y, force.z, 0., 0., 0.];
        q.copy_from_slice(&body.compute_nf_uvw(point, &f, Some(x))?.0);
        Some(())
    }
}

/// `ChLoadBodyMesh`: a mesh in the frame of a body (m), and the forces on its vertices.
#[derive(Debug, Clone)]
pub struct BodyMeshLoad {
    body: BodyLoadable,
    vertices: Vec<Vec3>,
    triangles: Vec<[usize; 3]>,
    /// The vertex and the force of each load.
    applied: Vec<(usize, Vec3)>,
    forces: LoadContainer,
    compiled_quirks: bool,
}

impl BodyMeshLoad {
    /// Most vertices and most triangles of a mesh.
    pub const MAX_MESH: usize = 1 << 18;

    /// `ChLoadBodyMesh(body, mesh)`. None for a vertex that is not finite, a triangle index without a vertex or more than
    /// [Self::MAX_MESH] vertices or triangles.
    pub fn new(
        body: BodyLoadable,
        vertices: Vec<Vec3>,
        triangles: Vec<[usize; 3]>,
    ) -> Option<Self> {
        let finite = vertices.iter().all(|v| v.is_finite());
        let known = triangles.iter().flatten().all(|&i| i < vertices.len());
        let fits = vertices.len().max(triangles.len()) <= Self::MAX_MESH;
        (finite && known && fits).then(|| Self {
            body,
            vertices,
            triangles,
            applied: Vec::new(),
            forces: LoadContainer::default(),
            compiled_quirks: false,
        })
    }

    /// `InputSimpleForces`: the forces (N, world axes) at the vertices `indices` replace the present ones, and are
    /// evaluated at the state of the body. None, unchanged, for another number of indices, an index without a vertex, a
    /// force that is not finite or more than [LoadContainer::MAX_LOADS] forces.
    pub fn input_simple_forces(&mut self, forces: &[Vec3], indices: &[usize]) -> Option<()> {
        (forces.len() == indices.len() && forces.len() <= LoadContainer::MAX_LOADS).then_some(())?;
        let applied = indices.iter().copied().zip(forces.iter().copied());
        self.apply(applied.collect(), self.compiled_quirks)
    }

    fn apply(&mut self, applied: Vec<(usize, Vec3)>, compiled_quirks: bool) -> Option<()> {
        let mut next = LoadContainer::default();
        for &(i, force) in &applied {
            force.is_finite().then_some(())?;
            let mut model = BodyForceLoad::at_vertex(force, *self.vertices.get(i)?);
            model.compiled_quirks = compiled_quirks;
            let mut load = LoadCustom::new(vec![self.body], Box::new(model))?;
            load.set_compiled_quirks(compiled_quirks);
            next.add(load)?;
        }
        next.update()?;
        (self.applied, self.forces) = (applied, next);
        self.compiled_quirks = compiled_quirks;
        Some(())
    }

    /// The compiled behaviour of every force (see [BodyForceLoad::compiled_quirks] and
    /// [LoadCustom::set_compiled_quirks]), present and later. The forces start again without Jacobians.
    pub fn set_compiled_quirks(&mut self, on: bool) -> Option<()> {
        self.apply(self.applied.clone(), on)
    }

    /// The vertex and the world force (N) of each load of [Self::forces].
    pub fn applied(&self) -> &[(usize, Vec3)] {
        &self.applied
    }

    /// `SetContactMesh`: another mesh, without forces. None, unchanged, as for [Self::new].
    pub fn set_contact_mesh(
        &mut self,
        vertices: Vec<Vec3>,
        triangles: Vec<[usize; 3]>,
    ) -> Option<()> {
        *self = Self {
            compiled_quirks: self.compiled_quirks,
            ..Self::new(self.body, vertices, triangles)?
        };
        Some(())
    }

    /// `GetContactMesh`: the vertices in the body frame and the triangles.
    pub fn contact_mesh(&self) -> (&[Vec3], &[[usize; 3]]) {
        (&self.vertices, &self.triangles)
    }

    /// `GetForces`: one load for each force.
    pub fn forces(&self) -> &[LoadCustom] {
        self.forces.loads()
    }

    /// `ChLoadBodyMesh::SupportsCheckpoint`: true.
    pub fn supports_checkpoint(&self) -> bool {
        true
    }

    /// `IsStiff`: false.
    pub fn is_stiff(&self) -> bool {
        false
    }

    /// `LoadGetNumFieldCoords`: 3.
    pub fn num_field_coords(&self) -> usize {
        3
    }

    /// `LoadGetNumCoordsPosLevel`: 7 for each force.
    pub fn num_coords_pos_level(&self) -> usize {
        self.sum(LoadCustom::num_coords_pos_level)
    }

    /// `LoadGetNumCoordsVelLevel`: 6 for each force.
    pub fn num_coords_vel_level(&self) -> usize {
        self.sum(LoadCustom::num_coords_vel_level)
    }

    fn sum(&self, n: fn(&LoadCustom) -> usize) -> usize {
        self.forces().iter().map(n).sum()
    }

    /// `LoadGetStateBlock_x`: the state of the body, once for each force.
    pub fn state_block_x(&self) -> Vec<f64> {
        let states = self.forces().iter().flat_map(LoadCustom::state_block_x);
        states.collect()
    }

    /// `LoadGetStateBlock_w`: the velocity of the body, once for each force.
    pub fn state_block_w(&self) -> Vec<f64> {
        let states = self.forces().iter().flat_map(LoadCustom::state_block_w);
        states.collect()
    }

    /// `LoadStateIncrement`: each block of `x` by its block of `dw`. None for other sizes.
    pub fn state_increment(&self, x: &[f64], dw: &[f64]) -> Option<Vec<f64>> {
        self.sizes(x, dw)?;
        let blocks = x.as_chunks::<7>().0.iter().zip(dw.as_chunks::<6>().0);
        let mut out = Vec::with_capacity(x.len());
        for (load, (x, dw)) in self.forces().iter().zip(blocks) {
            out.extend(load.state_increment(x, dw)?);
        }
        Some(out)
    }

    fn sizes(&self, x: &[f64], w: &[f64]) -> Option<()> {
        let fits = x.len() == self.num_coords_pos_level() && w.len() == self.num_coords_vel_level();
        fits.then_some(())
    }

    /// Change every force, or none.
    fn each(&mut self, change: impl Fn(&mut LoadCustom) -> Option<()>) -> Option<()> {
        let mut next = self.forces.clone();
        (0..next.num_loads()).try_for_each(|i| change(next.load_mut(i)?))?;
        self.forces = next;
        Some(())
    }

    /// `ComputeQ` of every force at the states `x` and `w` of the load. The loads are those of one body, so each force
    /// reads the first block, as in C++. None, unchanged, for other sizes or a refused state.
    pub fn compute_q(&mut self, x: &[f64], w: &[f64]) -> Option<()> {
        self.sizes(x, w)?;
        self.each(|load| load.compute_q(x.get(..7)?, w.get(..6)?))
    }

    /// `ComputeJacobian` of every force, as [Self::compute_q].
    pub fn compute_jacobian(&mut self, x: &[f64], w: &[f64]) -> Option<()> {
        self.sizes(x, w)?;
        self.each(|load| load.compute_jacobian(x.get(..7)?, w.get(..6)?))
    }

    /// `CreateJacobianMatrices` of every force.
    pub fn create_jacobian_matrices(&mut self) {
        self.each(|load| {
            load.create_jacobian_matrices();
            Some(())
        });
    }

    /// `LoadIntLoadResidual_F`: `r += c Q` for every force at the offset of the body. None, unchanged, for a residual too short.
    pub fn load_residual_f(&self, r: &mut [f64], c: f64) -> Option<()> {
        self.forces.load_residual_f(r, c)
    }

    /// `LoadIntLoadResidual_Mv`, which has an empty body: the load has no mass and leaves `r`.
    pub fn load_residual_mv(&self, _r: &mut [f64], _w: &[f64], _c: f64) {}

    /// `LoadIntLoadLumpedMass_Md`, which has an empty body: the load leaves `md` and adds no lumping error.
    pub fn load_lumped_mass(&self, _md: &mut [f64], _c: f64) -> f64 {
        0.
    }

    /// `LoadKRMMatrices` and `InjectKRMMatrices`: the 6 × 6 block of each force that has Jacobians, row-major.
    pub fn krm_blocks(&self, k: f64, r: f64, m: f64) -> Vec<Vec<f64>> {
        let blocks = self.forces().iter().filter_map(LoadCustom::jacobians);
        blocks.map(|j| j.krm(k, r, m)).collect()
    }
}

impl System {
    /// The mesh load `id` of [System::add_body_mesh] as an object at the current state of its body, whose velocity offset
    /// counts the active bodies before it. None for another load, more than [LoadContainer::MAX_LOADS] forces
    /// or a mesh over [BodyMeshLoad::MAX_MESH].
    pub fn body_mesh_load(&self, id: usize) -> Option<BodyMeshLoad> {
        let LinkLoad::Mesh {
            body,
            vertices,
            triangles,
            forces,
        } = self.link_loads.get(id)?
        else {
            return None;
        };
        let mesh = vertices.len().max(triangles.len());
        (forces.len() <= LoadContainer::MAX_LOADS && mesh <= BodyMeshLoad::MAX_MESH)
            .then_some(())?;
        let offset = self.velocity_offsets()[*body].unwrap_or(0);
        let body = BodyLoadable::from_body(self.bodies().get(*body)?, offset)?;
        let mut load = BodyMeshLoad::new(body, vertices.clone(), triangles.clone())?;
        load.apply(forces.clone(), false)?;
        Some(load)
    }

    /// `ChLoadBodyMesh::SetContactMesh` of the mesh load `id`: another mesh, without forces. None, unchanged, for another
    /// load, a mesh that [System::add_body_mesh] refuses or one over [BodyMeshLoad::MAX_MESH].
    pub fn set_body_mesh(
        &mut self,
        id: usize,
        vertices: Vec<Vec3>,
        triangles: Vec<[usize; 3]>,
    ) -> Option<()> {
        let LinkLoad::Mesh { body, .. } = self.link_loads.get(id)? else {
            return None;
        };
        let fits = vertices.len().max(triangles.len()) <= BodyMeshLoad::MAX_MESH;
        let load = LinkLoad::Mesh {
            body: *body,
            vertices,
            triangles,
            forces: Vec::new(),
        };
        (fits && load.valid(&self.joints, self.bodies())).then_some(())?;
        self.link_loads[id] = load;
        Some(())
    }
}

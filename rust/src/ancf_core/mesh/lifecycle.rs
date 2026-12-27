//! `ChMesh::ResetInitialization`, `SyncCollisionModels` and the timers of `ChMesh` (ChMesh.h, ChMesh.cpp).
use super::{Element, Error, Mesh};
use crate::fea::contact::surface::{ContactSurface, SurfaceKind};
use crate::fea::contact::{ContactNode, NodeKind};
use crate::math::{Quat, Vec3};
use crate::timer::{Clock, TimedStep};
use std::{fmt, sync::Arc};

type Build<E> = dyn Fn(&[f64]) -> Result<E, Error> + Send + Sync;

/// `SetupInitial` of an element: builds it on the position coordinates of its nodes.
pub(super) struct Builder<E>(Arc<Build<E>>);

impl<E> Clone for Builder<E> {
    fn clone(&self) -> Self {
        Self(Arc::clone(&self.0))
    }
}

impl<E> fmt::Debug for Builder<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Builder")
    }
}

impl<E: Element> Mesh<E> {
    /// Add the element that `build` makes on the position coordinates of the nodes `ids`, one node after the other
    /// ([`Mesh::gather`]). The mesh keeps `build` for [`Mesh::reset_initialization`].
    pub fn add_built_element(
        &mut self,
        ids: &[usize],
        build: impl Fn(&[f64]) -> Result<E, Error> + Send + Sync + 'static,
    ) -> Result<usize, Error> {
        let element = build(&self.gather(ids)?)?;
        let id = self.add_element(ids, element)?;
        self.builders[id] = Some(Builder(Arc::new(build)));
        Ok(id)
    }

    /// `ResetInitialization`, followed by the initialization of the next step: every element takes the current positions of
    /// its nodes as its reference configuration, so its elastic force there is zero. Plastic states and the state of the last
    /// evaluation are lost; the nodes, loads, links and contacts stay. Refused, with the mesh unchanged, if an element
    /// was added by [`Mesh::add_element`], which gives no way to build it again, or cannot be built at the current state.
    ///
    /// [`Mesh::set_compiled_quirks`] gives the compiled result. The `SetupInitial` of `ChElementTetraCorot_4`
    /// (ChElementTetraCorot_4.cpp:84), `ChElementBar` (ChElementBar.cpp:95), `ChElementCableANCF`
    /// (ChElementCableANCF.cpp:391) and `ChElementBeamEuler` (ChElementBeamEuler.cpp:451) takes `GetX0` of the nodes, which
    /// `ResetInitialization` does not move, and `ChElementShellANCF_3423` keeps the coordinates that `SetNodes` read
    /// (ChElementShellANCF_3423.cpp:76). They keep their reference; the tetrahedron takes its volume from the current
    /// positions, and the cable subtracts its force at the current state. A corotated hexahedron is refused there.
    pub fn reset_initialization(&mut self) -> Result<(), Error>
    where
        E: Clone,
    {
        let mut next = Vec::with_capacity(self.elements.len());
        for ((ids, element), builder) in self.elements.iter().zip(&self.builders) {
            let x = self.gather(ids)?;
            let mut kept = element.clone();
            let v: Vec<f64> = ids.iter().flat_map(|&i| self.nodes[i].v.clone()).collect();
            next.push(if self.compiled_quirks && kept.keep_reference(&x, &v)? {
                kept
            } else {
                (builder.as_ref().ok_or(Error::InvalidInput)?.0)(&x)?
            });
        }
        for ((_, element), new) in self.elements.iter_mut().zip(next) {
            *element = new;
        }
        Ok(())
    }

    /// `IsCollisionEnabled`: always true, as in C++; a mesh without contact surfaces touches nothing.
    pub fn is_collision_enabled(&self) -> bool {
        true
    }

    /// The contact surface `id` as a ChContactSurfaceNodeCloud at the current state of its nodes, without a material: its
    /// collision models are those that `SyncCollisionModels` places.
    pub fn synced_contact_surface(&self, id: usize) -> Option<ContactSurface> {
        let (nodes, radius, _) = self.contact_surface(id)?;
        let mut surface = ContactSurface::new(SurfaceKind::NodeCloud, None, None);
        for node in nodes.iter().map(|&i| &self.nodes[i]) {
            let (x, v) = (&node.x, &node.v);
            let kind = if node.rotates {
                NodeKind::XyzRot
            } else {
                NodeKind::Xyz
            };
            let mut proxy = ContactNode::new(kind, Vec3::new(x[0], x[1], x[2]));
            proxy.pos_dt = Vec3::new(v[0], v[1], v[2]);
            if node.rotates {
                proxy.rot = Quat::new(x[3], x[4], x[5], x[6]);
                proxy.ang_vel_local = Vec3::new(v[3], v[4], v[5]);
            }
            proxy.fixed = node.fixed;
            let k = surface.add_node(proxy).ok()?;
            surface.add_cloud_node(k, radius).ok()?;
        }
        Some(surface)
    }

    /// The clock of the timers, in nanoseconds, or None (the default) for timers that stay as they are.
    pub fn set_clock(&mut self, clock: Option<fn() -> u64>) {
        self.clock = clock;
    }

    /// Seconds that the implicit steps since the last [`Mesh::reset_timers`] spent on the forces of the nodes and elements
    /// (`GetTimeInternalForces`).
    pub fn time_internal_forces(&self) -> f64 {
        self.calls.seconds()[0]
    }

    /// Seconds that these steps spent on the matrices of the elements for the system (`GetTimeJacobianLoad`).
    pub fn time_jacobian_load(&self) -> f64 {
        self.calls.seconds()[1]
    }

    /// Set both timers to zero (`ResetTimers`).
    pub fn reset_timers(&mut self) {
        self.calls.reset_times();
    }

    /// [`Mesh::step_chrono_implicit`] that stops at each reading of its clock, for a caller that cannot give one to
    /// [`Mesh::set_clock`]. It gives the mesh back with the result of the step, or without one for a cancelled step; the mesh
    /// is then as before.
    pub fn timed_step(self, dt: f64) -> TimedStep<Self, Result<(), Error>>
    where
        E: Clone + 'static,
    {
        TimedStep::new(move |time| self.run_timed(dt, Clock::manual(&time)))
    }

    async fn run_timed(mut self, dt: f64, mut clock: Clock) -> (Self, Option<Result<(), Error>>)
    where
        E: Clone,
    {
        let result = match self.check_steppable() {
            Ok((offsets, size)) if dt.is_finite() && dt > 0. => {
                let saved = (self.elements.clone(), self.calls.clone());
                let result = self.implicit_step(&offsets, size, dt, &mut clock).await;
                if result.is_err() {
                    self.elements = saved.0;
                }
                if clock.cancelled() {
                    self.calls = saved.1;
                }
                result
            }
            _ => Err(Error::InvalidInput),
        };
        (self, (!clock.cancelled()).then_some(result))
    }
}

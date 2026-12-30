//! Shared collision detection for the rigid-body contact models.

use super::{Body, Error};
use crate::broadphase::Sweep;
use crate::geometry::shape_list::{self, Collider};
use crate::geometry::{ChildHistory, Contact, MeshContactOptions, Primitive, Sphere};
use crate::math::{Frame, Vec3};

/// Contact generation for rigid meshes and their shared scalar dispatcher.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MeshContactMode {
    /// Use per-triangle contacts for coupled BB with NSC and patches otherwise.
    Auto,
    /// Merge shared supports and reduce coplanar patches.
    Patch,
    /// Test independent triangle children with Chrono's 0.1 m effective radius.
    PerTriangle,
    /// Refresh scalar Bullet contacts between meshes and with rigid primitives.
    /// Shell contacts with capsules use the same scalar support search
    /// on each deformed triangle, with no persistent rigid anchors.
    /// Coupled BB also refreshes direct pairs of spheres, capsules, boxes
    /// and cylinders in scenes without meshes.
    #[default]
    Scalar,
}

/// Resultant rigid contact load in world axes over one accepted step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContactLoad {
    /// Total force in newtons, including sliding or static friction.
    pub force: Vec3,
    /// Moment in N·m about the starting center of mass or the requested world point.
    pub torque: Vec3,
}

/// Accepted contact loads in world axes. Chrono reports the lever-arm
/// moment separately from direct rolling and spinning torques.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContactWrench {
    /// Net force in N, corresponding to ChBody::GetContactForce().
    pub force: Vec3,
    /// Force moment in N·m about the updated center, as in ChBody::GetContactTorque().
    pub torque: Vec3,
    /// Direct couple in N·m from the contact callbacks.
    pub couple: Vec3,
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Moments {
    pub(super) start: Vec3,
    torque: Vec3,
    couple: Vec3,
}

impl super::System {
    // SumAllContactForces uses the accepted pose but the original physical
    // witnesses. Accumulate the two moment terms independently, avoiding
    // subtraction of a potentially much larger direct couple.
    pub(super) fn store_contact_moments(&mut self) {
        self.contact_moments.clear();
        if self.contact_reports.is_empty() {
            return;
        }
        self.contact_moments
            .extend(self.bodies.iter().map(|body| Moments {
                start: body.position,
                ..Moments::default()
            }));
        for report in &self.contact_reports {
            let Hit { a, b, contact } = report.hit;
            self.contact_moments[a].torque -=
                (contact.point_a - self.next[a].position).cross(report.force);
            self.contact_moments[b].torque +=
                (contact.point_b - self.next[b].position).cross(report.force);
            self.contact_moments[a].couple -= report.torque;
            self.contact_moments[b].couple += report.torque;
        }
    }

    /// Forces, force moment about the end-of-step center and direct couple
    /// from the last accepted rigid step. Later edits to the pose do not
    /// move this origin. Zero before stepping, after restore or when clear
    /// of contacts. Unknown bodies or unrepresentable moments return None.
    /// For the combined moment about another point, use [Self::contact_load_at].
    pub fn contact_wrench(&self, id: usize) -> Option<ContactWrench> {
        let force = self.contact_load(id)?.force;
        let m = self.contact_moments.get(id).copied().unwrap_or_default();
        (m.torque.is_finite() && m.couple.is_finite()).then_some(ContactWrench {
            force,
            torque: m.torque,
            couple: m.couple,
        })
    }
}

impl ContactLoad {
    pub(crate) fn add(&mut self, force: Vec3, arm: Vec3) {
        self.force += force;
        self.torque += arm.cross(force);
    }
}

/// Body IDs are ordered to match the witness points and A-to-B normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    pub a: usize,
    pub b: usize,
    pub contact: Contact,
}

/// One rigid contact from the last accepted step. Both reactions act on
/// body B in world coordinates. Body A receives their opposites.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactReport {
    /// Geometry used by the solver, before integrating the bodies.
    pub hit: Hit,
    /// Contact force in N, including friction.
    pub force: Vec3,
    /// Direct rolling/spinning couple in N·m, excluding the moment of the force.
    pub torque: Vec3,
}

impl Body {
    pub(crate) fn active_envelope(&self, nsc: bool) -> f64 {
        if nsc {
            self.collision_envelope
        } else {
            0.
        }
    }

    /// Whether the dispatcher keeps a slot for each child of the shape.
    pub(crate) fn has_child_slots(&self) -> bool {
        let faces = |mesh: &crate::geometry::CollisionMesh| mesh.faces().len() > 1;
        self.mesh.as_ref().is_some_and(faces)
            || self.shapes.as_ref().is_some_and(|s| s.is_compound())
    }

    // The collision object of the body for a pair with a list of shapes.
    fn collider(&self, nsc: bool) -> Option<Collider<'_>> {
        let envelope = self.active_envelope(nsc);
        let frame = self.collision_frame();
        if let Some(shapes) = &self.shapes {
            shapes.collider(frame, envelope)
        } else if let Some(mesh) = &self.mesh {
            Collider::mesh(mesh, frame, envelope, self.mesh_sweep_radius)
        } else {
            Collider::primitive(
                self.primitive_shape()?,
                self.object_frame(),
                self.compound_child(),
                envelope,
                self.scalar_margin(),
            )
        }
    }

    pub(crate) fn scalar_margin(&self) -> f64 {
        if self.mesh.is_some() {
            self.mesh_sweep_radius
        } else if self.cuboid.is_some() {
            self.mesh_box_margin
        } else if self.cylinder.is_some() {
            self.mesh_cylinder_margin
        } else if let Some(capsule) = self.capsule {
            capsule.radius()
        } else {
            self.radius
        }
    }

    fn primitive_shape(&self) -> Option<Primitive> {
        Some(if let Some(s) = self.cuboid {
            Primitive::Cuboid(s)
        } else if let Some(s) = self.capsule {
            Primitive::Capsule(s)
        } else if let Some(s) = self.cylinder {
            Primitive::Cylinder(s)
        } else {
            Primitive::Sphere(Sphere::new(self.radius)?)
        })
    }

    pub(crate) fn primitive(&self) -> Option<(Primitive, Frame)> {
        let shape = self.primitive_shape()?;
        // A sphere centered at the COM needs no rotation for each neighbor.
        if matches!(shape, Primitive::Sphere(_)) && self.reference_to_com.position == Vec3::ZERO {
            return Some((
                shape,
                Frame {
                    position: self.position,
                    ..Frame::IDENTITY
                },
            ));
        }
        Some((shape, self.collision_frame()))
    }
}

// Undo the collision-only offsets, leaving physical sweep radii intact.
fn physical(mut c: Contact, a: f64, b: f64) -> Contact {
    if a > 0. || b > 0. {
        c.point_a -= c.normal * a;
        c.point_b += c.normal * b;
        c.depth += a + b;
    }
    c
}

// Ascending body IDs map to active child pairs in dispatcher order.
// Pairs can survive a frame without contributing any contact points.
pub(super) type ChildPairs =
    std::collections::BTreeMap<(usize, usize), crate::geometry::ChildHistory>;

// Bullet dispatches a compound before a single face or primitive. For equal shape
// classes the older proxy leads, which can change after rebinding.
fn dispatch_second_first(sweep: &Sweep, a: usize, b: usize, compounds: (bool, bool)) -> bool {
    match compounds {
        (false, true) => true,
        (true, false) => false,
        _ => sweep.proxy_precedes(b, a),
    }
}

// True when Bullet's manifold holds `hit.b` as its body 0, so that the B witness of Chrono is `point_a` of the hit.
// A capsule leads a box (ChCollisionAlgorithmsBullet.cpp:43); a sphere has no such rule, because Bullet compiles its
// sphere-box algorithm out and the general convex algorithm keeps the proxy order.
pub(super) fn dispatched_swapped(sweep: &Sweep, bodies: &[Body], hit: &Hit) -> bool {
    let listed = |i: usize| bodies[i].shapes.is_some();
    // A pair with a list of shapes has its hits in the order of its manifolds.
    if listed(hit.a) || listed(hit.b) {
        return false;
    }
    let compound = |i: usize| bodies[i].has_child_slots();
    let capsule_box =
        |a: usize, b: usize| bodies[a].capsule.is_some() && bodies[b].cuboid.is_some();
    let (a, b) = (hit.a, hit.b);
    if capsule_box(a, b) || capsule_box(b, a) {
        return capsule_box(b, a);
    }
    dispatch_second_first(sweep, a, b, (compound(a), compound(b)))
}

// Public hits use sweep order. APGD estimates its first step with N * ones,
// so reversing even one tangent row changes its trajectory. Restore Bullet's
// mesh pair orientation on the step scratch buffer after manifold sorting.
pub(super) fn orient_apgd_mesh_hits(sweep: &Sweep, bodies: &[Body], hits: &mut [Hit]) {
    for hit in hits {
        if bodies[hit.a].shapes.is_some() || bodies[hit.b].shapes.is_some() {
            continue;
        }
        // Mesh queries put the mesh first against a primitive, even if
        // the primitive was inserted earlier. Direct pairs are already
        // oriented by their narrow phase and have no mesh on either side.
        let Some(a) = &bodies[hit.a].mesh else {
            continue;
        };
        let compound_b = bodies[hit.b]
            .mesh
            .as_ref()
            .is_some_and(|b| b.faces().len() > 1);
        let compounds = (a.faces().len() > 1, compound_b);
        if dispatch_second_first(sweep, hit.a, hit.b, compounds) {
            std::mem::swap(&mut hit.a, &mut hit.b);
            std::mem::swap(&mut hit.contact.point_a, &mut hit.contact.point_b);
            hit.contact.normal = -hit.contact.normal;
        }
    }
}

/// Settings of a system that select the pairs and the narrow phase.
#[derive(Clone, Copy, Debug)]
pub(super) struct Dispatch {
    /// The joint solver of a nonsmooth system.
    pub solver: Option<crate::joints::Solver>,
    pub smc: bool,
    pub mesh_mode: MeshContactMode,
    pub box_cylinder_faces: bool,
}

impl Dispatch {
    fn scalar_smc(self) -> bool {
        self.smc && self.mesh_mode == MeshContactMode::Scalar
    }

    fn bullet(self) -> bool {
        self.solver
            .is_some_and(crate::joints::Solver::coupled_contacts)
            || self.scalar_smc()
    }

    fn per_triangle(self) -> bool {
        match self.mesh_mode {
            MeshContactMode::Auto => self.bullet(),
            MeshContactMode::Patch => false,
            MeshContactMode::PerTriangle | MeshContactMode::Scalar => true,
        }
    }
}

/// The broadphase: leave the candidate pairs of `bodies` in `sweep`.
pub(super) fn find_pairs(
    sweep: &mut Sweep,
    bodies: &[Body],
    dispatch: Dispatch,
) -> Result<(), Error> {
    sweep
        .try_candidates(
            bodies,
            dispatch.solver.is_some(),
            dispatch.bullet(),
            dispatch.per_triangle(),
            dispatch.mesh_mode == MeshContactMode::Scalar,
        )
        .map(|_| ())
        .ok_or(Error::InvalidBody)
}

/// The narrow phase on the pairs of [`find_pairs`] for the same bodies and
/// settings. Keep manifold order within each contact list. Chrono reports
/// sliding contacts before contacts with rolling or spinning resistance.
pub(super) fn detect(
    sweep: &mut Sweep,
    bodies: &[Body],
    hits: &mut Vec<Hit>,
    dispatch: Dispatch,
    previous: &ChildPairs,
) -> Result<ChildPairs, Error> {
    // Rebuild from candidates so separated bodies lose their child slots.
    let mut active = ChildPairs::new();
    let mut child_hits = Vec::new();
    let mut mixed_materials = false;
    let mut counts = Vec::new();
    let nsc = dispatch.solver.is_some();
    let mesh_mode = dispatch.mesh_mode;
    let scalar_smc = dispatch.scalar_smc();
    let (bullet, per_triangle) = (dispatch.bullet(), dispatch.per_triangle());
    hits.clear();
    // Limit narrow-phase mesh work even if many bodies share one surface.
    let mut remaining = 1usize << 24;
    let candidates: &Sweep = sweep;
    // A filter edit destroys the old collision algorithm even when
    // both masks admit the same pair after rebinding.
    let edited: std::collections::BTreeSet<_> = candidates
        .mesh_tree
        .iter()
        .flat_map(|tree| tree.filter_edits.iter().map(|e| e.0))
        .collect();
    let rebound = |id| {
        edited.contains(&id)
            || candidates
                .mesh_tree
                .as_ref()
                .is_some_and(|tree| tree.filter_changed(id, &bodies[id]))
    };
    for &(i, j) in &candidates.pairs {
        let envelope = |id: usize| bodies[id].active_envelope(nsc);
        let total = envelope(i) + envelope(j);
        if !total.is_finite() {
            return Err(Error::InvalidBody);
        }
        let lists = [i.min(j), i.max(j)].map(|k| bodies[k].shapes.as_ref().map_or(0, |s| s.id()));
        let offset_box_capsule = |a: usize, b: usize| {
            bodies[a].cuboid.is_some()
                && bodies[a].compound.is_some()
                && bodies[b].capsule.is_some()
                && bodies[b].compound.is_none()
        };
        // Bullet puts a compound before any other shape, but Chrono puts a capsule before a box.
        let mixed = candidates.uses_mesh_tree()
            && (nsc || scalar_smc)
            && (offset_box_capsule(i, j) || offset_box_capsule(j, i));
        if lists != [0; 2] || mixed {
            let first = bodies[i].collider(nsc).ok_or(Error::InvalidBody)?;
            let second = bodies[j].collider(nsc).ok_or(Error::InvalidBody)?;
            let compounds = (first.is_compound(), second.is_compound());
            let swap = dispatch_second_first(candidates, i, j, compounds);
            let (a, b, first, second) = if swap {
                (j, i, second, first)
            } else {
                (i, j, first, second)
            };
            let key = (a.min(b), a.max(b));
            // The children of two compounds are kept for the lower body first.
            let transposed = compounds == (true, true) && a > b;
            let mut state = previous
                .get(&key)
                .filter(|state| state.lists == lists && !rebound(a) && !rebound(b))
                .cloned()
                .unwrap_or_default();
            if transposed {
                state.transpose_compounds();
            }
            let found = shape_list::contacts(
                &first,
                &second,
                &mut state,
                dispatch.box_cylinder_faces,
                &mut remaining,
            )
            .ok_or(Error::InvalidBody)?;
            if transposed {
                state.transpose_compounds();
            }
            state.lists = lists;
            let fixed_pair = bodies[a].fixed && bodies[b].fixed;
            let single = !(compounds.0 || compounds.1);
            let materials = !fixed_pair
                && [a, b].iter().any(|&k| {
                    bodies[k]
                        .shapes
                        .as_ref()
                        .is_some_and(|s| s.mixed_materials())
                });
            mixed_materials |= materials;
            if materials || (bodies.len() >= 3 && bullet && !fixed_pair && !single) {
                child_hits.resize(hits.len(), 0);
                let mut points = found.contacts.iter();
                for (id, &count) in state.child_ids().zip(&found.counts) {
                    let accepted = if nsc || scalar_smc {
                        count
                    } else {
                        points
                            .by_ref()
                            .take(count)
                            .filter(|c| c.contact.depth < 0.)
                            .count()
                    };
                    child_hits.extend(std::iter::repeat_n(id, accepted));
                }
            }
            if !single || !state.direct.points().is_empty() {
                active.insert(key, state);
            }
            if !fixed_pair {
                hits.extend(
                    found
                        .contacts
                        .into_iter()
                        .filter(|c| nsc || scalar_smc || c.contact.depth < 0.)
                        .map(|c| {
                            let (a, b) = if c.reversed { (b, a) } else { (a, b) };
                            Hit {
                                a,
                                b,
                                contact: c.contact,
                            }
                        }),
                );
            }
            continue;
        }
        let known = |state: &&ChildHistory| state.lists == [0; 2];
        if bodies[i].mesh.is_some() || bodies[j].mesh.is_some() {
            let (a, b) = if bodies[i].mesh.is_some() {
                (i, j)
            } else {
                (j, i)
            };
            let mesh = bodies[a].mesh.as_ref().ok_or(Error::InvalidBody)?;
            if let Some(other) = &bodies[b].mesh {
                let (first, second) = (&bodies[a], &bodies[b]);
                if total == 0. && first.mesh_sweep_radius == 0. && second.mesh_sweep_radius == 0. {
                    continue;
                }
                // The sweep gives the higher body ID first. Bullet constructs
                // single-face witnesses in insertion order, with a compound
                // dispatched first against a single face. It derives A from B and the
                // scalar gap. Restore the public sweep order after refresh.
                let scalar = mesh_mode == MeshContactMode::Scalar;
                let (ea, eb) = if scalar {
                    (f64::from(envelope(a) as f32), f64::from(envelope(b) as f32))
                } else {
                    (envelope(a), envelope(b))
                };
                let ra = first.mesh_sweep_radius + ea;
                let rb = second.mesh_sweep_radius + eb;
                // Equal shape classes dispatch in proxy creation order.
                // Rebinding can make the higher body ID the older proxy.
                let compounds = (mesh.faces().len() > 1, other.faces().len() > 1);
                let swap = scalar && dispatch_second_first(candidates, a, b, compounds);
                let reverse_history = scalar && compounds == (true, true) && !swap;
                let margins_a = [ea as f32, first.mesh_sweep_radius as f32];
                let margins_b = [eb as f32, second.mesh_sweep_radius as f32];
                let persistent = mesh.faces().len() > 1 || other.faces().len() > 1;
                let mut history = (scalar && persistent).then(|| {
                    previous
                        .get(&(b, a))
                        .filter(known)
                        .filter(|state| !state.primitive && !rebound(a) && !rebound(b))
                        .cloned()
                        .unwrap_or_default()
                });
                // Cache and checkpoint child IDs always use ascending
                // body order, regardless of the narrow-phase orientation.
                if reverse_history {
                    if let Some(state) = &mut history {
                        state.transpose_compounds();
                    }
                }
                counts.clear();
                let contacts = if swap {
                    other.mesh_pair_query(
                        mesh,
                        [second.collision_frame(), first.collision_frame()],
                        [rb, ra],
                        Some([margins_b, margins_a]),
                        &mut remaining,
                        history.as_mut().map(|h| (h, &mut counts)),
                    )
                } else {
                    mesh.mesh_pair_query(
                        other,
                        [first.collision_frame(), second.collision_frame()],
                        [ra, rb],
                        scalar.then_some([margins_a, margins_b]),
                        &mut remaining,
                        history.as_mut().map(|h| (h, &mut counts)),
                    )
                }
                .ok_or(Error::InvalidBody)?;
                if reverse_history {
                    if let Some(state) = &mut history {
                        state.transpose_compounds();
                    }
                }
                if let Some(state) = history.filter(|state| {
                    !state.order.is_empty()
                        || !state.single.is_empty()
                        || !state.multiple.is_empty()
                }) {
                    // A child may retain points that are outside the reporting
                    // margin. Tag only the witnesses actually emitted.
                    if bodies.len() >= 3 && bullet && !(first.fixed && second.fixed) {
                        child_hits.resize(hits.len(), 0);
                        for (id, &count) in state.child_ids().zip(&counts) {
                            child_hits.extend(std::iter::repeat_n(id, count));
                        }
                        debug_assert_eq!(child_hits.len(), hits.len() + contacts.len());
                    }
                    active.insert((b, a), state);
                }
                // Chrono rejects two inactive contactables only after
                // Bullet updates the child algorithms and their witnesses.
                if first.fixed && second.fixed {
                    continue;
                }
                hits.extend(contacts.into_iter().map(|mut contact| {
                    if swap {
                        std::mem::swap(&mut contact.point_a, &mut contact.point_b);
                        contact.normal = -contact.normal;
                    }
                    Hit {
                        a,
                        b,
                        contact: physical(contact, ea, eb),
                    }
                }));
                continue;
            }
            remaining = remaining
                .checked_sub(mesh.faces().len() + mesh.vertices().len())
                .ok_or(Error::InvalidBody)?;
            let (shape, other) = bodies[b].primitive().ok_or(Error::InvalidBody)?;
            let key = (i.min(j), i.max(j));
            let mut history = (mesh_mode == MeshContactMode::Scalar && mesh.faces().len() > 1)
                .then(|| {
                    previous
                        .get(&key)
                        .filter(known)
                        .filter(|state| state.primitive && !rebound(a) && !rebound(b))
                        .cloned()
                        .unwrap_or_default()
                });
            let frame = bodies[a].collision_frame();
            let sweep = bodies[a].mesh_sweep_radius;
            // cbtCollisionDispatcher takes the smaller of the two
            // cbtCollisionShape contact breaking thresholds.
            let threshold = |radius: f64| {
                per_triangle.then(|| 0.3 * (sweep + envelope(a)).min(radius + envelope(b)))
            };
            let options = |rounding| MeshContactOptions {
                sweep,
                rounding,
                mesh_envelope: envelope(a),
                primitive_envelope: envelope(b),
                mesh_first: per_triangle.then(|| candidates.proxy_precedes(a, b)),
                primitive_child: bodies[b].compound_child(),
            };
            let fixed_pair = bodies[a].fixed && bodies[b].fixed;
            let start = child_hits.len();
            if history.is_some() && bullet && bodies.len() >= 3 && !fixed_pair {
                child_hits.resize(hits.len(), 0);
            }
            let settings = options(bodies[b].scalar_margin());
            let contacts = if mesh_mode == MeshContactMode::Scalar {
                // Keep sphere orientation for Bullet's local-anchor round trip.
                mesh.scalar_query(
                    frame,
                    bodies[b].object_frame(),
                    shape,
                    settings,
                    &mut remaining,
                    history.as_mut().map(|h| (h, &mut child_hits)),
                )
            } else {
                match shape {
                    Primitive::Sphere(s) => mesh.sphere_query(
                        frame,
                        other.position,
                        s.radius(),
                        sweep,
                        total,
                        threshold(s.radius()),
                    ),
                    Primitive::Capsule(c) => mesh.capsule_query(
                        frame,
                        other,
                        c,
                        sweep,
                        total,
                        threshold(c.radius()).map(|extra| (extra, a < b)),
                    ),
                    Primitive::Cuboid(c) => mesh.box_query(frame, other, c, settings),
                    Primitive::Cylinder(c) => mesh.cylinder_query(frame, other, c, settings),
                }
            }
            .ok_or(Error::InvalidBody)?;
            if let Some(mut state) = history.filter(|state| !state.single.is_empty()) {
                state.primitive = true;
                active.insert(key, state);
            }
            if !bullet || bodies.len() < 3 || fixed_pair {
                child_hits.truncate(start);
            }
            if fixed_pair {
                continue;
            }
            hits.extend(
                contacts
                    .into_iter()
                    .filter(|contact| nsc || scalar_smc || contact.depth < 0.)
                    .map(|contact| Hit { a, b, contact }),
            );
            continue;
        }
        if scalar_smc && bodies[i].fixed && bodies[j].fixed {
            continue;
        }
        // Sharp SMC boxes and cylinders have zero breaking distance.
        // Keep their analytical contacts to avoid losing them on refresh.
        if candidates.uses_mesh_tree()
            && (nsc || (bodies[i].scalar_margin() > 0. && bodies[j].scalar_margin() > 0.))
        {
            // Chrono always constructs its capsule-box manifold with the
            // capsule first. Other direct pairs use proxy creation order.
            let capsule_box =
                |a: usize, b: usize| bodies[a].capsule.is_some() && bodies[b].cuboid.is_some();
            // A compound comes before a shape without a frame of its own.
            let compound = |k: usize| bodies[k].compound.is_some();
            let first = if compound(i) != compound(j) {
                compound(i)
            } else {
                capsule_box(i, j) || (!capsule_box(j, i) && candidates.proxy_precedes(i, j))
            };
            let (a, b) = if first { (i, j) } else { (j, i) };
            let first = bodies[a].primitive_shape().ok_or(Error::InvalidBody)?;
            let second = bodies[b].primitive_shape().ok_or(Error::InvalidBody)?;
            let key = (a.min(b), a.max(b));
            let mut direct = previous
                .get(&key)
                .filter(known)
                .filter(|_| !rebound(a) && !rebound(b))
                .map(|state| state.direct.clone())
                .unwrap_or_default();
            let contacts = Primitive::scalar_direct_in(
                [first, second],
                [bodies[a].object_frame(), bodies[b].object_frame()],
                [bodies[a].compound_child(), bodies[b].compound_child()],
                [envelope(a), envelope(b)],
                [bodies[a].scalar_margin(), bodies[b].scalar_margin()],
                dispatch.box_cylinder_faces,
                &mut direct,
            )
            .ok_or(Error::InvalidBody)?;
            if !direct.points().is_empty() {
                active.insert(
                    key,
                    crate::geometry::ChildHistory {
                        direct,
                        ..Default::default()
                    },
                );
            }
            if !(bodies[a].fixed && bodies[b].fixed) {
                // A filter edit can reverse proxy order without changing
                // the public cylinder, box, capsule, sphere ordering.
                let rank = |id: usize| {
                    (
                        bodies[id].cylinder.is_none(),
                        bodies[id].cuboid.is_none(),
                        bodies[id].capsule.is_none(),
                        id,
                    )
                };
                let swap = rank(a) > rank(b);
                hits.extend(contacts.into_iter().map(|mut contact| {
                    if swap {
                        std::mem::swap(&mut contact.point_a, &mut contact.point_b);
                        contact.normal = -contact.normal;
                        Hit {
                            a: b,
                            b: a,
                            contact,
                        }
                    } else {
                        Hit { a, b, contact }
                    }
                }));
            }
            continue;
        }
        // Cylinder, box, capsule, sphere. For two cylinders or two boxes,
        // use the lower ID first. Preserve the historic sweep order otherwise.
        let (i, j) = if bodies[j].cylinder.is_some()
            || (bodies[i].cylinder.is_none() && bodies[j].cuboid.is_some())
            || (bodies[i].radius > 0. && bodies[j].capsule.is_some())
        {
            (j, i)
        } else {
            (i, j)
        };
        let (a, b) = (&bodies[i], &bodies[j]);
        let (Some((first, fa)), Some((second, fb))) = (a.primitive(), b.primitive()) else {
            continue;
        };
        if let Primitive::Sphere(sphere) = second {
            if let Some(contact) = first.sphere_with_margin(fa, sphere, fb, total, bullet) {
                hits.push(Hit {
                    a: i,
                    b: j,
                    contact,
                });
            }
            continue;
        }
        first.contacts(fa, second, fb, total, &mut |contact| {
            hits.push(Hit {
                a: i,
                b: j,
                contact,
            });
        });
    }
    if nsc
        && hits.iter().any(|hit| {
            let c = hit.contact;
            !c.point_a.is_finite() || !c.point_b.is_finite() || !c.depth.is_finite()
        })
    {
        return Err(Error::InvalidBody);
    }
    // Direct witnesses at the end of the list have implicit child ID 0.
    // A sort can move an earlier compound witness into one of these slots.
    if mixed_materials || (sweep.callbacks.is_some() && !child_hits.is_empty()) {
        child_hits.resize(hits.len(), 0);
    }
    sweep.order_manifolds(bodies, hits, &mut child_hits, previous, &active);
    if sweep.callbacks.is_some() {
        sweep.callbacks = Some(super::manifolds::collect(
            sweep,
            bodies,
            hits,
            &child_hits,
            scalar_smc,
            nsc && bullet,
        ));
    }
    // Retain separated anchors for the next collision pass. Filter only
    // after sorting so child IDs still line up with the manifold slots.
    sweep.material_children = if mixed_materials {
        child_hits
    } else {
        Vec::new()
    };
    if scalar_smc {
        super::retain_hits(hits, &mut sweep.material_children, |hit| {
            hit.contact.depth < 0.
        });
    }
    if nsc && bullet && hits.len() > 1 {
        // ChContactContainerNSC injects its three-row list first. Keep
        // the dispatcher's persistent slot order independent of material.
        if mixed_materials {
            let mut paired: Vec<_> = hits
                .drain(..)
                .zip(sweep.material_children.drain(..))
                .collect();
            paired.sort_by_key(|(hit, _)| resisted(bodies, hit));
            for (hit, child) in paired {
                hits.push(hit);
                sweep.material_children.push(child);
            }
        } else {
            hits.sort_by_key(|hit| resisted(bodies, hit));
        }
    }
    Ok(active)
}

pub(super) fn resisted(bodies: &[Body], hit: &Hit) -> bool {
    let resistance = bodies[hit.a].resistance.combine(bodies[hit.b].resistance);
    resistance.rolling > 0. || resistance.spinning > 0.
}

#[cfg(test)]
mod tests {
    use super::*;

    // Both phases, as the system runs them.
    fn run_both(
        sweep: &mut Sweep,
        bodies: &[Body],
        hits: &mut Vec<Hit>,
        solver: Option<crate::joints::Solver>,
        smc: bool,
        mesh_mode: MeshContactMode,
        previous: &ChildPairs,
    ) -> Result<ChildPairs, Error> {
        let dispatch = Dispatch {
            solver,
            smc,
            mesh_mode,
            box_cylinder_faces: false,
        };
        find_pairs(sweep, bodies, dispatch)?;
        detect(sweep, bodies, hits, dispatch, previous)
    }
    use crate::math::Vec3;

    #[test]
    fn a_capsule_leads_a_box_and_other_pairs_keep_the_proxy_order() {
        let mut capsule = Body::new(1., Vec3::ZERO).unwrap();
        capsule.capsule = crate::geometry::Capsule::sized(0.1, 0.4);
        let cuboid = Body::cuboid(1., Vec3::ZERO, Vec3::new(1., 1., 1.)).unwrap();
        let mut sphere = Body::new(1., Vec3::ZERO).unwrap();
        sphere.radius = 0.1;
        let bodies = [cuboid, capsule, sphere];
        let hit = |a, b| Hit {
            a,
            b,
            contact: Contact {
                point_a: Vec3::ZERO,
                point_b: Vec3::ZERO,
                normal: Vec3::Z,
                depth: 0.,
                effective_radius: 0.1,
            },
        };
        let sweep = Sweep::default();
        let order = |a, b| dispatched_swapped(&sweep, &bodies, &hit(a, b));
        assert_eq!([order(0, 1), order(1, 0)], [true, false]);
        assert_eq!([order(0, 2), order(2, 0)], [false, true]);
        assert_eq!([order(1, 2), order(2, 1)], [false, true]);
    }

    /// A box with a shape frame leads the pair as a compound, but Chrono runs the capsule first. The same box as a list
    /// of [Body::set_collision_model] has the contacts of the compiled class (body-shape-list.csv, scene 13).
    #[test]
    fn a_framed_box_meets_a_plain_capsule() {
        use crate::collision::{CollisionShape, ModelDefaults};
        use crate::joints::Solver;
        use crate::math::Quat;
        use crate::physics::{contact_material::ContactMethod, Body, System};
        let scene = |list: bool| {
            let mut world = System::new(-9.81 * Vec3::Z);
            world.joint_solver = Solver::ChronoPsor;
            assert!(world.set_nsc(Some(Default::default())));
            let sides = Vec3::new(4., 4., 1.);
            let mut floor = Body::cuboid(1., Vec3::Z * -0.5, sides).unwrap();
            floor.fixed = true;
            if list {
                let mut model = ModelDefaults::for_system(ContactMethod::Nsc).model();
                let shape = CollisionShape::cuboid(None, sides).unwrap();
                let frame = Frame::new(Vec3::Z * -0.5, Quat::IDENTITY);
                assert!(model.add_shape(shape, frame));
                floor.position = Vec3::ZERO;
                assert!(floor.set_collision_model(&model));
            } else {
                floor.compound = Some(Frame::IDENTITY);
            }
            world.add_body(floor);
            let mut bar = Body::capsule(2., Vec3::Z * 0.13, 0.1, 0.5).unwrap();
            bar.orientation = Quat::from_axis_angle(Vec3::Y, 1.45);
            bar.velocity = Vec3::new(0.3, 0.1, -0.5);
            world.add_body(bar);
            world
        };
        let state = |world: &System| {
            let b = world.body(1).unwrap();
            (b.position, b.orientation, b.velocity, b.angular_velocity)
        };
        let (mut framed, mut list) = (scene(false), scene(true));
        let mut resumed = None;
        let mut contacts = 0;
        for step in 0..150 {
            if step == 75 {
                resumed = System::from_checkpoint(&framed.checkpoint().unwrap());
                assert!(resumed.is_some());
            }
            framed.step(0.002).unwrap();
            list.step(0.002).unwrap();
            assert_eq!(state(&framed), state(&list), "step {step}");
            if let Some(world) = &mut resumed {
                world.step(0.002).unwrap();
                assert_eq!(state(&framed), state(world), "resumed step {step}");
            }
            contacts += framed.contact_reports().len();
        }
        assert!(contacts > 100, "{contacts}");
    }

    fn fixed_squares(count: usize, fan: Option<usize>) -> crate::physics::System {
        use crate::{
            geometry::CollisionMesh,
            joints::Solver,
            physics::{Nsc, System},
            surface::TriangleMesh,
        };
        let mut world = System {
            gravity: Vec3::ZERO,
            mesh_contact_mode: MeshContactMode::Scalar,
            joint_solver: Solver::BarzilaiBorweinContact,
            ..System::default()
        };
        assert!(world.set_nsc(Some(Nsc::default())));
        for i in 0..count {
            let mut vertices = vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y];
            let faces = if fan == Some(i) {
                vertices.push((Vec3::X + Vec3::Y) * 0.5);
                vec![[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]]
            } else {
                vec![[0, 1, 2], [1, 3, 2]]
            };
            let mut body = Body::new(1., Vec3::Z * (i as f64 / 64.)).unwrap();
            body.fixed = true;
            body.mesh =
                Some(CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap());
            body.mesh_sweep_radius = 1. / 32.;
            world.add_body(body);
        }
        world.step(1. / 256.).unwrap();
        assert!(world.contacts().unwrap().is_empty());
        world
    }

    #[test]
    fn rebound_compounds_keep_canonical_child_indices() {
        use crate::physics::System;
        let mut world = fixed_squares(2, None);
        assert_eq!(world.child_pairs[&(0, 1)].order, [3, 1, 2, 0]);
        assert!(world.set_collision_filter(0, 0, 1));
        world.step(1. / 256.).unwrap();
        assert!(world.contacts().unwrap().is_empty());
        let state = &world.child_pairs[&(0, 1)];
        assert_eq!(state.order, [3, 2, 1, 0]);
        let counts: Vec<_> = state
            .order
            .iter()
            .map(|&id| state.manifolds[id as usize].points().len())
            .collect();
        assert_eq!(counts, [1, 2, 0, 3]);
        let saved = world.checkpoint().unwrap();
        let mut replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(replay.checkpoint().unwrap(), saved);
        for scene in [&mut world, &mut replay] {
            scene.body_mut(1).unwrap().fixed = false;
            let hits = scene.contacts().unwrap();
            let xy: Vec<_> = hits
                .iter()
                .map(|h| (h.contact.point_a.x, h.contact.point_a.y))
                .collect();
            assert_eq!(
                xy,
                [(1., 1.), (1., 0.), (0., 1.), (0., 0.), (1., 0.), (0., 1.)]
            );
            scene.step(1. / 256.).unwrap();
            assert_eq!(scene.child_pairs[&(0, 1)].order, [3, 2, 1, 0]);
        }
        assert_eq!(world.checkpoint().unwrap(), replay.checkpoint().unwrap());
    }

    #[test]
    fn unequal_rebound_compounds_preserve_sparse_face_slots() {
        use crate::physics::System;
        // mesh-proxies.sh reports the rebound pair in body order 1,0.
        // Each entry here is (face on body 0, face on body 1, point count).
        for (fan, expected, xy) in [
            (
                1,
                [
                    (1, 3, 0),
                    (1, 2, 1),
                    (1, 1, 1),
                    (1, 0, 2),
                    (0, 3, 0),
                    (0, 2, 1),
                    (0, 1, 0),
                    (0, 0, 3),
                ],
                [
                    (0., 1.),
                    (1., 1.),
                    (1., 0.),
                    (0.5, 0.5),
                    (0., 1.),
                    (0., 0.),
                    (1., 0.),
                    (0.5, 0.5),
                ],
            ),
            (
                0,
                [
                    (3, 1, 0),
                    (2, 1, 1),
                    (1, 1, 1),
                    (3, 0, 2),
                    (2, 0, 1),
                    (1, 0, 1),
                    (0, 1, 0),
                    (0, 0, 2),
                ],
                [
                    (1., 1.),
                    (1., 1.),
                    (0., 0.),
                    (0., 1.),
                    (0., 1.),
                    (1., 0.),
                    (0., 0.),
                    (1., 0.),
                ],
            ),
        ] {
            let mut world = fixed_squares(2, Some(fan));
            assert!(world.set_collision_filter(0, 0, 1));
            world.step(1. / 256.).unwrap();
            assert!(world.contacts().unwrap().is_empty());
            let slots: Vec<_> = world.child_pairs[&(0, 1)]
                .multiple
                .iter()
                .map(|&((a, b), ref m)| (a, b, m.points().len()))
                .collect();
            assert_eq!(slots, expected);
            let saved = world.checkpoint().unwrap();
            let mut restored = System::from_checkpoint(&saved).unwrap();
            assert_eq!(restored.checkpoint().unwrap(), saved);
            for scene in [&mut world, &mut restored] {
                scene.body_mut(1).unwrap().fixed = false;
                let hits = scene.contacts().unwrap();
                assert_eq!(hits.len(), xy.len());
                for (h, (x, y)) in hits.iter().zip(xy) {
                    for p in [h.contact.point_a, h.contact.point_b] {
                        assert_eq!((p.x, p.y), (x, y));
                    }
                }
                scene.step(1. / 256.).unwrap();
            }
            assert_eq!(world.checkpoint().unwrap(), restored.checkpoint().unwrap());
        }
    }

    #[test]
    fn fixed_compounds_retain_children_without_solver_hits() {
        use crate::physics::System;
        let mut world = fixed_squares(3, None);
        assert_eq!(world.child_pairs.len(), 3);
        assert_eq!(world.sweep.dispatch_order, [(0, 1), (1, 2), (0, 2)]);
        assert_eq!(world.sweep.manifold_order.len(), 12);
        // mesh-proxies.sh observes one empty child per pair. Its slot
        // remains between the one-point and two-point manifolds.
        for history in world.child_pairs.values() {
            assert_eq!(history.order, [3, 1, 2, 0]);
            let counts = history
                .order
                .iter()
                .map(|&id| history.manifolds[id as usize].points().len())
                .collect::<Vec<_>>();
            assert_eq!(counts, [1, 0, 2, 3]);
        }
        let saved = world.checkpoint().unwrap();
        let mut restored = System::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.sweep.manifold_order, world.sweep.manifold_order);
        assert_eq!(restored.child_pairs, world.child_pairs);
        for scene in [&mut world, &mut restored] {
            scene.body_mut(2).unwrap().fixed = false;
            let hits = scene.contacts().unwrap();
            assert_eq!(hits.len(), 12);
            assert!(hits[..6].iter().all(|h| (h.a, h.b) == (2, 1)));
            assert!(hits[6..].iter().all(|h| (h.a, h.b) == (2, 0)));
            scene.step(1. / 256.).unwrap();
            assert_eq!(scene.sweep.dispatch_order, [(0, 1), (2, 1), (2, 0)]);
        }
        assert_eq!(world.checkpoint().unwrap(), restored.checkpoint().unwrap());
    }

    fn ball(position: Vec3) -> Body {
        let mut b = Body::new(1., position).unwrap();
        b.radius = 1.;
        b
    }

    fn block(position: Vec3) -> Body {
        Body::cuboid(1., position, Vec3::new(2., 2., 2.)).unwrap()
    }

    fn capsule(position: Vec3) -> Body {
        Body::capsule(1., position, 1., 1.).unwrap()
    }

    fn cylinder(position: Vec3) -> Body {
        Body::cylinder(1., position, 1., 1.).unwrap()
    }

    #[test]
    fn cylinder_dimensions_and_exclusive_shape_checks() {
        use crate::physics::System;
        for (mass, radius, height) in [(0., 1., 1.), (1., 0., 1.), (1., 1., 0.), (1., f64::MAX, 1.)]
        {
            assert!(Body::cylinder(mass, Vec3::ZERO, radius, height).is_err());
        }
        let mut world = System::default();
        let id = world.add_body(cylinder(Vec3::ZERO));
        for mut b in [ball(Vec3::X), block(Vec3::X), capsule(Vec3::X)] {
            b.cylinder = world.bodies()[id].cylinder;
            *world.body_mut(id).unwrap() = b;
            assert!(world.contacts().is_err());
            assert!(world.checkpoint().is_none());
            assert!(world.step(0.01).is_err());
            assert_eq!(world.time(), 0.);
        }
    }

    #[test]
    fn apgd_primitive_first_only_for_single_face_meshes() {
        use crate::{geometry::CollisionMesh, joints::Solver, surface::TriangleMesh};
        for compound in [false, true] {
            let mut sweep = Sweep::default();
            let mut sphere = ball(Vec3::new(0.25, 0.25, 0.27));
            sphere.radius = 0.25;
            let mut support = Body::new(1., Vec3::ZERO).unwrap();
            let mut faces = vec![[0, 1, 2]];
            if compound {
                faces.push([1, 3, 2]);
            }
            let mesh =
                TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y], faces)
                    .unwrap();
            support.mesh = Some(CollisionMesh::new(mesh).unwrap());
            support.fixed = true;
            support.mesh_sweep_radius = 1. / 32.;
            let bodies = [sphere, support];
            let mut hits = vec![];
            run_both(
                &mut sweep,
                &bodies,
                &mut hits,
                Some(Solver::Apgd),
                false,
                MeshContactMode::Scalar,
                &ChildPairs::new(),
            )
            .unwrap();
            assert_eq!(hits.len(), 1);
            let public = hits[0];
            assert_eq!((public.a, public.b), (1, 0));
            orient_apgd_mesh_hits(&sweep, &bodies, &mut hits);
            let internal = hits[0];
            assert_eq!(internal.contact.depth, public.contact.depth);
            if compound {
                assert_eq!((internal.a, internal.b), (1, 0));
                assert_eq!(internal.contact.normal, public.contact.normal);
            } else {
                assert_eq!((internal.a, internal.b), (0, 1));
                assert_eq!(internal.contact.normal, -public.contact.normal);
                assert_eq!(internal.contact.point_a, public.contact.point_b);
                assert_eq!(internal.contact.point_b, public.contact.point_a);
            }
        }
    }

    #[test]
    fn mixed_contacts_keep_shape_orientation_in_either_insertion_order() {
        let mut sweep = Sweep::default();
        let mut hits = Vec::new();
        let offset = Vec3::X * 1.75;
        for [a, b] in [
            [block(Vec3::ZERO), ball(offset)],
            [capsule(Vec3::ZERO), ball(offset)],
            [block(Vec3::ZERO), capsule(offset)],
            [cylinder(Vec3::ZERO), ball(offset)],
            [cylinder(Vec3::ZERO), block(offset)],
            [cylinder(Vec3::ZERO), capsule(offset)],
        ] {
            for bodies in [[a.clone(), b.clone()], [b, a]] {
                run_both(
                    &mut sweep,
                    &bodies,
                    &mut hits,
                    None,
                    false,
                    MeshContactMode::Auto,
                    &ChildPairs::new(),
                )
                .unwrap();
                assert!(!hits.is_empty());
                for hit in &hits {
                    assert_eq!(bodies[hit.a].position, Vec3::ZERO);
                    assert_eq!(bodies[hit.b].position, offset);
                    assert_eq!(hit.contact.normal, Vec3::X);
                    assert_eq!(hit.contact.depth, -0.25);
                    assert_eq!(hit.contact.point_a.x, 1.);
                    assert_eq!(hit.contact.point_b.x, 0.75);
                }
            }
        }
        run_both(
            &mut sweep,
            &[],
            &mut hits,
            None,
            false,
            MeshContactMode::Auto,
            &ChildPairs::new(),
        )
        .unwrap();
        assert!(hits.is_empty());
    }

    #[test]
    fn ordered_pairs_and_box_manifold_match_direct_query() {
        let bodies = [
            ball(Vec3::ZERO),
            ball(Vec3::X),
            ball(Vec3::Y),
            block(Vec3::Z * 6.),
            block(Vec3::Z * 7.5),
            capsule(Vec3::Z * 13.),
            capsule(Vec3::Z * 15.5),
        ];
        let mut hits = Vec::new();
        run_both(
            &mut Sweep::default(),
            &bodies,
            &mut hits,
            None,
            false,
            MeshContactMode::Auto,
            &ChildPairs::new(),
        )
        .unwrap();
        let ids: Vec<_> = hits.iter().map(|h| (h.a, h.b)).collect();
        assert_eq!(
            ids,
            [
                (1, 0),
                (2, 0),
                (2, 1),
                (3, 4),
                (3, 4),
                (3, 4),
                (3, 4),
                (6, 5)
            ]
        );
        let (a, b) = (&bodies[3], &bodies[4]);
        let expected = a
            .cuboid
            .unwrap()
            .contact_cuboid(a.frame(), b.cuboid.unwrap(), b.frame());
        assert_eq!(
            hits[3..7].iter().map(|h| h.contact).collect::<Vec<_>>(),
            expected
        );
        for hit in hits {
            let delta = bodies[hit.b].position - bodies[hit.a].position;
            assert!(hit.contact.normal.dot(delta) > 0.);
        }
    }
}

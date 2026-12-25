//! One contact of a [System] as an object: the geometry of `ChContact` on [Hit], and [NscContact] for `ChContactNSC`
//! and `ChContactNSCrolling` (src/chrono/physics/ChContactNSC.cpp, ChContactNSCrolling.cpp). The steps of the system
//! build their rows without these objects, from the same functions; an object serves a caller that assembles or
//! inspects a contact itself. [super::SmcContact] is the penalty contact and [super::ContactContainer] a list of them.
//!
//! Lengths are in m, forces in N, torques in N m and multipliers in N s. The contact axes are the normal from body A to
//! body B and the tangents U and V; a force acts on body B.
//!
//! Documented behaviour is the default. `ChContactNSC::Reset` reinitializes a contact for reuse, but the compiled code
//! leaves the compliance terms of its rows (ChContactNSC.cpp:35-85), and a rigid or bouncing contact never writes them
//! (ChContactNSC.cpp:117-176): a contact list that reuses the object of a compliant contact for a rigid one solves it
//! with the old compliance. [NscContact::set_compiled_quirks] gives that result.
use super::{contact_material::CompositeNsc, BodyContactable, Hit, System};
use crate::{
    descriptor::{ConstraintFlags, ConstraintMode, DescriptorInsertion, DescriptorRow},
    fea::contact::ContactError,
    joints::contact::{compliance_scale, rebound},
    math::{contact_axes, Frame, Quat, Vec3},
};

impl Hit {
    /// `ChContact::GetContactPlane`: the contact axes in world axes: the normal, and the tangents U and V built from
    /// the normal and global Y (`ChMatrix33::SetFromAxisX`).
    pub fn contact_plane(&self) -> [Vec3; 3] {
        contact_axes(self.contact.normal)
    }

    /// `ChContact::GetContactCoords`: the contact axes with their origin at the point of body B.
    pub fn contact_coords(&self) -> Frame {
        let [n, u, v] = self.contact_plane();
        Frame {
            position: self.contact.point_b,
            rotation: Quat::from_axes(n, u, v),
        }
    }

    /// Points, distance and radius finite, a unit normal, and two different bodies.
    pub(crate) fn valid_geometry(&self) -> bool {
        let c = &self.contact;
        self.a != self.b
            && c.point_a.is_finite()
            && c.point_b.is_finite()
            && c.depth.is_finite()
            && c.effective_radius.is_finite()
            && c.effective_radius >= 0.
            && c.normal.is_finite()
            && (c.normal.norm_squared() - 1.).abs() <= 1e-9
    }

    /// The two bodies as contactables.
    pub(crate) fn contactables<'a>(
        &self,
        system: &'a System,
    ) -> Result<[BodyContactable<'a>; 2], ContactError> {
        let body = |i| system.contactable(i).ok_or(ContactError::Index);
        Ok([body(self.a)?, body(self.b)?])
    }
}

/// `v` in the axes `plane`.
pub(super) fn to_plane([n, u, v]: [Vec3; 3], w: Vec3) -> Vec3 {
    Vec3::new(n.dot(w), u.dot(w), v.dot(w))
}

/// `v` given in the axes `plane`, in world axes.
pub(super) fn from_plane([n, u, v]: [Vec3; 3], w: Vec3) -> Vec3 {
    n * w.x + u * w.y + v * w.z
}

/// `L[offset..offset + n]`, or None when the range does not fit.
fn slice(l: &[f64], offset: usize, n: usize) -> Result<&[f64], ContactError> {
    offset
        .checked_add(n)
        .and_then(|end| l.get(offset..end))
        .ok_or(ContactError::Index)
}

fn finite(v: &[f64]) -> Result<(), ContactError> {
    v.iter()
        .all(|x| x.is_finite())
        .then_some(())
        .ok_or(ContactError::NonFinite)
}

/// `ChContactNSC`, and with rolling or spinning friction `ChContactNSCrolling`: a complementarity contact between two
/// bodies with the rows N, U and V, and then Rx (spin), Ru and Rv (roll).
#[derive(Clone, Debug)]
pub struct NscContact {
    hit: Hit,
    rows: Vec<DescriptorRow>,
    composite: CompositeNsc,
    friction: f64,
    rolling_friction: f32,
    spinning_friction: f32,
    min_rebound_speed: f64,
    force: Vec3,
    torque: Vec3,
    cache: Option<[f32; 3]>,
    /// The body velocity offsets of the system: None for an inactive body.
    offsets: [Option<usize>; 2],
    compiled_quirks: bool,
}

impl NscContact {
    /// The contact `hit` of `system` with the material `composite`: `ChContactNSCrolling` when `composite` has rolling
    /// or spinning friction, else `ChContactNSC`, as `ChContactContainerNSC::InsertContact` selects. `cache` is the
    /// reaction cache of the contact manifold (N, U and V), which gives the first reaction. The minimum rebound speed
    /// is the bounce threshold of the system.
    pub fn new(
        system: &System,
        hit: Hit,
        composite: &CompositeNsc,
        cache: Option<[f32; 3]>,
    ) -> Result<Self, ContactError> {
        let mut contact = Self {
            hit,
            rows: Vec::new(),
            composite: *composite,
            friction: 0.,
            rolling_friction: 0.,
            spinning_friction: 0.,
            min_rebound_speed: 0.,
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
            cache: None,
            offsets: [None; 2],
            compiled_quirks: false,
        };
        contact.reset(system, hit, composite, cache)?;
        Ok(contact)
    }

    /// `Reset`: reinitialize the contact for reuse, with the arguments of [Self::new]. The number of rows follows the
    /// new material. An error leaves the contact as it was: [ContactError::Index] for an unknown body or a system that
    /// is not in NSC mode, [ContactError::NonFinite] for a geometry or a material that is not valid.
    pub fn reset(
        &mut self,
        system: &System,
        hit: Hit,
        composite: &CompositeNsc,
        cache: Option<[f32; 3]>,
    ) -> Result<(), ContactError> {
        let settings = system.nsc.ok_or(ContactError::Index)?;
        let bodies = hit.contactables(system)?;
        let positive = |v: f32| v.is_finite() && v >= 0.;
        if !hit.valid_geometry()
            || !composite.values().into_iter().all(positive)
            || !cache.is_none_or(|c| c.iter().all(|v| v.is_finite()))
        {
            return Err(ContactError::NonFinite);
        }
        let plane = hit.contact_plane();
        let [a, b] = bodies;
        let ja = a.jacobian_for_contact_part(hit.contact.point_a, plane, false)?;
        let jb = b.jacobian_for_contact_part(hit.contact.point_b, plane, true)?;
        let mut sides = vec![[ja.n, jb.n], [ja.u, jb.u], [ja.v, jb.v]];
        let rolling = composite.rolling_friction > 0. || composite.spinning_friction > 0.;
        if rolling {
            let ja = a.jacobian_for_rolling_contact_part(plane, false)?;
            let jb = b.jacobian_for_rolling_contact_part(plane, true)?;
            sides.extend([[ja.n, jb.n], [ja.u, jb.u], [ja.v, jb.v]]);
        }
        let old = &self.rows;
        let rows = sides
            .into_iter()
            .enumerate()
            .map(|(i, jacobian)| {
                let mut row = DescriptorRow {
                    variables: [hit.a, hit.b],
                    jacobian,
                    flags: ConstraintFlags::valid().with_mode(ConstraintMode::Friction),
                    ..DescriptorRow::default()
                };
                if let Some(old) = old.get(i).filter(|_| self.compiled_quirks) {
                    (row.bias, row.lambda, row.flags) = (old.bias, old.lambda, old.flags);
                }
                row
            })
            .collect();
        *self = Self {
            hit,
            rows,
            composite: *composite,
            friction: f64::from(composite.static_friction),
            rolling_friction: composite.rolling_friction,
            spinning_friction: composite.spinning_friction,
            min_rebound_speed: settings.bounce_threshold,
            force: cache.map_or(Vec3::ZERO, |[n, u, v]| {
                Vec3::new(f64::from(n), f64::from(u), f64::from(v))
            }),
            torque: Vec3::ZERO,
            cache,
            offsets: [a.offset_w(), b.offset_w()],
            compiled_quirks: self.compiled_quirks,
        };
        Ok(())
    }

    /// With `true`, [Self::reset] keeps the compliance, the known term and the multiplier of each row, as the compiled
    /// class does.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// The bodies (`GetObjA`, `GetObjB`) and the geometry of the contact.
    pub fn hit(&self) -> &Hit {
        &self.hit
    }

    /// The composite material of the last [Self::reset].
    pub fn composite(&self) -> &CompositeNsc {
        &self.composite
    }

    /// Whether the contact is a `ChContactNSCrolling`, with 6 rows in place of 3.
    pub fn is_rolling(&self) -> bool {
        self.rows.len() == 6
    }

    /// `GetContactForce`: the force on body B in the contact axes.
    pub fn contact_force(&self) -> Vec3 {
        self.force
    }

    /// `GetContactTorque`: the rolling and spinning couple on body B in the contact axes. In C++ the query of
    /// ChContactNSCrolling is not `const` (ChContactNSCrolling.h:49), so it does not override that of ChContact, and a
    /// call through the base class gives zero; the containers call the right one.
    pub fn contact_torque(&self) -> Vec3 {
        self.torque
    }

    /// `GetFriction`: the sliding friction coefficient of the normal row.
    pub fn friction(&self) -> f64 {
        self.friction
    }

    /// `SetFriction`. False, with the old value kept, for a negative or non-finite one.
    pub fn set_friction(&mut self, friction: f64) -> bool {
        let valid = friction.is_finite() && friction >= 0.;
        if valid {
            self.friction = friction;
        }
        valid
    }

    /// `GetRollingFriction`: the rolling friction length in m.
    pub fn rolling_friction(&self) -> f32 {
        self.rolling_friction
    }

    /// `SetRollingFriction`. False, with the old value kept, for a contact without rolling rows and for a negative or
    /// non-finite value.
    pub fn set_rolling_friction(&mut self, friction: f32) -> bool {
        let valid = self.is_rolling() && friction.is_finite() && friction >= 0.;
        if valid {
            self.rolling_friction = friction;
        }
        valid
    }

    /// `GetSpinningFriction`: the spinning friction length in m.
    pub fn spinning_friction(&self) -> f32 {
        self.spinning_friction
    }

    /// `SetSpinningFriction`, with the conditions of [Self::set_rolling_friction].
    pub fn set_spinning_friction(&mut self, friction: f32) -> bool {
        let valid = self.is_rolling() && friction.is_finite() && friction >= 0.;
        if valid {
            self.spinning_friction = friction;
        }
        valid
    }

    /// The rows in solver order: N, U, V and, for a rolling contact, Rx, Ru, Rv.
    pub fn rows(&self) -> &[DescriptorRow] {
        &self.rows
    }

    /// `GetConstraintNx`: the normal row, whose friction cone is [Self::friction] and the cohesion of the composite.
    pub fn constraint_nx(&self) -> &DescriptorRow {
        &self.rows[0]
    }

    /// `GetConstraintTu`: the first sliding row.
    pub fn constraint_tu(&self) -> &DescriptorRow {
        &self.rows[1]
    }

    /// `GetConstraintTv`: the second sliding row.
    pub fn constraint_tv(&self) -> &DescriptorRow {
        &self.rows[2]
    }

    /// `GetConstraintRx`: the spinning row; None for a contact without rolling rows.
    pub fn constraint_rx(&self) -> Option<&DescriptorRow> {
        self.rows.get(3)
    }

    /// `GetConstraintRu`: the first rolling row; None for a contact without rolling rows.
    pub fn constraint_ru(&self) -> Option<&DescriptorRow> {
        self.rows.get(4)
    }

    /// `GetConstraintRv`: the second rolling row; None for a contact without rolling rows.
    pub fn constraint_rv(&self) -> Option<&DescriptorRow> {
        self.rows.get(5)
    }

    /// The reaction cache of the contact manifold (`reactions_cache`), after [Self::scatter_reactions]; None without
    /// one.
    pub fn reaction_cache(&self) -> Option<[f32; 3]> {
        self.cache
    }

    fn reactions(&self) -> [f64; 6] {
        let (f, t) = (self.force, self.torque);
        [f.x, f.y, f.z, t.x, t.y, t.z]
    }

    fn write(&self, values: &[f64], l: &mut [f64], offset: usize) -> Result<(), ContactError> {
        let n = self.rows.len();
        offset
            .checked_add(n)
            .and_then(|end| l.get_mut(offset..end))
            .ok_or(ContactError::Index)?
            .copy_from_slice(&values[..n]);
        Ok(())
    }

    fn set_reactions(&mut self, l: &[f64]) {
        self.force = Vec3::new(l[0], l[1], l[2]);
        if let [_, _, _, x, y, z] = *l {
            self.torque = Vec3::new(x, y, z);
        }
    }

    /// `ContIntStateGatherReactions`: write the reactions into `l` from `offset`.
    pub fn gather_reactions(&self, offset: usize, l: &mut [f64]) -> Result<(), ContactError> {
        self.write(&self.reactions(), l, offset)
    }

    /// `ContIntStateScatterReactions`: read the reactions from `l` at `offset`, and store N, U and V in the reaction
    /// cache if the contact has one.
    pub fn scatter_reactions(&mut self, offset: usize, l: &[f64]) -> Result<(), ContactError> {
        let l = slice(l, offset, self.rows.len())?;
        finite(l)?;
        let cache = [l[0] as f32, l[1] as f32, l[2] as f32];
        if self.cache.is_some() {
            if cache.iter().any(|v| !v.is_finite()) {
                return Err(ContactError::NonFinite);
            }
            self.cache = Some(cache);
        }
        self.set_reactions(l);
        Ok(())
    }

    /// `ContIntLoadResidual_CqL`: add `c Cqᵀ L` to the system residual `r` at the speed offsets of the active bodies.
    pub fn load_residual_cql(
        &self,
        offset: usize,
        r: &mut [f64],
        l: &[f64],
        c: f64,
    ) -> Result<(), ContactError> {
        let l = slice(l, offset, self.rows.len())?;
        if self.offsets.iter().flatten().any(|&o| o + 6 > r.len()) {
            return Err(ContactError::Index);
        }
        let mut sums: [[f64; 6]; 2] = Default::default();
        for (sum, &at) in sums.iter_mut().zip(&self.offsets) {
            if let Some(at) = at {
                sum.copy_from_slice(&r[at..at + 6]);
            }
        }
        for (row, &l) in self.rows.iter().zip(l) {
            let l = l * c;
            for (sum, jacobian) in sums.iter_mut().zip(&row.jacobian) {
                for (s, j) in sum.iter_mut().zip(jacobian) {
                    *s += j * l;
                }
            }
        }
        finite(sums.as_flattened())?;
        for (sum, &at) in sums.iter().zip(&self.offsets) {
            if let Some(at) = at {
                r[at..at + 6].copy_from_slice(sum);
            }
        }
        Ok(())
    }

    /// The known term of the normal row and, for a compliant contact that settles, the compliances of N and of U and V.
    /// `h` is the step of the bounce test and `factor` the one of the gap, 1/h.
    fn normal_term(
        &self,
        system: &System,
        (h, factor): (f64, f64),
        clamp: Option<f64>,
    ) -> Result<(f64, Option<[f64; 2]>), ContactError> {
        let Hit { contact, .. } = self.hit;
        let [a, b] = self.hit.contactables(system)?;
        let gap = contact.depth;
        let speed = b.contact_point_speed_abs(contact.point_b)?
            - a.contact_point_speed_abs(contact.point_a)?;
        let m = &self.composite;
        let restitution = f64::from(m.restitution);
        let normal = contact_axes(contact.normal)[0].dot(speed);
        if let Some(v) = rebound(normal, restitution, self.min_rebound_speed, gap, h) {
            return Ok((-v, None));
        }
        let clamped = |v: f64| clamp.map_or(v, |limit| v.max(-limit));
        if m.compliance > 0. {
            let h = factor.recip();
            let damping = f64::from(m.dampingf);
            let scale = compliance_scale(h, damping).ok_or(ContactError::NonFinite)?;
            let terms = [m.compliance, m.compliance_t].map(|c| scale * f64::from(c));
            return Ok((clamped((h + damping).recip() * gap), Some(terms)));
        }
        let qc = clamped(factor * gap);
        let cohesive = clamp.is_some() && m.cohesion > 0.;
        Ok((if cohesive { qc.min(0.) } else { qc }, None))
    }

    /// Check the arguments of the constraint terms and give the clamp and the compliances of Rx and of Ru and Rv.
    fn angular_terms(&self, step: f64) -> Result<Option<[f64; 2]>, ContactError> {
        if !self.is_rolling() {
            return Ok(None);
        }
        let m = &self.composite;
        let scale = compliance_scale(step, f64::from(m.dampingf)).ok_or(ContactError::NonFinite)?;
        Ok(Some(
            [m.compliance_spinning, m.compliance_rolling].map(|c| scale * f64::from(c)),
        ))
    }

    fn set_compliances(&mut self, sliding: Option<[f64; 2]>, angular: Option<[f64; 2]>) {
        for (terms, first) in [(sliding, 0), (angular, 3)] {
            if let Some([first_term, others]) = terms {
                for (i, term) in [first_term, others, others].into_iter().enumerate() {
                    self.rows[first + i].flags.set_compliance(term);
                }
            }
        }
    }

    fn clamp(on: bool, limit: f64) -> Result<Option<f64>, ContactError> {
        if limit.is_finite() && limit >= 0. {
            Ok(on.then_some(limit))
        } else {
            Err(ContactError::NonFinite)
        }
    }

    /// `ContIntLoadConstraint_C`: add the known term of the normal row to `qc` at `offset`, for the factor `c` (1/h) and
    /// the step `step` of the system in s, and set the compliances of the rows. The speeds of the two bodies are those
    /// of `system`. A contact that closes its gap faster than the minimum rebound speed bounces; else it settles, and
    /// `do_clamp` limits its speed to `recovery_clamp` in m/s.
    #[allow(clippy::too_many_arguments)]
    pub fn load_constraint_c(
        &mut self,
        system: &System,
        step: f64,
        offset: usize,
        qc: &mut [f64],
        c: f64,
        do_clamp: bool,
        recovery_clamp: f64,
    ) -> Result<(), ContactError> {
        let clamp = Self::clamp(do_clamp, recovery_clamp)?;
        finite(&[step, c])?;
        slice(qc, offset, self.rows.len())?;
        let (term, sliding) = self.normal_term(system, (step, c), clamp)?;
        let angular = self.angular_terms(step)?;
        let sum = qc[offset] + term;
        finite(&[sum])?;
        finite(sliding.as_slice().as_flattened())?;
        finite(angular.as_slice().as_flattened())?;
        qc[offset] = sum;
        self.set_compliances(sliding, angular);
        Ok(())
    }

    /// `ConstraintsBiLoad_C`: as [Self::load_constraint_c], added to the known term of the normal row itself, with the
    /// step of the bounce test 1/`factor`.
    pub fn bi_load_c(
        &mut self,
        system: &System,
        step: f64,
        factor: f64,
        recovery_clamp: f64,
        do_clamp: bool,
    ) -> Result<(), ContactError> {
        let clamp = Self::clamp(do_clamp, recovery_clamp)?;
        finite(&[step, factor, factor.recip()])?;
        let (term, sliding) = self.normal_term(system, (factor.recip(), factor), clamp)?;
        let angular = self.angular_terms(step)?;
        let sum = self.rows[0].bias + term;
        finite(&[sum])?;
        finite(sliding.as_slice().as_flattened())?;
        finite(angular.as_slice().as_flattened())?;
        self.rows[0].bias = sum;
        self.set_compliances(sliding, angular);
        Ok(())
    }

    /// `ConstraintsBiReset`: zero the known terms of the rows.
    pub fn bi_reset(&mut self) {
        for row in &mut self.rows {
            row.bias = 0.;
        }
    }

    /// `ContIntToDescriptor`: give the rows their multipliers from `l` and their known terms from `qc`, at `offset`.
    pub fn to_descriptor(
        &mut self,
        offset: usize,
        l: &[f64],
        qc: &[f64],
    ) -> Result<(), ContactError> {
        let n = self.rows.len();
        let (l, qc) = (slice(l, offset, n)?, slice(qc, offset, n)?);
        finite(l)?;
        finite(qc)?;
        for ((row, &l), &qc) in self.rows.iter_mut().zip(l).zip(qc) {
            (row.lambda, row.bias) = (l, qc);
        }
        Ok(())
    }

    /// `ContIntFromDescriptor`: write the multipliers of the rows into `l` from `offset`.
    pub fn from_descriptor(&self, offset: usize, l: &mut [f64]) -> Result<(), ContactError> {
        let values: Vec<f64> = self.rows.iter().map(|r| r.lambda).collect();
        self.write(&values, l, offset)
    }

    /// `InjectConstraints`: append the rows to `descriptor`, whose variables are the bodies of the system in their
    /// order. Returns the index of the first row.
    pub fn inject_constraints(&self, descriptor: &mut DescriptorInsertion<'_>) -> usize {
        let first = descriptor.constraints_mut().len();
        for row in &self.rows {
            descriptor.insert_constraint(row.clone());
        }
        first
    }

    /// Take the multipliers of a solve, in row order.
    pub fn set_multipliers(&mut self, lambda: &[f64]) -> Result<(), ContactError> {
        if lambda.len() != self.rows.len() {
            return Err(ContactError::Length);
        }
        finite(lambda)?;
        for (row, &l) in self.rows.iter_mut().zip(lambda) {
            row.lambda = l;
        }
        Ok(())
    }

    /// `ConstraintsFetch_react`: the reactions are the multipliers of the rows times `factor`, 1/h for multipliers that
    /// are impulses.
    pub fn fetch_react(&mut self, factor: f64) -> Result<(), ContactError> {
        let l: Vec<f64> = self.rows.iter().map(|r| r.lambda * factor).collect();
        finite(&l)?;
        self.set_reactions(&l);
        Ok(())
    }
}

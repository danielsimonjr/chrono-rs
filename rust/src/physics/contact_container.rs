//! [ContactContainer]: `ChContactContainerNSC` and `ChContactContainerSMC` (src/chrono/physics/ChContactContainer.h) as a
//! list of [NscContact] or [SmcContact] that a caller fills, reports, sums and gives to a descriptor. The steps of a
//! [System] keep their contacts as reports ([System::contact_reports]) and need no container; [System::report_all_contacts]
//! visits those.
//!
//! Documented behaviour is the default. `ReportContactCallback::OnReportContact` "returns false to stop contact
//! scanning", but the compiled NSC container stops the list of the sliding contacts alone and then scans the rolling
//! contacts (ChContactContainerNSC.cpp:200-233). [ContactContainer::set_compiled_quirks] gives that result, and passes
//! the setting on to its contacts.
use std::collections::BTreeMap;

use super::{
    contact_hooks::Composite,
    contact_material::{ContactMaterial, ContactMethod},
    contact_nsc::{from_plane, to_plane},
    ContactLoad, Hit, NscContact, SmcContact, System,
};
use crate::{descriptor::DescriptorInsertion, fea::contact::ContactError, math::Vec3};

/// Largest number of contacts of a container.
pub const MAX_CONTAINER_CONTACTS: usize = 4096;

/// The arguments of `ReportContactCallback::OnReportContact`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReportedContact {
    /// `contactobjA`, `contactobjB`, `pA`, `pB`, `distance` and `eff_radius`.
    pub hit: Hit,
    /// `plane_coord`: the normal, U and V in world axes.
    pub plane: [Vec3; 3],
    /// `react_forces`: the force on body B in N, in the axes `plane`.
    pub force: Vec3,
    /// `react_torques` is the direct couple on B in N m in the axes of `plane`.
    /// It excludes the moment of the force about the body center.
    pub torque: Vec3,
    /// `constraint_offset`: the index of the normal row among the constraints of the solve; -1 for a penalty contact.
    pub constraint_offset: i32,
}

/// `ChContactContainerNSC` or `ChContactContainerSMC`, by the contact method of the system it was made for.
#[derive(Clone, Debug)]
pub struct ContactContainer {
    method: ContactMethod,
    sliding: Vec<NscContact>,
    rolling: Vec<NscContact>,
    smooth: Vec<SmcContact>,
    /// Contacts added since [Self::begin_add_contact]: sliding or smooth, and rolling.
    added: [usize; 2],
    /// First rows of the contacts in the descriptor, after [Self::inject_constraints].
    first_row: usize,
    forces: BTreeMap<usize, ContactLoad>,
    compiled_quirks: bool,
}

impl ContactContainer {
    /// An empty container for the contact method of `system`; None for a system with the linear penalty law, which has
    /// no container class.
    pub fn new(system: &System) -> Option<Self> {
        Some(Self {
            method: system.contact_method()?,
            sliding: Vec::new(),
            rolling: Vec::new(),
            smooth: Vec::new(),
            added: [0; 2],
            first_row: 0,
            forces: BTreeMap::new(),
            compiled_quirks: false,
        })
    }

    /// NSC or SMC.
    pub fn method(&self) -> ContactMethod {
        self.method
    }

    /// Select the results of the compiled containers and contacts, see the module documentation.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
        for contact in self.sliding.iter_mut().chain(&mut self.rolling) {
            contact.set_compiled_quirks(on);
        }
        for contact in &mut self.smooth {
            contact.set_compiled_quirks(on);
        }
    }

    /// `GetNumContacts`: the contacts added since [Self::begin_add_contact].
    pub fn num_contacts(&self) -> usize {
        self.added[0] + self.added[1]
    }

    /// `ChContactContainerNSC::GetNumConstraints`: 3 rows for each sliding contact and 6 for each rolling one; 0 for
    /// penalty contacts.
    pub fn num_constraints(&self) -> usize {
        if self.method == ContactMethod::Nsc {
            3 * self.added[0] + 6 * self.added[1]
        } else {
            0
        }
    }

    /// The rows of the contact objects, which differ from [Self::num_constraints] before [Self::end_add_contact].
    fn num_rows(&self) -> usize {
        3 * self.sliding.len() + 6 * self.rolling.len()
    }

    /// `ChContactContainerNSC::GetNumConstraintsUnilateral`: all of them.
    pub fn num_constraints_unilateral(&self) -> usize {
        self.num_constraints()
    }

    /// `RemoveAllContacts`. The sums of the last [Self::compute_contact_forces] stay, as in C++.
    pub fn remove_all_contacts(&mut self) {
        self.sliding.clear();
        self.rolling.clear();
        self.smooth.clear();
        self.added = [0; 2];
    }

    /// `BeginAddContact`: the next contacts reuse the objects of the present ones.
    pub fn begin_add_contact(&mut self) {
        self.added = [0; 2];
    }

    /// `EndAddContact`: drop the objects that [Self::add_contact] did not reuse.
    pub fn end_add_contact(&mut self) {
        self.sliding.truncate(self.added[0]);
        self.smooth.truncate(self.added[0]);
        self.rolling.truncate(self.added[1]);
    }

    /// `AddContact`: add the contact `hit` between two bodies of `system`, for the step `step` in s. With `materials`,
    /// these two surfaces give the composite material; without them the materials of the two bodies do, and the
    /// callback of [System::register_add_contact_callback] may then change it. Ok(false), with nothing added, for two
    /// inactive bodies, a material of the other contact method, and a penalty contact without overlap.
    pub fn add_contact(
        &mut self,
        system: &System,
        step: f64,
        hit: Hit,
        materials: Option<[ContactMaterial; 2]>,
    ) -> Result<bool, ContactError> {
        let [a, b] = hit.contactables(system)?;
        if system.contact_method() != Some(self.method) {
            return Err(ContactError::Index);
        }
        if !hit.valid_geometry() || !step.is_finite() || step <= 0. {
            return Err(ContactError::NonFinite);
        }
        if self.method == ContactMethod::Smc && hit.contact.depth >= 0. {
            return Ok(false);
        }
        if !a.is_contact_active() && !b.is_contact_active() {
            return Ok(false);
        }
        if materials.is_some_and(|m| m.iter().any(|m| m.method() != self.method)) {
            return Ok(false);
        }
        let composite = system
            .composite(&hit, materials)
            .ok_or(ContactError::NonFinite)?;
        if self.num_contacts() >= MAX_CONTAINER_CONTACTS {
            return Err(ContactError::Length);
        }
        let quirks = self.compiled_quirks;
        match composite {
            Composite::Nsc(m) => {
                let list = usize::from(m.rolling_friction > 0. || m.spinning_friction > 0.);
                let contacts = [&mut self.sliding, &mut self.rolling]
                    .into_iter()
                    .nth(list)
                    .ok_or(ContactError::Index)?;
                match contacts.get_mut(self.added[list]) {
                    Some(old) => old.reset(system, hit, &m, None)?,
                    None => {
                        let mut contact = NscContact::new(system, hit, &m, None)?;
                        contact.set_compiled_quirks(quirks);
                        contacts.push(contact);
                    }
                }
                self.added[list] += 1;
            }
            Composite::Smc(m) => {
                match self.smooth.get_mut(self.added[0]) {
                    Some(old) => old.reset(system, step, hit, &m)?,
                    None => {
                        let mut contact = SmcContact::new(system, step, hit, &m)?;
                        if quirks {
                            contact.set_compiled_quirks(true);
                            contact.reset(system, step, hit, &m)?;
                        }
                        self.smooth.push(contact);
                    }
                }
                self.added[0] += 1;
            }
        }
        Ok(true)
    }

    /// The NSC contacts in the order of their rows: sliding, then rolling.
    pub fn nsc_contacts(&self) -> impl Iterator<Item = &NscContact> {
        self.sliding.iter().chain(&self.rolling)
    }

    /// The NSC contact `index` of [Self::nsc_contacts].
    pub fn nsc_contact_mut(&mut self, index: usize) -> Option<&mut NscContact> {
        let n = self.sliding.len();
        if index < n {
            self.sliding.get_mut(index)
        } else {
            self.rolling.get_mut(index - n)
        }
    }

    /// The SMC contacts.
    pub fn smc_contacts(&self) -> &[SmcContact] {
        &self.smooth
    }

    /// The SMC contact `index`.
    pub fn smc_contact_mut(&mut self, index: usize) -> Option<&mut SmcContact> {
        self.smooth.get_mut(index)
    }

    /// Supply one evaluation of an external SMC law on a manually added contact.
    /// Both vectors act on B in world axes. Supply the force in N and the direct couple
    /// in N m without the moment of the force about the body center. Reports and
    /// [Self::load_residual_f] read this sample until the contact is reset.
    /// This does not register a law for subsequent system steps.
    ///
    /// Returns false without changing anything for an invalid index, non-finite input
    /// or a contact with stiffness blocks computed from the built-in law.
    pub fn set_smc_wrench(&mut self, index: usize, force: Vec3, torque: Vec3) -> bool {
        self.smooth
            .get_mut(index)
            .is_some_and(|c| c.set_wrench(force, torque))
    }

    /// Visit each NSC contact with the offset of its first row.
    fn each(
        &mut self,
        mut f: impl FnMut(&mut NscContact, usize) -> Result<(), ContactError>,
    ) -> Result<(), ContactError> {
        let mut offset = 0;
        for contact in self.sliding.iter_mut().chain(&mut self.rolling) {
            f(contact, offset)?;
            offset += contact.rows().len();
        }
        Ok(())
    }

    /// `ReportAllContacts`: call `callback` with every contact, sliding before rolling, until it returns false.
    pub fn report_all_contacts(&self, mut callback: impl FnMut(&ReportedContact) -> bool) {
        for contact in &self.smooth {
            let report = ReportedContact {
                hit: *contact.hit(),
                plane: contact.hit().contact_plane(),
                force: contact.contact_force(),
                // Historical ChContactContainerSMC passed VNULL even when
                // the residual contained a direct contact torque (#906).
                torque: if self.compiled_quirks {
                    Vec3::ZERO
                } else {
                    contact.contact_torque()
                },
                constraint_offset: -1,
            };
            if !callback(&report) {
                return;
            }
        }
        let mut offset = self.first_row;
        for list in [&self.sliding, &self.rolling] {
            for contact in list {
                let report = ReportedContact {
                    hit: *contact.hit(),
                    plane: contact.hit().contact_plane(),
                    force: contact.contact_force(),
                    torque: contact.contact_torque(),
                    constraint_offset: offset as i32,
                };
                offset += contact.rows().len();
                if !callback(&report) {
                    if !self.compiled_quirks {
                        return;
                    }
                    break;
                }
            }
            offset = self.first_row + 3 * self.sliding.len();
        }
    }

    /// `ComputeContactForces`: sum the contact forces on each body and their moments about its center of mass
    /// (`SumAllContactForces`). As in C++, the rolling and spinning couples are not in the sum.
    pub fn compute_contact_forces(&mut self, system: &System) -> Result<(), ContactError> {
        let mut forces: BTreeMap<usize, ContactLoad> = BTreeMap::new();
        let nsc = self.nsc_contacts().map(|c| {
            (
                *c.hit(),
                from_plane(c.hit().contact_plane(), c.contact_force()),
            )
        });
        let smc = self
            .smooth
            .iter()
            .map(|c| (*c.hit(), c.contact_force_abs()));
        for (hit, force) in nsc.chain(smc) {
            let [a, b] = hit.contactables(system)?;
            let center = |body: super::BodyContactable<'_>| body.center_of_mass_frame().position;
            let arm = hit.contact.point_a - center(a);
            forces.entry(hit.a).or_default().add(-force, arm);
            let arm = hit.contact.point_b - center(b);
            forces.entry(hit.b).or_default().add(force, arm);
        }
        if forces
            .values()
            .any(|l| !l.force.is_finite() || !l.torque.is_finite())
        {
            return Err(ContactError::NonFinite);
        }
        self.forces = forces;
        Ok(())
    }

    /// `GetContactableForce`: the contact force on `body` of the last [Self::compute_contact_forces], zero without one.
    pub fn contactable_force(&self, body: usize) -> Vec3 {
        self.forces.get(&body).copied().unwrap_or_default().force
    }

    /// `GetContactableTorque`: the moment of that force about the center of mass.
    pub fn contactable_torque(&self, body: usize) -> Vec3 {
        self.forces.get(&body).copied().unwrap_or_default().torque
    }

    /// `IntStateGatherReactions`: write the reactions of all rows into `l` from `offset`.
    pub fn gather_reactions(&self, offset: usize, l: &mut [f64]) -> Result<(), ContactError> {
        self.check(offset, l)?;
        let mut at = offset;
        for contact in self.nsc_contacts() {
            contact.gather_reactions(at, l)?;
            at += contact.rows().len();
        }
        Ok(())
    }

    fn check(&self, offset: usize, l: &[f64]) -> Result<(), ContactError> {
        let end = offset.checked_add(self.num_rows());
        if end.is_none_or(|end| end > l.len()) {
            return Err(ContactError::Index);
        }
        Ok(())
    }

    /// `IntStateScatterReactions`: read the reactions of all rows from `l` at `offset`.
    pub fn scatter_reactions(&mut self, offset: usize, l: &[f64]) -> Result<(), ContactError> {
        self.transaction(offset, l, |c, at| c.scatter_reactions(at, l))
    }

    /// Run `f` on a copy of the contacts, and keep it when every call succeeds.
    fn transaction(
        &mut self,
        offset: usize,
        l: &[f64],
        mut f: impl FnMut(&mut NscContact, usize) -> Result<(), ContactError>,
    ) -> Result<(), ContactError> {
        self.check(offset, l)?;
        let before = (self.sliding.clone(), self.rolling.clone());
        let result = self.each(|c, at| f(c, offset + at));
        if result.is_err() {
            (self.sliding, self.rolling) = before;
        }
        result
    }

    /// `IntLoadResidual_CqL`: add `c Cqᵀ L` of all rows to the system residual `r`.
    pub fn load_residual_cql(
        &self,
        offset: usize,
        r: &mut [f64],
        l: &[f64],
        c: f64,
    ) -> Result<(), ContactError> {
        self.check(offset, l)?;
        let mut sum = r.to_vec();
        let mut at = offset;
        for contact in self.nsc_contacts() {
            contact.load_residual_cql(at, &mut sum, l, c)?;
            at += contact.rows().len();
        }
        r.copy_from_slice(&sum);
        Ok(())
    }

    /// `IntLoadConstraint_C`: add the known terms of all contacts to `qc` from `offset`, with the arguments of
    /// [NscContact::load_constraint_c].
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
        let mut sum = qc.to_vec();
        self.transaction(offset, qc, |contact, at| {
            contact.load_constraint_c(system, step, at, &mut sum, c, do_clamp, recovery_clamp)
        })?;
        qc.copy_from_slice(&sum);
        Ok(())
    }

    /// `IntToDescriptor`: the multipliers and the known terms of all rows, from `l` and `qc` at `offset`.
    pub fn to_descriptor(
        &mut self,
        offset: usize,
        l: &[f64],
        qc: &[f64],
    ) -> Result<(), ContactError> {
        self.transaction(offset, l, |c, at| c.to_descriptor(at, l, qc))
    }

    /// `IntFromDescriptor`: write the multipliers of all rows into `l` from `offset`.
    pub fn from_descriptor(&self, offset: usize, l: &mut [f64]) -> Result<(), ContactError> {
        self.check(offset, l)?;
        let mut at = offset;
        for contact in self.nsc_contacts() {
            contact.from_descriptor(at, l)?;
            at += contact.rows().len();
        }
        Ok(())
    }

    /// `InjectConstraints`: append the rows of all contacts to `descriptor`, sliding contacts first. The offsets of
    /// [Self::report_all_contacts] then start at the first of them.
    pub fn inject_constraints(&mut self, descriptor: &mut DescriptorInsertion<'_>) {
        self.first_row = descriptor
            .constraints_mut()
            .iter()
            .filter(|row| row.flags.is_active())
            .count();
        for contact in self.nsc_contacts() {
            contact.inject_constraints(descriptor);
        }
    }

    /// `ConstraintsBiReset`.
    pub fn bi_reset(&mut self) {
        for contact in self.sliding.iter_mut().chain(&mut self.rolling) {
            contact.bi_reset();
        }
    }

    /// `ConstraintsBiLoad_C`, with the arguments of [NscContact::bi_load_c].
    pub fn bi_load_c(
        &mut self,
        system: &System,
        step: f64,
        factor: f64,
        recovery_clamp: f64,
        do_clamp: bool,
    ) -> Result<(), ContactError> {
        self.transaction(0, &vec![0.; self.num_rows()], |c, _| {
            c.bi_load_c(system, step, factor, recovery_clamp, do_clamp)
        })
    }

    /// `ConstraintsFetch_react`, with the argument of [NscContact::fetch_react].
    pub fn fetch_react(&mut self, factor: f64) -> Result<(), ContactError> {
        self.transaction(0, &vec![0.; self.num_rows()], |c, _| c.fetch_react(factor))
    }

    /// `ChContactContainerSMC::IntLoadResidual_F`: add `c` times the forces of the penalty contacts to the system
    /// residual `r`. The compiled `ConstraintsFbLoadForces` does nothing but print that it is obsolete
    /// (ChContactContainerSMC.cpp:209-211); this call is its replacement.
    pub fn load_residual_f(
        &self,
        system: &System,
        r: &mut [f64],
        c: f64,
    ) -> Result<(), ContactError> {
        let mut sum = r.to_vec();
        for contact in &self.smooth {
            contact.load_residual_f(system, &mut sum, c)?;
        }
        r.copy_from_slice(&sum);
        Ok(())
    }

    /// `ChContactContainerSMC::LoadKRMMatrices`: the blocks of the stiff contacts. A contact has no mass block, so C++
    /// ignores its third factor.
    pub fn load_krm(&mut self, k_factor: f64, r_factor: f64) -> Result<(), ContactError> {
        let mut next = self.smooth.clone();
        for contact in &mut next {
            contact.load_krm(k_factor, r_factor)?;
        }
        self.smooth = next;
        Ok(())
    }

    /// `ChContactContainerSMC::InjectKRMMatrices`: append the blocks of the stiff contacts to `descriptor`. Returns
    /// their number.
    pub fn inject_krm(&self, descriptor: &mut DescriptorInsertion<'_>) -> usize {
        self.smooth
            .iter()
            .filter_map(|c| c.inject_krm(descriptor))
            .count()
    }
}

impl System {
    /// `ChContactContainer::ReportAllContacts`: call `callback` with every contact of the last accepted step, in solver
    /// order, until it returns false. `first_row` is the number of constraint rows of the links, which precede those of
    /// the contacts in the descriptor of C++: 0 for a system without links.
    pub fn report_all_contacts(
        &self,
        first_row: usize,
        mut callback: impl FnMut(&ReportedContact) -> bool,
    ) {
        let mut offset = first_row;
        for (index, report) in self.contact_reports().iter().enumerate() {
            let plane = report.hit.contact_plane();
            let rows = self.contact_rows(index);
            let reported = ReportedContact {
                hit: report.hit,
                plane,
                force: to_plane(plane, report.force),
                torque: to_plane(plane, report.torque),
                constraint_offset: if rows == 0 { -1 } else { offset as i32 },
            };
            offset += rows;
            if !callback(&reported) {
                return;
            }
        }
    }
}

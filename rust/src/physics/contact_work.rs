//! Contact power evaluated at the accepted velocity and the stored world
//! witnesses. These signed right-endpoint work sums are not a discrete
//! kinetic energy balance, particularly for impulsive NSC steps.

use super::{Body, ContactLoad, Error, Hit, System};
use crate::archive::{Reader, Writer};

/// Signed contact power in W and accumulated work in J for one rigid body.
/// The force acts at the physical witness. Couple terms include only direct
/// rolling and spinning torques, not the moment of the force.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContactWork {
    pub power: f64,
    pub force_power: f64,
    pub couple_power: f64,
    pub work: f64,
    pub force_work: f64,
    pub couple_work: f64,
}

impl ContactWork {
    fn integrate(&mut self, dt: f64) -> Result<(), Error> {
        self.power = self.force_power + self.couple_power;
        self.force_work += dt * self.force_power;
        self.couple_work += dt * self.couple_power;
        self.work = self.force_work + self.couple_work;
        if self.power.is_finite() && self.work.is_finite() {
            Ok(())
        } else {
            Err(Error::InvalidBody)
        }
    }
}

/// Power in W at one contact. The two side powers are positive into each
/// body. Their sum is the net power, also split by physical mechanism.
/// Normal and sliding include force contributions, rolling and spinning
/// include the direct couple. A positive normal term can accompany recovery.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContactPower {
    pub power_a: f64,
    pub power_b: f64,
    pub normal: f64,
    pub sliding: f64,
    pub rolling: f64,
    pub spinning: f64,
}

#[derive(Clone, Debug, Default)]
pub(super) struct Meter {
    totals: Vec<ContactWork>,
    samples: Vec<ContactPower>,
}

impl Meter {
    fn add(&mut self, bodies: &[Body], hit: Hit, load: ContactLoad) -> Result<(), Error> {
        let c = hit.contact;
        let (a, b) = (&bodies[hit.a], &bodies[hit.b]);
        let va = a.velocity_at(c.point_a);
        let vb = b.velocity_at(c.point_b);
        let wa = a.angular_velocity;
        let wb = b.angular_velocity;
        let mut side = |id: usize, force: f64, couple: f64| {
            self.totals[id].force_power += force;
            self.totals[id].couple_power += couple;
            force + couple
        };
        let power_a = side(hit.a, -load.force.dot(va), -load.torque.dot(wa));
        let power_b = side(hit.b, load.force.dot(vb), load.torque.dot(wb));
        // Scalar Bullet normals can be a few ulps from unit length.
        let n = c.normal.normalized();
        let normal = load.force.dot(n) * (vb - va).dot(n);
        let sliding = load.force.dot(vb - va) - normal;
        let spinning = load.torque.dot(n) * (wb - wa).dot(n);
        let rolling = load.torque.dot(wb - wa) - spinning;
        if ![power_a, power_b, normal, sliding, rolling, spinning]
            .into_iter()
            .all(f64::is_finite)
        {
            return Err(Error::InvalidBody);
        }
        self.samples.push(ContactPower {
            power_a,
            power_b,
            normal,
            sliding,
            rolling,
            spinning,
        });
        Ok(())
    }
}

impl System {
    /// Enable signed rigid contact work without clearing an active meter.
    /// Disabling discards the accumulated sums.
    pub fn set_contact_work_enabled(&mut self, enabled: bool) {
        if enabled {
            self.contact_meter.get_or_insert_with(Meter::default);
        } else {
            self.contact_meter = None;
        }
    }

    pub fn contact_work_enabled(&self) -> bool {
        self.contact_meter.is_some()
    }

    /// Last successful step's power and integrated work since enabling the
    /// meter. Unknown IDs and a disabled meter return None. Restoring a
    /// checkpoint retains the sums but clears transient power readings.
    pub fn contact_work(&self, id: usize) -> Option<ContactWork> {
        self.bodies.get(id)?;
        Some(
            self.contact_meter
                .as_ref()?
                .totals
                .get(id)
                .copied()
                .unwrap_or_default(),
        )
    }

    /// Powers in [contact report](Self::contact_reports) order. Empty until
    /// an enabled meter accepts a step with contacts, and after restore.
    pub fn contact_powers(&self) -> &[ContactPower] {
        self.contact_meter.as_ref().map_or(&[], |m| &m.samples)
    }

    pub(super) fn trial_contact_work(&self, dt: f64) -> Result<Option<Meter>, Error> {
        let Some(prior) = &self.contact_meter else {
            return Ok(None);
        };
        let mut next = Meter::default();
        next.totals
            .try_reserve(self.next.len())
            .map_err(|_| Error::InvalidBody)?;
        next.samples
            .try_reserve(self.hits.len())
            .map_err(|_| Error::InvalidBody)?;
        for id in 0..self.next.len() {
            let mut body = ContactWork::default();
            if let Some(old) = prior.totals.get(id) {
                body.force_work = old.force_work;
                body.couple_work = old.couple_work;
            }
            next.totals.push(body);
        }
        for (&hit, &reaction) in self.hits.iter().zip(&self.trial_contact_reactions) {
            next.add(&self.next, hit, reaction)?;
        }
        for value in &mut next.totals {
            value.integrate(dt)?;
        }
        Ok(Some(next))
    }
}

pub(super) const CONTACT_WORK_TAG: [u8; 4] = *b"CW01";

pub(super) fn write_contact_work(w: &mut Writer, system: &System) -> Option<()> {
    let Some(meter) = &system.contact_meter else {
        return Some(());
    };
    for byte in CONTACT_WORK_TAG {
        w.u8(byte)?;
    }
    let active = meter
        .totals
        .iter()
        .enumerate()
        .filter(|(_, m)| m.force_work != 0. || m.couple_work != 0.);
    w.usize(active.clone().count())?;
    for (id, m) in active {
        w.usize(id)?;
        w.f64(m.force_work)?;
        w.f64(m.couple_work)?;
    }
    Some(())
}

pub(super) fn read_contact_work(r: &mut Reader<'_>, system: &mut System) -> Option<()> {
    let count = r.count(4 + 8 * 2)?;
    if count > system.bodies.len() {
        return None;
    }
    let mut meter = Meter::default();
    let mut last = None;
    for _ in 0..count {
        let id = r.usize()?;
        if id >= system.bodies.len() || last.is_some_and(|prev| id <= prev) {
            return None;
        }
        let force_work = r.f64()?;
        let couple_work = r.f64()?;
        let work = force_work + couple_work;
        if (force_work == 0. && couple_work == 0.) || !work.is_finite() {
            return None;
        }
        meter.totals.try_reserve(id + 1 - meter.totals.len()).ok()?;
        meter.totals.resize(id, ContactWork::default());
        meter.totals.push(ContactWork {
            force_work,
            couple_work,
            work,
            ..Default::default()
        });
        last = Some(id);
    }
    system.contact_meter = Some(meter);
    Some(())
}

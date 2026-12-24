//! Smooth (penalty) contact forces of Chrono::Multicore: `function_CalcContactForces`,
//! `host_CalcContactForces` and the per-body reduction of `ProcessContacts` in
//! `src/chrono_multicore/solver/ChIterativeSolverMulticoreSMC.cpp`, as used by
//! `ChIterativeSolverMulticoreSMC` and `ChSystemMulticoreSMC`.
//!
//! Units are SI: masses in kg, lengths in m, velocities in m/s, angular velocities in rad/s
//! expressed in the body frame, moduli in Pa, forces in N and torques in N·m. Forces are in the
//! absolute frame and torques in the frame of the body they act on, as in C++.
//!
//! The model coefficients match the single-core `ChContactSMC` laws; the multicore kernel also
//! applies rolling and spinning resistance and the three adhesion models.

use crate::math::{Quat, Vec3};

/// History slots kept per body (`max_shear` in `ChDataManager.h`).
pub const MAX_SHEAR: usize = 20;
/// Most bodies accepted by one call; their history takes 72 bytes per slot, 24 MB in all.
pub const MAX_SMC_BODIES: usize = 1 << 14;
/// Most contacts accepted by one call, so one Wasm call stays under 96 MiB of memory.
pub const MAX_SMC_CONTACTS: usize = 1 << 16;

/// `ChSystemSMC::ContactForceModel`, numbered as in C++.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ForceModel {
    Hooke = 0,
    Hertz = 1,
    PlainCoulomb = 2,
    Flores = 3,
}

/// `ChSystemSMC::AdhesionForceModel`, numbered as in C++.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AdhesionModel {
    Constant = 0,
    Dmt = 1,
    Perko = 2,
}

/// `ChSystemSMC::TangentialDisplacementModel`, numbered as in C++.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Displacement {
    None = 0,
    OneStep = 1,
    MultiStep = 2,
}

/// The SMC solver settings (`ChSettings.h`, `solver_settings`), with the C++ defaults.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    pub model: ForceModel,
    pub adhesion: AdhesionModel,
    pub displacement: Displacement,
    /// Derive the coefficients from Young's modulus, Poisson ratio and restitution.
    pub use_material_properties: bool,
    /// Characteristic impact velocity of the Hooke and Flores laws, m/s; must be positive for
    /// Flores, which divides by it.
    pub characteristic_velocity: f64,
    /// Tangential speed below which plain Coulomb friction is off, m/s.
    pub min_slip_velocity: f64,
    /// Rolling speed below which rolling resistance is off, m/s.
    pub min_roll_velocity: f64,
    /// Spinning speed below which spinning resistance is off, rad/s.
    pub min_spin_velocity: f64,
    /// Integration step, s.
    pub step: f64,
    /// The multistep history of a shape pair is one slot that all contact
    /// points of the pair share. The compiled kernel adds a step to its
    /// duration for every point (ChIterativeSolverMulticoreSMC.cpp:207),
    /// so with k points the duration grows k steps per step and rolling
    /// and spinning friction, held back while the duration is below the
    /// collision time (:372-381, :490-498), start k times too early. With
    /// `compiled_quirks` false the duration advances once per pair and
    /// step (the first point of the pair in a call); with true it grows
    /// as compiled. `SystemSmc` sets it from its own `compiled_quirks`.
    pub compiled_quirks: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            model: ForceModel::Hertz,
            adhesion: AdhesionModel::Constant,
            displacement: Displacement::OneStep,
            use_material_properties: true,
            characteristic_velocity: 1.,
            min_slip_velocity: 1e-4,
            min_roll_velocity: 1e-4,
            min_spin_velocity: 1e-4,
            step: 1e-3,
            compiled_quirks: false,
        }
    }
}

/// State of one body as the kernel reads it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Body {
    /// Mass in kg; a fixed body keeps its own mass in the effective mass.
    pub mass: f64,
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    /// Angular velocity in the body frame.
    pub angular_velocity: Vec3,
}

/// Composite material of one contact (`ChContactContainerMulticoreSMC` fills these).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Material {
    /// Sliding, rolling and spinning friction coefficients.
    pub friction: [f64; 3],
    /// Effective Young's modulus, Pa.
    pub young: f64,
    /// Effective shear modulus, Pa.
    pub shear: f64,
    /// Constant adhesion (N), DMT multiplier and Perko multiplier.
    pub adhesion: [f64; 3],
    pub restitution: f64,
    /// User stiffness and damping kn, kt, gn, gt.
    pub user: [f64; 4],
}

/// One rigid contact with the geometry of the narrowphase.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Contact {
    pub bodies: [usize; 2],
    pub shapes: [usize; 2],
    pub point_a: Vec3,
    pub point_b: Vec3,
    /// Unit normal from body A to body B.
    pub normal: Vec3,
    /// Signed separation, negative when the shapes overlap, m.
    pub depth: f64,
    pub effective_radius: f64,
    pub material: Material,
}

/// One contact history slot of a body (`shear_neigh`, `shear_disp`, `shear_touch`, ...).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slot {
    /// Other body, larger shape and smaller shape, or -1 when free.
    pub neighbor: [i64; 3],
    pub displacement: Vec3,
    pub initial_speed: f64,
    pub duration: f64,
    pub touch: bool,
}

impl Default for Slot {
    fn default() -> Self {
        Self {
            neighbor: [-1; 3],
            displacement: Vec3::default(),
            initial_speed: 0.,
            duration: 0.,
            touch: false,
        }
    }
}

/// Force and torques of one contact, duplicated for both bodies.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContactForce {
    /// Force on body A, the negative of the force on body B.
    pub force: Vec3,
    /// Torques on bodies A and B, in their own frames.
    pub torque: [Vec3; 2],
}

/// Total force and torque of each body touched by a contact, in increasing body order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BodyForces {
    pub body: Vec<usize>,
    pub force: Vec<Vec3>,
    pub torque: Vec<Vec3>,
    /// Contacts handled without history because all slots of their body were taken.
    pub overflows: usize,
    /// The force and torques of each contact, in contact order (`ct_force`
    /// and `ct_torque` before the sort).
    pub contacts: Vec<ContactForce>,
}

fn rotate(v: Vec3, q: Quat) -> Vec3 {
    q.rotate(v)
}

fn rotate_t(v: Vec3, q: Quat) -> Vec3 {
    q.conjugate().rotate(v)
}

fn length(v: Vec3) -> f64 {
    v.dot(v).sqrt()
}

fn finite(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

pub(super) fn settings_valid(s: &Settings) -> bool {
    [
        s.characteristic_velocity,
        s.min_slip_velocity,
        s.min_roll_velocity,
        s.min_spin_velocity,
        s.step,
    ]
    .iter()
    .all(|v| v.is_finite() && *v >= 0.)
        && s.step > 0.
        && !(s.model == ForceModel::Flores && s.characteristic_velocity == 0.)
}

fn body_valid(b: &Body) -> bool {
    let q = b.rotation;
    b.mass.is_finite()
        && b.mass > 0.
        && finite(b.position)
        && finite(b.velocity)
        && finite(b.angular_velocity)
        && [q.w, q.x, q.y, q.z].iter().all(|v| v.is_finite())
        && (q.norm() - 1.).abs() < 1e-6
}

/// Inputs for which C++ computes a non-finite force or history are rejected: Hooke from material
/// properties with E = 0 (0 times an infinite power), and user coefficients with kt = 0 and
/// gt > 0 under the multistep model (the Coulomb rescale of the history divides by kt).
fn contact_valid(s: &Settings, c: &Contact, bodies: usize) -> bool {
    let m = &c.material;
    let hooke_limp = s.model == ForceModel::Hooke && s.use_material_properties && m.young == 0.;
    let free_shear = s.displacement == Displacement::MultiStep
        && !s.use_material_properties
        && s.model != ForceModel::PlainCoulomb
        && m.user[1] == 0.
        && m.user[3] > 0.;
    !hooke_limp
        && !free_shear
        && c.bodies[0] < bodies
        && c.bodies[1] < bodies
        && c.bodies[0] != c.bodies[1]
        && c.shapes.iter().all(|s| (*s as u64) < (1 << 40))
        && finite(c.point_a)
        && finite(c.point_b)
        && finite(c.normal)
        && (length(c.normal) - 1.).abs() < 1e-6
        && c.depth.is_finite()
        && c.effective_radius.is_finite()
        && c.effective_radius > 0.
        && m.friction
            .iter()
            .chain(&m.adhesion)
            .chain(&m.user)
            .all(|v| v.is_finite() && *v >= 0.)
        && [m.young, m.shear, m.restitution]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.)
}

/// One contact of `function_CalcContactForces`. `history` holds `MAX_SHEAR` slots per body and
/// is read and written only by the multistep displacement model. Returns the force and whether
/// the contact found no free history slot.
fn contact_force(
    s: &Settings,
    bodies: &[Body],
    c: &Contact,
    history: &mut [Slot],
    advanced: &mut [bool],
) -> (ContactForce, bool) {
    let [b1, b2] = c.bodies;
    if c.depth >= 0. {
        return (ContactForce::default(), false);
    }
    let (p1, p2) = (&bodies[b1], &bodies[b2]);
    let n = c.normal;
    let pt1_loc = rotate_t(c.point_a - p1.position, p1.rotation);
    let pt2_loc = rotate_t(c.point_b - p2.position, p2.rotation);
    let (o1, o2) = (p1.angular_velocity, p2.angular_velocity);
    let vel1 = p1.velocity + rotate(o1.cross(pt1_loc), p1.rotation);
    let vel2 = p2.velocity + rotate(o2.cross(pt2_loc), p2.rotation);
    let relvel = vel2 - vel1;
    let relvel_n_mag = relvel.dot(n);
    let relvel_t = relvel - relvel_n_mag * n;
    let relvel_t_mag = length(relvel_t);

    let m_eff = p1.mass * p2.mass / (p1.mass + p2.mass);
    let m = &c.material;
    let mu_eff = m.friction[0];
    let (mut mu_roll, mut mu_spin) = (m.friction[1], m.friction[2]);
    let (e_eff, g_eff) = (m.young, m.shear);
    let mut cr_eff = m.restitution;
    let [user_kn, user_kt, user_gn, user_gt] = m.user;
    let mut char_vel = s.characteristic_velocity;

    let mut t_contact = 0.;
    let mut relvel_init = relvel_n_mag.abs();
    let delta_n = -c.depth;
    let mut delta_t = Vec3::default();
    let mut slot: Option<usize> = None;
    let mut overflow = false;
    let shear_body1 = b1.max(b2);
    match s.displacement {
        Displacement::None => {}
        Displacement::OneStep => delta_t = relvel_t * s.step,
        Displacement::MultiStep => {
            delta_t = relvel_t * s.step;
            let key = [
                b1.min(b2) as i64,
                c.shapes[0].max(c.shapes[1]) as i64,
                c.shapes[0].min(c.shapes[1]) as i64,
            ];
            let base = MAX_SHEAR * shear_body1;
            let slots = &mut history[base..base + MAX_SHEAR];
            if let Some(i) = slots.iter().position(|h| h.neighbor == key) {
                if s.compiled_quirks || !advanced[base + i] {
                    slots[i].duration += s.step;
                }
                slot = Some(base + i);
            } else if let Some(i) = slots.iter().position(|h| h.neighbor[0] == -1) {
                slots[i] = Slot {
                    neighbor: key,
                    displacement: Vec3::default(),
                    initial_speed: relvel_init,
                    duration: 0.,
                    touch: slots[i].touch,
                };
                slot = Some(base + i);
            }
            match slot {
                None => {
                    overflow = true;
                    relvel_init = char_vel;
                }
                Some(k) => {
                    advanced[k] = true;
                    let h = &mut history[k];
                    h.touch = true;
                    if shear_body1 == b1 {
                        h.displacement += delta_t;
                        h.displacement -= h.displacement.dot(n) * n;
                        delta_t = h.displacement;
                    } else {
                        h.displacement -= delta_t;
                        h.displacement -= h.displacement.dot(n) * n;
                        delta_t = -h.displacement;
                    }
                    relvel_init = if h.initial_speed < char_vel {
                        char_vel
                    } else {
                        h.initial_speed
                    };
                    t_contact = h.duration;
                }
            }
        }
    }

    let eps = f64::EPSILON;
    let pi = std::f64::consts::PI;
    let two_thirds = 2. / 3.;
    let multistep = s.displacement == Displacement::MultiStep;
    let (kn, kt, gn, gt, kn_simple, gn_simple);
    match s.model {
        ForceModel::Hooke => {
            if s.use_material_properties {
                let tmp_k = (16.0 / 15.) * c.effective_radius.sqrt() * e_eff;
                if multistep {
                    char_vel = relvel_init;
                }
                let v2 = char_vel * char_vel;
                let mut loge = if cr_eff < eps { eps.ln() } else { cr_eff.ln() };
                loge = if cr_eff > 1. - eps {
                    (1. - eps).ln()
                } else {
                    loge
                };
                let tmp_g = 1. + (pi / loge).powf(2.);
                kn = tmp_k * (m_eff * v2 / tmp_k).powf(0.2);
                kt = kn;
                gn = (4. * m_eff * kn / tmp_g).sqrt();
                gt = gn;
            } else {
                (kn, kt, gn, gt) = (user_kn, user_kt, m_eff * user_gn, m_eff * user_gt);
            }
            (kn_simple, gn_simple) = (kn, gn);
        }
        ForceModel::Hertz => {
            if s.use_material_properties {
                let sqrt_rd = (c.effective_radius * delta_n).sqrt();
                let sn = 2. * e_eff * sqrt_rd;
                let st = 8. * g_eff * sqrt_rd;
                let loge = if cr_eff < eps { eps.ln() } else { cr_eff.ln() };
                let beta = loge / (loge * loge + pi * pi).sqrt();
                kn = two_thirds * sn;
                kt = st;
                gn = -2. * (5.0f64 / 6.).sqrt() * beta * (sn * m_eff).sqrt();
                gt = -2. * (5.0f64 / 6.).sqrt() * beta * (st * m_eff).sqrt();
            } else {
                let tmp = c.effective_radius * delta_n.sqrt();
                (kn, kt, gn, gt) = (
                    tmp * user_kn,
                    tmp * user_kt,
                    tmp * m_eff * user_gn,
                    tmp * m_eff * user_gt,
                );
            }
            kn_simple = kn / delta_n.sqrt();
            gn_simple = gn / delta_n.powf(0.25);
        }
        ForceModel::Flores => {
            if s.use_material_properties {
                let sqrt_rd = (c.effective_radius * delta_n).sqrt();
                let sn = 2. * e_eff * sqrt_rd;
                let st = 8. * g_eff * sqrt_rd;
                cr_eff = if cr_eff < 0.01 { 0.01 } else { cr_eff };
                cr_eff = if cr_eff > 1.0 - eps {
                    1.0 - eps
                } else {
                    cr_eff
                };
                let loge = cr_eff.ln();
                let beta = loge / (loge * loge + pi * pi).sqrt();
                if multistep {
                    char_vel = relvel_init;
                }
                kn = two_thirds * sn;
                kt = two_thirds * st;
                gn = 8.0 * (1.0 - cr_eff) * kn * delta_n / (5.0 * cr_eff * char_vel);
                gt = -2. * (5.0f64 / 6.).sqrt() * beta * (st * m_eff).sqrt();
            } else {
                let tmp = c.effective_radius * delta_n.sqrt();
                (kn, kt, gn, gt) = (
                    tmp * user_kn,
                    tmp * user_kt,
                    tmp * m_eff * user_gn * delta_n,
                    tmp * m_eff * user_gt,
                );
            }
            kn_simple = kn / delta_n.sqrt();
            gn_simple = gn / delta_n.powf(1.5);
        }
        ForceModel::PlainCoulomb => {
            if s.use_material_properties {
                let sqrt_rd = delta_n.sqrt();
                let sn = 2. * e_eff * sqrt_rd;
                let loge = if cr_eff < eps { eps.ln() } else { cr_eff.ln() };
                let beta = loge / (loge * loge + pi * pi).sqrt();
                kn = two_thirds * sn;
                gn = -2. * (5.0f64 / 6.).sqrt() * beta * (sn * m_eff).sqrt();
            } else {
                let tmp = delta_n.sqrt();
                (kn, gn) = (tmp * user_kn, tmp * user_gn);
            }
            kn_simple = kn / delta_n.sqrt();
            gn_simple = gn / delta_n.powf(0.25);
            (kt, gt) = (0., 0.);
        }
    }

    let force_n_mag = kn * delta_n - gn * relvel_n_mag;
    let mut force;
    if s.model == ForceModel::PlainCoulomb {
        let force_t_mag = mu_eff * (5.0 * relvel_t_mag).tanh() * force_n_mag;
        force = force_n_mag * n;
        // At zero slip speed (reachable with a zero threshold) C++ scales by 0/0; the limit
        // of the scaled tangential force is zero.
        if relvel_t_mag >= s.min_slip_velocity && relvel_t_mag > 0. {
            force -= (force_t_mag / relvel_t_mag) * relvel_t;
        }
    } else {
        let force_t_damp = gt * relvel_t;
        let mut force_t = kt * delta_t + force_t_damp;
        let force_t_mag = length(force_t);
        let delta_t_mag = length(delta_t);
        let force_t_slide = mu_eff * force_n_mag.abs();
        if force_t_mag > force_t_slide {
            if delta_t_mag > eps {
                force_t *= force_t_slide / force_t_mag;
                if let Some(k) = slot {
                    let d = (force_t - force_t_damp) / kt;
                    history[k].displacement = if shear_body1 == b1 { d } else { -d };
                }
            } else {
                force_t = Vec3::default();
            }
        }
        force = force_n_mag * n - force_t;
    }

    let torque1_loc = pt1_loc.cross(rotate_t(force, p1.rotation));
    let torque2_loc = pt2_loc.cross(rotate_t(force, p2.rotation));
    let d_coeff = gn_simple / (2.0 * m_eff * (kn_simple / m_eff).sqrt());
    if d_coeff < 1.0 {
        let t_collision = pi * (m_eff / (kn_simple * (1. - d_coeff * d_coeff))).sqrt();
        if t_contact <= t_collision {
            mu_roll = 0.;
            mu_spin = 0.;
        }
    }
    let v_rot = rotate(o2.cross(pt2_loc), p2.rotation) - rotate(o1.cross(pt1_loc), p1.rotation);
    let rel_o = rotate(o2, p2.rotation) - rotate(o1, p1.rotation);
    let (mut m_roll1, mut m_roll2) = (Vec3::default(), Vec3::default());
    if length(v_rot) > s.min_roll_velocity && mu_roll > eps {
        m_roll1 =
            mu_roll * (force_n_mag * pt1_loc).cross(rotate_t(v_rot, p1.rotation)) / length(v_rot);
        m_roll2 =
            mu_roll * (force_n_mag * pt2_loc).cross(rotate_t(v_rot, p2.rotation)) / length(v_rot);
    }
    let (mut m_spin1, mut m_spin2) = (Vec3::default(), Vec3::default());
    if length(rel_o) > s.min_spin_velocity && mu_spin > eps {
        let r1 = length(pt1_loc);
        let r2 = length(pt2_loc);
        let xc = (r1 * r1 - r2 * r2) / (2. * (r1 + r2 - delta_n)) + 0.5 * (r1 + r2 - delta_n);
        let rc = r1 * r1 - xc * xc;
        let rc = if rc < eps { eps } else { rc.sqrt() };
        let spin = rel_o.dot(force_n_mag * n) * n;
        m_spin1 = mu_spin * rc * rotate_t(spin, p1.rotation) / length(rel_o);
        m_spin2 = mu_spin * rc * rotate_t(spin, p2.rotation) / length(rel_o);
    }
    force = match s.adhesion {
        AdhesionModel::Constant => force - m.adhesion[0] * n,
        AdhesionModel::Dmt => force - m.adhesion[1] * c.effective_radius.sqrt() * n,
        AdhesionModel::Perko => force - m.adhesion[2] * c.effective_radius * n,
    };
    let torque = [
        -torque1_loc + m_roll1 + m_spin1,
        torque2_loc - m_roll2 - m_spin2,
    ];
    (
        ContactForce {
            force: -force,
            torque,
        },
        overflow,
    )
}

/// Fresh contact history for `bodies` bodies (`MAX_SHEAR` free slots each).
pub fn new_history(bodies: usize) -> Option<Vec<Slot>> {
    (bodies <= MAX_SMC_BODIES).then(|| vec![Slot::default(); bodies * MAX_SHEAR])
}

fn inputs_valid(s: &Settings, bodies: &[Body], contacts: &[Contact], history: &[Slot]) -> bool {
    settings_valid(s)
        && bodies.len() <= MAX_SMC_BODIES
        && contacts.len() <= MAX_SMC_CONTACTS
        && history.len() == bodies.len() * MAX_SHEAR
        && bodies.iter().all(body_valid)
        && contacts.iter().all(|c| contact_valid(s, c, bodies.len()))
}

/// Forces of every contact, in contact order (`host_CalcContactForces`). The multistep model
/// sets the touch flag of each slot it uses and keeps every other slot. Rejects invalid
/// settings, bodies or contacts, and a history of the wrong length, leaving `history` unchanged.
pub fn contact_forces(
    s: &Settings,
    bodies: &[Body],
    contacts: &[Contact],
    history: &mut [Slot],
) -> Option<(Vec<ContactForce>, usize)> {
    if !inputs_valid(s, bodies, contacts, history) {
        return None;
    }
    let mut overflows = 0;
    let mut advanced = vec![false; history.len()];
    let forces = contacts
        .iter()
        .map(|c| {
            let (f, o) = contact_force(s, bodies, c, history, &mut advanced);
            overflows += usize::from(o);
            f
        })
        .collect();
    Some((forces, overflows))
}

/// One step of `ChIterativeSolverMulticoreSMC::ProcessContacts`: contact forces are sorted by
/// body (stably, so each body sums its contacts in contact order) and reduced. Separated
/// contacts still list their bodies, with zero force, as in C++. With the multistep model the
/// step first clears every touch flag and at the end releases each slot that no contact of the
/// step touched (its other body becomes -1), so a contact that ends frees its slot and starts
/// again with a fresh history. Rejects the inputs of [`contact_forces`] with `history` unchanged.
pub fn body_forces(
    s: &Settings,
    bodies: &[Body],
    contacts: &[Contact],
    history: &mut [Slot],
) -> Option<BodyForces> {
    if !inputs_valid(s, bodies, contacts, history) {
        return None;
    }
    let multistep = s.displacement == Displacement::MultiStep;
    if multistep {
        history.iter_mut().for_each(|h| h.touch = false);
    }
    let (forces, overflows) = contact_forces(s, bodies, contacts, history)?;
    if multistep {
        for h in history.iter_mut().filter(|h| !h.touch) {
            h.neighbor[0] = -1;
        }
    }
    let mut entries: Vec<(usize, Vec3, Vec3)> = Vec::with_capacity(2 * contacts.len());
    for (c, f) in contacts.iter().zip(&forces) {
        entries.push((c.bodies[0], f.force, f.torque[0]));
        entries.push((c.bodies[1], -f.force, f.torque[1]));
    }
    entries.sort_by_key(|e| e.0);
    let mut out = BodyForces {
        overflows,
        ..BodyForces::default()
    };
    out.contacts.clone_from(&forces);
    for (b, f, t) in entries {
        if out.body.last() == Some(&b) {
            let k = out.body.len() - 1;
            out.force[k] += f;
            out.torque[k] += t;
        } else {
            out.body.push(b);
            out.force.push(f);
            out.torque.push(t);
        }
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ball(z: f64) -> Body {
        Body {
            mass: 1.,
            position: Vec3::new(0., 0., z),
            rotation: Quat::new(1., 0., 0., 0.),
            velocity: Vec3::default(),
            angular_velocity: Vec3::default(),
        }
    }

    #[test]
    fn hertz_matches_the_closed_form() {
        let bodies = [ball(0.), ball(0.19)];
        let material = Material {
            friction: [0.5, 0., 0.],
            young: 2e5,
            shear: 2e5 / 2.6,
            restitution: 0.5,
            ..Material::default()
        };
        let c = Contact {
            bodies: [0, 1],
            shapes: [0, 1],
            point_a: Vec3::new(0., 0., 0.1),
            point_b: Vec3::new(0., 0., 0.09),
            normal: Vec3::new(0., 0., 1.),
            depth: -0.01,
            effective_radius: 0.05,
            material,
        };
        let mut h = new_history(2).unwrap();
        let (f, _) = contact_forces(&Settings::default(), &bodies, &[c], &mut h).unwrap();
        let kn = 2. / 3. * 2. * 2e5 * (0.05f64 * 0.01).sqrt();
        assert!((f[0].force.z + kn * 0.01).abs() < 1e-12 * kn);
    }

    #[test]
    fn an_overlap_past_both_centers_keeps_no_spinning_radius() {
        // The radius of the contact circle comes from
        // r1² - xc² with r1 = r2 = 0.1 and an overlap of 0.5: D = -0.3,
        // xc = -0.15, so the difference is negative and the radius is
        // clamped to the machine epsilon. With an overlap of 0.1 it is
        // sqrt(0.01 - 0.0025). The damping is past the critical one, which
        // keeps the spinning friction from the first step.
        let mut bodies = [ball(0.), ball(0.2)];
        bodies[1].angular_velocity = Vec3::new(0., 0., 2.);
        let settings = Settings {
            model: ForceModel::Hooke,
            use_material_properties: false,
            ..Settings::default()
        };
        let torque = |depth: f64| {
            let c = Contact {
                bodies: [0, 1],
                shapes: [0, 1],
                point_a: Vec3::new(0., 0., 0.1),
                point_b: Vec3::new(0., 0., 0.1),
                normal: Vec3::new(0., 0., 1.),
                depth,
                effective_radius: 0.05,
                material: Material {
                    friction: [0., 0., 0.25],
                    user: [1e5, 0., 1e4, 0.],
                    ..Material::default()
                },
            };
            let mut h = new_history(2).unwrap();
            let (f, _) = contact_forces(&settings, &bodies, &[c], &mut h).unwrap();
            assert_eq!(f[0].force.z, 1e5 * depth);
            f[0].torque[0].z
        };
        let radius = 0.0075f64.sqrt();
        assert!((torque(-0.1) - 0.25 * radius * 1e4).abs() < 1e-9);
        assert!((torque(-0.5) - 0.25 * f64::EPSILON * 5e4).abs() < 1e-20);
    }
}

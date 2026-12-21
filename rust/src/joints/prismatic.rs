//! ChLinkLockPrismatic rows when per-coordinate recovery limits are active.
//! The usual elimination of B's angular contribution to the position rows
//! changes the coordinates being clipped. Keep the five original residuals.
use super::{components, pair, row, Body, Constraint, Joint, Vec3};
use crate::{basis::Basis3, math::Quat};

/// Apply the transpose of the angular constraint Jacobian for a lock
/// marker. Chrono recomputes Cqw2 after StateScatter, so the reported
/// wrench uses the accepted rotations rather than the incoming ones.
pub(super) fn moment(basis: Quat, relative: Quat, lambda: Vec3) -> Vec3 {
    basis.rotate((relative.w * lambda + relative.vector().cross(lambda)) * 0.5)
}

pub(super) fn append(
    joint: Joint,
    previous: &[Body],
    dt: f64,
    constraints: &mut Vec<Constraint>,
) -> Result<([Vec3; 2], Quat), ()> {
    let Joint::Prismatic {
        a,
        b,
        local_a,
        local_b,
        axis_a,
        relative,
    } = joint
    else {
        return Err(());
    };
    let (first, second) = pair(a, b, previous).ok_or(())?;
    if !axis_a.norm().is_normal() || !relative.norm().is_normal() {
        return Err(());
    }
    let qa = first.frame().rotation;
    let qb = second.frame().rotation;
    // This joint stores an axis rather than transversely oriented markers.
    // Construct the same fixed roll relative to the guide at every step.
    let marker = Basis3::from_axis_z(axis_a, None).ok_or(())?.quaternion();
    let basis = qa * marker;
    let axes = [basis.rotate(Vec3::X), basis.rotate(Vec3::Y)];
    let rb = qb.rotate(local_b);
    let arm = second.position - first.position + rb;
    let delta = arm - qa.rotate(local_a);
    for n in axes {
        let mut jac = row(a, -n);
        jac.extend(components(6 * a + 3, qa.conjugate().rotate(n.cross(arm))));
        jac.extend(row(b, n));
        jac.extend(components(6 * b + 3, qb.conjugate().rotate(rb.cross(n))));
        constraints.push(Constraint::bilateral(jac, delta.dot(n) / dt));
    }
    // ChLinkLock uses E1, E2, E3 of the relative marker quaternion.
    // q_dot = (0, omega_B - omega_A) * q / 2 in the guide coordinates.
    let q = basis.conjugate() * (qb * (relative.normalized().conjugate() * marker));
    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
        let gradient = moment(basis, q, axis);
        let mut jac = components(6 * a + 3, qa.conjugate().rotate(-gradient)).to_vec();
        jac.extend(components(6 * b + 3, qb.conjugate().rotate(gradient)));
        constraints.push(Constraint::bilateral(jac, q.vector().dot(axis) / dt));
    }
    Ok((axes, marker))
}

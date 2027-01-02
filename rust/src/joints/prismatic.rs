//! ChLinkLockPrismatic rows when per-coordinate recovery limits are active.
//! The usual elimination of B's angular contribution to the position rows
//! changes the coordinates being clipped. Keep the five original residuals.
use super::{
    components, pair, row, AnchorReaction, Body, Constraint, Joint, RowMultipliers, Vec3, Wrench,
};
use crate::{basis::Basis3, math::Quat, physics::System};

impl Joint {
    pub(super) fn without_stops(self) -> Self {
        match self {
            Self::LimitedPrismatic {
                a,
                b,
                local_a,
                local_b,
                axis_a,
                relative,
                ..
            } => Self::Prismatic {
                a,
                b,
                local_a,
                local_b,
                axis_a,
                relative,
            },
            other => other,
        }
    }

    /// ChLinkLockPrismatic takes the slider as marker 1, the guide as marker 2.
    /// The five gaps are always measured in the guide marker frame, even
    /// when the solver eliminates the slider anchor from its equations.
    pub(crate) fn prismatic_output(
        self,
        bodies: &[Body],
        stored: Option<&RowMultipliers>,
        solved: Option<[AnchorReaction; 2]>,
        recovery: bool,
    ) -> Option<([Wrench; 2], [f64; 5])> {
        let Self::Prismatic {
            a,
            b,
            local_a,
            local_b,
            axis_a,
            relative,
        } = self.without_stops()
        else {
            return None;
        };
        let (guide, slider) = pair(a, b, bodies)?;
        let marker = Basis3::from_axis_z(axis_a, None)?.quaternion();
        let basis = guide.orientation * marker;
        let moving = slider.orientation * (relative.normalized().conjugate() * marker);
        let delta = basis.conjugate() * moving;
        let pa = guide.point_to_world(local_a);
        let pb = slider.point_to_world(local_b);
        let offset = basis.conjugate().rotate(pb - pa);
        let rotation = delta.vector();
        let gaps = [offset.x, offset.y, rotation.x, rotation.y, rotation.z];
        let local = |frame: Quat, force, torque| Wrench {
            force: frame.conjugate().rotate(force),
            torque: frame.conjugate().rotate(torque),
        };
        if let Some([first, second]) = solved {
            // A step has already transported the loads to the accepted pose.
            return Some((
                [
                    local(moving, second.force, second.torque),
                    local(basis, first.force, first.torque),
                ],
                gaps,
            ));
        }
        // StateScatterReactions retains only the solver multipliers. Text
        // checkpoints instead supply the original ChLinkLock rows.
        let (lambda, compact) = match stored {
            Some(RowMultipliers::Step(values)) => (values, !recovery),
            Some(RowMultipliers::Compiled(values)) => (values, false),
            Some(RowMultipliers::Guide { .. }) | None => {
                return Some(([Wrench::default(); 2], gaps));
            }
        };
        let &[x, y, rx, ry, rz, ref stops @ ..] = lambda.as_slice() else {
            return Some(([Wrench::default(); 2], gaps));
        };
        let [min, max] = self.stops()?;
        let angular = Vec3::new(rx, ry, rz);
        let axial = match (min, max, stops) {
            (None, None, []) if compact => {
                // A reduced row acts at B's mass center. Shift its moment
                // separately to each attachment before changing axes.
                let axis = guide.direction_to_world(axis_a.normalized());
                let [u, v] = super::perpendiculars(axis);
                let force = x * u + y * v;
                let at = |p| angular + (slider.position - p).cross(force);
                return Some((
                    [local(moving, force, at(pb)), local(basis, -force, -at(pa))],
                    gaps,
                ));
            }
            (None, None, []) => 0.,
            (Some(_), Some(_), [lower, upper]) => upper - lower,
            (Some(_), None, [lower]) => -lower,
            (None, Some(_), [upper]) => *upper,
            // A change of limits may have invalidated the stored row count.
            _ => return Some(([Wrench::default(); 2], gaps)),
        };
        let loads = super::lock_marker_reactions(delta, offset, Vec3::new(-x, -y, axial), angular);
        Some((loads, gaps))
    }

    pub(super) fn stops(self) -> Option<[Option<f64>; 2]> {
        match self {
            Self::Prismatic { .. } => Some([None, None]),
            Self::LimitedPrismatic { min, max, .. }
                if (min.is_some() || max.is_some())
                    && min.is_none_or(f64::is_finite)
                    && max.is_none_or(f64::is_finite)
                    && min.zip(max).is_none_or(|(a, b)| a <= b) =>
            {
                Some([min, max])
            }
            _ => None,
        }
    }

    pub(super) fn with_stops(self, min: Option<f64>, max: Option<f64>) -> Option<Self> {
        let plain = self.without_stops();
        let Self::Prismatic {
            a,
            b,
            local_a,
            local_b,
            axis_a,
            relative,
        } = plain
        else {
            return None;
        };
        if min.is_none() && max.is_none() {
            return Some(plain);
        }
        let joint = Self::LimitedPrismatic {
            a,
            b,
            local_a,
            local_b,
            axis_a,
            relative,
            min,
            max,
        };
        joint.stops()?;
        Some(joint)
    }
}

impl System {
    /// Set signed travel bounds in metres on a rigid prismatic guide. Either
    /// bound may be absent. Omit both to restore the original free slide.
    /// Stops require a solver supporting unilateral rows. The separate
    /// hydraulic marker solver rejects limited guides.
    pub fn set_prismatic_limits(&mut self, id: usize, min: Option<f64>, max: Option<f64>) -> bool {
        let Some(joint) = self.joints.get_mut(id) else {
            return false;
        };
        let Some(next) = joint.with_stops(min, max) else {
            return false;
        };
        *joint = next;
        true
    }

    /// Signed displacement along A's slide axis from the installed pose.
    pub fn prismatic_travel(&self, id: usize) -> Option<f64> {
        let Joint::Prismatic {
            a,
            b,
            local_a,
            local_b,
            axis_a,
            ..
        } = self.joints.get(id)?.without_stops()
        else {
            return None;
        };
        let (guide, slider) = pair(a, b, self.bodies())?;
        if !axis_a.norm().is_normal() {
            return None;
        }
        let delta = slider.point_to_world(local_b) - guide.point_to_world(local_a);
        let travel = delta.dot(guide.direction_to_world(axis_a.normalized()));
        travel.is_finite().then_some(travel)
    }

    /// Signed travel beyond an enabled hard stop, zero inside the range.
    pub fn prismatic_violation(&self, id: usize) -> Option<f64> {
        let x = self.prismatic_travel(id)?;
        let [min, max] = self.prismatic_limits(id)?;
        let violation = x - x.clamp(
            min.unwrap_or(f64::NEG_INFINITY),
            max.unwrap_or(f64::INFINITY),
        );
        violation.is_finite().then_some(violation)
    }

    /// Lower and upper bounds, or None if the joint is not a slide.
    pub fn prismatic_limits(&self, id: usize) -> Option<[Option<f64>; 2]> {
        self.joints.get(id)?.stops()
    }
}

pub(super) fn stop_force(joint: Joint, bodies: &[Body], stops: &[Constraint], dt: f64) -> Vec3 {
    let Joint::LimitedPrismatic {
        a,
        axis_a,
        min,
        max,
        ..
    } = joint
    else {
        return Vec3::ZERO;
    };
    let lower = if min.is_some() { stops[0].lambda } else { 0. };
    let upper = if max.is_some() {
        stops[usize::from(min.is_some())].lambda
    } else {
        0.
    };
    bodies[a].direction_to_world(axis_a.normalized()) * ((upper - lower) / dt)
}

/// Apply the transpose of the angular constraint Jacobian for a lock
/// marker. Chrono recomputes Cqw2 after StateScatter, so the reported
/// wrench uses the accepted rotations rather than the incoming ones.
pub(super) fn moment(basis: Quat, relative: Quat, lambda: Vec3) -> Vec3 {
    basis.rotate(super::lock_rotation_gradient(relative, lambda))
}

pub(super) fn append(
    joint: Joint,
    previous: &[Body],
    dt: f64,
    constraints: &mut Vec<Constraint>,
    full_marker_rows: bool,
) -> Result<([Vec3; 2], Quat), ()> {
    let Joint::Prismatic {
        a,
        b,
        local_a,
        local_b,
        axis_a,
        relative,
    } = joint.without_stops()
    else {
        return Err(());
    };
    let (first, second) = pair(a, b, previous).ok_or(())?;
    if !axis_a.norm().is_normal() || !relative.norm().is_normal() {
        return Err(());
    }
    let qa = first.frame().rotation;
    let qb = second.frame().rotation;
    // ChIdler's unpitched guide translates along the chassis X axis.
    // Its lock uses a Y quarter turn and orders the idler first.
    if full_marker_rows
        && matches!(joint, Joint::Prismatic { .. })
        && (axis_a - Vec3::X).norm() < 1e-12
    {
        let marker = Quat::from_axis_angle(Vec3::Y, core::f64::consts::FRAC_PI_2);
        let rows = super::lock::lock_jacobians(
            [
                (local_b, relative.normalized().conjugate() * marker),
                (local_a, marker),
            ],
            (second.position, second.orientation),
            (first.position, first.orientation),
            None,
        );
        super::append_lock_rows(
            &rows,
            [(b, second.orientation), (a, first.orientation)],
            &[0, 1, 4, 5, 6],
            dt,
            constraints,
        );
        let basis = qa * marker;
        return Ok(([basis.rotate(Vec3::X), basis.rotate(Vec3::Y)], marker));
    }
    // This joint stores an axis rather than transversely oriented markers.
    // Construct the same fixed roll relative to the guide at every step.
    let marker = Basis3::from_axis_z(axis_a, None).ok_or(())?.quaternion();
    let basis = qa * marker;
    let axes = [basis.rotate(Vec3::X), basis.rotate(Vec3::Y)];
    let rb = qb.rotate(local_b);
    let arm = second.position - first.position + rb;
    let delta = arm - qa.rotate(local_a);
    let jacobian = |n: Vec3| {
        let mut jac = row(a, -n);
        jac.extend(components(6 * a + 3, qa.conjugate().rotate(n.cross(arm))));
        jac.extend(row(b, n));
        jac.extend(components(6 * b + 3, qb.conjugate().rotate(rb.cross(n))));
        jac
    };
    for n in axes {
        constraints.push(Constraint::bilateral(jacobian(n), delta.dot(n) / dt));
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
    let [min, max] = joint.stops().ok_or(())?;
    let axis = qa.rotate(axis_a.normalized());
    let travel = delta.dot(axis);
    if let Some(min) = min {
        constraints.push(Constraint::unilateral(jacobian(axis), (travel - min) / dt));
    }
    if let Some(max) = max {
        constraints.push(Constraint::unilateral(jacobian(-axis), (max - travel) / dt));
    }
    Ok((axes, marker))
}

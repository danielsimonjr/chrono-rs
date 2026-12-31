//! The scalar constraints of all joints of a system: what ChAssembly gathers from its links.
use super::{distance::LinkBlocks, Body, Error, System};
use crate::{
    joints::{self, Joint, JointRows, Mode},
    math::Frame,
};

/// One scalar constraint of a joint at the current pose and time, in the row that a step solves. The columns are those of
/// [`System::state_gather`]: six for each active body, the translation in world axes and the rotation in the principal
/// axes of the body. A fixed body has no column.
///
/// The rows are those of the compiled link, in its order, except that
/// - the point rows of [`Joint::universal`] have the opposite sign,
/// - the rows across the axis of a prismatic, point-line, cylindrical, revolute-prismatic or screw joint are along other
///   normals of the same axis,
/// - the rotation rows of a cylindrical, planar, revolute-prismatic or screw joint measure the angle in radians, and the
///   compiled ones half of its sine,
/// - a prismatic joint without limits, in a system without [`System::set_max_penetration_recovery_speed`], has the force
///   rows at the mass center and the angle in radians,
/// - a motor of a linear position is a prismatic joint and a drive, so its driven row is the last one.
#[derive(Clone, Debug, PartialEq)]
pub struct ConstraintRow {
    /// Index of the joint in [`System::joints`].
    pub joint: usize,
    /// The constraint only pushes: it holds when `gap >= 0`.
    pub unilateral: bool,
    /// Violation `C`, in m or rad.
    pub gap: f64,
    /// Partial time derivative `Ct` of a driven joint, in m/s or rad/s.
    pub rate: f64,
    /// Mode and current length (m) of a distance joint.
    pub distance: Option<(Mode, f64)>,
    /// Entries of `Cq` as (column, value).
    pub jacobian: Vec<(usize, f64)>,
}

impl ConstraintRow {
    /// `scale C` inside the clamp; a one-sided row keeps its distance to the limit.
    pub(super) fn scaled_gap(&self, scale: f64, clamp: Option<f64>) -> f64 {
        let term = scale * self.gap;
        match clamp {
            Some(cap) if self.unilateral => term.max(-cap),
            Some(cap) => term.clamp(-cap, cap),
            None => term,
        }
    }

    pub(super) fn product(&self, v: &[f64]) -> f64 {
        self.jacobian.iter().map(|&(j, a)| v[j] * a).sum()
    }
}

/// A row with the six columns of both bodies, the fixed ones too, as ChSystemDescriptor holds it.
pub(super) struct JointRow {
    pub joint: usize,
    pub unilateral: bool,
    pub gap: f64,
    pub rate: f64,
    pub distance: Option<(Mode, f64)>,
    pub bodies: [usize; 2],
    pub blocks: [[f64; 6]; 2],
}

impl System {
    /// For each joint the rows of a step with their `C` and `Ct`; none for a distance joint, which has a row of its own.
    pub(super) fn solved_rows(&self, bodies: &[Body], time: f64) -> Result<Vec<JointRows>, Error> {
        let mut result = vec![Vec::new(); self.joints.len()];
        let others: Vec<usize> = (0..self.joints.len())
            .filter(|&i| self.joints[i].distance_data().is_none())
            .collect();
        if others.is_empty() {
            return Ok(result);
        }
        let joints: Vec<_> = others.iter().map(|&i| self.joints[i]).collect();
        let reaction = |&i: &usize| self.reactions.get(i).copied().unwrap_or(0.);
        let reactions: Vec<_> = others.iter().map(reaction).collect();
        let settings = joints::SolverSettings {
            time,
            ..self.solver_settings
        };
        let rows = joints::rows(&joints, &reactions, settings, bodies)
            .map_err(|_| Error::ConstraintFailure)?;
        for (i, rows) in others.into_iter().zip(rows) {
            result[i] = rows;
        }
        Ok(result)
    }

    /// The rows of all joints in the order of the joints, for the bodies at `frames` and a time in s. A joint that a step refuses at this
    /// pose fails.
    pub(super) fn joint_rows(&self, frames: &[Frame], time: f64) -> Result<Vec<JointRow>, Error> {
        let mut bodies = self.bodies.clone();
        for (b, f) in bodies.iter_mut().zip(frames).filter(|(b, _)| b.is_active()) {
            b.position = f.position;
            b.orientation = f.rotation;
        }
        let solved = self.solved_rows(&bodies, time)?;
        let mut result = Vec::with_capacity(self.joints.len());
        for ((joint, j), rows) in self.joints.iter().enumerate().zip(solved) {
            if let Some(data) = j.distance_data() {
                let LinkBlocks {
                    distance,
                    gap,
                    jacobian,
                } = data.blocks(frames)?;
                result.push(JointRow {
                    joint,
                    unilateral: data.mode != Mode::Rod,
                    gap,
                    rate: 0.,
                    distance: Some((data.mode, distance)),
                    bodies: data.bodies,
                    blocks: jacobian,
                });
                continue;
            }
            let bodies = j.bodies();
            for (row, [gap, rate]) in rows {
                let mut blocks = [[0.; 6]; 2];
                for &(column, value) in row.jacobian() {
                    let side = bodies.iter().position(|&b| b == column / 6);
                    blocks[side.ok_or(Error::ConstraintFailure)?][column % 6] += value;
                }
                if !gap.is_finite()
                    || !rate.is_finite()
                    || !blocks.iter().flatten().all(|v| v.is_finite())
                {
                    return Err(Error::ConstraintFailure);
                }
                result.push(JointRow {
                    joint,
                    unilateral: row.is_unilateral(),
                    gap,
                    rate,
                    distance: None,
                    bodies,
                    blocks,
                });
            }
        }
        Ok(result)
    }

    /// `GetNumConstraints`, `GetNumConstraintsBilateral` and `GetNumConstraintsUnilateral` of the joints.
    pub fn num_constraints(&self) -> Result<[usize; 3], Error> {
        let rows = self.load_constraint_jacobians()?;
        let unilateral = rows.iter().filter(|r| r.unilateral).count();
        Ok([rows.len(), rows.len() - unilateral, unilateral])
    }

    /// The multipliers of the last step, or those of [`System::state_scatter_reactions`], in the order of the rows
    /// (`StateGatherReactions`): N, or N m for a row in radians. They start at zero and are not part of a binary
    /// checkpoint. After [`System::load_checkpoint`] they are those of the file for the distance and lock joints, and
    /// zero for the joints whose rows differ from the compiled ones.
    ///
    /// The multipliers of the limits are in the result, unless [`super::CompiledQuirks::gathered_multipliers`] is on.
    pub fn state_gather_reactions(&self) -> Result<Vec<f64>, Error> {
        let rows = self.load_constraint_jacobians()?;
        let of_joint = |group: &[ConstraintRow]| -> Vec<f64> {
            let id = group[0].joint;
            if let Some((mode, _)) = group[0].distance {
                let tension = self.distance_reaction(id).unwrap_or(0.);
                return vec![if mode == Mode::MaxDistance {
                    tension
                } else {
                    -tension
                }];
            }
            // The rows of a joint can change after the step, with its limits.
            let stored = self.multipliers.get(id).and_then(|l| l.of_step());
            let mut values = match stored {
                Some(l) if l.len() == group.len() => l.to_vec(),
                _ => vec![0.; group.len()],
            };
            if self.compiled_quirks.gathered_multipliers {
                let limits = values.iter_mut().zip(group).filter(|(_, r)| r.unilateral);
                limits.for_each(|(value, _)| *value = 0.);
            }
            values
        };
        Ok(rows
            .chunk_by(|a, b| a.joint == b.joint)
            .flat_map(of_joint)
            .collect())
    }

    /// Store one multiplier for each row (`StateScatterReactions`). The queries of the reactions of a distance joint, of a
    /// drive and of a joint with a [`joints::LinkReaction`] follow; the reactions of a prismatic or universal joint are
    /// unknown until the next step.
    pub fn state_scatter_reactions(&mut self, lambda: &[f64]) -> Result<(), Error> {
        let rows = self.load_constraint_jacobians()?;
        if lambda.len() != rows.len() || !lambda.iter().all(|l| l.is_finite()) {
            return Err(Error::ConstraintFailure);
        }
        let mut solved = self.solved_rows(&self.bodies, self.time)?;
        let mut distances = Vec::new();
        let mut links = Vec::new();
        let mut drives = vec![0.; self.joints.len()];
        let mut multipliers = vec![Default::default(); self.joints.len()];
        let mut rest = lambda;
        for group in rows.chunk_by(|a, b| a.joint == b.joint) {
            let id = group[0].joint;
            let own;
            (own, rest) = rest.split_at(group.len());
            multipliers[id] = joints::RowMultipliers::Step(own.to_vec());
            if let Some((mode, _)) = group[0].distance {
                let tension = if mode == Mode::MaxDistance {
                    own[0]
                } else {
                    -own[0]
                };
                let sample = joints::DistanceSample::new(self.joints[id], &self.bodies, tension);
                sample.loads().ok_or(Error::ConstraintFailure)?;
                distances.push((id, sample));
            } else if matches!(self.joints[id], Joint::Drive(_)) {
                drives[id] = own[0];
            } else {
                let mut rows: Vec<_> = solved[id].drain(..).map(|(row, _)| row).collect();
                let reaction = joints::link_reaction(self.joints[id], &mut rows, own, &self.bodies);
                links.extend(reaction.map(|r| (id, r)));
            }
        }
        self.multipliers = multipliers;
        self.edited_distance_output.clear();
        self.distance_reactions = distances;
        self.link_reactions = links;
        self.reactions = drives;
        self.prismatic_reactions.clear();
        self.universal_reactions.clear();
        Ok(())
    }
}

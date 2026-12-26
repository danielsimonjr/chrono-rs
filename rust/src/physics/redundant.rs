//! `ChSystem::RemoveRedundantConstraints`.
use super::{Error, Item, System};
use crate::linear::rank_revealing_qr;

/// A row of a joint that depends on the others.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RedundantRow {
    /// Index in the rows of the system, as those of [System::load_constraint_jacobians], before the call.
    pub row: usize,
    /// Index in [System::joints].
    pub joint: usize,
    /// Index in the rows of the joint, before the call.
    pub local: usize,
    /// Whether the joint lost the row: it is a mate or an imposed motion.
    pub removed: bool,
}

/// What [System::remove_redundant_constraints] found.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RedundantConstraints {
    /// The dependent rows in the order of the QR pivots. C++ returns their number.
    pub rows: Vec<RedundantRow>,
    /// Rank of the factorization.
    pub rank: usize,
    /// Rows before and after the call.
    pub before: usize,
    pub after: usize,
    /// The text that the C++ writes with `verbose`.
    pub report: String,
}

impl System {
    /// `ChSystem::RemoveRedundantConstraints`: find the joint rows that depend on the others at the current pose, by a QR
    /// factorization of the transposed Jacobian, and take them from the joints of [crate::joints::Joint::mate], [crate::joints::Joint::motion_imposed] and
    /// the forms built on them. A row is dependent when its pivot is at most `tolerance` (1e-6 in C++; rows have the units
    /// of the Jacobian). A row that is dependent at this pose can be needed at another one.
    ///
    /// The dependent rows of other joints are in the result and stay in the solve. C++ switches them off in its solver:
    /// the motion is the same, and the reactions share the load in another way. C++ does not load the Jacobian of a
    /// ChLinkLock before it factors (ChSystem.cpp:1507-1513): before the first step it is zero, so each row of a lock joint
    /// counts as redundant and the joint comes apart. No switch gives that result.
    ///
    /// With `remove_links` the mates without a row leave the system as with [Self::remove_joint], unless a load reads them.
    /// With [super::CompiledQuirks::redundant_constraints] the springs leave too.
    ///
    /// Fails, with nothing changed, for a tolerance that is negative or not finite, a joint that a step refuses at this pose,
    /// a joint between two bodies that are fixed or asleep, and more than [crate::linear::RANK_QR_COLUMNS] rows.
    pub fn remove_redundant_constraints(
        &mut self,
        remove_links: bool,
        tolerance: f64,
    ) -> Result<RedundantConstraints, Error> {
        if !tolerance.is_finite() || tolerance < 0. {
            return Err(Error::ConstraintFailure);
        }
        let rows = self.load_constraint_jacobians()?;
        let columns = 6 * self.active_count();
        let matrix: Vec<_> = rows.iter().map(|r| r.jacobian.clone()).collect();
        let compiled = self.compiled_quirks.redundant_constraints;
        let qr = rank_revealing_qr(columns, &matrix, if compiled { 0. } else { tolerance })
            .map_err(|_| Error::ConstraintFailure)?;
        let rank = qr.diagonal.len();
        // The last pivots, as many as there are small ones.
        let independent = qr.diagonal.iter().filter(|d| d.abs() > tolerance);
        let dependent = &qr.columns[independent.count()..];
        let mut found = RedundantConstraints {
            rank,
            before: rows.len(),
            ..Default::default()
        };
        let first = |joint| rows.iter().position(|r| r.joint == joint).unwrap_or(0);
        let mut masks = std::collections::BTreeMap::new();
        for &row in dependent {
            let joint = rows[row].joint;
            let local = row - first(joint);
            let mask = self.joints[joint].mate_mask();
            let held = mask.and_then(|m| (0..6).filter(|&i| m[i]).nth(local));
            if let (Some(mask), Some(axis)) = (mask, held) {
                masks.entry(joint).or_insert(mask)[axis] = false;
            }
            found.rows.push(RedundantRow {
                row,
                joint,
                local,
                removed: held.is_some(),
            });
        }
        found.report = format!(
            "Removing redundant constraints.\n   QR decomposition rank: {rank}\n   Number of constraints:\n   - total \
             (before removal): {}\n   - independent: {}\n   - dependent: {}\n   Redundant constraints [Cq_global row \
             idx , linkname, Cq_link row idx]:\n",
            rows.len(),
            rows.len() - dependent.len(),
            dependent.len()
        );
        for r in &found.rows {
            let count = rows.iter().filter(|other| other.joint == r.joint).count();
            let name = self.item_name_or_new(Item::Joint(r.joint));
            found.report += &format!("      - [{}]: {name}[{}/{count}]\n", r.row, r.local);
        }
        for (joint, mask) in masks {
            self.joints[joint].set_mate_mask(mask);
            if let Some(multipliers) = self.multipliers.get_mut(joint) {
                *multipliers = Default::default();
            }
        }
        if found.rows.iter().any(|r| r.removed) {
            self.force_update();
        }
        found.after = rows.len() - found.rows.iter().filter(|r| r.removed).count();
        found.report += &format!("   New number of constraints: {}\n", found.after);
        if remove_links {
            for id in 0..self.joints.len() {
                if self.joints[id].is_detached() {
                    self.remove_joint(id);
                }
            }
            if compiled {
                (0..self.spring_count()).for_each(|id| {
                    self.remove_spring(id);
                });
                (0..self.torsion_count()).for_each(|id| {
                    self.remove_torsion(id);
                });
            }
        }
        Ok(found)
    }
}

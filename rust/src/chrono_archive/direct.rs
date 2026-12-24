//! Standalone ChDirectSolverLS archives: the four flags that Chrono stores.
use super::vi::SolverMetadata;
use crate::solver::DirectLs;

const VERSION: &str = "_version_N6chrono16ChDirectSolverLSE";
const FIELDS: [&str; 4] = [
    "m_lock",
    "m_use_learner",
    "m_use_perm",
    "m_use_rhs_sparsity",
];

impl DirectLs {
    /// ChDirectSolverLS::ArchiveOut as a JSON record named `solver`: the solver type, verbosity, and the flags of the
    /// pattern lock, the learner, the permutation vector and the right-hand side sparsity. As in C++, the symmetry type,
    /// the sparsity estimate, the conditioning factor and the null pivot detection are not stored.
    pub fn archive_json(&self) -> Option<String> {
        let values = [
            self.is_sparsity_pattern_locked(),
            self.uses_sparsity_pattern_learner(),
            self.uses_permutation_vector(),
            self.leverages_rhs_sparsity(),
        ];
        let base = SolverMetadata {
            object_id: None,
            verbose: self.is_verbose(),
        };
        base.write("", self.solver_type().as_str(), |o| {
            o.insert_integer(VERSION, 0);
            for (key, value) in FIELDS.into_iter().zip(values) {
                o.insert_boolean(key, value);
            }
        })
    }

    /// ChDirectSolverLS::ArchiveIn: read a record of [Self::archive_json] or of C++. A record of another solver type,
    /// another version or another key set is refused with the solver unchanged.
    pub fn read_archive(&mut self, text: &str) -> Option<()> {
        let name = self.solver_type().as_str();
        let (verbose, flags) =
            SolverMetadata::read(text, "", name, FIELDS.len() + 1, |base, o| {
                if o.id(VERSION)? != 0 || base.object_id.is_some() {
                    return None;
                }
                let mut flags = [false; 4];
                for (flag, key) in flags.iter_mut().zip(FIELDS) {
                    *flag = o.boolean(key)?;
                }
                Some((base.verbose, flags))
            })?;
        self.set_verbose(verbose);
        self.lock_sparsity_pattern(flags[0]);
        self.use_sparsity_pattern_learner(flags[1]);
        self.use_permutation_vector(flags[2]);
        self.leverage_rhs_sparsity(flags[3]);
        Some(())
    }
}

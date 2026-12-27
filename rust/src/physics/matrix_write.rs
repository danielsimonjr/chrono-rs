//! `ChSystem::EnableSolverMatrixWrite`: the linear problem of each step as the text files that C++ writes. The crate writes
//! no file: it keeps the names and the contents of those of the last step.
use super::{Error, System};
use crate::descriptor::{output, Diagnostic, SystemDescriptor};

/// Which files C++ writes depends on the type of its solver.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MatrixFiles {
    /// Those of a system with an iterative solver: `_Z` and `_rhs`, `_x_pre` and `_v_pre` for the state before the step,
    /// `_Dv` and `_Dl` for the solution and `_F_pre` for the forces.
    Iterative,
    /// Those of a system with a direct solver: also the blocks `_H`, `_Cq` and `_E` with the vectors `_f` and `_b`, and the
    /// `LS_` files of the solver, whose `_F` is its matrix after the factorization.
    Direct,
}

/// The state of the write of a system.
#[derive(Clone, Debug, Default)]
pub(super) struct MatrixWrite {
    files: Option<MatrixFiles>,
    /// `ChSystem::stepcount`.
    steps: usize,
    last: Vec<(String, String)>,
    /// The last step had a part that the descriptor leaves out.
    unsupported: bool,
}

/// The problem before the solve.
pub(super) struct Problem {
    kind: MatrixFiles,
    descriptor: SystemDescriptor,
    x: Vec<f64>,
    v: Vec<f64>,
    forces: Vec<f64>,
}

fn text(values: &[f64]) -> String {
    let mut out = String::new();
    for &x in values {
        output::number(&mut out, x);
    }
    out
}

impl System {
    /// The largest problem of [`Self::solver_matrix_files`]: the free velocities and the constraints together. The files of
    /// an iterative solver take a time of the square of this number.
    pub const MAX_MATRIX_UNKNOWNS: usize = 1 << 14;

    /// `ChSystem::EnableSolverMatrixWrite`: keep the files of each step of [`Self::step`] with the default timestepper, or
    /// none. The files of the last step go away.
    pub fn enable_solver_matrix_write(&mut self, files: Option<MatrixFiles>) {
        self.matrix_write.files = files;
        self.matrix_write.last.clear();
        self.matrix_write.unsupported = false;
    }

    /// `ChSystem::IsSolverMatrixWriteEnabled`, with the files that a step gives.
    pub fn solver_matrix_write(&self) -> Option<MatrixFiles> {
        self.matrix_write.files
    }

    /// The names and contents of the files of the last step, in the order of the names: `solve_<step>_0_Z.dat` and the
    /// others, with indices from 1. [`Error::ConstraintFailure`] after a step with contacts, stiff loads, hydraulics, wheels,
    /// meshes or shafts, whose problem [`Self::int_to_descriptor`] does not hold, of another timestepper and with more than
    /// [`Self::MAX_MATRIX_UNKNOWNS`].
    pub fn solver_matrix_files(&self) -> Result<&[(String, String)], Error> {
        if self.matrix_write.unsupported {
            return Err(Error::ConstraintFailure);
        }
        Ok(&self.matrix_write.last)
    }

    /// The problem of the step of `dt` that comes, None without the write.
    pub(super) fn matrix_problem(&self, dt: f64) -> Option<Result<Problem, Error>> {
        let kind = self.matrix_write.files?;
        Some(self.linear_problem(kind, dt))
    }

    // ChTimestepperEulerImplicitLinearized::OnAdvance.
    fn linear_problem(&self, kind: MatrixFiles, dt: f64) -> Result<Problem, Error> {
        self.check_rigid_items()?;
        if !self.bushings.is_empty() || !self.link_loads.is_empty() {
            // Their Jacobians are in the matrix of the step.
            return Err(Error::ConstraintFailure);
        }
        let state = self.state_gather()?;
        let count = self.num_constraints()?[0];
        if state.v.len() + count > Self::MAX_MATRIX_UNKNOWNS {
            return Err(Error::ConstraintFailure);
        }
        let mut forces = vec![0.; state.v.len()];
        self.load_residual_f(&mut forces, 1.)?;
        let mut r = vec![0.; state.v.len()];
        self.load_residual_f(&mut r, dt)?;
        self.load_residual_mv(&mut r, &state.v, 1.)?;
        let mut qc = vec![0.; count];
        let speed = self.solver_settings.recovery_speed.unwrap_or(0.6);
        self.load_constraint_c(&mut qc, 1. / dt, Some(speed))?;
        self.load_constraint_ct(&mut qc, 1.)?;
        let lambda = vec![0.; count];
        Ok(Problem {
            kind,
            descriptor: self.int_to_descriptor(0, &state.v, &r, 0, &lambda, &qc)?,
            x: state.x,
            v: state.v,
            forces,
        })
    }

    /// Count an accepted step of `dt` and keep the files of its problem.
    pub(super) fn finish_matrix_write(&mut self, problem: Option<Result<Problem, Error>>, dt: f64) {
        self.matrix_write.steps += 1;
        self.matrix_write.last.clear();
        let files = problem.map(|p| p.and_then(|p| self.files(&p, dt)));
        self.matrix_write.unsupported = matches!(files, Some(Err(_)));
        if let Some(Ok(files)) = files {
            self.matrix_write.last = files;
        }
    }

    fn files(&self, p: &Problem, dt: f64) -> Result<Vec<(String, String)>, Error> {
        // A contact found in this step is not in the problem either.
        self.check_rigid_items()?;
        let velocity = self.state_gather()?.v;
        // The multipliers of the solve are impulses.
        let mut impulses = self.state_gather_reactions()?;
        impulses.iter_mut().for_each(|l| *l *= dt);
        let frame = format!("{}_0", self.matrix_write.steps);
        let mut files = Vec::new();
        let mut add = |name: &str, content: String| {
            files.push((format!("solve_{frame}_{name}.dat"), content));
        };
        let diagnostic = |field| {
            let text = p.descriptor.diagnostic(field, true);
            text.map_err(|_| Error::ConstraintFailure)
        };
        add("Dl", text(&impulses));
        add("Dv", text(&velocity));
        add("F_pre", text(&p.forces));
        add("rhs", diagnostic(Diagnostic::Rhs)?);
        add("v_pre", text(&p.v));
        add("x_pre", text(&p.x));
        if p.kind == MatrixFiles::Iterative {
            add("Z", diagnostic(Diagnostic::SystemProducts)?);
        } else {
            let matrix = diagnostic(Diagnostic::System)?;
            add("Z", matrix.clone());
            for (name, field) in [
                ("H", Diagnostic::Mass),
                ("Cq", Diagnostic::Jacobian),
                ("E", Diagnostic::Compliance),
                ("f", Diagnostic::Force),
                ("b", Diagnostic::Bias),
            ] {
                add(name, diagnostic(field)?);
            }
            let mut solution = velocity;
            solution.extend(impulses.iter().map(|l| -l));
            // ChDirectSolverLS::WriteMatrix writes the last entry even if it is the zero of a constraint.
            let n = solution.len();
            let mut own = matrix;
            if !impulses.is_empty() && !own.contains(&format!("\n{n} {n} ")) {
                own += &format!("{n} {n} -0.000000000000e+00\n");
            }
            for (name, content) in [
                ("A", own.clone()),
                ("F", own),
                ("b", diagnostic(Diagnostic::Rhs)?),
                ("x", text(&solution)),
            ] {
                files.push((format!("LS_{frame}_{name}.dat"), content));
            }
        }
        files.sort();
        Ok(files)
    }
}

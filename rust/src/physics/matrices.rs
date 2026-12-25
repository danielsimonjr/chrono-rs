//! The system matrices of ChSystem: GetMassMatrix, GetStiffnessMatrix, GetDampingMatrix, GetConstraintJacobianMatrix
//! and WriteSystemMatrices, in the active velocity order of [System::state_gather].
use super::{residuals::mass, Error, System};

/// A sparse matrix of the system, as the ChSparseMatrix that ChSystem fills: its size and its structural entries
/// (row, column, value) in row-major order. Structural entries can hold zero, as the blocks that a ChSystemDescriptor
/// pastes do.
#[derive(Clone, Debug, PartialEq)]
pub struct SystemMatrix {
    pub rows: usize,
    pub cols: usize,
    pub entries: Vec<(usize, usize, f64)>,
}

impl SystemMatrix {
    /// StreamOut of a sparse matrix (ChMatrix.h) after `std::setprecision(12) << std::scientific`, as
    /// ChSystem::WriteSystemMatrices writes each file: one line `row col value` for each nonzero entry, then the last
    /// entry with a zero when no structural entry lies in the last row or the last column of a nonempty matrix.
    pub fn stream_out(&self, one_indexed: bool) -> String {
        let base = usize::from(one_indexed);
        let mut text = String::new();
        let (mut last_row, mut last_col) = (false, false);
        for &(i, j, v) in &self.entries {
            if v != 0. {
                text.push_str(&format!(
                    "{} {} {}\n",
                    i + base,
                    j + base,
                    crate::cxx_text::scientific_point(v, 12)
                ));
            }
            last_row |= i + 1 == self.rows;
            last_col |= j + 1 == self.cols;
        }
        if self.rows > 0 && self.cols > 0 && (!last_row || !last_col) {
            text.push_str(&format!(
                "{} {} {}\n",
                self.rows - 1 + base,
                self.cols - 1 + base,
                crate::cxx_text::scientific_point(0., 12)
            ));
        }
        text
    }
}

/// The matrices of [System::write_system_matrices], in the order of the C++ flags.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MatrixKind {
    /// `_M.dat`, ChSystem::GetMassMatrix.
    Mass,
    /// `_K.dat`, ChSystem::GetStiffnessMatrix.
    Stiffness,
    /// `_R.dat`, ChSystem::GetDampingMatrix.
    Damping,
    /// `_Cq.dat`, ChSystem::GetConstraintJacobianMatrix.
    ConstraintJacobian,
}

impl MatrixKind {
    pub const ALL: [Self; 4] = [
        Self::Mass,
        Self::Stiffness,
        Self::Damping,
        Self::ConstraintJacobian,
    ];

    /// The end of the file name that ChSystem::WriteSystemMatrices gives the matrix.
    pub const fn suffix(self) -> &'static str {
        match self {
            Self::Mass => "_M.dat",
            Self::Stiffness => "_K.dat",
            Self::Damping => "_R.dat",
            Self::ConstraintJacobian => "_Cq.dat",
        }
    }
}

impl System {
    /// The mass blocks of the active bodies scaled by `factor`: the mass on three entries and the principal moments on
    /// three, in kg and kg m², as ChVariablesBodyOwnMass pastes them.
    fn mass_blocks(&self, factor: f64) -> Result<SystemMatrix, Error> {
        if self.stiff_custom_loads() {
            return Err(Error::ConstraintFailure);
        }
        let n = self.state_layout()?.velocity_size();
        let mut entries = Vec::with_capacity(n);
        for (row, body) in self.bodies.iter().filter(|b| b.is_active()).enumerate() {
            body.validate()?;
            for (k, m) in mass(body).into_iter().enumerate() {
                entries.push((6 * row + k, 6 * row + k, m * factor));
            }
        }
        Ok(SystemMatrix {
            rows: n,
            cols: n,
            entries,
        })
    }

    // The stiffness and damping matrices of the rigid world: the bodies, rods, springs, torsion springs and body loads
    // that it holds are not stiff (ChLinkTSDA and ChLinkRSDA without IsStiff, ChLoadBodyForce), so ChSystem pastes the
    // mass pattern with a factor of zero. The bushings and link loads are stiff in C++ (ChLoadsBody.h:397, :544).
    fn zero_krm(&self) -> Result<SystemMatrix, Error> {
        if !self.bushings.is_empty() || !self.link_loads.is_empty() || self.has_stiff_contacts() {
            return Err(Error::ConstraintFailure);
        }
        self.mass_blocks(0.)
    }

    /// `ChSystem::GetMassMatrix`: the square mass matrix of the active bodies in the order of [Self::state_gather]
    /// (velocity and angular velocity in the axes of each body). A body made with products of inertia has its
    /// principal axes as body axes, where C++ keeps the reference axes. Refused with
    /// [Error::ConstraintFailure] when the system holds a stiff custom load, whose mass block this matrix leaves out.
    pub fn mass_matrix(&self) -> Result<SystemMatrix, Error> {
        self.mass_blocks(1.)
    }

    /// `ChSystem::GetStiffnessMatrix`: zero for the rigid world, with the structure of the mass matrix. Refused with
    /// [Error::ConstraintFailure] when the system holds a bushing, a link load or a stiff custom load.
    pub fn stiffness_matrix(&self) -> Result<SystemMatrix, Error> {
        self.zero_krm()
    }

    /// `ChSystem::GetDampingMatrix`: as [Self::stiffness_matrix].
    pub fn damping_matrix(&self) -> Result<SystemMatrix, Error> {
        self.zero_krm()
    }

    /// `ChSystem::GetConstraintJacobianMatrix`: one row for each rod (ChLinkDistance) in the order of the joints,
    /// with the columns of the active velocities; each row holds the six entries of each active body of the rod. The
    /// content is that of the rigid solve: another joint or a contact pair fails with
    /// [Error::ConstraintFailure].
    pub fn constraint_jacobian_matrix(&self) -> Result<SystemMatrix, Error> {
        self.check_rigid_solve(false)?;
        let cols = self.state_layout()?.velocity_size();
        let rows = self.load_constraint_jacobians()?;
        let mut entries = Vec::new();
        for (i, row) in rows.iter().enumerate() {
            let mut terms = row.jacobian.clone();
            terms.sort_by_key(|&(j, _)| j);
            entries.extend(terms.into_iter().map(|(j, v)| (i, j, v)));
        }
        Ok(SystemMatrix {
            rows: rows.len(),
            cols,
            entries,
        })
    }

    /// One matrix of [Self::write_system_matrices].
    pub fn system_matrix(&self, kind: MatrixKind) -> Result<SystemMatrix, Error> {
        match kind {
            MatrixKind::Mass => self.mass_matrix(),
            MatrixKind::Stiffness => self.stiffness_matrix(),
            MatrixKind::Damping => self.damping_matrix(),
            MatrixKind::ConstraintJacobian => self.constraint_jacobian_matrix(),
        }
    }

    /// `ChSystem::WriteSystemMatrices`: the text of each file that the flags select (M, K, R, Cq in this order), as
    /// [SystemMatrix::stream_out] writes it; the caller stores it under `path` followed by [MatrixKind::suffix].
    /// Fails, writing nothing, when one selected matrix fails.
    pub fn write_system_matrices(
        &self,
        save: [bool; 4],
        one_indexed: bool,
    ) -> Result<[Option<String>; 4], Error> {
        let mut out: [Option<String>; 4] = Default::default();
        for ((slot, kind), selected) in out.iter_mut().zip(MatrixKind::ALL).zip(save) {
            if selected {
                *slot = Some(self.system_matrix(kind)?.stream_out(one_indexed));
            }
        }
        Ok(out)
    }
}

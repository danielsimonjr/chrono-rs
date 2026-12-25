//! Common interface of the industrial robot kinematics, `IndustrialKinematics`
//! (`src/chrono_models/robot/industrial/IndustrialKinematics.h`).
//!
//! The C++ base class holds a joint count and a verbosity flag. Only the
//! numerical solver prints with the flag set: one line for each failed stage.
//! [`IkWarning`] is that line as a value, and
//! [`NumericalArm::inverse_or_seed`](crate::numerical_arm::NumericalArm::inverse_or_seed)
//! returns the lines of a call.

/// `IndustrialKinematics`: a kinematic chain with a joint count and a verbosity flag.
pub trait IndustrialKinematics {
    /// `GetNumJoints`: 0 for a chain without coordinates.
    fn num_joints(&self) -> usize;

    /// The verbosity flag, false by default.
    fn verbose(&self) -> bool;

    /// `SetVerbose`: report the failed stages of an inverse solution.
    fn set_verbose(&mut self, verbose: bool);
}

/// Warning that `IndustrialKinematicsNdofNumerical::GetIK` prints in verbose mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IkWarning {
    /// The direct solution failed and substeps are off: the seed is returned.
    RevertToSeed,
    /// The direct solution failed: the substeps start.
    Fallback,
    /// A substep failed: the seed is returned.
    SubstepsFailed,
}

impl IkWarning {
    /// The C++ text without its `WARNING: ` prefix.
    pub fn message(self) -> &'static str {
        match self {
            IkWarning::RevertToSeed => {
                "max number of IK iterations reached, revert to initial solution"
            }
            IkWarning::Fallback => {
                "max number of IK iterations reached, fallback to substeps method"
            }
            IkWarning::SubstepsFailed => "failed IK substeps method, revert to initial solution",
        }
    }
}

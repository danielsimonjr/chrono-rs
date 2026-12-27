//! `ChSystem::Create` and the copy constructors of `ChSystemNSC` and `ChSystemSMC` (`Clone`).
use super::{
    contact_material::ContactMethod, implicit::ImplicitStepper, object::MAX_NAME, Nsc, Smc, System,
};
use crate::{joints::SolverSettings, math::Vec3};

impl System {
    /// `ChSystem::Create`: an empty system without gravity that solves its contacts with `method`, a new ChSystemNSC or
    /// ChSystemSMC with its default settings.
    pub fn create(method: ContactMethod) -> Self {
        let mut system = Self::new(Vec3::ZERO);
        if method == ContactMethod::Smc {
            system.set_smc(Some(Smc::default()));
        }
        system
    }

    /// `ChSystemNSC::Clone` and `ChSystemSMC::Clone`: a system without items that has the settings of this one. [Clone] gives
    /// a full copy instead.
    ///
    /// As in the copy constructor (ChSystem.cpp:102), `_copy` follows a name that is not empty, and the solver and the
    /// timestepper have the type of the original and their default settings. The contact container is new, with the default
    /// minimum bounce speed and without the callback of [Self::register_add_contact_callback], and so are the contact
    /// force algorithm of an SMC system and the collision timers. The gravity, the time, the sleeping, the thread counts,
    /// the recovery speed, the contact settings with [Self::contact_stiff], the compiled quirks, the write of the matrices
    /// with its step count, the clock and the custom collision callbacks stay. So does the material composition strategy,
    /// which the compiled copy leaves null, so that its first contact reads through a null pointer.
    /// The callback at the end of a step and the visualization callback do not. None if the name of the copy is longer than
    /// [MAX_NAME] bytes.
    pub fn empty_copy(&self) -> Option<Self> {
        let mut name = self.name.clone();
        if !name.is_empty() {
            name.push_str("_copy");
        }
        if name.len() > MAX_NAME {
            return None;
        }
        let mut copy = self.clone();
        copy.clear();
        copy.name = name;
        copy.implicit = ImplicitStepper::for_type(copy.timestepper);
        copy.solver_settings = SolverSettings {
            recovery_speed: self.solver_settings.recovery_speed,
            compiled_revolute_spherical: self.solver_settings.compiled_revolute_spherical,
            ..Default::default()
        };
        if let Some(nsc) = &mut copy.nsc {
            nsc.bounce_threshold = Nsc::default().bounce_threshold;
        }
        copy.smc_force = None;
        copy.register_add_contact_callback(None);
        copy.reset_collision_timers();
        copy.clear_timing();
        // The files of the last step are those of this system.
        copy.enable_solver_matrix_write(self.solver_matrix_write());
        copy.callbacks = Default::default();
        copy.visualization = None;
        copy.items.forget_end_of_step();
        Some(copy)
    }
}

// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Typed settings in initial ChSystemNSC and ChSystemSMC motor assembly documents.
use super::{
    AdmmArchive, ApgdArchive, BbArchive, ChronoPsorArchive, HhtArchive, Metadata, Object,
    PJacobiArchive, SystemArchive, MAX_BYTES,
};

/// The supported shared ChSystem solver types, including their archive IDs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SystemSolver {
    Admm(AdmmArchive),
    Apgd(ApgdArchive),
    Bb(BbArchive),
    PJacobi(PJacobiArchive),
    Psor(ChronoPsorArchive),
}

impl SystemSolver {
    pub(super) fn nested(record: &Object) -> Option<Self> {
        Self::from_json(&Object::archive_record([("solver", record.clone())]).to_archive()?)
    }

    /// Read a standalone shared solver record named `solver`.
    pub fn from_json(text: &str) -> Option<Self> {
        if text.len() > MAX_BYTES {
            return None;
        }
        let root = Object::parse_archive(text)?;
        Some(match root.object("solver")?.string("_type")? {
            "ChSolverADMM" => Self::Admm(AdmmArchive::from_json(text)?),
            "ChSolverAPGD" => Self::Apgd(ApgdArchive::from_json(text)?),
            "ChSolverBB" => Self::Bb(BbArchive::from_json(text)?),
            "ChSolverPJacobi" => Self::PJacobi(PJacobiArchive::from_json(text)?),
            "ChSolverPSOR" => Self::Psor(ChronoPsorArchive::from_json(text)?),
            _ => return None,
        })
    }

    /// Export a standalone record suitable for the corresponding solver reader.
    pub fn to_json(&self) -> Option<String> {
        match self {
            Self::Admm(s) => s.to_json(),
            Self::Apgd(s) => s.to_json(),
            Self::Bb(s) => s.to_json(),
            Self::PJacobi(s) => s.to_json(),
            Self::Psor(s) => s.to_json(),
        }
    }
}

/// Editable settings, independent of the more restricted [SystemArchive] simulator.
/// Chrono omits the timestepper from `ChSystem::ArchiveOut`, so an optional
/// shared HHT record lives alongside `sys`. Optional `solver_ref` and
/// `timestepper_ref` entries must refer to those exact objects.
///
/// C++ readers of non-PSOR solver pointers in this Chrono revision need
/// `CH_UPCASTING(ConcreteSolver, ChIterativeSolverVI)` as in archive-settings.sh.
#[derive(Clone, Debug)]
pub struct SystemSettingsArchive {
    root: Object,
    smc: Option<crate::physics::Smc>,
    solver: SystemSolver,
    timestepper: Option<HhtArchive>,
}

fn check_alias(root: &Object, key: &str, target: &Object) -> Option<()> {
    let id = target.id("_object_ID")?;
    if root.contains(key) && root.object(key)?.id("_reference_ID")? != id {
        return None;
    }
    Some(())
}

impl SystemSettingsArchive {
    /// Validate the initial motor assembly, concrete settings, version placement
    /// and identities across the entire document. Checkpoints are excluded.
    pub fn from_json(text: &str) -> Option<Self> {
        if text.len() > MAX_BYTES {
            return None;
        }
        let root = Object::parse_archive(text)?;
        if !root.only_keys(&["sys", "solver_ref", "timestepper", "timestepper_ref"]) {
            return None;
        }
        Metadata::checked(&root)?;
        let sys = root.object("sys")?;
        let record = sys.object("solver")?;
        check_alias(&root, "solver_ref", record)?;
        let solver = SystemSolver::nested(record)?;
        let timestepper = if root.contains("timestepper") || root.contains("timestepper_ref") {
            let record = root.object("timestepper")?;
            check_alias(&root, "timestepper_ref", record)?;
            Some(HhtArchive::from_json(
                &Object::archive_record([("timestepper", record.clone())]).to_archive()?,
            )?)
        } else {
            None
        };
        let model = SystemArchive::read_model(
            Object::archive_record([("sys", sys.clone())]),
            false,
            solver,
        )?;
        let settings = Self {
            root,
            smc: model.smc(),
            solver,
            timestepper,
        };
        settings.to_json()?;
        Some(settings)
    }

    /// Write the complete document, preserving pointer identities and aliases.
    pub fn to_json(&self) -> Option<String> {
        let json = self.root.to_archive()?;
        (json.len() <= MAX_BYTES).then_some(json)
    }

    /// Effective smooth contact law. NSC documents return None.
    pub fn smc(&self) -> Option<crate::physics::Smc> {
        self.smc
    }

    /// Edit a ChSystemSMC law without switching contact methods. Chrono
    /// does not archive a per-system effective radius override.
    pub fn set_smc(&mut self, settings: crate::physics::Smc) -> bool {
        if self.smc.is_none() {
            return false;
        }
        let mut root = self.root.clone();
        let Some(updated) = root
            .object_mut("sys")
            .and_then(|sys| super::smc::write(sys, settings))
            .and_then(|()| root.to_archive())
            .and_then(|text| Self::from_json(&text))
        else {
            return false;
        };
        *self = updated;
        true
    }

    pub fn solver(&self) -> SystemSolver {
        self.solver
    }

    pub fn timestepper(&self) -> Option<HhtArchive> {
        self.timestepper
    }

    /// Change the settings of the existing solver without changing its type or ID.
    pub fn set_solver(&mut self, solver: SystemSolver) -> bool {
        self.replace("solver", solver.to_json()).is_some()
    }

    /// Update an existing shared HHT record without changing its ID.
    pub fn set_timestepper(&mut self, timestepper: HhtArchive) -> bool {
        self.replace("timestepper", timestepper.to_json()).is_some()
    }

    fn replace(&mut self, name: &str, json: Option<String>) -> Option<()> {
        let replacement = Object::parse_archive(&json?)?;
        let record = replacement.object(name)?;
        let mut root = self.root.clone();
        let parent = if name == "solver" {
            root.object_mut("sys")?
        } else {
            &mut root
        };
        let old = parent.object(name)?;
        if old.string("_type")? != record.string("_type")?
            || old.id("_object_ID")? != record.id("_object_ID")?
        {
            return None;
        }
        parent.insert_object(name, record.clone());
        *self = Self::from_json(&root.to_archive()?)?;
        Some(())
    }
}

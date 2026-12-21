//! ChSystemSMC::ArchiveIn/Out, excluding collision models and materials.
use super::Object;
use crate::physics::{Smc, SmcAdhesion, SmcModel};

pub(super) const FIELDS: [&str; 6] = [
    "m_use_mat_props",
    "m_minSlipVelocity",
    "m_characteristicVelocity",
    "contact_model",
    "adhesion_model",
    "tangential_model",
];

pub(super) fn read(sys: &Object) -> Option<Smc> {
    let settings = Smc {
        model: match sys.string("contact_model")? {
            "Hooke" => SmcModel::Hooke,
            "Hertz" => SmcModel::Hertz,
            "PlainCoulomb" => SmcModel::PlainCoulomb,
            "Flores" => SmcModel::Flores,
            _ => return None,
        },
        use_material_properties: sys.boolean("m_use_mat_props")?,
        adhesion: match sys.string("adhesion_model")? {
            "Constant" => SmcAdhesion::Constant,
            "DMT" => SmcAdhesion::Dmt,
            "Perko" => SmcAdhesion::Perko,
            _ => return None,
        },
        one_step: match sys.string("tangential_model")? {
            "None" => false,
            // ChContactSMC falls back to OneStep for MultiStep.
            "OneStep" | "MultiStep" => true,
            _ => return None,
        },
        slip_threshold: sys.number("m_minSlipVelocity")?,
        impact_velocity: sys.number("m_characteristicVelocity")?,
        effective_radius: None,
    };
    settings.valid().then_some(settings)
}

pub(super) fn write(sys: &mut Object, s: Smc) -> Option<()> {
    if !s.valid() || s.effective_radius.is_some() {
        return None;
    }
    let contact = match s.model {
        SmcModel::Hooke => "Hooke",
        SmcModel::Hertz => "Hertz",
        SmcModel::PlainCoulomb => "PlainCoulomb",
        SmcModel::Flores => "Flores",
    };
    let adhesion = match s.adhesion {
        SmcAdhesion::Constant => "Constant",
        SmcAdhesion::Dmt => "DMT",
        SmcAdhesion::Perko => "Perko",
    };
    let tangential = match (s.one_step, sys.string("tangential_model")?) {
        (false, _) => "None",
        (true, "MultiStep") => "MultiStep",
        (true, _) => "OneStep",
    };
    sys.set_boolean("m_use_mat_props", s.use_material_properties)?;
    sys.set_number("m_minSlipVelocity", s.slip_threshold)?;
    sys.set_number("m_characteristicVelocity", s.impact_velocity)?;
    sys.insert_text("contact_model", contact);
    sys.insert_text("adhesion_model", adhesion);
    sys.insert_text("tangential_model", tangential);
    Some(())
}

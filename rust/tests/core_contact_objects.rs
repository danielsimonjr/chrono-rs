//! `NscContact`, `SmcContact` and `ContactContainer` against ChContactNSC, ChContactNSCrolling, ChContactSMC and the two
//! containers, and the contact hooks of a system in its steps. Reference: src/tests/rust/core-contact-objects.sh, which
//! writes rust/tests/core-contact-objects.csv and documents the columns of each kind of row.
use chrono_rs::{
    descriptor::SystemDescriptor,
    fea::contact::ContactError,
    geometry::Contact,
    math::{Frame, Quat, Vec3},
    multicore_contact::contacts::AddContactCallback,
    physics::{
        contact_material::{
            CompositeNsc, CompositeSmc, ContactMaterial, ContactMaterialNsc, ContactMaterialSmc,
            SurfaceFriction,
        },
        Body, CompiledQuirks, Composite, ContactCompliance, ContactContainer, ContactResistance,
        HertzMaterial, Hit, Nsc, NscContact, ReportedContact, Smc, SmcAdhesion, SmcContact,
        SmcMaterial, SmcModel, System,
    },
};

const TABLE: &str = include_str!("core-contact-objects.csv");

fn table(kind: usize) -> impl Iterator<Item = Vec<f64>> {
    TABLE.lines().filter_map(move |line| {
        let mut values = line.split(',').map(|x| x.parse::<f64>().unwrap());
        (values.next()? == kind as f64).then(|| values.collect())
    })
}

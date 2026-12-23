//! Variable tables of `FMU_ForceElementTire`, `FMU_Powertrain` and
//! `FMU_WheeledVehiclePtrain` (`src/chrono_vehicle/fmi/cosim`), in the order and
//! with the constructor values of the C++ components: the model description the
//! build writes. File parameters name files under [RESOURCES].
use super::driver::RESOURCES;
use crate::fmi3::{Causality as C, Exporter, Family, Initial, Value, Variability as V, Version};

fn text(e: &mut Exporter, name: &str, value: String, description: &str) -> Result<(), String> {
    e.add(
        name,
        Value::Text(value),
        "1",
        description,
        C::Parameter,
        V::Fixed,
        None,
    )
    .map(|_| ())
}

fn vector(
    e: &mut Exporter,
    name: &str,
    unit: &str,
    description: &str,
    c: C,
    v: V,
    i: Option<Initial>,
) -> Result<(), String> {
    e.add_family(
        &Family::Vector([0.; 3]),
        name,
        unit,
        "",
        description,
        c,
        v,
        i,
    )
}

/// `FMU_ForceElementTire`. The C++ leaves `terrain_height` and `terrain_mu`
/// uninitialized; they start at zero here.
pub fn force_element_tire() -> Result<Exporter, String> {
    let mut e = Exporter::new(Version::Fmi2, "FMU2cs_ForceElementTire", "", true, false);
    text(
        &mut e,
        "tire_JSON",
        format!("{RESOURCES}TMeasyTire.json"),
        "tire JSON",
    )?;
    e.add(
        "step_size",
        Value::Real(1e-3),
        "s",
        "integration step size",
        C::Parameter,
        V::Fixed,
        None,
    )?;
    text(&mut e, "out_path", ".".into(), "output directory")?;
    let (input, cont, exact) = (C::Input, V::Continuous, Some(Initial::Exact));
    vector(
        &mut e,
        "wheel_state.pos",
        "m",
        "wheel position",
        input,
        cont,
        None,
    )?;
    e.add_family(
        &Family::Quaternion([0.; 4]),
        "wheel_state.rot",
        "1",
        "",
        "wheel rotation",
        input,
        cont,
        None,
    )?;
    vector(
        &mut e,
        "wheel_state.lin_vel",
        "m/s",
        "wheel linear velocity",
        input,
        cont,
        None,
    )?;
    vector(
        &mut e,
        "wheel_state.ang_vel",
        "rad/s",
        "wheel angular velocity",
        input,
        cont,
        None,
    )?;
    vector(
        &mut e,
        "wheel_load.point",
        "m",
        "wheel load application point",
        C::Output,
        cont,
        exact,
    )?;
    vector(
        &mut e,
        "wheel_load.force",
        "N",
        "wheel load applied force",
        C::Output,
        cont,
        exact,
    )?;
    vector(
        &mut e,
        "wheel_load.moment",
        "Nm",
        "wheel load applied moment",
        C::Output,
        cont,
        exact,
    )?;
    vector(
        &mut e,
        "query_point",
        "m",
        "terrain query point",
        C::Output,
        cont,
        exact,
    )?;
    e.add(
        "terrain_height",
        Value::Real(0.),
        "m",
        "terrain height",
        input,
        cont,
        None,
    )?;
    vector(
        &mut e,
        "terrain_normal",
        "1",
        "terrain normal",
        input,
        cont,
        None,
    )?;
    e.add(
        "terrain_mu",
        Value::Real(0.),
        "1",
        "terrain friction coefficient",
        input,
        cont,
        None,
    )?;
    Ok(e)
}

/// `FMU_Powertrain`.
pub fn powertrain() -> Result<Exporter, String> {
    let mut e = Exporter::new(Version::Fmi2, "FMU2cs_Powertrain", "", true, false);
    text(
        &mut e,
        "engine_JSON",
        format!("{RESOURCES}EngineShafts.json"),
        "engine JSON",
    )?;
    text(
        &mut e,
        "transmission_JSON",
        format!("{RESOURCES}AutomaticTransmissionShafts.json"),
        "transmission JSON",
    )?;
    e.add(
        "step_size",
        Value::Real(1e-3),
        "s",
        "integration step size",
        C::Parameter,
        V::Fixed,
        None,
    )?;
    text(&mut e, "out_path", ".".into(), "output directory")?;
    let (input, out, cont, exact) = (C::Input, C::Output, V::Continuous, Some(Initial::Exact));
    e.add(
        "throttle",
        Value::Real(0.),
        "1",
        "throttle input",
        input,
        cont,
        None,
    )?;
    e.add(
        "clutch",
        Value::Real(0.),
        "1",
        "clutch input",
        input,
        cont,
        None,
    )?;
    e.add(
        "engine_reaction",
        Value::Real(0.),
        "Nm",
        "engine reaction torque",
        out,
        cont,
        exact,
    )?;
    e.add(
        "transmission_reaction",
        Value::Real(0.),
        "Nm",
        "transmission reaction torque",
        out,
        cont,
        exact,
    )?;
    e.add(
        "driveshaft_speed",
        Value::Real(0.),
        "rad/s",
        "driveshaft angular speed",
        input,
        cont,
        None,
    )?;
    e.add(
        "driveshaft_torque",
        Value::Real(0.),
        "Nm",
        "driveshaft motor torque",
        out,
        cont,
        exact,
    )?;
    Ok(e)
}

/// `FMU_WheeledVehiclePtrain`.
pub fn wheeled_vehicle_ptrain() -> Result<Exporter, String> {
    let mut e = Exporter::new(
        Version::Fmi2,
        "FMU2cs_WheeledVehiclePtrain",
        "",
        true,
        false,
    );
    text(&mut e, "data_path", RESOURCES.into(), "vehicle data path")?;
    text(
        &mut e,
        "vehicle_JSON",
        format!("{RESOURCES}Vehicle.json"),
        "vehicle JSON",
    )?;
    text(
        &mut e,
        "engine_JSON",
        format!("{RESOURCES}EngineShafts.json"),
        "engine JSON",
    )?;
    text(
        &mut e,
        "transmission_JSON",
        format!("{RESOURCES}AutomaticTransmissionShafts.json"),
        "transmission JSON",
    )?;
    let (param, fixed) = (C::Parameter, V::Fixed);
    e.add(
        "system_SMC",
        Value::Boolean(true),
        "1",
        "use SMC system",
        param,
        fixed,
        None,
    )?;
    vector(
        &mut e,
        "init_loc",
        "m",
        "initial location",
        param,
        fixed,
        None,
    )?;
    e.add(
        "init_yaw",
        Value::Real(0.),
        "rad",
        "initial location Z",
        param,
        fixed,
        None,
    )?;
    e.add_family(
        &Family::Vector([0., 0., -9.8]),
        "g_acc",
        "m/s2",
        "",
        "gravitational acceleration",
        param,
        fixed,
        None,
    )?;
    e.add(
        "step_size",
        Value::Real(1e-3),
        "s",
        "integration step size",
        param,
        fixed,
        None,
    )?;
    text(&mut e, "out_path", ".".into(), "output directory")?;
    e.add(
        "fps",
        Value::Real(60.),
        "1",
        "rendering frequency",
        param,
        fixed,
        None,
    )?;
    let (input, out, cont) = (C::Input, C::Output, V::Continuous);
    for (n, t) in [
        ("steering", "steering input"),
        ("throttle", "throttle input"),
        ("braking", "braking input"),
        ("clutch", "clutch input"),
    ] {
        e.add(n, Value::Real(0.), "1", t, input, cont, None)?;
    }
    e.add(
        "save_img",
        Value::Boolean(false),
        "1",
        "trigger saving images",
        input,
        V::Discrete,
        None,
    )?;
    let frame = Family::FrameMoving([0.; 3], [1., 0., 0., 0.], [0.; 3], [0.; 4]);
    e.add_family(
        &frame,
        "ref_frame",
        "m",
        "m/s",
        "reference frame",
        out,
        cont,
        None,
    )?;
    let exact = Some(Initial::Exact);
    for id in ["FL", "FR", "RL", "RR"] {
        let p = format!("wheel_{id}");
        vector(
            &mut e,
            &format!("{p}.point"),
            "m",
            &format!("{p} load application point"),
            input,
            cont,
            None,
        )?;
        vector(
            &mut e,
            &format!("{p}.force"),
            "N",
            &format!("{p} load applied force"),
            input,
            cont,
            None,
        )?;
        vector(
            &mut e,
            &format!("{p}.moment"),
            "Nm",
            &format!("{p} load applied moment"),
            input,
            cont,
            None,
        )?;
        vector(
            &mut e,
            &format!("{p}.pos"),
            "m",
            &format!("{p} position"),
            out,
            cont,
            None,
        )?;
        e.add_family(
            &Family::Quaternion([0.; 4]),
            &format!("{p}.rot"),
            "1",
            "",
            &format!("{p} rotation"),
            out,
            cont,
            None,
        )?;
        vector(
            &mut e,
            &format!("{p}.lin_vel"),
            "m/s",
            &format!("{p} linear velocity"),
            out,
            cont,
            exact,
        )?;
        vector(
            &mut e,
            &format!("{p}.ang_vel"),
            "rad/s",
            &format!("{p} angular velocity"),
            out,
            cont,
            exact,
        )?;
    }
    e.declare_dependencies("ref_frame", &["init_loc", "init_yaw"])?;
    for id in ["FL", "FR", "RL", "RR"] {
        for part in ["pos", "rot"] {
            e.declare_dependencies(&format!("wheel_{id}.{part}"), &["init_loc", "init_yaw"])?;
        }
    }
    Ok(e)
}

/// The table of a unit by its FMU model identifier.
pub fn table(model: &str) -> Option<Result<Exporter, String>> {
    Some(match model {
        "FMU2cs_ForceElementTire" => force_element_tire(),
        "FMU2cs_Powertrain" => powertrain(),
        "FMU2cs_WheeledVehiclePtrain" => wheeled_vehicle_ptrain(),
        _ => return None,
    })
}

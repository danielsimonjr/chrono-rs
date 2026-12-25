//! What the car vehicle classes of chrono_models/vehicle (`sedan::Sedan_Vehicle`, `bmw::BMW_E90_Vehicle`,
//! `artcar::ARTcar_Vehicle`, `gclass::G500_Vehicle`, `gator::Gator_Vehicle`, `citybus::CityBus_Vehicle`,
//! `jeep::Cherokee_Vehicle`, `hmmwv::HMMWV_VehicleFull`) report from their descriptions.
use crate::{math::Vec3, wheeled::ModelVehicleSpec};

/// The suspension hardpoints of one axle by name.
pub type Hardpoints = Vec<(&'static str, Vec3)>;

/// Reference points in inches that `HMMWV_VehicleFull::LogHardpointLocations` adds to the front and rear hardpoints.
const HMMWV_REFERENCE: [Vec3; 2] = [Vec3::new(-37.78, 0., 30.77), Vec3::new(-170.77, 0., 30.77)];

/// The vehicle class `class` as [crate::wheeled::WheeledVehicle::install_model] takes it, read from its description.
/// None for another class or a vehicle that is not a two-axle vehicle with one steering.
pub fn vehicle_spec(class: &str) -> Option<ModelVehicleSpec> {
    let files = super::input_files(class)?;
    let parts = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
    ModelVehicleSpec::from_json(&super::json(class)?, &parts)
}

/// `LogHardpointLocations` of the vehicle class `class`: the left hardpoints of the front and of the rear suspension in
/// the suspension frame, in metres; for `HMMWV_VehicleFull` in inches from the reference points of that class. An axle
/// is None when its suspension class has no hardpoint log (the rear axle of `Gator_Vehicle` is a rigid suspension).
///
/// Several classes cast an axle to the suspension class of another one before they print it (`Sedan_Vehicle.cpp:165`,
/// `BMW_E90_Vehicle.cpp:190`, `G500_Vehicle.cpp:173`, `Gator_Vehicle.cpp:161`, `CityBus_Vehicle.cpp:169`), which is
/// undefined; this reads each axle through its own template. See
/// [crate::wheeled::SuspensionSpec::hardpoint_locations] for the names. None for a class without a two-axle vehicle.
pub fn hardpoint_locations(class: &str) -> Option<[Option<Hardpoints>; 2]> {
    let spec = vehicle_spec(class)?;
    let inches = class.starts_with("HMMWV_VehicleFull");
    let points = |axle: usize| {
        let reference = if inches {
            HMMWV_REFERENCE[axle]
        } else {
            Vec3::ZERO
        };
        spec.axles[axle]
            .suspension
            .hardpoint_locations(reference, inches)
    };
    Some([points(0), points(1)])
}

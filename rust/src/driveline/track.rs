//! Tracked vehicle steering following ChTrackDrivelineBDS and ChSimpleTrackDriveline.
//! Axle shafts use negative speed for forward sprocket rotation.
use super::{Parameters, ShaftDriveline};
use crate::{coupled::Couplings, math::Vec3, physics::System, shaft::checkpoint::Train};

mod ancf;
mod assembly;
mod band;
mod collision;
mod components;
mod contact;
mod damper;
mod description;
mod double_pin;
mod drive;
mod idler;
mod inertia;
mod json;
mod materials;
mod record;
mod rig_dynamics;
mod shoe;
mod simple;
mod single_pin;
mod sprocket;
mod sprocket_mesh;
mod test_rig;
mod visual;
mod wheel;
pub use ancf::{
    AncfBelt, AncfConnection, AncfContact, AncfElementType, AncfLayers, AncfMaterial, AncfMotion,
    AncfWeb, BeltShape, MAX_ANCF_ELEMENTS, MAX_BELT_NODES,
};
pub use assembly::{PinLink, ShockLink, TensionerLink, TrackAssembly};
pub use band::{
    BandBox, BandContacts, BandFeature, BandHit, BandLayout, BandShoe, BandSpec, BandWeb,
    BandWheel, BendingSpring, ToothArc, ToothArcs,
};
pub use collision::connect_sprockets;
pub(crate) use collision::connect_sprockets_with_quirks;
pub use components::{
    m113_components, AxialLoad, M113Components, M113Idler, M113Side, M113Suspension, M113Travel,
};
pub use contact::{
    custom_contact_forces, flag, part_tag, step_with_custom_contact, BodyForce, Collision,
    ContactBody, ContactSegment, MonitoredPart, PartContact, ReportedContact,
    TrackCollisionManager, TrackContactManager, TrackCustomContact, TrackParts,
};
pub use damper::{ArmPose, DamperLoads, DamperSuspension, RateLaw, Shock, SuspensionForce};
pub use description::{
    BodyKind, BushingData, ChainKind, PartRef, PlacedBody, ShoeRef, SuspensionParts, SuspensionRef,
    TrackAssemblyDescription, TrackAssemblyParts, TrackBrake, TrackDriveline,
    TrackedVehicleDescription, TrackedVehicleParts,
};
pub use double_pin::{
    DoublePinBodies, DoublePinFeature, DoublePinFrames, DoublePinHit, DoublePinJoint,
    DoublePinLayout, DoublePinPins, DoublePinShoe, DoublePinSpec, DoublePinSprocket,
    DoublePinTopology,
};
pub use drive::{
    M113Bds, M113BdsControls, M113Carrier, M113Chassis, M113Clutch, M113Controls, M113Drive,
    M113Driver, M113Powertrain, M113Track, M113TrackPair, M113Wheel, M113WheelMounts, ShoeLoad,
    ShoeState, TrackBelt, TrackState,
};
pub use idler::{CarrierPose, Idler, Tensioner};
pub use inertia::PartInertia;
pub use materials::TrackMaterials;
pub(crate) use materials::{material_data, set_body_material};
pub use rig_dynamics::{RigDynamics, VEHICLE_BB_ITERATIONS};
pub use shoe::{DoublePinShoeSpec, ShapeKind, ShoeContact, ShoeShape, SinglePinShoe, TrackShoe};
pub use simple::{brake_inputs, simple_split};
pub use single_pin::{
    m113_sprocket_contacts, m113_sprocket_profile, SinglePinContacts, SinglePinLayout,
    SinglePinSpec, SprocketHit, SprocketTooth,
};
pub use sprocket::{SprocketProfile, TrackSprocket};
pub use sprocket_mesh::MAX_GEAR_POINTS;
pub use test_rig::{
    RigCommand, RigInputs, TestRigDataDriver, TestRigInteractiveDriver, TestRigRoadDriver,
    TrackRigPlot, TrackTestRig, MAX_TABLE_NUMBERS,
};
pub use visual::{Rgb, TrackVisuals, VisualLink, VisualPart, VisualSelection, VisualShape};
pub use wheel::{TrackWheel, WheelCylinder, WheelPose};

/// Read the differential torque bias for [simple_split] from a Chrono
/// SimpleTrackDriveline description.
pub fn simple_bias(text: &str) -> Option<f64> {
    let fields = crate::vehicle_json::Object::parse(text)?;
    if fields.part()? != ("TrackDriveline", "SimpleTrackDriveline") {
        return None;
    }
    let bias = fields.number("Differential Max Bias")?;
    (bias >= 1.).then_some(bias)
}

/// Brake differential steering parameters. The default is the M113.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackSpec {
    /// Longitudinal driveshaft inertia in kg·m².
    pub drive_inertia: f64,
    /// Differential box inertia in kg·m².
    pub box_inertia: f64,
    /// Positive conical gear ratio. Installation supplies the axle sign.
    pub ratio: f64,
    /// Maximum torque transferred by the locking clutch, in N·m.
    pub lock_limit: f64,
}

impl Default for TrackSpec {
    fn default() -> Self {
        Self {
            drive_inertia: 0.5,
            box_inertia: 0.6,
            ratio: 0.5,
            lock_limit: 100.,
        }
    }
}

impl TrackSpec {
    pub fn valid(self) -> bool {
        [self.drive_inertia, self.box_inertia, self.ratio]
            .iter()
            .all(|&v| v.is_finite() && v > 0.)
            && self.lock_limit.is_finite()
            && self.lock_limit >= 0.
    }

    /// Connect the chassis and two sprocket shafts (left, right). The
    /// differential starts unlocked. Install the track brakes separately
    /// with [crate::brake::BrakeSpec::install] and apply [brake_inputs].
    pub fn install(
        self,
        world: &System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        axles: [usize; 2],
    ) -> Option<ShaftDriveline> {
        let directions = [Vec3::X, Vec3::Y];
        self.install_along(world, train, couplings, chassis, axles, directions)
    }

    /// [Self::install] with `SetMotorBlockDirection` and `SetAxleDirection`: the
    /// directions of the driveshaft and of the axles, unit vectors in the chassis
    /// frame (`[X, Y]` for a longitudinal engine, `[Y, Y]` for a transversal one),
    /// about which the bevel gear passes its reaction to the chassis. `None`, with
    /// the systems unchanged, for a direction that is not a unit vector.
    pub fn install_along(
        self,
        world: &System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        axles: [usize; 2],
        directions: [Vec3; 2],
    ) -> Option<ShaftDriveline> {
        if !self.valid() || !unit_directions(&directions) {
            return None;
        }
        let [motor_axis, axle_axis] = directions;
        ShaftDriveline::assemble(
            world,
            train,
            couplings,
            chassis,
            &axles,
            Parameters {
                shaft_inertia: self.drive_inertia,
                box_inertias: [self.box_inertia; 4],
                ratios: [-self.ratio; 4],
                axle_limit: self.lock_limit,
                center_limit: 0.,
                motor_axis,
                axle_axis,
                ..super::WHEELED
            },
        )
    }
}

impl ShaftDriveline {
    /// `ChTrackDrivelineBDS::Disconnect` of a driveline that [TrackSpec::install] built:
    /// disable the differential, so that the sprockets turn free of the driveshaft. This
    /// leaves the locking clutch between the two sprockets;
    /// [crate::vehicle_models::tracked_sync::TrackedDrive::disconnect_driveline] disables it. `None`, with the train
    /// unchanged, for IDs that do not match it or a second call.
    pub fn disconnect_sprockets(&self, train: &mut Train) -> Option<()> {
        let &[differential] = self.differentials.as_slice() else {
            return None;
        };
        let mut trial = train.clone();
        super::control::disable_planetary(&mut trial, differential)?;
        *train = trial;
        Some(())
    }
}

/// Unit vectors, as SetMotorBlockDirection and SetAxleDirection take them.
pub(crate) fn unit_directions(directions: &[Vec3; 2]) -> bool {
    directions.iter().all(|d| (d.norm() - 1.).abs() <= 1e-9)
}

/// Left and right differential contributions in N·m. Chrono's
/// GetSprocketTorque excludes the locking clutch and both service brakes.
/// Use [ShaftDriveline::spindle_torques] to include the locking clutch.
pub fn sprocket_torques(train: &Train, differential: usize) -> Option<[f64; 2]> {
    let link = *train.links.get(differential)?;
    let (shafts, ratios) = link.planetary_parts()?;
    if ratios != [-2., 1., 1.] || shafts.iter().any(|&id| id >= train.shafts.len()) {
        return None;
    }
    let [_, left, right] = link.planetary_torques(*train.reactions.get(differential)?)?;
    Some([-left, -right])
}

#[cfg(test)]
mod tests {
    #[test]
    fn m113_simple_driveline_bias() {
        for json in [
            include_str!("../../../data/vehicle/M113/driveline/M113_SimpleTrackDriveline.json"),
            include_str!("../../../data/vehicle/M113_RS/driveline/M113_SimpleTrackDriveline.json"),
        ] {
            assert_eq!(super::simple_bias(json), Some(1.));
            assert_eq!(super::simple_bias(&json.replace("1.0", "0.9")), None);
            assert_eq!(
                super::simple_bias(&json.replace("SimpleTrackDriveline", "TrackDrivelineBDS")),
                None
            );
        }
    }
}

//! The two constructor paths share the node's solver, contact and stepping code.
use super::*;
use crate::driveline::track::{TrackMaterials, TrackedVehicleParts};
use crate::powertrain::{ConfiguredPowertrain, ShaftPowertrainSpec};
use crate::vehicle_cosim::tracked_vehicle::InitialTrackedVehicle;
use crate::vehicle_models::tracked_model::{TrackedParts, TrackedPlacement};
use crate::vehicle_models::tracked_sync::MixedTrackedPowertrain;

#[derive(Clone, Debug)]
pub(super) enum Source {
    Model(TrackedModel),
    Files(Arc<VehicleFiles>),
}

#[derive(Debug)]
pub(super) struct VehicleFiles {
    parts: TrackedVehicleParts,
    materials: [TrackMaterials; 2],
    power: [String; 2],
    pub(super) compiled_quirks: bool,
}

impl SteppedTrackedVehicle {
    /// The three-file constructor of ChVehicleCosimTrackedVehicleNode. The
    /// arguments are the JSON texts. Resolve referenced parts relative to
    /// the vehicle data directory. Both tracks must use the same pin topology.
    /// Double-pin shoes with separate connectors require bushings on both tracks.
    pub fn from_files(
        vehicle_json: &str,
        engine_json: &str,
        transmission_json: &str,
        mut read: impl FnMut(&str) -> Option<String>,
        compiled_quirks: bool,
    ) -> Result<Self, CosimError> {
        let vehicle = InitialTrackedVehicle::from_files(vehicle_json, &mut read)?;
        let parts = vehicle.parts();
        let supported = match [&parts.tracks[0].shoe, &parts.tracks[1].shoe] {
            [TrackShoe::SinglePin(_), TrackShoe::SinglePin(_)] => true,
            [TrackShoe::DoublePin(left), TrackShoe::DoublePin(right)] => {
                left.shoe.topology == right.shoe.topology
                    && parts.tracks.iter().all(|track| {
                        left.shoe
                            .joints(track.description.shoes.bushing.is_some(), 0)
                            .is_some()
                    })
            }
            _ => false,
        };
        if !supported {
            return Err(CosimError::Invalid("unsupported or mismatched track shoes"));
        }
        if ShaftPowertrainSpec::from_json(engine_json, transmission_json).is_none()
            && ConfiguredPowertrain::from_json(engine_json, transmission_json).is_none()
            && !MixedTrackedPowertrain::accepts(engine_json, transmission_json)
        {
            return Err(CosimError::Invalid("unsupported tracked powertrain"));
        }
        let mut materials = |side: usize| {
            parts.tracks[side]
                .description
                .contact_materials(&mut read)
                .ok_or(CosimError::Invalid("tracked contact materials"))
        };
        let source = Source::Files(Arc::new(VehicleFiles {
            parts: parts.clone(),
            materials: [materials(0)?, materials(1)?],
            power: [engine_json.to_owned(), transmission_json.to_owned()],
            compiled_quirks,
        }));
        Ok(Self {
            source,
            geometry: vehicle.shoe_geometry(),
            shoe_mass: vehicle.shoe_mass(),
            addendum_radius: vehicle.sprocket_addendum_radius(),
            systems: None,
            unsynchronized: None,
            wheel_contacts: None,
            fixed: false,
            box_cylinder_faces: false,
            time: 0.,
        })
    }
}

impl Source {
    pub(super) fn rigid_single_pin(&self) -> Option<bool> {
        let model;
        let parts = match self {
            Self::Model(source) => {
                model = source.vehicle_parts().ok()?;
                &model
            }
            Self::Files(files) => &files.parts,
        };
        Some(parts.tracks.iter().all(|t| {
            matches!(t.shoe, TrackShoe::SinglePin(_))
                && t.rollers.is_empty()
                && t.description.shoes.bushing.is_none()
                && t.suspensions
                    .iter()
                    .all(|r| r.suspension.arm_bushing.is_none())
        }))
    }

    pub(super) fn install(
        &self,
        pose: Frame,
        world: &mut System,
        train: &mut Train,
        links: &mut Couplings,
    ) -> Option<(TrackedDrive, [TrackMaterials; 2])> {
        match self {
            Self::Model(model) => {
                let mut model = model.clone();
                if !model.set_init_position(pose) {
                    return None;
                }
                let drive = TrackedDrive::install(&model, world, train, links).ok()?;
                Some((
                    drive,
                    [model.contact_materials(0)?, model.contact_materials(1)?],
                ))
            }
            Self::Files(files) => {
                let placement = TrackedPlacement {
                    position: pose,
                    materials: Some(files.materials.clone()),
                    compiled_quirks: files.compiled_quirks,
                    ..TrackedPlacement::default()
                };
                let drive = TrackedDrive::install_parts(
                    (TrackedParts::of_files(&files.parts), files.parts.clone()),
                    placement,
                    Some([&files.power[0], &files.power[1]]),
                    [Vec3::X, Vec3::Y],
                    (world, train, links),
                )
                .ok()?;
                Some((drive, files.materials.clone()))
            }
        }
    }
}

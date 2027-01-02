//! Internal shoe contacts. Terrain loads and analytical sprocket contacts are separate.
use crate::{
    collision::{CollisionModel, CollisionShape, ModelDefaults},
    driveline::track::{ShapeKind, TrackMaterials, TrackShoe, TrackWheel},
    math::{Frame, Quat},
    physics::{contact_material::ContactMethod, System},
    utils::body_geometry::axis_rotation,
    vehicle_core::collision_family::{IDLER, ROLLER, SHOE, TRACK_WHEEL},
    vehicle_models::tracked_model::InstalledTracked,
};

/// Install the collision shapes of ChDoubleTrackWheel, ChSingleTrackWheel and single-pin or double-pin shoes.
/// Only wheel-to-shoe pairs participate in this collision pass.
pub(super) fn install(
    world: &mut System,
    installed: &InstalledTracked,
    materials: &[TrackMaterials; 2],
) -> Option<()> {
    let defaults = ModelDefaults::for_system(ContactMethod::Smc);
    for ((ids, parts), mat) in installed
        .tracks
        .iter()
        .zip(&installed.vehicle.tracks)
        .zip(materials)
    {
        let mut wheel = |id, family: u8, wheel: &TrackWheel| {
            let mut model = defaults.model();
            for c in wheel.local_cylinders()? {
                let shape = CollisionShape::cylinder(None, c.radius, c.height)?;
                model.add_shape(shape, c.frame).then_some(())?;
            }
            model.set_family(family.into()).then_some(())?;
            model.set_family_mask(1 << SHOE).then_some(())?;
            let body = world.body_mut(id)?;
            body.collide = true;
            body.set_collision_model(&model).then_some(())
        };
        for (&id, suspension) in ids.road_wheels.iter().zip(&parts.suspensions) {
            wheel(id, TRACK_WHEEL, &suspension.wheel)?;
        }
        wheel(ids.idler_wheel, IDLER, &parts.idler_wheel)?;
        for (&id, roller) in ids.rollers.iter().zip(&parts.rollers) {
            wheel(id, ROLLER, roller)?;
        }
        let mut model = defaults.model();
        let mut install_shoes = |mut model: CollisionModel, bodies: &[usize]| -> Option<()> {
            model.set_family(SHOE.into()).then_some(())?;
            model
                .set_family_mask((1 << TRACK_WHEEL) | (1 << ROLLER) | (1 << IDLER))
                .then_some(())?;
            for &id in bodies {
                let body = world.body_mut(id)?;
                body.collide = true;
                body.set_collision_model_with_materials(&model)
                    .then_some(())?;
            }
            Some(())
        };
        if let TrackShoe::Band(band) = &parts.shoe {
            // AddShoeContact adds guide, body and pad. AddWebContact gives the web
            // segments the body material of the tread.
            let boxes = band.contact_boxes();
            if mat.shoe.len() != boxes.len() {
                return None;
            }
            for (b, m) in boxes.iter().zip(&mat.shoe) {
                let material = m.create_material(ContactMethod::Smc)?;
                let shape = CollisionShape::cuboid(Some(material), b.size)?;
                model
                    .add_shape(shape, Frame::new(b.center, Quat::IDENTITY))
                    .then_some(())?;
            }
            let mut web = defaults.model();
            let b = band.web_contact_box();
            let material = mat.shoe[1].create_material(ContactMethod::Smc)?;
            let shape = CollisionShape::cuboid(Some(material), b.size)?;
            web.add_shape(shape, Frame::new(b.center, Quat::IDENTITY))
                .then_some(())?;
            let segments = ids.connectors.iter().flatten().copied().collect::<Vec<_>>();
            install_shoes(web, &segments)?;
        } else {
            let shapes = &parts.shoe.contact()?.shapes;
            if shapes.len() != mat.shoe.len() {
                return None;
            }
            for (s, material) in shapes.iter().zip(&mat.shoe) {
                let material = Some(material.create_material(ContactMethod::Smc)?);
                let (shape, center, rotation) = match s.kind {
                    ShapeKind::Box {
                        center,
                        rotation,
                        size,
                    } => (CollisionShape::cuboid(material, size)?, center, rotation),
                    ShapeKind::Sphere { center, radius } => (
                        CollisionShape::sphere(material, radius)?,
                        center,
                        Quat::IDENTITY,
                    ),
                    ShapeKind::Cylinder {
                        center,
                        axis,
                        radius,
                        length,
                    } => (
                        CollisionShape::cylinder(material, radius, length)?,
                        center,
                        axis_rotation(axis)?,
                    ),
                    ShapeKind::Hull { .. } | ShapeKind::Mesh { .. } => return None,
                };
                model
                    .add_shape(shape, Frame::new(center, rotation))
                    .then_some(())?;
            }
        }
        install_shoes(model, &ids.shoes)?;
    }
    Some(())
}

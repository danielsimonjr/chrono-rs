//! What the tracked part classes of the M113 and Marder models give besides
//! the numbers of their templates (`m113::M113_IdlerWheelLeft`,
//! `marder::Marder_SprocketSinglePinRight`, `m113::M113_TrackShoeBandBushing`,
//! ...): the side of a track wheel (`GetVehicleSide`), the mesh file of a
//! sprocket, a track wheel or a band shoe (`GetMeshFile`), the guide pin type
//! of a shoe (`GetType`), the name of the tooth meshes of a band tread
//! (`GetTreadVisualizationMeshName`), the arm bushing of `M113_Suspension`
//! (`getArmBushingData`) and the shapes that `AddVisualizationAssets` adds.
//!
//! The values come from the compiled classes (`src/tests/rust/models-tracked-visual.sh`)
//! as rows of `tracked-visual.tsv` under the description of the class: the key
//! "Visualization|Mesh" of the C++ JSON templates, and the port keys "Vehicle
//! Side", "Guide Pin Type", "Tread Visualization Mesh Name" and "Arm Bushing
//! Data". The shapes of `VisualizationType::PRIMITIVES` are those of the
//! templates ([TrackWheel::visual_shapes], [TrackSprocket::visual_shapes],
//! [BandShoe::visual_shapes]); with `VisualizationType::MESH` a model class adds
//! one triangle mesh, read from its file without normals and texture
//! coordinates (`CreateFromWavefrontFile(file, false, false)`, where the JSON
//! templates read both), and named after the file stem. The mesh file stays
//! with the caller, who reads it (for example with
//! [crate::surface::ObjReport]); paths are relative to the vehicle data
//! directory (`data/vehicle`).
use super::{rows, Row};
use crate::{
    driveline::track::{BandShoe, BushingData, TrackSprocket, TrackWheel, VisualShape},
    mbs_yaml::utils::VisualizationType,
    wheel::Side,
};

/// `GuidePinType` of ChSubsysDefs.h: where the guide pin of a track shoe sits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GuidePinType {
    /// `CENTRAL_PIN`: one guide pin in the middle, between the two rims of a
    /// double track wheel.
    CentralPin,
    /// `LATERAL_PIN`: two guide pins, on the sides of a single track wheel.
    LateralPin,
}

/// One visualization shape of a part body.
#[derive(Clone, Debug, PartialEq)]
pub enum ModelShape {
    /// A shape of the template, with its name (the tooth meshes of a band
    /// tread are named; other shapes have an empty name).
    Primitive { shape: VisualShape, name: String },
    /// The triangle mesh of a file, relative to the vehicle data directory,
    /// named after the file stem.
    MeshFile { file: String, name: String },
    /// The mesh of both gears of a sprocket that `ChSprocket::CreateVisualizationMesh`
    /// builds from the tooth profile, with the ring radius, the gear width and
    /// the point spacing on the profile in m, named after the stem of the mesh
    /// file that the class names but does not read.
    GearMesh {
        radius: f64,
        width: f64,
        delta: f64,
        name: String,
    },
}

fn row(class: &str, path: &str) -> Option<Row<'static>> {
    rows().find(|r| r.class == class && r.path == path)
}

fn text(class: &str, path: &str) -> Option<&'static str> {
    row(class, path).filter(|r| r.kind == b's').map(|r| r.value)
}

/// `GetVehicleSide` of a track wheel class (`M113_IdlerWheelLeft`,
/// `Marder_SupportRollerRight`, ...); `None` for other names.
pub fn vehicle_side(class: &str) -> Option<Side> {
    match text(class, "Vehicle Side")? {
        "LEFT" => Some(Side::Left),
        "RIGHT" => Some(Side::Right),
        _ => None,
    }
}

/// `GetMeshFile` of a sprocket or track wheel class, and the mesh file of
/// `M113_TrackShoeBandBushing`, relative to the vehicle data directory;
/// `None` for a class without one.
pub fn mesh_file(class: &str) -> Option<&'static str> {
    text(class, "Visualization|Mesh")
}

/// `GetType` of a track shoe class (`M113_TrackShoeSinglePin`, ...); `None`
/// for other names.
pub fn guide_pin_type(class: &str) -> Option<GuidePinType> {
    match text(class, "Guide Pin Type")? {
        "CENTRAL_PIN" => Some(GuidePinType::CentralPin),
        "LATERAL_PIN" => Some(GuidePinType::LateralPin),
        _ => None,
    }
}

/// `GetTreadVisualizationMeshName` of a band shoe class: the name of the two
/// tooth meshes of the tread; `None` for other names.
pub fn tread_mesh_name(class: &str) -> Option<&'static str> {
    text(class, "Tread Visualization Mesh Name")
}

/// `getArmBushingData` of `M113_Suspension` built with `use_bushings`: no
/// bushing without it (the arm turns on a revolute joint), else the linear and
/// rotational stiffness and damping of the bushing in place of the revolute
/// joint, without coefficients of the free rotation. `None` for a class without
/// arm bushing data (the Marder suspension has none).
pub fn arm_bushing_data(class: &str, use_bushings: bool) -> Option<Option<BushingData>> {
    let number = |key: &str| {
        let r = row(class, &format!("Arm Bushing Data|{key}"))?;
        (r.kind == b'n')
            .then(|| r.value.parse::<f64>().ok())
            .flatten()
    };
    let data = BushingData {
        linear: [number("Stiffness Linear")?, number("Damping Linear")?],
        rotational: [
            number("Stiffness Rotational")?,
            number("Damping Rotational")?,
        ],
        dof: None,
    };
    data.valid().then_some(use_bushings.then_some(data))
}

fn primitives(shapes: impl IntoIterator<Item = VisualShape>, name: &str) -> Vec<ModelShape> {
    shapes
        .into_iter()
        .map(|shape| ModelShape::Primitive {
            name: match shape {
                VisualShape::Mesh { .. } => name.to_owned(),
                _ => String::new(),
            },
            shape,
        })
        .collect()
}

/// The shapes that `AddVisualizationAssets(vis)` of a sprocket, track wheel or
/// band shoe class adds, per body of the part: the gear of a sprocket, the
/// wheel, or the tread of a band shoe and then each of its web segments.
/// `NONE` adds nothing. `MESH` adds the mesh of [mesh_file] to the gear, the
/// wheel or the tread, and nothing to the web segments. `PRIMITIVES` and
/// `COLLISION` add the shapes of the template. `None` for another class or a
/// description that its template reader refuses.
///
/// `M113_SprocketDoublePinLeft` and `Right` name `M113/meshes/Sprocket2_L.obj`
/// and `_R.obj`, and the Marder sprockets `Marder/Sprocket_L.obj` and `_R.obj`,
/// which `data/vehicle` does not hold; their `MESH` shape is the
/// [ModelShape::GearMesh] that they build in place of reading the file.
pub fn part_visuals(class: &str, vis: VisualizationType) -> Option<Vec<Vec<ModelShape>>> {
    let json = super::json(class)?;
    let template = text(class, "Template")?;
    let mesh = || -> Option<ModelShape> {
        let file = mesh_file(class)?;
        let stem = file.rsplit('/').next()?;
        let name = stem.rsplit_once('.').map_or(stem, |(s, _)| s).to_owned();
        Some(match row(class, "Visualization|Gear Mesh") {
            Some(r) => {
                let v: Vec<f64> = r
                    .value
                    .split(',')
                    .map(|x| x.parse().ok())
                    .collect::<Option<_>>()?;
                let [radius, width, delta] = v[..] else {
                    return None;
                };
                ModelShape::GearMesh {
                    radius,
                    width,
                    delta,
                    name,
                }
            }
            None => ModelShape::MeshFile {
                file: file.to_owned(),
                name,
            },
        })
    };
    let (main, webs) = match template {
        "DoubleTrackWheel" => (
            primitives(TrackWheel::from_json(&json)?.visual_shapes(), ""),
            Vec::new(),
        ),
        "SprocketSinglePin" | "SprocketDoublePin" | "SprocketBand" => (
            primitives(TrackSprocket::from_json(&json)?.visual_shapes(), ""),
            Vec::new(),
        ),
        "TrackShoeBandBushing" | "TrackShoeBandANCF" => {
            let shoe = BandShoe::from_json(&json)?;
            let web = primitives(shoe.web_visual_shapes(), "");
            // The mesh of an ANCF web belongs to the track assembly (AncfBelt::visual_shapes).
            let webs = if shoe.ancf().is_some() {
                0
            } else {
                shoe.web_segments()
            };
            (
                primitives(shoe.visual_shapes()?, tread_mesh_name(class)?),
                vec![web; webs],
            )
        }
        _ => return None,
    };
    Some(match vis {
        VisualizationType::None => vec![Vec::new(); 1 + webs.len()],
        VisualizationType::Mesh => {
            let mut out = vec![vec![mesh()?]];
            out.resize(1 + webs.len(), Vec::new());
            out
        }
        VisualizationType::Primitives | VisualizationType::Collision => {
            let mut out = vec![main];
            out.extend(webs);
            out
        }
    })
}

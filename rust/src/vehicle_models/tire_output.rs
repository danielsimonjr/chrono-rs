//! Visualization output of the tire classes of chrono_models/vehicle
//! (`duro::Duro_TMeasyTire`, `kraz::Kraz_tractor_Tire`, `uaz::UAZBUS_Pac02Tire`,
//! ...): `GetVisualizationWidth`, `AddVisualizationAssets` and
//! `RemoveVisualizationAssets`.
//!
//! The mesh files, the visualization width where it is not the tire width and
//! the contact mesh of a rigid tire built with `use_mesh` are keys of the class
//! descriptions (`trucks-visual.tsv`, written by
//! `src/tests/rust/models-tire-output.sh`). [TireVisual] and
//! [crate::wheel::SpindleVisual] draw them; [super::plots] gives the plot files.
//! Lengths are in m.
use crate::wheel::TireVisual;

/// The object that a rigid tire keeps for its `use_mesh` option.
const OPTIONAL_MESH: &str = "\"Optional Contact Mesh\":";

/// The description of the rigid tire class `class` constructed with `use_mesh`:
/// [super::json] with the contact mesh in the "Contact Mesh" object of the
/// `RigidTire` template. None for a class without a contact mesh.
pub fn mesh_tire_json(class: &str) -> Option<String> {
    let text = super::json(class)?;
    text.contains(OPTIONAL_MESH)
        .then(|| text.replace(OPTIONAL_MESH, "\"Contact Mesh\":"))
}

/// The visualization data of the tire class `class`. `use_mesh` is the
/// argument of the rigid tire constructors: the tire then collides through a
/// mesh, which `VisualizationType::COLLISION` shows. The mesh is named, not
/// read. None for a class that is not a tire of the tables, and for
/// `use_mesh` with a class whose description holds no contact mesh.
pub fn tire_visual(class: &str, use_mesh: bool) -> Option<TireVisual> {
    let text = if use_mesh {
        mesh_tire_json(class)?
    } else {
        super::json(class)?
    };
    TireVisual::from_json_with(&text, |file| super::tir(file).map(str::to_owned))
}

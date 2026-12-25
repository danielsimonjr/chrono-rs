//! Visualization and plot output of the tire classes of chrono_models/vehicle
//! (`duro::Duro_TMeasyTire`, `kraz::Kraz_tractor_Tire`, `uaz::UAZBUS_Pac02Tire`,
//! ...): `GetVisualizationWidth`, `AddVisualizationAssets`,
//! `RemoveVisualizationAssets` and `GenerateCharacteristicPlots`.
//!
//! The mesh files, the visualization width where it is not the tire width, the
//! contact mesh of a rigid tire built with `use_mesh` and the plot file names
//! are keys of the class descriptions (`trucks-visual.tsv`, written by
//! `src/tests/rust/models-tire-output.sh`). [TireVisual] and
//! [crate::wheel::SpindleVisual] draw them and the `plot_script` of the tire
//! model writes the plots. Lengths are in m.
use crate::{
    json::Value,
    wheel::{TMeasyModel, TMsimpleTire, TireVisual},
};

/// Longest directory and part name of [tire_plots], in bytes.
pub const MAX_PLOT_NAME: usize = 1024;

/// The object that a rigid tire keeps for its `use_mesh` option.
const OPTIONAL_MESH: &str = "\"Optional Contact Mesh\":";

/// The file that `GenerateCharacteristicPlots` writes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TirePlots {
    /// `dirname + "/" + prefix + GetName() + ".gpl"`.
    pub path: String,
    /// The Gnuplot script.
    pub script: String,
}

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

/// `GenerateCharacteristicPlots(dirname)` of the tire class `class` with the
/// part name `name`: the file name and its text; the caller writes the file.
/// By default the script is the one that ChTMsimpleTire.h and ChTMeasyTire.h
/// document; `compiled_quirks` gives the compiled text, which is empty for a
/// TMeasy tire (`ChTMeasyTire.cpp:483`) and has two open quotes for a TMsimple
/// tire (`ChTMsimpleTire.cpp:395`). None for a class without the method and for
/// a directory or name above [MAX_PLOT_NAME] bytes.
pub fn tire_plots(
    class: &str,
    dirname: &str,
    name: &str,
    compiled_quirks: bool,
) -> Option<TirePlots> {
    if dirname.len().max(name.len()) > MAX_PLOT_NAME {
        return None;
    }
    let text = super::json(class)?;
    let json = Value::parse(&text)?;
    let plots = json.get("Characteristic Plots")?;
    let prefix = plots.get("File Prefix")?.as_str()?;
    let title = plots.get("Title")?.as_str()?;
    let script = match json.get("Template")?.as_str()? {
        "TMeasyTire" => TMeasyModel::from_json(&text)?.plot_script(title, compiled_quirks),
        "TMsimpleTire" => TMsimpleTire::from_json(&text)?.plot_script(title, compiled_quirks),
        _ => None,
    }?;
    Some(TirePlots {
        path: format!("{dirname}/{prefix}{name}.gpl"),
        script,
    })
}

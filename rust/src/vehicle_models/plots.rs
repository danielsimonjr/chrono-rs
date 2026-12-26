//! `GenerateCharacteristicPlots` of the TMeasy and TMsimple tire classes of chrono_models: the file that the class
//! writes for Gnuplot. The title and the file name are the port keys `Characteristic Plots|Title` and `File Name` of
//! `tire-visual.tsv`, `cars3-visual.tsv` and `trucks-visual.tsv`; the text is `plot_script` of the tire model.
use crate::{
    vehicle_json::Object,
    wheel::{TMeasyModel, TMsimpleTire},
};

/// One plot file: its path and its text. The caller writes it.
#[derive(Clone, Debug, PartialEq)]
pub struct PlotFile {
    pub path: String,
    pub script: String,
}

/// `GenerateCharacteristicPlots(directory)` of the tire class `class` whose part is named `part`: the file
/// `directory/37x12.5x16.5_part.gpl` for the Generic tires and `directory/365_65_R20_60psipart.gpl` for the FEDA tires.
///
/// Seven compiled classes leave out the separator after the directory name and write beside the directory
/// (Generic_TMsimpleTire.cpp:70, FEDA_TMeasyTire.cpp:93, FEDA_TMsimpleTire.cpp:81, HMMWV_TMsimpleTire.cpp:70,
/// BMW_E90_TMsimpleTireFront.cpp:84, BMW_E90_TMsimpleTireRear.cpp:84, MAN_TMsimpleTire.cpp:69), and the compiled scripts are not
/// usable (see [TMeasyModel::plot_script] and [TMsimpleTire::plot_script]): `compiled_quirks` returns those.
///
/// `None` for a class without the method and for a directory or part name above 1024 bytes or with a NUL.
pub fn characteristic_plots(
    class: &str,
    directory: &str,
    part: &str,
    compiled_quirks: bool,
) -> Option<PlotFile> {
    if [directory, part]
        .iter()
        .any(|t| t.len() > 1024 || t.contains('\0'))
    {
        return None;
    }
    let text = super::compiled_json(class, compiled_quirks)?;
    let tire = Object::parse_tabulated(&text)?;
    let plots = tire.object("Characteristic Plots")?;
    let title = plots.string("Title")?;
    let script = match tire.part()? {
        ("Tire", "TMsimpleTire") => {
            TMsimpleTire::from_json(&text)?.plot_script(title, compiled_quirks)?
        }
        _ => TMeasyModel::from_json(&text)?.plot_script(title, compiled_quirks)?,
    };
    let path = format!("{directory}{}{part}.gpl", plots.string("File Name")?);
    Some(PlotFile { path, script })
}

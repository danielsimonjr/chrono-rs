//! The YAML constructor of `ChPreciceAdapterTdpf`: the potential-flow fluid
//! of a `type: TDPF` file (`ChParserTdpfYAML`, here [TdpfDescription]) with
//! the member `precice_adapter_config`, which names the coupling bodies with
//! their initial reference frames.
use super::mbs_yaml::{without_adapter_config, yaml};
use super::{Adapter, Error, Participant, Tdpf, YamlFiles};
use crate::math::{Frame, Quat};
use crate::mbs_yaml::sph::ReadOptions;
use crate::mbs_yaml::syntax::{tree, At, Context};
use crate::mbs_yaml::tdpf::TdpfDescription;
use crate::mbs_yaml::utils::{read_rotation, read_vec3};
use crate::tdpf::bemio::BemioData;
use crate::tdpf::hydro::{HydroModel, HydroOptions};

impl Tdpf {
    /// `ChPreciceAdapterTdpf(precice_config, input_filename)`: the adapter
    /// and its solver from the preCICE XML text and the text of a
    /// `type: TDPF` YAML file. `files` holds the model and solver files and
    /// the BEMIO file by the names that the YAML files give them.
    ///
    /// The hydrodynamic model has one body per entry of `bodies`, in that
    /// order, and its loads need all of them. The file sets the output and
    /// visualization settings of the adapter and
    /// [Tdpf::visualization_settings]. The reference points of the model
    /// file shift only the added mass of a multibody system, which this
    /// participant does not hold, so they have no effect here, as in the
    /// C++. `compiled_quirks` reads and builds the fluid as compiled and
    /// sets the compiled behaviour of the adapter.
    ///
    /// `Err` is [Error::Model] for a file that is missing or that cannot be
    /// read or built, and for a wave elevation file (`eta_file`), which is
    /// not read here; [Error::Yaml] for an invalid `precice_adapter_config`.
    pub fn from_yaml<P: Participant>(
        precice_xml: &str,
        input: &str,
        files: &YamlFiles,
        compiled_quirks: bool,
    ) -> Result<(Adapter<P>, Self), Error> {
        let read = |n: &str| {
            let bytes = files.get(n)?;
            std::str::from_utf8(bytes).ok().map(str::to_owned)
        };
        let options = ReadOptions { compiled_quirks };
        let fluid_file = without_adapter_config(input);
        let d = TdpfDescription::load("simulation", &fluid_file, &read, options)
            .map_err(|_| Error::Model)?;
        if !d.sea_state.eta_file_path.is_empty() {
            return Err(Error::Model);
        }
        let mut adapter = Adapter::new(precice_xml, &d.name)?;
        adapter.set_compiled_quirks(compiled_quirks);
        adapter.set_output_settings(&d.output)?;
        adapter.set_visualization_settings(&d.visual)?;
        adapter.read_configuration_yaml(input)?;

        let root = tree(input).ok_or(Error::Yaml)?;
        let ctx = Context::new();
        let config = yaml(At::root(&root, "precice", &ctx).must("precice_adapter_config"))?;
        let mut frames = Vec::new();
        if let Some(list) = config.opt("bodies") {
            for item in yaml(list.items())? {
                yaml(item.must("name").and_then(|n| n.string()))?;
                let position = yaml(item.must("location").and_then(|l| read_vec3(&l)))?;
                let rotation = match item.opt("orientation") {
                    Some(o) => yaml(read_rotation(&o, adapter.use_degrees()))?,
                    None => Quat::IDENTITY,
                };
                frames.push(Frame::new(position, rotation));
            }
        }
        let h5 = files.get(d.h5_file.as_str()).ok_or(Error::Model)?;
        let data =
            BemioData::read_with(h5, frames.len(), compiled_quirks).map_err(|_| Error::Model)?;
        let options = HydroOptions {
            compiled_quirks,
            ..HydroOptions::from_description(&d)
        };
        let model = HydroModel::new(&data, frames.len(), &options).map_err(|_| Error::Model)?;
        let mut tdpf = Self::new(model);
        tdpf.set_visualization_settings(d.tdpf_visual);
        for frame in frames {
            tdpf.add_coupling_body(frame)?;
        }
        Ok((adapter, tdpf))
    }
}

//! The YAML constructor of `ChPreciceAdapterSph`: the fluid of a
//! `type: SPH` file (`ChParserSphYAML`, here [SphDescription]) with the
//! member `precice_adapter_config`, which names the coupling bodies with
//! their markers and the cable meshes.
use super::mbs_yaml::{load_points, without_adapter_config, yaml};
use super::sph::{BodyMarkers, CableMesh, Sph, SphFluid};
use super::{Adapter, Error, Participant, SphProblem, YamlFiles};
use crate::bce::CablePattern;
use crate::math::{Frame, Quat};
use crate::mbs_yaml::sph::{ReadOptions, SphDescription, SphVisual};
use crate::mbs_yaml::syntax::{tree, At, Context};
use crate::mbs_yaml::utils::{read_collision_geometry, read_rotation, read_vec3, GeometryContext};
use crate::sph::problem::Shape;

/// The primitives of `ReadCollisionGeometry`; mesh and hull shapes are
/// refused.
fn shapes(a: &At, context: &GeometryContext) -> Result<Vec<Shape>, Error> {
    let g = yaml(read_collision_geometry(a, context))?;
    if !g.coll_meshes.is_empty() || !g.coll_hulls.is_empty() {
        return Err(Error::Model);
    }
    let spheres = g.coll_spheres.iter().map(|s| Shape::Sphere {
        center: s.pos,
        radius: s.radius,
    });
    let boxes = g.coll_boxes.iter().map(|b| Shape::Box {
        center: b.pos,
        rot: b.rot,
        dims: b.dims,
    });
    let cylinders = g.coll_cylinders.iter().map(|c| Shape::Cylinder {
        center: c.pos,
        rot: c.rot,
        radius: c.radius,
        length: c.length,
    });
    Ok(spheres.chain(boxes).chain(cylinders).collect())
}

impl<F: SphFluid> Sph<F> {
    /// The coupling solids of `precice_adapter_config` in the YAML text
    /// `input`, as the constructor of the C++ adds them, and the start of
    /// the fluid: `bodies` with `shapes` or `points`, `node_directions` and
    /// `meshes`. `files` holds the point files by the names in `input`; the
    /// angles are in the unit of the adapter, which has read the same file.
    ///
    /// `Err` is [Error::Yaml] for an invalid entry and for the node
    /// directions `EXACT`, which the C++ refuses too, [Error::Model] for a
    /// missing file or shapes that the fluid does not take, or the refusal of
    /// [Sph::add_coupling_body] or [Sph::add_coupling_mesh]. Solids added
    /// before the refusal stay.
    pub fn add_yaml_solids<P: Participant>(
        &mut self,
        adapter: &Adapter<P>,
        input: &str,
        files: &YamlFiles,
        compiled_quirks: bool,
    ) -> Result<(), Error> {
        let root = tree(input).ok_or(Error::Yaml)?;
        let ctx = Context::new();
        let config = yaml(At::root(&root, "precice", &ctx).must("precice_adapter_config"))?;
        let points = |a: &At| {
            let name = yaml(a.string())?;
            let text = files.get(name.as_str()).ok_or(Error::Model)?;
            let text = std::str::from_utf8(text).ok();
            // The C++ reads a list of points whatever the extension.
            load_points("points", text, compiled_quirks)
        };
        let geometry = GeometryContext {
            degrees: adapter.use_degrees(),
            files: adapter.files(),
            reference: ".",
            exists: &|_| false,
        };
        if let Some(list) = config.opt("bodies") {
            for item in yaml(list.items())? {
                yaml(item.must("name").and_then(|n| n.string()))?;
                let position = yaml(item.must("location").and_then(|l| read_vec3(&l)))?;
                let rotation = match item.opt("orientation") {
                    Some(o) => yaml(read_rotation(&o, adapter.use_degrees()))?,
                    None => Quat::IDENTITY,
                };
                let markers = if let Some(s) = item.opt("shapes") {
                    BodyMarkers::Shapes(shapes(&s, &geometry)?)
                } else if let Some(p) = item.opt("points") {
                    BodyMarkers::Points(points(&p)?)
                } else {
                    return Err(Error::Yaml);
                };
                self.add_coupling_body(Frame::new(position, rotation), &markers)?;
            }
        }
        if let Some(mode) = config.opt("node_directions") {
            self.use_node_directions(match yaml(mode.upper())?.as_str() {
                "NONE" => false,
                "AVERAGE" => true,
                _ => return Err(Error::Yaml),
            })?;
        }
        if let Some(list) = config.opt("meshes") {
            for item in yaml(list.items())? {
                self.add_coupling_mesh(mesh(&item, &points)?)?;
            }
        }
        self.start()
    }
}

/// One entry of `meshes`: the nodes listed or in a file, and the segments
/// with node numbers from 1, or one chain through the nodes.
fn mesh(
    a: &At,
    points: &dyn Fn(&At) -> Result<Vec<crate::math::Vec3>, Error>,
) -> Result<CableMesh, Error> {
    let name = yaml(a.must("name").and_then(|n| n.string()))?;
    let list = yaml(a.must("nodes"))?;
    let nodes = if list.is_seq() {
        yaml(
            list.items()
                .and_then(|l| l.iter().map(read_vec3).collect::<Result<Vec<_>, _>>()),
        )?
    } else {
        points(&list)?
    };
    let segments = match a.opt("segments") {
        None => (1..nodes.len()).map(|j| [j - 1, j]).collect(),
        Some(list) => {
            let mut segments = Vec::new();
            for segment in yaml(list.items())? {
                let ends = yaml(segment.items())?;
                let [first, second] = ends.as_slice() else {
                    return Err(Error::Yaml);
                };
                let index = |e: &At| {
                    let number = yaml(e.i32())?;
                    usize::try_from(i64::from(number) - 1).map_err(|_| Error::InvalidInput)
                };
                segments.push([index(first)?, index(second)?]);
            }
            segments
        }
    };
    let pattern = match a.opt("bce_pattern_1D") {
        None => CablePattern::Full,
        Some(p) => match yaml(p.upper())?.as_str() {
            "FULL" => CablePattern::Full,
            "STAR" => CablePattern::Star,
            _ => return Err(Error::Yaml),
        },
    };
    let flag = |key: &str, default: bool| match a.opt(key) {
        Some(v) => yaml(v.bool()),
        None => Ok(default),
    };
    Ok(CableMesh {
        name,
        nodes,
        segments,
        pattern,
        remove_center: flag("remove_center", false)?,
        check_embedded: flag("check_embedded", true)?,
    })
}

impl Sph<SphProblem> {
    /// `ChPreciceAdapterSph(precice_config, input_filename)`: the adapter
    /// and its solver from the preCICE XML text and the text of a
    /// `type: SPH` YAML file, whose model and solver files are in `files`
    /// with the point files, by the names that the YAML files give them.
    /// Returns also the settings of the particle rendering
    /// (`m_visSPH_settings`), which the solver does not use.
    ///
    /// `compiled_quirks` reads and steps the fluid as compiled and sets the
    /// compiled behaviour of the adapter. `Err` is [Error::Model] for a
    /// fluid that [SphProblem::from_description] refuses or a missing file,
    /// [Error::Gravity] for a frame acceleration, which this fluid does not
    /// take, or a refusal of [Sph::add_yaml_solids].
    pub fn from_yaml<P: Participant>(
        precice_xml: &str,
        input: &str,
        files: &YamlFiles,
        compiled_quirks: bool,
    ) -> Result<(Adapter<P>, Self, SphVisual), Error> {
        let read = |n: &str| {
            let bytes = files.get(n)?;
            std::str::from_utf8(bytes).ok().map(str::to_owned)
        };
        let options = ReadOptions { compiled_quirks };
        let fluid_file = without_adapter_config(input);
        let d = SphDescription::load("simulation", &fluid_file, &read, options)
            .map_err(|_| Error::Model)?;
        if d.frame_acceleration.is_some() {
            return Err(Error::Gravity);
        }
        let fluid = SphProblem::from_description(&d, compiled_quirks)?;
        let mut adapter = Adapter::new(precice_xml, &d.name)?;
        adapter.set_compiled_quirks(compiled_quirks);
        adapter.set_output_settings(&d.output)?;
        adapter.set_visualization_settings(&d.visual)?;
        adapter.read_configuration_yaml(input)?;
        let mut sph = Self::new(fluid, d.time_step)?;
        sph.add_yaml_solids(&adapter, input, files, compiled_quirks)?;
        Ok((adapter, sph, d.sph_visual))
    }
}

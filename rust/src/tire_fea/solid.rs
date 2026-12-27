//! SolidFEATire and its Abaqus mesh. The caller resolves the filename and supplies the INP text.
use super::{Error, WheelFrame, MAX_JSON_BYTES, MAX_NODES};
use crate::{
    driveline::track::material_data,
    fea::step::{CorotTetra, Element, Mesh},
    math::Vec3,
    mesh_io::MeshData,
    physics::contact_material::{ContactMaterialData, ContactMethod},
    tetra::Rayleigh,
    vehicle_json::Object,
};

/// The four-node tetrahedra store smaller matrices than the generic ANCF elements.
/// This allows the 11,171 cells of the supplied HMMWV tire even on WebAssembly.
#[cfg(target_arch = "wasm32")]
const MAX_TETRA: usize = 12_288;
#[cfg(not(target_arch = "wasm32"))]
const MAX_TETRA: usize = crate::ancf_core::MAX_ELEMENTS;

/// SolidFEATire::ProcessJSON in metres, pascals, seconds and kg/m³.
#[derive(Clone, Debug, PartialEq)]
pub struct SolidTireSpec {
    pub name: String,
    pub tire_radius: f64,
    pub rim_radius: f64,
    pub width: f64,
    pub default_pressure: f64,
    pub input_file: String,
    pub young: f64,
    pub poisson: f64,
    pub damping: f64,
    pub density: f64,
    pub contact: ContactMaterialData,
}

/// The mixed mesh before the spindle and its rim links. Sets use zero-based mesh indices.
pub struct SolidTireMesh {
    pub mesh: Mesh,
    /// GetInternalNodes, the nodes of BC_INT.
    pub internal: Vec<usize>,
    /// GetConnectedNodes, the nodes of BC_CONN in file order.
    pub connected: Vec<usize>,
}

impl SolidTireSpec {
    /// ChSolidFEATire::GetTemplateName.
    pub fn template_name(&self) -> &'static str {
        "SolidFEATire"
    }

    /// Read the same description for the file and document constructors.
    pub fn from_json(text: &str) -> Result<Self, Error> {
        if text.len() > MAX_JSON_BYTES {
            return Err(Error::TooLarge);
        }
        let read = || {
            let d = Object::parse_nested(text)?;
            if d.part()? != ("Tire", "SolidFEATire") {
                return None;
            }
            let m = d.object("Continuum Material")?;
            Some(Self {
                name: d.string("Name")?.to_owned(),
                tire_radius: d.number("Tire Radius")?,
                rim_radius: d.number("Rim Radius")?,
                width: d.number("Rim Width")?,
                default_pressure: d.number("Default Pressure")?,
                input_file: d.string("Abaqus Mesh Filename")?.to_owned(),
                young: m.number("Elasticity Modulus")?,
                poisson: m.number("Poisson Ratio")?,
                damping: m.number("Rayleigh Damping")?,
                density: m.number("Density")?,
                contact: material_data(d.object("Contact Material")?)?,
            })
        };
        let spec = read().ok_or(Error::InvalidInput)?;
        spec.validate()?;
        Ok(spec)
    }

    fn validate(&self) -> Result<(), Error> {
        let positive = |v: f64| v.is_finite() && v > 0.;
        if ![self.tire_radius, self.rim_radius, self.width]
            .into_iter()
            .all(positive)
            || self.rim_radius >= self.tire_radius
            || self.input_file.is_empty()
            || !self.default_pressure.is_finite()
            || self.default_pressure < 0.
        {
            return Err(Error::InvalidInput);
        }
        if !positive(self.young)
            || !positive(self.density)
            || !(self.poisson > -1. && self.poisson < 0.5)
            || !(self.damping.is_finite() && self.damping >= 0.)
            || self.contact.create_material(ContactMethod::Smc).is_none()
        {
            return Err(Error::InvalidMaterial);
        }
        Ok(())
    }

    /// SolidFEATire::CreateMesh. The INP wheel axis is X on either side of the vehicle.
    pub fn build(&self, frame: &WheelFrame, inp: &str) -> Result<SolidTireMesh, Error> {
        self.build_with(frame, inp, false)
    }

    /// With compiled quirks, keep nodes referenced only by sets, even C3D10 midside
    /// nodes that have no mass or stiffness in the four-node model.
    pub fn build_with(
        &self,
        frame: &WheelFrame,
        inp: &str,
        compiled_quirks: bool,
    ) -> Result<SolidTireMesh, Error> {
        self.validate()?;
        if !frame.is_valid() {
            return Err(Error::InvalidInput);
        }
        if inp.len() > 16 << 20 {
            return Err(Error::TooLarge);
        }
        let mut data =
            MeshData::solid_tire(inp, compiled_quirks).map_err(|_| Error::InvalidInput)?;
        if data.points.len() > MAX_NODES || data.tetrahedra.len() > MAX_TETRA {
            return Err(Error::TooLarge);
        }
        let mut set = |key: &str| {
            data.sets
                .remove(key)
                .filter(|s| !s.is_empty())
                .ok_or(Error::InvalidInput)
        };
        let internal = set("BC_INT")?;
        let connected = set("BC_CONN")?;
        let xyz = |p: Vec3| [p.x, p.y, p.z];
        let mut mesh = Mesh::new_mixed([0.; 3]).map_err(|_| Error::InvalidInput)?;
        mesh.set_compiled_quirks(compiled_quirks);
        for point in &mut data.points {
            // Rotate by +pi/2 about Z before applying the moving wheel frame.
            let local = Vec3::new(-point.y, point.x, point.z);
            *point = frame.point(local);
            mesh.add_node(&xyz(*point), &xyz(frame.point_speed(local)), false)
                .map_err(|_| Error::InvalidInput)?;
        }
        let damping = Rayleigh {
            alpha: 0.,
            beta: self.damping,
        };
        for [a, b, c, d] in data.tetrahedra {
            // ChMeshFileLoader::FromAbaqusFile reverses these corners for the elastic material.
            let ids = [d, b, c, a];
            let tetra = CorotTetra::new(
                ids.map(|id| data.points[id]),
                self.density,
                self.young,
                self.poisson,
                damping,
            )
            .map_err(|_| Error::Element)?;
            mesh.add_element_within(&ids, Element::Tetra(Box::new(tetra)), MAX_TETRA)
                .map_err(|_| Error::Element)?;
        }
        Ok(SolidTireMesh {
            mesh,
            internal,
            connected,
        })
    }
}

//! The contact materials of a track assembly with all the values of `ChContactMaterialData`, which a smooth-contact
//! system needs: a shoe meets the wheels and the ground with the materials of its shapes, and the sprocket with another
//! one.
use super::{
    assembly::PartMaterials, shoe::index, TrackAssembly, TrackAssemblyDescription, TrackShoe,
};
use crate::{
    physics::{
        contact_material::{ContactMaterialData, ContactMethod},
        Body, HertzMaterial, Material, SmcMaterial, System,
    },
    vehicle_json::Object,
};

/// The `ChContactMaterialData` of the parts of one track, in the order of its description.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackMaterials {
    pub sprocket: ContactMaterialData,
    pub idler_wheel: ContactMaterialData,
    /// One for each suspension.
    pub road_wheels: Vec<ContactMaterialData>,
    pub rollers: Vec<ContactMaterialData>,
    /// One for each contact shape of a shoe: those of the description, or the guide pin, the body and the pad of a band
    /// shoe (`ChTrackShoeBand::AddShoeContact`).
    pub shoe: Vec<ContactMaterialData>,
    /// The one that meets the sprocket: the cylinder of a single-pin shoe, the connectors of a double-pin shoe
    /// (`ChTrackShoeSegmented::GetSprocketContactMaterial`) or the tooth of a band shoe.
    pub shoe_sprocket: ContactMaterialData,
}

/// `ReadMaterialInfoJSON`: friction and restitution, then the optional Young modulus and Poisson ratio and the optional
/// normal and tangential coefficients, with the defaults of `ChContactMaterialData`.
pub(crate) fn material_data(o: &Object) -> Option<ContactMaterialData> {
    let f = |x: f64| x as f32;
    let mut m = ContactMaterialData {
        mu: f(o.number("Coefficient of Friction")?),
        cr: f(o.number("Coefficient of Restitution")?),
        ..ContactMaterialData::default()
    };
    if o.contains("Properties") {
        let p = o.object("Properties")?;
        m.young = f(p.number("Young Modulus")?);
        m.poisson = f(p.number("Poisson Ratio")?);
    }
    if o.contains("Coefficients") {
        let c = o.object("Coefficients")?;
        m.kn = f(c.number("Normal Stiffness")?);
        m.gn = f(c.number("Normal Damping")?);
        m.kt = f(c.number("Tangential Stiffness")?);
        m.gt = f(c.number("Tangential Damping")?);
    }
    Some(m)
}

impl TrackAssemblyDescription {
    /// The contact materials of the part files, which `read` gives as for [Self::load].
    pub fn contact_materials(
        &self,
        mut read: impl FnMut(&str) -> Option<String>,
    ) -> Option<TrackMaterials> {
        let mut object = |file: &str| Object::parse_suspension(&read(file)?);
        let of = |part: &Object| material_data(part.object("Contact Material")?);
        let mut wheel = |file: &str, key: &str| {
            let part = object(file)?;
            of(&object(part.string(key)?)?)
        };
        let idler_wheel = wheel(&self.idler.file, "Idler Wheel Input File")?;
        let road_wheels = self
            .suspensions
            .iter()
            .map(|s| wheel(&s.file, "Road Wheel Input File"))
            .collect::<Option<_>>()?;
        let rollers = self
            .rollers
            .iter()
            .map(|r| of(&object(&r.file)?))
            .collect::<Option<_>>()?;
        let sprocket = of(&Object::parse_vehicle(&read(&self.sprocket.file)?)?)?;
        let part = Object::parse_vehicle(&read(&self.shoes.file)?)?;
        let (shoe, shoe_sprocket) = if part.contains("Contact Materials") {
            let all = part.object("Contact Materials")?;
            let get = |key: &str| material_data(all.object(key)?);
            let shapes = ["Guide Material", "Body Material", "Pad Material"];
            (
                shapes.into_iter().map(get).collect::<Option<_>>()?,
                get("Tooth Material")?,
            )
        } else {
            let contact = part.object("Contact")?;
            let all: Vec<_> = contact
                .objects("Shoe Materials")?
                .iter()
                .map(material_data)
                .collect::<Option<_>>()?;
            let shapes = contact.objects("Shoe Shapes")?;
            let pin = ["Cylinder Material", "Connector Material"]
                .into_iter()
                .find(|key| contact.contains(key))?;
            (
                shapes
                    .iter()
                    .map(|s| all.get(index(s.number("Material Index")?)?).copied())
                    .collect::<Option<_>>()?,
                material_data(contact.object(pin)?)?,
            )
        };
        Some(TrackMaterials {
            sprocket,
            idler_wheel,
            road_wheels,
            rollers,
            shoe,
            shoe_sprocket,
        })
    }
}

/// Give `body` the values of the material that `ContactMaterialData::create_material` makes: NSC takes the friction and the
/// restitution alone.
pub(crate) fn set_body_material(body: &mut Body, m: &ContactMaterialData, method: ContactMethod) {
    let f = f64::from;
    body.material = Material {
        friction: Some(f(m.mu)),
        restitution: Some(f(m.cr)),
        ..Material::default()
    };
    if method == ContactMethod::Smc {
        body.hertz_material = HertzMaterial {
            young: f(m.young),
            poisson: f(m.poisson),
        };
        body.smc_material = SmcMaterial {
            kn: f(m.kn),
            kt: f(m.kt),
            gn: f(m.gn),
            gt: f(m.gt),
            ..SmcMaterial::default()
        };
    }
}

impl TrackAssembly {
    /// The values of `ChContactMaterialSMC` on the bodies, with the choice of material of
    /// [TrackAssembly::set_materials]. A contact of a shoe with the sprocket takes
    /// [TrackMaterials::shoe_sprocket] through [System::add_contact].
    pub(crate) fn set_smooth_materials(
        &self,
        world: &mut System,
        materials: &TrackMaterials,
        shoe: &TrackShoe,
    ) -> Option<()> {
        let m = materials;
        let (first, link) = match shoe {
            TrackShoe::SinglePin(_) => (m.shoe.first()?, None),
            TrackShoe::DoublePin(_) => (m.shoe.first()?, Some(m.shoe_sprocket)),
            // The body of a band shoe is its second shape.
            TrackShoe::Band(_) => (m.shoe.get(1)?, m.shoe.get(1).copied()),
        };
        let parts = PartMaterials {
            sprocket: m.sprocket,
            road_wheels: m.road_wheels.clone(),
            idler_wheel: m.idler_wheel,
            rollers: m.rollers.clone(),
            shoe: *first,
            link,
        };
        self.each_material(&parts, |id, m| {
            set_body_material(world.body_mut(id)?, &m, ContactMethod::Smc);
            Some(())
        })
    }
}

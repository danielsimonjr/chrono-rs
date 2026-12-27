//! `ANCFTire::ProcessJSON` and `ReissnerTire::ProcessJSON`.

use super::{
    Error, Geometry, Layer, LayerMaterial, LugPoint, Lugs, Profile, Section, Shell, TireSpec,
    MAX_JSON_BYTES, MAX_LAYERS, MAX_LUG_POINTS, MAX_MATERIALS, MAX_PROFILE_POINTS,
};
use crate::json::Value;
use crate::shell_ancf;
use crate::shell_reissner::{Elasticity, Material as ReissnerMaterial};

fn number(v: &Value, key: &str) -> Result<f64, Error> {
    v.get(key)
        .and_then(Value::as_f64)
        .filter(|x| x.is_finite())
        .ok_or(Error::InvalidInput)
}

fn integer(v: &Value, key: &str) -> Result<usize, Error> {
    // RapidJSON GetInt requires an integer token.
    match v.get(key) {
        Some(Value::Int(i)) if *i >= 0 => usize::try_from(*i).map_err(|_| Error::TooLarge),
        _ => Err(Error::InvalidInput),
    }
}

fn numbers(v: &Value) -> Result<Vec<f64>, Error> {
    v.as_array()
        .ok_or(Error::InvalidInput)?
        .iter()
        .map(|x| {
            x.as_f64()
                .filter(|x| x.is_finite())
                .ok_or(Error::InvalidInput)
        })
        .collect()
}

fn vector(v: &Value, key: &str) -> Result<[f64; 3], Error> {
    let values = numbers(v.get(key).ok_or(Error::InvalidInput)?)?;
    <[f64; 3]>::try_from(values).map_err(|_| Error::InvalidInput)
}

/// The header fields, the contact material and the document of a tire file.
fn document(text: &str, template: &str) -> Result<(Value, TireSpec), Error> {
    if text.len() > MAX_JSON_BYTES {
        return Err(Error::TooLarge);
    }
    let d = Value::parse(text).ok_or(Error::InvalidInput)?;
    let header = ["Type", "Template", "Name"].map(|k| d.get(k).and_then(Value::as_str));
    if header[0] != Some("Tire") || header[1] != Some(template) || header[2].is_none() {
        return Err(Error::InvalidInput);
    }
    let contact_text = d
        .get("Contact Material")
        .ok_or(Error::InvalidInput)?
        .to_text();
    let contact = crate::vehicle_json::Object::parse_nested(&contact_text)
        .and_then(|o| crate::chassis::json::material(&o))
        .ok_or(Error::InvalidInput)?;
    use crate::physics::contact_material::{ContactMaterial, ContactMethod};
    let smc = d
        .get("Contact Material")
        .and_then(crate::chrono_io::json_reader::read_material_info)
        .and_then(|data| data.create_material(ContactMethod::Smc));
    let Some(ContactMaterial::Smc(smc)) = smc else {
        return Err(Error::InvalidInput);
    };
    let spec = TireSpec {
        visual_requests: Vec::new(),
        smc,
        name: header[2].unwrap_or_default().to_string(),
        shell: Shell::Ancf4,
        tire_radius: number(&d, "Tire Radius")?,
        rim_radius: number(&d, "Rim Radius")?,
        width: number(&d, "Rim Width")?,
        alpha: number(&d, "Structural Damping Coefficient")?,
        default_pressure: number(&d, "Default Pressure")?,
        materials: Vec::new(),
        geometry: Geometry::Toroidal {
            height: 0.,
            section: Section {
                divisions: 0,
                layers: Vec::new(),
            },
            divisions_circumference: 0,
            divisions_width: 0,
        },
        lugs: None,
        contact: Some(contact),
    };
    Ok((d, spec))
}

fn section(d: &Value, key: &str, materials: usize) -> Result<Section, Error> {
    let s = d.get(key).ok_or(Error::InvalidInput)?;
    let thickness = numbers(s.get("Layer Thickness").ok_or(Error::InvalidInput)?)?;
    let angle = numbers(s.get("Ply Angle").ok_or(Error::InvalidInput)?)?;
    let ids = s
        .get("Material ID")
        .and_then(Value::as_array)
        .ok_or(Error::InvalidInput)?;
    if thickness.len() > MAX_LAYERS {
        return Err(Error::TooLarge);
    }
    if angle.len() != thickness.len() || ids.len() != thickness.len() {
        return Err(Error::InvalidSection);
    }
    let mut layers = Vec::with_capacity(thickness.len());
    for k in 0..thickness.len() {
        let material = match &ids[k] {
            Value::Int(i) if *i >= 0 && (*i as u64) < materials as u64 => *i as usize,
            _ => return Err(Error::InvalidSection),
        };
        layers.push(Layer {
            thickness: thickness[k],
            angle_deg: angle[k],
            material,
        });
    }
    Ok(Section {
        divisions: integer(s, "Number Elements")?,
        layers,
    })
}

fn profile(d: &Value) -> Result<Profile, Error> {
    let rows = d
        .get("Profile")
        .and_then(Value::as_array)
        .ok_or(Error::InvalidProfile)?;
    if rows.len() > MAX_PROFILE_POINTS {
        return Err(Error::TooLarge);
    }
    let mut p = Profile {
        t: Vec::with_capacity(rows.len()),
        x: Vec::with_capacity(rows.len()),
        y: Vec::with_capacity(rows.len()),
    };
    for row in rows {
        let values = numbers(row).map_err(|_| Error::InvalidProfile)?;
        if values.len() < 3 {
            return Err(Error::InvalidProfile);
        }
        p.t.push(values[0]);
        p.x.push(values[1]);
        p.y.push(values[2]);
    }
    Ok(p)
}

fn materials(d: &Value) -> Result<&[Value], Error> {
    let list = d
        .get("Materials")
        .and_then(Value::as_array)
        .ok_or(Error::InvalidMaterial)?;
    if list.len() > MAX_MATERIALS {
        return Err(Error::TooLarge);
    }
    Ok(list)
}

fn geometry(d: &Value, materials: usize) -> Result<Geometry, Error> {
    Ok(Geometry::Profile {
        bead: section(d, "Bead Section", materials)?,
        sidewall: section(d, "Sidewall Section", materials)?,
        tread: section(d, "Tread Section", materials)?,
        divisions_circumference: integer(d, "Number Elements Circumference")?,
        profile: profile(d)?,
    })
}

pub(super) fn ancf(text: &str) -> Result<TireSpec, Error> {
    let (d, mut spec) = document(text, "ANCFTire")?;
    if let Some(v) = d.get("8-Node Elements") {
        if v.as_bool().ok_or(Error::InvalidInput)? {
            spec.shell = Shell::Ancf8;
        }
    }
    let list = materials(&d)?;
    for m in list {
        let rho = number(m, "Density")?;
        let material = match m.get("Type").and_then(Value::as_str) {
            Some("Isotropic") => {
                shell_ancf::Material::isotropic(rho, number(m, "E")?, number(m, "nu")?)
            }
            Some("Orthotropic") => shell_ancf::Material::orthotropic(
                rho,
                vector(m, "E")?,
                vector(m, "nu")?,
                vector(m, "G")?,
            ),
            // ANCFTire leaves a material of another type empty, which fails at the first use.
            _ => return Err(Error::InvalidMaterial),
        }
        .map_err(|_| Error::InvalidMaterial)?;
        spec.materials.push(LayerMaterial::Ancf(Box::new(material)));
    }
    spec.geometry = geometry(&d, list.len())?;
    spec.validate()?;
    Ok(spec)
}

fn lugs(d: &Value) -> Result<Option<Lugs>, Error> {
    let copies = match d.get("Number Lugs Copies") {
        None => 0,
        Some(_) => integer(d, "Number Lugs Copies")?,
    };
    if copies == 0 {
        return Ok(None);
    }
    let list = d
        .get("Lugs")
        .and_then(Value::as_array)
        .ok_or(Error::InvalidInput)?;
    if list.len() > MAX_LUG_POINTS {
        return Err(Error::TooLarge);
    }
    let mut ribbons = Vec::with_capacity(list.len());
    let mut count = 0usize;
    for ribbon in list {
        let points = ribbon.as_array().ok_or(Error::InvalidInput)?;
        count += points.len();
        if count > MAX_LUG_POINTS {
            return Err(Error::TooLarge);
        }
        let mut out = Vec::with_capacity(points.len());
        for p in points {
            let v = numbers(p)?;
            if v.len() < 6 {
                return Err(Error::InvalidInput);
            }
            out.push(LugPoint {
                ua: v[0],
                ub: v[1],
                va: v[2],
                vb: v[3],
                ha: v[4],
                hb: v[5],
            });
        }
        ribbons.push(out);
    }
    let m = d.get("Lugs Material").ok_or(Error::InvalidInput)?;
    Ok(Some(Lugs {
        copies,
        ribbons,
        young: number(m, "Young Modulus")?,
        poisson: number(m, "Poisson Ratio")?,
        density: number(m, "Density")?,
        damping: number(m, "Structural Damping Coefficient")?,
    }))
}

pub(super) fn reissner(text: &str) -> Result<TireSpec, Error> {
    let (d, mut spec) = document(text, "ReissnerTire")?;
    spec.shell = Shell::Reissner;
    let list = materials(&d)?;
    for m in list {
        let rho = number(m, "Density")?;
        let elasticity = match m.get("Type").and_then(Value::as_str) {
            // ChMaterialShellReissnerIsothropic and ...Orthotropic with their
            // default shear factor 1 and torque factor 0.1.
            Some("Isotropic") => Elasticity::isotropic(number(m, "E")?, number(m, "nu")?, 1.0, 0.1),
            Some("Orthotropic") => Elasticity::orthotropic(
                number(m, "Ex")?,
                number(m, "Ey")?,
                number(m, "nu")?,
                number(m, "Gxy")?,
                number(m, "Gxz")?,
                number(m, "Gyz")?,
                1.0,
                0.1,
            ),
            _ => return Err(Error::InvalidMaterial),
        }
        .map_err(|_| Error::InvalidMaterial)?;
        let material = ReissnerMaterial::new(rho, elasticity, Some(spec.alpha))
            .map_err(|_| Error::InvalidMaterial)?;
        spec.materials
            .push(LayerMaterial::Reissner(Box::new(material)));
    }
    spec.geometry = geometry(&d, list.len())?;
    spec.lugs = lugs(&d)?;
    spec.validate()?;
    Ok(spec)
}

pub(super) fn any(text: &str) -> Result<TireSpec, Error> {
    if text.len() > MAX_JSON_BYTES {
        return Err(Error::TooLarge);
    }
    let d = Value::parse(text).ok_or(Error::InvalidInput)?;
    match d.get("Template").and_then(Value::as_str) {
        Some("ANCFTire") => ancf(text),
        Some("ReissnerTire") => reissner(text),
        _ => Err(Error::InvalidInput),
    }
}

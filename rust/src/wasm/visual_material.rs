//! The appearance values of ChVisualMaterial: one material per module,
//! set field by field with the C++ checks and clamps, read back whole.
use super::geometry::{DATA, INPUT};
use crate::{
    math::Vec3,
    rays::{BsdfType, Material, TextureMap, MAX_TEXTURE_NAME},
};
use std::cell::RefCell;

/// Values written by `visual_material_get`.
const VALUES: usize = 36;

thread_local! {
    static MATERIAL: RefCell<Material> = RefCell::new(Material::default());
}

/// Restores the C++ defaults.
#[no_mangle]
pub extern "C" fn visual_material_reset() {
    MATERIAL.with(|m| m.replace(Material::default()));
}

/// Sets one field: 0 ambient, 1 diffuse, 2 specular, 3 emissive colour
/// (a, b, c), 4 emissive power, 5 specular exponent, 6 opacity,
/// 7 illumination model, 8 Fresnel exponent, 9 Fresnel maximum,
/// 10 Fresnel minimum, 11 roughness, 12 metallic, 13 anisotropy,
/// 14 specular workflow (a ≠ 0), 15 texture scale (a, b), 16 class id,
/// 17 instance id, 18 BSDF type (index of ChVisualBSDFType). Returns 1, or 0 with the material unchanged when
/// ChVisualMaterial ignores the value.
#[no_mangle]
pub extern "C" fn visual_material_set(field: u32, a: f64, b: f64, c: f64) -> u32 {
    let id =
        |v: f64| (v.fract() == 0.0 && (0.0..=u16::MAX as f64).contains(&v)).then_some(v as u16);
    MATERIAL.with_borrow_mut(|m| {
        let rgb = Vec3::new(a, b, c);
        let done = match field {
            0 => m.set_ambient_color(rgb),
            1 => m.set_diffuse_color(rgb),
            2 => m.set_specular_color(rgb),
            3 => m.set_emissive_color(rgb),
            4 => m.set_emissive_power(a),
            5 => m.set_specular_exponent(a),
            6 => m.set_opacity(a),
            7 => (a.fract() == 0.0 && a.abs() <= 1e6)
                .then(|| m.set_illumination(a as i32))
                .flatten(),
            8 => m.set_fresnel_exp(a),
            9 => m.set_fresnel_max(a),
            10 => m.set_fresnel_min(a),
            11 => m.set_roughness(a),
            12 => m.set_metallic(a),
            13 => m.set_anisotropy(a),
            14 => a.is_finite().then(|| m.specular_workflow = a != 0.0),
            15 => m.set_texture_scale(a, b),
            16 => id(a).map(|v| m.label.class_id = v),
            17 => id(a).map(|v| m.label.instance_id = v),
            18 => (a.fract() == 0.0 && a >= 0.0)
                .then(|| BsdfType::ALL.get(a as usize).copied())
                .flatten()
                .map(|t| m.set_bsdf(t)),
            _ => None,
        };
        done.is_some() as u32
    })
}

/// Writes the 36 values of a row of the assets-material table, without its
/// step: Ka, Kd, Ks, Ke, emissive power, Ns, opacity, illumination,
/// Fresnel exponent, maximum and minimum, roughness, metallic, anisotropy,
/// workflow, texture scale, class id, instance id, BSDF type, GetUseHapke
/// and the seven Hapke parameters.
#[no_mangle]
pub extern "C" fn visual_material_get() -> usize {
    let row = MATERIAL.with_borrow(|m| {
        let mut r = Vec::with_capacity(VALUES);
        for v in [m.ambient, m.diffuse, m.specular, m.emissive] {
            r.extend([v.x, v.y, v.z]);
        }
        r.extend([
            m.emissive_power,
            m.specular_exponent,
            m.opacity,
            m.illumination as f64,
            m.fresnel_exp,
            m.fresnel_max,
            m.fresnel_min,
            m.roughness,
            m.metallic,
            m.anisotropy,
            m.specular_workflow as u8 as f64,
            m.texture_scale[0],
            m.texture_scale[1],
            m.label.class_id as f64,
            m.label.instance_id as f64,
            BsdfType::ALL.iter().position(|&t| t == m.bsdf).unwrap_or(0) as f64,
            m.use_hapke() as u8 as f64,
        ]);
        r.extend(m.hapke_parameters);
        r
    });
    DATA.with(|d| d.replace(row));
    VALUES
}

/// Sets the file name of texture map `map` (TextureMap order) from the
/// input bytes. Returns 1, or 0 for an unknown map, an empty, too long or
/// non-UTF-8 name.
#[no_mangle]
pub extern "C" fn visual_material_set_texture(map: u32) -> u32 {
    let Some(&map) = TextureMap::ALL.get(map as usize) else {
        return 0;
    };
    let name = INPUT.with_borrow(|bytes| {
        (bytes.len() <= MAX_TEXTURE_NAME)
            .then(|| String::from_utf8(bytes.clone()).ok())
            .flatten()
    });
    let Some(name) = name else { return 0 };
    MATERIAL
        .with_borrow_mut(|m| m.set_texture_file(map, &name))
        .is_some() as u32
}

/// Copies the file name of texture map `map` to the input buffer and
/// returns its length in bytes, 0 when unset; `u32::MAX` for an unknown map.
#[no_mangle]
pub extern "C" fn visual_material_texture(map: u32) -> u32 {
    let Some(&map) = TextureMap::ALL.get(map as usize) else {
        return u32::MAX;
    };
    let name = MATERIAL.with_borrow(|m| m.texture_file(map).to_owned());
    let n = name.len() as u32;
    INPUT.with(|p| p.replace(name.into_bytes()));
    n
}

/// SetHapkeParameters(w, b, c, B_s0, h_s, phi, theta_p). Returns 1, or 0
/// with the material unchanged for a value that is not finite.
#[no_mangle]
pub extern "C" fn visual_material_set_hapke(
    w: f64,
    b: f64,
    c: f64,
    bs0: f64,
    hs: f64,
    phi: f64,
    theta: f64,
) -> u32 {
    MATERIAL
        .with_borrow_mut(|m| m.set_hapke_parameters([w, b, c, bs0, hs, phi, theta]))
        .is_some() as u32
}

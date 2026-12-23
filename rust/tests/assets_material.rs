//! Defaults, setters and getters of ChVisualMaterial against
//! src/tests/rust/assets-material.sh, through rays::Material.
use chrono_rs::{
    math::Vec3,
    rays::{BsdfType, Material, TextureMap, MAX_TEXTURE_NAME},
};

fn row(step: u32, m: &Material) -> Vec<f64> {
    let c = |v: Vec3| [v.x, v.y, v.z];
    let mut r = vec![step as f64];
    for v in [m.ambient, m.diffuse, m.specular, m.emissive] {
        r.extend(c(v));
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
        BsdfType::ALL.iter().position(|&t| t == m.bsdf).unwrap() as f64,
        // GetUseHapke reads false even after SetBSDF(HAPKE), as in C++.
        m.use_hapke() as u8 as f64,
    ]);
    r.extend(m.hapke_parameters);
    r
}

fn rgb(r: f64, g: f64, b: f64) -> Vec3 {
    Vec3::new(r, g, b)
}

fn rows() -> Vec<Vec<f64>> {
    let mut out = vec![];
    let mut m = Material::default();
    out.push(row(0, &m));
    m.set_ambient_color(rgb(0.1, 0.3, 0.7)).unwrap();
    m.set_diffuse_color(rgb(0.9, 0.5, 0.25)).unwrap();
    m.set_specular_color(rgb(0.6, 0.6, 0.4)).unwrap();
    m.set_emissive_color(rgb(0.05, 0.2, 0.8)).unwrap();
    m.set_emissive_power(3.5).unwrap();
    m.set_specular_exponent(250.).unwrap();
    m.set_opacity(0.35).unwrap();
    m.set_illumination(7).unwrap();
    m.set_fresnel_exp(12.5).unwrap();
    m.set_fresnel_max(0.8).unwrap();
    m.set_fresnel_min(0.1).unwrap();
    m.set_roughness(0.45).unwrap();
    m.set_metallic(0.3).unwrap();
    m.set_anisotropy(0.6).unwrap();
    m.specular_workflow = false;
    m.set_texture_scale(2.5, 0.75).unwrap();
    m.label.class_id = 12;
    m.label.instance_id = 345;
    out.push(row(1, &m));
    let before = m.clone();
    assert!(m.set_ambient_color(rgb(1.5, 0., 0.)).is_none());
    assert!(m.set_diffuse_color(rgb(-0.1, 0., 0.)).is_none());
    assert!(m.set_specular_color(rgb(0., 2., 0.)).is_none());
    assert!(m.set_emissive_color(rgb(0., 0., -1.)).is_none());
    assert!(m.set_specular_exponent(1001.).is_none());
    assert!(m.set_opacity(1.2).is_none());
    assert!(m.set_illumination(11).is_none() && m.set_illumination(-1).is_none());
    assert_eq!(m, before);
    out.push(row(2, &m));
    m.set_fresnel_exp(0.2).unwrap();
    m.set_fresnel_max(1.7).unwrap();
    m.set_fresnel_min(-0.4).unwrap();
    m.set_roughness(0.).unwrap();
    m.set_metallic(3.).unwrap();
    m.set_anisotropy(-2.).unwrap();
    out.push(row(3, &m));
    m.set_fresnel_exp(5000.).unwrap();
    m.set_roughness(2.).unwrap();
    m.set_metallic(-1.).unwrap();
    m.set_anisotropy(1.5).unwrap();
    m.set_specular_exponent(0.).unwrap();
    m.set_opacity(0.).unwrap();
    m.set_illumination(0).unwrap();
    m.set_illumination(10).unwrap();
    out.push(row(4, &m));
    m.set_bsdf(BsdfType::Hapke);
    m.set_hapke_parameters([0.3, 0.25, 0.6, 1.1, 0.06, 0.4, 0.35])
        .unwrap();
    out.push(row(5, &m));
    m.set_bsdf(BsdfType::VdbVol);
    assert!(m
        .set_hapke_parameters([f64::NAN, 0., 0., 0., 0., 0., 0.])
        .is_none());
    out.push(row(6, &m));
    m.set_emissive_power(-1.5).unwrap();
    m.set_specular_exponent(1000.00001).unwrap();
    m.set_opacity(1.00000001).unwrap();
    m.set_ambient_color(rgb(1.00000001, 0.5, -1e-50)).unwrap();
    out.push(row(7, &m));
    out
}

#[test]
fn material_matches_chrono() {
    let expected: Vec<Vec<f64>> = include_str!("assets-material.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let actual = rows();
    assert_eq!(actual.len(), expected.len());
    // C++ stores single precision values and the port rounds the same way:
    // the values agree to the bit.
    for (a, e) in actual.iter().zip(&expected) {
        assert_eq!(a, e);
    }
}

#[test]
fn texture_files() {
    let mut m = Material::default();
    for map in TextureMap::ALL {
        assert_eq!(m.texture_file(map), "");
    }
    m.set_texture_file(TextureMap::Kd, "textures/bluewhite.png")
        .unwrap();
    m.set_texture_file(TextureMap::AmbientOcclusion, "ao.png")
        .unwrap();
    assert_eq!(m.texture_file(TextureMap::Kd), "textures/bluewhite.png");
    assert_eq!(m.texture_file(TextureMap::AmbientOcclusion), "ao.png");
    assert_eq!(m.texture_file(TextureMap::Ks), "");
    assert!(m.set_texture_file(TextureMap::Ks, "").is_none());
    assert!(m
        .set_texture_file(TextureMap::Ks, &"x".repeat(MAX_TEXTURE_NAME + 1))
        .is_none());
    m.set_texture_file(TextureMap::Ks, &"x".repeat(MAX_TEXTURE_NAME))
        .unwrap();
    assert!(m.set_emissive_power(f64::NAN).is_none() && m.set_fresnel_max(f64::NAN).is_none());
}

#[test]
fn bsdf_types_keep_the_cpp_order() {
    // ChVisualBSDFType values 0 to 10.
    let order = [
        BsdfType::Diffuse,
        BsdfType::Specular,
        BsdfType::Dielectric,
        BsdfType::Glossy,
        BsdfType::SimplePrincipled,
        BsdfType::Principled,
        BsdfType::Hapke,
        BsdfType::Retroreflective,
        BsdfType::Vdb,
        BsdfType::VdbHapke,
        BsdfType::VdbVol,
    ];
    assert_eq!(BsdfType::ALL, order);
    let mut m = Material::default();
    for t in order {
        m.set_bsdf(t);
        assert_eq!(m.bsdf, t);
    }
}

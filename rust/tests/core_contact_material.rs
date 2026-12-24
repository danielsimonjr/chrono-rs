//! Replay ChContactMaterialCompositeNSC and ChContactMaterialCompositeSMC,
//! the material defaults and ChContactMaterialData::CreateMaterial.
//! Every value is a sum, product, quotient or minimum of single-precision
//! numbers, which IEEE 754 rounds identically everywhere: the tolerance is
//! zero.
use chrono_rs::physics::contact_material::{
    CombineLaw, CompositeNsc, CompositeSmc, CompositionLaws, CompositionStrategy, ContactMaterial,
    ContactMaterialData, ContactMaterialNsc, ContactMaterialSmc, ContactMethod, DefaultComposition,
    SurfaceFriction,
};

const TOLERANCE: f64 = 0.;

fn rows() -> Vec<Vec<f64>> {
    include_str!("core-contact-material.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn friction(v: &[f64]) -> SurfaceFriction {
    SurfaceFriction {
        static_friction: v[0] as f32,
        sliding_friction: v[1] as f32,
        rolling_friction: v[2] as f32,
        spinning_friction: v[3] as f32,
        restitution: v[4] as f32,
    }
}

fn nsc(v: &[f64]) -> ContactMaterialNsc {
    let f = |i: usize| v[i] as f32;
    ContactMaterialNsc {
        friction: friction(v),
        cohesion: f(5),
        dampingf: f(6),
        compliance: f(7),
        compliance_t: f(8),
        compliance_rolling: f(9),
        compliance_spinning: f(10),
    }
}

fn smc(v: &[f64]) -> ContactMaterialSmc {
    let f = |i: usize| v[i] as f32;
    ContactMaterialSmc {
        friction: friction(v),
        young_modulus: f(5),
        poisson_ratio: f(6),
        constant_adhesion: f(7),
        adhesion_mult_dmt: f(8),
        adhesion_s_perko: f(9),
        kn: f(10),
        kt: f(11),
        gn: f(12),
        gt: f(13),
    }
}

fn nsc_values(m: &ContactMaterialNsc) -> Vec<f32> {
    let f = &m.friction;
    vec![
        f.static_friction,
        f.sliding_friction,
        f.rolling_friction,
        f.spinning_friction,
        f.restitution,
        m.cohesion,
        m.dampingf,
        m.compliance,
        m.compliance_t,
        m.compliance_rolling,
        m.compliance_spinning,
    ]
}

fn smc_values(m: &ContactMaterialSmc) -> Vec<f32> {
    let f = &m.friction;
    vec![
        f.static_friction,
        f.sliding_friction,
        f.rolling_friction,
        f.spinning_friction,
        f.restitution,
        m.young_modulus,
        m.poisson_ratio,
        m.constant_adhesion,
        m.adhesion_mult_dmt,
        m.adhesion_s_perko,
        m.kn,
        m.kt,
        m.gn,
        m.gt,
    ]
}

fn compare(label: &str, actual: &[f32], expected: &[f64]) {
    assert_eq!(actual.len(), expected.len(), "{label}");
    for (k, (&a, &e)) in actual.iter().zip(expected).enumerate() {
        assert!(
            (f64::from(a) - e).abs() <= TOLERANCE,
            "{label} field {k}: {a} vs {e}"
        );
    }
}

fn custom() -> CompositionLaws {
    use CombineLaw::{Max, Mean, Min, Sum};
    CompositionLaws([Max, Sum, Mean, Max, Min, Sum, Min, Max])
}

#[test]
fn composites_match_cpp() {
    let rows = rows();
    assert_eq!(rows.len(), 102);
    let mut counts = [0; 4];
    for (n, row) in rows.iter().enumerate() {
        let tag = row[0] as usize;
        counts[tag] += 1;
        let laws = if row[1] == 0. {
            CompositionLaws::default()
        } else {
            custom()
        };
        let strategies: Vec<&dyn CompositionStrategy> = if row[1] == 0. {
            vec![&DefaultComposition, &laws]
        } else {
            vec![&laws]
        };
        match tag {
            0 => {
                assert_eq!(row.len(), 37);
                let (a, b) = (nsc(&row[4..15]), nsc(&row[15..26]));
                for s in &strategies {
                    let c = CompositeNsc::new(*s, &a, &b).unwrap();
                    compare(&format!("row {n}"), &c.values(), &row[26..]);
                }
            }
            1 => {
                assert_eq!(row.len(), 45);
                let (a, b) = (smc(&row[4..18]), smc(&row[18..32]));
                for s in &strategies {
                    let c = CompositeSmc::new(*s, &a, &b).unwrap();
                    compare(&format!("row {n}"), &c.values(), &row[32..]);
                }
            }
            2 => {
                assert_eq!(row.len(), 4 + 11 + 14 + 8 + 8 + 2 * 25 + 4);
                compare(
                    "NSC",
                    &nsc_values(&ContactMaterialNsc::default()),
                    &row[4..15],
                );
                compare(
                    "SMC",
                    &smc_values(&ContactMaterialSmc::default()),
                    &row[15..29],
                );
                let plain = ContactMaterialData::default();
                let d = &row[37..45];
                let data = ContactMaterialData {
                    mu: d[0] as f32,
                    cr: d[1] as f32,
                    young: d[2] as f32,
                    poisson: d[3] as f32,
                    kn: d[4] as f32,
                    gn: d[5] as f32,
                    kt: d[6] as f32,
                    gt: d[7] as f32,
                };
                for (label, x, at) in [("default data", plain, 29), ("data", data, 37)] {
                    let v = [x.mu, x.cr, x.young, x.poisson, x.kn, x.gn, x.kt, x.gt];
                    compare(label, &v, &row[at..at + 8]);
                }
                for (k, x) in [plain, data].iter().enumerate() {
                    let at = 45 + 25 * k;
                    let Some(ContactMaterial::Nsc(m)) = x.create_material(ContactMethod::Nsc)
                    else {
                        panic!("NSC creation")
                    };
                    compare("created NSC", &nsc_values(&m), &row[at..at + 11]);
                    let Some(ContactMaterial::Smc(m)) = x.create_material(ContactMethod::Smc)
                    else {
                        panic!("SMC creation")
                    };
                    compare("created SMC", &smc_values(&m), &row[at + 11..at + 25]);
                }
                let code = |m: ContactMethod| f64::from(u8::from(m == ContactMethod::Smc));
                let methods = [
                    ContactMaterial::default_material(ContactMethod::Nsc).method(),
                    ContactMaterial::default_material(ContactMethod::Smc).method(),
                    data.create_material(ContactMethod::Nsc).unwrap().method(),
                    data.create_material(ContactMethod::Smc).unwrap().method(),
                ];
                assert_eq!(methods.map(code).as_slice(), &row[95..]);
                assert_eq!(ContactMaterialNsc::METHOD, ContactMethod::Nsc);
                assert_eq!(ContactMaterialSmc::METHOD, ContactMethod::Smc);
            }
            3 => {
                let mut zeros = CompositeNsc::default().values().to_vec();
                zeros.extend(CompositeSmc::default().values());
                compare("composite defaults", &zeros, &row[4..]);
            }
            _ => panic!("tag {tag}"),
        }
    }
    assert_eq!(counts, [50, 50, 1, 1]);
}

#[test]
fn each_law_reaches_its_own_members() {
    // Replacing one law changes exactly the members that it governs.
    let a = nsc(&[
        0.3, 0.25, 0.001, 0.002, 0.7, 5., 0.01, 1e-5, 2e-5, 3e-4, 4e-4,
    ]);
    let b = nsc(&[0.9, 0.8, 0.004, 0.0005, 0.1, 0.5, 0.03, 2e-7, 0., 1e-3, 0.]);
    let base = CompositeNsc::new(&DefaultComposition, &a, &b)
        .unwrap()
        .values();
    let expected: [&[usize]; 5] = [&[0, 1, 2, 3], &[5], &[4], &[6], &[7, 8, 9, 10]];
    for (law, members) in expected.iter().enumerate() {
        let mut laws = CompositionLaws::default();
        laws.0[law] = CombineLaw::Max;
        if law == 4 {
            laws.0[law] = CombineLaw::Min;
        }
        let c = CompositeNsc::new(&laws, &a, &b).unwrap().values();
        let changed: Vec<usize> = (0..11).filter(|&i| c[i] != base[i]).collect();
        assert_eq!(&changed, members, "law {law}");
    }
}

#[test]
fn system_contact_method_follows_the_contact_law() {
    use chrono_rs::{
        math::Vec3,
        physics::{Smc, System},
    };
    // ChSystem::GetContactMethod: a new System is a ChSystemNSC.
    let mut sys = System::new(Vec3::ZERO);
    assert_eq!(sys.contact_method(), Some(ContactMethod::Nsc));
    assert!(sys.set_smc(Some(Smc::default())));
    assert_eq!(sys.contact_method(), Some(ContactMethod::Smc));
    // The linear penalty law is neither method.
    sys.set_spring_damper();
    assert_eq!(sys.contact_method(), None);
    assert!(sys.set_nsc(Some(Default::default())));
    assert_eq!(sys.contact_method(), Some(ContactMethod::Nsc));
}

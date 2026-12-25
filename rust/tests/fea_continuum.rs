//! Replays src/tests/rust/fea-continuum.sh: ChContinuumElastic, ChContinuumPlasticVonMises and
//! ChContinuumDruckerPrager of ChContinuumMaterial.h. Each row holds the operation code, the argument
//! count, the arguments and the outputs of the compiled classes; the operations are listed in the
//! generator, and fea-continuum-K.json is the ArchiveOutJSON of material K.
use chrono_rs::fea::elements::{
    ContinuumDruckerPrager, ContinuumElastic, ContinuumElastoplastic, ContinuumMaterial,
    ContinuumVonMises,
};
use chrono_rs::variables::canonical_archive;

const CSV: &str = include_str!("fea-continuum.csv");
const ARCHIVES: [&str; 3] = [
    include_str!("fea-continuum-0.json"),
    include_str!("fea-continuum-1.json"),
    include_str!("fea-continuum-2.json"),
];
// Every output is a closed form of a few operations, in the C++ order except the
// six-term dot products of the Drucker-Prager return (summed left to right here,
// by Eigen in its own order): 64 ulps of the largest value of the row bound them.
const ULPS: f64 = 64. * f64::EPSILON;

fn rows() -> Vec<(u32, Vec<f64>, Vec<f64>)> {
    CSV.lines()
        .map(|line| {
            let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
            let n = 2 + v[1] as usize;
            (v[0] as u32, v[2..n].to_vec(), v[n..].to_vec())
        })
        .collect()
}

fn materials() -> (ContinuumElastic, ContinuumVonMises, ContinuumDruckerPrager) {
    let mut el = ContinuumElastic::new(200., 0.3, 7800.).unwrap();
    el.set_rayleigh_damping_alpha(0.1).unwrap();
    el.set_rayleigh_damping_beta(0.02).unwrap();
    let vm = ContinuumVonMises::new(150., 0.25, 2000., 0.01, 0.02).unwrap();
    let dp = ContinuumDruckerPrager::new(100., 0.2, 1800., 0.05, 0.3, 0.1).unwrap();
    (el, vm, dp)
}

fn elastic_of(
    k: usize,
    m: &(ContinuumElastic, ContinuumVonMises, ContinuumDruckerPrager),
) -> ContinuumElastic {
    [m.0, *m.1.elastic(), *m.2.elastic()][k]
}

fn six(v: &[f64]) -> [f64; 6] {
    v.try_into().unwrap()
}

fn compare(label: &str, got: &[f64], want: &[f64], worst: &mut f64) {
    assert_eq!(got.len(), want.len(), "{label}");
    let scale = want.iter().fold(1e-300f64, |a, x| a.max(x.abs()));
    for (i, (g, w)) in got.iter().zip(want).enumerate() {
        let error = (g - w).abs() / scale;
        *worst = worst.max(error);
        assert!(error <= ULPS, "{label}[{i}]: {g} vs {w}");
    }
}

fn elastic_dump(e: &ContinuumElastic) -> Vec<f64> {
    let mut out = vec![
        e.young_modulus(),
        e.poisson_ratio(),
        e.shear_modulus(),
        e.lame_first_param(),
    ];
    out.extend(e.stress_strain_matrix().iter().flatten());
    out
}

#[test]
fn replays_the_compiled_continuum_materials() {
    let m = materials();
    let mut worst = 0f64;
    let rows = rows();
    for (op, args, want) in &rows {
        let label = format!("op {op} {args:?}");
        let got: Vec<f64> = match op {
            0 => {
                let mut e = elastic_of(args[0] as usize, &m);
                e.set_compiled_quirks(true);
                let mut out = vec![
                    e.density(),
                    e.young_modulus(),
                    e.poisson_ratio(),
                    e.shear_modulus(),
                    e.lame_first_param(),
                    e.bulk_modulus(),
                    e.p_wave_modulus(),
                    e.rayleigh_damping_alpha(),
                    e.rayleigh_damping_beta(),
                ];
                out.extend(e.stress_strain_matrix().iter().flatten());
                out
            }
            1 => {
                let mut e = ContinuumElastic::new(200., 0.3, 7800.).unwrap();
                let mut out = Vec::new();
                e.set_young_modulus(250.).unwrap();
                out.extend(elastic_dump(&e));
                e.set_poisson_ratio(0.35).unwrap();
                out.extend(elastic_dump(&e));
                e.set_shear_modulus(100.).unwrap();
                out.extend(elastic_dump(&e));
                e.set_density(900.).unwrap();
                out.push(e.density());
                out
            }
            2 => {
                let e = elastic_of(args[0] as usize, &m);
                let stress = e.compute_elastic_stress(six(&args[1..]));
                let mut out = stress.to_vec();
                out.extend(e.compute_elastic_strain(stress));
                out
            }
            3 => {
                let p: &dyn ContinuumElastoplastic = if args[0] == 1. { &m.1 } else { &m.2 };
                let t = |i: usize| six(&args[1 + 6 * i..7 + 6 * i]);
                let stress = p.elastic().compute_elastic_stress(t(0));
                let mut out = vec![p.compute_yield_function(stress)];
                out.extend(p.compute_plastic_strain_flow(t(0)));
                out.extend(p.compute_return_mapping(t(1), t(2), t(3)));
                out
            }
            4 if args[0] == 1. => {
                let mut v = ContinuumVonMises::new(150., 0.25, 2000., 0.01, 0.02).unwrap();
                let mut out = vec![v.elastic_yield(), v.plastic_yield(), v.plastic_flow_rate()];
                v.set_elastic_yield(0.015).unwrap();
                v.set_plastic_yield(0.03).unwrap();
                v.set_plastic_flow_rate(2.5).unwrap();
                out.extend([v.elastic_yield(), v.plastic_yield(), v.plastic_flow_rate()]);
                out
            }
            4 => {
                let mut d = ContinuumDruckerPrager::new(100., 0.2, 1800., 0.05, 0.3, 0.1).unwrap();
                let dump = |d: &ContinuumDruckerPrager| {
                    vec![
                        d.elastic_yield(),
                        d.internal_friction(),
                        d.dilatancy(),
                        d.hardening_limit(),
                        d.hardening_speed(),
                        d.plastic_flow_rate(),
                    ]
                };
                let mut out = dump(&d);
                d.set_elastic_yield(0.06).unwrap();
                d.set_internal_friction(0.25).unwrap();
                d.set_dilatancy(0.05).unwrap();
                d.set_hardening_limit(0.08).unwrap();
                d.set_hardening_speed(0.3).unwrap();
                d.set_plastic_flow_rate(1.5).unwrap();
                out.extend(dump(&d));
                d.set_from_mohr_coulomb(0.5, 0.02, true).unwrap();
                out.extend([d.internal_friction(), d.elastic_yield()]);
                d.set_from_mohr_coulomb(0.5, 0.02, false).unwrap();
                out.extend([d.internal_friction(), d.elastic_yield()]);
                out
            }
            // See defaults_base_class_and_overwritten_matrix.
            5..=7 => continue,
            _ => panic!("unknown operation {op}"),
        };
        compare(&label, &got, want, &mut worst);
    }
    assert_eq!(rows.len(), 40);
    println!(
        "fea-continuum: {} rows, largest error {worst:e} of the row scale",
        rows.len()
    );
}

#[test]
fn reads_and_writes_the_compiled_archives() {
    let (el, vm, dp) = materials();
    assert_eq!(el.archive_json("material"), canonical_archive(ARCHIVES[0]));
    assert_eq!(vm.archive_json("material"), canonical_archive(ARCHIVES[1]));
    assert_eq!(dp.archive_json("material"), canonical_archive(ARCHIVES[2]));
    let mut e = ContinuumElastic::default();
    e.read_archive(ARCHIVES[0], "material").unwrap();
    assert_eq!(e, el);
    let mut v = ContinuumVonMises::new(1., 0., 1., 0., 0.).unwrap();
    v.read_archive(ARCHIVES[1], "material").unwrap();
    assert_eq!(v, vm);
    let mut d = ContinuumDruckerPrager::new(1., 0., 1., 0., 0., 0.).unwrap();
    d.read_archive(ARCHIVES[2], "material").unwrap();
    assert_eq!(d, dp);
    // Each class refuses the archive of another, with the material unchanged.
    let before = d;
    assert!(d.read_archive(ARCHIVES[1], "material").is_none());
    assert!(d.read_archive(ARCHIVES[2], "other").is_none());
    assert!(d
        .read_archive(
            &ARCHIVES[2].replace("\"m_poisson\"\t: 0.2", "\"m_poisson\"\t: 0.5"),
            "material"
        )
        .is_none());
    assert!(d
        .read_archive(&ARCHIVES[2].replace("m_alpha", "m_beta"), "material")
        .is_none());
    assert_eq!(d, before);
    assert!(e.read_archive(ARCHIVES[2], "material").is_none());
    assert_eq!(e, el);
    assert!(el.archive_json("").is_none());
    assert!(el.archive_json(&"n".repeat(65)).is_none());
    // Reading an archive keeps the quirk setting of the material.
    let mut q = ContinuumElastic::default();
    q.set_compiled_quirks(true);
    q.read_archive(ARCHIVES[0], "material").unwrap();
    assert!(q.compiled_quirks());
    // A round trip of the own archive.
    let mut copy = ContinuumDruckerPrager::new(1., 0., 1., 0., 0., 0.).unwrap();
    copy.read_archive(&dp.archive_json("x").unwrap(), "x")
        .unwrap();
    assert_eq!(copy, dp);
}

#[test]
fn refuses_invalid_constants_with_the_state_unchanged() {
    assert!(ContinuumElastic::new(0., 0.3, 1.).is_none());
    assert!(ContinuumElastic::new(1., 0.5, 1.).is_none());
    assert!(ContinuumElastic::new(1., 0.3, -1.).is_none());
    assert!(ContinuumVonMises::new(1., 0.3, 1., f64::NAN, 0.).is_none());
    assert!(ContinuumDruckerPrager::new(1., 0.3, 1., 0., f64::INFINITY, 0.).is_none());
    let (mut el, mut vm, mut dp) = materials();
    let (e0, v0, d0) = (el, vm, dp);
    assert!(el.set_young_modulus(-1.).is_none());
    assert!(el.set_poisson_ratio(0.5).is_none());
    assert!(el.set_poisson_ratio(-1.).is_none());
    // G = E / 3 gives ν = 0.5, the incompressible limit; G = E / 4 gives ν = 1.
    assert!(el.set_shear_modulus(200. / 3.).is_none());
    assert!(el.set_shear_modulus(50.).is_none());
    assert!(el.set_density(-1.).is_none());
    assert!(el.set_rayleigh_damping_alpha(-0.1).is_none());
    assert!(el.set_rayleigh_damping_beta(f64::NAN).is_none());
    assert_eq!(el, e0);
    assert!(vm.set_elastic_yield(f64::NAN).is_none());
    assert!(vm.set_plastic_yield(f64::INFINITY).is_none());
    assert!(vm.set_plastic_flow_rate(f64::NAN).is_none());
    assert!(vm.elastic_mut().set_young_modulus(0.).is_none());
    assert_eq!(vm, v0);
    assert!(dp.set_internal_friction(f64::NAN).is_none());
    assert!(dp.set_dilatancy(f64::NAN).is_none());
    assert!(dp.set_hardening_limit(f64::NAN).is_none());
    assert!(dp.set_hardening_speed(f64::NAN).is_none());
    assert!(dp.set_from_mohr_coulomb(f64::NAN, 1., true).is_none());
    assert!(dp
        .set_from_mohr_coulomb(0.5, f64::INFINITY, false)
        .is_none());
    assert_eq!(dp, d0);
}

#[test]
fn defaults_base_class_and_overwritten_matrix() {
    let mut worst = 0.;
    let head = |e: &ContinuumElastic| vec![e.density(), e.young_modulus(), e.poisson_ratio()];
    let row = |op: u32, k: usize| {
        let mut found = rows().into_iter().filter(|r| r.0 == op);
        found.nth(k).unwrap()
    };
    let v = ContinuumVonMises::default();
    let mut got = head(v.elastic());
    got.extend([v.elastic_yield(), v.plastic_yield(), v.plastic_flow_rate()]);
    assert_eq!(got, row(5, 0).2);
    assert_eq!(Some(v), ContinuumVonMises::new(1e7, 0.4, 1000., 0.1, 0.2));
    let d = ContinuumDruckerPrager::default();
    let mut got = head(d.elastic());
    got.extend([d.elastic_yield(), d.internal_friction(), d.dilatancy()]);
    got.extend([d.hardening_limit(), d.hardening_speed()]);
    got.push(d.plastic_flow_rate());
    assert_eq!(got, row(5, 1).2);
    let same = ContinuumDruckerPrager::new(1e7, 0.4, 1000., 0.1, 0.5, 0.);
    assert_eq!(Some(d), same);

    let mut e = ContinuumElastic::new(200., 0.3, 7800.).unwrap();
    let mut matrix = e.stress_strain_matrix();
    matrix[0][1] = 12.5;
    e.set_stress_strain_matrix(matrix).unwrap();
    let mut got = e.stress_strain_matrix().concat();
    let stress = e.compute_elastic_stress([1e-3, 0., 0., 0., 0., 0.]);
    e.set_density(900.).unwrap();
    got.extend(e.stress_strain_matrix().concat());
    // Refused values keep the matrix.
    matrix[2][3] = f64::NAN;
    assert!(e.set_stress_strain_matrix(matrix).is_none());
    assert!(e.set_poisson_ratio(0.6).is_none());
    assert_eq!(e.stress_strain_matrix()[0][1], 12.5);
    e.set_poisson_ratio(0.3).unwrap();
    got.extend(e.stress_strain_matrix().concat());
    got.extend(stress);
    compare("overwritten", &got, &row(6, 0).2, &mut worst);

    let mut base = ContinuumMaterial::default();
    let mut got = vec![base.density()];
    base.set_density(1234.5).unwrap();
    got.push(base.density());
    assert_eq!(got, row(7, 0).2);
    let text = include_str!("fea-continuum-3.json");
    assert_eq!(
        base.archive_json("material"),
        canonical_archive(text),
        "the archive of the base class"
    );
    let mut copy = ContinuumMaterial::default();
    copy.read_archive(text, "material").unwrap();
    assert_eq!(copy, base);
    for (bad, name) in [
        (text.to_string(), "other"),
        (text.replace("1234.5", "-1"), "material"),
        (text.replace(": 0", ": 1"), "material"),
        (text.replace("m_density", "m_mass"), "material"),
        (ARCHIVES[0].to_string(), "material"),
    ] {
        assert!(copy.read_archive(&bad, name).is_none(), "{bad}");
    }
    assert!(copy.set_density(f64::NAN).is_none() && copy.set_density(-1.).is_none());
    assert_eq!(copy, base);
    assert!(ContinuumMaterial::new(f64::INFINITY).is_none());
    assert!(base.archive_json("").is_none());
}

#[test]
fn closed_forms_of_the_laws() {
    let (el, vm, dp) = materials();
    // The stress of a pure shear strain is 2 G times it; the inverse law recovers the strain.
    let g = el.shear_modulus();
    assert_eq!(
        el.compute_elastic_stress([0., 0., 0., 0., 0., 1e-3]),
        [0., 0., 0., 0., 0., 2. * g * 1e-3]
    );
    let strain = [1e-3, -2e-4, 3e-4, 1e-4, -5e-5, 2e-4];
    let back = el.compute_elastic_strain(el.compute_elastic_stress(strain));
    for (a, b) in back.iter().zip(strain) {
        assert!((a - b).abs() < 1e-18);
    }
    // A hydrostatic strain has no Von Mises flow; a uniaxial one above the yield flows along its deviator.
    assert_eq!(
        vm.compute_plastic_strain_flow([0.1, 0.1, 0.1, 0., 0., 0.]),
        [0.; 6]
    );
    let flow = vm.compute_plastic_strain_flow([0.03, 0., 0., 0., 0., 0.]);
    // Von Mises of the uniaxial strain is 0.03; the factor is (0.03 - 0.01) / 0.03 on the deviator (0.02, -0.01, -0.01).
    let f = (0.03 - 0.01) / 0.03;
    for (a, b) in flow
        .iter()
        .zip([0.02 * f, -0.01 * f, -0.01 * f, 0., 0., 0.])
    {
        assert!((a - b).abs() < 1e-17, "{flow:?}");
    }
    assert_eq!(
        vm.compute_return_mapping(
            [0.01, 0., 0., 0., 0., 0.],
            [0.02, 0., 0., 0., 0., 0.],
            [0.; 6]
        ),
        flow
    );
    // Drucker-Prager: the yield function of a hydrostatic stress p is 3 α p - yield.
    assert!((dp.compute_yield_function([1., 1., 1., 0., 0., 0.]) - (0.9 - 0.05)).abs() < 1e-15);
    // A pure shear stress τ: √J2 = τ.
    assert!((dp.compute_yield_function([0., 0., 0., 0., 0., 2.]) - (2. - 0.05)).abs() < 1e-15);
    // Far on the hydrostatic side, the return goes to the apex: the flow is the strain less that of the vertex.
    let strain = [0.01, 0.01, 0.01, 0., 0., 0.];
    let vertex = 0.05 / 0.9;
    let vertex_strain = dp
        .elastic()
        .compute_elastic_strain([vertex, vertex, vertex, 0., 0., 0.]);
    let flow = dp.compute_return_mapping(strain, [0.; 6], [0.; 6]);
    for i in 0..6 {
        assert!((flow[i] - (strain[i] - vertex_strain[i])).abs() < 1e-18);
    }
    // Between the two tests: I1 = 1 and √J2 = 1 give I1 α - √J2 α² - yield = 0.16 > 0, so the return goes to the
    // apex although I1 α - √J2 α - yield < 0.
    let strain = dp
        .elastic()
        .compute_elastic_strain([4. / 3., -2. / 3., 1. / 3., 0., 0., 0.]);
    let apex = dp.compute_return_mapping(strain, [0.; 6], [0.; 6]);
    for i in 0..6 {
        assert!(
            (apex[i] - (strain[i] - vertex_strain[i])).abs() < 1e-18,
            "{apex:?}"
        );
    }
    // Below the yield there is no flow.
    assert_eq!(
        dp.compute_return_mapping([1e-6, 0., 0., 0., 0., 0.], [0.; 6], [0.; 6]),
        [0.; 6]
    );
    assert_eq!(
        dp.compute_plastic_strain_flow([1e-6, 0., 0., 0., 0., 0.]),
        [0.; 6]
    );
    // The P-wave modulus: E (1 - ν) / ((1 + ν)(1 - 2ν)) = 200 · 0.7 / (1.3 · 0.4); the compiled quirk multiplies by
    // (1 - 2ν) instead (ChContinuumMaterial.h:100).
    let mut e = el;
    assert!((e.p_wave_modulus() - 140. / 0.52).abs() < 1e-12);
    e.set_compiled_quirks(true);
    assert!(e.compiled_quirks());
    assert!((e.p_wave_modulus() - 200. * 0.7 / 1.3 * 0.4).abs() < 1e-12);
    // A tensor that is not finite gives no finite flow.
    assert!(vm
        .compute_yield_function([f64::NAN, 0., 0., 0., 0., 0.])
        .is_nan());
}

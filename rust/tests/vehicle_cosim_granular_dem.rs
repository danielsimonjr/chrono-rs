//! ChVehicleCosimTerrainNodeGranularDEM against the host reference of
//! src/tests/rust/vehicle-cosim-granular-dem.sh (vehicle-cosim-granular-dem.csv):
//! the specification reads, the `float` sampling of `Construct`, the initial
//! height, the packing density and the material coefficients of grain and
//! mesh contacts, for five specifications. The class itself needs a CUDA
//! device; its physics is the DEM of chrono_rs::dem, compared with the
//! granular OMP node in vehicle_cosim_granular_compare.rs.
use chrono_rs::physics::contact_material::ContactMaterialSmc;
use chrono_rs::vehicle_cosim::*;

const TABLE: &str = include_str!("vehicle-cosim-granular-dem.csv");

/// Tolerances, declared before any comparison. The C++ samplers run in
/// `float`; the Rust ones in double on the same `float` inputs, rounded to
/// `float` at the end: a position may differ by one unit in the last place
/// of a `float` (6e-8 m below 1 m), and the height with it.
const POSITION: f64 = 1.2e-7; // m
/// Packing density: the height enters a quotient (relative).
const DENSITY: f64 = 1e-6;

fn unhex(hex: &str) -> String {
    let bytes: Vec<u8> = (0..hex.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
        .collect();
    String::from_utf8(bytes).unwrap()
}

fn rows(kind: &str, case: usize) -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .filter(|l| l.starts_with(kind))
        .map(|l| {
            l.split(',')
                .skip(1)
                .map(|v| v.parse::<f64>().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] as usize == case)
        .collect()
}

/// The contact material of data/vehicle/cosim/tire/RigidTire_mesh_coarse.json.
fn tire_material() -> ContactMaterialSmc {
    let mut m = ContactMaterialSmc::default();
    assert!(m.friction.set_friction(0.9));
    m.friction.restitution = 0.1;
    m.young_modulus = 2e7;
    m.poisson_ratio = 0.3;
    m.kn = 2e5;
    m.gn = 40.;
    m.kt = 2e5;
    m.gt = 20.;
    m
}

#[test]
fn host_statements_match_the_compiled_replay() {
    let specs: Vec<String> = TABLE
        .lines()
        .filter(|l| l.starts_with("J,"))
        .map(|l| unhex(l.rsplit(',').next().unwrap()))
        .collect();
    assert_eq!(specs.len(), 5);
    let mut worst = [0f64; 2];
    for (case, spec) in specs.iter().enumerate() {
        let s = &rows("S", case)[0];
        let mut t = GranularDemTerrain::from_json(spec, true).unwrap();
        let mode = match t.tangential {
            DemFriction::Frictionless => 0.,
            DemFriction::SingleStep => 1.,
            DemFriction::MultiStep => 2.,
        };
        assert_eq!(mode, s[1], "case {case}: friction mode");
        let [r, delta, dim_z] = t.construct_lengths();
        assert_eq!(
            [dim_z, r, delta],
            [s[3], s[4], s[5]],
            "case {case}: lengths"
        );
        assert_eq!(
            t.grain_coefficients().to_vec(),
            s[9..14].to_vec(),
            "case {case}"
        );
        let mesh = t.mesh_coefficients(&tire_material()).unwrap();
        assert_eq!(mesh.to_vec(), s[14..19].to_vec(), "case {case}: mesh");
        let points = t.sample().unwrap();
        let expected = rows("P", case);
        assert_eq!(points.len(), s[2] as usize, "case {case}: count");
        assert_eq!(points.len(), expected.len());
        for (p, e) in points.iter().zip(&expected) {
            for (a, b) in [p.x, p.y, p.z].iter().zip(&e[2..5]) {
                worst[0] = worst[0].max((a - b).abs());
                assert!((a - b).abs() <= POSITION, "case {case}: {a} vs {b}");
            }
        }
        t.construct().unwrap();
        let h = Terrain::init_height(&t);
        worst[0] = worst[0].max((h - s[6]).abs());
        assert!(
            (h - s[6]).abs() <= POSITION,
            "case {case}: height {h} vs {}",
            s[6]
        );
        let (eta, depth) = t.packing_density().unwrap();
        assert!((depth - s[7]).abs() <= POSITION, "case {case}: depth");
        let rel = ((eta - s[8]) / s[8]).abs();
        worst[1] = worst[1].max(rel);
        assert!(
            rel <= DENSITY,
            "case {case}: packing density {eta} vs {}",
            s[8]
        );
    }
    println!(
        "measured: position {:e} m, packing density {:e}",
        worst[0], worst[1]
    );
}

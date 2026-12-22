//! Replay the simulation units and the subdomain partition of ChSystemDem_impl
//! against the C++ functions compiled on the host (`dem-units.sh`).
use chrono_rs::{
    dem::{
        units::{SimulationUnits, UnitSettings},
        Material,
    },
    math::Vec3,
};

// The port rounds as the compiled C++ does, except in the cube root of the
// Hertz length unit: the port uses its own cube root, which differs from the
// cbrt of a C library in the last bit for some inputs. That bit reaches the
// other units and the f32 positions. Floats must agree within a few units in
// the last place (ulp) of their own type; integers and counts must be equal.
// Cases whose length unit has the bits of the table must match exactly. In
// the other cases the largest differences against the glibc build of the
// table are 3 ulp of f64 and 2 ulp of f32.
const MAX_ULPS_F64: u64 = 4;
const MAX_ULPS_F32: u64 = 3;

// The distance in ulp between two f64 values of the same sign.
fn ulps64(a: f64, b: f64) -> u64 {
    let key = |v: f64| {
        let bits = v.to_bits() as i64;
        if bits < 0 {
            i64::MIN - bits
        } else {
            bits
        }
    };
    key(a).abs_diff(key(b))
}

// The distance in ulp between two values that the C++ stores as float.
fn ulps32(a: f64, b: f64) -> u64 {
    assert_eq!(b as f32 as f64, b, "{b:e} is not a float");
    let key = |v: f64| {
        let bits = (v as f32).to_bits() as i32 as i64;
        if bits < 0 {
            i32::MIN as i64 - bits
        } else {
            bits
        }
    };
    key(a).abs_diff(key(b))
}

// The kinds of the fields of [outputs], in order.
#[derive(Clone, Copy, PartialEq)]
enum Field {
    F64,
    F32,
    Integer,
}

fn fields() -> Vec<Field> {
    use Field::*;
    let mut kinds = vec![F64; 6];
    kinds.extend([F32, Integer]);
    kinds.extend([F32; 3 + 2 + 16]);
    kinds.extend([Integer; 1 + 3 + 3 + 3 + 3]);
    kinds.push(F32);
    kinds
}

// Check one value of the table and return its distance in ulp. Without
// `loose`, the bits must be equal.
fn check(kind: Field, actual: f64, expected: f64, loose: bool, what: &str) -> u64 {
    let (ulps, bound) = match kind {
        Field::F64 => (ulps64(actual, expected), MAX_ULPS_F64),
        Field::F32 => (ulps32(actual, expected), MAX_ULPS_F32),
        Field::Integer => (u64::from(actual != expected) * u64::MAX, 0),
    };
    let bound = if loose { bound } else { 0 };
    assert!(ulps <= bound, "{what}: {actual:e} vs {expected:e}");
    ulps
}

fn settings(c: &[f64]) -> UnitSettings {
    let v = |k: usize| Vec3::new(c[k], c[k + 1], c[k + 2]);
    let material = |k: usize| Material {
        young: c[k],
        poisson: c[k + 2],
        restitution: c[k + 4],
    };
    UnitSettings {
        radius: c[0],
        density: c[1],
        size: v(2),
        origin: v(5),
        gravity: v(8),
        step: c[11],
        psi: (c[12] as u32, c[13] as u32, c[14]),
        min_length: c[15] != 0.,
        material_law: c[16] != 0.,
        normal_stiffness: [c[17], c[18]],
        tangential: [c[19], c[20]],
        normal_damping: [c[21], c[22]],
        tangential_damping: [c[23], c[24]],
        materials: [material(25), material(26)],
        cohesion: c[31],
        adhesion: c[32],
        rolling: [c[33], c[34]],
        mesh: (c[35] != 0.).then(|| {
            let mesh = Material {
                young: c[37],
                poisson: c[38],
                restitution: 0.,
            };
            (c[36], mesh)
        }),
        compiled_quirks: true,
    }
}

fn outputs(u: &SimulationUnits) -> Vec<f64> {
    let mut out = vec![u.mass, u.time, u.length, u.velocity, u.force, u.torque];
    let f = |v: &[f32]| v.iter().map(|&x| x as f64).collect::<Vec<_>>();
    out.extend(f(&[u.step]));
    out.push(u.radius as f64);
    out.extend(f(&u.gravity));
    out.extend(f(&[u.cohesion, u.adhesion]));
    for pair in [
        u.normal_stiffness,
        u.tangential_stiffness,
        u.normal_damping,
        u.tangential_damping,
        u.young,
        u.shear,
        u.restitution,
        u.rolling,
    ] {
        out.extend(f(&pair));
    }
    out.push(u.subdomain_count().unwrap() as f64);
    out.extend(u.subdomains.map(|n| n as f64));
    out.extend(u.subdomain_size.map(|n| n as f64));
    out.extend(u.frame.map(|n| n as f64));
    out.extend(u.extent().map(|n| n as f64));
    out.push(u.inertia_by_radius as f64);
    out
}

#[test]
fn units_partition_and_positions_match_cpp() {
    let mut units = None;
    let mut grains = Vec::new();
    // The X and Z query coordinates of the points of the current case.
    let mut coordinates: Vec<[f32; 2]> = Vec::new();
    let (mut cases, mut points, mut queries) = (0, 0, 0);
    // The largest distances in ulp of f64 and f32 values.
    let mut largest = [0; 2];
    let (mut loose, mut loose_cases) = (false, 0);
    for line in include_str!("dem-units.csv").lines() {
        let (kind, rest) = line.split_once(',').unwrap();
        let values: Vec<f64> = rest.split(',').map(|v| v.parse().unwrap()).collect();
        if kind == "0" {
            let u = SimulationUnits::new(&settings(&values[1..40])).unwrap();
            let expected = &values[40..];
            let actual = outputs(&u);
            assert_eq!(actual.len(), expected.len());
            // The length unit is the third output.
            loose = actual[2] != expected[2];
            loose_cases += usize::from(loose);
            for (k, ((a, e), kind)) in actual.iter().zip(expected).zip(fields()).enumerate() {
                let what = format!("case {}, field {k}", values[0]);
                let ulps = check(kind, *a, *e, loose, &what);
                let slot = usize::from(kind == Field::F32);
                largest[slot] = largest[slot].max(ulps);
            }
            units = Some(u);
            grains.clear();
            coordinates.clear();
            cases += 1;
            continue;
        }
        let u = units.as_ref().unwrap();
        if kind == "2" {
            // Counts at or above a threshold, then the largest and smallest Z.
            // The generator puts the thresholds of point k at its Z, the next
            // float above it and its X, in that order. The replay takes them
            // from the coordinates of the port, so that a difference of one
            // ulp in a coordinate cannot move a point across its threshold.
            let row = queries % 15;
            let [x, z] = coordinates[row / 3];
            let threshold = [z, z.next_up(), x][row % 3];
            check(Field::F32, threshold as f64, values[1], loose, "threshold");
            let counts = [2, 0].map(|axis| u.count_at_or_above(&grains, axis, threshold).unwrap());
            assert_eq!(
                counts.map(|n| n as f64),
                [values[2], values[3]],
                "case {}",
                values[0]
            );
            let [low, high] = u.range(&grains, 2).unwrap();
            for (a, e) in [high, low].into_iter().zip(&values[4..6]) {
                largest[1] = largest[1].max(check(Field::F32, a as f64, *e, loose, "range"));
            }
            queries += 1;
            continue;
        }
        let local = u.local(Vec3::new(values[1], values[2], values[3])).unwrap();
        assert_eq!(local.subdomain as f64, values[4]);
        assert_eq!(
            local.offset.map(|n| n as f64),
            [values[5], values[6], values[7]]
        );
        let back = u.position(local).unwrap();
        let query = [0, 2].map(|axis| u.coordinate(local, axis).unwrap());
        coordinates.push(query);
        for (a, e) in back.into_iter().chain(query).zip(&values[8..13]) {
            let what = format!("case {}, point", values[0]);
            largest[1] = largest[1].max(check(Field::F32, a as f64, *e, loose, &what));
        }
        grains.push(local);
        points += 1;
    }
    assert_eq!((cases, points, queries), (8, 40, 120));
    eprintln!(
        "{loose_cases} of {cases} cases have another length unit; \
         largest differences: {} ulp of f64, {} ulp of f32",
        largest[0], largest[1]
    );
    let u = units.unwrap();
    assert_eq!(u.count_at_or_above(&[], 2, 0.), None);
    assert_eq!(u.range(&[], 2), None);
    assert_eq!(u.range(&grains, 3), None);
}

#[test]
fn the_documented_wall_compliance_differs_only_with_two_poisson_ratios() {
    let rows: Vec<Vec<f64>> = include_str!("dem-units.csv")
        .lines()
        .filter(|l| l.starts_with("0,"))
        .map(|l| l.split(',').skip(1).map(|v| v.parse().unwrap()).collect())
        .collect();
    for row in rows {
        let quirk = settings(&row[1..40]);
        let documented = UnitSettings {
            compiled_quirks: false,
            ..quirk
        };
        let [s, w] = quirk.materials;
        let differs = quirk.material_law && quirk.mesh.is_none() && s.poisson != w.poisson;
        let (a, b) = (
            SimulationUnits::new(&quirk).unwrap(),
            SimulationUnits::new(&documented).unwrap(),
        );
        assert_eq!(a != b, differs, "case {}", row[0]);
    }
}

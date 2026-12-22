//! Replay the simulation units and the subdomain partition of ChSystemDem_impl
//! against the C++ functions compiled on the host (`dem-units.sh`).
use chrono_rs::{
    dem::{
        units::{SimulationUnits, UnitSettings},
        Material,
    },
    math::Vec3,
};

// Values derived in f64 differ from C++ only by the order of libm roundings.
// Every value stored as f32 or an integer must match exactly.
const RELATIVE: f64 = 1e-12;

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
    let (mut cases, mut points) = (0, 0);
    for line in include_str!("dem-units.csv").lines() {
        let (kind, rest) = line.split_once(',').unwrap();
        let values: Vec<f64> = rest.split(',').map(|v| v.parse().unwrap()).collect();
        if kind == "0" {
            let u = SimulationUnits::new(&settings(&values[1..40])).unwrap();
            let expected = &values[40..];
            let actual = outputs(&u);
            assert_eq!(actual.len(), expected.len());
            for (k, (a, e)) in actual.iter().zip(expected).enumerate() {
                let limit = if k < 6 { RELATIVE * e.abs() } else { 0. };
                assert!(
                    (a - e).abs() <= limit,
                    "case {}, field {k}: {a:e} vs {e:e}",
                    values[0]
                );
            }
            units = Some(u);
            cases += 1;
            continue;
        }
        let u = units.as_ref().unwrap();
        let local = u.local(Vec3::new(values[1], values[2], values[3])).unwrap();
        assert_eq!(local.subdomain as f64, values[4]);
        assert_eq!(
            local.offset.map(|n| n as f64),
            [values[5], values[6], values[7]]
        );
        let back = u.position(local).unwrap().map(|x| x as f64);
        assert_eq!(
            back,
            [values[8], values[9], values[10]],
            "case {}",
            values[0]
        );
        points += 1;
    }
    assert_eq!((cases, points), (8, 40));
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

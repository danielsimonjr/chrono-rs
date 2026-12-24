//! ChCascadeDoc::GetVolumeProperties on every scanned occurrence of
//! assembly.stp and of the robot of demo_CAS_robot, from cascade-mass.sh.
use chrono_rs::step;
use std::sync::OnceLock;

const FILES: [&str; 2] = [
    include_str!("../../data/cascade/assembly.stp"),
    include_str!("../../data/cascade/IRB7600_23_500_m2000_rev1_01_decorated.stp"),
];
const DENSITY: f64 = 1000.;

// OCCT is the reference only to the extent that its two integrations agree:
// ChCascadeDoc's default rule and the adaptive rule (Eps 1e-8) differ by up
// to 3.5e-4 of the volume on a robot part with extruded B-spline faces.
// Each value may differ from the adaptive one by twice that spread, plus
// FLOOR relative to its scale (1 m for centroids). The file declares an
// uncertainty of 1e-6 m; its vertices lie up to 9e-6 m off their curves
// and its trims up to 1.8e-6 m off their surfaces, so each kernel closes
// the shell differently: FLOOR is a tenth of the declared uncertainty. A
// floor of 1e-8 fails on the centroid of IRB…-9 (1.9e-8 m against a bound
// of 1.8e-8 m).
const SPREAD: f64 = 2.;
const FLOOR: f64 = 1e-7;
// The inertia bound uses the largest spread over the six tensor entries.

// Both files parsed once, with the work units of their volume integration.
fn parsed(file: usize) -> &'static (Vec<step::Shape>, usize) {
    static SHAPES: OnceLock<[(Vec<step::Shape>, usize); 2]> = OnceLock::new();
    &SHAPES.get_or_init(|| FILES.map(|f| step::parse_counted(f).unwrap()))[file]
}

fn shapes(file: usize) -> &'static [step::Shape] {
    &parsed(file).0
}

// The robot with 50 more solids on the shell of IRB…-6, as cascade_mass.mjs: the shell is measured once, so the
// import spends exactly the work units of the robot, and IRB…-6 holds 51 times its volume.
#[test]
fn a_shared_shell_is_measured_once() {
    let ids: Vec<String> = (0..50).map(|i| format!("#{}", 3_000_001 + i)).collect();
    let shared = FILES[1].replacen(
        "( #1024 ), #94 );",
        &format!("( #1024, {} ), #94 );", ids.join(", ")),
        1,
    );
    assert_ne!(shared, FILES[1]);
    let stop = shared.rfind("ENDSEC;").unwrap();
    let solids: String = ids
        .iter()
        .map(|id| format!("{id} = MANIFOLD_SOLID_BREP( 'x', #1920 );\n"))
        .collect();
    let text = format!("{}{solids}{}", &shared[..stop], &shared[stop..]);
    let (robot, robot_work) = parsed(1);
    let (after, work) = step::parse_counted(&text).unwrap();
    assert!(*robot_work > 0);
    assert_eq!(work, *robot_work);
    let six = robot.iter().position(|s| s.path.ends_with("-6")).unwrap();
    assert!((after[six].volume / robot[six].volume - 51.).abs() < 1e-9);
    eprintln!("robot work units {robot_work} of 40,000,000");
}

fn bound(default: f64, adaptive: f64, scale: f64) -> f64 {
    SPREAD * (default - adaptive).abs() + FLOOR * scale
}

#[test]
fn volume_properties_against_cascade_doc() {
    let rows: Vec<Vec<f64>> = include_str!("cascade-mass.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 43);
    let mut worst = [0f64; 3];
    for file in 0..FILES.len() {
        let shapes = shapes(file);
        let rows: Vec<_> = rows.iter().filter(|r| r[0] == file as f64).collect();
        assert_eq!(rows.len(), shapes.len());
        for (s, r) in shapes.iter().zip(rows) {
            assert_eq!(r.len(), 24);
            let p = s.mass_properties(DENSITY).unwrap();
            let volume = bound(r[2], r[13], r[13]);
            assert!(
                (s.volume - r[13]).abs() <= volume,
                "{} {} {}",
                s.path,
                s.volume,
                r[13]
            );
            assert!((p.mass - r[3]).abs() <= bound(r[2], r[13], r[13]) * DENSITY);
            worst[0] = worst[0].max((s.volume - r[13]).abs() / volume);
            for k in 0..3 {
                let c = bound(r[4 + k], r[14 + k], 1.);
                assert!(
                    (p.com[k] - r[14 + k]).abs() <= c,
                    "{} {k} ours {} default {} adaptive {} err {}",
                    s.path,
                    p.com[k],
                    r[4 + k],
                    r[14 + k],
                    r[23]
                );
                worst[1] = worst[1].max((p.com[k] - r[14 + k]).abs() / c);
            }
            // OCCT's inertia error shows across the tensor: on IRB…-4 its two
            // rules differ by 8e-5 relative on Ixx and by 1.5e-6 on Iyy,
            // where both miss the port by 6.4e-6. The port's closed forms
            // and its general integrator agreed there within 1e-13 relative
            // in a one-off check (forcing every face, too slow for a test),
            // so the bound uses the largest spread of the six entries.
            let scale = r[17..23].iter().fold(0f64, |m, x| m.max(x.abs()));
            let spread = (0..6).fold(0f64, |m, k| m.max((r[7 + k] - r[17 + k]).abs()));
            for (k, (i, j)) in [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)]
                .into_iter()
                .enumerate()
            {
                let tolerance = bound(spread, 0., scale);
                assert!(
                    (p.inertia[i][j] - r[17 + k]).abs() <= tolerance,
                    "{} {i}{j} ours {} default {} adaptive {}",
                    s.path,
                    p.inertia[i][j],
                    r[7 + k],
                    r[17 + k]
                );
                worst[2] = worst[2].max((p.inertia[i][j] - r[17 + k]).abs() / tolerance);
            }
        }
    }
    println!(
        "largest error over bound: volume {:.3} centroid {:.3} inertia {:.3}",
        worst[0], worst[1], worst[2]
    );
}

#[test]
fn cavity_is_removed() {
    // The base (IRB…-2) is a BREP_WITH_VOIDS: removing the void shell gives
    // OCCT's volume; adding it instead would exceed it by 3.5e-4 m³.
    let shapes = shapes(1);
    let base = &shapes[step::find_named(shapes, "Assem10/Assem4/IRB*", true, false).unwrap()[0].0];
    assert!((base.volume - 0.16203235).abs() < 1e-6, "{}", base.volume);
}

#[test]
fn report_largest_differences() {
    let rows: Vec<Vec<f64>> = include_str!("cascade-mass.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    let shapes = shapes(1);
    let (mut v, mut c, mut i) = (0f64, 0f64, 0f64);
    for (s, r) in shapes.iter().zip(rows.iter().filter(|r| r[0] == 1.)) {
        let p = s.mass_properties(DENSITY).unwrap();
        v = v.max((s.volume / r[13] - 1.).abs());
        c = c.max(
            (0..3)
                .map(|k| (p.com[k] - r[14 + k]).abs())
                .fold(0., f64::max),
        );
        let scale = r[17..23].iter().fold(0f64, |m, x| m.max(x.abs()));
        i = i.max(
            (0..6)
                .map(|k| {
                    let (a, b) = [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)][k];
                    (p.inertia[a][b] - r[17 + k]).abs() / scale
                })
                .fold(0., f64::max),
        );
    }
    println!("robot against adaptive OCCT: volume {v:.2e} relative, centroid {c:.2e} m, inertia {i:.2e} relative");
}

// Run beside box/ and cylinder/ from mesh-refresh.sh. Generate witnesses from
// the raw shape poses and dimensions, without using Bullet's cached points.
// Default: separated cores. --all runs the full scalar query on all 5760
// placements. --verbose prints unmatched witnesses in both modes.
use chrono_rs::{
    geometry::{ManifoldPoint, TrianglePair},
    math::{Frame, Quat, Vec3},
};
use std::fs::read_to_string;

fn xyz(row: &[f64], i: usize) -> Vec3 {
    Vec3::new(row[i], row[i + 1], row[i + 2])
}

// Independent evaluation with the traced Bullet basis, in its original order.
// The API under test instead receives the original double-precision pose.
fn transform(t: &[f64], base: usize, local: usize) -> Vec3 {
    let component = |i: usize| {
        let row = base + i * 3;
        let product = |j: usize| t[row + j] as f32 * t[local + j] as f32;
        f64::from(product(0) + product(1) + product(2) + t[base + 9 + i] as f32)
    };
    Vec3::new(component(0), component(1), component(2))
}

// cbtBoxShape and cbtCylinderShape subtract the default margin, adjust
// it to 10% of the smallest half extent, then install Chrono's full margin.
// Each setMargin first restores the previous shell in scalar precision.
fn core(cylinder: bool, envelope: f32, full: f32) -> Vec3 {
    let size = if cylinder {
        [0.1875, 0.1875, 0.25]
    } else {
        [0.25, 0.125, 0.1875]
    };
    let outer = size.map(|s| s + envelope);
    let safe = 0.1 * outer.into_iter().fold(f32::INFINITY, f32::min);
    let [x, y, z] = outer.map(|s| f64::from(s - 0.04 + 0.04 - safe + safe - full));
    Vec3::new(x, y, z)
}

fn check(dir: &str, cylinder: bool, all: bool, verbose: bool) -> bool {
    let input = read_to_string(format!("{dir}/raw.csv")).unwrap();
    let trace = read_to_string(format!("{dir}/trace.csv")).unwrap();
    let mut rows = vec![Vec::new(); input.lines().skip(1).count()];
    assert_eq!(rows.len(), 2880);
    for line in trace.lines().skip(1) {
        let t: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert!(t.len() == 48 && t.iter().all(|x| x.is_finite()));
        let events = &mut rows[t[0] as usize - 1];
        assert_eq!(t[1], events.len() as f64);
        events.push(t);
    }

    let x = 2. * Vec3::X;
    let y = 2. * Vec3::Y;
    let floor = [[Vec3::ZERO, x, y], [x, x + y, y]];
    let (mut started, mut retained, mut reported) = (0, 0, 0);
    let (mut missing, mut extra) = (0, 0);
    for (index, line) in input.lines().skip(1).enumerate() {
        let r: Vec<f64> = line
            .split(',')
            .skip(1)
            .map(|s| s.parse().unwrap())
            .collect();
        assert!(r.iter().all(|x| x.is_finite()));
        assert_eq!(r.len(), 23 + 11 * r[22] as usize);
        let (reverse, sweep, em, ep, bare, seam, safe) = (
            r[0] != 0.,
            r[1] as f32,
            r[2] as f32,
            r[3] as f32,
            r[4],
            r[5] != 0.,
            r[6] as f32,
        );
        // For these discrete fixture gaps alone this selects the separated
        // core cases (method 1). Other fixtures need a separate dispatch test.
        if !all && bare + f64::from(safe) <= 0. {
            continue;
        }
        let pose = Frame {
            position: xyz(&r, 7),
            rotation: Quat::new(r[13], r[14], r[15], r[16]),
        };
        let mesh_first = !reverse || seam;
        let (a, b) = if mesh_first {
            (Frame::IDENTITY, pose)
        } else {
            (pose, Frame::IDENTITY)
        };
        let mesh_margin = sweep + em;
        let primitive_margin = safe + ep;
        let threshold = f64::from(0.3 * mesh_margin.min(primitive_margin));
        let report_margin = f64::from(sweep) + f64::from(safe);
        let events = &mut rows[index];
        let mut count = 0;
        for (child, &triangle) in floor[..if seam { 2 } else { 1 }].iter().enumerate() {
            let pair = TrianglePair {
                triangle,
                mesh_frame: Frame::IDENTITY,
                primitive_frame: pose,
                half: core(cylinder, ep, primitive_margin),
                cylinder,
                mesh_first,
                mesh_margin: f64::from(mesh_margin),
                primitive_margin: f64::from(primitive_margin),
            };
            let candidate = if all {
                pair.scalar_contact(threshold)
            } else {
                pair.separated_contact(threshold)
            };
            let Some(c) = candidate else {
                continue;
            };
            // Match an unordered set since a compound can visit either child first.
            let Some(i) = events.iter().position(|t| {
                c.distance == t[3]
                    && c.normal_on_b == xyz(t, 15)
                    && c.point_a == xyz(t, 18)
                    && c.point_b == xyz(t, 21)
            }) else {
                // The pair query does not run the world's broad phase.
                if verbose {
                    eprintln!(
                        "{dir} trial {} child {child} extra d={} n={:?} A={:?} B={:?}",
                        index + 1,
                        c.distance,
                        c.normal_on_b,
                        c.point_a,
                        c.point_b
                    );
                }
                extra += 1;
                continue;
            };
            let t = events.swap_remove(i);
            assert_eq!(threshold, t[2]);
            assert_eq!(report_margin, t[8]);
            let cached =
                ManifoldPoint::from_world(a, b, c.point_a, c.point_b, c.normal_on_b).unwrap();
            assert_eq!(cached.local_a, xyz(&t, 9));
            assert_eq!(cached.local_b, xyz(&t, 12));
            let hit = cached.refresh(a, b, threshold, report_margin).unwrap();
            assert_eq!(hit.point_a, transform(&t, 24, 9));
            assert_eq!(hit.point_b, transform(&t, 36, 12));
            assert_eq!(hit.distance, t[4]);
            assert_eq!(hit.transverse_squared, t[5]);
            assert_eq!(hit.retained, t[7] == 0.);
            assert_eq!(hit.reported, t[7] == 0. && t[4] < t[8]);
            started += 1;
            retained += usize::from(hit.retained);
            count += usize::from(hit.reported);
        }
        if events.is_empty() {
            assert_eq!(count, r[22] as usize, "{dir} trial {}", index + 1);
        }
        if verbose {
            for t in events.iter() {
                eprintln!(
                    "{dir} trial {} ordinal {} missing d={} n={:?} A={:?} B={:?} input={:?}",
                    index + 1,
                    t[1],
                    t[3],
                    xyz(t, 15),
                    xyz(t, 18),
                    xyz(t, 21),
                    &r[..17]
                );
            }
        } else if !events.is_empty() && missing < 3 {
            eprintln!(
                "{dir} trial {} missed {} traced contacts",
                index + 1,
                events.len()
            );
        }
        missing += events.len();
        reported += count;
    }
    println!("{dir}: {started} matched, {retained} retained, {reported} reported, {missing} missing, {extra} extra");
    let expected = match (all, cylinder) {
        (true, false) => 2208,
        (true, true) => 2175,
        (false, false) => 1349,
        (false, true) => 1306,
    };
    (started, missing, extra) == (expected, 0, 0)
}

fn main() {
    let (mut all, mut verbose) = (false, false);
    for arg in std::env::args().skip(1) {
        match arg.as_str() {
            "--all" => all = true,
            "--verbose" => verbose = true,
            _ => panic!("expected --all or --verbose, got {arg}"),
        }
    }
    // Always print both summaries when diagnosing mismatched pairs.
    let boxes = check("box", false, all, verbose);
    let cylinders = check("cylinder", true, all, verbose);
    assert!(boxes && cylinders, "contact trace mismatch");
}

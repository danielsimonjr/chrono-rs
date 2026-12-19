// Run in a directory holding box/ and cylinder/ from mesh-refresh.sh.
use chrono_rs::{
    geometry::ManifoldPoint,
    math::{Frame, Quat, Vec3},
};
use std::fs::read_to_string;

fn vec3(x: &[f64], i: usize) -> Vec3 {
    Vec3::new(x[i], x[i + 1], x[i + 2])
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

fn check(dir: &str) {
    let input = read_to_string(format!("{dir}/raw.csv")).unwrap();
    let trace = read_to_string(format!("{dir}/trace.csv")).unwrap();
    let poses: Vec<_> = input
        .lines()
        .skip(1)
        .map(|line| {
            let x: Vec<f64> = line
                .split(',')
                .skip(1)
                .map(|s| s.parse().unwrap())
                .collect();
            assert!(x.iter().all(|v| v.is_finite()));
            let pose = Frame {
                position: vec3(&x, 7),
                rotation: Quat::new(x[13], x[14], x[15], x[16]),
            };
            assert!(x[0] == 0. || x[0] == 1.);
            assert_eq!(x.len(), 23 + 11 * x[22] as usize);
            (pose, x[0] == 1., x[22] as usize, x[5] == 1.)
        })
        .collect();
    assert_eq!(poses.len(), 2880);
    let mut counts = vec![0usize; poses.len()];
    let mut order = [[0usize; 2]; 2];
    let mut errors = [0usize; 8];
    let mut started = 0;
    let mut retained = 0;
    let mut last = 0;
    let mut ordinal = 0;
    for line in trace.lines().skip(1) {
        let t: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert!(t.len() == 48 && t.iter().all(|v| v.is_finite()));
        let trial = t[0] as usize;
        assert!(trial >= last && t[0] == trial as f64);
        if trial != last {
            ordinal = 0;
            last = trial;
        }
        assert_eq!(t[1], ordinal as f64);
        ordinal += 1;
        let (pose, reverse, _, seam) = poses[trial - 1];
        let origin = vec3(&t, 33);
        let other = vec3(&t, 45);
        // A compound (two-triangle) floor is first in both insertion orders.
        let primitive_first = reverse && !seam;
        order[reverse as usize][primitive_first as usize] += 1;
        let (a, b) = if primitive_first {
            (pose, Frame::IDENTITY)
        } else {
            (Frame::IDENTITY, pose)
        };
        let round = |p: Vec3| Vec3::new(p.x as f32 as f64, p.y as f32 as f64, p.z as f32 as f64);
        assert_eq!(origin, round(a.position));
        assert_eq!(other, round(b.position));

        let point = ManifoldPoint {
            local_a: vec3(&t, 9),
            local_b: vec3(&t, 12),
            normal_on_b: vec3(&t, 15),
        };
        let created =
            ManifoldPoint::from_world(a, b, vec3(&t, 18), vec3(&t, 21), point.normal_on_b).unwrap();
        assert_eq!(created.normal_on_b, point.normal_on_b);
        let result = created.refresh(a, b, t[2], t[8]).unwrap();
        let survives = t[7] == 0.;
        assert_eq!(t[6], if survives { 2. } else { 0. });
        let expected = [
            created.local_a == point.local_a,
            created.local_b == point.local_b,
            result.point_a == transform(&t, 24, 9),
            result.point_b == transform(&t, 36, 12),
            result.distance == t[4],
            result.transverse_squared == t[5],
            result.retained == survives,
            result.reported == (survives && t[4] < t[8]),
        ];
        for (field, ok) in expected.into_iter().enumerate() {
            if !ok {
                if errors[field] == 0 {
                    eprintln!(
                        "{dir} first mismatch {field} trial {trial} ordinal {}: {line}",
                        t[1]
                    );
                }
                errors[field] += 1;
            }
        }
        started += 1;
        retained += usize::from(result.retained);
        counts[trial - 1] += usize::from(result.reported);
    }
    let different = counts
        .iter()
        .zip(&poses)
        .filter(|(count, pose)| **count != pose.2)
        .count();
    println!("{dir}: {} trials {started} started {retained} retained {} reported, mismatches {errors:?}, {different} count differences. Order [normal/reverse][mesh/primitive first] {order:?}",poses.len(),counts.iter().sum::<usize>());
    assert_eq!(started, if dir == "box" { 2208 } else { 2175 });
    assert_eq!(errors, [0; 8]);
    assert_eq!(different, 0);
}

fn main() {
    for dir in ["box", "cylinder"] {
        check(dir);
    }
}

//! Replays sph-bce.csv, the BCE marker clouds of the real ChFsiFluidSystemSPH member functions
//! (src/tests/rust/sph-bce.sh, 64-bit Real): CreatePointsPlate, BoxContainer, BoxInterior,
//! BoxExterior, SphereInterior/Exterior, CylinderInterior/Exterior, TruncatedConeInterior/Exterior,
//! CylinderAnnulus and CreatePointsMesh (with a near-duplicate vertex), polar and Cartesian, with one to three layers, and
//! CreateFeaMesh1DBce and CreateFeaMesh2DBce on a cable and a folded shell strip with mixed
//! ownership, both cross-section patterns, all three normal patterns and averaged node directions.
//!
//! Tolerance, declared before the comparison: the marker count and order are exact and every
//! coordinate is within 1e-11 max(1, |reference|). The generators keep the operation order of
//! the C++ loops; sin and cos of the host library and the exact quarter turns of the box
//! container (against the upstream quaternions) differ in the last digits only.
use chrono_rs::{
    bce::{self, CablePattern, CableSegment, FlexMarker, ShellPattern, ShellTriangle},
    math::Vec3,
};
use std::collections::BTreeMap;

#[path = "common/sph_replay.rs"]
mod replay;
use replay::{rows, vec3, Replay};

const TOLERANCE: f64 = 1e-11;
static REPLAY: Replay = Replay::new(TOLERANCE);

#[derive(Default)]
struct Case {
    head: Vec<f64>,
    vertices: Vec<Vec3>,
    faces: Vec<[usize; 3]>,
    segments: Vec<CableSegment>,
    triangles: Vec<ShellTriangle>,
    points: Vec<Vec<f64>>,
}

fn cases() -> BTreeMap<usize, Case> {
    let mut cases: BTreeMap<usize, Case> = BTreeMap::new();
    for r in rows(include_str!("sph-bce.csv")) {
        let c = cases.entry(r[1] as usize).or_default();
        let flag = |x: f64| x != 0.0;
        match r[0] as i32 {
            1 | 3 | 8 | 9 => c.head = r,
            4 | 10 => c.vertices.push(vec3(&r[2..5])),
            5 => c.faces.push([r[2], r[3], r[4]].map(|x| x as usize)),
            11 => c.segments.push(CableSegment {
                nodes: [r[2] as usize, r[3] as usize],
                owns: [flag(r[4]), flag(r[5])],
            }),
            12 => c.triangles.push(ShellTriangle {
                nodes: [r[2], r[3], r[4]].map(|x| x as usize),
                owns_node: [r[5], r[6], r[7]].map(flag),
                owns_edge: [r[8], r[9], r[10]].map(flag),
            }),
            2 | 6 | 13 => c.points.push(r[2..].to_vec()),
            tag => panic!("unknown row {tag}"),
        }
    }
    cases
}

/// The Rust cloud of one shape case: row 1 is c, shape, spacing, layers, then six arguments.
fn shape(h: &[f64]) -> Option<Vec<Vec3>> {
    let (kind, spacing, layers) = (h[2] as i32, h[3], h[4] as usize);
    let a = &h[5..];
    let polar = |x: f64| x != 0.0;
    match kind {
        0 => bce::plate(a[0], a[1], spacing, layers),
        1 => bce::box_container(
            vec3(a),
            [a[3] as i32, a[4] as i32, a[5] as i32],
            spacing,
            layers,
        ),
        2 | 3 => bce::box_shell(vec3(a), spacing, layers, kind == 3),
        4 | 5 => bce::sphere(a[0], spacing, layers, kind == 5, polar(a[1]), true),
        6 | 7 => bce::cylinder(a[0], a[1], spacing, layers, kind == 7, polar(a[2])),
        8 | 9 => bce::cone(a[0], a[1], a[2], spacing, layers, kind == 9, polar(a[3])),
        10 => bce::annulus(a[0], a[1], a[2], spacing, polar(a[3])),
        _ => panic!("unknown shape {kind}"),
    }
}

fn flex(c: &Case) -> Option<Vec<FlexMarker>> {
    let h = &c.head;
    let (spacing, layers, average, pattern, center) =
        (h[2], h[3] as usize, h[4] != 0.0, h[5], h[6] != 0.0);
    if h[0] == 8.0 {
        let pattern = [CablePattern::Full, CablePattern::Star][pattern as usize];
        bce::cable(
            &c.vertices,
            &c.segments,
            average,
            pattern,
            center,
            spacing,
            layers,
        )
    } else {
        let pattern = [
            ShellPattern::Centered,
            ShellPattern::Outward,
            ShellPattern::Inward,
        ][pattern as usize];
        bce::shell(&c.vertices, &c.triangles, pattern, center, spacing, layers)
    }
}

fn compare(id: usize, actual: &[Vec<f64>], expected: &[Vec<f64>]) {
    assert_eq!(actual.len(), expected.len(), "case {id}: marker count");
    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        for (k, (&x, &y)) in a.iter().zip(e).enumerate() {
            REPLAY.close(x, y, &format!("case {id} marker {i} value {k}"));
        }
    }
}

#[test]
fn implicit_wheel_diagonal_preserves_the_two_rounded_coordinates() {
    // sph-run case 13. At binary64 π/4, sine rounds one ulp below cosine.
    let points = bce::cylinder(0.06, 0.04, 0.04, 4, false, true).unwrap();
    assert_eq!(points.len(), 26);
    let x = 0.042426406871192854;
    let y = 0.04242640687119285;
    assert_eq!(points[12], Vec3::new(x, y, -0.02));
    assert_eq!(points[13], Vec3::new(x, y, 0.02));
}

#[test]
fn bce_markers_match_the_upstream_generators() {
    let cases = cases();
    let mut seen = [0usize; 4];
    for (&id, c) in &cases {
        let actual: Vec<Vec<f64>> = match c.head[0] as i32 {
            1 => {
                seen[0] += 1;
                shape(&c.head)
                    .expect("valid shape")
                    .iter()
                    .map(|p| vec![p.x, p.y, p.z])
                    .collect()
            }
            3 => {
                seen[1] += 1;
                assert_eq!(c.vertices.len(), c.head[3] as usize);
                bce::mesh_interior(&c.vertices, &c.faces, c.head[2])
                    .expect("closed mesh")
                    .iter()
                    .map(|p| vec![p.x, p.y, p.z])
                    .collect()
            }
            tag => {
                seen[if tag == 8 { 2 } else { 3 }] += 1;
                flex(c)
                    .expect("valid mesh")
                    .iter()
                    .map(|m| {
                        let (p, q) = (m.position, m.coords);
                        vec![p.x, p.y, p.z, q.x, q.y, q.z, m.element as f64]
                    })
                    .collect()
            }
        };
        compare(id, &actual, &c.points);
    }
    assert_eq!(seen, [64, 3, 19, 24]);
    println!("largest relative error {:e}", REPLAY.largest());
}

#[test]
fn rejected_requests() {
    assert!(bce::plate(0.04, 1.0, 0.1, 1).is_none());
    assert!(bce::cylinder(0.4, 0.04, 0.1, 2, true, true).is_none());
    assert!(bce::cone(0.4, 0.5, 1.0, 0.1, 1, false, true).is_none());
    assert!(bce::annulus(0.3, 0.32, 1.0, 0.1, true).is_none());
    assert!(bce::sphere(0.5, 0.1, 0, false, true, false).is_none());
    // Scans above the candidate limit fail before their loops.
    assert!(bce::cylinder(100.0, 1.0, 0.001, 1, false, false).is_none());
    assert!(bce::cone(10.0, 0.0, 10.0, 0.001, 1, true, false).is_none());
    let tri = ShellTriangle {
        nodes: [0, 1, 2],
        owns_node: [true; 3],
        owns_edge: [true; 3],
    };
    let line = [Vec3::ZERO, Vec3::X, Vec3::new(2.0, 0.0, 0.0)];
    assert!(bce::shell(&line, &[tri], ShellPattern::Centered, false, 0.1, 1).is_none());
    assert!(bce::shell(
        &line,
        &[ShellTriangle {
            nodes: [0, 1, 3],
            ..tri
        }],
        ShellPattern::Centered,
        false,
        0.1,
        1
    )
    .is_none());
}

/// The exterior sphere inflates the radius and the count by the layers, and loses its poles where
/// that pole level rounds above the inflated radius (0.48 with spacing 0.1 and one layer).
#[test]
fn exterior_sphere_poles_follow_the_rounding() {
    for (radius, lost) in [(0.3_f64, false), (0.48, true)] {
        let n = (radius / 0.1).round();
        let delta = radius / n;
        let top = (n + 1.0) * delta;
        assert_eq!(top > radius + delta, lost);
        let poles = |quirks| {
            let p = bce::sphere(radius, 0.1, 1, true, false, quirks).unwrap();
            [top, -top].map(|z| p.contains(&Vec3::new(0.0, 0.0, z)))
        };
        assert_eq!(poles(false), [true, true], "radius {radius}");
        assert_eq!(poles(true), [!lost; 2], "radius {radius}");
    }
}

/// A Cartesian sphere keeps both pole markers by default; the compiled code loses them where
/// n (radius / n) rounds above the radius (0.457 with spacing 0.1), and only there.
#[test]
fn sphere_poles_follow_the_rounding() {
    for (radius, spacing) in [(0.3_f64, 0.1_f64), (0.457, 0.1)] {
        let n = (radius / spacing).round();
        let top = n * (radius / n);
        assert_eq!(top > radius, radius == 0.457);
        let poles = |quirks| {
            let p = bce::sphere(radius, spacing, 2, false, false, quirks).unwrap();
            [top, -top].map(|z| p.contains(&Vec3::new(0.0, 0.0, z)))
        };
        assert_eq!(poles(false), [true, true], "radius {radius}");
        assert_eq!(poles(true), [top <= radius; 2], "radius {radius}");
    }
}

#[test]
fn empty_cross_sections_return_at_once() {
    let nodes = [
        Vec3::ZERO,
        Vec3::new(1e3, 0.0, 0.0),
        Vec3::new(0.0, 1e3, 0.0),
    ];
    let seg = CableSegment {
        nodes: [0, 1],
        owns: [true; 2],
    };
    assert_eq!(
        bce::cable(&nodes, &[seg], false, CablePattern::Full, true, 1e-6, 1),
        Some(Vec::new())
    );
    let tri = ShellTriangle {
        nodes: [0, 1, 2],
        owns_node: [true; 3],
        owns_edge: [true; 3],
    };
    assert_eq!(
        bce::shell(&nodes, &[tri], ShellPattern::Centered, true, 1e-6, 1),
        Some(Vec::new())
    );
}

/// GetOrthogonalAxes switches to the world X axis beyond 0.9 on either side; GetProjectedAxes
/// projects the normal while its normal part is at least 1e-3 long.
#[test]
fn axis_thresholds() {
    for sign in [1.0, -1.0] {
        let x = Vec3::new(0.4, sign * 0.92, 0.0);
        let x = x * (1.0 / x.norm());
        let (y, z) = bce::orthogonal_axes(x);
        let near = |a: Vec3, b: Vec3| (a - b).norm() < 1e-15;
        assert!(near(z, Vec3::new(0.0, 0.0, -sign)));
        assert!(near(y, Vec3::new(sign * x.y, -sign * x.x, 0.0)));
        let x = Vec3::new(0.45, sign * 0.89, 0.0);
        let (_, z) = bce::orthogonal_axes(x * (1.0 / x.norm()));
        assert!(near(z, Vec3::Z));
    }
    let (y, z) = bce::projected_axes(Vec3::X, Vec3::new(1.0, 0.0, 0.005));
    assert_eq!((y, z), (Vec3::Z, -Vec3::Y));
    let (y, z) = bce::projected_axes(Vec3::X, Vec3::new(1.0, 0.0, 0.0009));
    assert_eq!((y, z), (Vec3::Y, Vec3::Z));
}

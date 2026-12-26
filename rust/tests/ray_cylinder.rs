//! Texture coordinates and tangents of cylinders against
//! `__intersection__cylinder_intersect` of `cylinder.cu` on the host
//! (`src/tests/rust/ray-cylinder.sh`), for cylinders that are higher and
//! lower than their radius.

use chrono_rs::{
    image::physical::WAVELENGTHS,
    math::{Frame, Vec3},
    rays::{Geometry, Object, Ray, Scene},
};

// The largest errors beside the bounds. The shader computes in f32.
const RANGE: f64 = 1e-5; // 1.0e-6
const UV: f64 = 2e-6; // 3.0e-7
const TANGENT: f64 = 1e-5; // 1.1e-6

fn rows() -> Vec<Vec<f64>> {
    include_str!("ray-cylinder.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

#[test]
fn surfaces_equal_the_shader() {
    let mut errors = [0f64; 3];
    let (mut wall, mut ends, mut misses) = (0, 0, 0);
    for r in rows().iter().filter(|r| r.len() > 3) {
        let object = Object::new(
            Geometry::Cylinder {
                radius: r[0],
                half_height: r[1],
            },
            Frame::IDENTITY,
        );
        let scene = Scene::new(vec![object], Vec::new(), [0.; 2]).unwrap();
        let at = |i: usize| Vec3::new(r[i], r[i + 1], r[i + 2]);
        let ray = Ray {
            origin: at(2),
            direction: at(5),
            time: 0.,
            near: 0.,
            far: 1e3,
            ignore: None,
        };
        let Some(hit) = scene.nearest(&ray) else {
            assert_eq!(r[8], -1.);
            misses += 1;
            continue;
        };
        let s = scene.surface(&ray, &hit).unwrap();
        // The shader gives both end disks the normal (0, 1, 0), and the wall
        // a tangent (y, 0, -x) that is not perpendicular to its normal.
        let end = s.normal.z.abs() > 0.5;
        let tangent = if end {
            assert_eq!(at(14), Vec3::Y);
            at(11)
        } else {
            assert_eq!([r[11], r[12], r[13]], [r[15], 0., -r[14]]);
            Vec3::new(-r[15], r[14], 0.)
        };
        *(if end { &mut ends } else { &mut wall }) += 1;
        for (k, (e, bound)) in [
            ((hit.range - r[8]).abs(), RANGE),
            ((s.uv[0] - r[9]).abs().max((s.uv[1] - r[10]).abs()), UV),
            ((s.tangent - tangent).norm(), TANGENT),
        ]
        .into_iter()
        .enumerate()
        {
            errors[k] = errors[k].max(e);
            assert!(e <= bound, "{k}: {e} in {r:?}");
        }
    }
    println!(
        "cylinder: range {:e}, uv {:e}, tangent {:e}",
        errors[0], errors[1], errors[2]
    );
    assert_eq!(misses, 16);
    assert_eq!(wall + ends, 144);
    assert!(wall > 40 && ends > 40);
}

#[test]
fn wavelengths_equal_the_compiled_ones() {
    assert_eq!(rows().last().unwrap(), &WAVELENGTHS);
}

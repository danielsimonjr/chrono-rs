//! GetCameraIntrinsicMatrix of ChCameraSensor and ChPhysCameraSensor against
//! camera-intrinsics.csv (src/tests/rust/camera-intrinsics.sh).
use chrono_rs::{
    camera::{sensor_fov, Lens, PhysCamera, PhysFilters},
    rays::ColorCamera,
};

// The C++ works in f32 and the table holds its exact values. Rust rounds the
// f64 tangent and arc tangent once to f32, the nearest float. glibc tanf is
// not always the nearest: tan(0.52359879f) = 0.577350288617 lies 2.979e-8
// above 0.57735026 and 2.981e-8 below 0.57735032, and tanf returns the upper
// one. That relative difference of up to 2^-23, plus the rounding of the
// product with width / 2, bounds an entry by twice the f32 epsilon.
const TOLERANCE: f32 = 2. * f32::EPSILON;
const RADIAL: [f64; 3] = [0.08, -0.02, 0.004];

fn rows() -> Vec<Vec<f64>> {
    include_str!("camera-intrinsics.csv")
        .lines()
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn lens(code: f64) -> Lens {
    [Lens::Pinhole, Lens::Fov, Lens::Radial(RADIAL)][code as usize]
}

fn assert_matrix(actual: [[f32; 3]; 3], expected: &[f64], context: &str) {
    for (i, (a, e)) in actual.as_flattened().iter().zip(expected).enumerate() {
        let e = *e as f32;
        assert!(
            (a - e).abs() <= TOLERANCE * e.abs(),
            "{context} entry {i}: {a} != {e}"
        );
    }
}

// GetHFOV, GetLensModelType and GetCameraDistortionCoefficients of both
// sensors: the camera keeps what it was built with.
#[test]
fn the_cameras_return_their_lens() {
    for code in [0., 1., 2.] {
        let camera = ColorCamera::new(64, 48, 1.2, lens(code)).unwrap();
        assert_eq!(camera.optics(), (1.2, lens(code)));
        let all = PhysFilters::default();
        let physical = PhysCamera::new(64, 48, lens(code), all, false, 30.).unwrap();
        assert_eq!(physical.lens(), lens(code));
    }
}

#[test]
fn compiled_matrices_match_for_every_lens() {
    let rows = rows();
    let mut counts = [0; 2];
    for row in &rows {
        let context = format!("{row:?}");
        if row[0] == 0. {
            let [w, h] = [row[2], row[3]].map(|v| v as u32);
            let k = lens(row[1])
                .intrinsic_matrix(w, h, row[4] as f32, true)
                .unwrap();
            assert_matrix(k, &row[5..14], &context);
            counts[0] += 1;
        } else {
            let [w, h] = [row[1], row[2]].map(|v| v as u32);
            let fov = sensor_fov(row[3] as f32, row[4] as f32).unwrap();
            let expected = row[5] as f32;
            assert!((fov - expected).abs() <= TOLERANCE * expected, "{context}");
            // The tangent near 90 degrees magnifies a one-unit difference of
            // the field of view: the matrix starts from the C++ value.
            let k = Lens::Pinhole
                .intrinsic_matrix(w, h, expected, true)
                .unwrap();
            assert_matrix(k, &row[6..15], &context);
            counts[1] += 1;
        }
    }
    assert_eq!(counts, [90, 25]);
}

#[test]
fn the_default_focal_length_is_the_slope_of_each_lens() {
    for row in rows().iter().filter(|row| row[0] == 0.) {
        let [w, h] = [row[2], row[3]].map(|v| v as u32);
        let fov = row[4] as f32;
        let lens = lens(row[1]);
        let k = lens.intrinsic_matrix(w, h, fov, false).unwrap();
        let tangent = f64::from(fov / 2.).tan() as f32;
        let focal = match lens {
            Lens::Fov => w as f32 / fov,
            _ => (w as f32 / 2.) / tangent,
        };
        // Only the focal length differs from the compiled matrix.
        let mut expected = row[5..14].to_vec();
        expected[0] = f64::from(focal);
        expected[4] = f64::from(focal);
        assert_matrix(k, &expected, &format!("{row:?}"));
        // The compiled and the documented value agree at 90 degrees only.
        let same = (row[5] as f32) == focal;
        assert_eq!(
            same,
            fov == std::f32::consts::FRAC_PI_2 && lens != Lens::Fov,
            "{row:?}"
        );
    }
}

// A pixel centre goes through the camera ray and back through K. The camera
// looks along +X with +Y to its left and +Z up; K has x right and y down from
// the top left corner, and the rows of ColorCamera start at the bottom.
#[test]
fn rays_of_the_camera_project_back_to_their_pixels() {
    let (width, height) = (64_usize, 48_usize);
    let fov = 1.2_f32;
    for lens in [Lens::Pinhole, Lens::Radial([0.; 3])] {
        let camera = ColorCamera::new(width, height, f64::from(fov), lens).unwrap();
        let k = lens
            .intrinsic_matrix(width as u32, height as u32, fov, false)
            .unwrap();
        for (column, row) in [(0, 0), (63, 47), (31, 12), (5, 40)] {
            let d = camera.ray(column as f64 + 0.5, row as f64 + 0.5).unwrap();
            let (x, y) = (-d.y / d.x, -d.z / d.x);
            let u = f64::from(k[0][0]) * x + f64::from(k[0][2]);
            let v = f64::from(k[1][1]) * y + f64::from(k[1][2]);
            assert!((u - (column as f64 + 0.5)).abs() < 1e-5, "{lens:?} {u}");
            assert!(
                (v - (height - row) as f64 + 0.5).abs() < 1e-5,
                "{lens:?} {v}"
            );
        }
    }
    // The FOV lens: a pixel next to the centre has the slope 1 / focal.
    let camera = ColorCamera::new(width, height, f64::from(fov), Lens::Fov).unwrap();
    let k = Lens::Fov
        .intrinsic_matrix(width as u32, height as u32, fov, false)
        .unwrap();
    let d = camera.ray(32.001, 24.).unwrap();
    let slope = -d.y / d.x / 0.001;
    assert!((slope * f64::from(k[0][0]) - 1.).abs() < 1e-5, "{slope}");
}

#[test]
fn the_physical_focal_length_is_the_lens_over_the_pixel_pitch() {
    for row in rows().iter().filter(|row| row[0] == 1.) {
        let [w, h] = [row[1], row[2]].map(|v| v as u32);
        let (sensor, focal) = (row[3] as f32, row[4] as f32);
        let k = Lens::Pinhole.intrinsic_matrix(w, h, sensor_fov(sensor, focal).unwrap(), false);
        let expected = f64::from(focal) * f64::from(w) / f64::from(sensor);
        let relative = (f64::from(k.unwrap()[0][0]) / expected - 1.).abs();
        assert!(relative < 1e-6, "{row:?} {relative}");
    }
}

#[test]
fn invalid_cameras_are_rejected() {
    let pi = std::f32::consts::PI;
    for fov in [0., -0.5, pi, 4., f32::NAN, f32::INFINITY] {
        assert!(
            Lens::Pinhole.intrinsic_matrix(4, 4, fov, false).is_none(),
            "{fov}"
        );
        assert!(
            Lens::Fov.intrinsic_matrix(4, 4, fov, true).is_none(),
            "{fov}"
        );
    }
    for (w, h) in [(0, 4), (4, 0), ((1 << 24) + 1, 1), (1, (1 << 24) + 1)] {
        assert!(Lens::Pinhole.intrinsic_matrix(w, h, 1., false).is_none());
    }
    assert!(Lens::Pinhole
        .intrinsic_matrix(1 << 24, 1 << 24, 1., false)
        .is_some());
    let unusable = Lens::Radial([0., f64::MAX, 0.]);
    assert!(unusable.intrinsic_matrix(4, 4, 1., false).is_none());
    for (sensor, focal) in [
        (0., 0.01),
        (0.01, 0.),
        (-1., 1.),
        (1., f32::NAN),
        (f32::INFINITY, 1.),
    ] {
        assert!(sensor_fov(sensor, focal).is_none());
    }
}

//! The edge-avoiding à-trous denoiser of the color cameras against a
//! converged image: a still room lit by an area light with diffuse bounces,
//! rendered at one sample per pixel and at 1024 (four seeds of 256).
use chrono_rs::{
    camera::{Denoiser, Lens},
    math::{Frame, Quat, Vec3},
    rays::{
        Background, ColorCamera, ColorPixel, Geometry, Integrator, Light, Lighting, Material,
        Object, Scene, Shot,
    },
};

// The denoised error is at most this part of the noisy one, and at most
// this part of the error of the same filter without albedo and normal.
const GAIN: f64 = 0.1;
const GUIDES: f64 = 0.6;
// With a finite color sigma the error stays above this part of the noisy one.
const KEPT: f64 = 0.9;

// The root mean square of the color differences over all channels.
fn rmse(a: &[ColorPixel], b: &[ColorPixel]) -> f64 {
    let sum: f64 = a
        .iter()
        .zip(b)
        .map(|(p, q)| (p.color - q.color).dot(p.color - q.color))
        .sum();
    (sum / (3 * a.len()) as f64).sqrt()
}

// A room 6 m deep with a red and a green wall, a sphere and a box, lit from
// the ceiling, with the camera at its open side.
fn room() -> (Scene, Shot, Lighting) {
    let slab = |half: [f64; 3], at: [f64; 3], material: usize| {
        let mut object = Object::new(
            Geometry::Box {
                half: Vec3::new(half[0], half[1], half[2]),
            },
            Frame::new(Vec3::new(at[0], at[1], at[2]), Quat::IDENTITY),
        );
        object.material = material;
        object
    };
    let mut sphere = Object::new(
        Geometry::Sphere { radius: 0.6 },
        Frame::new(Vec3::new(4., 0.9, -0.4), Quat::IDENTITY),
    );
    sphere.material = 3;
    let objects = vec![
        slab([4., 4., 0.1], [4., 0., -1.1], 0),
        slab([4., 4., 0.1], [4., 0., 2.1], 0),
        slab([0.1, 4., 2.], [6.1, 0., 0.5], 0),
        slab([4., 0.1, 2.], [4., 2.1, 0.5], 1),
        slab([4., 0.1, 2.], [4., -2.1, 0.5], 2),
        slab([0.5, 0.5, 0.5], [4.4, -0.9, -0.5], 0),
        sphere,
    ];
    let matte = |r: f64, g: f64, b: f64| Material {
        diffuse: Vec3::new(r, g, b),
        specular: Vec3::ZERO,
        ..Material::default()
    };
    let materials = vec![
        matte(0.75, 0.75, 0.75),
        matte(0.7, 0.1, 0.1),
        matte(0.1, 0.6, 0.1),
        matte(0.2, 0.3, 0.8),
    ];
    let scene = Scene::new(objects, materials, [0., 0.]).unwrap();
    let shot = Shot::still(Frame::new(Vec3::new(0., 0., 0.4), Quat::IDENTITY), 0., None);
    let lighting = Lighting {
        lights: vec![Light::Rectangle {
            position: Vec3::new(4., 0., 1.99),
            color: Vec3::splat(20.),
            range: 0.,
            constant: true,
            length: Vec3::new(1., 0., 0.),
            width: Vec3::new(0., -1., 0.),
        }],
        ambient: Vec3::ZERO,
        background: Background::Solid(Vec3::ZERO),
        ..Lighting::default()
    };
    (scene, shot, lighting)
}

#[test]
fn the_denoiser_moves_a_noisy_image_toward_the_converged_one() {
    let (scene, shot, lighting) = room();
    let mut noisy = ColorCamera::new(96, 64, 1.2, Lens::Pinhole).unwrap();
    noisy.integrator = Integrator::Path;
    noisy.indirect = true;
    noisy.gamma = 1.;
    // Four images of 256 samples, as one image may trace 2^21 rays.
    let mut converged = noisy;
    converged.factor = 16;
    let parts: Vec<_> = (100..104)
        .map(|seed| converged.render(&scene, &shot, &lighting, seed).unwrap())
        .collect();
    let mean = |images: &[Vec<ColorPixel>]| {
        let mut sum = images[0].clone();
        for image in &images[1..] {
            sum.iter_mut()
                .zip(image)
                .for_each(|(p, q)| p.color += q.color);
        }
        sum.iter_mut().for_each(|p| p.color /= images.len() as f64);
        sum
    };
    let reference = mean(&parts);
    // The noise left in the reference: the difference of two halves of 512
    // samples, over 2 for the mean of both.
    let left = rmse(&mean(&parts[..2]), &mean(&parts[2..])) / 2.;
    let image = noisy.render(&scene, &shot, &lighting, 7).unwrap();
    let before = rmse(&image, &reference);
    let filtered = |denoiser| {
        let mut camera = noisy;
        camera.denoiser = Some(denoiser);
        rmse(
            &camera.render(&scene, &shot, &lighting, 7).unwrap(),
            &reference,
        )
    };
    let after = filtered(Denoiser::default());
    let blind = filtered(Denoiser {
        sigma_albedo: f64::INFINITY,
        sigma_normal: f64::INFINITY,
        ..Denoiser::default()
    });
    // A finite color sigma keeps the outliers of one sample per pixel.
    let colored = filtered(Denoiser {
        sigma_color: 2.,
        ..Denoiser::default()
    });
    let average = reference
        .iter()
        .map(|p| p.color.x + p.color.y + p.color.z)
        .sum::<f64>()
        / (3 * reference.len()) as f64;
    println!("mean {average:.4}, rmse of 1 sample {before:.4}, denoised {after:.4}, without the guides {blind:.4}, with a color sigma of 2 {colored:.4}, noise of the reference {left:.4}");
    assert!(after <= GAIN * before && after <= GUIDES * blind && colored >= KEPT * before);
}

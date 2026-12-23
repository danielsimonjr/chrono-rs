//! The timed integrators TRANSIENT, MITRANSIENT and TIMEGATED of
//! ChCameraSensor.h:83. The compiled shaders dispatch none of them (see
//! optix_camera.rs); their estimators are checked against closed forms: the
//! bin of a single bounce and the sum over the bins equal to the steady image.
// The studios use the reader of the table only.
#[path = "common/studio.rs"]
mod studio;
#[allow(dead_code)]
#[path = "common/rays.rs"]
mod table;
use chrono_rs::{
    camera::Lens,
    math::{Frame, Quat, Vec3},
    rays::{
        Background, ColorCamera, Geometry, Integrator, Light, Lighting, Material, Object, Scene,
        Shot, TimeBins, LIGHT_SPEED, MAX_FILM,
    },
};
use studio::{camera, studios, Studio};

// The sum over the bins adds the same terms as the steady color in another
// order: rounding only.
const SUM: f64 = 1e-12;

// A wall facing the camera at x = 5 m and a point light at (0, 0, 2) m.
fn wall() -> (Scene, Shot, Lighting) {
    let wall = Object::new(
        Geometry::Box {
            half: Vec3::new(0.5, 50., 50.),
        },
        Frame::new(Vec3::new(5.5, 0., 0.), Quat::IDENTITY),
    );
    let matte = Material {
        specular: Vec3::ZERO,
        ..Material::default()
    };
    let scene = Scene::new(vec![wall], vec![matte], [0., 0.]).unwrap();
    let shot = Shot::still(Frame::new(Vec3::ZERO, Quat::IDENTITY), 0., None);
    let lighting = Lighting {
        lights: vec![Light::Point {
            position: LAMP,
            color: Vec3::new(1., 0.8, 0.6),
            range: 10.,
            constant: false,
        }],
        ambient: Vec3::ZERO,
        background: Background::Solid(Vec3::ZERO),
        ..Lighting::default()
    };
    (scene, shot, lighting)
}

const LAMP: Vec3 = Vec3::new(0., 0., 2.);

fn timed(integrator: Integrator, bins: TimeBins) -> ColorCamera {
    let mut camera = ColorCamera::new(9, 7, 1.2, Lens::Pinhole).unwrap();
    camera.integrator = integrator;
    camera.bins = bins;
    camera.gamma = 1.;
    camera
}

#[test]
fn a_single_bounce_falls_in_the_bin_of_its_path_length() {
    let (scene, shot, lighting) = wall();
    let seconds = TimeBins {
        start: 1e-8,
        width: 1e-10,
        count: 400,
    };
    let metres = TimeBins {
        start: 3.,
        width: 0.03,
        count: 400,
    };
    for (integrator, bins, scale) in [
        (Integrator::Transient, seconds, 1. / LIGHT_SPEED),
        (Integrator::MiTransient, metres, 1.),
    ] {
        let camera = timed(integrator, bins);
        let film = camera
            .render_transient(&scene, &shot, &lighting, 3)
            .unwrap();
        let steady = timed(Integrator::Path, bins)
            .render(&scene, &shot, &lighting, 3)
            .unwrap();
        assert_eq!(film.len(), 9 * 7 * 401);
        let mut checked = 0;
        for (i, pixel) in steady.iter().enumerate() {
            let bins_of_pixel = &film[401 * i..401 * (i + 1)];
            // The ray through the centre of the pixel hits the wall at x = 5.
            let d = camera
                .ray((i % 9) as f64 + 0.5, (i / 9) as f64 + 0.5)
                .unwrap();
            let hit = d * (5. / d.x);
            let length = hit.norm() + (hit - LAMP).norm();
            let k = (length * scale - bins.start) / bins.width;
            assert!((k - k.round()).abs() > 1e-6, "pixel {i} on a bin edge");
            let k = k.floor() as usize;
            for (j, v) in bins_of_pixel.iter().enumerate() {
                if j == k {
                    assert!(
                        (*v - pixel.color).norm() <= SUM * pixel.color.norm(),
                        "{integrator:?} {i}"
                    );
                    assert!(v.norm() > 0.);
                } else {
                    assert_eq!(
                        *v,
                        Vec3::ZERO,
                        "{integrator:?} pixel {i} bin {j} (expected {k})"
                    );
                }
            }
            checked += 1;
        }
        assert_eq!(checked, 63);
    }
}

#[test]
fn a_gate_keeps_the_paths_of_its_window() {
    let (scene, shot, lighting) = wall();
    let steady = timed(Integrator::Path, TimeBins::default())
        .render(&scene, &shot, &lighting, 3)
        .unwrap();
    // The paths through the pixel centres are 34.6 ns to 45.1 ns long.
    let open = TimeBins {
        start: 30e-9,
        width: 1e-9,
        count: 18,
    };
    let early = TimeBins {
        start: 0.,
        width: 1e-9,
        count: 30,
    };
    let gated = timed(Integrator::TimeGated, open)
        .render(&scene, &shot, &lighting, 3)
        .unwrap();
    let closed = timed(Integrator::TimeGated, early)
        .render(&scene, &shot, &lighting, 3)
        .unwrap();
    for ((a, b), c) in gated.iter().zip(&steady).zip(&closed) {
        assert!(
            (a.color - b.color).norm() <= SUM * b.color.norm(),
            "{:?} {:?}",
            a.color,
            b.color
        );
        assert_eq!(c.color, Vec3::ZERO);
        assert!(b.color.norm() > 0.);
    }
    // Half a window keeps some pixels only.
    let half = TimeBins {
        start: 30e-9,
        width: 1e-9,
        count: 8,
    };
    let some = timed(Integrator::TimeGated, half)
        .render(&scene, &shot, &lighting, 3)
        .unwrap();
    let kept = some.iter().filter(|p| p.color.norm() > 0.).count();
    assert!(kept > 0 && kept < 63, "{kept}");
}

// The scenes of optix-camera.csv with every light, textures, fog and diffuse
// bounces: the transient image of the path integrator sums to its steady image.
#[test]
fn the_bins_sum_to_the_steady_image() {
    let (mut runs, mut timed_all, mut outside_all) = (0, 0, 0);
    for Studio { world, lighting } in &studios() {
        for run in &world.runs {
            let mut steady = camera(run, 1);
            steady.integrator = Integrator::Path;
            steady.gamma = 1.;
            steady.compiled_quirks = false;
            let mut transient = steady;
            transient.integrator = Integrator::Transient;
            transient.bins = TimeBins {
                start: 0.,
                width: 2e-10,
                count: 120,
            };
            let seed = run.parameters[10] as u32;
            let image = steady
                .render(&world.scene, &run.shot, lighting, seed)
                .unwrap();
            let film = transient
                .render_transient(&world.scene, &run.shot, lighting, seed)
                .unwrap();
            let n = transient.bins.count + 1;
            let (mut timed, mut outside) = (0, 0);
            for (i, pixel) in image.iter().enumerate() {
                let bins = &film[n * i..n * (i + 1)];
                let sum = bins.iter().fold(Vec3::ZERO, |s, v| s + *v);
                let error = (sum - pixel.color).norm();
                assert!(
                    error <= SUM * pixel.color.norm().max(1e-300),
                    "pixel {i}: {sum:?} {:?}",
                    pixel.color
                );
                timed += bins[..n - 1].iter().filter(|v| v.norm() > 0.).count();
                outside += usize::from(bins[n - 1].norm() > 0.);
            }
            timed_all += timed;
            outside_all += outside;
            // The steady image of the transient integrator is the one of the path integrator.
            let again = transient
                .render(&world.scene, &run.shot, lighting, seed)
                .unwrap();
            assert!(again.iter().zip(&image).all(|(a, b)| a.color == b.color));
            transient.integrator = Integrator::Path;
            assert!(transient
                .render_transient(&world.scene, &run.shot, lighting, seed)
                .is_none());
            runs += 1;
        }
    }
    assert!(runs >= 6, "{runs}");
    // Lights with a place fill the axis; directional lights, the ambient
    // light and the background the last bin. As in the shader only the last
    // light of a world counts, a directional one in worlds 1 to 3.
    assert!(
        timed_all > 100 && outside_all > 1000,
        "{timed_all} {outside_all}"
    );
}

#[test]
fn invalid_axes_are_rejected() {
    let (scene, shot, lighting) = wall();
    for bins in [
        TimeBins {
            start: f64::NAN,
            ..TimeBins::default()
        },
        TimeBins {
            width: 0.,
            ..TimeBins::default()
        },
        TimeBins {
            width: f64::INFINITY,
            ..TimeBins::default()
        },
        TimeBins {
            width: 1e308,
            count: 2,
            ..TimeBins::default()
        },
        TimeBins {
            count: 0,
            ..TimeBins::default()
        },
        TimeBins {
            count: 4097,
            ..TimeBins::default()
        },
    ] {
        for integrator in [
            Integrator::Transient,
            Integrator::TimeGated,
            Integrator::MiTransient,
        ] {
            let camera = timed(integrator, bins);
            assert!(
                camera.render(&scene, &shot, &lighting, 1).is_none(),
                "{bins:?}"
            );
            assert!(camera
                .render_transient(&scene, &shot, &lighting, 1)
                .is_none());
        }
    }
    // At most 2^20 values: 256 x 1 pixels with 4096 bins and the outside bin are one too many.
    let mut wide = ColorCamera::new(256, 1, 1., Lens::Pinhole).unwrap();
    wide.integrator = Integrator::Transient;
    wide.bins = TimeBins {
        count: 4096,
        ..TimeBins::default()
    };
    assert!(wide.render_transient(&scene, &shot, &lighting, 1).is_none());
    wide.bins.count = 4095;
    assert_eq!(
        wide.render_transient(&scene, &shot, &lighting, 1)
            .unwrap()
            .len(),
        MAX_FILM
    );
    // With compiled_quirks the timed integrators keep the black surfaces of C++.
    let mut compiled = timed(Integrator::Transient, TimeBins::default());
    compiled.compiled_quirks = true;
    let image = compiled.render(&scene, &shot, &lighting, 1).unwrap();
    assert!(image
        .iter()
        .all(|p| p.color == Vec3::ZERO && p.distance > 0.));
    assert!(compiled
        .render_transient(&scene, &shot, &lighting, 1)
        .is_none());
}

// The medium of the volumetric integrator lit from above by a directional
// light: a camera ray of length d in the fog gains
// fog_color * color / (4 pi) * (1 - exp(-fog_scattering d)).
#[test]
fn the_medium_scatters_a_directional_light() {
    let (scene, shot, mut lighting) = wall();
    let color = Vec3::new(1., 0.8, 0.6);
    lighting.lights = vec![Light::Directional {
        color,
        elevation: std::f64::consts::FRAC_PI_2,
        azimuth: 0.,
    }];
    lighting.fog_scattering = 0.1;
    lighting.fog_color = Vec3::new(0.9, 0.7, 0.5);
    let lit = lighting.fog_color.component_mul(color) / (4. * std::f64::consts::PI);
    let camera = |integrator| {
        let mut camera = timed(integrator, TimeBins::default());
        camera.fog = true;
        camera
    };
    let volume = camera(Integrator::Volumetric)
        .render(&scene, &shot, &lighting, 1)
        .unwrap();
    let fog = camera(Integrator::Path)
        .render(&scene, &shot, &lighting, 1)
        .unwrap();
    for (v, f) in volume.iter().zip(&fog) {
        // The light grazes the wall: its surface is black.
        let hidden = 1. - (-0.1 * v.distance).exp();
        assert!(
            (v.color - lit * hidden).norm() <= 1e-12 * lit.norm(),
            "{:?}",
            v.color
        );
        assert!((f.color - lighting.fog_color * hidden).norm() <= 1e-15);
    }
    // Rays away from the wall miss it: all of the ray is in the fog.
    let back = Shot::still(
        Frame::new(
            Vec3::ZERO,
            Quat::from_axis_angle(Vec3::Z, std::f64::consts::PI),
        ),
        0.,
        None,
    );
    let open = camera(Integrator::Volumetric)
        .render(&scene, &back, &lighting, 1)
        .unwrap();
    assert!(
        open.iter()
            .all(|p| (p.color - lit).norm() <= 1e-12 * lit.norm()),
        "{:?}",
        open[0].color
    );
    // A point light without falloff loses exp(-fog_scattering r) on its way
    // r through the fog: the 16 points of equal transmittance of the ray and
    // the integral over the ray agree to 0.2 %.
    let mut point = lighting.clone();
    let lamp = Vec3::new(-3., 0., 1.);
    point.lights = vec![Light::Point {
        position: lamp,
        color,
        range: 0.,
        constant: true,
    }];
    let centre = camera(Integrator::Volumetric)
        .render(&scene, &back, &point, 1)
        .unwrap()[3 * 9 + 4]
        .color;
    let through = |u: f64| {
        let t = -(1. - u).ln() / 0.1;
        (-0.1 * (Vec3::new(-t, 0., 0.) - lamp).norm()).exp()
    };
    let rule = (0..16)
        .map(|k| through((k as f64 + 0.5) / 16.))
        .sum::<f64>()
        / 16.;
    assert!(
        (centre - lit * rule).norm() <= 1e-12 * lit.norm(),
        "{centre:?} {:?}",
        lit * rule
    );
    let n = 100_000;
    let integral = (0..n)
        .map(|k| through((k as f64 + 0.5) / n as f64))
        .sum::<f64>()
        / n as f64;
    assert!(
        (rule - integral).abs() <= 2e-3 * integral,
        "{rule} {integral}"
    );
    // With falloff the point light of range 10 m sends color 0.01 range^2 / r^2
    // to a point r away, before the loss in the fog.
    point.lights = vec![Light::Point {
        position: lamp,
        color,
        range: 10.,
        constant: false,
    }];
    let falling = camera(Integrator::Volumetric)
        .render(&scene, &back, &point, 1)
        .unwrap()[3 * 9 + 4]
        .color;
    let rule = (0..16)
        .map(|k| {
            let u = (k as f64 + 0.5) / 16.;
            let r = (Vec3::new((1. - u).ln() / 0.1, 0., 0.) - lamp).norm();
            through(u) * 0.01 * 100. / (r * r)
        })
        .sum::<f64>()
        / 16.;
    assert!(
        (falling - lit * rule).norm() <= 1e-12 * lit.norm(),
        "{falling:?} {:?}",
        lit * rule
    );
    // A roof in the way of the light leaves the medium below it dark.
    let objects = vec![
        scene.objects()[0].clone(),
        Object::new(
            Geometry::Box {
                half: Vec3::new(50., 50., 0.1),
            },
            Frame::new(Vec3::new(0., 0., 3.), Quat::IDENTITY),
        ),
    ];
    let roofed = Scene::new(objects, scene.materials().to_vec(), [0., 0.]).unwrap();
    let dark = camera(Integrator::Volumetric)
        .render(&roofed, &shot, &lighting, 1)
        .unwrap();
    assert!(dark.iter().all(|p| p.color == Vec3::ZERO));
    // Without fog the volumetric integrator is the path integrator.
    lighting.fog_scattering = 0.;
    let clear = camera(Integrator::Volumetric)
        .render(&scene, &shot, &lighting, 1)
        .unwrap();
    let path = camera(Integrator::Path)
        .render(&scene, &shot, &lighting, 1)
        .unwrap();
    assert!(clear.iter().zip(&path).all(|(a, b)| a.color == b.color));
}

// A closed room lit by one rectangle light under the ceiling, with diffuse
// bounces up to depth 6 and fog: most light reaches the pixels after several
// bounces.
fn room(fog: f64) -> (Scene, Shot, Lighting) {
    let slab = |half: Vec3, centre: Vec3| {
        Object::new(Geometry::Box { half }, Frame::new(centre, Quat::IDENTITY))
    };
    let objects = vec![
        slab(Vec3::new(3., 3., 0.1), Vec3::new(1.5, 0., -1.6)),
        slab(Vec3::new(3., 3., 0.1), Vec3::new(1.5, 0., 1.6)),
        slab(Vec3::new(3., 0.1, 2.), Vec3::new(1.5, 2.1, 0.)),
        slab(Vec3::new(3., 0.1, 2.), Vec3::new(1.5, -2.1, 0.)),
        slab(Vec3::new(0.1, 3., 2.), Vec3::new(4.1, 0., 0.)),
        slab(Vec3::new(0.1, 3., 2.), Vec3::new(-1.1, 0., 0.)),
    ];
    let matte = Material {
        specular: Vec3::ZERO,
        diffuse: Vec3::new(0.8, 0.7, 0.6),
        ..Material::default()
    };
    let scene = Scene::new(objects, vec![matte], [0., 0.]).unwrap();
    let shot = Shot::still(Frame::new(Vec3::ZERO, Quat::IDENTITY), 0., None);
    let lighting = Lighting {
        lights: vec![Light::Rectangle {
            position: Vec3::new(1.5, 0., 1.45),
            color: Vec3::new(4., 3.5, 3.),
            range: 20.,
            constant: false,
            length: Vec3::new(0.6, 0., 0.),
            width: Vec3::new(0., -0.6, 0.),
        }],
        ambient: Vec3::splat(0.01),
        background: Background::Solid(Vec3::ZERO),
        fog_scattering: fog,
        fog_color: Vec3::new(0.5, 0.6, 0.7),
        max_depth: 6,
        ..Lighting::default()
    };
    (scene, shot, lighting)
}

fn bouncing(integrator: Integrator, bins: TimeBins) -> ColorCamera {
    let mut camera = timed(integrator, bins);
    camera.indirect = true;
    camera.fog = true;
    camera.factor = 2;
    camera
}

// Energy: the bins of the transient film sum to the steady path image with
// several bounces, an area light and fog; a gate that ends inside the light
// of the room keeps exactly the bins before its end; the volumetric
// integrator in a medium of density 0 is the path integrator bit for bit.
#[test]
fn the_bins_of_a_lit_room_keep_its_energy() {
    let axis = TimeBins {
        start: 0.,
        width: 1e-9,
        count: 60,
    };
    let (scene, shot, lighting) = room(0.05);
    let steady = bouncing(Integrator::Path, axis)
        .render(&scene, &shot, &lighting, 7)
        .unwrap();
    let film = bouncing(Integrator::Transient, axis)
        .render_transient(&scene, &shot, &lighting, 7)
        .unwrap();
    let n = axis.count + 1;
    // A gate of 24 ns, 7.2 m of light: the first bounces of the room are
    // about 6 m long, later bounces longer.
    let gate = TimeBins { count: 24, ..axis };
    let gated = bouncing(Integrator::TimeGated, gate)
        .render(&scene, &shot, &lighting, 7)
        .unwrap();
    let (mut early, mut late, mut cut) = (0, 0, 0);
    for (i, pixel) in steady.iter().enumerate() {
        let bins = &film[n * i..n * (i + 1)];
        let sum = bins.iter().fold(Vec3::ZERO, |s, v| s + *v);
        assert!(
            (sum - pixel.color).norm() <= SUM * pixel.color.norm(),
            "pixel {i}"
        );
        let kept = bins[..gate.count].iter().fold(Vec3::ZERO, |s, v| s + *v);
        assert!(
            (kept - gated[i].color).norm() <= SUM * kept.norm().max(1e-300),
            "pixel {i}"
        );
        early += bins[..gate.count].iter().filter(|v| v.norm() > 0.).count();
        late += bins[gate.count..n - 1]
            .iter()
            .filter(|v| v.norm() > 0.)
            .count();
        cut += usize::from(gated[i].color.norm() < 0.99 * pixel.color.norm());
    }
    // Light in bins on both sides of the end of the gate, so the gate cuts.
    assert!(early > 0 && late > 0 && cut > 0, "{early} {late} {cut}");
    // A medium of density 0.
    let (scene, shot, clear) = room(0.);
    let path = bouncing(Integrator::Path, axis)
        .render(&scene, &shot, &clear, 7)
        .unwrap();
    let volume = bouncing(Integrator::Volumetric, axis)
        .render(&scene, &shot, &clear, 7)
        .unwrap();
    assert!(path
        .iter()
        .zip(&volume)
        .all(|(a, b)| a.color == b.color && a.distance == b.distance));
}

// Single scattering of a spot light: only the points of the camera ray inside
// its cone see it, each losing exp(-fog_scattering r) on the way r.
#[test]
fn the_medium_scatters_a_spot_light_inside_its_cone() {
    let (scene, _, mut lighting) = wall();
    let color = Vec3::new(1., 0.8, 0.6);
    let spot = Vec3::new(-3., 0., 1.);
    let width = 1.;
    lighting.lights = vec![Light::Spot {
        position: spot,
        color,
        range: 0.,
        constant: true,
        direction: -Vec3::Z,
        falloff_start: width,
        width,
    }];
    lighting.fog_scattering = 0.1;
    lighting.fog_color = Vec3::new(0.9, 0.7, 0.5);
    let back = Shot::still(
        Frame::new(
            Vec3::ZERO,
            Quat::from_axis_angle(Vec3::Z, std::f64::consts::PI),
        ),
        0.,
        None,
    );
    let mut camera = timed(Integrator::Volumetric, TimeBins::default());
    camera.fog = true;
    let centre = camera.render(&scene, &back, &lighting, 1).unwrap()[3 * 9 + 4].color;
    // The centre ray runs along -x; its points are (-t, 0, 0). The cone of
    // full angle 1 rad holds the points with |t - 3| <= tan(0.5).
    let (mut rule, mut inside) = (0., 0);
    for k in 0..16 {
        let t = -(1. - (k as f64 + 0.5) / 16.).ln() / 0.1;
        let to = spot - Vec3::new(-t, 0., 0.);
        if (t - 3.).abs() <= 0.5f64.tan() {
            rule += (-0.1 * to.norm()).exp();
            inside += 1;
        }
    }
    assert!(inside > 0 && inside < 16, "{inside}");
    let lit = lighting.fog_color.component_mul(color) / (4. * std::f64::consts::PI);
    assert!(
        (centre - lit * (rule / 16.)).norm() <= 1e-12 * lit.norm(),
        "{centre:?}"
    );
    // A spot that points away lights no point of the ray.
    lighting.lights = vec![Light::Spot {
        position: spot,
        color,
        range: 0.,
        constant: true,
        direction: Vec3::Z,
        falloff_start: width,
        width,
    }];
    let dark = camera.render(&scene, &back, &lighting, 1).unwrap()[3 * 9 + 4].color;
    assert_eq!(dark, Vec3::ZERO);
}

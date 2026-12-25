//! Replay ChFsiSphRender against the host-compiled kernel
//! update_fsi_sph_sprite_instances and EstimateFsiSphRenderCount
//! (fsi-sph-render.csv), and draw the sprites of an attached SPH system in
//! the scene of a ChSensorManager. The kernel works in f32 with no fused
//! operations, so the sprite positions match bit for bit.

use chrono_rs::assets::VisualChannels;
use chrono_rs::math::Vec3;
use chrono_rs::physics::{Body, System};
use chrono_rs::rays::{Mesh, Ray};
use chrono_rs::sensor::fsi_render::{
    estimate_render_count, estimate_render_count_with, sprite_instances, MAX_SPRITES,
};
use chrono_rs::sensor::{FsiSphRenderOptions, FsiSphRenderSource, SensorManager, SpriteShape};
use chrono_rs::surface::TriangleMesh;
use std::sync::Arc;

fn table() -> Vec<Vec<f64>> {
    include_str!("fsi-sph-render.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

#[test]
fn sprites_match_the_kernel() {
    let rows = table();
    let mut compared = 0;
    for case in rows.iter().filter(|r| r[0] == 0.) {
        let (markers, count, templates) = (case[2] as usize, case[3] as usize, case[4] as usize);
        let spacing = case[5] as f32;
        let jitter = [case[6], case[7], case[8]].map(|v| v as f32);
        let origin = [case[9], case[10], case[11]].map(|v| v as f32);
        let scales = &case[12..12 + 3 * templates];
        let points: Vec<Vec3> = case[12 + 3 * templates..]
            .chunks(3)
            .map(|p| Vec3::new(p[0], p[1], p[2]))
            .collect();
        assert_eq!(points.len(), markers);
        let sprites =
            sprite_instances(&points, count, templates as u32, spacing, jitter, origin).unwrap();
        let expected: Vec<_> = rows
            .iter()
            .filter(|r| r[0] == 1. && r[1] == case[1])
            .collect();
        assert_eq!(sprites.len(), expected.len());
        for (s, r) in sprites.iter().zip(expected) {
            assert_eq!(f64::from(s.template), r[3], "{r:?}");
            assert_eq!(s.position, [r[5], r[6], r[7]].map(|v| v as f32), "{r:?}");
            let t = s.template as usize;
            assert_eq!(&scales[3 * t..3 * t + 3], &r[8..11]);
            compared += 1;
        }
    }
    assert_eq!(compared, 12 + 12 + 96 + 5 + 37 + 7);
    // The compiled C++ for every row; the documented default differs only
    // where the estimate overflows to infinity (5 markers at a ratio of
    // 1e330), where it saturates as a finite estimate above 2^64 does.
    let mut estimates = 0;
    for r in rows.iter().filter(|r| r[0] == 2.) {
        let (markers, source, render) = (r[1] as u64, r[2], r[3] as f32);
        let quirk = estimate_render_count_with(markers, source, render, true);
        assert_eq!(quirk as f64, r[4], "{r:?}");
        let default = estimate_render_count(markers, source, render);
        let infinite = markers as f64 * (source / f64::from(render).max(1e-12)).powi(3);
        if infinite == f64::INFINITY {
            assert_eq!((quirk, default), (1, u64::MAX), "{r:?}");
        } else {
            assert_eq!(default, quirk, "{r:?}");
        }
        estimates += 1;
    }
    assert_eq!(estimates, 18);
    assert_eq!(estimate_render_count(5, 1e300, 1e-30), u64::MAX);
    assert_eq!(estimate_render_count_with(5, 1e300, 1e-30, true), 1);
    assert_eq!(estimate_render_count(5, 1., 1e-5), 5_000_000_378_931_890);
    // The largest count and one above.
    assert!(sprite_instances(&[Vec3::ZERO], MAX_SPRITES + 1, 1, 0., [0.; 3], [0.; 3]).is_none());
    assert_eq!(
        sprite_instances(&[Vec3::ZERO], MAX_SPRITES, 1, 0., [0.; 3], [0.; 3])
            .unwrap()
            .len(),
        MAX_SPRITES
    );
}

fn shape() -> SpriteShape {
    // A square of 2 cm in the plane z = 0.
    let square = TriangleMesh::from_obj(
        "v -0.01 -0.01 0\nv 0.01 -0.01 0\nv 0.01 0.01 0\nv -0.01 0.01 0\nf 1 2 3\nf 1 3 4",
    )
    .unwrap();
    SpriteShape {
        mesh: Arc::new(
            Mesh::with_channels(&square, VisualChannels::default(), Vec::new()).unwrap(),
        ),
        scale: Vec3::new(1., 1., 1.),
        material: 0,
    }
}

#[test]
fn a_source_keeps_its_markers_and_options() {
    // ChFsiSphRenderOptions defaults: 5 mm jitter in x and y, spacing 0 draws nothing.
    let defaults = FsiSphRenderOptions::default();
    assert_eq!(
        (
            defaults.sprite_position_jitter,
            defaults.render_particle_spacing
        ),
        ([0.005, 0.005, 0.], 0.)
    );
    assert!(defaults.sprite_shapes.is_empty());
    let markers = vec![Vec3::new(0., 0., 0.), Vec3::new(0.1, 0., 0.)];
    let options = FsiSphRenderOptions {
        sprite_shapes: vec![shape()],
        render_particle_spacing: 0.05,
        ..FsiSphRenderOptions::default()
    };
    let mut source = FsiSphRenderSource::new(-1, markers.clone(), 0.1, options.clone()).unwrap();
    assert_eq!(
        (
            source.id,
            source.initial_spacing(),
            source.positions().len()
        ),
        (-1, 0.1, 2)
    );
    assert_eq!(source.options.render_particle_spacing, 0.05);
    // Spacing ratio 2 in 3 dimensions: eight sprites per marker.
    assert_eq!(
        source.render_count() as u64,
        estimate_render_count(2, 0.1, 0.05)
    );
    assert_eq!(source.render_count(), 16);
    // A marker that is not finite is refused and the old markers stay.
    assert!(source
        .set_positions(vec![Vec3::new(f64::NAN, 0., 0.)])
        .is_none());
    assert_eq!(source.positions().len(), 2);
    assert!(FsiSphRenderSource::new(0, markers.clone(), f64::INFINITY, options.clone()).is_none());
    let no_shapes = FsiSphRenderOptions {
        render_particle_spacing: 0.05,
        ..FsiSphRenderOptions::default()
    };
    assert_eq!(
        FsiSphRenderSource::new(0, markers, 0.1, no_shapes)
            .unwrap()
            .render_count(),
        0
    );
}

#[test]
fn attached_markers_appear_in_the_scene() {
    let mut system = System::new(Vec3::ZERO);
    let mut ball = Body::new(1., Vec3::new(0., 0., -2.)).unwrap();
    ball.radius = 0.5;
    system.add_body(ball);
    let mut m = SensorManager::new().unwrap();
    let markers = vec![Vec3::new(0.25, 0., 1.), Vec3::new(-0.25, 0.125, 1.5)];
    let options = FsiSphRenderOptions {
        sprite_shapes: vec![shape()],
        sprite_position_jitter: [0.; 3],
        render_particle_spacing: 0.01,
    };
    // Without sprite shapes nothing is drawn.
    let empty = FsiSphRenderOptions {
        render_particle_spacing: 0.01,
        ..Default::default()
    };
    assert_eq!(empty.sprite_position_jitter, [0.005, 0.005, 0.]);
    let h0 = m
        .attach_fsi_sph_system(markers.clone(), 0.01, empty)
        .unwrap();
    let h1 = m
        .attach_fsi_sph_system(markers.clone(), 0.01, options.clone())
        .unwrap();
    assert_eq!((h0, h1), (0, 1));
    assert_eq!(m.fsi_sph_sources()[1].render_count(), 2);
    m.reconstruct_scenes(&system, Vec::new()).unwrap();
    let scene = m.scene().unwrap();
    assert_eq!(scene.objects().len(), 3);
    let down = |x: f64, y: f64| Ray {
        origin: Vec3::new(x, y, 5.),
        direction: Vec3::new(0., 0., -1.),
        time: 0.,
        near: 0.,
        far: 10.,
        ignore: None,
    };
    // A ray onto each marker stops at its sprite; a ray beside them reaches the ball.
    assert!((scene.nearest(&down(0.25, 0.)).unwrap().range - 4.).abs() < 1e-6);
    assert!((scene.nearest(&down(-0.25, 0.125)).unwrap().range - 3.5).abs() < 1e-6);
    assert!((scene.nearest(&down(0., 0.)).unwrap().range - 6.5).abs() < 1e-6);
    // Markers move, then the system is detached.
    m.update_fsi_sph_markers(h1, vec![Vec3::new(0., 0., 2.), Vec3::new(1., 1., 1.)])
        .unwrap();
    m.reconstruct_scenes(&system, Vec::new()).unwrap();
    assert!((m.scene().unwrap().nearest(&down(0., 0.)).unwrap().range - 3.).abs() < 1e-6);
    assert!(m
        .update_fsi_sph_markers(h1, vec![Vec3::new(f64::NAN, 0., 0.)])
        .is_none());
    assert_eq!(m.fsi_sph_sources()[1].positions()[0], Vec3::new(0., 0., 2.));
    assert!(m.detach_fsi_sph_system(h1));
    assert!(!m.detach_fsi_sph_system(h1));
    m.reconstruct_scenes(&system, Vec::new()).unwrap();
    assert_eq!(m.scene().unwrap().objects().len(), 1);
    assert_eq!(m.num_reconstructions(), 3);
    m.attach_fsi_sph_system(markers.clone(), 0.01, options.clone())
        .unwrap();
    assert_eq!(m.fsi_sph_sources().len(), 2);
    m.clear_fsi_sph_systems();
    assert!(m.fsi_sph_sources().is_empty());
    // Rejections keep the sources.
    let bad = FsiSphRenderOptions {
        render_particle_spacing: f32::NAN,
        ..options.clone()
    };
    assert!(m
        .attach_fsi_sph_system(markers.clone(), 0.01, bad)
        .is_none());
    assert!(m
        .attach_fsi_sph_system(vec![Vec3::ZERO; MAX_SPRITES + 1], 0.01, options.clone())
        .is_none());
    assert!(m.fsi_sph_sources().is_empty());
    // Too many sprites for one scene: the old scene stays.
    m.attach_fsi_sph_system(markers, 1., options).unwrap();
    assert!(m.reconstruct_scenes(&system, Vec::new()).is_none());
    assert_eq!(m.scene().unwrap().objects().len(), 1);
}

/// An estimate that overflows to infinity (5 markers at 1e300 m drawn at
/// 1e-30 m): the documented default saturates, so the scene is refused and
/// the old one kept; with `compiled_quirks` the manager draws the one
/// sprite of the compiled ChOptixEngine.cpp:82.
#[test]
fn an_infinite_estimate_is_refused_unless_compiled_quirks() {
    let system = System::new(Vec3::ZERO);
    let mut m = SensorManager::new().unwrap();
    let options = FsiSphRenderOptions {
        sprite_shapes: vec![shape()],
        sprite_position_jitter: [0.; 3],
        render_particle_spacing: 1e-30,
    };
    m.attach_fsi_sph_system(vec![Vec3::ZERO; 5], 1e300, options)
        .unwrap();
    assert_eq!(m.fsi_sph_sources()[0].render_count(), usize::MAX);
    assert_eq!(m.fsi_sph_sources()[0].render_count_with(true), 1);
    assert!(m.reconstruct_scenes(&system, Vec::new()).is_none());
    assert!(m.scene().is_none());
    m.set_compiled_quirks(true);
    m.reconstruct_scenes(&system, Vec::new()).unwrap();
    assert_eq!(m.scene().unwrap().objects().len(), 1);
}

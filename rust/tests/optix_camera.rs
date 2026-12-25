//! The colour cameras of OptiX, optix-camera.csv of src/tests/rust/optix-camera.sh.
#[path = "common/studio.rs"]
mod studio;
#[path = "common/rays.rs"]
mod table;
use chrono_rs::rays::{ColorPixel, Lighting};
use studio::{camera, studios, studios_of, Studio};
use table::turned;

// The shaders use f32. An error of 2e-7 in the cosine N·H changes the highlight of
// the smoothest surface, with a roughness of 0.1, by 4 * 2e-7 / 0.1².
const COLOR: f64 = 1e-4;
// The rounding of a ray as an angle of the sensor.
const TURN: f64 = 3e-6;

fn values(q: &ColorPixel) -> [f64; 10] {
    let (c, a, n) = (q.color, q.albedo, q.normal);
    [c.x, c.y, c.z, q.distance, a.x, a.y, a.z, n.x, n.y, n.z]
}

#[test]
fn images_match_the_shaders() {
    assert_eq!(replay(&studios()), 0);
}

// VOLUMETRIC, TRANSIENT, TIMEGATED and MITRANSIENT reach no shader of a
// surface in C++: surfaces are black, the background and Hapke surfaces stay.
#[test]
fn undispatched_integrators_match_the_shaders() {
    let worlds = studios_of(include_str!("optix-integrators.csv"));
    assert_eq!(worlds.iter().map(|s| s.world.runs.len()).sum::<usize>(), 6);
    assert_eq!(replay(&worlds), 0);
    // Without compiled_quirks the same runs see the surfaces.
    let Studio { world, lighting } = &worlds[0];
    let run = &world.runs[0];
    let mut camera = camera(run, 1);
    let compiled = camera.render(&world.scene, &run.shot, lighting, 1).unwrap();
    camera.compiled_quirks = false;
    let lit = camera.render(&world.scene, &run.shot, lighting, 1).unwrap();
    let dark = compiled
        .iter()
        .filter(|p| p.distance > 0. && p.color.norm() == 0.)
        .count();
    let shown = lit
        .iter()
        .zip(&compiled)
        .filter(|(a, b)| b.distance > 0. && a.color.norm() > 0.)
        .count();
    assert!(dark > 100 && shown == dark, "{dark} {shown}");
}

// SetSceneEpsilon(2.5): rays skip surfaces nearer than 2.5 m, so shadows and
// reflections of near surfaces are missing.
#[test]
fn the_scene_epsilon_matches_the_shaders() {
    let worlds = studios_of(include_str!("optix-epsilon.csv"));
    assert_eq!(worlds[0].world.runs.len(), 2);
    assert_eq!(replay(&worlds), 0);
    let Studio { world, lighting } = &worlds[0];
    assert_eq!(lighting.epsilon, 2.5);
    let usual = Lighting {
        epsilon: Lighting::default().epsilon,
        ..lighting.clone()
    };
    for run in &world.runs {
        let camera = camera(run, 1);
        let image =
            |light| camera.render(&world.scene, &run.shot, light, run.parameters[10] as u32);
        let (far, near) = (image(lighting).unwrap(), image(&usual).unwrap());
        let changed = far.iter().zip(&near).filter(|(a, b)| a != b).count();
        assert!(changed > 10, "{changed} pixels");
    }
}

// The largest error of each run, in units of the limit, and the rays that miss it.
fn replay(worlds: &[Studio]) -> usize {
    let mut failed = 0;
    for (i, Studio { world, lighting }) in worlds.iter().enumerate() {
        for (j, run) in world.runs.iter().enumerate() {
            let camera = camera(run, 1);
            let seed = run.parameters[10] as u32;
            let images: Vec<Vec<_>> = (turned(&run.shot, TURN).iter())
                .map(|shot| {
                    let image = camera.render(&world.scene, shot, lighting, seed).unwrap();
                    image.iter().map(values).collect()
                })
                .collect();
            // The largest error in units of the limit, and the rays at an edge.
            let (mut peak, mut edges, mut bad) = (0_f64, 0, Vec::new());
            for (k, row) in run.rows.iter().enumerate() {
                let error = |image: &Vec<[f64; 10]>| {
                    (0..10).fold(0_f64, |worst, c| {
                        // Sensor 6 has alpha in place of the distance.
                        if c == 3 && run.sensor == 6 {
                            return worst;
                        }
                        let v = image[k][c];
                        let changes = images.iter().map(|other| (other[k][c] - v).abs());
                        let change = changes.filter(|&d| d < 1e-2).fold(0., f64::max);
                        worst.max((v - row[c]).abs() / (COLOR * v.abs().max(1.) + change))
                    })
                };
                let first = error(&images[0]);
                if first <= 1. {
                    peak = peak.max(first);
                } else if images[1..].iter().any(|image| error(image) <= 1.) {
                    edges += 1;
                } else {
                    bad.push((k, first, images[0][k], row.clone()));
                }
            }
            println!(
                "world {i} run {j}: peak {peak:.3}, edges {edges}, bad {}",
                bad.len()
            );
            for (k, first, a, b) in bad.iter().take(3) {
                println!("  {k}: {first:.2}\n    {a:.6?}\n    {b:.6?}");
            }
            failed += bad.len();
        }
    }
    failed
}

#[test]
fn the_same_seed_gives_the_same_image() {
    let Studio { world, lighting } = &studios()[1];
    let run = &world.runs[1];
    let camera = camera(run, 1);
    let render = |seed| {
        camera
            .render(&world.scene, &run.shot, lighting, seed)
            .unwrap()
    };
    assert_eq!(render(3), render(3));
    assert_ne!(render(3), render(4));
}

//! The SCM contact kernel of scm.wgsl against the f64 CPU path
//! (chrono_rs::soil::Node::step).
//!
//! Hits: separation by negative sinkage and by elastic rebound above the
//! plastic sinkage, elastic reloading below the yield pressure, plastic
//! loading with and without the k_c term (a patch area below 1e-6 m² drops
//! it), compression and rebound with damping, zero, small and large shear
//! travel, on a default soil and on a cohesive, damped soil with n < 1.
//!
//! Every input is rounded to f32 before the CPU step, as the packing does, so
//! both sides read the same numbers and only the arithmetic of the shader
//! differs. Tolerance: for each output kind, |gpu - cpu| <= 1e-5 times the
//! largest |cpu| of that kind over the hits of a soil. Two terms set it.
//! The Bekker power of WGSL (`pow`, exp2 of n log2 s): measured, 4e-7 of
//! the pressure; an a-priori bound was not checked against the accuracy
//! table of the WGSL specification. The plastic sinkage
//! s - p / E is rounded to f32, so the elastic sinkage s - (s - p / E) is off
//! by half an f32 spacing of s, between 2^-25 s and 2^-24 s: up to
//! 2^-24 E s / p of the elastic sinkage p / E. Measured, 2.6e-6 on the
//! cohesive soil, where E s / p is near 100. The bound therefore holds while
//! E s / p stays below some 170 (2^-24 x 170 = 1e-5);
//! `the_elastic_sinkage_error_stays_within_half_an_f32_spacing_of_the_sinkage` shows
//! it failing far above.
mod common;
use chrono_gpu::scm::contact;
use chrono_rs::soil::{Contact, Node, Soil, Stress};

const TOL: f64 = 1e-5;

fn f(x: f64) -> f64 {
    f64::from(x as f32)
}

/// Hits with sinkages scaled by `depth`: 1 gives 2 to 62 mm, 20 gives 4 cm
/// to 1.24 m.
fn hits(soil: &Soil, depth: f64) -> Vec<(Node, Contact)> {
    let stiffness = soil.elastic.max(soil.k_phi);
    let mut out = Vec::new();
    for k in 0..3000 {
        let t = k as f64;
        let sinkage = depth * (0.002 + 0.06 * (0.37 * t).sin().abs());
        let slip = [0.0, 1e-4, 0.3, 2.0][k % 4];
        let speed = [-0.2, 0.0, 0.15][k % 3];
        let (area, perimeter) = if k % 5 == 0 {
            (5e-7, 0.01)
        } else {
            (0.02 + 0.01 * (t * 0.1).cos(), 0.6)
        };
        let travel = [0.0, 1e-5, 0.004, 0.08][(k / 4) % 4];
        let bekker = soil.k_phi * sinkage.powf(soil.n);
        let (plastic, yield_pressure, sinkage) = match k % 6 {
            // Separation: below the surface or rebounded above the plastic sinkage.
            // A node whose plastic sinkage lies above the undeformed level
            // (a large k_c term can put it there) and a hit between the two.
            0 if k % 12 == 6 => (-0.02 * sinkage, 0.0, -0.01 * sinkage),
            0 => (0.0, 0.0, -0.01 * sinkage),
            1 => (sinkage + 0.001, 2. * bekker, sinkage),
            // Elastic reloading below the yield pressure.
            2 | 3 => {
                let plastic = sinkage - 0.3 * bekker / stiffness;
                (plastic, 2. * bekker, sinkage)
            }
            // Plastic loading above the yield pressure.
            _ => (0.5 * sinkage, 0.1 * bekker, sinkage),
        };
        let node = Node {
            plastic_sinkage: f(plastic),
            yield_pressure: f(yield_pressure),
            shear_displacement: f(travel),
        };
        let contact = Contact {
            sinkage: f(sinkage),
            normal_speed: f(speed),
            slip_speed: f(slip),
            patch_area: f(area),
            patch_perimeter: f(perimeter),
        };
        out.push((node, contact));
    }
    out
}

fn values(node: &Node, s: &Stress) -> [f64; 7] {
    [
        s.pressure,
        s.shear,
        s.elastic_sinkage,
        s.plastic_flow,
        node.plastic_sinkage,
        node.yield_pressure,
        node.shear_displacement,
    ]
}

#[test]
fn contact_matches_the_cpu() {
    let Some(gpu) = common::gpu() else { return };
    let soils = [
        Soil::default(),
        Soil {
            k_phi: 8e5,
            k_c: 2e4,
            n: 0.8,
            cohesion: 900.,
            friction_deg: 31.,
            janosi: 0.02,
            elastic: 2e8,
            damping: 3e4,
        },
        // Stiff Bekker soil whose elastic modulus lies below k_phi, so that
        // k_phi unloads, with large sinkages.
        Soil {
            k_phi: 6e6,
            k_c: 5e4,
            n: 1.3,
            elastic: 1e5,
            ..Soil::default()
        },
    ];
    let dt = f(2.5e-3);
    for (soil, depth) in soils.into_iter().zip([1., 1., 20.]) {
        let hits = hits(&soil, depth);
        let cpu: Vec<_> = hits
            .iter()
            .map(|&(node, c)| {
                let mut next = node;
                let stress = next.step(&soil, c, dt).unwrap();
                values(&next, &stress)
            })
            .collect();
        let out = contact(&gpu, &soil, dt, &hits).unwrap();
        assert_eq!(out.len(), hits.len());
        let mut scale = [0f64; 7];
        for v in &cpu {
            for (s, x) in scale.iter_mut().zip(v) {
                *s = s.max(x.abs());
            }
        }
        let (mut worst, mut separated, mut plastic) = ([0f64; 7], 0, 0);
        for (i, ((node, stress), expected)) in out.iter().zip(&cpu).enumerate() {
            if *stress == Stress::default() {
                separated += 1;
                assert_eq!(*node, hits[i].0, "hit {i}");
            }
            if node.yield_pressure != hits[i].0.yield_pressure {
                plastic += 1;
            }
            for (k, (a, e)) in values(node, stress).iter().zip(expected).enumerate() {
                let err = (a - e).abs() / scale[k].max(f64::MIN_POSITIVE);
                assert!(err <= TOL, "hit {i} value {k}: {a} vs {e}");
                worst[k] = worst[k].max(err);
            }
        }
        assert_eq!(separated, 1000);
        assert_eq!(plastic, 1000);
        println!(
            "scm contact: {} hits, largest relative errors {worst:?}",
            hits.len()
        );
    }
}

#[test]
fn rejects_what_the_cpu_rejects() {
    let Some(gpu) = common::gpu() else { return };
    let soil = Soil::default();
    let hit = hits(&soil, 1.)[2];
    assert!(contact(&gpu, &soil, 1e-3, &[]).is_err());
    assert!(contact(&gpu, &soil, -1e-3, &[hit]).is_err());
    let bad = Soil { n: 0., ..soil };
    assert!(contact(&gpu, &bad, 1e-3, &[hit]).is_err());
    let one = contact(&gpu, &soil, 1e-3, &[hit]).unwrap();
    assert_eq!(one.len(), 1);
}

/// A plate pressed into a flat grid while it slides along +X, stepped by
/// [chrono_gpu::scm::step] and by the f64 path of the grid. Each step moves
/// both plates by the same imposed motion. The hit nodes and the patches are
/// the same on both sides; only the soil law of the hits runs in f32, and
/// the history that it writes back is rounded to f32 for the next step.
/// Tolerance: each force and torque component within 1e-5 of the largest
/// component of its load, as for the stresses above.
#[test]
fn a_pressed_and_sheared_plate_matches_the_f64_step() {
    use chrono_rs::{
        math::Vec3,
        physics::Body,
        scm::{Grid, Mesh},
    };
    let Some(gpu) = common::gpu() else { return };
    let h = Vec3::new(0.2, 0.15, 0.05);
    let s = |bit: usize, k: usize| if k & bit != 0 { 1. } else { -1. };
    let vertices = (0..8)
        .map(|k| Vec3::new(s(1, k) * h.x, s(2, k) * h.y, s(4, k) * h.z))
        .collect();
    let faces = vec![
        [0, 2, 1],
        [1, 2, 3],
        [4, 5, 6],
        [5, 7, 6],
        [0, 1, 4],
        [1, 5, 4],
        [2, 6, 3],
        [3, 6, 7],
        [0, 4, 2],
        [2, 4, 6],
        [1, 3, 5],
        [3, 7, 5],
    ];
    let plate = Mesh::new(vertices, faces, 0.).unwrap();
    let soil = Soil {
        damping: 2e4,
        ..Soil::default()
    };
    let mut grid = Grid::new(Vec3::new(-0.6, -0.4, 0.), 61, 41, 0.02, soil).unwrap();
    grid.add_body(0, Some(plate), None).unwrap();
    let mut gpu_grid = grid.clone();
    let start = Body::new(50., Vec3::new(-0.1, 0.01, 0.045)).unwrap();
    let (mut cpu_bodies, mut gpu_bodies) = (vec![start.clone()], vec![start]);
    let dt = 2e-3;
    let mut cpu_law = |soil: &Soil, dt: f64, hits: &[(Node, Contact)]| {
        hits.iter()
            .map(|&(mut node, c)| {
                let stress = node.step(soil, c, dt).ok()?;
                Some((node, stress))
            })
            .collect::<Option<Vec<_>>>()
    };
    let (mut worst, mut loaded) = (0f64, 0);
    for k in 0..40 {
        // Down at 0.1 m/s for 20 steps, then hold the depth and slide.
        let v = if k < 20 {
            Vec3::new(0.3, 0., -0.1)
        } else {
            Vec3::new(0.3, 0., 0.)
        };
        for b in cpu_bodies.iter_mut().chain(gpu_bodies.iter_mut()) {
            b.velocity = v;
            b.position += v * dt;
        }
        let a = grid.step_with(&mut cpu_bodies, dt, &mut cpu_law).unwrap();
        let b = chrono_gpu::scm::step(&gpu, &mut gpu_grid, &mut gpu_bodies, dt).unwrap();
        assert_eq!((a.hits, a.active), (b.hits, b.active), "step {k}");
        let (e, g) = (grid.body_load(0), gpu_grid.body_load(0));
        for (expected, actual) in [(e.force, g.force), (e.torque, g.torque)] {
            let scale = expected.x.abs().max(expected.y.abs()).max(expected.z.abs());
            let err = (actual - expected).norm() / scale.max(f64::MIN_POSITIVE);
            assert!(err <= TOL, "step {k}: {actual:?} vs {expected:?}");
            worst = worst.max(err);
        }
        if e.force.z > 0. && e.force.x.abs() > 0. {
            loaded += 1;
        }
    }
    assert!(loaded >= 30, "{loaded}");
    // The back-end of the grid decides which law a step uses.
    use chrono_rs::scm::{Backend, GpuSettings};
    for (backend, min_hits, on_gpu) in [
        (Backend::Cpu, 0, 0),
        (Backend::Auto, 8192, 0),
        (Backend::Auto, 1, 1),
        (Backend::Gpu, 8192, 1),
    ] {
        let mut chosen = gpu_grid.clone();
        chosen.set_contact_force_backend(backend);
        chosen.set_gpu_settings(GpuSettings {
            min_hits,
            ..Default::default()
        });
        let mut bodies = gpu_bodies.clone();
        chrono_gpu::scm::step_on(&gpu, &mut chosen, &mut bodies, dt).unwrap();
        assert_eq!(chosen.contact_force_gpu_steps(), on_gpu, "{backend:?}");
        assert!(chosen.body_load(0).force.z > 0.);
    }
    println!("scm plate: 40 steps, largest relative load error {worst:e}");
}

/// The elastic sinkage is the difference of the sinkage and of the plastic
/// sinkage, which the kernel rounds to f32. Its error is therefore at most half
/// the f32 spacing of the sinkage, 2^-25 s to 2^-24 s, and relative to the
/// largest elastic sinkage p/E of a soil it is up to 2^-24 s E / p. The bound
/// 1e-5 of `contact_matches_the_cpu` holds while E s / p stays below some
/// 170. With E / k_phi = 50,000 and n = 1 the error can be 1.5e-3 of the largest
/// elastic sinkage (2^-25 x 50,000), as on llvmpipe, and still within half an
/// f32 spacing of each sinkage. A device can be more accurate (Metal is).
#[test]
fn the_elastic_sinkage_error_stays_within_half_an_f32_spacing_of_the_sinkage() {
    let Some(gpu) = common::gpu() else { return };
    let soil = Soil {
        k_phi: 2e5,
        k_c: 0.,
        n: 1.,
        elastic: 1e10,
        ..Soil::default()
    };
    let hits = hits(&soil, 1.);
    let out = contact(&gpu, &soil, f(2.5e-3), &hits).unwrap();
    let (mut largest, mut worst, mut relative) = (0f64, 0f64, 0f64);
    for ((node, contact), (_, gpu_stress)) in hits.iter().zip(&out) {
        let mut next = *node;
        let cpu = next.step(&soil, *contact, f(2.5e-3)).unwrap();
        let err = (gpu_stress.elastic_sinkage - cpu.elastic_sinkage).abs();
        let spacing = f64::from((contact.sinkage as f32).abs()) * f64::from(f32::EPSILON);
        assert!(err <= spacing / 2. * (1. + 1e-6), "{err} vs {spacing}");
        largest = largest.max(cpu.elastic_sinkage.abs());
        worst = worst.max(err);
        relative = relative.max(err / spacing);
    }
    println!(
        "scm stiff soil: elastic sinkage error {:e} of the largest, {relative} f32 spacings",
        worst / largest
    );
}

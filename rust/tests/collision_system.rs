//! Replay ChCollisionSystemMulticore (storage, AABBs, broadphase, the MPR,
//! PRIMS and hybrid narrowphase, the active bounding box) and ChRayTest on
//! the scenes of src/tests/rust/collision-system.sh.
use chrono_rs::collision::ray::{
    ray_hit, ray_hits, MAX_RAYS, MAX_RAY_BIN_STEPS, MAX_RAY_SHAPE_TESTS,
};
use chrono_rs::collision::system::{
    BodyState, CollisionOutcome, CollisionSystem, ModelShape, Narrowphase, ShapeInstance,
};
use chrono_rs::math::{Quat, Vec3};

// The pipeline is replayed operation by operation; MPR iterates, so allow
// the last bits of a few square roots.
const TOL: f64 = 1e-12;

const CSV: &str = include_str!("collision-system.csv");

fn v(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn q(r: &[f64]) -> Quat {
    Quat::new(r[0], r[1], r[2], r[3])
}

pub struct Scene {
    pub id: usize,
    pub bodies: Vec<BodyState>,
    pub models: Vec<(usize, i16, i16, Vec<ShapeInstance>)>,
    pub settings: Vec<f64>,
    pub rows: Vec<Vec<f64>>,
}

fn rows() -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

pub fn shape(r: &[f64]) -> ModelShape {
    let p = &r[14..];
    let n = r[13] as usize;
    assert_eq!(p.len(), n);
    match r[5] as i32 {
        0 => ModelShape::Sphere { radius: p[0] },
        1 => ModelShape::Ellipsoid { semi_axes: v(p) },
        2 => ModelShape::Box { half: v(p) },
        3 => ModelShape::RoundedBox {
            half: v(p),
            sweep: p[3],
        },
        4 => ModelShape::Cylinder {
            radius: p[0],
            height: p[1],
        },
        5 => ModelShape::RoundedCylinder {
            radius: p[0],
            height: p[1],
            sweep: p[2],
        },
        6 => ModelShape::Capsule {
            radius: p[0],
            height: p[1],
        },
        7 => ModelShape::ConvexHull(p.chunks(3).map(v).collect()),
        8 => ModelShape::TriangleMesh(
            p.chunks(9)
                .map(|t| [v(&t[0..]), v(&t[3..]), v(&t[6..])])
                .collect(),
        ),
        12 => ModelShape::Triangle([v(&p[0..]), v(&p[3..]), v(&p[6..])]),
        14 => ModelShape::Cone {
            radius: p[0],
            height: p[1],
        },
        t => panic!("type {t}"),
    }
}

pub fn scenes() -> Vec<Scene> {
    let all = rows();
    let count = all.iter().map(|r| r[0] as usize).max().unwrap() + 1;
    (0..count)
        .map(|id| {
            let rows: Vec<Vec<f64>> = all
                .iter()
                .filter(|r| r[0] as usize == id)
                .cloned()
                .collect();
            let bodies = rows
                .iter()
                .filter(|r| r[1] == 0.)
                .map(|r| BodyState {
                    position: v(&r[3..]),
                    rotation: q(&r[6..]),
                    active: r[10] != 0.,
                    collide: r[11] != 0.,
                })
                .collect();
            let mut models: Vec<(usize, i16, i16, Vec<ShapeInstance>)> = Vec::new();
            for r in rows.iter().filter(|r| r[1] == 1.) {
                let inst = ShapeInstance {
                    shape: shape(r),
                    position: v(&r[6..]),
                    rotation: q(&r[9..]),
                };
                let body = r[2] as usize;
                match models.last_mut() {
                    Some(m) if m.0 == body => m.3.push(inst),
                    _ => models.push((body, r[3] as i16, r[4] as i16, vec![inst])),
                }
            }
            let settings = rows.iter().find(|r| r[1] == 2.).unwrap()[2..].to_vec();
            Scene {
                id,
                bodies,
                models,
                settings,
                rows,
            }
        })
        .collect()
}

pub fn build(scene: &Scene, quirks: bool) -> CollisionSystem {
    let s = &scene.settings;
    let mut sys = CollisionSystem::new(quirks);
    sys.set_narrowphase(match s[0] as i32 {
        0 => Narrowphase::Mpr,
        1 => Narrowphase::Prims,
        _ => Narrowphase::Hybrid,
    });
    sys.set_envelope(s[1]).unwrap();
    match s[2] as i32 {
        0 => sys.set_grid_resolution([s[3] as u32, s[4] as u32, s[5] as u32]),
        1 => sys.set_grid_size(v(&s[3..])),
        _ => sys.set_grid_density(s[3]),
    }
    .unwrap();
    if s[6] != 0. {
        sys.enable_active_box(v(&s[7..]), v(&s[10..])).unwrap();
    }
    for (body, family, mask, shapes) in &scene.models {
        sys.add(*body, *family, *mask, shapes).unwrap();
    }
    sys
}

fn close(got: &[f64], want: &[f64], what: &str) -> f64 {
    assert_eq!(got.len(), want.len(), "{what}");
    let mut worst = 0f64;
    for (g, w) in got.iter().zip(want) {
        let e = (g - w).abs();
        assert!(e <= TOL, "{what}: {got:?} vs {want:?}");
        worst = worst.max(e);
    }
    worst
}

fn flat(vs: &[Vec3]) -> Vec<f64> {
    vs.iter().flat_map(|p| [p.x, p.y, p.z]).collect()
}

/// Compare one scene; returns the largest error and the compared values.
pub fn check(scene: &Scene, sys: &CollisionSystem, out: &CollisionOutcome) -> (f64, usize) {
    let mut worst = 0f64;
    let mut values = 0;
    let g = out.grid.as_ref().unwrap();
    for r in &scene.rows {
        let what = format!(
            "scene {} kind {} {:?}",
            scene.id,
            r[1],
            &r[2..r.len().min(6)]
        );
        match r[1] as i32 {
            3 => {
                let i = r[2] as usize;
                let lo = out.aabb_min[i] - g.origin;
                let hi = out.aabb_max[i] - g.origin;
                worst = worst.max(close(&flat(&[lo, hi]), &r[3..9], &what));
                values += 6;
            }
            4 => {
                let bins: Vec<f64> = g.bins_per_axis.iter().map(|&b| f64::from(b)).collect();
                assert_eq!(bins, r[2..5], "{what}");
                worst = worst.max(close(
                    &flat(&[g.bin_size, g.origin, g.top]),
                    &r[5..14],
                    &what,
                ));
                let pairs: Vec<f64> = g
                    .pairs
                    .iter()
                    .flat_map(|&(a, b)| [a as f64, b as f64])
                    .collect();
                assert_eq!(r[14] as usize, g.pairs.len(), "{what}");
                assert_eq!(pairs, r[15..], "{what}");
                values += 12 + pairs.len();
            }
            5 => {
                let active: Vec<f64> = out.active.iter().map(|&a| f64::from(u8::from(a))).collect();
                assert_eq!(active, r[2..], "{what}");
                values += active.len();
            }
            7 => {
                let hit = ray_hit(sys, out, v(&r[2..]), v(&r[5..]), true);
                assert_eq!(hit.is_some(), r[8] != 0., "{what}");
                if let Some(h) = hit {
                    assert_eq!((h.shape, h.body), (r[9] as usize, r[10] as usize), "{what}");
                    let mut got = flat(&[h.point, h.normal]);
                    got.extend([h.fraction, h.distance]);
                    worst = worst.max(close(&got, &r[11..19], &what));
                    values += 10;
                }
                values += 1;
            }
            _ => {}
        }
    }
    let want: Vec<&Vec<f64>> = scene.rows.iter().filter(|r| r[1] == 6.).collect();
    assert_eq!(
        out.contacts.len(),
        want.len(),
        "scene {} contact count",
        scene.id
    );
    for (c, r) in out.contacts.iter().zip(want) {
        let ids = [c.bodies.0, c.bodies.1, c.shapes.0, c.shapes.1].map(|x| x as f64);
        assert_eq!(ids, r[2..6], "scene {} contact ids", scene.id);
        let mut got = flat(&[c.normal, c.point_a, c.point_b]);
        got.extend([c.depth, c.effective_radius]);
        worst = worst.max(close(
            &got,
            &r[6..17],
            &format!("scene {} contact {r:?}", scene.id),
        ));
        values += 15;
    }
    (worst, values)
}

#[test]
fn replays_the_compiled_collision_system() {
    let mut worst = 0f64;
    let mut values = 0;
    let mut contacts = 0;
    let mut rays = 0;
    for scene in scenes() {
        let sys = build(&scene, true);
        let out = sys.run(&scene.bodies).unwrap();
        let (w, n) = check(&scene, &sys, &out);
        worst = worst.max(w);
        values += n;
        contacts += out.contacts.len();
        rays += scene.rows.iter().filter(|r| r[1] == 7.).count();
    }
    assert!(
        contacts >= 300 && rays == 54,
        "{contacts} contacts, {rays} rays"
    );
    println!("{values} values, {contacts} contacts, {rays} rays, largest error {worst:e}");
}

#[test]
fn every_pair_type_meets() {
    // The hybrid cluster has contacts between every multicore shape type
    // that PRIMS or MPR supports.
    let scene = &scenes()[0];
    let sys = build(scene, true);
    let out = sys.run(&scene.bodies).unwrap();
    let kinds: std::collections::BTreeSet<(i32, i32)> = out
        .contacts
        .iter()
        .map(|c| {
            let (a, b) = (sys.shapes()[c.shapes.0].kind, sys.shapes()[c.shapes.1].kind);
            ((a as i32).min(b as i32), (a as i32).max(b as i32))
        })
        .collect();
    assert!(kinds.len() >= 25, "{kinds:?}");
}

fn capsule_scene(quirks: bool) -> (CollisionSystem, Vec<BodyState>) {
    // A capsule of radius 0.1 and height 1 standing on Z, its lower cap
    // 0.01 into a box top at z = 0.
    let mut sys = CollisionSystem::new(quirks);
    sys.set_envelope(0.).unwrap();
    let floor = ShapeInstance {
        shape: ModelShape::Box {
            half: Vec3::new(1., 1., 0.1),
        },
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
    };
    let capsule = ShapeInstance {
        shape: ModelShape::Capsule {
            radius: 0.1,
            height: 1.,
        },
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
    };
    sys.add(0, 1, 0x7fff, &[floor]).unwrap();
    sys.add(1, 1, 0x7fff, &[capsule]).unwrap();
    let bodies = vec![
        BodyState {
            position: Vec3::new(0., 0., -0.1),
            rotation: Quat::IDENTITY,
            active: false,
            collide: true,
        },
        BodyState {
            position: Vec3::new(0., 0., 0.59),
            rotation: Quat::IDENTITY,
            active: true,
            collide: true,
        },
    ];
    (sys, bodies)
}

#[test]
fn capsule_has_its_height() {
    let (sys, bodies) = capsule_scene(false);
    let out = sys.run(&bodies).unwrap();
    assert_eq!(out.contacts.len(), 1, "{:?}", out.contacts);
    for c in &out.contacts {
        assert!((c.depth + 0.01).abs() < 1e-12, "{c:?}");
        assert!((c.normal - Vec3::Z).norm() < 1e-12);
    }
    // The AABB reaches the cap along Z.
    assert!((out.aabb_min[1].z - (0.59 - 0.6)).abs() < 1e-12);
    // Compiled: half-length = radius, AABB along Y, no contact.
    let (sys, bodies) = capsule_scene(true);
    let out = sys.run(&bodies).unwrap();
    assert!(out.contacts.is_empty());
    assert!((out.aabb_max[1].y - 0.2).abs() < 1e-12);
    // Rays: from above the axis the cap is hit at z = 1.19 (documented),
    // the C++ stub never hits a cap; from the side the documented normal is
    // a unit vector.
    let (sys, bodies) = capsule_scene(false);
    let out = sys.run(&bodies).unwrap();
    let h = ray_hit(
        &sys,
        &out,
        Vec3::new(0., 0., 2.),
        Vec3::new(0., 0., 1.),
        false,
    )
    .unwrap();
    assert_eq!(h.shape, 1);
    assert!(
        (h.point.z - 1.19).abs() < 1e-12 && (h.normal - Vec3::Z).norm() < 1e-12,
        "{h:?}"
    );
    let h = ray_hit(
        &sys,
        &out,
        Vec3::new(1., 0., 0.8),
        Vec3::new(0., 0., 0.8),
        false,
    )
    .unwrap();
    assert!(
        (h.point.x - 0.1).abs() < 1e-12 && (h.normal - Vec3::X).norm() < 1e-12,
        "{h:?}"
    );
    let (sys, bodies) = capsule_scene(true);
    let out = sys.run(&bodies).unwrap();
    assert!(ray_hit(
        &sys,
        &out,
        Vec3::new(0., 0., 2.),
        Vec3::new(0., 0., 0.7),
        true
    )
    .is_none());
}

#[test]
fn hull_aabb_follows_the_offset_shape() {
    // A hull point cloud offset by 0.5 along body X, turned a quarter about Z.
    let quarter = Quat::new(0.5f64.sqrt(), 0., 0., 0.5f64.sqrt());
    let hull = ShapeInstance {
        shape: ModelShape::ConvexHull(vec![
            Vec3::new(-0.1, -0.05, -0.05),
            Vec3::new(0.1, 0.05, 0.05),
        ]),
        position: Vec3::new(0.5, 0., 0.),
        rotation: quarter,
    };
    let body = [BodyState {
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        active: true,
        collide: true,
    }];
    for (quirks, center) in [
        (false, Vec3::new(0.5, 0., 0.)),
        (true, Vec3::new(0., 0.5, 0.)),
    ] {
        let mut sys = CollisionSystem::new(quirks);
        sys.set_envelope(0.).unwrap();
        sys.add(0, 1, 1, std::slice::from_ref(&hull)).unwrap();
        let out = sys.run(&body).unwrap();
        let mid = (out.aabb_min[0] + out.aabb_max[0]) * 0.5;
        assert!((mid - center).norm() < 1e-12, "{quirks}: {mid:?}");
    }
}

#[test]
fn grid_size_selects_the_bin_size() {
    let mut sys = CollisionSystem::new(false);
    sys.set_grid_size(Vec3::new(0.5, 0.5, 0.5)).unwrap();
    assert_eq!(
        sys.grid(),
        chrono_rs::collision::broadphase::GridType::FixedBinSize(Vec3::new(0.5, 0.5, 0.5))
    );
    let mut sys = CollisionSystem::new(true);
    sys.set_grid_resolution([4, 3, 2]).unwrap();
    sys.set_grid_size(Vec3::new(0.5, 0.5, 0.5)).unwrap();
    assert_eq!(
        sys.grid(),
        chrono_rs::collision::broadphase::GridType::FixedResolution([4, 3, 2])
    );
}

#[test]
fn documented_rays_report_the_closest_shape() {
    // Scene 4: the floor triangle is hit at t = 0.75, the C++ code names the
    // last shape of the bin (a ball). Documented mode names the triangle.
    let scene = &scenes()[4];
    let sys = build(scene, true);
    let out = sys.run(&scene.bodies).unwrap();
    let (s, e) = (Vec3::new(-0.9, 0.4, 1.5), Vec3::new(-0.9, 0.4, -0.5));
    let c = ray_hit(&sys, &out, s, e, true).unwrap();
    let d = ray_hit(&sys, &out, s, e, false).unwrap();
    assert_eq!(c.fraction, d.fraction);
    assert_ne!(c.shape, d.shape);
    assert_eq!(sys.shapes()[d.shape].kind as i32, 12);
    // A long box spanning bins hit far along, and a small ball in a later bin
    // hit first: the C++ traversal stops in the first bin.
    let mut sys = CollisionSystem::new(false);
    sys.set_grid_resolution([8, 1, 1]).unwrap();
    let slab = ShapeInstance {
        shape: ModelShape::Box {
            half: Vec3::new(2., 0.1, 0.1),
        },
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
    };
    let ball = ShapeInstance {
        shape: ModelShape::Sphere { radius: 0.1 },
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
    };
    sys.add(0, 1, 0x7fff, &[slab]).unwrap();
    sys.add(1, 1, 0x7fff, &[ball]).unwrap();
    let bodies = [
        BodyState {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            active: true,
            collide: true,
        },
        BodyState {
            position: Vec3::new(1., 0.15, 0.),
            rotation: Quat::IDENTITY,
            active: true,
            collide: true,
        },
    ];
    let out = sys.run(&bodies).unwrap();
    // From the left along a line that meets the slab top at x = 1.07 and
    // enters the ball before.
    let (s, e) = (Vec3::new(-2.5, 0.35, 0.), Vec3::new(2.5, 0., 0.));
    let doc = ray_hit(&sys, &out, s, e, false).unwrap();
    let comp = ray_hit(&sys, &out, s, e, true).unwrap();
    assert_eq!(doc.shape, 1, "{doc:?}");
    assert!(doc.distance < comp.distance, "{doc:?} {comp:?}");
}

#[test]
fn rejections_leave_the_system_unchanged() {
    let scene = &scenes()[0];
    let mut sys = build(scene, true);
    let before = sys.shapes().to_vec();
    let bad = |shape| {
        vec![ShapeInstance {
            shape,
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        }]
    };
    for shapes in [
        bad(ModelShape::Sphere { radius: 0. }),
        bad(ModelShape::Box {
            half: Vec3::new(1., f64::NAN, 1.),
        }),
        bad(ModelShape::RoundedBox {
            half: Vec3::new(0.1, 0.1, 0.1),
            sweep: 0.2,
        }),
        bad(ModelShape::ConvexHull(Vec::new())),
        bad(ModelShape::Triangle([Vec3::ZERO; 3])),
        bad(ModelShape::Cylinder {
            radius: 1.,
            height: -1.,
        }),
    ] {
        assert!(sys.add(20, 1, 1, &shapes).is_none());
    }
    let mut turned = bad(ModelShape::Sphere { radius: 1. });
    turned[0].rotation = Quat::new(2., 0., 0., 0.);
    assert!(sys.add(20, 1, 1, &turned).is_none());
    assert!(sys
        .add(1 << 16, 1, 1, &bad(ModelShape::Sphere { radius: 1. }))
        .is_none());
    let many = bad(ModelShape::TriangleMesh(vec![
        [Vec3::ZERO, Vec3::X, Vec3::Y];
        (1 << 16) + 1
    ]));
    assert!(sys.add(20, 1, 1, &many).is_none());
    assert_eq!(sys.shapes(), &before[..]);
    assert!(sys.set_envelope(-1.).is_none() && sys.set_envelope(f64::NAN).is_none());
    assert!(sys.set_grid_resolution([0, 1, 1]).is_none());
    assert!(sys.set_grid_density(0.).is_none());
    assert!(sys.set_grid_size(Vec3::new(1., 0., 1.)).is_none());
    assert!(sys.set_radii(0., 1.).is_none());
    assert!(sys
        .enable_active_box(Vec3::ZERO, Vec3::new(f64::INFINITY, 0., 0.))
        .is_none());
    // Settings unchanged: the replay still matches.
    let out = sys.run(&scene.bodies).unwrap();
    check(scene, &sys, &out);
    // Missing body, bad body pose.
    assert!(sys.run(&scene.bodies[..11]).is_none());
    let mut bodies = scene.bodies.clone();
    bodies[3].rotation = Quat::new(0.9, 0., 0., 0.);
    assert!(sys.run(&bodies).is_none());
    bodies[3] = scene.bodies[3];
    bodies[3].position.x = f64::NAN;
    assert!(sys.run(&bodies).is_none());
    // Rays: non-finite ends miss; too many rays are rejected.
    assert!(ray_hit(&sys, &out, Vec3::new(f64::NAN, 0., 0.), Vec3::ZERO, true).is_none());
    let inside = Vec3::new(0.3, 0.3, 0.3);
    assert!(ray_hit(&sys, &out, inside, inside, true).is_none());
    let rays = vec![(Vec3::ZERO, Vec3::X); MAX_RAYS + 1];
    assert!(ray_hits(&sys, &out, &rays, true).is_none());
    assert_eq!(
        ray_hits(&sys, &out, &rays[..MAX_RAYS], true).unwrap().len(),
        MAX_RAYS
    );
}

#[test]
fn ray_walks_are_bounded() {
    // Two balls 1000 m apart on a grid of 2^20 x 1 x 1 bins.
    let mut sys = CollisionSystem::new(false);
    sys.set_grid_resolution([1 << 20, 1, 1]).unwrap();
    let ball = ShapeInstance {
        shape: ModelShape::Sphere { radius: 0.1 },
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
    };
    sys.add(0, 1, 0x7fff, std::slice::from_ref(&ball)).unwrap();
    sys.add(1, 1, 0x7fff, &[ball]).unwrap();
    let at = |x: f64| BodyState {
        position: Vec3::new(x, 0., 0.),
        rotation: Quat::IDENTITY,
        active: true,
        collide: true,
    };
    let out = sys.run(&[at(0.), at(1000.)]).unwrap();
    // A direction below the smallest normal number: every crossing is at
    // infinity; the walk stops (C++ never does).
    let start = Vec3::new(500., 0.05, 0.05);
    for quirks in [false, true] {
        let tiny = ray_hit(&sys, &out, start, start + Vec3::new(1e-320, 0., 0.), quirks);
        assert!(tiny.is_none());
    }
    // A full walk along the grid finds the far ball.
    let h = ray_hit(
        &sys,
        &out,
        Vec3::new(1.5, 0., 0.),
        Vec3::new(2000., 0., 0.),
        false,
    )
    .unwrap();
    assert_eq!(h.body, 1);
    // Rays times bins per axis: 63 rays pass, 64 are rejected.
    let per = (1u64 << 20) + 2;
    let most = (MAX_RAY_BIN_STEPS / per) as usize;
    assert_eq!(most, 63);
    let miss = vec![(Vec3::new(0., 5., 0.), Vec3::new(1., 5., 0.)); most + 1];
    assert!(ray_hits(&sys, &out, &miss[..most], false).is_some());
    assert!(ray_hits(&sys, &out, &miss, false).is_none());
}

#[test]
fn box_pairs_fit_their_eight_slots() {
    // PreprocessCount reserves 8 slots for a box pair. Sweep face-face poses:
    // exact alignments and quarter turns on a 0.05 m lattice of offsets,
    // then random turns about the face normal and small tilts, touching,
    // penetrating and separated within the separation.
    use chrono_rs::collision::prims::{prims_collision, ConvexBody, ConvexShape, PrimsOptions};
    let mut seed = 0x9E3779B97F4A7C15u64;
    let mut uniform = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / 9007199254740992.
    };
    let options = PrimsOptions {
        separation: 0.02,
        ..Default::default()
    };
    let mut worst = 0;
    let mut poses = 0;
    for k in 0..100_000 {
        let (ha, hb) = if k % 3 == 0 {
            (Vec3::new(0.2, 0.2, 0.2), Vec3::new(0.2, 0.2, 0.2))
        } else {
            (
                Vec3::new(0.1 + 0.2 * uniform(), 0.1 + 0.2 * uniform(), 0.2),
                Vec3::new(0.1 + 0.2 * uniform(), 0.1 + 0.2 * uniform(), 0.2),
            )
        };
        let (angle, tilt, dx, dy) = if k < 20_000 {
            let lattice = |x: f64| (x * 12.).floor() * 0.05 - 0.3;
            (
                (k % 4) as f64 * std::f64::consts::FRAC_PI_2,
                0.,
                lattice(uniform()),
                lattice(uniform()),
            )
        } else {
            (
                uniform() * std::f64::consts::TAU,
                (uniform() - 0.5) * 0.02,
                (uniform() - 0.5) * 0.6,
                (uniform() - 0.5) * 0.6,
            )
        };
        let gap = [0., -0.002, 0.01, 1e-12][k % 4];
        let turn = Quat::new((angle / 2.).cos(), 0., 0., (angle / 2.).sin());
        let lean = Quat::new((tilt / 2.).cos(), (tilt / 2.).sin(), 0., 0.);
        let a = ConvexBody {
            shape: ConvexShape::Box { half: ha },
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        };
        let b = ConvexBody {
            shape: ConvexShape::Box { half: hb },
            position: Vec3::new(dx, dy, ha.z + hb.z + gap),
            rotation: (turn * lean).normalized(),
        };
        let n = prims_collision(&a, &b, &options).unwrap().contacts.len();
        worst = worst.max(n);
        poses += usize::from(n > 0);
    }
    assert!(poses > 50_000, "{poses}");
    assert!(worst <= 8, "{worst} contacts");
}

#[test]
fn ray_shape_tests_are_bounded() {
    // 1000 bins in a row, 40 balls in each, and rays that cross every bin and miss every
    // ball: each ray tests all 40000 shape entries.
    let mut sys = CollisionSystem::new(false);
    sys.set_grid_resolution([1000, 1, 1]).unwrap();
    sys.set_envelope(0.).unwrap();
    let mut bodies = Vec::new();
    for k in 0..40_000usize {
        let ball = ShapeInstance {
            shape: ModelShape::Sphere { radius: 0.004 },
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        };
        sys.add(k, 1, 0, &[ball]).unwrap();
        bodies.push(BodyState {
            position: Vec3::new((k / 40) as f64 + 0.5, 0.01 * (k % 40) as f64, 0.),
            rotation: Quat::IDENTITY,
            active: true,
            collide: true,
        });
    }
    let out = sys.run(&bodies).unwrap();
    let entries = out.grid.as_ref().unwrap().entries.len();
    assert!(entries >= 40_000);
    let ray = (Vec3::new(0., 0.005, 0.), Vec3::new(1000., 0.005, 0.));
    let most = (MAX_RAY_SHAPE_TESTS / entries as u64) as usize;
    assert!(most < MAX_RAYS);
    // Without the test bound, MAX_RAYS such rays took 10 times the 33 s that `most` rays
    // take in a debug build.
    let hits = ray_hits(&sys, &out, &vec![ray; 64], false).unwrap();
    assert!(hits.iter().all(Option::is_none));
    assert!(ray_hits(&sys, &out, &vec![ray; most + 1], false).is_none());
}

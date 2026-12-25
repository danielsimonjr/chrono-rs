//! The queries of the multicore collision system against the compiled C++
//! (src/tests/rust/collision-queries.sh).
use chrono_rs::collision::broadphase::GridType;
use chrono_rs::collision::query::{CollisionSystemType, CollisionTimers, MAX_LINES, VIS_MAX_MODES};
use chrono_rs::collision::ray::{ray_hit, ray_hit_counted, RayCounts};
use chrono_rs::collision::system::{
    BodyState, CollisionOutcome, CollisionSystem, ModelShape, ShapeInstance,
};
use chrono_rs::collision::ConvexShape;
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::physics::{VIS_AABB, VIS_CONTACTS, VIS_SHAPES};

const TOL: f64 = 1e-12;
const GROUP: i16 = 1;
const MASK: i16 = 0x7fff;

fn v(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn q(r: &[f64]) -> Quat {
    Quat::new(r[0], r[1], r[2], r[3])
}

fn rows(kind: f64) -> Vec<Vec<f64>> {
    include_str!("collision-queries.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect::<Vec<_>>())
        .filter(|r| r[0] == kind)
        .map(|r| r[1..].to_vec())
        .collect()
}

fn instance(r: &[f64]) -> ShapeInstance {
    let p = &r[10..];
    assert_eq!(p.len(), r[9] as usize);
    let (radius, height) = (p[0], p.get(1).copied().unwrap_or(0.));
    let shape = match r[1] as i32 {
        0 => ModelShape::Sphere { radius },
        1 => ModelShape::Ellipsoid { semi_axes: v(p) },
        2 => ModelShape::Box { half: v(p) },
        3 => ModelShape::RoundedBox {
            half: v(p),
            sweep: p[3],
        },
        4 => ModelShape::Cylinder { radius, height },
        5 => ModelShape::RoundedCylinder {
            radius,
            height,
            sweep: p[2],
        },
        6 => ModelShape::Capsule { radius, height },
        7 => ModelShape::ConvexHull(p.chunks(3).map(v).collect()),
        12 => ModelShape::Triangle([v(p), v(&p[3..]), v(&p[6..])]),
        14 => ModelShape::Cone { radius, height },
        t => panic!("type {t}"),
    };
    ShapeInstance {
        shape,
        position: v(&r[2..]),
        rotation: q(&r[5..]),
    }
}

fn scene(quirks: bool) -> (CollisionSystem, Vec<BodyState>, CollisionOutcome) {
    let bodies: Vec<BodyState> = rows(0.)
        .iter()
        .map(|r| BodyState {
            position: v(&r[1..]),
            rotation: q(&r[4..]),
            active: true,
            collide: true,
        })
        .collect();
    let mut system = CollisionSystem::new(quirks);
    for body in 0..bodies.len() {
        let shapes: Vec<ShapeInstance> = rows(1.)
            .iter()
            .filter(|r| r[0] == body as f64)
            .map(|r| instance(r))
            .collect();
        system.add(body, GROUP, MASK, &shapes).unwrap();
    }
    let out = system.run(&bodies).unwrap();
    (system, bodies, out)
}

fn flat(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn close(got: &[f64], want: &[f64], what: &str) {
    assert_eq!(got.len(), want.len(), "{what}");
    for (g, w) in got.iter().zip(want) {
        assert!((g - w).abs() <= TOL, "{what}: {got:?} against {want:?}");
    }
}

#[test]
fn shape_views_match_cpp() {
    let (system, _, out) = scene(true);
    let views = rows(2.);
    assert_eq!(views.len(), 11);
    for (i, r) in views.iter().enumerate() {
        let view = system.shape_view(i, &out).unwrap();
        assert_eq!(system.shapes()[i].kind as i32, r[1] as i32, "Type");
        assert_eq!(system.shape_size(i), Some(r[9] as usize), "Size");
        close(&flat(view.position), &r[2..5], "A");
        let q = view.rotation;
        close(&[q.w, q.x, q.y, q.z], &r[5..9], "R");
        let sizes = match view.shape {
            ConvexShape::Sphere { radius } => vec![radius],
            ConvexShape::Ellipsoid { semi_axes: b } | ConvexShape::Box { half: b } => {
                flat(b).to_vec()
            }
            ConvexShape::RoundedBox { half, sweep } => [&flat(half)[..], &[sweep]].concat(),
            ConvexShape::Cylinder {
                radius,
                half_length: h,
            }
            | ConvexShape::Cone {
                radius,
                half_height: h,
            } => vec![radius, radius, h],
            ConvexShape::RoundedCylinder {
                radius,
                half_length,
                sweep,
            } => vec![radius, radius, half_length, sweep],
            ConvexShape::Capsule {
                radius,
                half_length,
            } => vec![radius, half_length],
            ConvexShape::ConvexHull(p) => p.into_iter().flat_map(flat).collect(),
            ConvexShape::Triangle(p) => p.into_iter().flat_map(flat).collect(),
            other => panic!("{other:?}"),
        };
        close(&sizes, &r[10..], &format!("sizes of shape {i}"));
    }
    assert!(system.shape_view(11, &out).is_none());
    assert!(system.shape_size(11).is_none());
    assert!(system.shape_view(0, &CollisionOutcome::default()).is_none());
    // The documented capsule keeps its half-length.
    let (system, _, out) = scene(false);
    assert_eq!(
        system.shape_view(6, &out).unwrap().shape,
        ConvexShape::Capsule {
            radius: 0.25,
            half_length: 0.75
        }
    );
}

#[test]
fn debug_lines_match_cpp() {
    let (system, _, out) = scene(true);
    let want = rows(3.);
    for (flags, count) in [(VIS_SHAPES, 375), (VIS_AABB, 132), (VIS_CONTACTS, 26)] {
        let lines = system.visualize(&out, flags, 0.5).unwrap();
        let want: Vec<_> = want.iter().filter(|r| r[0] == f64::from(flags)).collect();
        assert_eq!((lines.len(), want.len()), (count, count));
        for (i, (l, r)) in lines.iter().zip(want).enumerate() {
            let got: Vec<f64> = [l.from, l.to, l.color].into_iter().flat_map(flat).collect();
            close(&got, &r[2..], &format!("flags {flags} line {i}"));
        }
    }
    let all = system.visualize(&out, 7, 0.5).unwrap();
    assert_eq!(all.len(), want.len());
    assert!(system.visualize(&out, 0, 0.5).unwrap().is_empty());
    assert_eq!(VIS_MAX_MODES, 5);
    assert!(system.visualize(&out, 8, 0.5).is_none());
    assert!(system.visualize(&out, 1, f64::NAN).is_none());
    assert!(system
        .visualize(&CollisionOutcome::default(), 1, 1.)
        .is_none());
}

fn single(shape: ModelShape, quirks: bool) -> (CollisionSystem, CollisionOutcome) {
    let mut system = CollisionSystem::new(quirks);
    system.set_envelope(0.05).unwrap();
    let at = |position| ShapeInstance {
        shape: shape.clone(),
        position,
        rotation: Quat::IDENTITY,
    };
    system.add(0, GROUP, MASK, &[at(Vec3::ZERO)]).unwrap();
    let body = BodyState {
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        active: true,
        collide: true,
    };
    let out = system.run(&[body]).unwrap();
    (system, out)
}

/// The shape lines of the documented capsule and cone fill the AABB of the
/// shape along its axis.
#[test]
fn capsules_and_cones_are_drawn_where_they_collide() {
    let (radius, height) = (0.25, 1.5);
    let bounds = |shape: ModelShape, quirks| {
        let (system, out) = single(shape, quirks);
        let lines = system.visualize(&out, VIS_SHAPES, 1.).unwrap();
        let z = lines.iter().flat_map(|l| [l.from.z, l.to.z]);
        (
            lines.len(),
            z.clone().fold(f64::MAX, f64::min),
            z.fold(f64::MIN, f64::max),
        )
    };
    let capsule = ModelShape::Capsule { radius, height };
    let (n, lo, hi) = bounds(capsule.clone(), false);
    assert_eq!(n, 156);
    close(&[lo, hi], &[-1.05, 1.05], "capsule");
    let cone = ModelShape::Cone { radius, height };
    let (n, lo, hi) = bounds(cone.clone(), false);
    assert_eq!(n, 24);
    close(&[lo, hi], &[-0.8, 0.8], "cone");
    let (_, lo, hi) = bounds(cone, true);
    close(&[lo, hi], &[0., 0.6], "compiled cone");
    // C++ reads past its array of boxes.
    assert_eq!(bounds(capsule, true).0, 0);
}

#[test]
fn too_many_lines_are_refused() {
    let shapes = |n: usize| -> (CollisionSystem, CollisionOutcome) {
        let mut system = CollisionSystem::new(false);
        let ball = |i: usize| ShapeInstance {
            shape: ModelShape::Sphere { radius: 0.1 },
            position: Vec3::new(i as f64, 0., 0.),
            rotation: Quat::IDENTITY,
        };
        let balls: Vec<_> = (0..n).map(ball).collect();
        system.add(0, GROUP, MASK, &balls).unwrap();
        let body = BodyState {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            active: true,
            collide: true,
        };
        let out = system.run(&[body]).unwrap();
        (system, out)
    };
    let most = MAX_LINES / 144;
    let (system, out) = shapes(most);
    assert_eq!(system.visualize(&out, 1, 1.).unwrap().len(), 144 * most);
    let (system, out) = shapes(most + 1);
    assert!(system.visualize(&out, 1, 1.).is_none());
    assert!(system.visualize(&out, 2, 1.).is_some());
}

#[test]
fn ray_counters_match_cpp() {
    let (system, _, out) = scene(true);
    // The counters follow the grid of a new ChBroadphase.
    assert_eq!(system.grid(), GridType::default());
    assert_eq!(out.grid.as_ref().unwrap().bins_per_axis, [10; 3]);
    let rays = rows(4.);
    assert_eq!(rays.len(), 8);
    let mut total = RayCounts::default();
    let mut sum = [0; 2];
    for r in &rays {
        let mut counts = RayCounts::default();
        let (a, b) = (v(r), v(&r[3..]));
        let hit = ray_hit_counted(&system, &out, a, b, true, &mut counts);
        assert_eq!(hit.is_some(), r[6] != 0.);
        assert_eq!(hit.map_or(0, |h| h.shape), r[7] as usize);
        assert_eq!([counts.bins as f64, counts.shapes as f64], r[8..10]);
        assert_eq!(ray_hit(&system, &out, a, b, true), hit);
        ray_hit_counted(&system, &out, a, b, true, &mut total);
        sum = [sum[0] + counts.bins, sum[1] + counts.shapes];
    }
    assert_eq!([total.bins, total.shapes], sum);
    // An outcome of other shapes is refused, not read out of range.
    let empty = CollisionSystem::new(true);
    let up = (Vec3::new(0., 0., 3.), Vec3::new(0., 0., -3.));
    assert!(ray_hit_counted(&empty, &out, up.0, up.1, true, &mut total).is_none());
    assert_eq!([total.bins, total.shapes], sum);
}

#[test]
fn model_edits_match_cpp() {
    let want = &rows(7.)[0];
    let (mut system, bodies, out) = scene(true);
    assert_eq!(out.contacts.len(), want[0] as usize);
    assert!(system.on_family_change(1, 1 << 3, 0));
    let contacts = |s: &CollisionSystem| s.run(&bodies).unwrap().contacts.len();
    assert_eq!(contacts(&system), want[1] as usize);
    system.clear();
    assert_eq!(contacts(&system), want[2] as usize);
    assert_eq!(want[3], 1.);
    assert!(!system.remove(1));
    assert_eq!(system.shapes().len(), 11);
    assert!(!system.on_family_change(2, 1, 1));

    // The documented system follows every edit.
    let (mut system, bodies, out) = scene(false);
    let contacts = |s: &CollisionSystem| s.run(&bodies).unwrap().contacts.len();
    assert!(!out.contacts.is_empty());
    assert!(system.on_family_change(1, 1 << 3, 0));
    let own = system.shapes().iter().filter(|s| s.body == 1);
    assert!(own.clone().count() > 0 && own.clone().all(|s| (s.family, s.mask) == (1 << 3, 0)));
    assert_eq!(contacts(&system), 0);
    assert!(system.on_family_change(1, GROUP, MASK));
    assert_eq!(contacts(&system), out.contacts.len());
    assert!(!system.on_family_change(2, 1, 1));
    system.clear();
    assert!(system.shapes().is_empty() && system.convex_points().is_empty());
    assert_eq!(contacts(&system), 0);
    assert!(!system.remove(1));
}

/// A system after a removal equals one that never had the body, whose hull
/// points lie before those of the bodies that stay.
#[test]
fn removal_equals_a_system_without_the_body() {
    let (_, bodies, _) = scene(false);
    let models = |ids: &[usize]| {
        let mut system = CollisionSystem::new(false);
        for &id in ids {
            let shapes: Vec<ShapeInstance> = rows(1.)
                .iter()
                .filter(|r| r[0] == (id % 2) as f64)
                .map(|r| instance(r))
                .collect();
            system.add(id, GROUP, MASK, &shapes).unwrap();
        }
        system
    };
    let mut poses = bodies.clone();
    poses.extend(bodies.iter().map(|b| BodyState {
        position: b.position + Vec3::new(0.3, 0.2, 0.1),
        ..*b
    }));
    let mut edited = models(&[1, 0, 3, 2]);
    assert!(edited.remove(1));
    assert!(!edited.remove(1));
    let plain = models(&[0, 3, 2]);
    assert_eq!(edited.shapes(), plain.shapes());
    assert_eq!(edited.convex_points(), plain.convex_points());
    let out = edited.run(&poses).unwrap();
    assert!(out
        .contacts
        .iter()
        .any(|c| c.bodies == (2, 3) || c.bodies == (3, 2)));
    assert_eq!(out, plain.run(&poses).unwrap());
}

#[test]
fn boxes_match_cpp() {
    let (mut system, _, out) = scene(true);
    let want = rows(5.);
    assert_eq!(want[0][0], 0.);
    assert_eq!(system.active_box(), None);
    system
        .enable_active_box(v(&want[1][1..]), v(&want[1][4..]))
        .unwrap();
    let (lo, hi) = system.active_box().unwrap();
    assert_eq!([flat(lo), flat(hi)].concat(), want[1][1..]);
    for r in rows(6.) {
        let (lo, hi) = system.model_box(r[0] as usize, &out).unwrap();
        assert_eq!(lo.x > hi.x && lo.y > hi.y && lo.z > hi.z, r[1] != 0.);
    }
    assert!(system.model_box(2, &out).is_none());
    // The documented box holds the shapes of the body.
    let (system, _, out) = scene(false);
    let (lo, hi) = system.model_box(1, &out).unwrap();
    let least = |f: fn(&Vec3) -> f64| out.aabb_min[5..].iter().map(f).fold(f64::MAX, f64::min);
    let most = |f: fn(&Vec3) -> f64| out.aabb_max[5..].iter().map(f).fold(f64::MIN, f64::max);
    assert_eq!(flat(lo), [least(|p| p.x), least(|p| p.y), least(|p| p.z)]);
    assert_eq!(flat(hi), [most(|p| p.x), most(|p| p.y), most(|p| p.z)]);
    assert!(system.model_box(0, &CollisionOutcome::default()).is_none());
}

/// Each triangle of a mesh is a shape with vertices of its own.
#[test]
fn triangles_of_a_mesh_have_their_own_views_and_lines() {
    let mesh = [
        [Vec3::ZERO, Vec3::X, Vec3::Y],
        [Vec3::X, Vec3::new(1., 1., 0.5), Vec3::Y],
    ];
    let mut system = CollisionSystem::new(false);
    let instance = |shape| ShapeInstance {
        shape,
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
    };
    let shapes = [
        instance(ModelShape::Sphere { radius: 1. }),
        instance(ModelShape::TriangleMesh(mesh.to_vec())),
    ];
    system.add(0, GROUP, MASK, &shapes).unwrap();
    let at = Vec3::new(1., 2., 3.);
    let bodies = [BodyState {
        position: at,
        rotation: Quat::IDENTITY,
        active: true,
        collide: true,
    }];
    let out = system.run(&bodies).unwrap();
    for (i, t) in mesh.iter().enumerate() {
        let view = system.shape_view(1 + i, &out).unwrap();
        assert_eq!(view.shape, ConvexShape::Triangle(t.map(|p| p + at)));
        let lines = system.visualize(&out, VIS_SHAPES, 1.).unwrap();
        for k in 0..3 {
            let line = lines[144 + 3 * i + k];
            assert_eq!((line.from, line.to), (t[k] + at, t[(k + 1) % 3] + at));
        }
    }
}

#[test]
fn timers_cover_the_two_stages() {
    let (system, bodies, out) = scene(false);
    // C++ resets the timers to zero and measures both stages.
    assert_eq!(rows(8.)[0], [0., 0., 1.]);
    let mut timers = CollisionTimers::default();
    let mut times = [1_000_000_000, 1_250_000_000, 3_250_000_000].into_iter();
    let timed = system.run_timed(&bodies, &mut || times.next().unwrap(), &mut timers);
    assert_eq!(timed.as_ref(), Some(&out));
    close(&[timers.broad, timers.narrow], &[0.25, 2.], "timers");
    assert!(system
        .run_timed(&bodies[..1], &mut || 7, &mut timers)
        .is_none());
    // A refused run keeps the times; a clock that goes back gives none.
    close(&[timers.broad, timers.narrow], &[0.25, 2.], "timers");
    let mut times = [3, 2, 1].into_iter();
    let timed = system.run_timed(&bodies, &mut || times.next().unwrap(), &mut timers);
    assert_eq!(timed.as_ref(), Some(&out));
    assert_eq!(timers, CollisionTimers::default());
    timers.broad = 1.;
    timers.reset();
    assert_eq!(timers, CollisionTimers::default());
    // The two stages refuse the state of another scene.
    let stage = system.run_broadphase(&bodies, None).unwrap();
    assert!(stage.contacts.is_empty());
    assert!(system
        .run_narrowphase(&bodies[..1], stage.clone())
        .is_none());
    assert_eq!(system.run_narrowphase(&bodies, stage), Some(out));
}

#[test]
fn type_and_proximities_match_cpp() {
    let (system, _, _) = scene(true);
    let want = &rows(9.)[0];
    assert_eq!(system.system_type() as i32, want[0] as i32);
    assert_eq!(system.report_proximities().len(), want[1] as usize);
    assert_eq!(CollisionSystemType::Bullet as i32, 0);
}

#[test]
fn archives_match_cpp() {
    let strip = |t: &str| t.replace([' ', '\t'], "");
    let mut read = Vec::new();
    for line in include_str!("collision-system-archive.txt").lines() {
        let (name, text) = line.split_once('\t').unwrap();
        let kind = CollisionSystemType::from_archive(text).unwrap();
        assert!(kind.to_archive().unwrap().contains(name));
        assert_eq!(strip(&kind.to_archive().unwrap()), strip(text));
        read.push(kind);
    }
    assert_eq!(
        read,
        [CollisionSystemType::Bullet, CollisionSystemType::Multicore]
    );
    let text = CollisionSystemType::Bullet.to_archive().unwrap();
    for bad in [
        "",
        "{}",
        r#"{"collision_system":{}}"#,
        &text.replace("Bullet\":0", "Bullet\":1"),
        &text.replace("}}", ",\"more\":0}}"),
        &text.replace("SystemE\":0", "SystemE\":1"),
    ] {
        assert!(CollisionSystemType::from_archive(bad).is_none(), "{bad}");
    }
}

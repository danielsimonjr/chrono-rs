//! The hierarchies against a loop over all surfaces, and scenes with exact
//! answers.
use chrono_rs::{
    assets::VisualChannels,
    math::{Frame, Quat, Vec3},
    rays::{Geometry, Material, Mesh, Object, Random, Ray, Scene, Shot},
    surface::TriangleMesh,
};
use std::{
    f64::consts::{FRAC_PI_2, SQRT_2},
    sync::Arc,
};

struct Draw(Random);

impl Draw {
    fn new(seed: u32) -> Self {
        Self(Random::new(seed, 0))
    }
    fn range(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.0.uniform()
    }
    fn vector(&mut self, reach: f64) -> Vec3 {
        let mut v = || self.range(-reach, reach);
        Vec3::new(v(), v(), v())
    }
    fn pose(&mut self, reach: f64) -> Frame {
        let v = self.vector(1.);
        Frame::new(
            self.vector(reach),
            Quat::new(self.range(-1., 1.), v.x, v.y, v.z),
        )
    }
}

fn mesh(vertices: Vec<Vec3>, faces: Vec<[usize; 3]>) -> Arc<Mesh> {
    let surface = TriangleMesh::new(vertices, faces).unwrap();
    Arc::new(Mesh::with_channels(&surface, VisualChannels::default(), Vec::new()).unwrap())
}

// Faces of random size, with needles, duplicates and faces almost without area.
fn soup(draw: &mut Draw, count: usize) -> (Vec<Vec3>, Vec<[usize; 3]>) {
    let mut vertices = Vec::new();
    let mut faces = Vec::new();
    for i in 0..count {
        let a = draw.vector(1.);
        let (e, f) = (draw.vector(0.4), draw.vector(0.4));
        let c = match i % 9 {
            // On the line from a to b.
            0 => a + 0.5 * e + 1e-14 * f,
            // Almost on this line.
            1 => a + 0.5 * e + 1e-9 * f,
            _ => a + f,
        };
        vertices.extend([a, a + e, c]);
        faces.push([3 * i, 3 * i + 1, 3 * i + 2]);
        if i % 11 == 0 {
            faces.push([3 * i + 1, 3 * i, 3 * i + 2]);
        }
    }
    (vertices, faces)
}

#[test]
fn hierarchies_agree_with_a_loop_over_all_surfaces() {
    let mut draw = Draw::new(5);
    let (vertices, faces) = soup(&mut draw, 300);
    let whole = mesh(vertices.clone(), faces.clone());
    let scale = Vec3::new(1.2, 0.7, 2.);
    let mut objects = Vec::new();
    for i in 0..120 {
        let size = draw.range(0.1, 0.8);
        let geometry = match i % 5 {
            0 => Geometry::Sphere { radius: size },
            1 => Geometry::Box {
                half: Vec3::new(size, 0.4, 0.2),
            },
            2 => Geometry::Cylinder {
                radius: size,
                half_height: 0.5,
            },
            3 => Geometry::Capsule {
                radius: 0.2,
                half_height: size,
            },
            _ => Geometry::Mesh {
                mesh: whole.clone(),
                scale,
            },
        };
        let mut o = Object::new(geometry, draw.pose(4.));
        if i % 3 == 0 {
            let turn = Quat::from_axis_angle(draw.vector(1.).normalized(), 0.6);
            o.end = Frame::new(o.start.position + draw.vector(0.5), turn * o.start.rotation);
        }
        o.body = Some(i);
        objects.push(o);
    }
    let keys = [1., 1.5];
    let scene = Scene::new(objects.clone(), Vec::new(), keys).unwrap();
    // Move every object, then put it back. A refit must not lose a surface.
    let mut moved = objects.clone();
    for o in &mut moved {
        o.start = draw.pose(4.);
    }
    let mut refit = Scene::new(moved, Vec::new(), keys).unwrap();
    refit.set_objects(objects.clone(), keys).unwrap();
    let single: Vec<Scene> = (objects.iter())
        .map(|o| Scene::new(vec![o.clone()], Vec::new(), keys).unwrap())
        .collect();
    // One scene for each face of the mesh.
    let face_scenes: Vec<Scene> = (faces.iter())
        .map(|f| {
            let geometry = Geometry::Mesh {
                mesh: mesh(f.map(|i| vertices[i]).to_vec(), vec![[0, 1, 2]]),
                scale,
            };
            let object = Object::new(geometry, objects[4].start);
            Scene::new(vec![object], Vec::new(), keys).unwrap()
        })
        .collect();
    let mut hits = 0;
    for i in 0..3000 {
        let origin = draw.vector(6.);
        let target = draw.vector(3.);
        let direction = match i % 10 {
            0 => Vec3::X,
            1 => -Vec3::Z,
            _ => (target - origin).normalized(),
        };
        let ray = Ray {
            origin,
            direction,
            time: draw.range(0.9, 1.6),
            near: draw.range(0., 1.),
            far: draw.range(2., 14.),
            ignore: (i % 4 == 0).then_some(i % 120),
        };
        let found = scene.nearest(&ray);
        assert_eq!(scene.occluded(&ray), found.is_some());
        let again = refit.nearest(&ray);
        assert_eq!(again.map(|h| h.range), found.map(|h| h.range));
        let each = single.iter().filter_map(|s| s.nearest(&ray));
        let best = each.map(|h| h.range).min_by(f64::total_cmp);
        assert_eq!(found.map(|h| h.range), best, "ray {i}");
        hits += usize::from(best.is_some());

        let still = Ray {
            ignore: None,
            ..ray
        };
        let ranges: Vec<_> = (face_scenes.iter())
            .map(|s| s.nearest(&still).map(|h| h.range))
            .collect();
        let best = ranges.iter().copied().flatten().min_by(f64::total_cmp);
        let mut one = objects[4].clone();
        one.end = one.start;
        let one = Scene::new(vec![one], Vec::new(), keys).unwrap();
        let hit = one.nearest(&still);
        assert_eq!(hit.map(|h| h.range), best, "ray {i}");
        // Two faces with the same vertices have the same range.
        assert!(hit.is_none_or(|h| ranges[h.face] == best), "ray {i}");
    }
    assert!(hits > 1000, "{hits}");
}

fn look(scene: &Scene, origin: Vec3, direction: Vec3) -> Option<(f64, Vec3, [f64; 2])> {
    let ray = Ray {
        origin,
        direction: direction.normalized(),
        time: 0.,
        near: 0.,
        far: 100.,
        ignore: None,
    };
    let hit = scene.nearest(&ray)?;
    let surface = scene.surface(&ray, &hit).unwrap();
    Some((hit.range, surface.normal, surface.uv))
}

fn check(found: Option<(f64, Vec3, [f64; 2])>, range: f64, normal: Vec3, uv: [f64; 2]) {
    let (r, n, t) = found.expect("a hit");
    assert!((r - range).abs() < 1e-12, "{r} for {range}");
    assert!((n - normal).norm() < 1e-12, "{n:?} for {normal:?}");
    for i in 0..2 {
        assert!((t[i] - uv[i]).abs() < 1e-12, "{t:?} for {uv:?}");
    }
}

#[test]
fn single_shapes_have_exact_ranges_normals_and_coordinates() {
    // Far from the origin of the world.
    let base = Vec3::new(4096., -8192., 2048.);
    let turn = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
    let one = |geometry| {
        let object = Object::new(geometry, Frame::new(base, turn));
        Scene::new(vec![object], Vec::new(), [0.; 2]).unwrap()
    };
    // The local axes X and Y point along Y and -X of the world.
    let block = one(Geometry::Box {
        half: Vec3::new(1., 2., 0.5),
    });
    let at = |x, y, z| base + Vec3::new(x, y, z);
    // Local (1, 0.5, 0.25): u = 0.5/4 + 0.5, v = 0.25/1 + 0.5.
    check(
        look(&block, at(-0.5, 5., 0.25), -Vec3::Y),
        4.,
        Vec3::Y,
        [0.625, 0.75],
    );
    // The top at local (0.5, 1, 0.5).
    check(
        look(&block, at(-1., 0.5, 3.), -Vec3::Z),
        2.5,
        Vec3::Z,
        [0.75, 0.75],
    );
    // From the inside, the outward normal of the far side.
    check(
        look(&block, at(0., 0., 0.), Vec3::X),
        2.,
        Vec3::X,
        [0.5, 0.5],
    );
    assert!(look(&block, at(0., 0., 0.6), Vec3::X).is_none());

    let ball = one(Geometry::Sphere { radius: 2. });
    check(
        look(&ball, at(0., 5., 0.), -Vec3::Y),
        3.,
        Vec3::Y,
        [0.75, 0.5],
    );
    let ring = look(&ball, at(5., 0., SQRT_2), -Vec3::X).unwrap();
    assert!((ring.0 - (5. - SQRT_2)).abs() < 1e-12);
    assert!((ring.1 - Vec3::new(1., 0., 1.).normalized()).norm() < 1e-12);

    let can = one(Geometry::Cylinder {
        radius: 1.,
        half_height: 2.,
    });
    // Local (0, -1, 1) has the angle -π/2.
    check(
        look(&can, at(4., 0., 1.), -Vec3::X),
        3.,
        Vec3::X,
        [-0.25, 0.625],
    );
    check(
        look(&can, at(0., 0.5, 4.), -Vec3::Z),
        2.,
        Vec3::Z,
        [0.25, 0.5],
    );
    check(
        look(&can, at(0., 0.5, -4.), Vec3::Z),
        2.,
        -Vec3::Z,
        [0.75, 0.5],
    );
    assert!(look(&can, at(0., 1.5, 4.), -Vec3::Z).is_none());

    let pill = one(Geometry::Capsule {
        radius: 1.,
        half_height: 2.,
    });
    let (range, normal, _) = look(&pill, at(0., 0., 7.), -Vec3::Z).unwrap();
    assert!((range - 4.).abs() < 1e-12 && (normal - Vec3::Z).norm() < 1e-12);

    let sheet = one(Geometry::Mesh {
        mesh: mesh(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]]),
        scale: Vec3::new(2., 4., 1.),
    });
    // The local corner (2, 0, 0) is at (0, 2, 0).
    let (range, normal, _) = look(&sheet, at(-1., 0.5, 3.), -Vec3::Z).unwrap();
    assert!((range - 3.).abs() < 1e-12 && (normal - Vec3::Z).norm() < 1e-12);
    assert!(look(&sheet, at(-3., 1.5, 3.), -Vec3::Z).is_none());
}

#[test]
fn channels_interpolate_and_select_materials() {
    let surface = TriangleMesh::new(
        vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::new(1., 1., 0.)],
        vec![[0, 1, 2], [2, 1, 3]],
    )
    .unwrap();
    let tilt = Vec3::new(0., 1., 1.).normalized();
    let channels = VisualChannels {
        normals: vec![Vec3::Z, Vec3::Z, tilt, tilt],
        uv: vec![[0., 0.], [2., 0.], [0., 3.], [2., 3.]],
        ..Default::default()
    };
    let shape = Mesh::with_channels(&surface, channels.clone(), vec![0, 1]).unwrap();
    let object = Object::new(
        Geometry::Mesh {
            mesh: Arc::new(shape),
            scale: Vec3::new(1., 1., 1.),
        },
        Frame::IDENTITY,
    );
    let materials = vec![Material::default(); 2];
    let scene = Scene::new(vec![object.clone()], materials, [0.; 2]).unwrap();
    for (x, y, material) in [(0.25, 0.5, 0), (0.75, 0.5, 1)] {
        let ray = Ray {
            origin: Vec3::new(x, y, 2.),
            direction: -Vec3::Z,
            time: 0.,
            near: 0.,
            far: 9.,
            ignore: None,
        };
        let hit = scene.nearest(&ray).unwrap();
        let s = scene.surface(&ray, &hit).unwrap();
        assert_eq!((hit.face, s.material), (material, material));
        // Both channels are linear in x and y.
        assert!((s.uv[0] - 2. * x).abs() < 1e-14 && (s.uv[1] - 3. * y).abs() < 1e-14);
        let normal = (Vec3::Z * (1. - y) + tilt * y).normalized();
        assert!((s.normal - normal).norm() < 1e-14);
    }
    // The object needs one more material than its highest offset.
    assert!(Scene::new(vec![object], vec![Material::default()], [0.; 2]).is_none());
    let short = VisualChannels {
        normals: vec![Vec3::Z; 3],
        ..Default::default()
    };
    assert!(Mesh::with_channels(&surface, short, Vec::new()).is_none());
    assert!(Mesh::with_channels(&surface, channels, vec![0]).is_none());
}

#[test]
fn moving_objects_and_sensors_blend_their_poses() {
    let mut ball = Object::new(Geometry::Sphere { radius: 1. }, Frame::IDENTITY);
    ball.end.position = Vec3::new(0., 4., 0.);
    ball.spin = Vec3::Z;
    ball.velocity = Vec3::new(0., 2., 0.);
    ball.center = Vec3::X;
    let scene = Scene::new(vec![ball], Vec::new(), [10., 12.]).unwrap();
    let shot = Shot {
        start: Frame::new(Vec3::new(-5., 0., 0.), Quat::IDENTITY),
        end: Frame::new(Vec3::new(-3., 4., 0.), Quat::IDENTITY),
        time: [10., 12.],
        ignore: None,
    };
    for u in [0., 0.25, 1.] {
        let ray = shot.ray(u, Vec3::X, 0., 9.).unwrap();
        let hit = scene.nearest(&ray).unwrap();
        assert!((hit.range - (4. - 2. * u)).abs() < 1e-12);
        // The hit is 2 m behind the center of mass on the X axis.
        let v = scene.velocity(&ray, hit.object, hit.range);
        assert!((v - Vec3::ZERO).norm() < 1e-12, "{v:?}");
    }
    // Outside the exposure, objects stay at the nearest key.
    let mut late = shot.ray(1., Vec3::X, 0., 9.).unwrap();
    late.time = 20.;
    assert!((scene.nearest(&late).unwrap().range - 2.).abs() < 1e-12);
    // Opposite rotations have no blend.
    let mut turned = shot;
    turned.end.rotation = Quat::new(-1., 0., 0., 0.);
    assert!(turned.ray(0.5, Vec3::X, 0., 9.).is_none());
}

#[test]
fn invalid_scenes_are_rejected_and_a_failed_update_changes_nothing() {
    let shape = |geometry| {
        Scene::new(
            vec![Object::new(geometry, Frame::IDENTITY)],
            vec![],
            [0.; 2],
        )
    };
    assert!(shape(Geometry::Sphere { radius: 0. }).is_none());
    assert!(shape(Geometry::Box { half: Vec3::X }).is_none());
    assert!(shape(Geometry::Cylinder {
        radius: 1.,
        half_height: f64::NAN,
    })
    .is_none());
    assert!(Scene::new(vec![], vec![], [1., 0.]).is_none());
    let ray = Ray {
        origin: Vec3::new(-3., 0., 0.),
        direction: Vec3::X,
        time: 0.,
        near: 0.,
        far: 9.,
        ignore: None,
    };
    // An empty scene has no surface.
    let empty = Scene::new(vec![], vec![], [0.; 2]).unwrap();
    assert!(empty.nearest(&ray).is_none());
    let mut scene = shape(Geometry::Sphere { radius: 1. }).unwrap();
    let mut bad = scene.objects().to_vec();
    bad[0].end.position.x = f64::NAN;
    assert!(scene.set_objects(bad, [0., 1.]).is_none());
    assert!(scene.set_objects(vec![], [0., 1.]).is_none());
    assert_eq!(scene.nearest(&ray).unwrap().range, 2.);
}

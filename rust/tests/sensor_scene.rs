//! The host functions of the ray-traced scenes against sensor-scene.csv and
//! sensor-nvdb-shape.txt of src/tests/rust/sensor-scene.sh.
use chrono_rs::{
    assets::VisualChannels,
    geometry::Cuboid,
    math::{Frame, Quat, Vec3},
    rays::{Geometry, Lighting, Mesh, Object, Ray, Scene},
    sensor::{
        manager::MAX_SPRITE_BODIES,
        volume::{Volume, VolumeShape},
        SensorManager,
    },
    surface::TriangleMesh,
};
use std::sync::Arc;

fn rows(tag: &str) -> Vec<Vec<f64>> {
    include_str!("sensor-scene.csv")
        .lines()
        .filter_map(|line| line.strip_prefix(tag)?.strip_prefix(','))
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn points(values: &[f64]) -> Vec<Vec3> {
    values
        .as_chunks::<3>()
        .0
        .iter()
        .map(|p| Vec3::new(p[0], p[1], p[2]))
        .collect()
}

// Two roundings to f32 of OptiX (the quotient and the limit 1e-3), three of
// Metal (also the logarithm): 3 * 2^-24 of the value.
#[test]
fn the_fog_distance_gives_the_scattering() {
    let rows = rows("f");
    assert_eq!(rows.len(), 11);
    for r in &rows {
        let value = Lighting::fog_scattering_from_distance(r[0]).unwrap();
        for expected in &r[1..] {
            assert!(
                (value - expected).abs() <= 1.8e-7 * expected,
                "{r:?} {value}"
            );
        }
    }
    assert_eq!(Lighting::fog_scattering_from_distance(f64::NAN), None);
    // 1/256 of the light is left.
    let scattering = Lighting::fog_scattering_from_distance(40.).unwrap();
    assert!(((-scattering * 40.).exp() * 256. - 1.).abs() < 1e-14);
}

#[test]
fn the_sprite_list_matches_cpp() {
    let rows = rows("s");
    let list = |r: &[f64]| r.iter().map(|&v| v as usize).collect::<Vec<_>>();
    let mut m = SensorManager::new().unwrap();
    assert!(m.sprites().is_empty());
    for body in [3, 1, 3] {
        assert!(m.add_sprite(body));
    }
    assert_eq!(m.sprites(), list(&rows[0]));
    assert!(m.set_sprites(&[4, 0, 2, 1]) && m.add_sprite(3));
    let expected = list(&rows[1]);
    let read: Vec<_> = (0..5).map(|i| m.sprite(i).unwrap()).collect();
    assert_eq!(read, expected);
    assert_eq!(m.sprite(5), None);
    // The longest list and one body more.
    assert!(!m.set_sprites(&[7; MAX_SPRITE_BODIES + 1]));
    assert_eq!(m.sprites(), expected);
    assert!(m.set_sprites(&[7; MAX_SPRITE_BODIES]) && !m.add_sprite(8));
    assert_eq!(m.sprites(), [7; MAX_SPRITE_BODIES]);
}

// A flat sheet of 5 x 5 vertices in the unit square, as the generator makes it.
fn sheet(normals: bool) -> (TriangleMesh, VisualChannels) {
    let n = 5;
    let vertices = (0..n * n)
        .map(|i| Vec3::new(0.25 * (i % n) as f64 - 0.5, 0.25 * (i / n) as f64 - 0.5, 0.))
        .collect();
    let faces = (0..(n - 1) * (n - 1))
        .flat_map(|i| {
            let k = i / (n - 1) * n + i % (n - 1);
            [[k, k + 1, k + n + 1], [k, k + n + 1, k + n]]
        })
        .collect();
    let channels = VisualChannels {
        normals: vec![Vec3::Z; if normals { n * n } else { 0 }],
        ..VisualChannels::default()
    };
    (TriangleMesh::new(vertices, faces).unwrap(), channels)
}

fn scene_of(mesh: Arc<Mesh>) -> Scene {
    let turned = Frame::new(Vec3::new(2., 0.1, 0.3), Quat::from_axis_angle(Vec3::X, 0.4));
    let mesh = |scale| Geometry::Mesh {
        mesh: Arc::clone(&mesh),
        scale,
    };
    let objects = vec![
        Object::new(mesh(Vec3::splat(1.)), Frame::IDENTITY),
        Object::new(
            Geometry::Sphere { radius: 0.4 },
            Frame::new(Vec3::new(-2., 0., 0.), Quat::IDENTITY),
        ),
        Object::new(mesh(Vec3::new(1.5, 1., 2.)), turned),
    ];
    Scene::new(objects, Vec::new(), [0.; 2]).unwrap()
}

// Range, object and normal of the rays of a grid from above.
fn look(scene: &Scene) -> Vec<Option<(f64, usize, Vec3)>> {
    let mut direction = Vec3::new(0.03, 0.01, -1.);
    assert!(direction.normalize());
    (0..60 * 30)
        .map(|i| {
            let ray = Ray {
                origin: Vec3::new(
                    0.1 * (i % 60) as f64 - 2.93,
                    0.05 * (i / 60) as f64 - 0.74,
                    4.,
                ),
                direction,
                near: 0.,
                far: 100.,
                time: 0.,
                ignore: None,
            };
            let hit = scene.nearest(&ray)?;
            Some((hit.range, hit.object, scene.surface(&ray, &hit)?.normal))
        })
        .collect()
}

// The buffers of the C++ hold the values rounded to f32. A deformed scene is
// the scene of a mesh that has these vertices from the start.
#[test]
fn deformed_meshes_match_cpp() {
    let (inputs, buffers, refused) = (rows("d"), rows("u"), rows("x"));
    assert_eq!((inputs.len(), buffers.len()), (2, 2));
    assert_eq!(refused, [[1.], [1.]]);
    for (input, buffer) in inputs.iter().zip(&buffers) {
        assert_eq!(input[..2], buffer[..2]);
        let count = input[0] as usize;
        let (vertices, normals) = (&input[2..2 + 3 * count], &input[2 + 3 * count..]);
        let (surface, channels) = sheet(!normals.is_empty());
        let mesh = Arc::new(Mesh::with_channels(&surface, channels.clone(), Vec::new()).unwrap());
        let mut scene = scene_of(Arc::clone(&mesh));
        let flat = look(&scene);
        let deformed = mesh.deformed(points(vertices), points(normals)).unwrap();
        let rounded: Vec<f64> = (deformed.vertices().iter())
            .flat_map(|v| [v.x, v.y, v.z])
            .map(|v| f64::from(v as f32))
            .collect();
        assert_eq!(rounded, buffer[2..2 + 3 * count]);
        // Both objects of the mesh change, whichever is named.
        assert_eq!(scene.deform(2, points(vertices), points(normals)), Some(2));
        let bent = look(&scene);
        let direct = TriangleMesh::new(points(vertices), surface.faces().to_vec()).unwrap();
        let channels = VisualChannels {
            normals: points(normals),
            ..channels
        };
        let fresh = Mesh::with_channels(&direct, channels, Vec::new()).unwrap();
        assert_eq!(bent, look(&scene_of(Arc::new(fresh))));
        let hits = |image: &[Option<(f64, usize, Vec3)>], id| {
            image.iter().flatten().filter(|h| h.1 == id).count()
        };
        assert!(hits(&bent, 0) > 100 && hits(&bent, 1) > 50 && hits(&bent, 2) > 100);
        let moved = flat.iter().zip(&bent).filter(|(a, b)| a != b).count();
        assert!(moved > 200, "{moved}");
        // The old normals stay without new ones.
        if !normals.is_empty() {
            let mut kept = scene_of(Arc::clone(&mesh));
            kept.deform(0, points(vertices), Vec::new()).unwrap();
            let mut up = look(&kept).into_iter().flatten().filter(|h| h.1 == 0);
            assert!(up.clone().count() > 100 && up.all(|h| (h.2 - Vec3::Z).norm() < 1e-12));
        }
        // Refused: another count, a value that is not finite, no mesh, no object.
        let v = points(vertices);
        let mut bad = v.clone();
        bad[3].y = f64::NAN;
        let short = v[1..].to_vec();
        for (object, v, n) in [
            (0, short, Vec::new()),
            (0, bad, Vec::new()),
            (0, v.clone(), vec![Vec3::Z]),
            (1, v.clone(), Vec::new()),
            (3, v.clone(), Vec::new()),
        ] {
            assert_eq!(scene.deform(object, v, n), None);
        }
        assert_eq!(look(&scene), bent);
    }
}

// Closed forms: 1e-15 of the value for the order of the factors.
#[test]
fn volumes_match_cpp() {
    let rows = rows("v");
    assert_eq!(rows.len(), 8);
    for r in &rows {
        let size = Vec3::new(r[0], r[1], r[2]);
        let volume = Volume::new(size, r[3], r[4] == 1.).unwrap();
        let i = volume.body.inertia;
        for (value, expected) in [volume.body.mass(), i.x, i.y, i.z].iter().zip(&r[5..]) {
            assert!(
                (value - expected).abs() <= 1e-15 * expected,
                "{r:?} {value}"
            );
        }
        assert_eq!(r[9..12], [0.; 3]);
        assert_eq!(volume.shape.is_some(), r[12] == 1.);
        if let Some(shape) = volume.shape {
            assert_eq!(
                shape.geometry.unwrap().lengths(),
                Vec3::new(r[13], r[14], r[15])
            );
        }
    }
    let one = Vec3::splat(1.);
    for (size, density) in [
        (Vec3::new(0., 1., 1.), 1.),
        (Vec3::new(1., -1., 1.), 1.),
        (Vec3::new(1., 1., f64::NAN), 1.),
        (one, 0.),
        (one, -2.),
        (one, f64::INFINITY),
    ] {
        assert!(
            Volume::new(size, density, true).is_none(),
            "{size:?} {density}"
        );
    }
}

#[test]
fn volume_shapes_are_archived_as_cpp() {
    let (lengths, text) = include_str!("sensor-nvdb-shape.txt")
        .split_once('\n')
        .unwrap();
    let lengths: Vec<f64> = lengths.split(',').map(|v| v.parse().unwrap()).collect();
    let compact = |s: &str| s.split_whitespace().collect::<String>();
    let shape = VolumeShape::from_archive(text).unwrap();
    assert_eq!(shape.geometry.unwrap().lengths(), points(&lengths)[0]);
    assert_eq!(compact(&shape.to_archive().unwrap()), compact(text));
    let cuboid = Cuboid::new(points(&lengths)[0]).unwrap();
    assert_eq!(shape, VolumeShape::new(cuboid));
    // The default has a box of zero size; every flag has its own field.
    let mut other = VolumeShape::default();
    assert_eq!(other.geometry, None);
    for k in 0..3 {
        *[
            &mut other.visible,
            &mut other.mutable,
            &mut other.double_faced,
        ][k] ^= true;
        assert_eq!(
            VolumeShape::from_archive(&other.to_archive().unwrap()),
            Some(other.clone())
        );
    }
    for (old, new) in [
        ("ChNVDBShape", "ChNVDBshape"),
        ("is_mutable", "mutable"),
        ("\"BOX\"", "\"SPHERE\""),
        ("0.7", "-0.7"),
        ("[ \n", "[ {}\n"),
        ("\"gbox\"", "\"more\": 1, \"gbox\""),
    ] {
        assert!(text.contains(old), "{old}");
        assert_eq!(
            VolumeShape::from_archive(&text.replace(old, new)),
            None,
            "{old}"
        );
    }
}

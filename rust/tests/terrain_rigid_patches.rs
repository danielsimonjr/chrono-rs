//! Replays `terrain-rigid-patches.csv` from RigidTerrain.cpp
//! (src/tests/rust/terrain-rigid-patches.sh): patch records and ground
//! bodies of `RigidTerrain::Patch` (PatchType, names, friction, colour,
//! texture, tiles, collision family), RemovePatch and BindPatch, the
//! `ChTerrain` functors, the point-cloud patch and the mesh exports.
use chrono_rs::color::Color;
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::physics::System;
use chrono_rs::surface::ConnectedAsset;
use chrono_rs::terrain::{PatchType, PointCloudOptions, Terrain};
use std::sync::Arc;

/// Box records, tiles and functor values are closed-form doubles; mesh and
/// point-cloud hits come from the single-precision Bullet ray as in
/// terrain-rigid. Point-cloud vertices: the Taubin sums of C++ run over an
/// unordered set, here in ascending order; ten passes keep the difference
/// within a few ulp of the heights (below 1e-12 m).
const TOL: f64 = 1e-11;
const MESH_TOL: f64 = 1e-12;
/// Hits on the triangle soup (the slope.bmp patch, friction 0.7): Bullet
/// casts the ray against a GImpact shape, whose single-precision hit
/// fraction is computed differently from the margin-inflated triangle test
/// of the port; the hits agree to 2.4e-7 m (one float ulp of the 1000 m
/// ray) and the normals to 4e-8.
const SOUP_TOL: f64 = 5e-7;

fn rows() -> Vec<Vec<f64>> {
    include_str!("terrain-rigid-patches.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn mu(v: f32) -> f64 {
    f64::from(v)
}

fn z(a: f64) -> Quat {
    Quat::from_axis_angle(Vec3::Z, a)
}

fn obj() -> ConnectedAsset {
    let text = include_str!("../../data/vehicle/terrain/meshes/halfround_100mm.obj");
    ConnectedAsset::from_obj(text, true, true).unwrap()
}

fn slope(rows: &[Vec<f64>]) -> (usize, Vec<u16>) {
    let r = rows.iter().find(|r| r[0] == 8.0).unwrap();
    let w = r[2] as usize;
    (w, r[4..].iter().map(|&g| g as u16).collect())
}

pub fn cloud() -> Vec<Vec3> {
    let mut cloud = Vec::new();
    for i in 0..=40 {
        for j in 0..=32 {
            let (x, y) = (-5.2 + i as f64 * 0.26, -4.2 + j as f64 * 0.2625);
            let z = 0.4 * (0.9 * x).sin() * (0.6 * y).cos()
                + if x > 1. { 0.5 } else { 0. }
                + 0.002 * ((i * 7 + j * 3) % 5) as f64;
            cloud.push(Vec3::new(x, y, z));
        }
    }
    cloud
}

/// Scene 10 before Initialize.
fn scene10(rows: &[Vec<f64>]) -> Terrain {
    let mut t = Terrain::flat(0., mu(0.8)).unwrap();
    let a = t
        .add_box_patch(
            Frame::new(Vec3::new(1., 2., 0.3), z(0.4)),
            6.,
            4.,
            0.5,
            None,
            mu(0.9),
        )
        .unwrap();
    let b = t
        .add_box_patch(
            Frame::new(Vec3::new(-5., 0., 0.), Quat::IDENTITY),
            7.,
            3.2,
            2.,
            Some(1.5),
            mu(0.55),
        )
        .unwrap();
    t.add_mesh_asset(
        Frame::new(Vec3::new(3., -2., 0.25), z(0.4)),
        obj(),
        "halfround_100mm",
        0.01,
        mu(0.6),
    )
    .unwrap();
    let (w, levels) = slope(rows);
    let frame = Frame::new(Vec3::new(0., 6., 0.1), Quat::from_axis_angle(Vec3::X, 0.1));
    t.add_height_map_patch(frame, w, &levels, 4., 2., -0.2, 0.3, 0., mu(0.7))
        .unwrap();
    let hmap = t.patch_mut(3).unwrap();
    hmap.set_visualization(false);
    assert!(t.set_connected_mesh(3, false));
    assert!(!t.set_connected_mesh(0, false));
    t.patch_mut(a).unwrap().set_color(Color::new(0.2, 0.4, 0.6));
    assert!(t.patch_mut(b).unwrap().set_texture("slope.bmp", 2., 3.));
    assert!(t.set_collision_family(5));
    t
}

fn check_patches(scene: f64, t: &Terrain, sys: &System, rows: &[Vec<f64>]) -> usize {
    let mut n = 0;
    for r in rows.iter().filter(|r| r[0] == 1. && r[1] == scene) {
        let p = t.patch(r[2] as usize).unwrap();
        let ctx = format!("scene {scene} patch {}", r[2]);
        assert_eq!(p.kind(), PatchType::from_index(r[3] as u32), "{ctx}");
        assert_eq!(p.name(), format!("patch_{}", r[4]), "{ctx}");
        assert_eq!(p.friction(), r[5], "{ctx}");
        assert_eq!(p.visualize(), r[6] == 1., "{ctx}");
        let c = p.color();
        assert_eq!([c.r, c.g, c.b].map(f64::from), [r[7], r[8], r[9]], "{ctx}");
        assert_eq!(p.texture().is_some(), r[10] == 1., "{ctx}");
        let scale = p.texture().map_or([1., 1.], |t| t.scale.map(f64::from));
        assert_eq!(scale, [r[11], r[12]], "{ctx}");
        assert!((p.radius().unwrap() - r[24]).abs() <= TOL, "{ctx}");
        let tiles = p.tiles();
        if r[21] == 0. {
            // C++ bound the body before Initialize: no family was set.
            assert!(p.ground_body().is_none(), "{ctx}");
        } else {
            let b = sys.body(p.ground_body().unwrap()).unwrap();
            assert_eq!(b.name(), p.name(), "{ctx}");
            assert_eq!(
                [b.position.x, b.position.y, b.position.z],
                [r[13], r[14], r[15]],
                "{ctx}"
            );
            let q = b.orientation;
            for (a, e) in [q.w, q.x, q.y, q.z].iter().zip(&r[16..20]) {
                assert!((a - e).abs() <= TOL, "{ctx}: rotation {a} vs {e}");
            }
            assert_eq!(b.fixed, r[20] == 1., "{ctx}");
            assert_eq!(f64::from(b.family), r[21], "{ctx}");
            assert_eq!(f64::from(b.mask), r[22], "{ctx}");
        }
        let shapes: Vec<_> = rows
            .iter()
            .filter(|s| s[0] == 2. && s[1] == scene && s[2] == r[2])
            .collect();
        assert_eq!(shapes.len() as f64, r[23], "{ctx}");
        if p.kind() == Some(PatchType::Box) {
            assert_eq!(tiles.len(), shapes.len(), "{ctx}");
            if let Some(g) = p.ground_body() {
                // The collision box of the body lies half a thickness below
                // the top face, as the compiled shapes do.
                let offset = sys.body(g).unwrap().reference_to_com.position;
                for (x, e) in [offset.x, offset.y, offset.z]
                    .iter()
                    .zip([0., 0., shapes[0][6]])
                {
                    assert!((x - e).abs() <= TOL, "{ctx} collision box: {x} vs {e}");
                }
            }
            for (tile, s) in tiles.iter().zip(&shapes) {
                let a = [
                    tile.center.x,
                    tile.center.y,
                    tile.center.z,
                    tile.size.x,
                    tile.size.y,
                    tile.size.z,
                ];
                for (x, e) in a.iter().zip(&s[4..10]) {
                    assert!((x - e).abs() <= TOL, "{ctx} tile {}: {x} vs {e}", s[3]);
                }
            }
        } else {
            assert!(tiles.is_empty() && shapes.len() == 1, "{ctx}");
        }
        n += 1;
    }
    n
}

fn check_queries(scene: f64, t: &Terrain, rows: &[Vec<f64>], tol: f64) -> (usize, f64) {
    let (mut n, mut worst) = (0, 0f64);
    for r in rows.iter().filter(|r| r[0] == 3. && r[1] == scene) {
        let loc = Vec3::new(r[3], r[4], r[5]);
        let ctx = format!("scene {scene} query {}", r[2]);
        assert_eq!(t.find_point(loc).unwrap().is_some(), r[6] == 1., "{ctx}");
        let q = t.query(loc).unwrap();
        let a = [
            q.height, q.point.x, q.point.y, q.point.z, q.normal.x, q.normal.y, q.normal.z,
        ];
        let soup = r[14] == mu(0.7) && r[6] == 1.;
        for (k, (x, e)) in a.iter().zip(&r[7..14]).enumerate() {
            let err = (x - e).abs();
            let tol = if soup { SOUP_TOL } else { tol };
            assert!(err <= tol, "{ctx} field {k}: {x} vs {e}");
            worst = worst.max(err);
        }
        assert_eq!(q.friction, r[14], "{ctx}");
        assert_eq!(t.height(loc), Some(q.height), "{ctx}");
        assert_eq!(t.point(loc), Some(q.point), "{ctx}");
        assert_eq!(t.normal(loc), Some(q.normal), "{ctx}");
        assert_eq!(t.coefficient_friction(loc), Some(q.friction), "{ctx}");
        n += 1;
    }
    (n, worst)
}

fn fnv48(files: &[(String, String)]) -> (usize, u64) {
    let mut h: u64 = 0xcbf29ce484222325;
    let mut bytes = 0;
    for (_, text) in files {
        for &c in text.as_bytes() {
            h ^= u64::from(c);
            h = h.wrapping_mul(0x100000001b3);
        }
        bytes += text.len();
    }
    (bytes, h & ((1 << 48) - 1))
}

#[test]
fn replays_patch_records_bodies_and_exports() {
    let rows = rows();
    assert_eq!(rows.len(), 5028);
    let mut t = scene10(&rows);
    let mut sys = System::new(Vec3::new(0., 0., -9.81));
    assert!(t.initialize(&mut sys));
    assert_eq!(check_patches(10., &t, &sys, &rows), 4);
    let (n, worst) = check_queries(10., &t, &rows, TOL);
    assert_eq!(n, 102);
    // The envelope moves the height on a slope, and its default gives the compiled values again.
    let slope = |r: &&Vec<f64>| r[0] == 3. && r[1] == 10. && r[6] == 1. && r[13].abs() < 0.999;
    let r = rows.iter().find(slope).unwrap();
    let height = |t: &Terrain| t.query(Vec3::new(r[3], r[4], r[5])).unwrap().height;
    let before = height(&t);
    for bad in [-1e-9, 1. + 1e-9, f64::NAN, f64::INFINITY] {
        assert!(!t.set_mesh_envelope(bad));
    }
    assert_eq!(height(&t), before);
    assert!(t.set_mesh_envelope(0.));
    assert!((height(&t) - before).abs() > 1e-5);
    assert!(t.set_mesh_envelope(0.03));
    assert_eq!(check_queries(10., &t, &rows, TOL).0, n);
    // Exports: the height-map stem is the JSON/Wasm file stem.
    let mut named = t.clone();
    set_stem(&mut named, 3, "slope");
    // Kind 2 (smoothed POV-Ray) needs write_mesh_povray to accept a mesh
    // whose normal count differs from its vertex count (the half-round OBJ
    // has none), as WriteMeshPovray does; it returns None until then.
    assert!(named.export_mesh_povray(true).is_none());
    for (kind, files) in [
        (0., named.export_mesh_wavefront().unwrap()),
        (1., named.export_mesh_povray(false).unwrap()),
    ] {
        let r = rows.iter().find(|r| r[0] == 7. && r[2] == kind).unwrap();
        assert_eq!(files.len() as f64, r[3]);
        let (bytes, hash) = fnv48(&files);
        assert_eq!(
            (bytes as f64, hash as f64),
            (r[4], r[5]),
            "export kind {kind}: {files:?}"
        );
    }
    // Scene 11: RemovePatch decrements the count, so the new box repeats patch_4.
    let removed = t.remove_patch(1, Some(&mut sys)).unwrap();
    let old = sys.body(removed.ground_body().unwrap()).unwrap();
    assert_eq!(old.mask, 0);
    let c = t
        .add_box_patch(
            Frame::new(Vec3::new(4., 4., -0.2), Quat::IDENTITY),
            2.,
            2.,
            0.3,
            Some(0.7),
            mu(0.4),
        )
        .unwrap();
    assert!(t.bind_patch(c, &mut sys));
    assert_eq!(check_patches(11., &t, &sys, &rows), 4);
    let (n11, w11) = check_queries(11., &t, &rows, TOL);
    assert_eq!(n11, 11);
    println!("scene 10: {n} queries, largest error {worst:e}; scene 11 {w11:e}");
}

fn set_stem(t: &mut Terrain, i: usize, name: &str) {
    assert!(t.patch_mut(i).unwrap().set_mesh_name(name));
}

#[test]
fn bind_before_initialize_and_initialize_without_patches() {
    let rows = rows();
    let mut sys = System::new(Vec3::ZERO);
    let mut t = Terrain::flat(0., mu(0.8)).unwrap();
    assert!(!t.initialize(&mut sys));
    assert!(!t.is_initialized());
    let p = t
        .add_box_patch(
            Frame::new(Vec3::ZERO, Quat::IDENTITY),
            2.,
            2.,
            1.,
            None,
            mu(0.8),
        )
        .unwrap();
    assert!(!t.bind_patch(p, &mut sys));
    assert_eq!(sys.bodies().len(), 0);
    assert_eq!(check_patches(12., &t, &sys, &rows), 1);
    assert!(t.initialize(&mut sys));
    assert_eq!(check_patches(13., &t, &sys, &rows), 1);
    // A second Initialize adds nothing.
    assert!(t.initialize(&mut sys));
    assert_eq!(sys.bodies().len(), 1);
}

#[test]
fn replays_terrain_functors() {
    let rows = rows();
    let mut sys = System::new(Vec3::ZERO);
    let mut t = Terrain::flat(0., mu(0.8)).unwrap();
    t.add_patch(
        Frame::new(Vec3::new(0., 0., 0.2), Quat::from_axis_angle(Vec3::Y, 0.1)),
        4.,
        4.,
        mu(0.5),
    )
    .unwrap();
    t.initialize(&mut sys);
    t.register_height_functor(Arc::new(|l: Vec3| 0.1 * l.x - 0.2 * l.y));
    assert_eq!(check_queries(14., &t, &rows, TOL).0, 4);
    t.register_point_functor(Arc::new(|l: Vec3| Vec3::new(l.x, l.y, 0.3 * l.x)));
    t.register_normal_functor(Arc::new(|_| Vec3::new(-0.1, 0.2, 1.).normalized()));
    t.register_friction_functor(Arc::new(|l: Vec3| (0.3 + 0.01 * l.x) as f32));
    assert_eq!(check_queries(15., &t, &rows, TOL).0, 4);
}

fn check_mesh(scene: f64, t: &Terrain, i: usize, rows: &[Vec<f64>]) -> f64 {
    let head = rows.iter().find(|r| r[0] == 4. && r[1] == scene).unwrap();
    let mesh = &t.patch(i).unwrap().mesh().unwrap().mesh;
    assert_eq!(mesh.vertices().len() as f64, head[2], "scene {scene}");
    assert_eq!(mesh.faces().len() as f64, head[3], "scene {scene}");
    assert!((t.patch(i).unwrap().radius().unwrap() - head[4]).abs() <= TOL);
    let mut worst = 0f64;
    for r in rows.iter().filter(|r| r[0] == 5. && r[1] == scene) {
        let v = mesh.vertices()[r[2] as usize];
        for (a, e) in [v.x, v.y, v.z].iter().zip(&r[3..6]) {
            let err = (a - e).abs();
            assert!(err <= MESH_TOL, "scene {scene} vertex {}: {a} vs {e}", r[2]);
            worst = worst.max(err);
        }
    }
    for r in rows.iter().filter(|r| r[0] == 6. && r[1] == scene) {
        let f = mesh.faces()[r[2] as usize];
        assert_eq!(
            f.map(|k| k as f64),
            [r[3], r[4], r[5]],
            "scene {scene} face {}",
            r[2]
        );
    }
    worst
}

fn cloud_terrain(compiled: bool) -> Terrain {
    let cloud = cloud();
    let mut t = Terrain::flat(0., mu(0.8)).unwrap();
    let refined = PointCloudOptions {
        max_refinements: 3,
        refine_angle_limit: 10.,
        smoothing_factor: 0.25,
        max_edge_length: 0.4,
        sweep_sphere_radius: 0.001,
        compiled_quirks: compiled,
    };
    let frame = Frame::new(Vec3::new(0.5, -0.3, 0.1), z(0.2));
    t.add_point_cloud_patch(frame, &cloud, 10., 8., 8, 20, &refined, mu(0.65))
        .unwrap();
    let coarse = PointCloudOptions {
        max_refinements: 0,
        refine_angle_limit: 30.,
        smoothing_factor: 0.,
        max_edge_length: 1.,
        sweep_sphere_radius: 0.,
        compiled_quirks: compiled,
    };
    let frame = Frame::new(Vec3::new(30., 0., 0.), Quat::IDENTITY);
    t.add_point_cloud_patch(frame, &cloud, 10., 8., 30, 20, &coarse, mu(0.35))
        .unwrap();
    t
}

#[test]
fn replays_point_cloud_patches() {
    let rows = rows();
    let t = cloud_terrain(true);
    assert_eq!(t.patch(0).unwrap().kind(), Some(PatchType::Mesh));
    let w16 = check_mesh(16., &t, 0, &rows);
    let w17 = check_mesh(17., &t, 1, &rows);
    let (n16, q16) = check_queries(16., &t, &rows, TOL);
    let (n17, q17) = check_queries(17., &t, &rows, TOL);
    assert_eq!((n16, n17), (117, 54));
    println!("point cloud vertices {w16:e} {w17:e}, queries {q16:e} {q17:e}");
    // The documented skip of nearly flat faces refines less than the compiled test.
    let documented = cloud_terrain(false);
    let a = documented
        .patch(0)
        .unwrap()
        .mesh()
        .unwrap()
        .mesh
        .faces()
        .len();
    let b = t.patch(0).unwrap().mesh().unwrap().mesh.faces().len();
    assert!(a < b, "{a} vs {b}");
}

#[test]
fn location_dependent_contact_friction() {
    use chrono_rs::physics::contact_material::DefaultComposition;
    use chrono_rs::terrain::RigidPatch;
    let mut sys = System::new(Vec3::ZERO);
    let mut t = Terrain::flat(0., mu(0.8)).unwrap();
    t.add_patch(Frame::new(Vec3::ZERO, Quat::IDENTITY), 4., 4., mu(0.5))
        .unwrap();
    let p = Vec3::new(1., 0., 0.);
    // Switched on without a functor: Initialize clears the flag.
    t.use_location_dependent_friction(true);
    assert!(t.initialize(&mut sys));
    assert!(!t.uses_location_dependent_friction());
    t.register_friction_functor(Arc::new(|l: Vec3| (0.3 + 0.01 * l.x) as f32));
    assert_eq!(t.contact_friction(p, 0.9, &DefaultComposition), None);
    t.use_location_dependent_friction(true);
    // The composite takes the smaller of the functor value and the other surface.
    assert_eq!(
        t.contact_friction(p, 0.9, &DefaultComposition),
        Some(0.31f32)
    );
    assert_eq!(
        t.contact_friction(p, 0.2, &DefaultComposition),
        Some(0.2f32)
    );
    let first: &RigidPatch = t.patch(0).unwrap();
    assert_eq!(first.kind(), Some(PatchType::Box));
    assert_ne!(first.kind(), Some(PatchType::HeightMap));
}

//! `ChCollisionInfo` against compiled C++ (src/tests/rust/collision-info.sh):
//! the default record before and after `SetDefaultEffectiveCurvatureRadius`,
//! the copy constructor with and without swap, and `SwapModels`.
use chrono_rs::{collision::CollisionInfo, math::Vec3};

// Every value is copied or negated: bit-exact, signed zeros included.
const CACHE: [f32; 6] = [1.5, -2.25, 3.125, 0.1, -0.2, 0.3];

fn index(x: f64) -> Option<usize> {
    (x >= 0.).then_some(x as usize)
}

fn v(x: &[f64]) -> Vec3 {
    Vec3::new(x[0], x[1], x[2])
}

fn filled(x: &[f64]) -> CollisionInfo {
    CollisionInfo {
        model_a: index(x[2]),
        model_b: index(x[3]),
        shape_a: index(x[4]),
        shape_b: index(x[5]),
        vp_a: v(&x[6..9]),
        vp_b: v(&x[9..12]),
        vn: v(&x[12..15]),
        distance: x[15],
        eff_radius: x[16],
        reaction_cache: (x[17] == 1.).then_some(CACHE),
    }
}

fn row(case: f64, info: &CollisionInfo) -> Vec<f64> {
    let id = |g: Option<usize>| g.map_or(-1., |g| g as f64);
    let mut out = vec![
        case,
        CollisionInfo::default_effective_curvature_radius(),
        id(info.model_a),
        id(info.model_b),
        id(info.shape_a),
        id(info.shape_b),
    ];
    for p in [info.vp_a, info.vp_b, info.vn] {
        out.extend([p.x, p.y, p.z]);
    }
    out.extend([
        info.distance,
        info.eff_radius,
        f64::from(u8::from(info.reaction_cache.is_some())),
    ]);
    out.extend(info.reaction_cache.unwrap_or([0.; 6]).map(f64::from));
    out
}

#[test]
fn collision_info_matches_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("collision-info.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 10);
    // The generator's sequence, with its default radius changes.
    let mut actual = vec![row(0., &CollisionInfo::default())];
    assert!(CollisionInfo::set_default_effective_curvature_radius(0.2));
    actual.push(row(1., &CollisionInfo::default()));
    let a = filled(&rows[2]);
    actual.push(row(2., &a));
    actual.push(row(3., &a.copied(false)));
    actual.push(row(4., &a.copied(true)));
    let mut b = a;
    b.swap_models();
    actual.push(row(5., &b));
    assert!(CollisionInfo::set_default_effective_curvature_radius(
        0.0125
    ));
    let mut c = filled(&rows[6]);
    actual.push(row(6., &c));
    actual.push(row(7., &c.copied(true)));
    c.swap_models();
    c.swap_models();
    actual.push(row(8., &c));
    let mut d = CollisionInfo::default();
    d.swap_models();
    actual.push(row(9., &d));
    for (got, want) in actual.iter().zip(&rows) {
        assert_eq!(got.len(), want.len());
        for (k, (a, e)) in got.iter().zip(want).enumerate() {
            assert_eq!(
                a.to_bits(),
                e.to_bits(),
                "case {} column {k}: {a} != {e}",
                want[0]
            );
        }
    }
    eprintln!("collision-info: {} cases, largest error 0", rows.len());
}

#[test]
fn collision_info_rejects_without_change() {
    assert!(CollisionInfo::set_default_effective_curvature_radius(0.1));
    for bad in [0., -0.1, f64::NAN, f64::INFINITY] {
        assert!(!CollisionInfo::set_default_effective_curvature_radius(bad));
        assert_eq!(CollisionInfo::default_effective_curvature_radius(), 0.1);
    }
    let info = CollisionInfo::default();
    assert!(info.is_valid());
    for bad in [
        CollisionInfo {
            vp_a: Vec3::new(f64::NAN, 0., 0.),
            ..info
        },
        CollisionInfo {
            vn: Vec3::new(0., f64::INFINITY, 0.),
            ..info
        },
        CollisionInfo {
            distance: f64::NAN,
            ..info
        },
        CollisionInfo {
            eff_radius: -1.,
            ..info
        },
        CollisionInfo {
            reaction_cache: Some([f32::NAN; 6]),
            ..info
        },
    ] {
        assert!(!bad.is_valid());
    }
}

#[test]
fn scalar_mesh_contacts_read_the_default_radius() {
    use chrono_rs::{
        geometry::CollisionMesh,
        math::Frame,
        physics::{Body, MeshContactMode, Nsc, System},
        surface::TriangleMesh,
    };
    let triangle = || {
        let v = Vec3::new;
        let mesh = TriangleMesh::new(
            vec![v(-1., -1., 0.), v(1., -1., 0.), v(0., 1., 0.)],
            vec![[0, 1, 2]],
        );
        CollisionMesh::new(mesh.unwrap()).unwrap()
    };
    for radius in [0.1, 0.25] {
        assert!(CollisionInfo::set_default_effective_curvature_radius(
            radius
        ));
        // Mesh against a box through the scalar Bullet detector.
        let mut world = System::new(Vec3::ZERO);
        assert!(world.set_nsc(Some(Nsc::default())));
        world.mesh_contact_mode = MeshContactMode::Scalar;
        let mut floor = Body::cuboid(1., Vec3::new(0., 0., -0.1), Vec3::new(4., 4., 0.2)).unwrap();
        floor.fixed = true;
        floor.collision_envelope = 0.01;
        let mut plate = Body::new(1., Vec3::new(0., 0., 0.004)).unwrap();
        plate.mesh = Some(triangle());
        plate.mesh_sweep_radius = 0.005;
        plate.collision_envelope = 0.01;
        world.add_body(floor);
        world.add_body(plate);
        let hits = world.contacts().unwrap();
        assert!(!hits.is_empty());
        assert!(hits.iter().all(|h| h.contact.effective_radius == radius));
        // Mesh against mesh: connected triangle contacts.
        let lower = Frame::default();
        let upper = Frame {
            position: Vec3::new(0., 0., 0.004),
            ..Frame::default()
        };
        let pair = triangle()
            .mesh_contacts(lower, &triangle(), upper, 0.005, 0.005)
            .unwrap();
        assert!(!pair.is_empty());
        assert!(pair.iter().all(|c| c.effective_radius == radius));
    }
}

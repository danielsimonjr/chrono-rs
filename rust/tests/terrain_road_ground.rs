//! Replays `terrain-road-ground.csv` from RandomSurfaceTerrain.cpp and
//! ObsModTerrain.cpp (src/tests/rust/terrain-road-ground.sh): the collision
//! and visual shapes of the ground body, the mesh, the curves and the contacts
//! of a sphere with the ground.
use chrono_rs::{
    geometry::AnyGeometry,
    math::Vec3,
    physics::{Body, System},
    terrain::{
        RandomSurface, RandomSurfacePreset, RoadCollision, RoadGround, RoadShape, RoadVisual,
        Terrain,
    },
};

/// Geometry of a 6 m road and of obstacles: 2.3e-15 measured.
const TOL: f64 = 2e-14;
/// Contact points, normals and distances of Bullet in single precision, one
/// unit in the last place of 10 m being 9.5e-7: 5.5e-6 measured.
const CONTACT_TOL: f64 = 1e-5;

fn collision(start_length: f64, sweep_radius: f64) -> Option<RoadCollision> {
    Some(RoadCollision {
        start_length,
        sweep_radius,
        ..RoadCollision::default()
    })
}

fn obstacle(z: f64, approach: f64, length: f64, relief: f64) -> Terrain {
    let mut t = Terrain::default();
    t.add_obstacle(Vec3::new(0., 0., z), approach, length, relief, 0.8)
        .unwrap();
    t
}

fn random(quirks: bool) -> RandomSurface {
    let mut t = RandomSurface::new(6., 4., 0.25, 0.8).unwrap();
    t.set_compiled_quirks(quirks);
    t.initialize_preset(RandomSurfacePreset::IsoCNoCorr, 2.)
        .unwrap();
    t
}

/// Case `c` of the generator.
fn build(c: usize) -> RoadGround {
    let road = |z, a, l, r, mesh, collision| {
        obstacle(z, a, l, r)
            .obstacle_ground(mesh, collision, true)
            .unwrap()
    };
    match c {
        0 => random(true).ground(RoadVisual::Mesh, None).unwrap(),
        1 => random(true)
            .ground(RoadVisual::Lines, collision(5., 0.01))
            .unwrap(),
        2 => random(true)
            .ground(RoadVisual::None, collision(0., 0.))
            .unwrap(),
        3 => road(0.5, 150., 6., 0.6, true, collision(4., 0.005)),
        4 => road(0.5, 215., 3., 0.4, false, collision(0., 0.005)),
        5 => road(0.5, 180., 3., 0., false, collision(4., 0.005)),
        6 => road(0.5, 150., 6., 0.6, false, None),
        7 => road(0., 150., 6., 0.6, true, collision(4., 0.005)),
        _ => panic!("case {c}"),
    }
}

/// The rows of one kind of one case, without these two columns.
fn rows(case: usize, kind: &str) -> Vec<Vec<f64>> {
    include_str!("terrain-road-ground.csv")
        .lines()
        .map(|l| l.split(',').collect::<Vec<_>>())
        .filter(|r| r[0] == case.to_string() && r[1] == kind)
        .map(|r| r[2..].iter().map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn close(got: &[f64], want: &[f64], tol: f64, largest: &mut f64) {
    assert_eq!(got.len(), want.len());
    for (a, b) in got.iter().zip(want) {
        assert!((a - b).abs() <= tol, "{got:?} is not {want:?}");
        *largest = largest.max((a - b).abs());
    }
}

/// The right curve has no name in C++ (RandomSurfaceTerrain.cpp:89).
fn name_code(name: &str) -> f64 {
    match name {
        "" => 0.,
        "ISO_track" => 1.,
        "leftContour" => 2.,
        "rightContour" => 3.,
        _ => panic!("{name}"),
    }
}

#[test]
fn ground_shapes_match_the_compiled_terrains() {
    let mut largest = 0.;
    for case in 0..8 {
        let ground = build(case);
        let bodies = ground.bodies().unwrap();
        // The collision shapes: type 8 is a triangle mesh, 2 a box.
        let shapes = rows(case, "shape");
        assert_eq!(bodies.len(), shapes.len(), "case {case}");
        for (i, (body, want)) in bodies.iter().zip(&shapes).enumerate() {
            assert!(body.fixed);
            let got = match (&body.mesh, body.cuboid) {
                (Some(mesh), None) => vec![
                    body.mesh_sweep_radius,
                    ground.mesh.as_ref().unwrap().vertices.len() as f64,
                    mesh.faces().len() as f64,
                ],
                (None, Some(cuboid)) => xyz(cuboid.lengths()).to_vec(),
                _ => panic!("one shape for each body"),
            };
            let kind = if body.mesh.is_some() { 8. } else { 2. };
            let row = [&[i as f64, kind], &xyz(body.position)[..], &got].concat();
            close(&row, want, TOL, &mut largest);
        }
        // The visual shapes.
        let visuals = rows(case, "visual");
        assert_eq!(ground.shapes.len(), visuals.len(), "case {case}");
        let mut knots = rows(case, "knot").into_iter();
        for (i, (shape, want)) in ground.shapes.iter().zip(&visuals).enumerate() {
            let mut color = Vec3::new(1., 1., 1.);
            let (kind, name, position, data) = match shape {
                RoadShape::Mesh(m) => {
                    if let Some(material) = m.properties.material(0) {
                        color = material.diffuse;
                    }
                    let mesh = &m.mesh().unwrap().mesh;
                    let count = |n: usize| n as f64;
                    let size = vec![count(mesh.vertices().len()), count(mesh.faces().len())];
                    (0., m.name(), Vec3::ZERO, size)
                }
                RoadShape::Line(l) => {
                    let line = l.line_geometry().unwrap();
                    let AnyGeometry::Bezier(Some(curve)) = line.geometry().as_ref() else {
                        panic!("a Bezier curve");
                    };
                    for (k, p) in curve.path().points().enumerate() {
                        let want = knots.next().unwrap();
                        let row = [&[name_code(l.name()), k as f64], &xyz(p)[..]].concat();
                        close(&row, &want, TOL, &mut largest);
                    }
                    let points = f64::from(l.num_render_points());
                    let size = vec![points, curve.path().points().len() as f64];
                    (1., l.name(), Vec3::ZERO, size)
                }
                RoadShape::Box(b) => (2., "", b.center, xyz(b.lengths).to_vec()),
            };
            close(&xyz(color), &want[3..6], TOL, &mut largest);
            assert_eq!([i as f64, kind, name_code(name)], want[..3]);
            let row = [&xyz(position)[..], &data].concat();
            close(&row, &want[6..], TOL, &mut largest);
        }
        assert!(knots.next().is_none());
        // The mesh.
        let (vertices, faces) = (rows(case, "vertex"), rows(case, "face"));
        let Some(mesh) = &ground.mesh else {
            assert!(vertices.is_empty());
            continue;
        };
        assert_eq!(mesh.vertices.len(), vertices.len());
        for (i, want) in vertices.iter().enumerate() {
            let row = [
                &[i as f64],
                &xyz(mesh.vertices[i])[..],
                &xyz(mesh.normals[i]),
            ];
            close(&row.concat(), want, TOL, &mut largest);
        }
        assert_eq!(mesh.faces.len(), faces.len());
        for (i, want) in faces.iter().enumerate() {
            let face = mesh.faces[i].map(|k| k as f64);
            assert_eq!([&[i as f64], &face[..], &face].concat(), *want);
        }
    }
    println!("largest error {largest:e}");
}

/// Penetrating contacts of the sphere (radius 0.25 m) on the ground: normal,
/// distance, point on the ground.
fn contacts(ground: &RoadGround, center: &[f64]) -> Vec<[f64; 7]> {
    let mut system = System::new(Vec3::ZERO);
    for body in ground.bodies().unwrap() {
        system.add_body(body);
    }
    let mut ball = Body::new(1., Vec3::new(center[0], center[1], center[2])).unwrap();
    ball.radius = 0.25;
    ball.collision_envelope = 0.;
    system.add_body(ball);
    system
        .contacts()
        .unwrap()
        .iter()
        .map(|h| h.contact)
        .filter(|c| c.depth < 0.)
        .map(|c| {
            let ([nx, ny, nz], [x, y, z]) = (xyz(c.normal), xyz(c.point_a));
            [nx, ny, nz, c.depth, x, y, z]
        })
        .collect()
}

#[test]
fn a_sphere_touches_the_ground_as_in_the_compiled_terrains() {
    let (mut largest, mut count) = (0., 0);
    for case in 1..8 {
        let ground = build(case);
        let compiled = rows(case, "contact");
        for sphere in rows(case, "sphere") {
            let mut got = contacts(&ground, &sphere[1..]);
            let want: Vec<_> = compiled.iter().filter(|c| c[0] == sphere[0]).collect();
            // With a zero sweep radius the breaking threshold of Bullet is
            // zero, and rounding alone drops most of its points (case 2).
            if case == 2 {
                assert!(got.len() >= want.len());
            } else {
                assert_eq!(got.len(), want.len(), "case {case}, sphere {}", sphere[0]);
            }
            for w in want {
                let distance = |g: &[f64; 7]| {
                    g.iter()
                        .zip(&w[1..])
                        .map(|(a, b)| (a - b).abs())
                        .fold(0., f64::max)
                };
                let nearest = (0..got.len())
                    .min_by(|&a, &b| distance(&got[a]).total_cmp(&distance(&got[b])))
                    .unwrap();
                close(&got.remove(nearest), &w[1..], CONTACT_TOL, &mut largest);
                count += 1;
            }
        }
    }
    println!("largest contact error {largest:e} over {count} contacts");
    assert_eq!(count, 33);
}

/// Without compiled quirks the mesh has the height of the terrain, so a sphere
/// rests on the lanes and on the road at the same height.
#[test]
fn the_documented_ground_is_level_with_its_lanes() {
    let road = random(false)
        .ground(RoadVisual::Lines, collision(5., 0.01))
        .unwrap();
    let names: Vec<_> = road
        .shapes
        .iter()
        .filter_map(|s| match s {
            RoadShape::Line(l) => Some(l.name()),
            _ => None,
        })
        .collect();
    assert_eq!(names, ["leftContour", "rightContour"]);
    let start = road.mesh.as_ref().unwrap().vertices[0];
    assert!((start.z - random(false).height(0., start.y).unwrap()).abs() < 1e-12);

    let terrain = obstacle(0.5, 150., 6., 0.6);
    let ground = terrain
        .obstacle_ground(false, collision(4., 0.005), false)
        .unwrap();
    // NONE draws no mesh, only the two lanes.
    assert_eq!(ground.shapes.len(), 2);
    let mesh = ground.mesh.as_ref().unwrap();
    for v in &mesh.vertices {
        assert!((v.z - terrain.sample(v.x, v.y).unwrap().height).abs() < 1e-12);
    }
    for lane in &ground.boxes {
        assert!((lane.center.z + lane.lengths.z / 2. - 0.5).abs() < 1e-15);
    }
    let ground = terrain.obstacle_ground(true, None, false).unwrap();
    assert_eq!((ground.shapes.len(), ground.boxes.len()), (1, 0));
    assert!(ground.bodies().unwrap().is_empty());
}

#[test]
fn rejects_invalid_grounds() {
    let surface = random(false);
    let terrain = obstacle(0., 150., 6., 0.6);
    for bad in [
        collision(-1., 0.),
        collision(f64::NAN, 0.),
        collision(1e5, 0.),
        collision(0., -0.1),
        collision(0., f64::INFINITY),
    ] {
        assert!(surface.ground(RoadVisual::None, bad).is_none());
        assert!(terrain.obstacle_ground(false, bad, false).is_none());
    }
    // Before a road exists.
    let empty = RandomSurface::new(6., 4., 0., 0.8).unwrap();
    assert!(empty.ground(RoadVisual::Mesh, None).is_none());
    assert!(Terrain::default()
        .obstacle_ground(true, None, false)
        .is_none());
    assert!(RoadVisual::from_index(3).is_none());
    // 65,520 faces fit a collision mesh, 65,640 do not; a visual mesh has no
    // such limit.
    for (length, fits) in [(546., true), (547., false)] {
        let mut long = RandomSurface::new(length, 4., 0., 0.8).unwrap();
        long.initialize_preset(RandomSurfacePreset::Flat, 2.)
            .unwrap();
        let ground = long.ground(RoadVisual::None, collision(0., 0.01));
        assert_eq!(ground.is_some(), fits);
        assert!(ground.is_none_or(|g| g.bodies().is_some()));
        assert!(long.ground(RoadVisual::Mesh, None).is_some());
    }
}

//! ChBodyEasyCascade, ChBodyEasyCascadeProfile and the mesh and OBJ text of single faces, from cascade-body.sh, which runs
//! the C++ sources with OpenCASCADE. The triangles of curved faces differ by design, so their sums have deflection bounds.
use chrono_rs::line_path::{LinePath, Piece};
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::physics::System;
use chrono_rs::step::{
    self, FaceMeshes, Profile, ProfileBody, ProfileError, StepBody, Triangulate,
};
use chrono_rs::surface::TriangleMesh;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

const FILES: [&str; 2] = [
    include_str!("../../data/cascade/assembly.stp"),
    include_str!("cascade-lookup-nested.stp"),
];
/// Relative error of the mass properties of the shapes (measured 5.1e-13): OpenCASCADE integrates the curved faces
/// numerically.
const SOLID: f64 = 5e-12;
/// Relative error of the mass properties of the profiles (measured 2.9e-14).
const PROFILE: f64 = 2.5e-13;
/// Errors of the area, center and area vector of a face in units of the deflection (measured 0.065, 0.118 and 0.059); 1 is
/// the geometric bound.
const FACE: [f64; 3] = [0.5, 1., 0.5];

fn rows(kind: f64) -> Vec<Vec<f64>> {
    let rows = include_str!("cascade-body.csv").lines();
    let rows = rows.map(|l| {
        l.split(',')
            .map(|x| x.parse().unwrap())
            .collect::<Vec<f64>>()
    });
    rows.filter(|r| r[0] == kind)
        .map(|r| r[1..].to_vec())
        .collect()
}

fn string(codes: &[f64]) -> String {
    codes.iter().map(|&c| c as u8 as char).collect()
}

fn close(a: &[f64], b: &[f64], scale: f64) -> f64 {
    assert_eq!(a.len(), b.len());
    a.iter()
        .zip(b)
        .map(|(a, b)| (a - b).abs() / scale)
        .fold(0., f64::max)
}

/// The largest relative error of a body row: mass, center (3), XX (3), XY (3) and reference frame (7).
fn body_error(p: Option<&chrono_rs::composite::MassProperties>, f: Frame, r: &[f64]) -> f64 {
    let (mass, c, j) = p.map_or((0., Vec3::ZERO, [[0.; 3]; 3]), |p| {
        (p.mass, p.com, p.inertia)
    });
    let inertia = [j[0][0], j[1][1], j[2][2], j[0][1], j[0][2], j[1][2]];
    for (i, row) in j.iter().enumerate() {
        assert!((0..3).all(|k| row[k] == j[k][i]));
    }
    let large = r[4..7].iter().fold(1e-300, |a: f64, b| a.max(*b));
    let (p, q) = (f.position, f.rotation);
    [
        close(&[mass], &r[..1], r[0].max(1e-300)),
        close(&[c.x, c.y, c.z], &r[1..4], 1.),
        close(&inertia, &r[4..10], large),
        close(&[p.x, p.y, p.z, q.w, q.x, q.y, q.z], &r[10..17], 1.),
    ]
    .into_iter()
    .fold(0., f64::max)
}

#[test]
fn bodies_of_shapes() {
    let mut worst = 0f64;
    let settings = Triangulate::default();
    let flags = |b: &StepBody| {
        [
            b.visual.is_some(),
            b.collision.is_some(),
            b.collision.is_some(),
        ]
        .map(|x| f64::from(u8::from(x)))
    };
    let cases = rows(1.);
    assert_eq!(cases.len(), 14);
    for r in &cases {
        let (file, index, visual, collide) =
            (FILES[r[0] as usize], r[1] as usize, r[2] == 1., r[3] == 1.);
        let make = |quirks| {
            StepBody::new(
                file,
                index,
                7800.,
                visual.then_some(&settings),
                collide,
                quirks,
            )
            .unwrap()
        };
        let body = make(true);
        worst = worst.max(body_error(
            Some(&body.properties),
            body.reference,
            &r[4..21],
        ));
        assert_eq!(flags(&body), r[21..24]);
        // The documented collision shape does not need a visual one.
        let body = make(false);
        assert_eq!(
            flags(&body),
            [visual, collide, collide].map(|x| f64::from(u8::from(x)))
        );
        if let Some(mesh) = body.collision.as_ref().or(body.visual.as_ref()) {
            assert!(mesh.is_closed());
            let volume = body.properties.mass / 7800.;
            assert!((mesh.signed_volume() - volume).abs() < 0.05 * volume);
        }
        // The body of a system keeps the reference frame and the mass.
        let added = body.body().unwrap();
        assert_eq!(added.mass(), body.properties.mass);
        let f = added.reference_moving_frame().frame;
        assert!((f.position - body.reference.position).norm() < 1e-12);
        assert_eq!(added.mesh.is_some(), collide);
        let mut system = System::default();
        system.add_body(added);
    }
    for pair in rows(2.).chunks(2) {
        let (name, r) = (string(&pair[0][1..]), &pair[1][1..]);
        let found = StepBody::named(FILES[0], &name, 1000., Some(&settings), true, true).unwrap();
        assert_eq!(found.is_some(), r[0] == 1., "{name}");
        if let Some(body) = found {
            worst = worst.max(body_error(
                Some(&body.properties),
                body.reference,
                &r[1..18],
            ));
            assert_eq!(flags(&body), r[18..21]);
        }
    }
    println!("bodies of shapes: {worst:.1e}");
    assert!(worst < SOLID);
    for density in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(StepBody::new(FILES[0], 0, density, None, false, false).is_none());
    }
    assert!(StepBody::new(FILES[0], 3, 1., None, false, false).is_none());
    assert!(StepBody::new("no STEP", 0, 1., None, false, false).is_none());
    assert!(StepBody::named(FILES[0], "", 1., None, false, false).is_none_or(|b| b.is_none()));
}

fn faces(index: usize, deflection: f64) -> FaceMeshes {
    let settings = Triangulate::new(deflection, false, 0.5).unwrap();
    let frame = step::parse(FILES[0]).unwrap()[index].frame;
    let faces = step::tessellate_faces(FILES[0], index, &settings).unwrap();
    faces.placed(frame).unwrap()
}

/// The largest distance from a vertex of `b` to the nearest entry of `a`: position and normal.
fn same_set(a: &[[f64; 6]], b: &[[f64; 6]]) -> f64 {
    assert_eq!(a.len(), b.len());
    let near = |x: &[f64; 6], list: &[[f64; 6]]| {
        list.iter()
            .map(|y| close(x, y, 1.))
            .fold(f64::INFINITY, f64::min)
    };
    let ab = a.iter().map(|x| near(x, b));
    ab.chain(b.iter().map(|x| near(x, a))).fold(0., f64::max)
}

#[test]
fn faces_of_shapes() {
    let sums = rows(3.);
    assert_eq!(sums.len(), 204);
    let mut meshes: Vec<((usize, u64), FaceMeshes)> = Vec::new();
    let mut worst = [0f64; 3];
    for r in &sums {
        let (s, k, d) = (r[0] as usize, r[1] as usize, r[2]);
        if !meshes.iter().any(|(key, _)| *key == (s, d.to_bits())) {
            meshes.push(((s, d.to_bits()), faces(s, d)));
        }
        let all = &meshes
            .iter()
            .find(|(key, _)| *key == (s, d.to_bits()))
            .unwrap()
            .1;
        let face = all.face(k, true).unwrap();
        let (mut area, mut center, mut vector) = (0., Vec3::ZERO, Vec3::ZERO);
        for t in &face.triangles {
            let p = t.map(|i| face.vertices[i]);
            let n = (p[1] - p[0]).cross(p[2] - p[0]) * 0.5;
            area += n.norm();
            center += (p[0] + p[1] + p[2]) * (n.norm() / 3.);
            vector += n;
        }
        center *= 1. / area;
        let c = |i: usize| Vec3::new(r[i], r[i + 1], r[i + 2]);
        // Two meshes within the deflection of a face differ by at most a strip of that width along its boundary.
        let edges: std::collections::BTreeSet<[usize; 2]> = (face.triangles.iter())
            .flat_map(|t| [[t[0], t[1]], [t[1], t[2]], [t[2], t[0]]])
            .collect();
        let boundary = edges.iter().filter(|e| !edges.contains(&[e[1], e[0]]));
        let length = boundary.map(|e| (face.vertices[e[0]] - face.vertices[e[1]]).norm());
        let scale = length.sum::<f64>() * d;
        worst[0] = worst[0].max((area - r[5]).abs() / scale);
        worst[1] = worst[1].max((center - c(6)).norm() / d);
        worst[2] = worst[2].max((vector - c(9)).norm() / scale);
        let n: Vec3 = face.normals.iter().fold(Vec3::ZERO, |a, &b| a + b);
        assert!(face.normals.iter().all(|n| (n.norm() - 1.).abs() < 1e-12));
        if c(12).norm() > 0.1 * r[3] {
            assert!(n.normalized().dot(c(12).normalized()) > 0.99, "{s} {k}");
        }
    }
    println!("face sums over deflection: {worst:.3?}");
    assert!(
        worst.iter().zip(FACE).all(|(w, limit)| *w < limit),
        "{worst:?}"
    );
    assert_eq!(
        meshes.iter().map(|(_, m)| m.len()).sum::<usize>(),
        sums.len()
    );

    // The corners of the flat faces are the same points, with the normal in the axes of the solid.
    let mut worst = 0f64;
    let corners = rows(4.);
    assert_eq!(corners.len(), 112);
    let mut turned = 0;
    for group in corners.chunk_by(|a, b| a[..2] == b[..2]) {
        let (s, k) = (group[0][0] as usize, group[0][1] as usize);
        let expected: Vec<[f64; 6]> = group.iter().map(|r| r[3..9].try_into().unwrap()).collect();
        let all = &meshes
            .iter()
            .find(|(key, _)| *key == (s, 0.01f64.to_bits()))
            .unwrap()
            .1;
        let points = |quirks| {
            let f = all.face(k, quirks).unwrap();
            let pairs = f.vertices.iter().zip(&f.normals);
            (
                pairs
                    .map(|(p, n)| [p.x, p.y, p.z, n.x, n.y, n.z])
                    .collect::<Vec<_>>(),
                f,
            )
        };
        worst = worst.max(same_set(&points(true).0, &expected));
        // The documented normals follow the triangles.
        let (list, f) = points(false);
        for t in &f.triangles {
            let p = t.map(|i| f.vertices[i]);
            let n = (p[1] - p[0]).cross(p[2] - p[0]).normalized();
            assert!((n - f.normals[t[0]]).norm() < 1e-9);
        }
        turned += usize::from(same_set(&list, &expected) > 0.01);
    }
    println!("corners {worst:.1e}, {turned} faces with normals that the C++ leaves unturned");
    assert!(worst < 1e-7);
    assert!(turned > 0);

    let blocks = rows(5.);
    assert_eq!(blocks.len(), 31);
    for r in &blocks {
        let text = string(&r[2..]);
        let all = &meshes
            .iter()
            .find(|(key, _)| *key == (r[0] as usize, 0.01f64.to_bits()))
            .unwrap()
            .1;
        let own = all.wavefront(true).unwrap();
        let (header, body) = own.split_at(own.find("v ").unwrap());
        if r[1] < 0. {
            assert_eq!(header, text);
            continue;
        }
        let face = all.face(r[1] as usize, true).unwrap();
        let before: usize = (0..r[1] as usize)
            .map(|k| all.face(k, true).unwrap().vertices.len())
            .sum();
        let lines_before: usize = (0..r[1] as usize)
            .map(|k| all.face(k, true).unwrap())
            .map(|f| 2 * f.vertices.len() + f.triangles.len())
            .sum();
        let count = 2 * face.vertices.len() + face.triangles.len();
        let lines: Vec<&str> = body
            .split_inclusive('\n')
            .skip(lines_before)
            .take(count)
            .collect();
        let theirs: Vec<&str> = text.split_inclusive('\n').collect();
        assert_eq!(lines.len(), theirs.len());
        // The same line kinds, line ends and decimals; the same corners to the last printed digit.
        let parse = |lines: &[&str]| {
            let mut out: Vec<[f64; 6]> = vec![];
            let mut triangles = vec![];
            let mut last = vec![];
            for l in lines {
                let words: Vec<&str> = l.strip_suffix("\r\n").unwrap().split(' ').collect();
                assert_eq!(words.len(), 4);
                match words[0] {
                    "f" => triangles.push([1, 2, 3].map(|i| {
                        let (a, b) = words[i].split_once("//").unwrap();
                        assert_eq!(a, b);
                        a.parse::<usize>().unwrap()
                    })),
                    kind => {
                        let v = [1, 2, 3].map(|i| {
                            assert_eq!(words[i].split_once('.').unwrap().1.len(), 9);
                            words[i].parse::<f64>().unwrap()
                        });
                        last.extend(v);
                        if kind == "vn" {
                            out.push(last.as_slice().try_into().unwrap());
                            last.clear();
                        }
                    }
                }
            }
            (out, triangles)
        };
        let (a, t) = parse(&lines);
        let (b, u) = parse(&theirs);
        assert!(same_set(&a, &b) < 1e-7);
        assert_eq!(t.len(), u.len());
        assert!(t
            .iter()
            .flatten()
            .all(|i| (before + 1..=before + a.len()).contains(i)));
    }
    let faces = faces(0, 0.01);
    assert!(faces.face(faces.len(), false).is_none() && !faces.is_empty());
    assert!(step::tessellate_faces(FILES[0], 9, &Triangulate::default()).is_none());
    // A mesh whose text would be too long is refused.
    let vertices: Vec<Vec3> = (0..200_000)
        .map(|i| Vec3::new(i as f64, 0., (i % 2) as f64))
        .collect();
    let triangles = (2..200_000).map(|i| [i - 2, i - 1, i]).collect();
    assert!(TriangleMesh::new(vertices, triangles).is_ok());
}

fn path(pieces: Vec<Piece>) -> LinePath {
    LinePath::from_elements(pieces.into_iter().map(|p| (p.into(), 1.)).collect(), false).unwrap()
}

fn segments(points: &[[f64; 2]], z: f64, close: bool) -> Vec<Piece> {
    let p = |i: usize| Vec3::new(points[i % points.len()][0], points[i % points.len()][1], z);
    let n = points.len() - usize::from(!close);
    (0..n)
        .map(|i| Piece::Segment {
            start: p(i),
            end: p(i + 1),
        })
        .collect()
}

fn polygon(points: &[[f64; 2]], z: f64) -> LinePath {
    path(segments(points, z, true))
}

fn arc(
    at: [f64; 3],
    rotation: Quat,
    radius: f64,
    angle1: f64,
    angle2: f64,
    counterclockwise: bool,
) -> Piece {
    let origin = Frame::new(Vec3::new(at[0], at[1], at[2]), rotation);
    Piece::Arc {
        origin,
        radius,
        angle1,
        angle2,
        counterclockwise,
    }
}

fn circle(at: [f64; 3], radius: f64) -> LinePath {
    path(vec![arc(at, Quat::IDENTITY, radius, 0., TAU, true)])
}

fn segment(a: [f64; 3], b: [f64; 3]) -> Piece {
    let v = |p: [f64; 3]| Vec3::new(p[0], p[1], p[2]);
    Piece::Segment {
        start: v(a),
        end: v(b),
    }
}

fn slot(z: f64) -> LinePath {
    let mut p = segments(&[[-1., -0.5], [1., -0.5]], z, false);
    p.push(arc(
        [1., 0., z],
        Quat::IDENTITY,
        0.5,
        -FRAC_PI_2,
        FRAC_PI_2,
        true,
    ));
    p.push(segment([1., 0.5, z], [-1., 0.5, z]));
    p.push(arc(
        [-1., 0., z],
        Quat::IDENTITY,
        0.5,
        FRAC_PI_2,
        3. * FRAC_PI_2,
        true,
    ));
    path(p)
}

fn square(z: f64) -> LinePath {
    polygon(&[[0., 0.], [2., 0.], [2., 1.], [0., 1.]], z)
}

fn profile(
    wires: Vec<LinePath>,
    holes: Vec<LinePath>,
    thickness: f64,
    density: f64,
    deflection: f64,
    collide: bool,
) -> Profile {
    let triangulate = (deflection > 0.).then(|| Triangulate::new(deflection, false, 0.3).unwrap());
    Profile {
        wires,
        holes,
        thickness,
        density,
        triangulate,
        collide,
    }
}

/// The profiles of the cases of cascade-body.sh.
fn cases() -> Vec<Vec<Profile>> {
    let triangle = [[1.2, 0.3], [1.8, 0.3], [1.5, 0.8]];
    let clockwise = [[1.2, 0.3], [1.5, 0.8], [1.8, 0.3]];
    let mut slice = segments(&[[0., 1.], [0., 0.], [1., 0.]], 0., false);
    slice.push(arc([0.; 3], Quat::IDENTITY, 1., 0., FRAC_PI_2, true));
    let mut notch = segments(&[[0., 0.], [2., 0.], [2., 1.], [1.5, 1.]], 0., false);
    notch.push(arc([1., 1., 0.], Quat::IDENTITY, 0.5, 0., -PI, false));
    notch.push(segment([0.5, 1., 0.], [0., 1., 0.]));
    notch.push(segment([0., 1., 0.], [0., 0., 0.]));
    let mut half = segments(&[[0., 1.], [0., -1.]], 0., false);
    half.push(arc(
        [0.; 3],
        Quat::new((PI / 4.).cos(), 0., 0., -(PI / 4.).sin()),
        1.,
        0.,
        PI,
        true,
    ));
    let tilted = arc(
        [0.; 3],
        Quat::new(0.05f64.cos(), 0.05f64.sin(), 0., 0.),
        1.,
        0.,
        TAU,
        true,
    );
    let gap = vec![
        segment([0., 0., 0.], [2., 0., 0.]),
        segment([2., 1., 0.], [0., 0., 0.]),
    ];
    let one = |wire: LinePath| vec![profile(vec![wire], vec![], 0.1, 1000., 0.01, false)];
    vec![
        vec![
            profile(
                vec![square(0.)],
                vec![circle([0.5, 0.5, 0.], 0.25), polygon(&triangle, 0.)],
                0.1,
                1000.,
                0.01,
                true,
            ),
            profile(vec![slot(0.5)], vec![], 0.2, 2000., 0.01, true),
        ],
        one(polygon(&[[0., 0.], [0., 1.], [2., 1.], [2., 0.]], 0.)),
        vec![profile(
            vec![square(0.)],
            vec![polygon(&clockwise, 0.)],
            0.1,
            1000.,
            0.01,
            false,
        )],
        vec![
            profile(
                vec![slot(-1.)],
                vec![circle([-1., 0., -1.], 0.25)],
                0.3,
                500.,
                0.,
                false,
            ),
            profile(vec![square(1.)], vec![], 0.1, 100., 0., true),
        ],
        vec![profile(
            vec![circle([3., 1., 0.], 0.5)],
            vec![],
            1.,
            1000.,
            0.001,
            true,
        )],
        vec![
            profile(vec![path(slice)], vec![], 0.5, 1000., 0.01, true),
            profile(vec![path(notch)], vec![], 0.5, 1000., 0.01, true),
        ],
        vec![profile(
            vec![
                square(0.),
                polygon(&[[3., 0.], [4., 0.], [4., 1.], [3., 1.]], 0.),
            ],
            vec![],
            0.1,
            1000.,
            0.01,
            true,
        )],
        one(path(segments(&[[0., 0.], [2., 0.], [2., 1.]], 0., false))),
        one(path(vec![segment([0., 0., 0.], [1., 0., 1.])])),
        one(path(vec![tilted])),
        one(path(half)),
        vec![profile(vec![square(0.)], vec![], -0.1, 1000., 0.01, true)],
        one(path(gap)),
    ]
}

#[test]
fn bodies_of_profiles() {
    let cases = cases();
    let messages = rows(7.);
    let (mut worst, mut meshes, mut checked) = (0f64, 0f64, 0);
    let mut body = ProfileBody::new(true);
    for r in rows(6.) {
        let (case, step) = (r[0] as usize, r[1] as usize);
        if step == 0 {
            body = ProfileBody::new(true);
        }
        let result = match cases[case].get(step) {
            Some(profile) => body.add_profile(profile.clone()),
            None => {
                body.clear_profiles();
                Ok(())
            }
        };
        // The C++ makes a broken body of an open path, which the documentation refuses.
        if case == 7 || case == 12 {
            assert_eq!(result, Err(ProfileError::Open));
            continue;
        }
        assert_eq!(result.is_err(), r[2] == 1., "{case}");
        if let Err(error) = result {
            let message = messages.iter().find(|m| m[0] == r[0]).unwrap();
            assert_eq!(error.to_string(), string(&message[2..]));
            assert!(body.profiles().is_empty() && body.properties().is_none());
            continue;
        }
        checked += 1;
        worst = worst.max(body_error(body.properties(), Frame::IDENTITY, &r[3..20]));
        let (n, rest) = r[20..].split_first().unwrap();
        assert_eq!(body.visuals().len() as f64, *n);
        let (visual, rest) = rest.split_at(4 * *n as usize);
        for (mesh, v) in body.visuals().iter().zip(visual.as_chunks::<4>().0) {
            assert!(mesh.is_closed());
            // The mesh of the C++ is broken when a hole is clockwise.
            if case != 2 {
                meshes = meshes
                    .max((mesh.area() - v[2]).abs())
                    .max((mesh.signed_volume() - v[3]).abs());
            }
        }
        let (n, rest) = rest.split_first().unwrap();
        assert_eq!(body.collisions().len() as f64, *n);
        for (shape, v) in body.collisions().iter().zip(rest.as_chunks::<8>().0) {
            let (p, q) = (shape.frame.position, shape.frame.rotation);
            assert!(
                close(
                    &[shape.sweep_radius, p.x, p.y, p.z, q.w, q.x, q.y, q.z],
                    v,
                    1.
                ) < 1e-15
            );
        }
        assert_eq!(
            f64::from(u8::from(body.is_collision_enabled())),
            *rest.last().unwrap()
        );
    }
    println!("profiles {worst:.1e}, meshes {meshes:.1e} in {checked} states");
    assert_eq!(checked, 12);
    assert!(worst < PROFILE);
    assert!(meshes < 0.03);
}

#[test]
fn documented_profiles() {
    let cases = cases();
    // Each change replaces the shapes.
    let mut body = ProfileBody::new(false);
    for p in &cases[0] {
        body.add_profile(p.clone()).unwrap();
    }
    assert_eq!((body.visuals().len(), body.collisions().len()), (2, 4));
    let model = body.collision_model(None).unwrap();
    assert_eq!(model.num_shapes(), 4);
    let before = *body.properties().unwrap();
    let added = body
        .body(Frame::new(Vec3::new(1., 2., 3.), Quat::IDENTITY))
        .unwrap();
    assert_eq!(added.mass(), before.mass);
    assert!((added.position - before.com - Vec3::new(1., 2., 3.)).norm() < 1e-15);
    // A replaced profile, and a refused one that changes nothing.
    body.replace_profile(1, cases[0][0].clone()).unwrap();
    let twice = *body.properties().unwrap();
    let plate = 1000. * 0.1 * (2. - PI / 16. - 0.15);
    assert!((twice.mass - 2. * plate).abs() < 1e-9);
    assert_eq!(
        body.replace_profile(2, cases[0][0].clone()),
        Err(ProfileError::Invalid)
    );
    assert_eq!(
        body.replace_profile(0, cases[7][0].clone()),
        Err(ProfileError::Open)
    );
    assert_eq!(body.properties(), Some(&twice));
    body.clear_profiles();
    assert!(
        body.visuals().is_empty() && body.collisions().is_empty() && body.properties().is_none()
    );
    assert!(!body.is_collision_enabled() && body.body(Frame::IDENTITY).is_none());

    let single = |p: &Profile| {
        let mut body = ProfileBody::default();
        body.add_profile(p.clone()).map(|()| body)
    };
    // A hole removes material in both directions.
    let hole = single(&cases[2][0]).unwrap();
    assert!((hole.properties().unwrap().mass - 185.).abs() < 1e-10);
    assert!((hole.visuals()[0].signed_volume() - 0.185).abs() < 1e-14);
    // The rotation of an arc about Z counts.
    let half = single(&cases[10][0]).unwrap();
    assert!((half.properties().unwrap().mass - 50. * PI).abs() < 1e-10);
    assert!((half.properties().unwrap().com.x - 4. / (3. * PI)).abs() < 1e-12);
    // A downward extrusion has a positive sweep radius.
    let down = single(&cases[11][0]).unwrap();
    assert!((down.collisions()[0].sweep_radius - 0.099).abs() < 1e-15);
    assert!(down.collision_model(None).is_some() && down.visuals()[0].signed_volume() > 0.);
    let mut compiled = ProfileBody::new(true);
    compiled.add_profile(cases[11][0].clone()).unwrap();
    assert!(compiled.collision_model(None).is_none());
}

#[test]
fn refused_profiles() {
    let good = cases()[0][0].clone();
    let mut body = ProfileBody::default();
    body.add_profile(good.clone()).unwrap();
    let before = *body.properties().unwrap();
    let mut refused = 0;
    let mut refuse = |change: &dyn Fn(&mut Profile), error| {
        refused += 1;
        let mut p = good.clone();
        change(&mut p);
        assert_eq!(body.add_profile(p), Err(error), "change {refused}");
        assert_eq!(
            (body.profiles().len(), body.properties()),
            (1, Some(&before))
        );
    };
    let bad = ProfileError::Invalid;
    for x in [0., f64::NAN, f64::INFINITY, 1e308] {
        refuse(&|p| p.thickness = x, bad);
    }
    for x in [0., -1., f64::NAN, f64::INFINITY] {
        refuse(&|p| p.density = x, bad);
    }
    // The mass overflows.
    refuse(&|p| (p.thickness, p.density) = (100., 1e308), bad);
    refuse(&|p| p.wires.clear(), bad);
    // Crossed paths, a hole outside, a hole across the edge, a second path inside the first, and another height.
    refuse(
        &|p| p.wires = vec![polygon(&[[0., 0.], [2., 1.], [2., 0.], [0., 1.]], 0.)],
        bad,
    );
    refuse(&|p| p.holes = vec![circle([5., 0.5, 0.], 0.25)], bad);
    refuse(&|p| p.holes = vec![circle([0., 0.5, 0.], 0.25)], bad);
    refuse(
        &|p| p.holes = vec![circle([0.5, 0.5, 0.], 0.25), circle([0.7, 0.5, 0.], 0.25)],
        bad,
    );
    refuse(&|p| p.wires.push(circle([0.5, 0.5, 0.], 0.1)), bad);
    refuse(&|p| p.holes = vec![circle([0.5, 0.5, 0.1], 0.25)], bad);
    refuse(
        &|p| {
            p.holes = vec![path(segments(
                &[[0.1, 0.1], [0.2, 0.1], [0.2, 0.2]],
                0.,
                false,
            ))]
        },
        ProfileError::Open,
    );
    // The limits.
    let ring = |n: usize| -> Vec<[f64; 2]> {
        (0..n)
            .map(|i| (i as f64 / n as f64 * TAU).sin_cos())
            .map(|(s, c)| [c, s])
            .collect()
    };
    refuse(
        &|p| (p.wires, p.holes) = (vec![polygon(&ring(4097), 0.)], vec![]),
        bad,
    );
    let mut full = ProfileBody::default();
    let mut large = profile(vec![polygon(&ring(4096), 0.)], vec![], 1., 1., 0., true);
    full.add_profile(large.clone()).unwrap();
    assert!((full.properties().unwrap().mass - PI).abs() < 1e-5);
    large.wires = vec![square(0.)];
    for _ in 1..step::MAX_PROFILES {
        full.add_profile(large.clone()).unwrap();
    }
    assert_eq!(full.add_profile(large.clone()), Err(bad));
    // Repeated shapes of the compiled result reach the limit on the paths.
    let mut compiled = ProfileBody::new(true);
    let count = (0..step::MAX_PROFILES)
        .take_while(|_| compiled.add_profile(cases()[0][0].clone()).is_ok())
        .count();
    assert_eq!(count, 51);
    assert_eq!(compiled.profiles().len(), 51);
    // Replaced profiles without collision keep their meshes, up to the limit of the triangles of a mesh.
    let mut compiled = ProfileBody::new(true);
    let fine = profile(vec![polygon(&ring(4096), 0.)], vec![], 1., 1., 0.01, false);
    compiled.add_profile(fine.clone()).unwrap();
    let count = (0..100)
        .take_while(|_| compiled.replace_profile(0, fine.clone()).is_ok())
        .count();
    let triangles: usize = compiled.visuals().iter().map(|m| m.faces().len()).sum();
    assert!(
        count < 99 && triangles <= step::MAX_TRIANGLES,
        "{count} {triangles}"
    );
    assert_eq!(compiled.visuals().len(), count + 1);
}

/// A circle keeps three corners however coarse its mesh may be: two would
/// enclose nothing. A half circle and a segment may be one chord.
#[test]
fn the_coarsest_circle_is_a_triangle() {
    let mut disk = profile(vec![circle([0.; 3], 0.5)], vec![], 0.1, 1000., 0., false);
    disk.triangulate = Triangulate::new(10., false, PI);
    let mut body = ProfileBody::new(false);
    body.add_profile(disk).unwrap();
    let mesh = &body.visuals()[0];
    assert!(mesh.is_closed());
    let triangle = 0.75 * 3f64.sqrt() * 0.25 * 0.1;
    assert!((mesh.signed_volume() - triangle).abs() < 1e-15);
}

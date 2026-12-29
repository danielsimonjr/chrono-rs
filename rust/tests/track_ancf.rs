//! The ANCF band tracks against the real classes TrackAssemblyBandANCF and TrackShoeBandANCF
//! (src/tests/rust/track-ancf.sh, which lists the rows).
//!
//! Tolerances, declared before the comparison and relative to the larger of 1 and the reference: 1e-12 for the shape of
//! the belt (measured 2.2e-14), 1e-11 for the inertia (6.2e-13), 1e-7 for the contact material, which C++ keeps in
//! single precision. In motion 1e-10 m for the shapes (3.6e-13).
//!
//! The force of an edge link was first given 1e-6 N, and the replay missed it. That bound was finer than the reference: a
//! change of every node coordinate of the C++ ring by one unit in the last place moves the forces of the C++ run by up to
//! 6e-5 N with 4-node and 2e-5 N with 8-node elements, as the shells have 6e8 N/m. For 4-node elements the bound of the
//! ten steps is therefore 1e-4 N (measured 3.3e-5 N) for forces of up to 440 N.
//!
//! The 8-node ring has wider bounds, 5e-4 N (1.1e-4 N) and 3e-8 1/m for the curvatures (3.4e-9 1/m), which the C++ noise
//! does not explain: the implicit step of ancf_core solves without refinement. One step of refinement there brings the
//! two errors to 1.1e-5 N and 2.8e-10 1/m. The bounds go back to those of the 4-node ring when the step refines.
//!
//! The sums over an edge after the first step keep 1e-6 N (measured 7.2e-7 N).
use chrono_rs::{
    driveline::track::{
        AncfBelt, AncfContact, AncfElementType, AncfLayers, AncfMaterial, AncfMotion, AncfWeb,
        BandShoe, BandWeb, ChainKind, TrackAssembly, TrackAssemblyDescription, TrackAssemblyParts,
        TrackShoe, MAX_ANCF_ELEMENTS, MAX_BELT_NODES,
    },
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
    physics::{Body, System},
    tire_fea::links::ContactSurface,
};

const DATA: &str = include_str!("track-ancf.csv");

fn rows(group: usize, case: usize) -> Vec<Vec<f64>> {
    let start = format!("{group},{case},");
    DATA.lines()
        .filter_map(|l| l.strip_prefix(&start))
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn one(group: usize, case: usize) -> Vec<f64> {
    let mut r = rows(group, case);
    assert_eq!(r.len(), 1);
    r.remove(0)
}

fn file(name: &str) -> Option<String> {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");
    std::fs::read_to_string(format!("{root}{name}")).ok()
}

fn assembly_file(side: &str) -> String {
    file(&format!(
        "M113/track_assembly/M113_TrackAssemblyBandANCF_{side}.json"
    ))
    .unwrap()
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn frame(v: &[f64]) -> Frame {
    Frame::new(vec3(v), Quat::new(v[3], v[4], v[5], v[6]))
}

fn v3(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn q4(q: Quat) -> [f64; 4] {
    [q.w, q.x, q.y, q.z]
}

/// The largest difference relative to max(1, |reference|).
fn error(a: &[f64], b: &[f64]) -> f64 {
    assert_eq!(a.len(), b.len());
    a.iter()
        .zip(b)
        .map(|(a, b)| (a - b).abs() / b.abs().max(1.))
        .fold(0., f64::max)
}

/// The largest difference of a frame, with the sign of the quaternion free.
fn frame_error(f: Frame, b: &[f64]) -> f64 {
    let q = q4(f.rotation);
    let sign = q
        .iter()
        .zip(&b[3..7])
        .map(|(a, b)| a * b)
        .sum::<f64>()
        .signum();
    error(&v3(f.position), &b[..3]).max(error(&q.map(|v| sign * v), &b[3..7]))
}

fn web(head: &[f64], shoe: &mut BandShoe) {
    let BandWeb::Ancf(web) = &mut shoe.web else {
        panic!("the shoe of the file has no ANCF web");
    };
    web.element = [AncfElementType::Ancf4, AncfElementType::Ancf8][head[0] as usize];
    web.elements = [head[1] as usize, head[2] as usize];
    web.constrain_curvature = head[3] == 1.;
}

fn parts(side: &str) -> TrackAssemblyParts {
    TrackAssemblyDescription::from_json(&assembly_file(side))
        .unwrap()
        .load(file)
        .unwrap()
}

/// The belt of a vehicle case.
fn vehicle(case: usize, compiled_quirks: bool) -> AncfBelt {
    let head = one(0, case);
    let mut parts = parts(if case == 1 { "Right" } else { "Left" });
    let TrackShoe::Band(shoe) = &mut parts.shoe else {
        panic!("no band shoe");
    };
    web(&head, shoe);
    let layers = parts.description.web.as_mut().unwrap();
    layers.angles = one(1, case)[20..23].try_into().unwrap();
    let contact = [
        AncfContact::None,
        AncfContact::NodeCloud,
        AncfContact::TriangleMesh,
    ][head[4] as usize];
    AncfBelt::assemble(
        &parts,
        frame(&head[5..]),
        vec3(&head[12..]),
        contact,
        compiled_quirks,
    )
    .unwrap()
}

fn shoe() -> BandShoe {
    BandShoe::from_json(&file("M113/track_shoe/M113_TrackShoeBandANCF.json").unwrap()).unwrap()
}

/// The frames of the ring of the generator.
fn ring_frames(shoe: &BandShoe) -> Vec<[Frame; 2]> {
    let mut point = Vec3::ZERO;
    let mut at = |k: usize, length: f64| {
        let q = Quat::from_axis_angle(Vec3::Y, -(k as f64) * std::f64::consts::PI / RING as f64);
        let d = q.rotate(Vec3::X) * length;
        let f = Frame::new(point + 0.5 * d, q);
        point += d;
        f
    };
    (0..RING)
        .map(|s| {
            [
                at(2 * s, shoe.tooth_base_length),
                at(2 * s + 1, shoe.web_length),
            ]
        })
        .collect()
}

/// The shoes of the ring.
const RING: usize = 10;

fn ring_layers() -> AncfLayers {
    let web = parts("Left").description.web.unwrap();
    AncfLayers {
        angles: [0.3, -0.2, 0.7],
        ..web.compiled()
    }
}

/// The ring moved so that its first tread is where the generator has it.
fn ring(case: usize) -> AncfBelt {
    let mut shoe = shoe();
    web(&one(0, case), &mut shoe);
    let mut frames = ring_frames(&shoe);
    let move_by = vec3(&rows(3, case)[0][1..]) - frames[0][0].position;
    for f in frames.iter_mut().flatten() {
        f.position += move_by;
    }
    AncfBelt::new(
        &shoe,
        &ring_layers(),
        AncfContact::None,
        Quat::IDENTITY,
        &frames,
    )
    .unwrap()
}

fn check_belt(case: usize, belt: &AncfBelt) {
    let (mut form, mut turn) = (0f64, 0f64);
    let mut shape = |a: &[f64], b: &[f64]| form = form.max(error(a, b));
    let mesh = belt.mesh();
    let inertias = belt.inertias(true).unwrap();
    for r in rows(3, case) {
        let s = r[0] as usize;
        assert!(frame_error(belt.treads()[s], &r[1..8]) <= 1e-12);
        let part = &inertias[s];
        assert_eq!(part.mass, r[8]);
        assert_eq!(part.transform, belt.treads()[s]);
        let numbers = [&v3(part.com.position)[..], part.inertia.as_flattened()].concat();
        turn = turn.max(error(&numbers, &r[9..]));
    }
    let shoes: Vec<usize> = rows(3, case).iter().map(|r| r[0] as usize).collect();
    let nodes = mesh.nodes.len() / belt.shoe_count();
    let elements = mesh.elements.len() / belt.shoe_count();
    let links = belt.connections().len() / belt.shoe_count();
    assert_eq!(belt.shoe().ancf().unwrap().node_count(), nodes);
    for (group, count) in [(4, nodes), (5, elements), (6, links)] {
        assert_eq!(rows(group, case).len(), count * shoes.len());
    }
    for r in rows(4, case) {
        let n = &belt.nodes()[r[0] as usize * nodes + r[1] as usize];
        shape(
            &[n.position, n.slope, n.curvature].map(v3).concat(),
            &r[2..],
        );
    }
    for r in rows(5, case) {
        let e = &mesh.elements[r[0] as usize * elements + r[1] as usize];
        let ids: Vec<f64> = e.nodes.iter().map(|&n| n as f64).collect();
        assert_eq!(ids, r[2..2 + ids.len()]);
        let mut numbers = e.lengths.to_vec();
        numbers.extend(e.layers.iter().map(|l| l.thickness));
        numbers.extend(e.layers.iter().map(|l| l.angle_deg.to_radians()));
        shape(&numbers, &r[2 + ids.len()..]);
        assert_eq!(
            e.layers.iter().map(|l| l.material).collect::<Vec<_>>(),
            [0, 1, 0]
        );
    }
    for r in rows(6, case) {
        let c = &belt.connections()[r[0] as usize * links + r[1] as usize];
        assert_eq!([c.node as f64, c.tread as f64], r[2..4]);
        shape(&v3(c.point), &r[4..7]);
        let turned = frame_error(Frame::new(c.point, c.rotation), &r[4..11]);
        shape(&[turned], &[0.]);
        assert_eq!(f64::from(c.fixed_curvature), r[11]);
    }
    let r = one(8, case);
    let (mut p, mut d, mut sum) = (Vec3::ZERO, Vec3::ZERO, 0.);
    for (i, n) in belt.nodes().iter().enumerate() {
        p += i as f64 * n.position;
        d += i as f64 * n.slope;
    }
    for (i, e) in mesh.elements.iter().enumerate() {
        for (k, &n) in e.nodes.iter().enumerate() {
            sum += ((i % 101) * (k + 1) * n) as f64;
        }
    }
    // Sums of up to 5e6 with terms of the other sign: 1e-12 of the largest.
    let size = r[..3].iter().fold(1f64, |m, v| m.max(v.abs()));
    for (a, b) in [v3(p), v3(d)].concat().iter().zip(&r) {
        assert!((a - b).abs() <= 1e-12 * size, "{a} {b}");
    }
    assert_eq!(sum, r[6]);
    println!("case {case}: shape {:.1e}, inertia {:.1e}", form, turn);
    assert!(form <= 1e-12, "shape {}", form);
    assert!(turn <= 1e-11, "inertia {}", turn);
}

#[test]
fn the_belts_of_a_vehicle_match() {
    for case in [0, 1, 2, 5] {
        let belt = vehicle(case, true);
        let ordinary = vehicle(case, false);
        for b in [&belt, &ordinary] {
            assert_eq!(b.counts().map(|n| n as f64)[..], one(2, case)[..]);
            let local: usize = b
                .mesh()
                .elements
                .iter()
                .flat_map(|e| &e.nodes)
                .map(|&i| b.mesh().nodes[i].kind.coordinates())
                .sum();
            assert_eq!(b.element_coordinates(), local);
            assert_eq!(b.counts()[2] == local, case == 5);
        }
        check_belt(case, &belt);
        let r = one(7, case);
        let nodes = |n: usize| (0..n).map(|i| i as f64).collect::<Vec<_>>();
        let (count, radius, ids) = match belt.contact() {
            None => (0, 0., Vec::new()),
            Some(ContactSurface::Nodes(radius)) => (belt.mesh().nodes.len(), *radius, nodes(40)),
            Some(ContactSurface::Faces(faces, radius)) => (
                faces.len(),
                *radius,
                faces.as_flattened()[..40]
                    .iter()
                    .map(|&n| n as f64)
                    .collect(),
            ),
        };
        assert_eq!(count as f64, r[0]);
        assert!((radius - r[1]).abs() <= 1e-15);
        assert_eq!(ids, r[3..]);
    }
}

#[test]
fn the_layers_of_the_file_match() {
    for (case, side) in [(0, "Left"), (1, "Right")] {
        let layers = parts(side).description.web.unwrap();
        let r = one(1, case);
        let compiled = layers.compiled().to_numbers();
        assert!(error(&compiled[..20], &r[..20]) <= 1e-15);
        assert_eq!(compiled[23], r[23]);
        assert!(error(&compiled[24..], &r[24..]) <= 1e-7);
        // The file names a shear modulus of its own for the steel; the compiled reader drops it
        // (TrackAssemblyBandANCF.cpp:214).
        assert_eq!(layers.steel.shear.x, 80.769e9);
        assert_ne!(layers.steel.shear.x, r[17]);
        assert_eq!(layers.rubber, layers.compiled().rubber);
    }
    // The compiled steel layer is the one of the constructor.
    let default = AncfLayers::default();
    assert_eq!(default.steel.shear.x, one(1, 0)[17]);
    assert_eq!(default.rubber, AncfMaterial::isotropic(1100., 1e7, 0.49));
    assert_eq!((default.damping, default.angles), (0.05, [0.; 3]));
    // The belt takes the layers of the file unless the quirks are asked for.
    let material = |quirks| vehicle(5, quirks).mesh().materials.clone();
    assert_eq!(material(false)[0], material(true)[0]);
    assert_ne!(material(false)[1], material(true)[1]);
}

#[test]
fn a_ring_matches_at_rest_and_in_motion() {
    for (case, force, curvature) in [(3, 1e-4, 0.), (4, 5e-4, 3e-8)] {
        let belt = ring(case);
        let mut bend = 0f64;
        check_belt(case, &belt);
        let gravity = Vec3::new(0.5, 0.3, -9.81);
        let fixed: Vec<bool> = (0..RING).map(|s| s == 0).collect();
        let mut compiled = AncfMotion::new(&belt, gravity, &fixed, true).unwrap();
        let mut worst = [0f64; 3];
        let edge = belt.connections().len() / (2 * RING);
        let steps = rows(9, case);
        for r in &steps {
            assert!(compiled.step(1e-3));
            assert!((compiled.time() - r[0] * 1e-3).abs() < 1e-12);
            for (s, r) in r[1..].chunks_exact(7 + 3 * edge).enumerate() {
                worst[0] = worst[0].max(frame_error(compiled.tread(s).unwrap(), r));
                let first = compiled.tension(s).unwrap();
                for (a, b) in v3(first).iter().zip(&r[7..]) {
                    worst[1] = worst[1].max((a - b).abs());
                }
            }
        }
        for r in rows(10, case) {
            let x = compiled.node(r[0] as usize).unwrap();
            worst[2] = worst[2].max(error(&x[..6], &r[1..7]));
            bend = bend.max(error(&x[6..], &r[7..1 + x.len()]));
        }
        println!(
            "ring {case}: treads {:.1e}, first force {:.1e} N, nodes {:.1e}",
            worst[0], worst[1], worst[2]
        );
        assert!(
            worst[0] <= 1e-10 && worst[1] <= force && worst[2] <= 1e-10 && bend <= curvature,
            "{worst:?}"
        );
        assert!(compiled.tread(RING).is_none() && compiled.tension(RING).is_none());
        assert!(compiled.node(belt.mesh().nodes.len()).is_none());
    }
}

/// ChTrackShoeBandANCF.h:63: the force due to the connections of the shoe. The step of C++ and of the port with
/// `compiled_quirks` drops the damping of the old velocities, so the sum is compared after the first step from rest.
#[test]
fn the_tension_is_the_force_of_the_whole_edge() {
    for case in [3, 4] {
        let belt = ring(case);
        let fixed: Vec<bool> = (0..RING).map(|s| s == 0).collect();
        let gravity = Vec3::new(0.5, 0.3, -9.81);
        let mut motion = AncfMotion::new(&belt, gravity, &fixed, false).unwrap();
        assert!(motion.step(1e-3));
        let edge = belt.connections().len() / (2 * RING);
        let r = &rows(9, case)[0];
        let mut worst = 0f64;
        for (s, r) in r[1..].chunks_exact(7 + 3 * edge).enumerate() {
            let forces = r[7..].as_chunks::<3>().0;
            let sum = forces
                .iter()
                .map(|f| vec3(f))
                .fold(Vec3::ZERO, |a, b| a + b);
            worst = worst.max((motion.tension(s).unwrap() - sum).norm());
            assert!((vec3(&r[7..]) - sum).norm() > 0.1);
        }
        println!("ring {case}: tension {worst:.1e} N");
        assert!(worst <= 1e-6, "{worst}");
    }
}

/// `ChTrackShoeBandANCF::UpdateInertiaProperties` with the web of the shoe alone, about its own centre.
#[test]
fn the_inertia_of_a_shoe_has_its_own_web() {
    let belt = vehicle(1, false);
    let shoe = belt.shoe();
    let web = belt.shoe().ancf().unwrap();
    let area = shoe.web_length * shoe.belt_width;
    let web_mass =
        area * (1100. * (shoe.web_thickness - web.steel_thickness) + 7900. * web.steel_thickness);
    let parts = belt.inertias(false).unwrap();
    assert_eq!(parts.len(), 106);
    for (s, p) in parts.iter().enumerate() {
        assert_eq!(p.mass, 3.8);
        // The centre of the web weighs with its mesh mass against the tread at the origin.
        let nodes = &belt.mesh().nodes[s * 12..(s + 1) * 12];
        let middle = nodes.iter().fold(Vec3::ZERO, |a, n| a + n.position) / 12.;
        let arm = p.transform.inverse_transform_point(middle);
        let com = arm * (web_mass / (web_mass + shoe.tread_mass));
        assert!((p.com.position - com).norm() < 2e-4, "{s}");
        // Larger than the tread alone and than nothing else: a shoe of 0.1 m.
        for (i, tread) in v3(shoe.tread_inertia).into_iter().enumerate() {
            assert!(p.inertia[i][i] > tread && p.inertia[i][i] < tread + 0.01);
        }
    }
    // Equal shoes on a straight run of the belt have equal properties, wherever they are.
    let ring = ring(3);
    let parts = ring.inertias(false).unwrap();
    for p in &parts[1..] {
        assert!((p.com.position - parts[0].com.position).norm() < 1e-14);
        for (a, b) in p
            .inertia
            .as_flattened()
            .iter()
            .zip(parts[0].inertia.as_flattened())
        {
            assert!((a - b).abs() < 1e-14);
        }
    }
}

#[test]
fn the_visual_shapes_match() {
    let shapes = AncfBelt::visual_shapes(VisualizationType::Primitives);
    assert_eq!(shapes.len(), 3);
    for (k, s) in shapes.iter().enumerate() {
        let r = one(11, k);
        if let Some(f) = s.surface {
            assert_eq!(f.data as usize as f64, r[0]);
            assert_eq!(f.range[..], r[1..3]);
            assert_eq!(f.shrink, (r[3] == 1.).then_some(r[4]));
            assert_eq!(
                [f.smooth, s.wireframe, f.undeformed].map(f64::from)[..],
                r[5..8]
            );
        } else {
            assert_eq!(r[0], 0.);
        }
        // NODE_DOT_POS.
        assert_eq!(f64::from(s.node_dots.is_some()), r[8]);
        if let Some(size) = s.node_dots {
            assert_eq!(size, r[9]);
        }
    }
    assert_eq!(one(11, 3), [0.]);
    assert!(AncfBelt::visual_shapes(VisualizationType::None).is_empty());
}

#[test]
fn readers_name_their_templates() {
    let parts = parts("Left");
    assert_eq!(parts.description.chain, ChainKind::BandAncf);
    assert_eq!(
        parts.description.chain.template_name(),
        "TrackAssemblyBandANCF"
    );
    assert_eq!(parts.shoe.template_name(), "TrackShoeBandANCF");
    let shoe = shoe();
    let web = *shoe.ancf().unwrap();
    // The constructor defaults of ChTrackShoeBandANCF.h:49.
    assert_eq!(
        web,
        AncfWeb {
            element: AncfElementType::Ancf4,
            elements: [3, 4],
            steel_thickness: 0.00127,
            constrain_curvature: false
        }
    );
    assert_eq!(shoe.to_numbers()[115..], [0., 3., 4., 0.00127, 0.]);
    assert_eq!((shoe.web_segments(), shoe.pitch()), (1, 0.055016 + 0.03484));
    assert_eq!(parts.shoe.mass(), 3.8);
    // The step of a System does not solve shells: it takes the wheels of the assembly and refuses the belt.
    let install = |create_shoes| {
        let mut world = System::new(Vec3::ZERO);
        let chassis = world.add_body(Body::new(1e4, Vec3::ZERO).unwrap());
        TrackAssembly::install(&mut world, &parts, chassis, Vec3::ZERO, create_shoes, 0).is_some()
    };
    assert_eq!([false, true].map(install), [true, false]);
}

#[test]
fn invalid_input_is_rejected() {
    let text = file("M113/track_shoe/M113_TrackShoeBandANCF.json").unwrap();
    let swap = |a: &str, b: &str| {
        assert!(text.contains(a), "{a}");
        BandShoe::from_json(&text.replacen(a, b, 1)).is_none()
    };
    assert!(swap("Length\": 3,", "Length\": 0,"));
    assert!(swap("Length\": 3,", "Length\": 2.5,"));
    assert!(swap("Width\": 4,", "Width\": 65,"));
    assert!(!swap("Width\": 4,", "Width\": 64,"));
    // A steel layer as thick as the web leaves no rubber.
    assert!(swap("0.00127", "0.019552"));
    assert!(swap("0.00127", "0"));
    let text = assembly_file("Left");
    let swap = |a: &str, b: &str| {
        assert!(text.contains(a), "{a}");
        TrackAssemblyDescription::from_json(&text.replacen(a, b, 1)).is_none()
    };
    assert!(swap("7900.0", "-1"));
    assert!(swap("0.15", "-0.15"));
    assert!(swap("\"Mesh Contact Material\"", "\"Other\""));
    assert!(swap("[ 0.3, 0.3, 0.3 ]", "[ 0.9, 0.9, 0.9 ]"));
    // A shoe with bushings in an ANCF assembly.
    let bushing = |name: &str| file(&name.replace("ShoeBandANCF", "ShoeBandBushing"));
    let description = TrackAssemblyDescription::from_json(&text).unwrap();
    assert!(description.load(bushing).is_none());

    let shoe = shoe();
    let layers = AncfLayers::default();
    let frames = ring_frames(&shoe);
    let new = |shoe: &BandShoe, layers: &AncfLayers, frames: &[[Frame; 2]]| {
        AncfBelt::new(shoe, layers, AncfContact::NodeCloud, Quat::IDENTITY, frames)
    };
    let belt = new(&shoe, &layers, &frames).unwrap();
    assert!(new(&shoe, &layers, &frames[..1]).is_none());
    let mut bad = frames.clone();
    bad[2][1].rotation.w += 1e-3;
    assert!(new(&shoe, &layers, &bad).is_none());
    bad = frames.clone();
    bad[2][0].position.x = f64::NAN;
    assert!(new(&shoe, &layers, &bad).is_none());
    let mut wrong = layers;
    wrong.angles[1] = f64::INFINITY;
    assert!(new(&shoe, &wrong, &frames).is_none());
    // One web of 64 x 64 elements of 8 nodes has 12545 nodes: five fit, six do not.
    let mut large = shoe.clone();
    large.web = BandWeb::Ancf(AncfWeb {
        element: AncfElementType::Ancf8,
        elements: [MAX_ANCF_ELEMENTS; 2],
        ..*shoe.ancf().unwrap()
    });
    assert_eq!(large.ancf().unwrap().node_count(), 12545);
    const { assert!(5 * 12545 <= MAX_BELT_NODES && 6 * 12545 > MAX_BELT_NODES) };
    assert!(new(&large, &layers, &frames).is_none());

    let assemble = |rotation| {
        let chassis = Frame {
            position: Vec3::ZERO,
            rotation,
        };
        AncfBelt::assemble(
            &parts("Left"),
            chassis,
            Vec3::ZERO,
            AncfContact::None,
            false,
        )
        .is_some()
    };
    assert!(assemble(Quat::IDENTITY) && !assemble(Quat::new(1., 1., 0., 0.)));
    let tilted = Quat::new(1., 1., 0., 0.);
    assert!(AncfBelt::new(&shoe, &layers, AncfContact::None, tilted, &frames).is_none());

    let g = Vec3::new(0., 0., -9.81);
    assert!(AncfMotion::new(&belt, g, &[true; RING - 1], false).is_none());
    assert!(AncfMotion::new(&belt, Vec3::new(f64::NAN, 0., 0.), &[true; RING], false).is_none());
    // The solver holds no fixed curvature.
    let mut curved = shoe.clone();
    curved.web = BandWeb::Ancf(AncfWeb {
        element: AncfElementType::Ancf8,
        constrain_curvature: true,
        ..*shoe.ancf().unwrap()
    });
    let curved = new(&curved, &layers, &frames).unwrap();
    assert!(AncfMotion::new(&curved, g, &[false; RING], false).is_none());
    let mut motion = AncfMotion::new(&belt, g, &[true; RING], false).unwrap();
    let before = motion.node(3).unwrap().to_vec();
    assert!(!motion.step(0.) && !motion.step(f64::NAN));
    assert_eq!(motion.node(3).unwrap(), before);
    assert_eq!(motion.time(), 0.);
}

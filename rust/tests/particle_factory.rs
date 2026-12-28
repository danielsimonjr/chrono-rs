//! The creators, samplers, emitter and processors of particlefactory
//! against src/tests/rust/particle-factory.sh.
use chrono_rs::{
    distribution::{Distribution, Random},
    geometry::Cuboid,
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    particle::{
        creator::{
            AddBodyCallback, Boxes, ConvexHulls, Creator, Cylinders, Families, FamilyMode, Kind,
            Particle, Shared, Shavings, Solid, Spheres, MAX_HULL_POINTS, MAX_SHAVING_SPHERES,
        },
        event::MassDistribution,
        processor::{EventTrigger, FlowInRectangle, ProcessEvent, Processor, Tracked},
        source::{
            AnyDirection, ConstantDirection, FlowMode, OnGeometry, OutletGeometry, RandomAlignment,
            RandomPosition, RandomVelocity, Source, MAX_BIRTHS,
        },
    },
};
use std::{cell::RefCell, rc::Rc};

const TOLERANCE: f64 = 1e-13;

fn rows(section: usize) -> impl Iterator<Item = Vec<f64>> {
    include_str!("particle-factory.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect::<Vec<_>>())
        .filter(move |r| r[0] == section as f64)
}

fn next(section: usize, case: usize) -> f64 {
    rows(6)
        .find(|r| r[1] == section as f64 && r[2] == case as f64)
        .unwrap()[3]
}

/// Compare relative to the largest of a group of numbers.
fn close(actual: &[f64], expected: &[f64], largest: &mut f64, what: &str) {
    assert_eq!(actual.len(), expected.len(), "{what}");
    let scale = expected.iter().fold(0_f64, |a, b| a.max(b.abs()));
    for (a, e) in actual.iter().zip(expected) {
        let error = (a - e).abs() / if scale == 0. { 1. } else { scale };
        assert!(error <= TOLERANCE, "{what}: {a} for {e}, error {error}");
        *largest = largest.max(error);
    }
}

fn law(a: f64, b: f64) -> Distribution {
    Distribution::uniform(a, b).unwrap()
}

fn frame(p: [f64; 3], q: [f64; 4]) -> Frame {
    Frame::new(
        Vec3::new(p[0], p[1], p[2]),
        Quat::new(q[0], q[1], q[2], q[3]),
    )
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn wxyz(q: Quat) -> [f64; 4] {
    let v = q.vector();
    [q.w, v.x, v.y, v.z]
}

fn solid(p: &Particle) -> Vec<f64> {
    match &p.solid {
        Solid::ConvexHull(mesh) => mesh.vertices().iter().flat_map(|&v| xyz(v)).collect(),
        _ if !p.visible => vec![],
        Solid::Sphere(s) => vec![s.radius()],
        Solid::Box(b) => xyz(b.lengths()).to_vec(),
        Solid::CylinderY(c) => vec![c.radius(), c.height()],
        Solid::Spheres { radius, centers } => std::iter::once(*radius)
            .chain(centers.iter().flat_map(|&c| xyz(c)))
            .collect(),
    }
}

fn shapes(p: &Particle) -> usize {
    match &p.solid {
        Solid::Spheres { centers, .. } => centers.len(),
        _ => 1,
    }
}

fn callback(f: impl FnMut(&mut Particle, Frame, &Kind) + 'static) -> AddBodyCallback {
    Rc::new(RefCell::new(f))
}

fn creators(calls: &Rc<RefCell<f64>>) -> Vec<Creator> {
    let mut spheres = Spheres::default();
    spheres.set_diameter_distribution(law(0.1, 0.4));
    spheres.set_density_distribution(law(500., 1500.));
    let mut spheres = Creator::new(Kind::Spheres(spheres));
    let count = calls.clone();
    spheres.register_add_body_callback(Some(callback(move |p, pose, kind| {
        *count.borrow_mut() += 1.;
        assert!(matches!(kind, Kind::Spheres(_)));
        p.mass += pose.position.x;
    })));
    let mut boxes = Boxes::default();
    boxes.set_x_size_distribution(law(-0.5, 0.5));
    boxes.set_size_ratio_yz_distribution(law(0.3, 0.9));
    boxes.set_size_ratio_z_distribution(law(0.2, 1.1));
    boxes.set_density_distribution(law(-900., 900.));
    let mut cylinders = Cylinders::default();
    cylinders.set_diameter_distribution(law(0.1, 0.3));
    cylinders.set_length_factor_distribution(law(0.5, 4.));
    cylinders.set_density_distribution(law(700., 800.));
    let mut hulls = ConvexHulls::default();
    hulls.set_npoints(14).unwrap();
    hulls.set_chord_distribution(law(0.5, 2.));
    hulls.set_size_ratio_yz_distribution(law(0.5, 1.));
    hulls.set_size_ratio_z_distribution(law(0.4, 1.));
    hulls.set_density_distribution(law(100., 300.));
    let mut shavings = Shavings::default();
    shavings.set_spheres_spacing_factor(0.35).unwrap();
    shavings.set_diameter_distribution(law(0.1, 0.2));
    shavings.set_length_ratio_distribution(law(2., 6.));
    shavings.set_twist_distribution_u(law(-3., 3.));
    shavings.set_twist_distribution_v(law(-5., 5.));
    shavings.set_density_distribution(law(1000., 2000.));
    let mut ball = Shavings::default();
    ball.set_length_ratio_distribution(law(-1., 1.));
    let mut bare = Creator::new(Kind::Spheres(Spheres::default()));
    bare.set_add_collision_shape(false);
    bare.set_add_visualization_asset(false);
    let mut plain = Creator::new(Kind::Boxes(Boxes::default()));
    plain.set_add_collision_shape(false);
    vec![
        Creator::new(Kind::Spheres(Spheres::default())),
        spheres,
        Creator::new(Kind::Boxes(Boxes::default())),
        Creator::new(Kind::Boxes(boxes)),
        Creator::new(Kind::Cylinders(Cylinders::default())),
        Creator::new(Kind::Cylinders(cylinders)),
        Creator::new(Kind::ConvexHulls(ConvexHulls::default())),
        Creator::new(Kind::ConvexHulls(hulls)),
        Creator::new(Kind::Shavings(Shavings::default())),
        Creator::new(Kind::Shavings(shavings)),
        Creator::new(Kind::Shavings(ball)),
        bare,
        plain,
    ]
}

#[test]
fn creators_match_chrono() {
    let calls = Rc::new(RefCell::new(0.));
    let pose = frame([1., -2., 0.5], [0.8, 0., 0.6, 0.]);
    let (mut compared, mut largest) = (0, 0.);
    for (k, creator) in creators(&calls).iter_mut().enumerate() {
        let mut rng = Random::new(100 + k as u32);
        for r in rows(1).filter(|r| r[1] == k as f64) {
            let p = creator.generate(&mut rng, pose).unwrap();
            let what = format!("creator {k} sample {}", r[2]);
            close(&xyz(p.frame.position), &r[3..6], &mut largest, &what);
            close(&wxyz(p.frame.rotation), &r[6..10], &mut largest, &what);
            close(&[p.mass], &r[10..11], &mut largest, &what);
            let i = p.inertia;
            let tensor = [i[0][0], i[1][1], i[2][2], i[0][1], i[0][2], i[1][2]];
            close(&tensor, &r[11..17], &mut largest, &what);
            assert_eq!(
                if p.collides { shapes(&p) } else { 0 } as f64,
                r[17],
                "{what}"
            );
            assert_eq!(
                if p.visible { shapes(&p) } else { 0 } as f64,
                r[18],
                "{what}"
            );
            assert_eq!(*calls.borrow(), r[19], "{what}");
            close(&solid(&p), &r[20..], &mut largest, &what);
            compared += 1;
        }
        // The same number of draws.
        assert_eq!(rng.get(), next(1, k), "creator {k}");
    }
    assert_eq!(compared, 52);
    println!("creators: largest scaled error {largest:e}");
}

fn mixture() -> (Shared, [Shared; 2], Rc<RefCell<f64>>) {
    let leaf = Rc::new(RefCell::new(-1.));
    let tag = |kind, id: f64| {
        let mut creator = Creator::new(kind);
        let leaf = leaf.clone();
        creator.register_add_body_callback(Some(callback(move |_, _, _| *leaf.borrow_mut() = id)));
        creator.shared()
    };
    let mut a = Spheres::default();
    a.set_diameter_distribution(law(0.1, 0.3));
    let mut b = Boxes::default();
    b.set_x_size_distribution(law(0.1, 0.2));
    let mut c = Cylinders::default();
    c.set_diameter_distribution(law(0.05, 0.1));
    let mut inner = Families::default();
    inner.add_family(tag(Kind::Cylinders(c), 2.), 0.25).unwrap();
    inner
        .add_family(tag(Kind::Shavings(Shavings::default()), 3.), 0.75)
        .unwrap();
    inner.setup().unwrap();
    let inner = Creator::new(Kind::Families(inner)).shared();
    (
        inner,
        [tag(Kind::Spheres(a), 0.), tag(Kind::Boxes(b), 1.)],
        leaf,
    )
}

fn families(c: &mut Creator) -> &mut Families {
    let Kind::Families(f) = &mut c.kind else {
        unreachable!()
    };
    f
}

#[test]
fn mixtures_match_chrono() {
    let (inner, [a, b], leaf) = mixture();
    let mut mix = Creator::new(Kind::Families(Families::default()));
    let mut rng = Random::new(7);
    let (mut compared, mut largest) = (0, 0.);
    for case in 0..4 {
        let f = families(&mut mix);
        match case {
            0 => {
                assert_eq!(f.probability_mode(), FamilyMode::Count);
                f.add_family(a.clone(), 3.).unwrap();
                f.add_family(b.clone(), 1.).unwrap();
                f.add_family(inner.clone(), 2.).unwrap();
                f.setup().unwrap();
            }
            1 => f.set_probability_mode(FamilyMode::Mass),
            2 => {
                f.reset();
                assert!(f.obtained_percentuals().is_empty());
                f.add_family(inner.clone(), 0.5).unwrap();
                f.add_family(a.clone(), 0.5).unwrap();
            }
            _ => {
                f.reset();
                f.set_probability_mode(FamilyMode::Count);
                f.add_family(a.clone(), 1.).unwrap();
                f.add_family(b.clone(), 3.).unwrap();
                f.setup_compiled().unwrap();
                f.setup_compiled().unwrap();
            }
        }
        for r in rows(2).filter(|r| r[1] == case as f64) {
            let p = mix.generate(&mut rng, Frame::IDENTITY).unwrap();
            let what = format!("mixture {case} sample {}", r[2]);
            assert_eq!(*leaf.borrow(), r[3], "{what}");
            close(&[p.mass], &r[4..5], &mut largest, &what);
            let f = families(&mut mix);
            assert_eq!(
                (f.probability_mode() == FamilyMode::Mass) as u8 as f64,
                r[5]
            );
            close(f.obtained_percentuals(), &r[6..], &mut largest, &what);
            compared += 1;
        }
        assert_eq!(rng.get(), next(2, case), "mixture {case}");
    }
    assert_eq!(compared, 72);
    println!("mixtures: largest scaled error {largest:e}");
}

#[test]
fn repeated_setup_keeps_the_shares() {
    let (_, [a, b], leaf) = mixture();
    let mut f = Families::default();
    f.add_family(a, 1.).unwrap();
    f.add_family(b, 3.).unwrap();
    f.setup().unwrap();
    f.setup().unwrap();
    let mut mix = Creator::new(Kind::Families(f));
    let mut rng = Random::new(7);
    let mut spheres = 0;
    for _ in 0..400 {
        mix.generate(&mut rng, Frame::IDENTITY).unwrap();
        spheres += (*leaf.borrow() == 0.) as usize;
    }
    // One in four, where the compiled code draws the first family most often.
    assert!((99..=101).contains(&spheres), "{spheres}");
}

fn patch() -> OutletGeometry {
    OutletGeometry::Surface(Rc::new(|u, v| Vec3::new(2. * u, 3. * v, u * v)))
}

fn cuboid() -> OutletGeometry {
    OutletGeometry::Box(Cuboid::new(Vec3::new(1., 2., 4.)).unwrap())
}

fn on(geometry: OutletGeometry, frame: Frame) -> RandomPosition {
    let mut g = OnGeometry::default();
    g.set_geometry(geometry, frame);
    g.set_compiled(true);
    RandomPosition::OnGeometry(g)
}

fn velocities() -> [RandomVelocity; 7] {
    let mut along = ConstantDirection::default();
    along.set_direction(Vec3::new(1., -2., 2.)).unwrap();
    along.set_modulus_distribution(law(1., 3.));
    let mut zero = ConstantDirection::default();
    zero.set_direction(Vec3::ZERO).unwrap();
    zero.set_modulus_distribution(Distribution::constant(-2.5).unwrap());
    let mut scattered = AnyDirection::default();
    scattered.set_modulus_distribution(law(1., 3.));
    let mut fixed = AnyDirection::default();
    fixed.set_modulus_distribution(Distribution::constant(4.).unwrap());
    [
        RandomVelocity::default(),
        RandomVelocity::ConstantDirection(ConstantDirection::default()),
        RandomVelocity::ConstantDirection(along),
        RandomVelocity::ConstantDirection(zero),
        RandomVelocity::AnyDirection(AnyDirection::default()),
        RandomVelocity::AnyDirection(scattered),
        RandomVelocity::AnyDirection(fixed),
    ]
}

#[test]
fn samplers_match_chrono() {
    let pose = frame([5., 6., 7.], [0.6, 0.8, 0., 0.]);
    let mut default_box = OnGeometry::default();
    default_box.set_compiled(true);
    let positions = [
        RandomPosition::Origin,
        RandomPosition::default(),
        RandomPosition::Rectangle {
            outlet: frame([1., 2., 3.], [0.8, 0., 0.6, 0.]),
            width: 0.5,
            height: 2.,
        },
        RandomPosition::OnGeometry(default_box),
        on(cuboid(), pose),
        on(
            OutletGeometry::segment(Vec3::X, Vec3::new(3., 5., -1.)),
            pose,
        ),
        on(patch(), pose),
        // ChSphere::Evaluate returns the origin after three draws.
        on(OutletGeometry::Volume(Rc::new(|_, _, _| Vec3::ZERO)), pose),
        on(OutletGeometry::Other, pose),
    ];
    let velocities = velocities();
    let (mut compared, mut largest) = (0, 0.);
    for k in 0..18 {
        let mut rng = Random::new(300 + k as u32);
        for r in rows(3).filter(|r| r[1] == k as f64) {
            let value = match k {
                0..9 => xyz(positions[k].sample(&mut rng).unwrap()).to_vec(),
                9..16 => xyz(velocities[k - 9].sample(&mut rng).unwrap()).to_vec(),
                16 => wxyz(RandomAlignment::Identity.sample(&mut rng)).to_vec(),
                _ => wxyz(RandomAlignment::Uniform.sample(&mut rng)).to_vec(),
            };
            close(&value, &r[3..], &mut largest, &format!("sampler {k}"));
            compared += 1;
        }
        assert_eq!(rng.get(), next(3, k), "sampler {k}");
    }
    assert_eq!(compared, 72);
    println!("samplers: largest scaled error {largest:e}");
}

#[test]
fn geometry_is_placed_at_its_frame() {
    let pose = frame([5., 6., 7.], [0.6, 0.8, 0., 0.]);
    let mut g = OnGeometry::default();
    g.set_geometry(patch(), pose);
    let mut compiled = g.clone();
    compiled.set_compiled(true);
    let (mut a, mut b) = (Random::new(3), Random::new(3));
    for _ in 0..20 {
        let local = compiled.sample(&mut b).unwrap();
        assert_eq!(g.sample(&mut a), Some(pose.transform_point(local)));
    }
    // The box is covered to its faces, not only in its central half.
    g.set_geometry(cuboid(), Frame::IDENTITY);
    compiled.set_geometry(cuboid(), Frame::IDENTITY);
    let reach = |g: &OnGeometry| {
        let mut rng = Random::new(4);
        (0..2000)
            .map(|_| g.sample(&mut rng).unwrap().z.abs())
            .fold(0., f64::max)
    };
    assert!(reach(&g) > 1.99 && reach(&g) < 2.);
    assert!(reach(&compiled) > 0.99 && reach(&compiled) < 1.);
}

fn source(k: usize) -> (Source, MovingFrame) {
    let mut e = Source::default();
    if k == 0 {
        return (e, MovingFrame::default());
    }
    let mut spheres = Spheres::default();
    spheres.set_diameter_distribution(law(0.05, 0.1));
    e.creator = Creator::new(Kind::Spheres(spheres)).shared();
    let mut v = ConstantDirection::default();
    v.set_direction(-Vec3::Z).unwrap();
    v.set_modulus_distribution(law(1., 2.));
    e.velocity = RandomVelocity::ConstantDirection(v);
    let mut w = AnyDirection::default();
    w.set_modulus_distribution(law(0., 5.));
    e.angular_velocity = RandomVelocity::AnyDirection(w);
    e.position = on(cuboid(), Frame::IDENTITY);
    e.particles_per_second = 250.;
    match k {
        2 => {
            e.set_flow_control_mode(FlowMode::MassPerSecond);
            e.mass_per_second = 40.;
        }
        3 => {
            e.inherit_speed = false;
            e.use_particle_reservoir = true;
            e.particle_reservoir = 5;
        }
        4 => {
            e.jitter = false;
            e.use_mass_reservoir = true;
            e.mass_reservoir = 0.9;
        }
        _ => {}
    }
    let mut owner = MovingFrame::default();
    if k > 1 {
        owner.frame = frame([1., 2., 3.], [0.8, 0., 0.6, 0.]);
        owner.velocity = Vec3::new(3., -1., 0.5);
        owner.angular_velocity = Vec3::new(0.5, 1., -2.);
    }
    (e, owner)
}

#[test]
fn emission_matches_chrono() {
    let (mut compared, mut largest) = (0, 0.);
    for k in 0..5 {
        let (mut e, owner) = source(k);
        e.register_add_body_callback(Some(callback(|p, _, _| p.mass *= 2.)));
        let mut rng = Random::new(400 + k as u32);
        for step in 0..4 {
            if k == 1 && step == 2 {
                e.set_flow_control_mode(FlowMode::MassPerSecond);
                e.mass_per_second = 75.;
            }
            let mut born = Vec::new();
            e.emit(&mut rng, 0.01, owner, &mut born).unwrap();
            for r in rows(4).filter(|r| r[1] == k as f64 && r[2] == step as f64) {
                let what = format!("emitter {k} step {step} row {}", r[3]);
                if r[3] < 0. {
                    let by_mass = e.flow_control_mode() == FlowMode::MassPerSecond;
                    assert_eq!(born.len() as f64, r[4], "{what}");
                    assert_eq!(by_mass as u8 as f64, r[5], "{what}");
                    assert_eq!(e.created_particles() as f64, r[6], "{what}");
                    close(&[e.created_mass()], &r[7..8], &mut largest, &what);
                    assert_eq!(e.particle_reservoir as f64, r[8], "{what}");
                    close(&[e.mass_reservoir], &r[9..10], &mut largest, &what);
                } else {
                    let p = &born[r[3] as usize];
                    close(&[p.mass], &r[4..5], &mut largest, &what);
                    close(&xyz(p.frame.position), &r[5..8], &mut largest, &what);
                    close(&wxyz(p.frame.rotation), &r[8..12], &mut largest, &what);
                    close(&xyz(p.velocity), &r[12..15], &mut largest, &what);
                    close(&xyz(p.angular_velocity), &r[15..18], &mut largest, &what);
                }
                compared += 1;
            }
        }
        assert_eq!(rng.get(), next(4, k), "emitter {k}");
    }
    assert_eq!(compared, 45);
    println!("emission: largest scaled error {largest:e}");
}

#[test]
fn processors_match_chrono() {
    let start = [
        [0.3, 0.4, 0.55],
        [-0.6, 0.9, 0.35],
        [0.2, -0.7, 0.9],
        [1.2, 0., 0.3],
        [0.9, -0.95, 0.15],
    ];
    let speed = [
        [0.1, -0.2, -0.3],
        [0.2, 0.1, -0.25],
        [-0.3, 0.2, -0.2],
        [-0.4, 0., -0.35],
        [0., 0.02, -0.1],
    ];
    let vector = |[x, y, z]: [f64; 3]| Vec3::new(x, y, z);
    let pose = frame([0.5, 0., 0.1], [0.96, 0.28, 0., 0.]);
    let (mut compared, mut largest) = (0, 0.);
    for k in 0..8 {
        let mut p = Processor::default();
        if (1..5).contains(&k) || k == 7 {
            let mut gate = FlowInRectangle::default();
            if k != 7 {
                gate = FlowInRectangle::new(2., 2.5);
                gate.margin = 0.45;
                gate.frame = pose;
            }
            p.trigger = EventTrigger::FlowInRectangle(gate);
        }
        match k {
            1 | 7 => p.event = ProcessEvent::Count(0),
            2 => p.event = ProcessEvent::MassCount(0.),
            3 => p.event = ProcessEvent::MassDistribution(MassDistribution::new(2, 3).unwrap()),
            4 => p.event = ProcessEvent::Remove,
            5 | 6 => {
                p = Processor::remover_box(Vec3::new(1.5, 2., 9.), pose, k == 6);
                p.box_lengths().unwrap().z = 0.5;
            }
            _ => {}
        }
        let mut alive: Vec<u64> = (0..5).collect();
        for r in rows(5).filter(|r| r[1] == k as f64) {
            let step = r[2];
            let mut bodies: Vec<_> = alive
                .iter()
                .map(|&id| {
                    let (a, v) = (vector(start[id as usize]), vector(speed[id as usize]));
                    Tracked {
                        id,
                        position: if k == 7 {
                            a - Vec3::Z * 0.2 + v * (0.3 * step)
                        } else {
                            a + v * step
                        },
                        mass: 1.5 + id as f64,
                    }
                })
                .collect();
            let hits = p.process_particles(&mut bodies).unwrap();
            alive = bodies.iter().map(|b| b.id).collect();
            let what = format!("processor {k} step {step}");
            assert_eq!([hits as f64, alive.len() as f64], r[3..5], "{what}");
            let (mut count, mut mass, mut bins) = (0, 0., [0.; 6]);
            match &p.event {
                ProcessEvent::Count(n) => count = *n,
                ProcessEvent::MassCount(m) => mass = *m,
                ProcessEvent::MassDistribution(d) => {
                    assert_eq!(d.shape(), [2, 3]);
                    for (i, bin) in bins.iter_mut().enumerate() {
                        *bin = d.cell(i / 3, i % 3).unwrap().mass;
                    }
                }
                _ => {}
            }
            assert_eq!([count as f64, mass], r[5..7], "{what}");
            // The generator starts the C++ member at zero.
            let uv = match &p.trigger {
                EventTrigger::FlowInRectangle(gate) => gate.last_intersection_uv(),
                _ => None,
            };
            close(&uv.unwrap_or_default(), &r[7..9], &mut largest, &what);
            assert_eq!(bins, r[9..15], "{what}");
            compared += 1;
        }
    }
    assert_eq!(compared, 48);
    println!("processors: largest scaled error {largest:e}");
}

#[test]
fn a_wider_margin_does_not_reach_back_to_the_last_scan() {
    let scan = |p: &mut Processor, z: f64| {
        let mut bodies = vec![Tracked {
            id: 4,
            position: Vec3::Z * z,
            mass: 1.,
        }];
        p.process_particles(&mut bodies).unwrap()
    };
    // 0.5 m above the plane is outside the default margin of 0.1 m, so the
    // first scan does not keep the body, as SetupPostProcess in C++.
    for (height, events) in [(0.5, 0), (0.05, 1)] {
        let mut p = Processor {
            trigger: EventTrigger::FlowInRectangle(FlowInRectangle::default()),
            event: ProcessEvent::Count(0),
        };
        assert_eq!(scan(&mut p, height), 0);
        let EventTrigger::FlowInRectangle(gate) = &mut p.trigger else {
            unreachable!()
        };
        gate.margin = 1.;
        assert_eq!(scan(&mut p, -0.05), events);
    }
}

// Same six cases as changing_margin in src/tests/rust/particle-factory.sh.
#[test]
fn each_scan_uses_its_own_margin() {
    for start in [
        Vec3::new(0.6, 0., 0.05),
        Vec3::new(0., -0.6, 0.05),
        Vec3::new(0., 0., 0.1),
    ] {
        for (first, second, hits) in [(0.1, 1., 0), (1., 0.1, 1)] {
            let mut gate = FlowInRectangle::default();
            gate.margin = first;
            let mut p = Processor {
                trigger: EventTrigger::FlowInRectangle(gate),
                event: ProcessEvent::Count(0),
            };
            let mut bodies = vec![Tracked {
                id: 4,
                position: start,
                mass: 1.,
            }];
            assert_eq!(p.process_particles(&mut bodies), Some(0));
            let EventTrigger::FlowInRectangle(gate) = &mut p.trigger else {
                unreachable!()
            };
            gate.margin = second;
            bodies[0].position = Vec3::new(0., 0., -0.05);
            assert_eq!(
                p.process_particles(&mut bodies),
                Some(hits),
                "{start:?} {first}"
            );
        }
    }
}

#[test]
fn random_generate_skips_only_the_own_callback() {
    let calls = Rc::new(RefCell::new(0.));
    let spheres = creators(&calls).remove(1);
    let mut rng = Random::new(2);
    let plain = spheres
        .clone()
        .random_generate(&mut rng.clone(), Frame::IDENTITY)
        .unwrap();
    assert_eq!(*calls.borrow(), 0.);
    let mut f = Families::default();
    f.add_family(spheres.shared(), 1.).unwrap();
    let mut mix = Creator::new(Kind::Families(f));
    mix.random_generate(&mut rng, Frame::IDENTITY).unwrap();
    assert_eq!(*calls.borrow(), 1.);
    assert!(plain.mass > 0. && plain.collides && plain.visible);
}

#[test]
fn invalid_input_is_refused() {
    let mut rng = Random::new(1);
    let mut hulls = ConvexHulls::default();
    assert!(hulls.set_npoints(0).is_none());
    assert!(hulls.set_npoints(MAX_HULL_POINTS + 1).is_none());
    let mut shavings = Shavings::default();
    for factor in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(shavings.set_spheres_spacing_factor(factor).is_none());
    }
    // One sphere more than the limit.
    shavings.set_length_ratio_distribution(
        Distribution::constant(1. + 0.5 * MAX_SHAVING_SPHERES as f64).unwrap(),
    );
    let mut long = Creator::new(Kind::Shavings(shavings));
    assert!(long.generate(&mut rng, Frame::IDENTITY).is_none());
    let mut thin = Spheres::default();
    thin.set_diameter_distribution(Distribution::constant(-0.1).unwrap());
    let thin = Creator::new(Kind::Spheres(thin));
    assert!(thin.clone().generate(&mut rng, Frame::IDENTITY).is_none());
    let mut empty = Creator::new(Kind::Families(Families::default()));
    assert!(empty.generate(&mut rng, Frame::IDENTITY).is_none());
    // A mixture that contains itself.
    let ring = Creator::new(Kind::Families(Families::default())).shared();
    let f = &mut *ring.borrow_mut();
    assert!(families(f).add_family(thin.shared(), -1.).is_none());
    families(f).add_family(ring.clone(), 1.).unwrap();
    assert!(f.generate(&mut rng, Frame::IDENTITY).is_none());
    families(f).reset();
    // A step without an end stops at the limit, and keeps its births.
    let mut e = Source::default();
    e.particles_per_second = 1e9;
    let mut born = Vec::new();
    assert!(e
        .emit(&mut rng, 1., MovingFrame::default(), &mut born)
        .is_none());
    assert_eq!(born.len(), MAX_BIRTHS);
    assert_eq!(e.created_particles(), born.len() as u64);
    assert!(e
        .emit(&mut rng, f64::NAN, MovingFrame::default(), &mut born)
        .is_none());
    // A refused scan changes nothing.
    let mut p = Processor::remover_box(Vec3::new(1., 1., 1.), Frame::IDENTITY, false);
    let body = |x| Tracked {
        id: 0,
        position: Vec3::X * x,
        mass: 1.,
    };
    let mut bodies = vec![body(0.), body(f64::NAN)];
    assert!(p.process_particles(&mut bodies).is_none());
    assert_eq!(bodies.len(), 2);
    assert!(Processor::default().box_lengths().is_none());
    assert_eq!(MassDistribution::default().shape(), [10, 10]);
}

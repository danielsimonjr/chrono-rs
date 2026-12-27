//! ChSystem::SetMaterialCompositionStrategy against system-composition-strategy.csv: a ball that slides on a box under NSC and
//! SMC contacts with the default laws, the larger value, the sum and the mean, 60 steps each. Tolerance 3e-12 absolute (m, rad,
//! m/s, rad/s).
use chrono_rs::{
    joints::Solver,
    math::Vec3,
    physics::{
        contact_material::{CombineLaw, CompositionLaws, CompositionStrategy},
        Body, ContactCompliance, ContactResistance, Error, HertzMaterial, Material, Nsc, Smc,
        SmcAdhesion, SmcMaterial, System,
    },
    solver::ChronoPsor,
};
use std::sync::Arc;

const TOLERANCE: f64 = 3e-12; // 3.14e-13 measured

fn surface(body: &mut Body, second: bool) {
    // C++ holds the coefficients in single precision.
    let pick = |a: f32, b: f32| f64::from(if second { b } else { a });
    body.material = Material {
        friction: Some(pick(0.3, 0.1)),
        restitution: Some(pick(0.4, 0.2)),
        ..Default::default()
    };
    body.resistance = ContactResistance {
        rolling: pick(0.01, 0.02),
        spinning: pick(0.03, 0.004),
    };
    body.compliance = ContactCompliance {
        normal: pick(3e-5, 1e-5),
        tangential: pick(1e-6, 4e-6),
        damping: pick(0.05, 0.02),
        ..Default::default()
    };
    body.cohesion_impulse = pick(0.002, 0.001);
    body.smc_material = SmcMaterial {
        kn: pick(1e4, 3e4),
        kt: pick(2e4, 1e4),
        gn: pick(90., 40.),
        gt: pick(20., 50.),
        adhesion: pick(1., 3.),
        adhesion_dmt: pick(9., 5.),
    };
    body.hertz_material = HertzMaterial {
        young: pick(5e5, 2e5),
        poisson: pick(0.2, 0.3),
    };
}

fn scene(kind: usize) -> System {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    if kind == 0 {
        assert!(world.set_nsc(Some(Nsc {
            bounce_threshold: 10.,
            ..Default::default()
        })));
        world.joint_solver = Solver::ChronoPsor;
        assert!(world.set_chrono_psor_settings(ChronoPsor {
            max_iterations: 50,
            tolerance: 0.,
            ..Default::default()
        }));
    } else {
        assert!(world.set_smc(Some(Smc {
            use_material_properties: kind == 2,
            adhesion: if kind == 1 {
                SmcAdhesion::Dmt
            } else {
                SmcAdhesion::Constant
            },
            ..Default::default()
        })));
    }
    let mut ball = Body::new(2., Vec3::new(0., 0., 0.499)).unwrap();
    ball.radius = 0.5;
    ball.inertia = Vec3::new(0.2, 0.2, 0.2);
    ball.velocity = Vec3::new(1., 0.3, -1.);
    ball.angular_velocity = Vec3::new(0.5, 1., 3.);
    surface(&mut ball, false);
    world.add_body(ball);
    let mut floor = Body::cuboid(4e5, Vec3::new(0., 0., -0.5), Vec3::new(20., 20., 1.)).unwrap();
    floor.fixed = true;
    surface(&mut floor, true);
    world.add_body(floor);
    world
}

fn strategy(laws: usize) -> Option<Arc<dyn CompositionStrategy + Send + Sync>> {
    let law = match laws {
        0 => return None,
        1 => CombineLaw::Max,
        2 => CombineLaw::Sum,
        _ => CombineLaw::Mean,
    };
    Some(Arc::new(CompositionLaws([law; 8])))
}

fn state(world: &System) -> [f64; 13] {
    let b = &world.bodies()[0];
    let (p, q, v) = (b.position, b.orientation, b.velocity);
    let w = q.conjugate().rotate(b.angular_velocity);
    [
        p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
    ]
}

#[test]
fn laws_of_each_scene_match_chrono() {
    let rows: Vec<Vec<f64>> = include_str!("system-composition-strategy.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 732);
    let mut largest = [0_f64; 3];
    let mut ends = Vec::new();
    for rows in rows.chunks(61) {
        let [kind, laws] = [rows[0][0], rows[0][1]].map(|v| v as usize);
        let mut world = scene(kind);
        world.set_material_composition_strategy(strategy(laws));
        for row in &rows[..60] {
            world.step(1e-3).unwrap();
            for (own, cpp) in state(&world).iter().zip(&row[3..]) {
                largest[kind] = largest[kind].max((own - cpp).abs());
            }
        }
        ends.push(state(&world));
        let s = world.material_composition_strategy();
        let own = [
            s.combine_friction(2., 3.),
            s.combine_cohesion(2., 3.),
            s.combine_restitution(2., 3.),
            s.combine_damping(2., 3.),
            s.combine_compliance(2., 3.),
            s.combine_adhesion_multiplier(2., 3.),
            s.combine_stiffness_coefficient(2., 3.),
            s.combine_damping_coefficient(2., 3.),
        ];
        assert_eq!(own.map(f64::from).as_slice(), &rows[60][3..]);
    }
    println!("composition strategy: largest errors {largest:?}");
    assert!(largest.iter().all(|e| *e <= TOLERANCE));
    // Every set of laws moves the ball in its own way.
    for ends in ends.chunks(4) {
        for (i, a) in ends.iter().enumerate() {
            let gap = |b: &[f64; 13]| {
                a.iter()
                    .zip(b)
                    .map(|(x, y)| (x - y).abs())
                    .fold(0., f64::max)
            };
            assert!(ends[i + 1..].iter().all(|b| gap(b) > 1e-4));
        }
    }
}

// The explicit default laws give the step without a strategy, and None takes a strategy away.
#[test]
fn default_laws_are_those_without_a_strategy() {
    for kind in 0..3 {
        let mut plain = scene(kind);
        let mut own = scene(kind);
        own.set_material_composition_strategy(Some(Arc::new(CompositionLaws::default())));
        let mut back = scene(kind);
        back.set_material_composition_strategy(strategy(2));
        back.set_material_composition_strategy(None);
        for _ in 0..40 {
            for world in [&mut plain, &mut own, &mut back] {
                world.step(1e-3).unwrap();
            }
            if kind == 0 {
                // Without a strategy an NSC step adds the compliances of the bodies in double precision.
                for (a, b) in state(&plain).iter().zip(state(&own)) {
                    assert!((a - b).abs() <= TOLERANCE, "{a} {b}");
                }
            } else {
                assert_eq!(state(&plain), state(&own));
            }
            assert_eq!(state(&plain), state(&back));
        }
    }
}

struct Negative;
impl CompositionStrategy for Negative {
    fn combine_friction(&self, _: f32, _: f32) -> f32 {
        -1.
    }
}

#[test]
fn invalid_result_of_a_law_refuses_the_step() {
    for kind in [0, 1] {
        let mut world = scene(kind);
        world.set_material_composition_strategy(Some(Arc::new(Negative)));
        let before = state(&world);
        assert_eq!(world.step(1e-3), Err(Error::InvalidBody));
        assert_eq!((state(&world), world.time()), (before, 0.));
        // A clone shares the strategy; Clear keeps it, as ChSystem::Clear does.
        assert!(world.clone().step(1e-3).is_err());
        // So does an empty copy, which the copy constructor of ChSystem leaves without a strategy.
        let copy = world.empty_copy().unwrap();
        let law = copy.material_composition_strategy();
        assert_eq!(law.combine_friction(1., 1.), -1.);
        world.clear();
        assert_eq!(
            world
                .material_composition_strategy()
                .combine_friction(1., 1.),
            -1.
        );
        world.set_material_composition_strategy(None);
        assert_eq!(
            world
                .material_composition_strategy()
                .combine_friction(1., 2.),
            1.
        );
    }
}

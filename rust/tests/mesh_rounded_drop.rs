//! Set CHRONO_ROUNDED_TRACE to save the full replay. Each native.csv row
//! contains post-step motion and the ordered pre-step contact witnesses.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, ContactCompliance, ContactResistance, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};
use std::{
    fs::File,
    io::{self, BufWriter, Write},
};

const DT: f64 = 1. / 256.;
const SWEEP: f64 = 1. / 32.;
const OVERLAP: f64 = 1. / 1024.;

fn floor(mobile: bool) -> Body {
    let corner = Vec3::X + Vec3::Y;
    let surface = TriangleMesh::new(
        vec![Vec3::ZERO, Vec3::X, Vec3::Y, corner, 0.5 * corner],
        vec![[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]],
    )
    .unwrap();
    let mut body = Body::new(if mobile { 2. } else { 1. }, Vec3::ZERO).unwrap();
    // mesh-rounded-drop.sh uses no envelope unless the case sets one.
    body.collision_envelope = 0.;
    body.mesh = Some(CollisionMesh::new(surface).unwrap());
    body.mesh_sweep_radius = SWEEP;
    body.fixed = !mobile;
    body.inertia = Vec3::new(1., 1., 1.);
    body
}

fn probe(kind: &str, upper: bool) -> (Body, f64) {
    let (radius, segment) = if upper { (0.1875, 0.5) } else { (0.125, 0.375) };
    let (mut body, half) = match kind {
        "sphere" => {
            let mut body = Body::new(2., Vec3::ZERO).unwrap();
            // mesh-rounded-drop.sh uses no envelope unless the case sets one.
            body.collision_envelope = 0.;
            body.radius = radius;
            (body, radius)
        }
        "capsule" => {
            let mut body = Body::capsule(2., Vec3::ZERO, radius, segment).unwrap();
            // mesh-rounded-drop.sh uses no envelope unless the case sets one.
            body.collision_envelope = 0.;
            (body, radius + segment / 2.)
        }
        "box" => {
            let mut body = Body::cuboid(2., Vec3::ZERO, Vec3::new(0.5, 0.375, 0.5)).unwrap();
            // mesh-rounded-drop.sh uses no envelope unless the case sets one.
            body.collision_envelope = 0.;
            body.mesh_box_margin = 1. / 128.;
            (body, 0.25)
        }
        "cylinder" => {
            let mut body = Body::cylinder(2., Vec3::ZERO, 0.25, 0.5).unwrap();
            // mesh-rounded-drop.sh uses no envelope unless the case sets one.
            body.collision_envelope = 0.;
            body.mesh_cylinder_margin = 1. / 128.;
            (body, 0.25)
        }
        _ => unreachable!(),
    };
    body.inertia = Vec3::new(1., 1., 1.);
    (body, half)
}

#[derive(Clone, Copy, PartialEq)]
enum Mode {
    None,
    Both,
    FloorOnly,
    CompliantBoth,
    Cohesive,
    Mobile,
    Filtered,
}

fn run(out: &mut impl Write, fixture: &str, mode: Mode) -> io::Result<()> {
    let mut fields = fixture.split(',');
    let pair = fields.next().unwrap();
    let friction: f64 = fields.next().unwrap().parse().unwrap();
    let variant: usize = fields.next().unwrap().parse().unwrap();
    let mut schedule = fields.next().unwrap().split_whitespace();
    let mut final_state = fields.map(|v| v.parse::<f64>().unwrap());
    let gravity = Vec3::new(0., 0., -9.81);
    let mut world = System::new(gravity);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction,
        recovery: 1.,
        max_recovery_speed: 8.,
        restitution: 0.,
        ..Nsc::default()
    })));
    let (first, second) = pair.split_once('-').unwrap();
    let (mut a, ha) = probe(first, false);
    let (mut b, hb) = probe(second, true);
    a.position = Vec3::new(0.5, 0.5, ha + SWEEP - OVERLAP);
    a.velocity = Vec3::new(0.125, 0., -0.375);
    b.position = a.position + Vec3::Z * (ha + hb - OVERLAP);
    b.velocity = Vec3::new(0., 0., -0.75);
    let mobile = matches!(mode, Mode::Mobile | Mode::Filtered);
    let mut ground = floor(mobile);
    ground.family = 0;
    ground.mask = 0x7fff;
    if mode == Mode::Filtered {
        a.position.x = 0.375;
        b.position = Vec3::new(0.625, 0.5, hb + SWEEP - OVERLAP);
        for probe in [&mut a, &mut b] {
            probe.family = 1;
            probe.mask = 0x7ffd;
        }
    } else {
        a.mask = 0x7fff;
        b.mask = 0x7fff;
    }
    let mut bodies = [ground, a, b];
    let resistance = ContactResistance {
        rolling: 1. / 128.,
        spinning: 1. / 256.,
    };
    if mode == Mode::Cohesive {
        for body in &mut bodies {
            body.cohesion_impulse = 1. / 256.;
        }
    } else if mode != Mode::None {
        bodies[0].resistance = resistance;
        bodies[1].resistance = resistance;
        if mobile || matches!(mode, Mode::Both | Mode::CompliantBoth) {
            bodies[2].resistance = resistance;
        }
    }
    if mode == Mode::CompliantBoth {
        for body in &mut bodies {
            body.compliance = ContactCompliance {
                normal: 1. / 32768.,
                tangential: 1. / 65536.,
                rolling: 1. / 131072.,
                spinning: 1. / 262144.,
                damping: 1. / 64.,
            };
        }
    }
    if variant >= 6 {
        bodies[0].collision_envelope = 1. / 512.;
        bodies[1].collision_envelope = 1. / 256.;
        bodies[2].collision_envelope = 1. / 256.;
    }
    // The fixture identifies layers independently of Bullet insertion order.
    // Keep both mappings since 120 and 201 are not self-inverse.
    let layers = [
        [0, 1, 2],
        [2, 1, 0],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
    ][variant % 6];
    let mut bodies = bodies.map(Some);
    let mut by_layer = [0; 3];
    for layer in layers {
        by_layer[layer] = world.add_body(bodies[layer].take().unwrap());
    }
    // Trace the two probes first, then the floor if it is free to move.
    let ids = [by_layer[1], by_layer[2], by_layer[0]];
    let moving = if mobile { &ids[..] } else { &ids[..2] };
    let mut replay = world.clone();
    for step in 0..128 {
        let before = ids.map(|id| world.body(id).unwrap().velocity);
        let hits = world.contacts().unwrap().to_vec();
        world.step(DT).unwrap();
        replay.step(DT).unwrap();
        let saved = world.checkpoint().unwrap();
        assert!(
            saved == replay.checkpoint().unwrap(),
            "{pair} mu={friction} variant={variant} step={step}"
        );
        if matches!(step + 1, 1 | 32 | 64 | 96) {
            replay = System::from_checkpoint(&saved).unwrap();
            assert!(replay.checkpoint().unwrap() == saved);
        }

        write!(out, "{pair},{friction},{variant},{step}")?;
        let xyz = |v: Vec3| [v.x, v.y, v.z];
        for &id in moving {
            let body = world.body(id).unwrap();
            let q = body.orientation;
            for (component, value) in xyz(body.position)
                .into_iter()
                .chain([q.w, q.x, q.y, q.z])
                .chain(xyz(body.velocity))
                .chain(xyz(body.angular_velocity))
                .enumerate()
            {
                if step == 127 {
                    let expected = final_state.next().unwrap();
                    if (3..7).contains(&component) {
                        // Chrono exports its unnormalized quaternion.
                        assert!((value - expected).abs() < 1e-14, "{pair} orientation");
                    } else {
                        assert_eq!(value, expected, "{pair} body {id} component {component}");
                    }
                }
                write!(out, ",{value}")?;
            }
        }
        for (&id, velocity) in moving.iter().zip(before) {
            let impulse = DT * world.contact_load(id).unwrap().force;
            let change = 2. * (world.body(id).unwrap().velocity - velocity - DT * gravity);
            assert!((impulse - change).norm() < 1e-9);
            for value in xyz(impulse) {
                write!(out, ",{value}")?;
            }
        }
        let iterations = world.contact_solve_stats().map_or(0, |s| s.iterations);
        let mut record = format!("{iterations}:");
        write!(out, ",{},{}", hits.len(), iterations)?;
        for hit in hits {
            let (i, j) = (layers[hit.a], layers[hit.b]);
            let pair_ids = (i.min(j), i.max(j));
            record.push(match pair_ids {
                (0, 1) => '0',
                (0, 2) if mode == Mode::Filtered => '1',
                (1, 2) if mode != Mode::Filtered => '1',
                _ => panic!("{pair} unexpected contact {pair_ids:?} at step {step}"),
            });
            let c = hit.contact;
            // Chrono's reported contact plane normalizes the collision normal.
            let normal = c.normal * c.normal.norm_squared().sqrt().recip();
            let witnesses = if i < j {
                [c.point_a, c.point_b, normal]
            } else {
                [c.point_b, c.point_a, -normal]
            };
            write!(out, ",{},{},{}", i.min(j), i.max(j), c.depth)?;
            for value in witnesses.into_iter().flat_map(xyz) {
                write!(out, ",{value}")?;
            }
        }
        assert_eq!(
            record,
            schedule.next().unwrap(),
            "{pair} mu={friction} variant={variant} step={step}"
        );
        writeln!(out)?;
    }
    assert!(schedule.next().is_none() && final_state.next().is_none());
    Ok(())
}

fn replay(fixtures: &str, mode: Mode, trace: &str) -> io::Result<()> {
    let sink: Box<dyn Write> = match std::env::var_os(trace) {
        Some(path) => Box::new(File::create(path)?),
        None => Box::new(io::sink()),
    };
    let mut out = BufWriter::new(sink);
    let mut rows = fixtures.lines();
    let variants = if mode == Mode::Filtered { 12 } else { 2 };
    for pair in [
        "sphere-box",
        "sphere-cylinder",
        "capsule-cylinder",
        "sphere-sphere",
        "sphere-capsule",
        "capsule-capsule",
        "capsule-box",
    ] {
        for friction in [0., 0.5] {
            for variant in 0..variants {
                let key = format!("{pair},{friction},{variant},");
                let row = rows.next().expect("missing scenario");
                assert!(row.starts_with(&key), "expected {key}");
                run(&mut out, row, mode)?;
            }
        }
    }
    assert!(rows.next().is_none(), "unexpected scenario");
    out.flush()
}

#[test]
fn rounded_stacks_match_chrono_and_restart() -> io::Result<()> {
    replay(
        include_str!("mesh-rounded-drop.csv"),
        Mode::None,
        "CHRONO_ROUNDED_TRACE",
    )
}

#[test]
fn resistance_at_both_interfaces() -> io::Result<()> {
    replay(
        include_str!("mesh-rounded-drop-resistance.csv"),
        Mode::Both,
        "CHRONO_RESISTANCE_TRACE",
    )
}

#[test]
fn sliding_before_rolling_in_mixed_stacks() -> io::Result<()> {
    replay(
        include_str!("mesh-rounded-drop-mixed-resistance.csv"),
        Mode::FloorOnly,
        "CHRONO_MIXED_TRACE",
    )
}

#[test]
fn compliance_and_resistance_at_both_interfaces() -> io::Result<()> {
    replay(
        include_str!("mesh-rounded-drop-compliant.csv"),
        Mode::CompliantBoth,
        "CHRONO_COMPLIANT_TRACE",
    )
}

#[test]
fn cohesion_at_both_interfaces() -> io::Result<()> {
    replay(
        include_str!("mesh-rounded-drop-cohesive.csv"),
        Mode::Cohesive,
        "CHRONO_COHESIVE_TRACE",
    )
}

#[test]
fn rounded_stacks_on_mobile_mesh() -> io::Result<()> {
    replay(
        include_str!("mesh-rounded-drop-mobile.csv"),
        Mode::Mobile,
        "CHRONO_MOBILE_TRACE",
    )
}

#[test]
fn filtered_probes_on_mobile_mesh() -> io::Result<()> {
    replay(
        include_str!("mesh-rounded-drop-filtered.csv"),
        Mode::Filtered,
        "CHRONO_FILTERED_TRACE",
    )
}

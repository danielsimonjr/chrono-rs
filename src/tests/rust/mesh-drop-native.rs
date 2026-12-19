// Run beside drop.csv with the same optional mode as mesh-drop.sh.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};
use std::{
    fs::File,
    io::{BufWriter, Write},
};

fn mesh_body(points: Vec<Vec3>, faces: Vec<[usize; 3]>, fixed: bool) -> Body {
    let mesh = TriangleMesh::new(points, faces).unwrap();
    let mut body = Body::new(if fixed { 1. } else { 2. }, Vec3::ZERO).unwrap();
    body.fixed = fixed;
    body.mesh = Some(CollisionMesh::new(mesh).unwrap());
    body.mesh_sweep_radius = 1. / 32.;
    body
}

#[derive(Clone, Copy, PartialEq)]
enum Upper {
    Standard,
    Wide,
    Offset,
    Raised,
}

#[derive(Clone, Copy, PartialEq)]
enum Scene {
    Single,
    FixedAppend,
    FanStack {
        plate: bool,
        crossing: bool,
        spin: bool,
    },
    Interleaved {
        spin: bool,
    },
    Trio {
        floor: bool,
        append: bool,
        late: bool,
        spin: bool,
    },
    Stack {
        append: bool,
        gravity: bool,
        spin: bool,
        mixed: bool,
        late: bool,
    },
    Plates {
        offset: bool,
        spin: bool,
    },
    Impact {
        edge: bool,
        spin: bool,
    },
    Dual {
        split: bool,
        append: bool,
        late: bool,
    },
    Seam,
    SplitFloor {
        upper: Upper,
        reversed: bool,
    },
    Fan,
    FanBodies {
        crossing: bool,
        reversed: bool,
    },
    OffsetFan,
    Crossing,
    PlateCrossing,
    EdgeCrossing,
    YawCrossing(f64),
    EdgeEnvelope,
    BareFloor,
    BarePlate,
    BareEnvelope,
    BareCrossing,
    DoubleFan,
    TiltedFan,
    Square,
    Tilt,
}

impl Scene {
    fn split_floor(mode: &str) -> Option<Self> {
        let (shape, order) = mode.strip_prefix("--")?.split_once('-')?;
        let upper = match shape {
            "split" => Upper::Standard,
            "wide" => Upper::Wide,
            "offset" => Upper::Offset,
            "raised" => Upper::Raised,
            _ => return None,
        };
        let reversed = match order {
            "floor" => false,
            "reversed" => true,
            _ => return None,
        };
        Some(Self::SplitFloor { upper, reversed })
    }

    /// Narrow strip variants (floor sweep, plate sweep, shared envelope).
    fn edge_parameters(self) -> Option<(f64, f64, f64)> {
        const SWEEP: f64 = 1. / 32.;
        const ENVELOPE: f64 = 1. / 128.;
        match self {
            Self::EdgeCrossing | Self::YawCrossing(_) => Some((SWEEP, SWEEP, 0.)),
            Self::EdgeEnvelope => Some((SWEEP, SWEEP, ENVELOPE)),
            Self::BareFloor => Some((0., SWEEP, 0.)),
            Self::BarePlate => Some((SWEEP, 0., 0.)),
            Self::BareEnvelope => Some((0., 0., ENVELOPE)),
            Self::BareCrossing => Some((0., 0., 0.)),
            _ => None,
        }
    }
}

fn roundtrip(world: &mut System, tag: &[u8; 4]) {
    let saved = world.checkpoint().unwrap();
    assert!(saved.windows(4).any(|bytes| bytes == tag));
    *world = System::from_checkpoint(&saved).unwrap();
    assert_eq!(world.checkpoint().unwrap(), saved);
}

fn run(out: &mut impl Write, friction: f64, reverse: bool, scene: Scene) -> std::io::Result<()> {
    let fixed_append = scene == Scene::FixedAppend;
    let append = matches!(
        scene,
        Scene::FixedAppend
            | Scene::Dual { append: true, .. }
            | Scene::Trio { append: true, .. }
            | Scene::Stack { append: true, .. }
    );
    let dual = matches!(scene, Scene::Dual { .. });
    let late = matches!(scene, Scene::Dual { late: true, .. });
    let plate_stack = matches!(scene, Scene::FanStack { plate: true, .. });
    let fan_stack = matches!(scene, Scene::FanStack { .. });
    let fan_crossing = matches!(scene, Scene::FanStack { crossing: true, .. });
    let interleaved = matches!(scene, Scene::Interleaved { .. });
    let scene = match scene {
        Scene::FanStack { spin, .. } => Scene::Stack {
            append: false,
            gravity: true,
            late: false,
            mixed: true,
            spin,
        },
        Scene::Interleaved { spin } => Scene::Stack {
            append: false,
            gravity: true,
            late: true,
            mixed: true,
            spin,
        },
        Scene::FixedAppend | Scene::Dual { split: true, .. } => Scene::SplitFloor {
            upper: Upper::Standard,
            reversed: false,
        },
        Scene::Dual { split: false, .. } => Scene::Single,
        other => other,
    };
    let impact = matches!(scene, Scene::Impact { .. } | Scene::Plates { .. });
    let trio = matches!(scene, Scene::Trio { .. });
    let mixed = matches!(scene, Scene::Stack { mixed: true, .. });
    let stack = trio || matches!(scene, Scene::Stack { .. });
    let seam = scene != Scene::Single && !impact && !stack;
    let double_fan = matches!(scene, Scene::DoubleFan | Scene::TiltedFan);
    let edge_crossing = scene.edge_parameters().is_some();
    let plate_crossing = double_fan || edge_crossing || scene == Scene::PlateCrossing;
    let crossing = plate_crossing
        || matches!(
            scene,
            Scene::Crossing | Scene::FanBodies { crossing: true, .. }
        );
    let gravity = if impact
        || matches!(
            scene,
            Scene::Stack { gravity: false, .. } | Scene::Trio { floor: false, .. }
        ) {
        Vec3::ZERO
    } else {
        -9.81 * Vec3::Z
    };
    let mut world = System::new(gravity);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 8.,
        ..Nsc::default()
    })));
    // In the impact fixtures the lower mesh is also dynamic.
    let mut floor = if let Scene::Impact { edge, .. } = scene {
        let points = if edge {
            vec![
                Vec3::new(-0.25, 0.125, 0.),
                -0.25 * Vec3::Y,
                Vec3::new(0.25, 0.125, 0.),
            ]
        } else {
            vec![
                Vec3::new(-0.5, -0.25, 0.),
                Vec3::new(0.5, -0.25, 0.),
                0.5 * Vec3::Y,
            ]
        };
        mesh_body(points, vec![[0, 1, 2]], false)
    } else if matches!(scene, Scene::Plates { .. }) {
        mesh_body(
            vec![
                Vec3::new(-0.5, -0.25, 0.),
                Vec3::new(0.5, -0.25, 0.),
                Vec3::new(-0.5, 0.25, 0.),
                Vec3::new(0.5, 0.25, 0.),
            ],
            vec![[0, 1, 2], [1, 3, 2]],
            false,
        )
    } else if mixed {
        let mut points = if interleaved {
            vec![
                -2. * Vec3::X,
                Vec3::new(1.5, -2., 0.),
                Vec3::new(1.5, 2., 0.),
                2. * Vec3::X,
            ]
        } else {
            vec![
                Vec3::new(-1.25, -0.625, 0.),
                Vec3::new(1.25, -0.625, 0.),
                Vec3::new(-1.25, 0.625, 0.),
                Vec3::new(1.25, 0.625, 0.),
            ]
        };
        let faces = if fan_stack {
            points.push(Vec3::ZERO);
            vec![[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]]
        } else {
            vec![[0, 1, 2], [1, 3, 2]]
        };
        mesh_body(points, faces, true)
    } else if stack {
        mesh_body(
            vec![Vec3::new(-1., -0.5, 0.), Vec3::new(1., -0.5, 0.), Vec3::Y],
            vec![[0, 1, 2]],
            !trio,
        )
    } else if edge_crossing {
        // Yaw cases align the strip edges with the unrotated plate.
        let half = if matches!(scene, Scene::YawCrossing(_)) {
            0.125
        } else {
            0.0625
        };
        let lower = (1. - half) * Vec3::Y;
        let upper = (1. + half) * Vec3::Y;
        let width = 2. * Vec3::X;
        mesh_body(
            vec![lower, lower + width, upper, upper + width],
            vec![[0, 1, 2], [1, 3, 2]],
            true,
        )
    } else if crossing
        || matches!(
            scene,
            Scene::Fan | Scene::OffsetFan | Scene::FanBodies { .. }
        )
    {
        let (x, y) = (2. * Vec3::X, 2. * Vec3::Y);
        let mut center = Vec3::new(1., 1., 0.);
        let mut faces = vec![[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]];
        if scene == Scene::OffsetFan {
            center.x = 1.015625;
            faces.swap(2, 3);
        }
        mesh_body(vec![Vec3::ZERO, x, y, x + y, center], faces, true)
    } else if seam {
        let (x, y) = (2. * Vec3::X, 2. * Vec3::Y);
        let mut faces = vec![[0, 1, 2]];
        if !matches!(scene, Scene::SplitFloor { .. }) {
            faces.push([1, 3, 2]);
        }
        mesh_body(vec![Vec3::ZERO, x, y, x + y], faces, true)
    } else {
        mesh_body(
            vec![Vec3::ZERO, 4. * Vec3::X, 4. * Vec3::Y],
            vec![[0, 1, 2]],
            true,
        )
    };
    let mut moving =
        if plate_crossing || matches!(scene, Scene::Square | Scene::Tilt | Scene::Plates { .. }) {
            let mut vertices = vec![
                Vec3::new(-0.25, -0.125, 0.),
                Vec3::new(-0.25, 0.125, 0.),
                Vec3::new(0.25, 0.125, 0.),
                Vec3::new(0.25, -0.125, 0.),
            ];
            let faces = if double_fan {
                vertices.push(Vec3::ZERO);
                vec![[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]]
            } else {
                vec![[0, 1, 2], [0, 2, 3]]
            };
            mesh_body(vertices, faces, false)
        } else {
            mesh_body(
                vec![
                    Vec3::new(-0.25, -0.125, 0.),
                    0.25 * Vec3::Y,
                    Vec3::new(0.25, -0.125, 0.),
                ],
                vec![[0, 1, 2]],
                false,
            )
        };
    moving.position = if crossing {
        Vec3::new(0.5, 1., 0.125)
    } else if seam {
        Vec3::new(0.875, 1., 0.125)
    } else {
        Vec3::new(0.75, 0.75, 0.125)
    };
    if let Scene::YawCrossing(yaw) = scene {
        moving.orientation = Quat::from_axis_angle(Vec3::Z, yaw);
    } else if scene == Scene::Tilt {
        moving.orientation = Quat::from_axis_angle(Vec3::Y, 0.08);
    } else if scene == Scene::TiltedFan {
        moving.orientation =
            Quat::from_axis_angle(Vec3::Y, 0.08) * Quat::from_axis_angle(Vec3::X, 0.12);
    }
    if fixed_append {
        moving.position.z = 1. / 16.;
    }
    moving.velocity = if crossing { Vec3::X } else { 0.25 * Vec3::X };
    if let Scene::Impact { spin, .. } | Scene::Plates { spin, .. } = scene {
        for (body, sign) in [(&mut floor, 1.), (&mut moving, -1.)] {
            body.position = (-sign / 16.) * Vec3::Z;
            body.velocity = (sign * 0.375) * Vec3::Z;
            if spin {
                body.angular_velocity = (sign * 0.5) * Vec3::Z;
            }
        }
        if matches!(scene, Scene::Plates { offset: true, .. }) {
            moving.position.x = 0.125;
        }
    }
    if let Some((floor_sweep, plate_sweep, envelope)) = scene.edge_parameters() {
        floor.mesh_sweep_radius = floor_sweep;
        moving.mesh_sweep_radius = plate_sweep;
        floor.collision_envelope = envelope;
        moving.collision_envelope = envelope;
    }
    // The selected floor order stays fixed when the moving body changes sides.
    let mut floors = if let Scene::FanBodies { reversed, .. } = scene {
        let mesh = floor.mesh.as_ref().unwrap();
        let mut bodies: Vec<_> = mesh
            .faces()
            .iter()
            .map(|face| {
                let points = face.map(|i| mesh.vertices()[i]);
                mesh_body(points.to_vec(), vec![[0, 1, 2]], true)
            })
            .collect();
        if reversed {
            bodies.reverse();
        }
        bodies
    } else {
        vec![floor]
    };
    if let Scene::SplitFloor { upper, reversed } = scene {
        let z = if upper == Upper::Raised { 1. / 64. } else { 0. };
        let corner = match upper {
            Upper::Wide => Vec3::new(3., 2.5, z),
            Upper::Offset => Vec3::new(2.25, 2., z),
            Upper::Standard | Upper::Raised => Vec3::new(2., 2., z),
        };
        let vertices = vec![Vec3::new(2., 0., z), corner, Vec3::new(0., 2., z)];
        floors.push(mesh_body(vertices, vec![[0, 1, 2]], true));
        if reversed {
            floors.reverse();
        }
    }
    let mut movers = if let Scene::Stack { spin, .. } | Scene::Trio { spin, .. } = scene {
        let mut middle = if plate_stack {
            mesh_body(
                vec![
                    Vec3::new(-0.5, -0.25, 0.),
                    Vec3::new(-0.5, 0.25, 0.),
                    Vec3::new(0.5, 0.25, 0.),
                    Vec3::new(0.5, -0.25, 0.),
                ],
                vec![[0, 2, 1], [0, 3, 2]],
                false,
            )
        } else {
            mesh_body(
                vec![
                    Vec3::new(-0.5, -0.25, 0.),
                    Vec3::new(0.5, -0.25, 0.),
                    0.5 * Vec3::Y,
                ],
                vec![[0, 1, 2]],
                false,
            )
        };
        for (body, level) in [(&mut middle, 1.), (&mut moving, 2.)] {
            body.position = (level * 0.09375) * Vec3::Z;
            body.velocity = (-level * 0.375) * Vec3::Z;
            if fan_crossing {
                body.position.x = -0.6875;
                body.velocity.x = 1.375;
            } else if interleaved {
                body.velocity.x = 5.;
            }
        }
        if spin {
            middle.angular_velocity = 0.5 * Vec3::Z;
            moving.angular_velocity = -0.5 * Vec3::Z;
        }
        if matches!(scene, Scene::Stack { late: true, .. }) {
            moving.position.z = 0.5;
        }
        if let Scene::Trio { floor, late, .. } = scene {
            // The stack base becomes free. The floor case adds a wider fixed support.
            let lower = floors.pop().unwrap();
            if late {
                moving.position.z += 1. / 32.;
            }
            if floor {
                let mut support = mesh_body(
                    vec![
                        Vec3::new(-2., -1., 0.),
                        Vec3::new(2., -1., 0.),
                        2. * Vec3::Y,
                    ],
                    vec![[0, 1, 2]],
                    true,
                );
                support.position = -0.09375 * Vec3::Z;
                floors.push(support);
            }
            vec![lower, middle, moving]
        } else {
            vec![middle, moving]
        }
    } else if dual {
        moving.position = Vec3::new(0.5, 1.375, 0.125);
        let mut other = moving.clone();
        other.position = Vec3::new(1.25, 0.625, if late { 0.15625 } else { 0.125 });
        vec![moving, other]
    } else {
        vec![moving]
    };
    // Each adjacent pair can allocate one manifold per pair of mesh faces.
    let face_counts: Vec<_> = floors
        .iter()
        .chain(&movers)
        .map(|body| body.mesh.as_ref().unwrap().faces().len())
        .collect();
    let stack_manifolds: usize = face_counts.windows(2).map(|n| n[0] * n[1]).sum();
    let add = |world: &mut System, bodies: Vec<Body>| {
        bodies
            .into_iter()
            .map(|b| world.add_body(b))
            .collect::<Vec<_>>()
    };
    // Reverse only the initial stack. The pending mover always joins last.
    let pending = if append { movers.pop() } else { None };
    if stack && reverse {
        movers.reverse();
    }
    if fixed_append && reverse {
        floors.reverse();
    }
    let (mut mover_ids, mut ground) = if reverse {
        (add(&mut world, movers), add(&mut world, floors))
    } else {
        let ground = add(&mut world, floors);
        (add(&mut world, movers), ground)
    };
    if stack && reverse {
        mover_ids.reverse();
    }
    if fixed_append && reverse {
        ground.reverse();
    }
    if let Some(body) = pending {
        if fixed_append {
            world.step(1. / 256.).unwrap();
            roundtrip(&mut world, b"MT02");
        } else {
            for _ in 0..32 {
                world.step(1. / 256.).unwrap();
            }
        }
        mover_ids.push(world.add_body(body));
        // The new leaf joins the existing tree on the next step.
        roundtrip(&mut world, b"MT03");
    }
    let levels = [ground.as_slice(), mover_ids.as_slice()].concat();
    // State rows and witnesses both use lower then upper order in impacts.
    let ids = if impact {
        vec![ground[0], mover_ids[0]]
    } else {
        mover_ids.clone()
    };
    let mut touched = false;
    for step in 0..256 {
        let restart = match scene {
            _ if fixed_append => step == 100,
            _ if fan_stack => matches!(step, 10 | 14 | 100),
            _ if interleaved => matches!(step, 45 | 50 | 54 | 100),
            Scene::Trio { .. } => matches!(step, 10 | 45 | 125),
            Scene::Stack { late: true, .. } => matches!(step, 10 | 45 | 100),
            Scene::Stack { .. } => matches!(step, 10 | 22 | 100),
            _ if impact => matches!(step, 22 | 23 | 100),
            _ if dual => matches!(step, 24 | 100),
            Scene::FanBodies { crossing, .. } => {
                step == 100 || step == if crossing { 12 } else { 24 }
            }
            Scene::SplitFloor {
                upper: Upper::Offset,
                ..
            } => step == 248,
            _ => false,
        };
        if restart {
            world = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        }
        let hits = world.contacts().unwrap().to_vec();
        touched |= !hits.is_empty();
        let before: Vec<_> = ids
            .iter()
            .map(|&id| world.body(id).unwrap().velocity)
            .collect();
        let dt = 1. / 256.;
        world.step(dt).unwrap();
        let vector = |v: Vec3| [v.x, v.y, v.z];
        let mut row = vec![friction, f64::from(reverse), step as f64];
        for (&id, v) in ids.iter().zip(before) {
            let body = world.body(id).unwrap();
            let q = body.orientation;
            row.extend(vector(body.position));
            row.extend([q.w, q.x, q.y, q.z]);
            row.extend(vector(body.velocity));
            row.extend(vector(body.angular_velocity));
            let momentum = 2. * (body.velocity - v - dt * gravity);
            let impulse = dt * world.contact_load(id).unwrap().force;
            assert!((momentum - impulse).norm() < 1e-9);
        }
        if impact {
            let total = world.body(ids[0]).unwrap().velocity + world.body(ids[1]).unwrap().velocity;
            assert!(total.norm() < 1e-10);
        }
        if stack {
            assert!(hits.len() <= 4 * stack_manifolds);
            if trio && ground.is_empty() {
                let sum = ids.iter().fold(Vec3::ZERO, |sum, &id| {
                    sum + world.body(id).unwrap().velocity
                });
                assert!((sum + 1.125 * Vec3::Z).norm() < 1e-10);
            }
            let total = levels.iter().fold(Vec3::ZERO, |sum, &id| {
                sum + dt * world.contact_load(id).unwrap().force
            });
            assert!(total.norm() < 1e-9);
        }
        row.push(hits.len() as f64);
        row.push(
            world
                .contact_solve_stats()
                .map_or(0., |s| s.iterations as f64),
        );
        for hit in hits {
            let c = hit.contact;
            // Chrono reports plane.GetAxisX(). SetFromAxisX normalizes the
            // collision normal again by multiplying by the reciprocal length.
            let axis = c.normal * c.normal.norm_squared().sqrt().recip();
            let on_b = if stack || impact {
                let level = |id| levels.iter().position(|&body| body == id).unwrap();
                let (a, b) = (level(hit.a), level(hit.b));
                assert_eq!(a.abs_diff(b), 1);
                row.extend([a.min(b) as f64, a.max(b) as f64]);
                a < b
            } else {
                mover_ids.contains(&hit.b)
            };
            if dual {
                let (m, f) = if on_b { (hit.b, hit.a) } else { (hit.a, hit.b) };
                row.push(ids.iter().position(|&id| id == m).unwrap() as f64);
                row.push(ground.iter().position(|&id| id == f).unwrap() as f64);
            }
            let (a, b, n) = if on_b {
                (c.point_a, c.point_b, axis)
            } else {
                (c.point_b, c.point_a, -axis)
            };
            row.push(c.depth);
            for v in [a, b, n] {
                row.extend(vector(v));
            }
        }
        write!(out, "{}", row[0])?;
        for x in &row[1..] {
            write!(out, ",{x}")?;
        }
        writeln!(out)?;
    }
    // Without sweep or envelope the two zero-thickness surfaces pass through.
    assert_eq!(
        touched,
        scene != Scene::BareCrossing,
        "unexpected mesh contact history"
    );
    Ok(())
}

fn main() -> std::io::Result<()> {
    let scene = match std::env::args().skip(1).collect::<Vec<_>>().as_slice() {
        [] => Scene::Single,
        [mode] if mode == "--fixed-append" => Scene::FixedAppend,
        [mode]
            if matches!(
                mode.as_str(),
                "--fan-stack"
                    | "--fan-stack-spin"
                    | "--fan-stack-crossing"
                    | "--fan-stack-crossing-spin"
                    | "--plate-stack"
                    | "--plate-stack-spin"
                    | "--plate-stack-crossing"
                    | "--plate-stack-crossing-spin"
            ) =>
        {
            Scene::FanStack {
                plate: mode.starts_with("--plate-stack"),
                crossing: mode.contains("-crossing"),
                spin: mode.ends_with("-spin"),
            }
        }
        [mode] if matches!(mode.as_str(), "--interleaved" | "--interleaved-spin") => {
            Scene::Interleaved {
                spin: mode.ends_with("-spin"),
            }
        }
        [mode]
            if matches!(
                mode.as_str(),
                "--plates" | "--plates-spin" | "--plates-offset" | "--plates-offset-spin"
            ) =>
        {
            Scene::Plates {
                offset: mode.contains("-offset"),
                spin: mode.ends_with("-spin"),
            }
        }
        [mode]
            if matches!(
                mode.as_str(),
                "--trio"
                    | "--trio-spin"
                    | "--trio-floor"
                    | "--trio-floor-spin"
                    | "--trio-late"
                    | "--trio-late-spin"
                    | "--trio-append"
                    | "--trio-append-spin"
            ) =>
        {
            Scene::Trio {
                floor: mode.contains("-floor") || mode.contains("-append"),
                append: mode.contains("-append"),
                late: mode.contains("-late"),
                spin: mode.ends_with("-spin"),
            }
        }
        [mode]
            if matches!(
                mode.as_str(),
                "--stack"
                    | "--stack-spin"
                    | "--stack-gravity"
                    | "--stack-gravity-spin"
                    | "--stack-append"
                    | "--stack-append-spin"
                    | "--mixed"
                    | "--mixed-spin"
                    | "--mixed-gravity"
                    | "--mixed-gravity-spin"
                    | "--mixed-late"
                    | "--mixed-late-spin"
                    | "--mixed-late-gravity"
                    | "--mixed-late-gravity-spin"
            ) =>
        {
            Scene::Stack {
                mixed: mode.starts_with("--mixed"),
                late: mode.contains("-late"),
                append: mode.contains("-append"),
                gravity: mode.contains("-gravity") || mode.contains("-append"),
                spin: mode.ends_with("-spin"),
            }
        }
        [mode]
            if matches!(
                mode.as_str(),
                "--impact" | "--impact-spin" | "--impact-edge" | "--impact-edge-spin"
            ) =>
        {
            Scene::Impact {
                edge: mode.contains("-edge"),
                spin: mode.ends_with("-spin"),
            }
        }
        [mode]
            if matches!(
                mode.as_str(),
                "--dual"
                    | "--dual-late"
                    | "--dual-split"
                    | "--dual-split-late"
                    | "--dual-append"
                    | "--dual-append-late"
            ) =>
        {
            Scene::Dual {
                split: mode.contains("-split") || mode.contains("-append"),
                append: mode.contains("-append"),
                late: mode.ends_with("-late"),
            }
        }
        [mode] if mode == "--seam" => Scene::Seam,
        [mode] if mode == "--fan" => Scene::Fan,
        [mode]
            if matches!(
                mode.as_str(),
                "--fan-bodies"
                    | "--fan-bodies-reversed"
                    | "--fan-bodies-crossing"
                    | "--fan-bodies-crossing-reversed"
            ) =>
        {
            Scene::FanBodies {
                crossing: mode.contains("-crossing"),
                reversed: mode.ends_with("-reversed"),
            }
        }
        [mode] if mode == "--offset-fan" => Scene::OffsetFan,
        [mode] if mode == "--crossing" => Scene::Crossing,
        [mode] if mode == "--plate-crossing" => Scene::PlateCrossing,
        [mode] if mode == "--edge-crossing" => Scene::EdgeCrossing,
        [mode] if mode == "--shallow-crossing" => Scene::YawCrossing(1. / 1024.),
        [mode] if mode == "--micro-crossing" => Scene::YawCrossing(1. / 1_048_576.),
        [mode] if mode == "--parallel-crossing" => Scene::YawCrossing(0.),
        [mode] if mode == "--edge-envelope" => Scene::EdgeEnvelope,
        [mode] if mode == "--bare-floor" => Scene::BareFloor,
        [mode] if mode == "--bare-plate" => Scene::BarePlate,
        [mode] if mode == "--bare-envelope" => Scene::BareEnvelope,
        [mode] if mode == "--bare-crossing" => Scene::BareCrossing,
        [mode] if mode == "--double-fan" => Scene::DoubleFan,
        [mode] if mode == "--tilted-fan" => Scene::TiltedFan,
        [mode] if mode == "--square" => Scene::Square,
        [mode] if mode == "--tilt" => Scene::Tilt,
        [mode] => {
            Scene::split_floor(mode).unwrap_or_else(|| panic!("unknown mesh-drop mode: {mode}"))
        }
        _ => panic!("usage: mesh-drop-native [one mesh-drop.sh mode]"),
    };
    let mut out = BufWriter::new(File::create("native.csv")?);
    for friction in [0., 0.5] {
        for reverse in [false, true] {
            run(&mut out, friction, reverse, scene)?;
        }
    }
    out.flush()
}

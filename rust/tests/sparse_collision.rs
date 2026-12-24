//! Colliderless bodies keep their physical IDs and joint variables but have
//! no Bullet proxies. Compare ordered witnesses after mapping back to the
//! same collider insertion sequence in an otherwise identical dense system.
use chrono_rs::{
    geometry::{CollisionMesh, Contact},
    joints::{Joint, Solver},
    math::Vec3,
    physics::{Body, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};

fn sphere(center: Vec3) -> Body {
    let mut body = Body::new(1., center).unwrap();
    body.radius = 0.25;
    body
}

fn plate(top: bool) -> Body {
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    let (vertices, faces) = if top {
        body.position.z = 1. / 32.;
        (
            vec![
                Vec3::new(0.125, 0.125, 0.),
                Vec3::new(0.625, 0.75, 0.),
                Vec3::new(0.75, 0.125, 0.),
            ],
            vec![[0, 1, 2]],
        )
    } else {
        (
            vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y],
            vec![[0, 1, 2], [1, 3, 2]],
        )
    };
    body.mesh = Some(CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap());
    body.mesh_sweep_radius = 1. / 32.;
    body
}

struct Scene {
    world: System,
    ids: Vec<usize>,
    sparse: bool,
}

impl Scene {
    fn push(&mut self, body: Body) {
        if self.sparse {
            // Include a hole before the first proxy as well as interior holes.
            self.world.add_body(Body::new(1., Vec3::ZERO).unwrap());
        }
        self.ids.push(self.world.add_body(body));
    }

    fn new(sparse: bool, meshes: bool) -> Self {
        let mut world = System::new(Vec3::ZERO);
        world.mesh_contact_mode = MeshContactMode::Scalar;
        world.joint_solver = Solver::BarzilaiBorweinContact;
        assert!(world.set_nsc(Some(Nsc {
            friction: 0.,
            recovery: 0.,
            ..Nsc::default()
        })));
        let mut scene = Self {
            world,
            ids: Vec::new(),
            sparse,
        };
        let (mut base, probe) = if meshes {
            (plate(false), plate(true))
        } else {
            (
                Body::capsule(1., Vec3::ZERO, 0.25, 0.5).unwrap(),
                sphere(Vec3::X * 0.4375),
            )
        };
        base.fixed = true;
        scene.push(base);
        scene.push(probe);
        scene
    }

    fn append_pair(&mut self) {
        // Both anchors have the same fixed frame. Only the sparse anchor
        // has no geometry. A transverse velocity exercises its joint rows.
        let anchor = if self.sparse {
            let mut anchor = Body::new(1., Vec3::ZERO).unwrap();
            anchor.fixed = true;
            self.world.add_body(anchor)
        } else {
            self.ids[0]
        };
        let mut support = sphere(Vec3::X * 4.);
        support.fixed = true;
        self.push(support);
        let center = Vec3::new(4., 0., 0.4375);
        let mut mover = sphere(center);
        mover.velocity = Vec3::Y;
        self.push(mover);
        let joint = Joint::spherical(anchor, self.ids[3], center, self.world.bodies()).unwrap();
        self.world.joints.push(joint);
    }

    fn hits(&mut self) -> Vec<(usize, usize, Contact)> {
        let index = |id| self.ids.iter().position(|&i| i == id).expect("collider ID");
        self.world
            .contacts()
            .unwrap()
            .iter()
            .map(|h| (index(h.a), index(h.b), h.contact))
            .collect()
    }

    fn replay_step(&mut self) {
        let saved = self.world.checkpoint().unwrap();
        let mut replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(replay.checkpoint().unwrap(), saved);
        for world in [&mut self.world, &mut replay] {
            world.step(1. / 256.).unwrap();
        }
        assert_eq!(
            replay.checkpoint().unwrap(),
            self.world.checkpoint().unwrap()
        );
    }
}

fn compare(meshes: bool) {
    let mut dense = Scene::new(false, meshes);
    let mut sparse = Scene::new(true, meshes);
    for pass in 0..6 {
        for scene in [&mut dense, &mut sparse] {
            let base = scene.ids[0];
            match pass {
                1 => scene.append_pair(),
                2 => assert!(scene.world.set_collision_filter(base, 0, 0)),
                3 => assert!(scene.world.set_collision_filter(base, 0, u16::MAX)),
                4 => {
                    // The order of these same-value setters changes the
                    // proxy ranks before the next collider is installed.
                    for i in [3, 1, 0] {
                        assert!(scene.world.set_collision_filter(scene.ids[i], 0, u16::MAX));
                    }
                    scene.push(sphere(Vec3::new(4.4375, 0., 0.)));
                }
                _ => (),
            }
        }
        let hits = dense.hits();
        assert_eq!(sparse.hits(), hits, "pass {pass}");
        let count = |a, b| {
            hits.iter()
                .filter(|&&(i, j, _)| (i.min(j), i.max(j)) == (a, b))
                .count()
        };
        assert_eq!(
            count(0, 1),
            if pass == 2 {
                0
            } else if meshes {
                3
            } else {
                1
            }
        );
        assert_eq!(count(2, 3), usize::from(pass >= 1));
        assert_eq!(count(2, 4), usize::from(pass >= 4));
        dense.replay_step();
        sparse.replay_step();
        for (&a, &b) in dense.ids.iter().zip(&sparse.ids) {
            let first = dense.world.body(a).unwrap();
            let second = sparse.world.body(b).unwrap();
            assert_eq!(first.position, second.position);
            assert_eq!(first.velocity, second.velocity);
            assert_eq!(dense.world.contact_load(a), sparse.world.contact_load(b));
        }
        if pass == 1 {
            assert!(sparse.world.body(sparse.ids[3]).unwrap().velocity.norm() < 1e-8);
        }
    }
}

#[test]
fn interleaved_bodies_preserve_mesh_and_direct_manifold_order() {
    compare(true);
}

#[test]
fn interleaved_bodies_preserve_primitive_only_contacts() {
    compare(false);
}

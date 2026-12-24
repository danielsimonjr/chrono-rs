//! Replay the box and cylinder fixtures from shell-rigid-mesh.sh.
use chrono_rs::{
    math::Vec3,
    physics::{Body, Smc, SmcMaterial, SmcModel, System},
    shell::{Error, Mesh, SelfContact, SphereContact},
    shell_material::Material,
};

pub const DT: f64 = 1. / 1024.;
pub const SWEEP: f64 = 1. / 32.;
pub const MARGIN: f64 = 1. / 128.;
pub const INERTIA: f64 = 0.025;

fn panel(mesh: &mut Mesh, offset: Vec3) {
    let ids = [-Vec3::X - Vec3::Y, Vec3::X - Vec3::Y, Vec3::Y]
        .map(|p| mesh.add_node(p + offset, false).unwrap());
    mesh.add_triangle(ids, Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
        .unwrap();
}

type Query = fn(&Mesh, &System, f64, SelfContact) -> Result<Vec<SphereContact>, Error>;

pub fn rigid_world(mut body: Body) -> (System, SelfContact) {
    let settings = SelfContact {
        sweep_radius: SWEEP,
        friction: 0.5,
        smc: Smc {
            model: SmcModel::Hooke,
            use_material_properties: false,
            ..Smc::default()
        },
        coefficients: SmcMaterial {
            kn: 128.,
            kt: 4096.,
            gn: 2.,
            gt: 1.,
            ..SmcMaterial::default()
        },
        ..SelfContact::default()
    };
    let mut world = System::new(Vec3::ZERO);
    assert!(world.set_smc(Some(settings.smc)));
    body.velocity = Vec3::new(0.25, 0., -0.125);
    body.inertia = Vec3::new(INERTIA, INERTIA, INERTIA);
    body.material.friction = Some(settings.friction);
    body.smc_material = settings.coefficients;
    world.add_body(body);
    (world, settings)
}

fn scene(body: Body) -> (Mesh, System, SelfContact) {
    let (world, settings) = rigid_world(body);
    let mut mesh = Mesh::default();
    panel(&mut mesh, Vec3::ZERO);
    (mesh, world, settings)
}

pub fn momentum(mesh: &Mesh) -> Vec3 {
    (0..mesh.node_count()).fold(Vec3::ZERO, |p, i| {
        let n = mesh.node(i).unwrap();
        p + n.velocity * n.mass
    })
}

pub fn replay(
    body: Body,
    query: Query,
    csv: &str,
    unloaded: std::ops::Range<usize>,
) -> SphereContact {
    replay_with_witnesses(body, query, csv, unloaded, 5e-9, |_, _| {})
}

pub fn replay_with_witnesses(
    body: Body,
    query: Query,
    csv: &str,
    unloaded: std::ops::Range<usize>,
    gap_tolerance: f64,
    mut check_local: impl FnMut(usize, Vec3),
) -> SphereContact {
    let (mut mesh, mut world, settings) = scene(body);
    let mut first = None;
    let mut active = 0;
    assert_eq!(csv.lines().count(), 256);
    for (step, line) in csv.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), 39);
        assert_eq!(row[0], step as f64);
        let p = momentum(&mesh);
        let body = world.body(0).unwrap();
        let (velocity, spin) = (body.velocity, body.angular_velocity);
        let hits = query(&mesh, &world, DT, settings).unwrap();
        assert_eq!(hits.len() as f64, row[1], "step {step}");
        let (force, torque, point) = if let Some(hit) = hits.first() {
            assert_eq!((hit.face, hit.body), (0, 0));
            assert_eq!(hit.effective_radius, 0.1);
            assert!((hit.normal.norm() - 1.).abs() < 1e-12);
            // The scalar solver rounds each witness independently to f32.
            let gap = (hit.point_b - hit.point_a).dot(hit.normal);
            assert!(hit.depth < 0. && (gap - hit.depth).abs() < gap_tolerance);
            // The witness belongs to the pose before the step, unlike the CSV state.
            let local = body
                .orientation
                .conjugate()
                .rotate(hit.point_b - body.position);
            check_local(step, local);
            assert_eq!(hit.force == Vec3::ZERO, unloaded.contains(&step));
            if step == 0 {
                first = Some(*hit);
            }
            (
                hit.force,
                (hit.point_b - body.position).cross(hit.force),
                hit.point_b,
            )
        } else {
            (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO)
        };
        let count = mesh
            .step_with_rigid_bodies(&mut world, DT, settings, false)
            .unwrap();
        assert_eq!(count, hits.len());
        active += count;
        assert_eq!(world.time(), (step + 1) as f64 * DT);
        assert_eq!(mesh.time(), world.time());
        let body = world.body(0).unwrap();
        assert!((momentum(&mesh) - p + force * DT).norm() < 1e-12);
        assert!((body.velocity - velocity - force * DT).norm() < 1e-12);
        assert!(((body.angular_velocity - spin) * INERTIA - torque * DT).norm() < 1e-12);
        let compare = |column: usize, v: Vec3| {
            for (j, x) in [v.x, v.y, v.z].into_iter().enumerate() {
                let expected = row[column + j];
                assert!(
                    (x - expected).abs() <= 1e-10,
                    "step {step}, field {}, {x} vs {expected}",
                    column + j
                );
            }
        };
        for id in 0..3 {
            let n = mesh.node(id).unwrap();
            compare(2 + 6 * id, n.position);
            compare(5 + 6 * id, n.velocity);
        }
        compare(20, body.position);
        compare(23, body.velocity);
        compare(26, body.angular_velocity);
        let q = body.orientation;
        for (j, x) in [q.w, q.x, q.y, q.z].into_iter().enumerate() {
            assert!(
                (x - row[29 + j]).abs() <= 1e-10,
                "step {step}, quaternion {j}"
            );
        }
        compare(33, force);
        compare(36, point);
    }
    assert_eq!(active, unloaded.end);
    first.unwrap()
}

pub fn filtered_group(rounded: Body, mut sharp: Body, query: Query) -> SphereContact {
    let (mut mesh, mut world, settings) = scene(rounded);
    panel(&mut mesh, Vec3::X * 4.);
    world.add_body(Body::new(1., Vec3::Y * 4.).unwrap());
    sharp.position.x = 4.;
    sharp.family = 15;
    let original = world.body(0).unwrap();
    sharp.velocity = original.velocity;
    sharp.inertia = original.inertia;
    sharp.material = original.material;
    sharp.smc_material = original.smc_material;
    assert_eq!(world.add_body(sharp), 2);
    // Only face 1 and body 2 pass the shell filter.
    mesh.set_collision_filter(1, 1 << 15).unwrap();
    let hits = query(&mesh, &world, DT, settings).unwrap();
    assert_eq!(hits.len(), 1);
    assert_eq!((hits[0].face, hits[0].body), (1, 2));
    assert!(mesh
        .capsule_contacts(&world, DT, settings)
        .unwrap()
        .is_empty());
    world.body_mut(2).unwrap().mask = 0xfffd;
    assert!(query(&mesh, &world, DT, settings).unwrap().is_empty());
    world.body_mut(2).unwrap().mask = 1 << 1;
    let v = world.body(0).unwrap().velocity;
    let mut meshes = [Mesh::default(), mesh];
    assert_eq!(
        Mesh::step_group_with_rigid_bodies(
            &mut meshes,
            &mut world,
            DT,
            &[settings; 2],
            &[false; 2]
        )
        .unwrap(),
        1
    );
    assert_eq!(world.body(0).unwrap().velocity, v);
    assert!((world.body(2).unwrap().velocity - v - hits[0].force * DT).norm() < 1e-12);
    hits[0]
}

pub fn rollback(body: Body) {
    let (mesh, mut world, settings) = scene(body);
    let mut shells = [mesh, Mesh::default()];
    shells[1].add_node(Vec3::Z, false).unwrap();
    let checkpoint = world.checkpoint().unwrap();
    assert_eq!(
        Mesh::step_group_with_rigid_bodies(
            &mut shells,
            &mut world,
            DT,
            &[settings; 2],
            &[false; 2]
        ),
        Err(Error::MasslessNode)
    );
    assert_eq!(world.checkpoint().unwrap(), checkpoint);
    assert!(shells.iter().all(|m| m.time() == 0.));
    assert_eq!(momentum(&shells[0]), Vec3::ZERO);
}

//! Two tips contact one base in the same step. The left tip belongs to
//! the base mesh, while the right tip belongs to a second mesh.
use chrono_rs::{
    math::Vec3,
    physics::{Smc, SmcMaterial, SmcModel},
    shell::{Error, Mesh, SelfContact},
    shell_material::Material,
};

const DT: f64 = 1. / 1024.;
const D: f64 = 1. / 32.;

fn settings() -> SelfContact {
    SelfContact {
        sweep_radius: D,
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
    }
}

fn pair() -> (Mesh, Mesh) {
    let (mut a, mut b) = (Mesh::default(), Mesh::default());
    let panel = |mesh: &mut Mesh, points: [Vec3; 3]| {
        let ids = points.map(|p| mesh.add_node(p, false).unwrap());
        mesh.add_triangle(ids, Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
            .unwrap();
    };
    panel(&mut a, [-Vec3::X - Vec3::Y, Vec3::X - Vec3::Y, Vec3::Y]);
    panel(
        &mut a,
        [
            Vec3::new(-0.375, -0.25, D),
            Vec3::new(-0.625, -0.25, D + 0.5),
            Vec3::new(-0.375, -0.5, D + 0.5),
        ],
    );
    panel(
        &mut b,
        [
            Vec3::new(0.375, -0.25, D),
            Vec3::new(0.625, -0.25, D + 0.5),
            Vec3::new(0.375, 0., D + 0.5),
        ],
    );
    for i in 0..3 {
        b.set_velocity(i, Vec3::new(0.25, 0., -0.125)).unwrap();
    }
    (a, b)
}

fn momenta(a: &Mesh, b: &Mesh) -> [Vec3; 3] {
    [(a, 0), (a, 3), (b, 0)].map(|(mesh, first)| {
        (first..first + 3).fold(Vec3::ZERO, |p, id| {
            let node = mesh.node(id).unwrap();
            p + node.velocity * node.mass
        })
    })
}

fn check_impulses(before: [Vec3; 3], after: [Vec3; 3], left: Vec3, right: Vec3) {
    for (i, force) in [-left - right, left, right].into_iter().enumerate() {
        assert!((after[i] - before[i] - force * DT).norm() < 1e-12);
    }
}

#[test]
fn flags_select_the_self_contact_side_in_either_order() {
    for reverse in [false, true] {
        for flags in [[false, false], [true, false], [false, true], [true, true]] {
            let (mut a, mut b) = pair();
            let before = momenta(&a, &b);
            let (first, second) = if reverse {
                (&mut b, &mut a)
            } else {
                (&mut a, &mut b)
            };
            let count = first
                .step_with_combined_contacts(second, DT, settings(), settings(), flags)
                .unwrap();
            let enabled = flags[usize::from(reverse)];
            assert_eq!(count, 1 + usize::from(enabled));
            // Both contacts compress by D. Only the right tip has damping
            // and slip, with an effective mass of 1/2 kg.
            let left = if enabled { Vec3::Z * 4. } else { Vec3::ZERO };
            check_impulses(before, momenta(&a, &b), left, Vec3::new(-1.125, 0., 4.125));
        }
    }
}

#[test]
fn simultaneous_self_and_cross_mesh_contacts_match_chrono() {
    replay(false);
}

#[test]
fn scalar_self_and_cross_mesh_contacts_match_chrono() {
    replay(true);
}

fn replay(scalar: bool) {
    let (mut a, mut b) = pair();
    a.set_scalar_contacts(scalar);
    b.set_scalar_contacts(scalar);
    let rows = include_str!("shell-combined.csv");
    assert_eq!(rows.lines().count(), 256);
    let s = settings();
    for (step, row) in rows.lines().enumerate() {
        let mut fields = row.split(',');
        assert_eq!(fields.next().unwrap().parse::<usize>().unwrap(), step);
        let before = momenta(&a, &b);
        let left = a.self_contacts(DT, s).unwrap();
        let right = a.contacts_with_materials(&b, DT, s, s).unwrap();
        let count = a
            .step_with_combined_contacts(&mut b, DT, s, s, [true, true])
            .unwrap();
        assert_eq!(count, left.len() + right.len());
        assert_eq!(
            count,
            fields.next().unwrap().parse::<usize>().unwrap(),
            "step {step}"
        );
        let left = left.iter().fold(Vec3::ZERO, |f, h| f + h.force);
        let right = right.iter().fold(Vec3::ZERO, |f, h| f + h.force);
        check_impulses(before, momenta(&a, &b), left, right);
        for mesh in [&a, &b] {
            assert_eq!(mesh.time(), (step + 1) as f64 * DT);
            for id in 0..mesh.node_count() {
                let node = mesh.node(id).unwrap();
                for (v, geometric) in [(node.position, 3e-9), (node.velocity, 1.5e-8)] {
                    let tol = if scalar { 1e-13 } else { geometric };
                    for value in [v.x, v.y, v.z] {
                        let expected = fields.next().unwrap().parse::<f64>().unwrap();
                        assert!(
                            (value - expected).abs() <= tol,
                            "step {step}, node {id}, {value} vs {expected}"
                        );
                    }
                }
            }
        }
        assert!(fields.next().is_none());
    }
}

#[test]
fn second_mesh_failure_does_not_commit_any_contact_loads() {
    let (mut a, mut b) = pair();
    a.set_load(0, Vec3::Y).unwrap();
    b.add_node(Vec3::Z, false).unwrap();
    let (old_a, old_b) = (a.clone(), b.clone());
    assert_eq!(
        a.step_with_combined_contacts(&mut b, DT, settings(), settings(), [true, true]),
        Err(Error::MasslessNode)
    );
    for (mesh, old) in [(&a, &old_a), (&b, &old_b)] {
        assert_eq!(mesh.time(), old.time());
        for id in 0..old.node_count() {
            let (n, p) = (mesh.node(id).unwrap(), old.node(id).unwrap());
            assert_eq!(n.position, p.position);
            assert_eq!(n.velocity, p.velocity);
            assert_eq!(n.load, p.load);
        }
    }
}

#[test]
fn changing_masks_between_steps_selects_self_or_cross_contact() {
    let (mut a, mut b) = pair();
    assert_eq!(a.collision_filter(), (0, u16::MAX));
    a.set_collision_filter(15, 1 << 15).unwrap();
    b.set_collision_filter(1, 1 << 15).unwrap();
    assert!(a.contacts_with(&b, DT, settings(), D).unwrap().is_empty());
    assert_eq!(a.self_contacts(DT, settings()).unwrap().len(), 1);
    let before = momenta(&a, &b);
    assert_eq!(
        a.step_with_combined_contacts(&mut b, DT, settings(), settings(), [true; 2])
            .unwrap(),
        1
    );
    check_impulses(before, momenta(&a, &b), Vec3::Z * 4., Vec3::ZERO);

    a.set_collision_filter(15, 1 << 1).unwrap();
    assert_eq!(a.set_collision_filter(16, 0), Err(Error::InvalidFamily));
    assert_eq!(a.collision_filter(), (15, 2));
    assert!(a.self_contacts(DT, settings()).unwrap().is_empty());
    let hits = a.contacts_with(&b, DT, settings(), D).unwrap();
    assert_eq!(hits.len(), 1);
    let before = momenta(&a, &b);
    assert_eq!(
        a.step_with_combined_contacts(&mut b, DT, settings(), settings(), [true; 2])
            .unwrap(),
        1
    );
    check_impulses(before, momenta(&a, &b), Vec3::ZERO, hits[0].force);
}

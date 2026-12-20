//! Swept contact between independent meshes with overlapping local node IDs.
use chrono_rs::{
    math::Vec3,
    physics::{Smc, SmcMaterial, SmcModel},
    shell::{Error, Mesh, SelfContact},
    shell_material::Material,
};

const DT: f64 = 1. / 1024.;
const A: f64 = 1. / 64.;
const B: f64 = 3. / 64.;
const GAP: f64 = 1. / 32.;
const LOWER: [Vec3; 3] = [Vec3::new(-1., -1., 0.), Vec3::new(1., -1., 0.), Vec3::Y];
const UPPER: [Vec3; 3] = [
    Vec3::new(-0.25, -0.25, GAP),
    Vec3::new(0.25, -0.25, GAP),
    Vec3::new(0., 0.25, GAP),
];

fn settings(radius: f64) -> SelfContact {
    SelfContact {
        sweep_radius: radius,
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

fn upper_material() -> SelfContact {
    SelfContact {
        friction: 0.125,
        restitution: 0.25,
        coefficients: SmcMaterial {
            kn: 256.,
            kt: 2048.,
            gn: 6.,
            gt: 3.,
            ..SmcMaterial::default()
        },
        ..settings(B)
    }
}

fn panel(mesh: &mut Mesh, positions: [Vec3; 3]) {
    let ids = positions.map(|p| mesh.add_node(p, false).unwrap());
    mesh.add_triangle(ids, Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
        .unwrap();
}

fn pair() -> (Mesh, Mesh) {
    let (mut a, mut b) = (Mesh::default(), Mesh::default());
    panel(&mut a, LOWER);
    panel(&mut b, UPPER);
    for i in 0..3 {
        b.set_velocity(i, Vec3::new(0.25, 0., -0.125)).unwrap();
    }
    (a, b)
}

fn momentum(mesh: &Mesh) -> Vec3 {
    (0..mesh.node_count()).fold(Vec3::ZERO, |p, i| {
        let n = mesh.node(i).unwrap();
        p + n.velocity * n.mass
    })
}

fn same(actual: &Mesh, expected: &Mesh) {
    assert_eq!(actual.time(), expected.time());
    assert_eq!(actual.node_count(), expected.node_count());
    for i in 0..actual.node_count() {
        let (p, q) = (actual.node(i).unwrap(), expected.node(i).unwrap());
        assert_eq!(p.position, q.position);
        assert_eq!(p.velocity, q.velocity);
        assert_eq!(p.load, q.load);
        assert_eq!(p.mass, q.mass);
    }
}

#[test]
fn unequal_sweeps_and_opposite_forces_at_three_vertices() {
    let (a, b) = pair();
    let hits = a.contacts_with(&b, DT, settings(A), B).unwrap();
    let reversed = b.contacts_with(&a, DT, settings(B), A).unwrap();
    assert_eq!(hits.len(), 3);
    assert_eq!(reversed.len(), 3);
    for p in UPPER {
        let point_a = Vec3::new(p.x, p.y, A);
        let point_b = p - Vec3::Z * B;
        let hit = hits.iter().find(|h| h.point_a == point_a).unwrap();
        assert_eq!(hit.faces, [0, 0]);
        assert_eq!(hit.point_b, point_b);
        assert_eq!(hit.normal, Vec3::Z);
        assert_eq!(hit.depth, GAP - A - B);
        assert_eq!(hit.effective_radius, 0.1);
        // Half a kilogram of effective contact mass on a 1/32 m overlap.
        assert_eq!(hit.force, Vec3::new(-1.125, 0., 4.125));
        let back = reversed.iter().find(|h| h.point_a == point_b).unwrap();
        assert_eq!(back.point_b, point_a);
        assert_eq!(back.normal, -hit.normal);
        assert_eq!(back.depth, hit.depth);
        assert_eq!(back.effective_radius, hit.effective_radius);
        assert_eq!(back.force, -hit.force);
    }
}

#[test]
fn distinct_materials_mix_symmetrically_and_limit_sliding() {
    let (mut a, mut b) = pair();
    let (mut other_a, mut other_b) = pair();
    let (sa, sb) = (settings(A), upper_material());
    let hits = a.contacts_with_materials(&b, DT, sa, sb).unwrap();
    let reversed = b.contacts_with_materials(&a, DT, sb, sa).unwrap();
    assert_eq!(hits.len(), 3);
    assert_eq!(reversed.len(), 3);
    // Mean stiffnesses 192 and 3072, damping 4 and 2, reduced mass 1/2.
    // The smaller friction coefficient caps the 1 N trial at 0.78125 N.
    let normal = 192. * (A + B - GAP) + 4. * 0.5 * 0.125;
    let trial = (3072. * DT + 2. * 0.5) * 0.25;
    let expected = Vec3::new(-trial.min(0.125 * normal), 0., normal);
    for hit in hits {
        assert_eq!(hit.force, expected);
        let back = reversed.iter().find(|h| h.point_a == hit.point_b).unwrap();
        assert_eq!(back.point_b, hit.point_a);
        assert_eq!(back.force, -hit.force);
    }
    assert_eq!(a.step_with_materials(&mut b, DT, sa, sb).unwrap(), 3);
    assert_eq!(
        other_b
            .step_with_materials(&mut other_a, DT, sb, sa)
            .unwrap(),
        3
    );
    same(&a, &other_a);
    same(&b, &other_b);
}

fn check_trajectory(rows: &str, other: Option<SelfContact>, scalar: bool) {
    let (mut a, mut b) = pair();
    a.set_scalar_contacts(scalar);
    b.set_scalar_contacts(scalar);
    // Bullet rounds the depth and both world-space witnesses independently.
    let gap_tolerance = if scalar { 3e-9 } else { 1e-12 };
    assert_eq!(rows.lines().count(), 256);
    for (step, row) in rows.lines().enumerate() {
        let (pa, pb) = (momentum(&a), momentum(&b));
        let hits = match other {
            Some(sb) => a.contacts_with_materials(&b, DT, settings(A), sb),
            None => a.contacts_with(&b, DT, settings(A), B),
        }
        .unwrap();
        for hit in &hits {
            let projected = (hit.point_b - hit.point_a).dot(hit.normal);
            assert!((hit.normal.norm() - 1.).abs() < 1e-12, "step {step}");
            assert!(
                hit.depth < 0. && (projected - hit.depth).abs() < gap_tolerance,
                "step {step}"
            );
            assert_eq!(hit.effective_radius, 0.1);
        }
        let impulse = hits.iter().fold(Vec3::ZERO, |f, h| f + h.force) * DT;
        let count = match other {
            Some(sb) => a.step_with_materials(&mut b, DT, settings(A), sb),
            None => a.step_with_mesh(&mut b, DT, settings(A), B),
        }
        .unwrap();
        assert_eq!(count, hits.len());
        assert!((momentum(&a) - pa + impulse).norm() < 1e-12);
        assert!((momentum(&b) - pb - impulse).norm() < 1e-12);
        let mut fields = row.split(',');
        assert_eq!(fields.next().unwrap().parse::<usize>().unwrap(), step);
        assert_eq!(fields.next().unwrap().parse::<usize>().unwrap(), count);
        for mesh in [&a, &b] {
            assert_eq!(mesh.time(), (step + 1) as f64 * DT);
            for i in 0..3 {
                let n = mesh.node(i).unwrap();
                for (v, geometric) in [(n.position, 3e-9), (n.velocity, 1.5e-8)] {
                    let tolerance = if scalar { 1e-11 } else { geometric };
                    for value in [v.x, v.y, v.z] {
                        let expected = fields.next().unwrap().parse::<f64>().unwrap();
                        assert!(
                            (value - expected).abs() <= tolerance,
                            "step {step}, node {i}, {value} vs {expected}"
                        );
                    }
                }
            }
        }
        assert!(fields.next().is_none());
    }
}

#[test]
fn sliding_pair_matches_chrono_and_transfers_the_queried_impulse() {
    check_trajectory(include_str!("shell-contact-pair.csv"), None, false);
}

#[test]
fn scalar_sliding_pair_matches_chrono() {
    check_trajectory(include_str!("shell-contact-pair.csv"), None, true);
}

#[test]
fn scalar_witnesses_require_both_shells_to_opt_in() {
    let (mut a, mut b) = pair();
    // After one step the witnesses no longer fall on exactly representable coordinates.
    a.step_with_mesh(&mut b, DT, settings(A), B).unwrap();
    let query = |a: &Mesh, b: &Mesh| a.contacts_with(b, DT, settings(A), B).unwrap();
    let geometric = query(&a, &b);
    a.set_scalar_contacts(true);
    assert_eq!(query(&a, &b), geometric);
    b.set_scalar_contacts(true);
    let scalar = query(&a, &b);
    assert_eq!(scalar.len(), geometric.len());
    assert_ne!(scalar, geometric);
    a.set_scalar_contacts(false);
    assert_eq!(query(&a, &b), geometric);
}

#[test]
fn distinct_materials_match_chrono_and_transfer_the_queried_impulse() {
    check_trajectory(
        include_str!("shell-contact-materials.csv"),
        Some(upper_material()),
        false,
    );
}

#[test]
fn scalar_distinct_materials_match_chrono() {
    check_trajectory(
        include_str!("shell-contact-materials.csv"),
        Some(upper_material()),
        true,
    );
}

#[test]
fn invalid_second_material_or_different_contact_law_preserves_both_meshes() {
    let (mut a, mut b) = pair();
    let (initial_a, initial_b) = pair();
    let mut mismatched = upper_material();
    mismatched.smc.model = SmcModel::Hertz;
    let mut invalid = upper_material();
    invalid.coefficients.gn = f64::NAN;
    for sb in [mismatched, invalid, settings(0.)] {
        assert!(a.contacts_with_materials(&b, DT, settings(A), sb).is_err());
        assert!(a.step_with_materials(&mut b, DT, settings(A), sb).is_err());
        same(&a, &initial_a);
        same(&b, &initial_b);
    }
    assert_eq!(
        a.step_with_materials(&mut b, DT, settings(A), upper_material())
            .unwrap(),
        3
    );
}

#[test]
fn invalid_radii_and_unsynchronized_times_preserve_both_meshes() {
    let (mut a, mut b) = pair();
    let (initial_a, initial_b) = pair();
    for radius in [0., -B, f64::NAN, f64::INFINITY] {
        for (s, r) in [(settings(A), radius), (settings(radius), B)] {
            assert!(a.contacts_with(&b, DT, s, r).is_err());
            assert!(a.step_with_mesh(&mut b, DT, s, r).is_err());
            same(&a, &initial_a);
            same(&b, &initial_b);
        }
    }
    a.step(DT).unwrap();
    let advanced = a.clone();
    assert!(a.contacts_with(&b, DT, settings(A), B).is_err());
    assert!(a.step_with_mesh(&mut b, DT, settings(A), B).is_err());
    same(&a, &advanced);
    same(&b, &initial_b);
    b.step(DT).unwrap();
    assert_eq!(a.step_with_mesh(&mut b, DT, settings(A), B).unwrap(), 3);
}

#[test]
fn massless_node_on_second_mesh_rolls_back_first_mesh() {
    let (mut a, mut b) = pair();
    a.set_load(1, Vec3::X).unwrap();
    b.add_node(Vec3::Z, false).unwrap();
    let (before_a, before_b) = (a.clone(), b.clone());
    assert_eq!(a.contacts_with(&b, DT, settings(A), B).unwrap().len(), 3);
    assert_eq!(
        a.step_with_mesh(&mut b, DT, settings(A), B),
        Err(Error::MasslessNode)
    );
    same(&a, &before_a);
    same(&b, &before_b);
}

#[test]
fn empty_partner_does_not_enable_self_contact() {
    let mut mesh = Mesh::default();
    panel(&mut mesh, LOWER);
    panel(&mut mesh, UPPER);
    assert_eq!(mesh.self_contacts(DT, settings(B)).unwrap().len(), 3);
    let mut free = mesh.clone();
    free.step(DT).unwrap();
    let mut empty = Mesh::default();
    assert!(mesh
        .contacts_with(&empty, DT, settings(B), A)
        .unwrap()
        .is_empty());
    assert_eq!(
        mesh.step_with_mesh(&mut empty, DT, settings(B), A).unwrap(),
        0
    );
    same(&mesh, &free);
    assert_eq!(empty.time(), DT);
}

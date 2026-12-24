//! Simultaneous contact between three independently indexed shell meshes.
use chrono_rs::{
    math::Vec3,
    physics::{Smc, SmcMaterial, SmcModel},
    shell::{Error, Mesh, SelfContact},
    shell_material::Material,
};

const DT: f64 = 1. / 1024.;
const D: f64 = 1. / 32.;
const FORWARD: [usize; 3] = [0, 1, 2];
const REVERSE: [usize; 3] = [2, 1, 0];
const GROUP: [&str; 2] = [
    include_str!("shell-group.csv"),
    include_str!("shell-group-reverse.csv"),
];
const FILTERED: [&str; 2] = [
    include_str!("shell-filtered.csv"),
    include_str!("shell-filtered-reverse.csv"),
];
const PANELS: [[Vec3; 3]; 3] = [
    [Vec3::new(-1., -1., 0.), Vec3::new(1., -1., 0.), Vec3::Y],
    [
        Vec3::new(-0.375, -0.25, D),
        Vec3::new(-0.625, -0.25, D + 0.5),
        Vec3::new(-0.375, -0.5, D + 0.5),
    ],
    [
        Vec3::new(0.375, -0.25, D),
        Vec3::new(0.625, -0.25, D + 0.5),
        Vec3::new(0.375, 0., D + 0.5),
    ],
];

fn settings(panel: usize) -> SelfContact {
    let moving = panel == 2;
    SelfContact {
        sweep_radius: D,
        friction: if moving { 0.125 } else { 0.5 },
        restitution: if moving { 0.25 } else { 0.4 },
        smc: Smc {
            model: SmcModel::Hooke,
            use_material_properties: false,
            ..Smc::default()
        },
        coefficients: SmcMaterial {
            kn: if moving { 256. } else { 128. },
            kt: if moving { 2048. } else { 4096. },
            gn: if moving { 6. } else { 2. },
            gt: if moving { 3. } else { 1. },
            ..SmcMaterial::default()
        },
        ..SelfContact::default()
    }
}

fn add_panel(mesh: &mut Mesh, panel: usize) {
    let ids = PANELS[panel].map(|p| mesh.add_node(p, false).unwrap());
    mesh.add_triangle(ids, Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
        .unwrap();
    if panel == 2 {
        for i in ids {
            mesh.set_velocity(i, Vec3::new(0.25, 0., -0.125)).unwrap();
        }
    }
}

fn mesh(panel: usize) -> Mesh {
    let mut m = Mesh::default();
    add_panel(&mut m, panel);
    m
}

fn group(order: [usize; 3], scalar: bool) -> [Mesh; 3] {
    order.map(|panel| {
        let mut m = mesh(panel);
        m.set_scalar_contacts(scalar);
        m
    })
}

fn momentum(mesh: &Mesh) -> Vec3 {
    (0..mesh.node_count()).fold(Vec3::ZERO, |p, i| {
        let n = mesh.node(i).unwrap();
        p + n.velocity * n.mass
    })
}

fn same(mesh: &Mesh, old: &Mesh) {
    assert_eq!(mesh.time(), old.time());
    assert_eq!(mesh.collision_filter(), old.collision_filter());
    assert_eq!(mesh.node_count(), old.node_count());
    for i in 0..mesh.node_count() {
        let (a, b) = (mesh.node(i).unwrap(), old.node(i).unwrap());
        assert_eq!(a.load, b.load);
        assert_eq!(a.mass, b.mass);
        assert_eq!(a.velocity, b.velocity);
        assert_eq!(a.position, b.position);
    }
}

fn check_trajectory(filtered: bool, scalar: bool) {
    let fixtures = if filtered { FILTERED } else { GROUP };
    // Unless masked, the left tip has a purely elastic force. The right tip uses the
    // mixed normal coefficients and its lower friction caps the slip.
    let left = if filtered { Vec3::ZERO } else { Vec3::Z * 4. };
    let right = Vec3::new(-0.78125, 0., 6.25);
    let forces = [-left - right, left, right];
    for (order, csv) in [FORWARD, REVERSE].into_iter().zip(fixtures) {
        assert_eq!(csv.lines().count(), 256);
        let mut meshes = group(order, scalar);
        if filtered {
            for (m, panel) in meshes.iter_mut().zip(order) {
                let mask = if panel == 1 { 0xfffd } else { u16::MAX };
                m.set_collision_filter((panel + 1) as u8, mask).unwrap();
            }
        }
        let surfaces = order.map(settings);
        let before = meshes.each_ref().map(momentum);
        let total = before[0] + before[1] + before[2];
        for (step, line) in csv.lines().enumerate() {
            let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
            assert_eq!(row.len(), 56);
            assert_eq!(row[0], step as f64);
            let prior = meshes.clone();
            let hits = Mesh::group_contacts(&meshes, DT, &surfaces, &[false; 3]).unwrap();
            for (m, old) in meshes.iter().zip(&prior) {
                same(m, old);
            }
            let mut impulses = [Vec3::ZERO; 3];
            for hit in &hits {
                let [a, b] = hit.meshes;
                assert!(a < b && b < meshes.len());
                let c = hit.contact;
                assert_eq!(c.faces, [0, 0]);
                assert!(order[a] == 0 || order[b] == 0);
                let tip = order[a] + order[b];
                if filtered {
                    assert_eq!(tip, 2);
                }
                if step == 0 {
                    let p = PANELS[tip][0];
                    for (slot, witness) in [(a, c.point_a), (b, c.point_b)] {
                        let z = if order[slot] == 0 { D } else { 0. };
                        assert!((witness - Vec3::new(p.x, p.y, z)).norm() < 1e-12);
                    }
                }
                impulses[a] -= c.force * DT;
                impulses[b] += c.force * DT;
            }
            let count = Mesh::step_group(&mut meshes, DT, &surfaces, &[false; 3]).unwrap();
            assert_eq!(count, hits.len(), "step {step}");
            assert_eq!(count as f64, row[1], "step {step}");
            let mut sum = Vec3::ZERO;
            for (slot, m) in meshes.iter().enumerate() {
                let panel = order[slot];
                let p = momentum(m);
                sum += p;
                assert!(
                    (p - momentum(&prior[slot]) - impulses[slot]).norm() < 1e-12,
                    "step {step}, panel {panel}"
                );
                if step == 0 {
                    assert!((p - before[slot] - forces[panel] * DT).norm() < 1e-12);
                }
                assert_eq!(m.time(), (step + 1) as f64 * DT);
                let mut column = 2 + panel * 18;
                for id in 0..3 {
                    let n = m.node(id).unwrap();
                    for (v, geometric) in [(n.position, 3e-9), (n.velocity, 1.5e-8)] {
                        let tol = if scalar { 1e-11 } else { geometric };
                        for value in [v.x, v.y, v.z] {
                            let expected = row[column];
                            assert!(
                                (value - expected).abs() <= tol,
                                "order {order:?}, step {step}, panel {panel}, node {id}, {value} vs {expected}"
                            );
                            column += 1;
                        }
                    }
                }
            }
            assert!((sum - total).norm() < 1e-12);
        }
    }
}

#[test]
fn three_meshes_match_chrono_in_both_orders() {
    check_trajectory(false, false);
}

#[test]
fn scalar_three_meshes_match_chrono_in_both_orders() {
    check_trajectory(false, true);
}

#[test]
fn one_sided_mask_matches_chrono_in_both_orders() {
    check_trajectory(true, false);
}

#[test]
fn scalar_one_sided_mask_matches_chrono_in_both_orders() {
    check_trajectory(true, true);
}

#[test]
fn highest_family_bit_can_be_excluded_and_restored() {
    let mut meshes = [mesh(0), mesh(1)];
    let surfaces = [settings(0), settings(1)];
    assert_eq!(meshes[0].collision_filter(), (0, u16::MAX));
    meshes[0].set_collision_filter(15, u16::MAX).unwrap();
    meshes[1].set_collision_filter(2, 0x7fff).unwrap();
    let before = meshes.clone();
    for family in [16, u8::MAX] {
        assert!(meshes[1].set_collision_filter(family, u16::MAX).is_err());
        assert_eq!(meshes[1].collision_filter(), (2, 0x7fff));
        same(&meshes[1], &before[1]);
    }
    assert!(meshes[0]
        .contacts_with(&meshes[1], DT, surfaces[0], D)
        .unwrap()
        .is_empty());
    assert_eq!(
        Mesh::step_group(&mut meshes, DT, &surfaces, &[false; 2]).unwrap(),
        0
    );
    meshes[1].set_collision_filter(0, u16::MAX).unwrap();
    assert_eq!(
        Mesh::step_group(&mut meshes, DT, &surfaces, &[false; 2]).unwrap(),
        1
    );
}

#[test]
fn one_mesh_respects_the_self_contact_flag_and_mask() {
    for (enabled, blocked) in [(false, false), (true, false), (true, true)] {
        let mut m = mesh(0);
        add_panel(&mut m, 1);
        let mut expected = m.clone();
        if blocked {
            m.set_collision_filter(15, 0x7fff).unwrap();
            expected.set_collision_filter(15, 0x7fff).unwrap();
            assert!(m.self_contacts(DT, settings(0)).unwrap().is_empty());
        }
        let hits =
            Mesh::group_contacts(std::slice::from_ref(&m), DT, &[settings(0)], &[enabled]).unwrap();
        same(&m, &expected);
        if enabled && !blocked {
            assert_eq!(hits[0].meshes, [0, 0]);
            assert_eq!(hits[0].contact.faces, [0, 1]);
            assert_eq!(
                hits[0].contact,
                expected.self_contacts(DT, settings(0)).unwrap()[0]
            );
            assert_eq!(expected.step_with_self_contact(DT, settings(0)).unwrap(), 1);
        } else {
            expected.step(DT).unwrap();
        }
        let count =
            Mesh::step_group(std::slice::from_mut(&mut m), DT, &[settings(0)], &[enabled]).unwrap();
        assert_eq!(count, usize::from(enabled && !blocked));
        assert_eq!(count, hits.len());
        same(&m, &expected);
    }
}

#[test]
fn malformed_groups_and_unsynchronized_clocks_do_not_advance() {
    let mut meshes = [0, 1, 2].map(mesh);
    let s = [0, 1, 2].map(settings);
    let mut mixed = s;
    mixed[2].smc.model = SmcModel::Hertz;
    let fresh = meshes.clone();
    assert!(Mesh::group_contacts(&[], DT, &[], &[]).is_err());
    assert!(Mesh::group_contacts(&meshes, DT, &s[..2], &[false; 3]).is_err());
    assert!(Mesh::group_contacts(&meshes, DT, &s, &[false; 2]).is_err());
    assert!(Mesh::group_contacts(&meshes, DT, &mixed, &[false; 3]).is_err());
    assert!(Mesh::group_contacts(&meshes, 0., &s, &[false; 3]).is_err());
    assert!(Mesh::step_group(&mut [], DT, &[], &[]).is_err());
    assert!(Mesh::step_group(&mut meshes, DT, &s[..2], &[false; 3]).is_err());
    assert!(Mesh::step_group(&mut meshes, DT, &s, &[false; 2]).is_err());
    assert!(Mesh::step_group(&mut meshes, DT, &mixed, &[false; 3]).is_err());
    assert!(Mesh::step_group(&mut meshes, 0., &s, &[false; 3]).is_err());
    for (m, old) in meshes.iter().zip(&fresh) {
        same(m, old);
    }
    meshes[2].step(DT).unwrap();
    let before = meshes.clone();
    assert!(Mesh::group_contacts(&meshes, DT, &s, &[false; 3]).is_err());
    assert!(Mesh::step_group(&mut meshes, DT, &s, &[false; 3]).is_err());
    for (m, old) in meshes.iter().zip(&before) {
        same(m, old);
    }
}

#[test]
fn group_size_limit_applies_to_the_whole_batch() {
    let n = Mesh::MAX_GROUP_SIZE;
    let mut meshes = vec![Mesh::default(); n + 1];
    let s = vec![settings(0); n + 1];
    let flags = vec![false; n + 1];
    assert!(matches!(
        Mesh::group_contacts(&meshes, DT, &s, &flags),
        Err(Error::ContactLimit)
    ));
    assert_eq!(
        Mesh::step_group(&mut meshes, DT, &s, &flags),
        Err(Error::ContactLimit)
    );
    assert!(meshes.iter().all(|m| m.time() == 0.));
    assert_eq!(
        Mesh::step_group(&mut meshes[..n], DT, &s[..n], &flags[..n]).unwrap(),
        0
    );
    assert!(meshes[..n].iter().all(|m| m.time() == DT));
}

#[test]
fn massless_node_in_last_mesh_rolls_back_the_whole_group() {
    let mut meshes = [0, 1, 2].map(mesh);
    meshes[0].set_load(0, Vec3::X).unwrap();
    meshes[2].add_node(Vec3::Z, false).unwrap();
    let before = meshes.clone();
    let s = [0, 1, 2].map(settings);
    assert_eq!(
        Mesh::step_group(&mut meshes, DT, &s, &[true; 3]),
        Err(Error::MasslessNode)
    );
    for (m, old) in meshes.iter().zip(&before) {
        same(m, old);
    }
}

#[test]
fn group_report_matches_chrono_contact_callback() {
    check_report(FORWARD, false);
    check_report(REVERSE, false);
}

#[test]
fn scalar_group_report_matches_chrono_contact_callback() {
    check_report(FORWARD, true);
    check_report(REVERSE, true);
}

fn check_report(order: [usize; 3], scalar: bool) {
    let mut meshes = group(order, scalar);
    let surfaces = order.map(settings);
    // In scalar mode the depth and world-space witnesses round separately.
    let gap_tolerance = if scalar { 1e-10 } else { 1e-12 };
    let mut rows = match order {
        FORWARD => include_str!("shell-group-forces.csv"),
        REVERSE => include_str!("shell-group-reverse-forces.csv"),
        _ => unreachable!(),
    }
    .lines();
    assert_eq!(rows.clone().count(), 126);
    for step in 0..256 {
        let mut hits = Mesh::group_contacts(&meshes, DT, &surfaces, &[false; 3]).unwrap();
        assert!(hits.windows(2).all(|pair| pair[0].meshes < pair[1].meshes));
        // The C++ callback sorts by physical panel ID and reports the force
        // on the higher ID, even when the base was inserted last.
        if order == REVERSE {
            hits.reverse();
        }
        for hit in hits {
            let mut fields = rows.next().unwrap().split(',');
            let [a, b] = hit.meshes.map(|slot| order[slot]);
            for index in [step, a.min(b), a.max(b)] {
                assert_eq!(fields.next().unwrap().parse::<usize>().unwrap(), index);
            }
            let mut c = hit.contact;
            if a > b {
                std::mem::swap(&mut c.point_a, &mut c.point_b);
                c.normal = -c.normal;
                c.force = -c.force;
            }
            for (v, geometric) in [
                (c.point_a, 5e-8),
                (c.point_b, 5e-8),
                (c.force, 2e-6),
                (c.normal, 1e-7),
            ] {
                let tolerance = if scalar { 1e-11 } else { geometric };
                for actual in [v.x, v.y, v.z] {
                    let expected = fields.next().unwrap().parse::<f64>().unwrap();
                    assert!(
                        (actual - expected).abs() <= tolerance,
                        "order {order:?}, step {step}, {actual} vs {expected}"
                    );
                }
            }
            let depth = fields.next().unwrap().parse::<f64>().unwrap();
            let depth_tolerance = if scalar { 1e-11 } else { 5e-8 };
            assert!(c.depth < 0. && (c.depth - depth).abs() <= depth_tolerance);
            let gap = (c.point_b - c.point_a).dot(c.normal);
            assert!((gap - c.depth).abs() <= gap_tolerance);
            assert_eq!(
                c.effective_radius,
                fields.next().unwrap().parse::<f64>().unwrap()
            );
            assert!((c.normal.norm() - 1.).abs() < 1e-12);
            assert!(fields.next().is_none());
        }
        Mesh::step_group(&mut meshes, DT, &surfaces, &[false; 3]).unwrap();
    }
    assert!(rows.next().is_none());
}

#[test]
fn scalar_geometry_is_selected_per_pair_and_can_be_disabled() {
    let mut panels = [mesh(0), mesh(1), mesh(2)];
    let surfaces = [settings(0), settings(1), settings(2)];
    let flags = [false; 3];
    // Move the vertices off their exactly representable initial coordinates.
    Mesh::step_group(&mut panels, DT, &surfaces, &flags).unwrap();
    let query = |m: &[Mesh]| Mesh::group_contacts(m, DT, &surfaces, &flags).unwrap();
    let geometric = query(&panels);
    assert_eq!(geometric.len(), 2);
    panels[0].set_scalar_contacts(true);
    assert_eq!(query(&panels), geometric);
    panels[2].set_scalar_contacts(true);
    let mixed = query(&panels);
    assert_eq!(mixed.len(), 2);
    for (before, hit) in geometric.iter().zip(&mixed) {
        let [i, j] = hit.meshes;
        assert_eq!([i, j], before.meshes);
        let pair = panels[i]
            .contacts_with_materials(&panels[j], DT, surfaces[i], surfaces[j])
            .unwrap();
        assert_eq!(pair, [hit.contact]);
        assert_eq!(before != hit, j == 2);
    }
    panels[0].set_scalar_contacts(false);
    assert_eq!(query(&panels), geometric);
}

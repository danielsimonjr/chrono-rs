//! Compare swept BST self-contact with explicitly applied nodal forces.
use chrono_rs::{
    math::Vec3,
    physics::{Smc, SmcMaterial, SmcModel},
    shell::{BendingModel, Mesh, SelfContact, ShellContact},
    shell_material::Material,
};

const D: f64 = 1. / 32.;
const DT: f64 = 1. / 1024.;

fn hooke() -> SelfContact {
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
            gn: 0.,
            gt: 0.,
            ..SmcMaterial::default()
        },
        ..SelfContact::default()
    }
}

fn damped_hooke() -> SelfContact {
    let mut settings = hooke();
    settings.coefficients.gn = 2.;
    settings.coefficients.gt = 1.;
    settings
}

fn panels(adjacent: bool) -> Mesh {
    let mut m = Mesh::new(Vec3::ZERO);
    let tip = Vec3::Z * D;
    for p in [
        -Vec3::X - Vec3::Y,
        Vec3::X - Vec3::Y,
        Vec3::Y,
        tip,
        tip + (Vec3::X + Vec3::Z) * 0.5,
    ] {
        m.add_node(p, false).unwrap();
    }
    let last = if adjacent {
        0
    } else {
        m.add_node(tip + (Vec3::Y + Vec3::Z) * 0.5, false).unwrap()
    };
    let mat = Material::isotropic(1000., 0.).unwrap();
    for ids in [[0, 1, 2], [3, 4, last]] {
        m.add_triangle(ids, mat, 60., 0.1).unwrap();
    }
    m
}

fn parallel_panels() -> Mesh {
    let mut m = Mesh::new(Vec3::ZERO);
    for p in [
        -Vec3::X - Vec3::Y,
        Vec3::X - Vec3::Y,
        Vec3::Y,
        Vec3::new(-0.25, -0.25, D),
        Vec3::new(0.25, -0.25, D),
        Vec3::new(0., 0.25, D),
    ] {
        m.add_node(p, false).unwrap();
    }
    let mat = Material::isotropic(1000., 0.).unwrap();
    for ids in [[0, 1, 2], [3, 4, 5]] {
        m.add_triangle(ids, mat, 60., 0.1).unwrap();
    }
    m
}

fn sliding(mut m: Mesh) -> Mesh {
    for i in 3..6 {
        m.set_velocity(i, Vec3::new(0.25, 0., -0.125)).unwrap();
    }
    m
}

fn folded_strip() -> Mesh {
    let mut m = Mesh::new(Vec3::ZERO);
    for p in [
        Vec3::new(-1., -1., 0.),
        Vec3::new(1., -1., 0.),
        Vec3::Y,
        Vec3::new(1., -1., 0.5),
        Vec3::new(0., 1., 0.5),
        Vec3::Z * D,
    ] {
        m.add_node(p, false).unwrap();
    }
    let mat = Material::isotropic(1000., 0.).unwrap();
    // The two end faces can touch while the hinged middle faces bend.
    for ids in [[0, 1, 2], [2, 1, 3], [2, 3, 4], [4, 3, 5]] {
        m.add_triangle(ids, mat, 60., 0.1).unwrap();
    }
    m
}

fn same(a: &Mesh, b: &Mesh) {
    assert_eq!(a.time(), b.time());
    for id in 0..a.node_count() {
        let (p, q) = (a.node(id).unwrap(), b.node(id).unwrap());
        assert_eq!(p.load, q.load);
        assert!((p.position - q.position).norm() < 1e-12);
        assert!((p.velocity - q.velocity).norm() < 1e-12);
    }
}

fn momentum(m: &Mesh) -> Vec3 {
    (0..m.node_count()).fold(Vec3::ZERO, |p, i| {
        let n = m.node(i).unwrap();
        p + n.velocity * n.mass
    })
}

#[test]
fn one_swept_tip_transfers_equal_and_opposite_hooke_impulses() {
    let mut m = panels(false);
    let mut manual = m.clone();
    // Gap D and two sweeps D give 128 D = 4 N. The projection onto
    // the lower face has barycentric weights (1/4,1/4,1/2).
    // The upper witness at zero projects to (-D/3,-D/3,2D/3)
    // on the plane z=x+y+D, just outside the triangle.
    for (i, f) in [-1., -1., -2., 4. + 16. * D / 3., -8. * D / 3., -8. * D / 3.]
        .into_iter()
        .enumerate()
    {
        manual.set_load(i, Vec3::Z * f).unwrap();
    }
    manual.step(DT).unwrap();
    for i in 0..6 {
        manual.set_load(i, Vec3::ZERO).unwrap();
    }
    assert_eq!(m.step_with_self_contact(DT, hooke()).unwrap(), 1);
    same(&m, &manual);
    assert!(momentum(&m).norm() < 1e-12);
    m.step(DT).unwrap();
    manual.step(DT).unwrap();
    same(&m, &manual);
}

#[test]
fn slipping_tip_is_limited_by_coulomb_friction() {
    let mut m = panels(false);
    // Give the entire upper triangle +1 m/s without changing its shape.
    for id in 3..6 {
        let mass = m.node(id).unwrap().mass;
        m.set_load(id, Vec3::X * (mass / DT)).unwrap();
    }
    m.step(DT).unwrap();
    for id in 3..6 {
        m.set_load(id, Vec3::ZERO).unwrap();
    }
    let before = momentum(&m);
    let mut manual = m.clone();
    // Trial kt*dt*slip=4 N is limited to 0.5*4=2 N.
    let f = Vec3::new(-2., 0., 4.);
    let point = m.node(3).unwrap().position;
    manual
        .step_with_contacts(DT, &[(0, point, -f), (1, point - Vec3::Z * D, f)])
        .unwrap();
    assert_eq!(m.step_with_self_contact(DT, hooke()).unwrap(), 1);
    same(&m, &manual);
    assert!((momentum(&m) - before).norm() < 1e-12);
}

#[test]
fn queried_witnesses_and_damped_forces_reproduce_the_first_step() {
    let mut mesh = sliding(parallel_panels());
    let mut manual = mesh.clone();
    let hits: Vec<ShellContact> = mesh.self_contacts(DT, damped_hooke()).unwrap();
    assert_eq!(hits.len(), 3);
    // Each swept witness on the lower face coincides with a vertex of
    // the upper face. The opposing witness lies on the z = 0 plane.
    for i in 3..6 {
        let p = manual.node(i).unwrap().position;
        let hit = hits.iter().find(|hit| hit.point_a == p).unwrap();
        assert_eq!(hit.faces, [0, 1]);
        assert_eq!(hit.point_b, p - Vec3::Z * D);
        assert_eq!(hit.normal, Vec3::Z);
        assert_eq!(hit.depth, -D);
        assert_eq!(hit.effective_radius, 0.1);
        // Effective mass 1/2 gives Fn = 128 D + 2/2 * 0.125 and
        // Ft = -(4096 DT + 1/2) * 0.25, below the Coulomb cap.
        assert_eq!(hit.force, Vec3::new(-1.125, 0., 4.125));
    }
    same(&mesh, &manual);
    let mut loads = Vec::new();
    for hit in hits {
        loads.push((hit.faces[0], hit.point_a, -hit.force));
        loads.push((hit.faces[1], hit.point_b, hit.force));
    }
    manual.step_with_contacts(DT, &loads).unwrap();
    assert_eq!(mesh.step_with_self_contact(DT, damped_hooke()).unwrap(), 3);
    same(&mesh, &manual);
}

#[test]
fn hertz_radius_override_changes_only_the_force() {
    let mesh = panels(false);
    let mut settings = hooke();
    settings.smc.model = SmcModel::Hertz;
    let hits = mesh.self_contacts(DT, settings).unwrap();
    assert_eq!(hits.len(), 1);
    let hit = hits[0];
    assert_eq!(hit.effective_radius, 0.1);
    assert!(hit.force.z > 0.);
    // With explicit Hertz coefficients the force scales linearly with radius.
    settings.smc.effective_radius = Some(0.2);
    assert_eq!(
        mesh.self_contacts(DT, settings).unwrap(),
        [ShellContact {
            force: hit.force * 2.,
            ..hit
        }]
    );
}

#[test]
fn incident_faces_and_exact_tangency_skip_the_response() {
    for (adjacent, radius) in [(true, D), (false, D / 2.)] {
        let mut m = panels(adjacent);
        let mut free = m.clone();
        free.step(DT).unwrap();
        let mut settings = hooke();
        settings.sweep_radius = radius;
        assert!(m.self_contacts(DT, settings).unwrap().is_empty());
        assert_eq!(m.step_with_self_contact(DT, settings).unwrap(), 0);
        same(&m, &free);
    }
}

#[test]
fn failed_contact_step_leaves_time_loads_and_state_unchanged() {
    let mut m = panels(false);
    m.set_load(4, Vec3::Y).unwrap();
    let mut clean = m.clone();
    let mut bad = hooke();
    bad.sweep_radius = -D;
    assert!(m.self_contacts(DT, bad).is_err());
    assert!(m.step_with_self_contact(DT, bad).is_err());
    let mut bad = hooke();
    bad.coefficients.kn = f64::NAN;
    assert!(m.self_contacts(DT, bad).is_err());
    assert!(m.step_with_self_contact(DT, bad).is_err());
    for dt in [0., f64::NAN] {
        assert!(m.self_contacts(dt, hooke()).is_err());
    }
    for dt in [0., f64::MAX] {
        assert!(m.step_with_self_contact(dt, hooke()).is_err());
        same(&m, &clean);
    }
    assert_eq!(m.step_with_self_contact(DT, hooke()).unwrap(), 1);
    clean.step_with_self_contact(DT, hooke()).unwrap();
    same(&m, &clean);
}

#[test]
fn automatic_response_matches_chrono_smc_at_both_witnesses() {
    check_response(false);
}

#[test]
fn scalar_response_matches_chrono_smc_at_both_witnesses() {
    check_response(true);
}

fn check_response(scalar: bool) {
    let csv = include_str!("shell-smc.csv");
    let tolerance = if scalar { 1e-11 } else { 1e-9 };
    assert_eq!(csv.lines().count(), 24);
    for row in csv.lines() {
        let (model, fields) = row.split_once(',').unwrap();
        let model = match model {
            "hooke" => SmcModel::Hooke,
            "hertz" => SmcModel::Hertz,
            "plainCoulomb" => SmcModel::PlainCoulomb,
            "flores" => SmcModel::Flores,
            _ => unreachable!(),
        };
        let data: Vec<f64> = fields.split(',').map(|s| s.parse().unwrap()).collect();
        let velocity = Vec3::new(data[1], 0., data[2]);
        let expected = Vec3::new(data[3], data[4], data[5]);
        let mut mesh = panels(false);
        mesh.set_scalar_contacts(scalar);
        for id in 3..6 {
            let mass = mesh.node(id).unwrap().mass;
            mesh.set_load(id, velocity * (mass / DT)).unwrap();
        }
        mesh.step(DT).unwrap();
        for id in 3..6 {
            mesh.set_load(id, Vec3::ZERO).unwrap();
        }
        let settings = SelfContact {
            sweep_radius: D,
            smc: Smc {
                model,
                use_material_properties: data[0] == 1.,
                ..Smc::default()
            },
            ..SelfContact::default()
        };
        let before = momentum(&mesh);
        assert_eq!(mesh.step_with_self_contact(DT, settings).unwrap(), 1);
        let mut lower = Vec3::ZERO;
        for id in 0..3 {
            let node = mesh.node(id).unwrap();
            lower += node.velocity * (node.mass / DT);
        }
        assert!((lower + expected).norm() < tolerance, "{row}: {lower:?}");
        assert!((momentum(&mesh) - before).norm() < 1e-12);
    }
}

#[test]
fn distinct_nodes_at_the_same_position_do_not_create_adjacency() {
    let mut m = Mesh::new(Vec3::ZERO);
    let corner = -Vec3::X - Vec3::Y;
    for p in [
        corner,
        Vec3::X - Vec3::Y,
        Vec3::Y,
        Vec3::Z * D,
        Vec3::new(0.5, 0., 0.5 + D),
        corner,
    ] {
        m.add_node(p, false).unwrap();
    }
    for ids in [[0, 1, 2], [3, 4, 5]] {
        m.add_triangle(ids, Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
            .unwrap();
    }
    assert!(m.step_with_self_contact(DT, hooke()).unwrap() > 0);
}

#[test]
fn invalid_velocity_preserves_node_state() {
    let mut m = Mesh::new(Vec3::ZERO);
    let free = m.add_node(Vec3::ZERO, false).unwrap();
    let fixed = m.add_node(Vec3::X, true).unwrap();
    m.set_velocity(free, Vec3::Y).unwrap();
    assert!(m.set_velocity(free, Vec3::new(f64::NAN, 0., 0.)).is_err());
    assert!(m.set_velocity(fixed, Vec3::X).is_err());
    assert!(m.set_velocity(2, Vec3::Z).is_err());
    assert_eq!(m.node(free).unwrap().velocity, Vec3::Y);
    assert_eq!(m.node(fixed).unwrap().velocity, Vec3::ZERO);
}

#[test]
fn restoring_exact_bending_matches_the_default() {
    let mut initial = folded_strip();
    let mut reset = initial.clone();
    reset.set_bending_model(BendingModel::Chrono);
    reset.set_bending_model(BendingModel::Exact);
    for _ in 0..32 {
        initial.step_with_self_contact(DT, hooke()).unwrap();
        reset.step_with_self_contact(DT, hooke()).unwrap();
    }
    same(&initial, &reset);
}

#[test]
fn free_panel_and_folded_strip_trajectories_match_chrono_smc() {
    check_trajectories(false);
}

#[test]
fn scalar_free_panel_and_folded_strip_trajectories_match_chrono_smc() {
    check_trajectories(true);
}

fn check_trajectories(scalar: bool) {
    // Bullet rounds the depth and both world-space witnesses independently.
    let gap_tolerance = if scalar { 3e-9 } else { 1e-12 };
    let mut folded = folded_strip();
    folded.set_bending_model(BendingModel::Chrono);
    for (fixture, mut mesh, settings, position_tolerance) in [
        (
            include_str!("shell-self-contact.csv"),
            panels(false),
            hooke(),
            1e-9,
        ),
        (
            include_str!("shell-self-contact-slide.csv"),
            sliding(panels(false)),
            hooke(),
            1e-9,
        ),
        (
            include_str!("shell-self-contact-fold.csv"),
            folded,
            hooke(),
            1e-9,
        ),
        (
            include_str!("shell-self-contact-multi.csv"),
            sliding(parallel_panels()),
            damped_hooke(),
            2e-9,
        ),
    ] {
        mesh.set_scalar_contacts(scalar);
        let before = momentum(&mesh);
        let mut active = 0;
        assert_eq!(fixture.lines().count(), 256);
        for (step, row) in fixture.lines().enumerate() {
            let mut fields = row.split(',');
            assert_eq!(fields.next().unwrap().parse::<usize>().unwrap(), step);
            let hits = mesh.self_contacts(DT, settings).unwrap();
            for hit in &hits {
                let projected = (hit.point_b - hit.point_a).dot(hit.normal);
                assert!((hit.normal.norm() - 1.).abs() < 1e-12, "step {step}");
                assert!(
                    hit.depth < 0. && (projected - hit.depth).abs() < gap_tolerance,
                    "step {step}"
                );
                assert_eq!(hit.effective_radius, 0.1);
            }
            let count = mesh.step_with_self_contact(DT, settings).unwrap();
            assert_eq!(hits.len(), count, "step {step}");
            assert_eq!(
                count,
                fields.next().unwrap().parse::<usize>().unwrap(),
                "step {step}"
            );
            active += usize::from(count > 0);
            for i in 0..6 {
                let node = mesh.node(i).unwrap();
                for (v, geometric) in [(node.position, position_tolerance), (node.velocity, 1e-8)] {
                    let tolerance = if scalar { 1e-11 } else { geometric };
                    for actual in [v.x, v.y, v.z] {
                        let expected = fields.next().unwrap().parse::<f64>().unwrap();
                        assert!(
                            (actual - expected).abs() <= tolerance,
                            "step {step}, node {i}, {actual} vs {expected}"
                        );
                    }
                }
            }
            assert!(fields.next().is_none());
            assert!((momentum(&mesh) - before).norm() < 1e-12);
        }
        assert!(active > 1 && active < 256);
        assert_eq!(mesh.step_with_self_contact(DT, settings).unwrap(), 0);
    }
}

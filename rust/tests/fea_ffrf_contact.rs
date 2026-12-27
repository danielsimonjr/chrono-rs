//! Replay fea-ffrf-contact.{csv,txt} (src/tests/rust/fea-ffrf-contact.sh): the contact node clouds, the bounding box and
//! the internal state of ChFfrfBody (ChFfrfBody.h) on a fixed floor and under a free box in ChSystemSMC. The body runs from
//! its own state for 60 steps; the free box, which is a ChBody, takes the compiled state of each step.
use chrono_rs::{
    chrono_io::checkpoint_block::{CheckpointEntry, CheckpointReader, CheckpointWriter},
    ffrf::body::{Body, ContactMaterial, ContactSettings},
    ffrf::reduction::ReductionResult,
    math::{Frame, Quat, Vec3},
    physics::{HertzMaterial, Material, PhysicalSmcLaw, Smc, SmcMaterial},
    timestepper::{Integrable, Timestepper, TimestepperKind},
};
use std::collections::HashMap;

/// Relative to the largest magnitude of each kind of record: the points in m, normals and forces of the contacts
/// (measured 2.3e-16 and 1.5e-13), and the states (7.4e-13).
const CONTACT_TOLERANCE: f64 = 1e-12;
const STATE_TOLERANCE: f64 = 5e-12;
const DT: f64 = 1e-3;

type Rows = HashMap<(u32, u32, u32), Vec<Vec<f64>>>;

fn fixture(name: &str) -> String {
    std::fs::read_to_string(format!("{}/tests/{name}", env!("CARGO_MANIFEST_DIR"))).unwrap()
}

fn rows() -> Rows {
    let mut out: Rows = HashMap::new();
    for line in fixture("fea-ffrf-contact.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        out.entry((v[0] as u32, v[1] as u32, v[2] as u32))
            .or_default()
            .push(v[3..].to_vec());
    }
    out
}

fn body(m: u32) -> Body {
    let name = ["fea-ffrf-body-xyz.json", "fea-ffrf-body-rot.json"][m as usize];
    let model = ReductionResult::read_file(name, fixture(name).as_bytes())
        .unwrap()
        .model;
    let mut body = Body::new(model).unwrap();
    body.set_gravity(Vec3::new(0.3, -0.2, -9.81)).unwrap();
    body
}

fn vector(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn frame(v: &[f64]) -> Frame {
    Frame::new(vector(v), Quat::new(v[3], v[4], v[5], v[6]))
}

fn material(v: &[f64]) -> ContactMaterial {
    ContactMaterial {
        material: Material {
            friction: Some(v[0]),
            restitution: Some(v[1]),
            ..Material::default()
        },
        hertz: HertzMaterial {
            young: v[2],
            poisson: v[3],
        },
        smc: SmcMaterial {
            kn: v[4],
            gn: v[5],
            kt: v[6],
            gt: v[7],
            ..SmcMaterial::default()
        },
    }
}

fn settings(law: u32) -> (ContactSettings, Option<PhysicalSmcLaw>) {
    let smc = Smc {
        use_material_properties: law == 0,
        ..Smc::default()
    };
    let settings = ContactSettings {
        smc,
        envelope: 0.02,
        margin: 0.005,
    };
    let laws = [
        None,
        Some(PhysicalSmcLaw::Hooke),
        Some(PhysicalSmcLaw::Hertz),
    ];
    (settings, laws[law as usize])
}

/// The largest error over the scale, which must stay in the bound.
fn compare(label: &str, actual: &[f64], expected: &[f64], tolerance: f64, scale: f64) -> f64 {
    assert_eq!(actual.len(), expected.len(), "{label}");
    let pairs = actual.iter().zip(expected);
    let worst = pairs.map(|(a, e)| (a - e).abs()).fold(0., f64::max) / scale;
    assert!(
        worst <= tolerance,
        "{label}: {worst:e}\n{actual:?}\n{expected:?}"
    );
    worst
}

fn largest(v: &[f64]) -> f64 {
    v.iter().fold(1e-300, |s, x| s.max(x.abs()))
}

fn aabb(body: &Body) -> Vec<f64> {
    let b = body.total_aabb();
    [b.min, b.max]
        .iter()
        .flat_map(|p| [p.x, p.y, p.z])
        .collect()
}

/// The body of a scene with its two surfaces and boxes, at the compiled initial state.
fn scene(m: u32, law: u32, rows: &Rows, worst: &mut [f64; 5]) -> Body {
    let s = &rows[&(m, law, 0)][0];
    let first = &rows[&(m, law, 1)][0];
    let mut body = body(m);
    let boxes = &rows[&(m, law, 7)][0];
    let mut check = |body: &Body, k: usize| {
        let e = &boxes[6 * k..6 * k + 6];
        worst[3] = worst[3].max(compare("box", &aabb(body), e, 1e-14, largest(e)));
    };
    check(&body, 0);
    // The settings may follow the first surface.
    assert_eq!(
        body.add_contact_node_cloud(material(&s[30..]), 0.04, &[]),
        Ok(0)
    );
    let (settings, law) = settings(law);
    body.set_contact(settings, law).unwrap();
    check(&body, 1);
    assert_eq!(
        body.add_contact_node_cloud(material(&s[38..]), 0.06, &[0]),
        Ok(1)
    );
    check(&body, 2);
    for b in 0..2 {
        let v = &s[11 * b..];
        let id = body.add_contact_box(&frame(&v[4..]), vector(v), v[3], material(&s[22..]));
        assert_eq!(id, Ok(b));
    }
    let (np, nv) = (body.num_positions(), body.num_velocities());
    body.state_scatter(
        &first[2..2 + np],
        &first[2 + np..2 + np + nv],
        first[1],
        true,
    );
    body
}

#[test]
fn contacts_match_chrono() {
    let rows = rows();
    // Contacts (geometry, forces), states, bounding boxes and frames, then the numbers of contacts.
    let mut worst = [0_f64; 5];
    let mut total = 0_usize;
    for m in 0..2 {
        for law in 0..3 {
            let mut body = scene(m, law, &rows, &mut worst);
            let states = &rows[&(m, law, 1)];
            let (np, nv) = (body.num_positions(), body.num_velocities());
            let reports = &rows[&(m, law, 3)];
            let totals = &rows[&(m, law, 2)];
            let force_scale = reports
                .iter()
                .map(|r| largest(&r[15..18]))
                .fold(0., f64::max);
            let speed = states
                .iter()
                .map(|s| largest(&s[2 + np..2 + np + nv]))
                .fold(0., f64::max);
            let reaction = states
                .iter()
                .map(|s| largest(&s[2 + np + nv..8 + np + nv]))
                .fold(force_scale, f64::max);
            for k in 1..states.len() {
                let free = &states[k - 1][8 + np + nv..];
                body.move_contact_box(1, &frame(free), vector(&free[7..]), vector(&free[10..]))
                    .unwrap();
                body.compute_contacts(DT).unwrap();
                let mut contacts = body.contacts().to_vec();
                contacts.sort_by_key(|c| (c.contact_box, c.cloud, c.node));
                let expected: Vec<_> = reports.iter().filter(|r| r[0] == k as f64).collect();
                assert_eq!(contacts.len(), expected.len(), "{m} {law} step {k}");
                let mut sum = [Vec3::ZERO; 2];
                for (c, e) in contacts.iter().zip(expected) {
                    let id = [c.cloud, c.node, c.contact_box].map(|i| i as f64);
                    assert_eq!(id, e[1..4], "{m} {law} step {k}");
                    let mut geometry = Vec::new();
                    for p in [c.point_surface, c.point_box, c.normal] {
                        geometry.extend(p);
                    }
                    geometry.extend([c.distance, c.effective_radius]);
                    let label = format!("{m} {law} step {k} contact {id:?}");
                    let error = compare(&label, &geometry, &e[4..15], CONTACT_TOLERANCE, 1.);
                    worst[0] = worst[0].max(error);
                    let error =
                        compare(&label, &c.force, &e[15..18], CONTACT_TOLERANCE, force_scale);
                    worst[1] = worst[1].max(error);
                    sum[c.contact_box] += vector(&c.force);
                    total += 1;
                }
                let sum: Vec<_> = sum.iter().flat_map(|f| [f.x, f.y, f.z]).collect();
                let label = format!("{m} {law} step {k} sum");
                compare(
                    &label,
                    &sum,
                    &totals[k - 1][2..8],
                    CONTACT_TOLERANCE,
                    force_scale,
                );

                let kind = TimestepperKind::EulerImplicitLinearized;
                let mut stepper = Timestepper::new(kind, body).unwrap();
                stepper.set_recovery_speed(Some(0.6)).unwrap();
                stepper.advance(DT).unwrap();
                body = stepper.into_integrable();
                let (mut x, mut v, mut l) = (vec![0.; np], vec![0.; nv], [0.; 6]);
                let time = body.state_gather(&mut x, &mut v);
                body.state_gather_reactions(&mut l);
                let after = &states[k];
                assert!((time - after[1]).abs() < 1e-14);
                let label = format!("{m} {law} state {k}");
                for error in [
                    compare(&label, &x, &after[2..2 + np], STATE_TOLERANCE, 1.),
                    compare(
                        &label,
                        &v,
                        &after[2 + np..2 + np + nv],
                        STATE_TOLERANCE,
                        speed,
                    ),
                    compare(
                        &label,
                        &l,
                        &after[2 + np + nv..8 + np + nv],
                        STATE_TOLERANCE,
                        reaction,
                    ),
                ] {
                    worst[2] = worst[2].max(error);
                }
                if let Some(e) = rows[&(m, law, 4)].iter().find(|r| r[0] == k as f64) {
                    let mut actual = aabb(&body);
                    for s in 0..body.num_contact_surfaces() {
                        for i in 0..body.contact_node_cloud(s).unwrap().0.len() {
                            let surface = body.contact_surface(s).unwrap();
                            let f = surface.contactable(i).unwrap().collision_model_frame();
                            let (p, q) = (f.position, f.rotation);
                            actual.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
                        }
                    }
                    let error = compare("frames", &actual, &e[1..], STATE_TOLERANCE, 1.);
                    worst[4] = worst[4].max(error);
                }
            }
        }
    }
    assert_eq!(
        total,
        rows.iter()
            .filter(|(k, _)| k.2 == 3)
            .map(|(_, r)| r.len())
            .sum()
    );
    println!(
        "fea_ffrf_contact: {total} contacts, errors {:e} geometry, {:e} force, {:e} state, {:e} box, {:e} frames",
        worst[0], worst[1], worst[2], worst[3], worst[4]
    );
}

fn numbers(entries: &[CheckpointEntry]) -> Vec<f64> {
    let number = |e: &CheckpointEntry| match e {
        CheckpointEntry::Number(v) => *v,
        CheckpointEntry::Bytes(_) => panic!("bytes"),
    };
    entries.iter().map(number).collect()
}

#[test]
fn internal_state_matches_chrono() {
    let rows = rows();
    let mut worst = 0_f64;
    for m in 0..2 {
        for law in 0..3 {
            let mut body = body(m);
            assert!(body.supports_checkpoint());
            let state = &rows[&(m, law, 1)][40];
            let (np, nv) = (body.num_positions(), body.num_velocities());
            body.state_scatter(
                &state[2..2 + np],
                &state[2 + np..2 + np + nv],
                state[1],
                true,
            );
            body.state_scatter_acceleration(&rows[&(m, law, 8)][0]);
            let expected = &rows[&(m, law, 5)][0];
            let mut writer = CheckpointWriter::default();
            body.save_internal_state(&mut writer).unwrap();
            let saved = numbers(writer.entries());
            worst = worst.max(compare("saved", &saved, expected, 1e-14, largest(expected)));

            let rates = |body: &Body| -> Vec<f64> {
                let nodes = body.boundary_nodes().iter();
                nodes
                    .flat_map(|n| {
                        let (w, a) = (n.angular_velocity, n.angular_acceleration);
                        [w.x, w.y, w.z, a.x, a.y, a.z]
                    })
                    .collect()
            };
            let reader = |values: &[f64]| {
                CheckpointReader::new(values.iter().map(|&v| CheckpointEntry::Number(v)).collect())
            };
            // Another state first, so that the block gives the rates.
            body.state_scatter_acceleration(&vec![0.; nv]);
            body.load_internal_state(&mut reader(expected)).unwrap();
            if m == 1 {
                let e = &rows[&(m, law, 6)][0];
                worst = worst.max(compare("rates", &rates(&body), e, 1e-14, largest(e)));
            }
            let kept = body.boundary_nodes().to_vec();
            let mut cut = expected.clone();
            cut.pop();
            let mut other = expected.clone();
            other[0] += 1.;
            let mut elements = expected.clone();
            elements[1] = 1.;
            let mut long = expected.clone();
            long.push(0.);
            let mut bad = vec![cut, other, elements, long];
            if m == 1 {
                let mut nan = expected.clone();
                nan[7] = f64::NAN;
                bad.push(nan);
            }
            for values in bad {
                let mut reader = reader(&values);
                assert!(body.load_internal_state(&mut reader).is_err());
                assert_eq!(reader.position(), 0);
                assert_eq!(body.boundary_nodes(), kept);
            }
        }
    }
    println!("fea_ffrf_contact internal state: largest error {worst:e}");
}

#[test]
fn refusals_match_chrono_and_change_nothing() {
    let messages = fixture("fea-ffrf-contact.txt");
    let soft = ContactMaterial::default();
    for m in 0..2 {
        let mut body = body(m);
        let mut refused = 0;
        for line in messages.lines() {
            let (label, message) = line.split_once('\t').unwrap();
            let Some(label) = label.strip_prefix(&format!("{m} ")) else {
                continue;
            };
            let (radius, nodes): (f64, &[usize]) = match label {
                "zero" => (0., &[]),
                "nan" => (f64::NAN, &[]),
                "range" => (0.01, &[100]),
                "repeated" => (0.01, &[1, 0, 1]),
                _ => panic!("{label}"),
            };
            let error = body
                .add_contact_node_cloud(soft, radius, nodes)
                .unwrap_err();
            assert_eq!(error.to_string(), message);
            refused += 1;
        }
        assert_eq!((refused, body.num_contact_surfaces()), (4, 0));
        for radius in [-1., f64::INFINITY, 1e300, 1e-60] {
            assert!(body.add_contact_node_cloud(soft, radius, &[]).is_err());
        }
        let mut wrong = soft;
        wrong.hertz.young = -1.;
        assert!(body.add_contact_node_cloud(wrong, 0.1, &[]).is_err());
        let place = Frame::new(Vec3::ZERO, Quat::IDENTITY);
        let side = Vec3::new(1., 1., 1.);
        let far = Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY);
        assert!(body.add_contact_box(&far, side, 1., soft).is_err());
        assert!(body.add_contact_box(&place, side * 0., 1., soft).is_err());
        assert!(body.add_contact_box(&place, side, 0., soft).is_err());
        assert!(body.add_contact_box(&place, side, 1., wrong).is_err());
        assert!(body
            .move_contact_box(0, &place, Vec3::ZERO, Vec3::ZERO)
            .is_err());
        assert_eq!(body.add_contact_box(&place, side, 1., soft), Ok(0));
        let bad = Vec3::new(f64::INFINITY, 0., 0.);
        assert!(body.move_contact_box(0, &place, bad, Vec3::ZERO).is_err());
        assert!(body
            .move_contact_box(0, &far, Vec3::ZERO, Vec3::ZERO)
            .is_err());
        let node = body.boundary_nodes()[0].position;
        let place = Frame::new(node, Quat::IDENTITY);
        body.move_contact_box(0, &place, Vec3::ZERO, Vec3::ZERO)
            .unwrap();
        body.add_contact_node_cloud(soft, 0.1, &[]).unwrap();
        for dt in [0., -1e-3, f64::NAN] {
            assert!(body.compute_contacts(dt).is_err());
        }
        // Clearing the surfaces takes the contacts and their forces away.
        assert!(!body.compute_contacts(DT).unwrap().is_empty());
        let free = |body: &mut Body| {
            let mut r = vec![0.; body.num_velocities()];
            body.load_residual_f(&mut r, 1.);
            r
        };
        let loaded = free(&mut body);
        body.clear_contact_surfaces();
        assert!(body.contacts().is_empty() && body.num_contact_surfaces() == 0);
        assert!(free(&mut body) != loaded);
        assert!(body.compute_contacts(DT).unwrap().is_empty());
        // Without set_contact the settings are those of ChSystemSMC. A node beside a corner feels the margin of the box.
        let corner = Frame::new(
            node + side * 0.5 + Vec3::new(0.03, 0.03, 0.03),
            Quat::IDENTITY,
        );
        let beside = |margin: Option<f64>| {
            let mut body = self::body(m);
            if let Some(margin) = margin {
                let settings = ContactSettings {
                    smc: Smc::default(),
                    envelope: 0.,
                    margin,
                };
                body.set_contact(settings, None).unwrap();
            }
            body.add_contact_box(&corner, side, 1., soft).unwrap();
            body.add_contact_node_cloud(soft, 0.1, &[0]).unwrap();
            let found = body.compute_contacts(DT).unwrap().to_vec();
            assert_eq!(found.len(), 1);
            found
        };
        assert_eq!(beside(None), beside(Some(0.01)));
        assert_ne!(beside(None), beside(Some(0.02)));
        let mut settings = settings(0).0;
        settings.envelope = -1.;
        assert!(body.set_contact(settings, None).is_err());
    }
}

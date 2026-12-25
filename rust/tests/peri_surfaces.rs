//! One contact surface per matter, from src/tests/rust/peri-surfaces.sh:
//! ChMatterPeriBB matters with their own ChContactMaterialNSC in one
//! ChPeridynamics, with Bullet contact and PSOR.
use chrono_rs::{
    math::Vec3,
    peridynamics::{Contact, Error, Material, Matter, Node, Part, System},
    physics::{contact_material::ContactMaterialNsc, Nsc},
};

/// Absolute tolerance of positions (m), velocities (m/s), gaps (m),
/// normals and impulses (N s): both sides solve the same isolated contacts
/// to the PSOR tolerance 1e-12.
const TOL: f64 = 1e-12;
const DT: f64 = 1. / 128.;
const SPACING: f64 = 0.125;
/// Fill factors (horizon, collision radius) of the kinds A, B and C.
const FACTORS: [[f64; 2]; 3] = [[1.5, 0.5], [0.8, 0.6], [2., 0.3]];
const SETTINGS: Contact = Contact {
    radius: 1. / 16.,
    material: Nsc {
        friction: 0.,
        restitution: 0.,
        bounce_threshold: DT,
        recovery: 1.,
        max_recovery_speed: 0.,
    },
};

fn surface(
    mu: f32,
    e: f32,
    compliance: f32,
    compliance_t: f32,
    damping: f32,
) -> ContactMaterialNsc {
    let mut s = ContactMaterialNsc::default();
    s.friction.static_friction = mu;
    s.friction.sliding_friction = mu;
    s.friction.restitution = e;
    s.compliance = compliance;
    s.compliance_t = compliance_t;
    s.dampingf = damping;
    s
}

/// One seeded node: its matter (`None` for no matter), its fill kind, its x
/// position (m), mass (kg) and velocity (m/s).
struct Seed {
    matter: Option<usize>,
    kind: usize,
    x: f64,
    mass: f64,
    velocity: Vec3,
}

fn seeds(scene: usize) -> Vec<Seed> {
    let mut seeds = Vec::new();
    let mut pair = |a: Option<usize>, b: usize, x: f64, va: [f64; 3], vb: [f64; 3]| {
        let v = |v: [f64; 3]| Vec3::new(v[0], v[1], v[2]);
        seeds.push(Seed {
            matter: a,
            kind: a.unwrap_or(0),
            x: x - 0.12,
            mass: 1.,
            velocity: v(va),
        });
        seeds.push(Seed {
            matter: Some(b),
            kind: b,
            x: x + 0.12,
            mass: 2.,
            velocity: v(vb),
        });
    };
    match scene {
        0 => {
            pair(Some(0), 1, 0., [0.6, 0.5, 0.], [-0.6, -0.2, 0.]);
            pair(Some(0), 1, 2., [0.6, 0.05, 0.], [-0.6, 0., 0.03]);
            pair(Some(1), 1, 4., [0.6, 0.4, 0.], [-0.6, -0.3, 0.]);
            pair(None, 0, 6., [0.6, 0., 0.], [-0.6, 0., 0.]);
            // Filled into B with the factors of A, then added to A.
            seeds[4].kind = 0;
        }
        1 => {
            pair(Some(0), 1, 0., [0.6, 0.5, 0.], [-0.6, -0.2, 0.]);
            pair(Some(0), 0, 2., [0.6, 0.3, 0.], [-0.6, 0., 0.1]);
        }
        _ => {
            pair(Some(0), 1, 0., [0.6, 0.5, 0.], [-0.6, -0.2, 0.]);
            pair(Some(0), 2, 2., [0.6, 0.4, 0.], [-0.6, -0.1, 0.]);
            pair(Some(1), 2, 4., [0.6, 0.2, 0.], [-0.6, -0.3, 0.]);
        }
    }
    seeds
}

fn surfaces(scene: usize) -> Vec<ContactMaterialNsc> {
    let mut s = if scene == 1 {
        vec![
            surface(0.4, 0., 2e-5, 1e-5, 0.05),
            surface(0.25, 0.5, 3e-5, 4e-5, 0.02),
        ]
    } else {
        vec![
            surface(0.3, 0.6, 0., 0., 0.),
            surface(0.7, 0.45, 0., 0., 0.),
        ]
    };
    if scene == 2 {
        s.push(surface(0.5, 0.8, 0., 0., 0.));
    }
    s
}

fn system(scene: usize, surfaces: Vec<ContactMaterialNsc>) -> System {
    let seeds = seeds(scene);
    let nodes = seeds
        .iter()
        .map(|s| Node {
            position: Vec3::X * s.x,
            velocity: s.velocity,
            volume: 1. / 512.,
            fixed: false,
            boundary: true,
        })
        .collect();
    let masses = seeds.iter().map(|s| s.mass).collect();
    let mut parts: Vec<Part> = (0..surfaces.len())
        .map(|k| Part {
            // ChMatterPeriBB defaults; no bond forms.
            matter: Matter::Brittle(Material {
                young: 150.,
                density: 1.,
                damping: 0.001,
                max_stretch: 1e30,
            }),
            nodes: Vec::new(),
            horizon: Some(FACTORS[k][0] * SPACING),
        })
        .collect();
    for (i, s) in seeds.iter().enumerate() {
        if let Some(k) = s.matter {
            parts[k].nodes.push(i);
        }
    }
    if scene == 0 {
        // The shared node joins A after B: A is still its first part.
        parts[0].nodes.push(4);
    }
    let radii = seeds.iter().map(|s| FACTORS[s.kind][1] * SPACING).collect();
    let mut model = System::new_composite(nodes, masses, parts, 0.1875, Vec3::ZERO).unwrap();
    assert!(model.bonds().is_empty());
    model.set_contact(SETTINGS, &[]).unwrap();
    model.set_fragment_envelopes([0., DT, DT / 2.]).unwrap();
    model.set_surfaces(surfaces, radii).unwrap();
    model
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("peri-surfaces.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

#[test]
fn surfaces_per_matter_match_cpp_for_50_steps() {
    let rows = rows();
    assert_eq!(rows.len(), 3 * 51);
    let mut worst = 0f64;
    let mut hits_seen = [0usize; 3];
    for scene in 0..3 {
        let mut model = system(scene, surfaces(scene));
        for step in 0..=50 {
            let row = &rows[51 * scene + step];
            if step > 0 {
                model.step(DT, &[]).unwrap();
            }
            let n = model.nodes().len();
            assert_eq!(row[..3], [scene as f64, step as f64, n as f64]);
            for (j, node) in model.nodes().iter().enumerate() {
                for (v, at) in [(node.position, 3 + 6 * j), (node.velocity, 6 + 6 * j)] {
                    let e = Vec3::new(row[at], row[at + 1], row[at + 2]);
                    worst = worst.max((v - e).norm());
                    assert!(
                        (v - e).norm() <= TOL,
                        "scene {scene} step {step} node {j}: {v:?} vs {e:?}"
                    );
                }
            }
            let mut hits = model.impacts().to_vec();
            hits.sort_by_key(|h| (h.a, h.b));
            let at = 3 + 6 * n;
            assert_eq!(row[at], hits.len() as f64, "scene {scene} step {step}");
            assert_eq!(row.len(), at + 1 + 9 * hits.len());
            for (h, e) in hits.iter().zip(row[at + 1..].as_chunks::<9>().0) {
                assert_eq!([h.a as f64, h.b as f64], e[..2]);
                let errors = [
                    (h.penetration + e[2]).abs(),
                    (h.normal - Vec3::new(e[3], e[4], e[5])).norm(),
                    (h.impulse - Vec3::new(e[6], e[7], e[8])).norm(),
                ];
                worst = errors.into_iter().fold(worst, f64::max);
                assert!(
                    errors.iter().all(|x| *x <= TOL),
                    "scene {scene} step {step} pair {:?}: {errors:?}",
                    (h.a, h.b)
                );
            }
            hits_seen[scene] += hits.len();
        }
    }
    eprintln!("largest error {worst:e}");
    assert!(hits_seen.iter().all(|&n| n > 0), "{hits_seen:?}");
}

/// Two two-node fragments of peri-composite.sh scene 0, one per matter.
fn fragments() -> System {
    let mut nodes = Vec::new();
    for k in 0..2 {
        let x = (2. * k as f64 - 1.) * 5. / 64.;
        for j in 0..2 {
            nodes.push(Node {
                position: Vec3::new(x, 0.25 + j as f64 * 5. / 32., 0.),
                velocity: Vec3::new(0.5 - k as f64, [[-2., -1.], [-1.6, -1.4]][k][j], 0.),
                volume: 1. / 512.,
                fixed: false,
                boundary: true,
            });
        }
    }
    let part = |young: f64, damping: f64, max_stretch: f64, nodes: Vec<usize>| Part {
        matter: Matter::Brittle(Material {
            young,
            density: 1.,
            damping,
            max_stretch,
        }),
        nodes,
        horizon: None,
    };
    let parts = vec![
        part(128., 0., 0.02, vec![0, 1]),
        part(512., 0.01, 0.5, vec![2, 3]),
    ];
    let mut model =
        System::new_composite(nodes, vec![1., 1., 2., 2.], parts, 3. / 16., Vec3::ZERO).unwrap();
    let contact = Contact {
        radius: 1. / 16.,
        material: Nsc {
            friction: 0.,
            restitution: 0.75,
            ..SETTINGS.material
        },
    };
    model.set_contact(contact, &[]).unwrap();
    model
        .set_fragment_envelopes([1. / 32., DT, DT / 2.])
        .unwrap();
    model
}

/// The same surface on every matter and the radius of the contact on every
/// node is the contact of one material, bit for bit: the envelope
/// h/2 - r = 0.09375 - 0.0625 m is the configured node envelope.
#[test]
fn one_surface_for_all_matters_is_the_single_contact() {
    let mut plain = fragments();
    let mut surfaced = fragments();
    surfaced
        .set_surfaces(vec![surface(0., 0.75, 0., 0., 0.); 2], vec![1. / 16.; 4])
        .unwrap();
    // GetContactMaterial: none before the matters have their own surfaces.
    assert!(plain.surfaces().is_empty());
    assert_eq!(surfaced.surfaces(), [surface(0., 0.75, 0., 0., 0.); 2]);
    let mut hits = 0;
    for _ in 0..50 {
        plain.step(DT, &[]).unwrap();
        surfaced.step(DT, &[]).unwrap();
        assert_eq!(plain.nodes(), surfaced.nodes());
        assert_eq!(plain.impacts(), surfaced.impacts());
        hits += plain.impacts().len();
    }
    assert!(hits > 0);
}

/// The composite of scene 0 decides the numbers: the shared node 4 takes
/// the surface of A, its first matter (friction min(0.3, 0.7)), and moves
/// differently without A (min(0.7, 0.7)); raising the friction of A to that
/// of B changes the sliding pair 0-1; the node of no matter (6) crosses
/// node 7 without a contact.
#[test]
fn surfaces_and_the_first_matter_rule_change_the_result() {
    let rows = rows();
    let reference = &rows[50];
    let run = |mut model: System| {
        for _ in 0..50 {
            model.step(DT, &[]).unwrap();
        }
        model.nodes().to_vec()
    };
    let differs = |nodes: &[Node], i: usize| {
        let at = 3 + 6 * i;
        let v = Vec3::new(reference[at + 3], reference[at + 4], reference[at + 5]);
        (nodes[i].velocity - v).norm() > 1e-6
    };
    let nodes = run(system(0, surfaces(0)));
    assert!(!differs(&nodes, 0) && !differs(&nodes, 4));
    assert!(nodes[6].position.x > nodes[7].position.x + 0.2);
    let model = system(0, surfaces(0));
    let mut parts = model.parts().to_vec();
    parts[0].nodes.retain(|&i| i != 4);
    let masses: Vec<f64> = (0..8).map(|i| model.mass(i).unwrap()).collect();
    let mut b_only =
        System::new_composite(model.nodes().to_vec(), masses, parts, 0.1875, Vec3::ZERO).unwrap();
    b_only.set_contact(SETTINGS, &[]).unwrap();
    b_only.set_fragment_envelopes([0., DT, DT / 2.]).unwrap();
    let radii = seeds(0)
        .iter()
        .map(|s| FACTORS[s.kind][1] * SPACING)
        .collect();
    b_only.set_surfaces(surfaces(0), radii).unwrap();
    let nodes = run(b_only);
    assert!(differs(&nodes, 4) && !differs(&nodes, 0));
    let mut rough = surfaces(0);
    rough[0].friction.static_friction = 0.7;
    let nodes = run(system(0, rough));
    assert!(differs(&nodes, 0));
}

/// Rejections leave the system unchanged.
#[test]
fn invalid_surfaces_are_rejected() {
    let good = || {
        (
            surfaces(0),
            seeds(0)
                .iter()
                .map(|s| FACTORS[s.kind][1] * SPACING)
                .collect::<Vec<_>>(),
        )
    };
    let mut bare = System::new_composite(
        system(0, surfaces(0)).nodes().to_vec(),
        vec![1.; 8],
        system(0, surfaces(0)).parts().to_vec(),
        0.1875,
        Vec3::ZERO,
    )
    .unwrap();
    let before = bare.clone();
    let (m, r) = good();
    // Without contact.
    assert_eq!(bare.set_surfaces(m, r), Err(Error::InvalidInput));
    assert_eq!(bare, before);
    bare.set_contact(SETTINGS, &[]).unwrap();
    bare.set_fragment_envelopes([0., DT, DT / 2.]).unwrap();
    let before = bare.clone();
    let mut bad_material = surfaces(0);
    bad_material[1].friction.restitution = 1.5;
    let mut nan_material = surfaces(0);
    nan_material[0].compliance = f32::NAN;
    for (m, r) in [
        (surfaces(0)[..1].to_vec(), good().1),
        (surfaces(2), good().1),
        (bad_material, good().1),
        (nan_material, good().1),
        (surfaces(0), good().1[..7].to_vec()),
        (surfaces(0), [good().1, vec![0.1]].concat()),
        (surfaces(0), {
            let mut r = good().1;
            r[3] = 0.;
            r
        }),
        (surfaces(0), {
            let mut r = good().1;
            r[3] = -0.1;
            r
        }),
        (surfaces(0), {
            let mut r = good().1;
            r[3] = f64::NAN;
            r
        }),
        (surfaces(0), {
            let mut r = good().1;
            r[3] = f64::MAX;
            r
        }),
        // A radius that Bullet's single precision reads as infinite.
        (surfaces(0), {
            let mut r = good().1;
            r[3] = 1e39;
            r
        }),
    ] {
        assert_eq!(bare.set_surfaces(m, r), Err(Error::InvalidInput));
        assert_eq!(bare, before);
    }
    let (m, r) = good();
    bare.set_surfaces(m, r).unwrap();
    bare.step(DT, &[]).unwrap();
    let before = bare.clone();
    let (m, r) = good();
    assert_eq!(bare.set_surfaces(m, r), Err(Error::InvalidInput));
    assert_eq!(bare, before);
}

/// A frictionless cohesive surface (cohesion 2) holds a pair that loads F
/// pull apart after it met, with the pulling impulse F dt (N s, reduced
/// mass 2/3 kg, relative acceleration 1.5 F). By default the bound is the
/// cohesion times the step, so a pull of 1 N holds and one of 10 N exceeds
/// it and releases the pair: ChConstraintContactNormal::Project drops a
/// tensile impulse beyond the bound to zero. Under the compiled contact,
/// which compares the cohesion with the impulse, both pulls hold.
#[test]
fn cohesion_bounds_the_pulling_impulse() {
    for quirks in [false, true] {
        for pull in [1., 10.] {
            // Scene 1 head-on: without tangential motion the normal stays
            // along x.
            let base = system(1, surfaces(1));
            let mut nodes = base.nodes().to_vec();
            for n in &mut nodes {
                n.velocity = Vec3::X * n.velocity.x;
            }
            let masses = (0..4).map(|i| base.mass(i).unwrap()).collect();
            let mut model =
                System::new_composite(nodes, masses, base.parts().to_vec(), 0.1875, Vec3::ZERO)
                    .unwrap();
            model.set_contact(SETTINGS, &[]).unwrap();
            model.set_fragment_envelopes([0., DT, DT / 2.]).unwrap();
            model.set_contact_quirks(quirks).unwrap();
            let mut cohesive = surfaces(1);
            for s in &mut cohesive {
                s.cohesion = 2.;
                s.compliance = 0.;
                s.friction.restitution = 0.;
                s.friction.static_friction = 0.;
            }
            let radii = seeds(1)
                .iter()
                .map(|s| FACTORS[s.kind][1] * SPACING)
                .collect();
            model.set_surfaces(cohesive, radii).unwrap();
            let mut least = 0f64;
            let mut met = false;
            for _ in 0..50 {
                let f = if met { pull } else { 0. };
                let loads = [-f * Vec3::X, f * Vec3::X, Vec3::ZERO, Vec3::ZERO];
                model.step(DT, &loads).unwrap();
                for h in model.impacts().iter().filter(|h| (h.a, h.b) == (0, 1)) {
                    met = true;
                    least = least.min(h.impulse.dot(h.normal));
                }
            }
            assert!(met);
            let expected = if quirks || pull == 1. { -pull * DT } else { 0. };
            assert!((least - expected).abs() < 1e-12, "{quirks} {pull}: {least}");
        }
    }
}

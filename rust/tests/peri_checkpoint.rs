//! A peridynamic system restored from System::checkpoint continues bit for
//! bit. The runs of peri-container.csv (src/tests/rust/peri-container.sh)
//! also match the compiled classes after a restart; the C++ archives of
//! ChPeridynamics and ChMatterPeri store no nodes and no bonds.
use chrono_rs::{
    math::{Quat, Vec3},
    peridynamics::{
        Contact, HorizonRule, Implicit, LinearElastic, LinearLimits, Liquid, Material, Matter,
        Node, Normalization, Obstacle, Part, Springs, System,
    },
    physics::{contact_material::ContactMaterialNsc, Nsc},
};

const CSV: &str = include_str!("peri-container.csv");
const DT: f64 = 1. / 256.;
/// Absolute tolerance in m and m/s, as in peri_container.rs.
const TOL: f64 = 1e-13;
const G: Vec3 = Vec3 {
    x: 0.,
    y: 0.,
    z: -9.81,
};

/// 18 nodes 1 m apart, nodes 0 and 5 fixed, the others with a velocity
/// proportional to `rate`.
fn cloud(boundary: bool, rate: f64) -> Vec<Node> {
    (0..18)
        .map(|i| {
            let position = Vec3::new((i % 3) as f64, (i / 3 % 3) as f64, (i / 9) as f64);
            let fixed = i == 0 || i == 5;
            let velocity = Vec3::new(3. * position.x, -position.y, 2. * position.z) * rate;
            Node {
                position,
                velocity: if fixed { Vec3::ZERO } else { velocity },
                volume: 1.,
                fixed,
                boundary: boundary && [2, 4, 15].contains(&i),
            }
        })
        .collect()
}

const fn brittle(max_stretch: f64) -> Material {
    Material {
        young: 2e3,
        density: 1.,
        damping: 0.002,
        max_stretch,
    }
}

const LINEAR: LinearElastic = LinearElastic {
    young: 2e3,
    density: 1.,
    poisson: 0.3,
};

fn liquid(compiled_quirks: bool) -> Liquid {
    Liquid {
        density: 1.,
        viscosity: 0.01,
        pressure_stiffness: 0.5,
        compiled_quirks,
    }
}

fn springs(max_stretch: Option<f64>) -> Springs {
    Springs {
        density: 1.,
        stiffness: 100.,
        damping: 1.,
        max_stretch,
    }
}

fn implicit(fracture: f64, break_stretch: f64) -> Matter {
    Matter::Implicit {
        material: brittle(fracture),
        break_stretch,
    }
}

/// Restore the system from its own bytes and check that nothing changed.
fn restore(model: &System) -> System {
    let bytes = model.checkpoint().unwrap();
    let copy = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(&copy, model);
    assert_eq!(copy.checkpoint().unwrap(), bytes);
    copy
}

/// Run to `at`, restore, and compare both systems to `end`. Returns the
/// broken bonds at the restart and at the end.
fn continued(mut model: System, at: usize, end: usize) -> [usize; 2] {
    // Before the first step too.
    model = restore(&model);
    for _ in 0..at {
        model.step(DT, &[]).unwrap();
    }
    let mut copy = restore(&model);
    let broken = model.damage().broken;
    for _ in at..end {
        assert_eq!(model.step(DT, &[]), copy.step(DT, &[]));
        assert_eq!(model, copy);
    }
    [broken, model.damage().broken]
}

fn composite(parts: Vec<Part>, boundary: bool, rate: f64) -> System {
    System::new_composite(cloud(boundary, rate), vec![1.; 18], parts, 1.5, G).unwrap()
}

fn whole(matter: Matter) -> Vec<Part> {
    vec![Part {
        matter,
        nodes: (0..18).collect(),
        horizon: None,
    }]
}

#[test]
fn a_restart_at_every_step_matches_the_compiled_container() {
    let rows: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    let mut compared = 0;
    for scene in 0..9usize {
        let matter = match scene {
            1 | 7 => implicit(1e30, 1e30),
            2 => Matter::Liquid(liquid(true)),
            3 => Matter::Linear(LINEAR),
            6 => Matter::Springs(springs(None)),
            8 => Matter::Brittle(brittle(0.002)),
            _ => Matter::Brittle(brittle(1e30)),
        };
        let mut parts = whole(matter);
        if scene == 4 {
            parts[0].nodes.retain(|i| ![4, 7].contains(i));
        }
        let mut model = composite(parts, scene != 2, 0.1);
        if matches!(scene, 1 | 7) {
            model.set_solver(1e-15, 20_000).unwrap();
        }
        for step in 1..=8 {
            if step == 5 && scene >= 5 {
                // The accumulators of the removed node are state too.
                model.remove_node(0, 7, true).unwrap();
            }
            model = restore(&model);
            model.step(DT, &[]).unwrap();
            let key = [scene as f64, step as f64, 1.];
            for row in rows.iter().filter(|r| r[..3] == key) {
                let node = model.nodes()[row[3] as usize];
                let (p, v) = (node.position, node.velocity);
                for (x, y) in [p.x, p.y, p.z, v.x, v.y, v.z].iter().zip(&row[4..10]) {
                    assert!((x - y).abs() <= TOL, "scene {scene} step {step}: {x} {y}");
                    compared += 1;
                }
            }
        }
    }
    assert_eq!(compared, 9 * 8 * 18 * 6);
}

#[test]
fn a_restored_run_with_broken_bonds_continues_bit_for_bit() {
    let options = Implicit {
        break_stretch: 0.012,
        tolerance: 1e-10,
        max_iterations: 5000,
    };
    let law = brittle(0.004);
    let nodes = || cloud(true, 0.1);
    let mut reference = System::new(nodes(), law, 1.5, G).unwrap();
    reference
        .set_normalization(Normalization::Reference)
        .unwrap();
    let mut limited = System::new_linear(nodes(), LINEAR, 1.5, G).unwrap();
    let limits = LinearLimits {
        bulk_damping: 0.5,
        max_stretch: 0.004,
        compiled_quirks: false,
    };
    limited.set_linear_limits(0, limits).unwrap();
    let mut compiled = System::new_springs(nodes(), springs(Some(0.004)), 1.5, G).unwrap();
    compiled.set_compiled_quirks(true).unwrap();
    let layers = |a: Matter, b: Matter, c: Matter| {
        let part = |matter, first: usize, horizon| Part {
            matter,
            nodes: (first..first + 6).collect(),
            horizon,
        };
        vec![part(a, 0, None), part(b, 6, Some(1.1)), part(c, 12, None)]
    };
    let mixed = composite(
        layers(
            Matter::Brittle(law),
            Matter::Springs(springs(Some(0.004))),
            implicit(0.004, 0.012),
        ),
        true,
        0.1,
    );
    let systems = [
        System::new(nodes(), law, 1.5, G).unwrap(),
        reference,
        limited,
        compiled,
        System::new_implicit(nodes(), law, 1.5, G, options).unwrap(),
        mixed,
    ];
    for (k, model) in systems.into_iter().enumerate() {
        let [before, after] = continued(model, 12, 40);
        assert!(0 < before && before < after, "{k}: {before} then {after}");
    }
    // No bonds to break: liquids and a linear part beside a liquid part.
    for quirks in [false, true] {
        let model = System::new_liquid(cloud(false, 0.1), liquid(quirks), 1.5, G).unwrap();
        continued(model, 6, 12);
    }
    let model = composite(
        layers(
            Matter::Liquid(liquid(false)),
            Matter::Linear(LINEAR),
            Matter::Springs(springs(None)),
        ),
        false,
        0.1,
    );
    continued(model, 6, 12);
}

/// Two blocks of one matter fall on a box and meet a moving ball.
fn impact(matter: Matter, fragments: bool) -> System {
    let part = |first: usize| Part {
        matter,
        nodes: (first..first + 9).collect(),
        horizon: None,
    };
    let mut nodes = cloud(false, 0.05);
    for node in &mut nodes {
        node.fixed = false;
        node.boundary = true;
    }
    let mut model =
        System::new_composite(nodes, vec![1.; 18], vec![part(0), part(9)], 1.5, G).unwrap();
    let contact = Contact {
        radius: 0.4,
        material: Nsc::default(),
    };
    model.set_contact(contact, &[]).unwrap();
    model.set_contact_quirks(!fragments).unwrap();
    if fragments {
        model.set_fragment_envelopes([0.03, 0.02, 0.01]).unwrap();
    } else {
        model.set_projectile_envelopes([0.03, 0.02]).unwrap();
        let mut soft = ContactMaterialNsc::default();
        soft.friction.static_friction = 0.3;
        // PSOR averages the diagonals of a contact and does not converge
        // when only its normal row is this compliant.
        soft.compliance = 1e-4;
        soft.compliance_t = 1e-4;
        let hard = ContactMaterialNsc::default();
        model
            .set_surfaces(vec![soft, hard], vec![0.45; 18])
            .unwrap();
    }
    // Turned boxes far below, whose rotations are normalized once.
    let far = |i: usize| Obstacle::Box {
        position: Vec3::new(0., 0., -50. - 5. * i as f64),
        lengths: Vec3::new(1., 1., 1.),
        rotation: Quat::new(0.9, 0.1 * i as f64, 0.37, -0.07 * i as f64),
    };
    let mut bodies = vec![
        Obstacle::Sphere {
            position: Vec3::new(1., 1., 2.),
            velocity: Vec3::new(0., 0.1, -12.),
            spin: Vec3::new(1., 2., 3.),
            radius: 0.5,
            mass: 4.,
        },
        Obstacle::Box {
            position: Vec3::new(1., 1., -1.),
            lengths: Vec3::new(6., 6., 1.),
            rotation: Quat::new(0.9, 0.05, -0.1, 0.02),
        },
    ];
    bodies.extend((0..40).map(far));
    model.set_obstacles(bodies).unwrap();
    model
}

#[test]
fn contact_obstacles_and_impacts_survive_a_restart_for_every_law() {
    let laws = [
        Matter::Brittle(brittle(0.02)),
        implicit(0.01, 0.02),
        Matter::Springs(springs(Some(0.02))),
        Matter::Linear(LINEAR),
        Matter::Springs(springs(None)),
        Matter::Liquid(liquid(false)),
        Matter::Liquid(liquid(true)),
    ];
    for (k, fragments) in (0..14).map(|i| (i / 2, i % 2 == 1)) {
        let mut model = impact(laws[k], fragments);
        if let Matter::Linear(_) = laws[k] {
            for part in 0..2 {
                let limits = LinearLimits {
                    bulk_damping: 0.5,
                    max_stretch: 0.02,
                    compiled_quirks: false,
                };
                model.set_linear_limits(part, limits).unwrap();
            }
        }
        if k == 1 {
            model.set_solver(1e-9, 20_000).unwrap();
        }
        if k == 2 {
            model.set_compiled_quirks(true).unwrap();
        }
        let (mut hits, mut restarts) = (0, 0);
        for _ in 0..40 {
            let mut copy = restore(&model);
            model.step(DT, &[]).unwrap();
            copy.step(DT, &[]).unwrap();
            assert_eq!(model, copy);
            let damaged = k > 3 || model.damage().broken > 0;
            hits += model.impacts().len();
            restarts += usize::from(damaged && !model.impacts().is_empty());
        }
        // Restarts with impacts and, where bonds can break, broken bonds.
        assert!(hits > 0 && restarts > 2, "law {k}: {hits} {restarts}");
    }
}

#[test]
fn node_horizons_radii_and_sizes_survive_a_restart() {
    for rule in [HorizonRule::Mean, HorizonRule::Compiled] {
        let mut model = System::new_composite_with_radii(
            cloud(true, 0.1),
            vec![1.; 18],
            whole(Matter::Linear(LINEAR)),
            (0..18).map(|i| 1.2 + 0.05 * i as f64).collect(),
            (0..18).map(|i| 0.5 + 0.01 * i as f64).collect(),
            G,
            rule,
        )
        .unwrap();
        model.set_volume_size(3, 0.25).unwrap();
        let copy = restore(&model);
        assert_eq!(copy.attributes(), model.attributes());
        continued(model, 3, 6);
    }
}

/// The copies of ChPeridynamics share their nodes and matters; a clone of a
/// System shares nothing.
#[test]
fn a_clone_is_independent_of_its_original() {
    let mut model = System::new(cloud(true, 0.1), brittle(0.004), 1.5, G).unwrap();
    model.step(DT, &[]).unwrap();
    let mut copy = model.clone();
    let kept = restore(&model);
    copy.step(DT, &[]).unwrap();
    assert_eq!(model, kept);
    assert_ne!(model, copy);
    model.step(DT, &[]).unwrap();
    assert_eq!(model, copy);
}

/// The bonds that the last step broke keep their identity when a removal
/// renumbers the list: the loader rejects an index of an unbroken bond.
#[test]
fn a_removal_after_a_break_renumbers_the_broken_bonds() {
    let parts = whole(Matter::Brittle(brittle(0.002)));
    let mut model = composite(parts, true, 0.1);
    while model.step(DT, &[]).unwrap() == 0 {}
    // A node with a bond before the last broken one, which it does not hold.
    let last = model.bonds().iter().rposition(|b| b.broken).unwrap();
    let (a, b) = (model.bonds()[last].a, model.bonds()[last].b);
    let mut ends = model.bonds()[..last].iter().map(|bond| bond.a);
    let node = ends.find(|i| *i != a && *i != b).unwrap();
    let broken = model.bonds().iter().filter(|b| b.broken);
    let kept = broken.filter(|b| b.a != node && b.b != node).count();
    model.remove_node(0, node, false).unwrap();
    assert!(kept > 0 && model.damage().broken == kept);
    let mut copy = restore(&model);
    assert_eq!(copy, model);
    copy.step(DT, &[]).unwrap();
    model.step(DT, &[]).unwrap();
    assert_eq!(copy, model);
}

/// The radii of the surfaces replace the contact radius, so an envelope that
/// is too narrow for the contact radius alone is valid beside them.
#[test]
fn envelopes_that_need_the_surfaces_survive_a_restart() {
    for fragments in [false, true] {
        let mut model = composite(whole(Matter::Brittle(brittle(0.02))), true, 0.1);
        let contact = Contact {
            radius: 1e30,
            material: Nsc::default(),
        };
        model.set_contact(contact, &[]).unwrap();
        let alone = if fragments {
            model.clone().set_fragment_envelopes([0.03, 0.02, 0.01])
        } else {
            model.clone().set_projectile_envelopes([0.03, 0.02])
        };
        assert!(alone.is_err());
        model
            .set_surfaces(vec![ContactMaterialNsc::default()], vec![0.1; 18])
            .unwrap();
        if fragments {
            model.set_fragment_envelopes([0.03, 0.02, 0.01]).unwrap();
        } else {
            model.set_projectile_envelopes([0.03, 0.02]).unwrap();
        }
        continued(model, 2, 4);
    }
}

/// Pages of any size join to the whole file, with the checksum cut at every
/// place.
#[test]
fn pages_join_to_the_whole_file() {
    let mut model = System::new(cloud(true, 0.1), brittle(0.004), 1.5, G).unwrap();
    model.step(DT, &[]).unwrap();
    let whole = model.checkpoint().unwrap();
    let n = whole.len();
    for size in [7, 100, n - 5, n - 4, n - 3, n - 1, n, n + 1] {
        let mut joined: Vec<u8> = Vec::new();
        loop {
            let page = model.checkpoint_page(joined.len(), size).unwrap();
            joined.extend(&page);
            if page.len() < size {
                break;
            }
        }
        assert_eq!(joined, whole, "{size}");
    }
    assert_eq!(model.checkpoint_page(n + 9, 4), Some(vec![]));
    assert_eq!(model.checkpoint_page(1, usize::MAX), None);
}

/// Byte offset of the first bond: envelope of 12 bytes, the nodes, horizon,
/// gravity, the law tag with four values, the leak count and the bond count.
const BONDS: usize = 12 + 4 + 18 * 57 + 8 + 24 + 1 + 32 + 4 + 4;

/// `bytes` with a changed value and a valid checksum.
fn forged(bytes: &[u8], at: usize, value: &[u8]) -> Vec<u8> {
    let mut out = bytes[..bytes.len() - 4].to_vec();
    out[at..at + value.len()].copy_from_slice(value);
    let mut crc = u32::MAX;
    for &byte in &out {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xedb8_8320 & 0u32.wrapping_sub(crc & 1));
        }
    }
    out.extend((!crc).to_le_bytes());
    out
}

/// A node that was removed as compiled is in no part and left only once.
#[test]
fn a_checkpoint_with_a_removed_member_is_rejected() {
    let mut model = composite(whole(Matter::Brittle(brittle(0.02))), true, 0.1);
    model.step(DT, &[]).unwrap();
    let force = model.response().forces[7];
    model.step(DT, &[]).unwrap();
    model.remove_node(0, 7, true).unwrap();
    let bytes = model.checkpoint().unwrap();
    // One leak: the count, the part, the node and the last applied force.
    let mut leak = vec![1, 0, 0, 0, 0, 7, 0, 0, 0];
    leak.extend(force.x.to_le_bytes());
    let at = bytes.windows(17).position(|w| w == leak).unwrap();
    assert!(System::from_checkpoint(&forged(&bytes, at + 5, &[7])).is_some());
    for (offset, value) in [(5, 8), (5, 18), (4, 1)] {
        let bad = forged(&bytes, at + offset, &[value]);
        assert!(System::from_checkpoint(&bad).is_none(), "{offset} {value}");
    }
}

/// Without a bond to check, only the parts show that a removed node is a
/// member.
#[test]
fn a_removed_node_without_bonds_cannot_be_a_member() {
    let mut nodes = cloud(false, 0.);
    nodes.truncate(4);
    let part = Part {
        matter: Matter::Springs(springs(None)),
        nodes: vec![0, 1, 2, 3],
        horizon: None,
    };
    let mut model = System::new_composite(nodes, vec![1.; 4], vec![part], 0.1, G).unwrap();
    model.step(DT, &[]).unwrap();
    model.remove_node(0, 2, true).unwrap();
    let bytes = model.checkpoint().unwrap();
    let mut leak = vec![1, 0, 0, 0, 0, 2, 0, 0, 0];
    leak.extend([0; 24]);
    let at = bytes.windows(leak.len()).position(|w| w == leak).unwrap();
    assert!(System::from_checkpoint(&forged(&bytes, at + 5, &[2])).is_some());
    assert!(System::from_checkpoint(&forged(&bytes, at + 5, &[3])).is_none());
}

/// Only the bond-based law of [System::set_normalization] has reference
/// family volumes.
#[test]
fn reference_volumes_of_another_law_are_rejected() {
    let plain = System::new(cloud(false, 0.1), brittle(0.004), 1.5, G).unwrap();
    let mut normalized = plain.clone();
    normalized
        .set_normalization(Normalization::Reference)
        .unwrap();
    let (short, long) = (
        plain.checkpoint().unwrap(),
        normalized.checkpoint().unwrap(),
    );
    let volumes = 18 * 8;
    assert_eq!(long.len(), short.len() + volumes);
    // The flag of the volumes, counted from the end of the short file.
    let at = short.iter().zip(&long).position(|(a, b)| a != b).unwrap();
    assert_eq!((short[at], long[at]), (0, 1));
    let section = &long[at..=at + volumes];
    let extend = |bytes: &[u8]| {
        let at = bytes.len() - (short.len() - at);
        let mut out = bytes[..at].to_vec();
        out.extend(section);
        out.extend(&bytes[at + 1..]);
        forged(&out, 0, &out[..1])
    };
    assert_eq!(extend(&short), long);
    let springs = System::new_springs(cloud(false, 0.1), springs(None), 1.5, G).unwrap();
    let bytes = springs.checkpoint().unwrap();
    assert!(System::from_checkpoint(&bytes).is_some());
    assert!(System::from_checkpoint(&extend(&bytes)).is_none());
}

#[test]
fn damaged_checkpoints_are_rejected() {
    let model = System::new(cloud(true, 0.1), brittle(0.004), 1.5, G).unwrap();
    let bytes = model.checkpoint().unwrap();
    assert_eq!(
        System::from_checkpoint(&forged(&bytes, 0, b"C")),
        Some(model.clone())
    );
    for len in 0..bytes.len() {
        assert_eq!(System::from_checkpoint(&bytes[..len]), None);
    }
    // One changed byte breaks the checksum.
    for at in (0..bytes.len()).step_by(7) {
        let mut bad = bytes.clone();
        bad[at] ^= 1;
        assert_eq!(System::from_checkpoint(&bad), None);
    }
    let word = |v: u32| v.to_le_bytes().to_vec();
    let real = |v: f64| v.to_le_bytes().to_vec();
    assert_eq!(bytes[BONDS - 4..BONDS], word(73));
    let node = 16;
    for (name, at, value) in [
        ("node count", 12, word(u32::MAX)),
        ("no node", 12, word(0)),
        ("node volume", node + 48, real(0.)),
        ("node flags", node + 56, vec![4]),
        ("moving fixed node", node + 24, real(1.)),
        ("horizon", 12 + 4 + 18 * 57, real(-1.)),
        ("law", BONDS - 41, vec![9]),
        ("young", BONDS - 40, real(-1.)),
        ("density", BONDS - 32, real(0.)),
        ("leak without parts", BONDS - 8, word(1)),
        ("bond count", BONDS - 4, word(u32::MAX)),
        ("bond end", BONDS + 4, word(18)),
        ("bond order", BONDS, word(1)),
        ("bond rest", BONDS + 8, real(0.)),
        ("bond part", BONDS + 16, vec![1]),
        ("broken but not fractured", BONDS + 17, vec![2]),
        ("solver flag", BONDS + 73 * 18, vec![2]),
    ] {
        let bad = forged(&bytes, at, &value);
        assert_eq!(System::from_checkpoint(&bad), None, "{name}");
    }
    let first = bytes[BONDS..BONDS + 18].to_vec();
    let bad = forged(&bytes, BONDS + 18, &first);
    assert_eq!(System::from_checkpoint(&bad), None, "repeated bond");
    // Any single forged byte gives a system that steps or none at all.
    for at in (12..bytes.len() - 4).step_by(5) {
        for value in [0, 1, 0x7f, 0xff] {
            if let Some(mut model) = System::from_checkpoint(&forged(&bytes, at, &[value])) {
                let _ = model.step(DT, &[]);
            }
        }
    }
}

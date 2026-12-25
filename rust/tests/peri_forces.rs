//! The force on every node and the state of every bond of each matter over 24
//! steps with fracture, from src/tests/rust/peri-forces.sh: in one run, and
//! restarted before every step from the state of the compiled classes.
use chrono_rs::{
    math::Vec3,
    peridynamics::{
        LinearElastic, LinearLimits, Liquid, Material, Matter, Node, Part, Springs, System,
    },
};
use std::collections::BTreeMap;

const CSV: &str = include_str!("peri-forces.csv");
const DT: f64 = 1. / 256.;
const STEPS: usize = 24;
const G: Vec3 = Vec3 {
    x: 0.,
    y: 0.,
    z: -9.81,
};
/// Absolute bounds of forces (N), positions (m) and velocities (m/s), about
/// four times the largest errors. The forces reach 180 N.
const FORCE: f64 = 2e-11;
const POSITION: f64 = 4e-15;
const VELOCITY: f64 = 1.5e-13;

/// The table of one scene and step.
#[derive(Default)]
struct Frame {
    /// Position and velocity of each node.
    motion: Vec<[Vec3; 2]>,
    /// The boundary flag and F_peridyn of each node.
    forces: Vec<(bool, Vec3)>,
    /// The state of each bond of the map.
    bonds: BTreeMap<(usize, usize), u8>,
}

fn frames() -> Vec<Vec<Frame>> {
    let mut out: Vec<Vec<Frame>> = Vec::new();
    for line in CSV.lines() {
        let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(r.len(), 10);
        let (scene, step) = (r[0] as usize, r[1] as usize);
        out.resize_with(out.len().max(scene + 1), Vec::new);
        let steps = &mut out[scene];
        steps.resize_with(steps.len().max(step + 1), Frame::default);
        let xyz = |k: usize| Vec3::new(r[k], r[k + 1], r[k + 2]);
        match r[2] as usize {
            0 => {
                assert_eq!(steps[step].motion.len(), r[3] as usize);
                steps[step].motion.push([xyz(4), xyz(7)]);
            }
            1 => {
                assert_eq!(steps[step].forces.len(), r[3] as usize);
                steps[step].forces.push((r[4] == 1., xyz(5)));
            }
            _ => {
                let pair = (r[3] as usize, r[4] as usize);
                steps[step].bonds.insert(pair, r[5] as u8);
            }
        }
    }
    out
}

fn system(scene: usize, start: &Frame) -> System {
    let brittle = |max_stretch| Material {
        young: 2e3,
        density: 1.,
        damping: 0.002,
        max_stretch,
    };
    let springs = |max_stretch| Springs {
        density: 1.,
        stiffness: 100.,
        damping: 1.,
        max_stretch,
    };
    let matter = match scene {
        0 => Matter::Brittle(brittle(0.004)),
        1 => Matter::Implicit {
            material: brittle(0.004),
            break_stretch: 0.008,
        },
        2 => Matter::Springs(springs(None)),
        3 => Matter::Springs(springs(Some(0.02))),
        4 => Matter::Linear(LinearElastic {
            young: 2e3,
            density: 1.,
            poisson: 0.3,
        }),
        _ => Matter::Liquid(Liquid {
            density: 1.,
            viscosity: 0.01,
            pressure_stiffness: 0.5,
            compiled_quirks: true,
        }),
    };
    let nodes = start.motion.iter().enumerate().map(|(i, m)| Node {
        position: m[0],
        velocity: m[1],
        volume: 1. + 0.05 * i as f64,
        fixed: i == 0 || i == 5,
        boundary: false,
    });
    let part = Part {
        matter,
        nodes: (0..18).collect(),
        horizon: None,
    };
    let masses = (0..18).map(|i| 1. + 0.1 * i as f64).collect();
    let mut model = System::new_composite(nodes.collect(), masses, vec![part], 1.5, G).unwrap();
    match scene {
        1 => {
            model.set_solver(1e-15, 20_000).unwrap();
            model.set_compiled_quirks(true).unwrap();
        }
        3 => model.set_compiled_quirks(true).unwrap(),
        4 => {
            let limits = LinearLimits {
                max_stretch: 0.004,
                ..LinearLimits::default()
            };
            model.set_linear_limits(0, limits).unwrap();
        }
        _ => (),
    }
    model
}

/// `model` with the motion, boundary flags and bond states of a frame, through
/// the bytes of its checkpoint.
fn at(model: &System, frame: &Frame) -> System {
    let mut bytes = model.checkpoint().unwrap();
    bytes.truncate(bytes.len() - 4);
    // An envelope of 12 bytes and the count, then 57 bytes per node.
    for (i, ([p, v], (boundary, _))) in frame.motion.iter().zip(&frame.forces).enumerate() {
        let node = &mut bytes[16 + 57 * i..][..57];
        for (k, x) in [p.x, p.y, p.z, v.x, v.y, v.z].iter().enumerate() {
            node[8 * k..][..8].copy_from_slice(&x.to_le_bytes());
        }
        node[56] = node[56] & 1 | u8::from(*boundary) << 1;
    }
    if let Some(first) = model.bonds().first() {
        let mut key = (first.a as u32).to_le_bytes().to_vec();
        key.extend((first.b as u32).to_le_bytes());
        key.extend(first.rest.to_le_bytes());
        let start = bytes.windows(16).position(|w| w == key).unwrap();
        for (k, bond) in model.bonds().iter().enumerate() {
            // The map drops a bond in the step after its break.
            let state = frame.bonds.get(&(bond.a, bond.b)).copied().unwrap_or(2);
            bytes[start + 18 * k + 17] = [0, 1, 3][state as usize];
        }
    }
    let mut crc = u32::MAX;
    for &byte in &bytes {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xedb8_8320 & 0u32.wrapping_sub(crc & 1));
        }
    }
    bytes.extend((!crc).to_le_bytes());
    System::from_checkpoint(&bytes).unwrap()
}

#[derive(Debug, Default)]
struct Worst {
    force: f64,
    position: f64,
    velocity: f64,
}

impl Worst {
    fn forces(&mut self, model: &System, frame: &Frame, scene: usize) {
        for (i, ((boundary, f), node)) in frame.forces.iter().zip(model.nodes()).enumerate() {
            // The bonds of an implicit matter are constraints.
            let own = if scene == 1 {
                Vec3::ZERO
            } else {
                model.response().forces[i]
            };
            self.force = self.force.max((own - *f).norm());
            assert_eq!(node.boundary, *boundary, "scene {scene} node {i}");
        }
    }
    fn motion(&mut self, model: &System, frame: &Frame) {
        for (node, [p, v]) in model.nodes().iter().zip(&frame.motion) {
            self.position = self.position.max((node.position - *p).norm());
            self.velocity = self.velocity.max((node.velocity - *v).norm());
        }
    }
    fn check(&self, what: &str) {
        println!("{what}: {self:?}");
        assert!(self.force <= FORCE, "{what}: {self:?}");
        assert!(self.position <= POSITION, "{what}: {self:?}");
        assert!(self.velocity <= VELOCITY, "{what}: {self:?}");
    }
}

/// Every bond has the state of the map; one that the map dropped is broken.
fn bonds(model: &System, frame: &Frame, what: &str) {
    for b in model.bonds() {
        let state = match (b.fractured, b.broken) {
            (_, true) => 2,
            (true, false) => 1,
            _ => 0,
        };
        let expected = frame.bonds.get(&(b.a, b.b)).copied().unwrap_or(2);
        assert_eq!(state, expected, "{what} bond {}-{}", b.a, b.b);
    }
}

#[test]
fn forces_and_bonds_match_the_compiled_classes_through_fracture() {
    let frames = frames();
    assert_eq!(frames.len(), 6);
    for (scene, steps) in frames.iter().enumerate() {
        assert_eq!(steps.len(), STEPS + 1);
        let start = system(scene, &steps[0]);
        let pairs: Vec<_> = start.bonds().iter().map(|b| (b.a, b.b)).collect();
        let expected: Vec<_> = steps[0].bonds.keys().copied().collect();
        assert_eq!(pairs, expected, "scene {scene}");
        let mut model = start.clone();
        let (mut run, mut restarted) = (Worst::default(), Worst::default());
        let mut breaking = 0;
        for step in 0..STEPS {
            let what = format!("scene {scene} step {step}");
            let (now, next) = (&steps[step], &steps[step + 1]);
            run.forces(&model, now, scene);
            let broken = model.step(DT, &[]).unwrap();
            breaking += usize::from(broken > 0);
            run.motion(&model, next);
            bonds(&model, next, &what);

            let mut single = at(&start, now);
            restarted.forces(&single, now, scene);
            assert_eq!(single.step(DT, &[]), Ok(broken), "{what}");
            restarted.motion(&single, next);
            bonds(&single, next, &what);
        }
        run.check(&format!("scene {scene}, one run"));
        restarted.check(&format!("scene {scene}, restarted"));
        let damage = model.damage();
        println!("scene {scene}: {damage:?} in {breaking} steps");
        if [0, 1, 3, 4].contains(&scene) {
            // Fracture spreads over several steps and leaves bonds that carry.
            assert!(breaking >= 3 && damage.intact > 0, "scene {scene}");
        }
        if scene == 1 {
            assert!(damage.fractured > damage.broken);
        }
    }
}

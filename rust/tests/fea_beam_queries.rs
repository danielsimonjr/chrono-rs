//! Replay of the settings and queries of ChElementBeam and of its Euler, tapered Timoshenko, IGA and cable classes that
//! the element replays leave out. Reference: src/tests/rust/fea-beam-queries.sh.
use chrono_rs::beam::ancf::{CableElement, CableSection};
use chrono_rs::beam::cosserat::iga::{Iga, Node, Options};
use chrono_rs::beam::cosserat::{Axes, Damping as CosseratDamping, Inertia, Plasticity};
use chrono_rs::beam::euler::{
    GenericSection, Load, Member, MemberOptions, MemberSection, Motion, Section, Shape,
};
use chrono_rs::beam::timoshenko::{self as tapered, Binding, Corotated, MassReference};
use chrono_rs::beam::{cosserat, Section as Placement, SectionMass};
use chrono_rs::fea::element_traits::BeamElement;
use chrono_rs::fea::elements::loadable::{ElementClass, ElementNodes, NodeRef};
use chrono_rs::fea::elements::node_rot::FeaFrameNode;
use chrono_rs::kinematics::MovingFrame;
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::mbd_matrix::Matrix;
use std::array::from_fn;

const L: f64 = 0.875;
const WRENCH: Load = Load {
    force: Vec3::new(3., -2., 5.),
    torque: Vec3::new(0.7, -1.1, 0.4),
};

// Rows of one block code, without the code and the case.
fn rows(code: u32, case: usize) -> Vec<Vec<f64>> {
    let mut out = Vec::new();
    let mut count = 0;
    for line in include_str!("fea-beam-queries.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        count += 1;
        if v[0] == f64::from(code) && v[1] == case as f64 {
            out.push(v[2..].to_vec());
        }
    }
    assert_eq!(count, 65);
    assert!(!out.is_empty(), "no block {code} of case {case}");
    out
}

struct Reader<'a>(&'a [f64]);
impl Reader<'_> {
    fn take<const N: usize>(&mut self) -> [f64; N] {
        let (head, tail) = self.0.split_first_chunk::<N>().unwrap();
        self.0 = tail;
        *head
    }
    fn number(&mut self) -> f64 {
        self.take::<1>()[0]
    }
    fn vec(&mut self) -> Vec3 {
        let [x, y, z] = self.take();
        Vec3::new(x, y, z)
    }
    fn quat(&mut self) -> Quat {
        let [w, x, y, z] = self.take();
        Quat::new(w, x, y, z)
    }
    fn pose(&mut self) -> Frame {
        Frame {
            position: self.vec(),
            rotation: self.quat(),
        }
    }
    fn node(&mut self) -> (Frame, Vec3, Vec3) {
        (self.pose(), self.vec(), self.vec())
    }
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}
fn wxyz(q: Quat) -> [f64; 4] {
    [q.w, q.x, q.y, q.z]
}
fn loads(l: &[Load]) -> Vec<f64> {
    l.iter()
        .flat_map(|l| [xyz(l.force), xyz(l.torque)])
        .flatten()
        .collect()
}

// Largest absolute error of a group of values, with its bound. Measured: axes 2.2e-16, internal forces 2.0e-11 N (forces
// up to 535 N), KRM 1.2e-12, KRM by differences 1.7e-8 (rounding over the step 1e-5 m), section pose 1.4e-15, section force
// and torque 2.6e-11, section strain 1.5e-14, volume load 1.8e-15, tapered loads 2.4e-14, tapered forces 1.6e-12, tapered
// wrench 1.8e-12, tapered strain 4.7e-16, IGA frames 6.6e-16, IGA stresses 4.2e-14, cable 2.3e-13.
struct Worst(&'static str, f64, f64);
impl Worst {
    fn add(&mut self, actual: &[f64], expected: &[f64]) {
        assert_eq!(actual.len(), expected.len(), "{}", self.0);
        for (i, (a, b)) in actual.iter().zip(expected).enumerate() {
            let e = (a - b).abs();
            assert!(e <= self.2, "{} [{i}]: {a} against {b}", self.0);
            self.1 = self.1.max(e);
        }
    }
}
impl Drop for Worst {
    fn drop(&mut self) {
        println!("{}: {:.2e} (bound {:.1e})", self.0, self.1, self.2);
    }
}

fn placement() -> Placement {
    Placement {
        rotation: 0.37,
        centroid: [0.004, -0.007],
        shear_center: [-0.01, 0.003],
    }
}

fn euler_section(case: usize) -> MemberSection {
    let solid = |shape, alpha, beta| Section {
        shape,
        density: 1000.,
        young: 2e7,
        shear: 8e6,
        alpha,
        beta,
    };
    match case {
        0 => MemberSection::Homogeneous(
            solid(Shape::Circular { diameter: 0.035 }, 0.125, 0.002),
            Placement::default(),
        ),
        1 => MemberSection::Homogeneous(
            solid(
                Shape::Rectangular {
                    width_y: 0.04,
                    width_z: 0.025,
                },
                0.5,
                0.004,
            ),
            placement(),
        ),
        _ => MemberSection::Generic(GenericSection {
            ea: 18000.,
            gj: 1.2,
            eiy: 1.35,
            eiz: 2.5,
            placement: placement(),
            mass: SectionMass {
                mass_per_length: 1.125,
                polar_inertia_per_length: 0.00025,
                mass_center: [0.007, -0.004],
                ..SectionMass::default()
            },
            alpha: 0.25,
            beta: 0.003,
        }),
    }
}

fn euler(case: usize) -> Motion {
    scaled_euler(case, 1.)
}

fn scaled_euler(case: usize, scale: f64) -> Motion {
    let row = &rows(0, case)[0];
    let mut r = Reader(row);
    let mut nodes = [r.pose(), r.pose()];
    if scale != 1. {
        nodes[1].position = nodes[0].position + scale * (nodes[1].position - nodes[0].position);
    }
    let member = Member {
        nodes: [0, 1],
        up: Vec3::Y,
        section: euler_section(case),
    };
    Motion::assemble(&nodes, &[member], &[]).unwrap()
}

#[test]
fn imposed_rotation_and_rest_length() {
    let mut axes = Worst("axes", 0., 2e-15);
    let mut forces = Worst("internal forces", 0., 1e-10);
    let mut matrix = Worst("KRM", 0., 1e-11);
    let mut difference = Worst("KRM by differences", 0., 1e-7);
    let mut pose = Worst("section pose", 0., 1e-14);
    let mut wrench = Worst("section force and torque", 0., 1e-10);
    let mut strain = Worst("Euler section strain", 0., 1e-13);
    for case in 0..3 {
        let mut motion = euler(case);
        let rest = motion.rest_length(0).unwrap();
        let steps = rows(2, case);
        assert_eq!(steps.len(), 9);
        for row in steps {
            let mut r = Reader(&row);
            let _step = r.number();
            let imposed = r.quat();
            let [corotate, numerical, length, how] = r.take();
            let nodes = [r.node(), r.node()];
            // The compiled element updates its axes with the new nodes after the setting; the axes that an imposed
            // rotation turns are those of the state before.
            // The longer reference chord is a separate beam with no preload override.
            let mut built;
            let motion = if how == 2. {
                built = scaled_euler(case, 1.02);
                &mut built
            } else {
                &mut motion
            };
            let target = (imposed.norm() > 0.5).then_some(imposed);
            if target != motion.imposed_rotation(0) {
                assert!(motion.set_imposed_rotation(0, target));
            }
            assert!(motion.set_member_options(
                0,
                MemberOptions {
                    corotate: corotate == 1.,
                    numerical_tangent: numerical == 1.,
                    ..Default::default()
                }
            ));
            if how == 1. {
                assert!((length - 1.02 * rest).abs() < 1e-15);
                assert!(motion.set_rest_length(0, length, false));
            }
            assert!(motion.set_nodes(&nodes));
            assert!((motion.rest_length(0).unwrap() - length).abs() < 1e-15);
            axes.add(
                &wxyz(motion.member_frames(0).unwrap().current),
                &r.take::<4>(),
            );
            forces.add(
                &loads(&motion.internal_forces().next().unwrap()),
                &r.take::<12>(),
            );
            let h = motion.member_tangent(0, 1. / 8.).unwrap();
            let bound = if numerical == 1. {
                &mut difference
            } else {
                &mut matrix
            };
            bound.add(h.as_flattened(), &r.take::<144>());
            for eta in [-0.6, 0.25, 1.] {
                let s = motion.station(0, eta).unwrap();
                pose.add(&xyz(s.displacement), &r.take::<3>());
                pose.add(&xyz(s.rotation_vector), &r.take::<3>());
                pose.add(&xyz(s.position), &r.take::<3>());
                pose.add(&wxyz(s.rotation), &r.take::<4>());
                let (f, t) = (r.vec(), r.vec());
                wrench.add(&xyz(s.force), &xyz(f));
                wrench.add(&xyz(s.torque), &xyz(t));
                strain.add(&xyz(motion.section_strain(0, eta).unwrap()), &r.take::<3>());
                // Without imposed rotation the compiled wrench gives an independent check.
                // F.x = E A e, and the bending moment about the centroid in the principal axes is (E Iyy ky, E Izz kz).
                if target.is_none() {
                    let p = motion.member_section(0).unwrap();
                    let c = Vec3::new(0., p.placement.centroid[0], p.placement.centroid[1]);
                    let turn = Quat::from_rotation_vector(Vec3::X * p.placement.rotation).unwrap();
                    let m = turn.rotate_back(t - c.cross(f));
                    strain.add(
                        &xyz(motion.section_strain(0, eta).unwrap()),
                        &[f.x / p.ea, m.y / p.eiy, m.z / p.eiz],
                    );
                }
            }
            assert!(r.0.is_empty());
        }
        assert!(motion.set_rest_length(0, rest, false));
        strain.add(
            &xyz(motion.section_strain(0, 0.25).unwrap()),
            &rows(4, case)[0],
        );
    }
}

#[test]
fn compressed_beam_has_a_force() {
    // E A (chord - length) / length on the undeformed chord, and zero preload in the historical class.
    let mut motion = euler(0);
    let (ea, l) = (
        motion.member_section(0).unwrap().ea,
        motion.rest_length(0).unwrap(),
    );
    assert!(motion.set_rest_length(0, 1.02 * l, false));
    let force = motion.station(0, 0.).unwrap().force.x;
    assert!((force - ea * (1. / 1.02 - 1.)).abs() < 1e-10, "{force}");
    let mut motion = euler(0);
    assert!(motion.set_rest_length(0, 1.02 * l, true));
    assert!(motion.station(0, 0.).unwrap().force.norm() < 1e-10);
}

#[test]
fn euler_section_and_loads() {
    let mut worst = Worst("section and volume load", 0., 1e-14);
    for case in 0..3 {
        let motion = euler(case);
        let s = motion.member_section(0).unwrap();
        let p = s.placement;
        worst.add(
            &[
                s.ea,
                s.gj,
                s.eiy,
                s.eiz,
                p.rotation,
                p.centroid[0],
                p.centroid[1],
                p.shear_center[0],
                p.shear_center[1],
                s.alpha,
                s.beta,
                s.mass.mass_per_length,
                motion.rest_length(0).unwrap(),
            ],
            &rows(1, case)[0],
        );
        for row in rows(3, case) {
            let mut r = Reader(&row);
            let uvw = r.take::<3>();
            let load = Load {
                force: r.vec(),
                torque: r.vec(),
            };
            let (ends, det) = motion.volume_load(0, uvw, load).unwrap();
            worst.add(&loads(&ends), &r.take::<12>());
            worst.add(&[det, 4. * det], r.0);
            assert_eq!(motion.point_load(0, uvw[0], load).unwrap(), ends);
        }
        let incoming = Vec3::new(1., 2., 3.);
        let compiled = motion.compiled_section_strain(0, 0.25, incoming).unwrap();
        assert_eq!(compiled, incoming); // Historical no-op, before #489.
    }
}

fn tapered_section(end: usize) -> tapered::Section {
    let b = end == 1;
    let pick = |x, y| if b { y } else { x };
    let mut k = [[0.; 6]; 6];
    for (i, d) in [4000., 1200., 1050., 10., 15., 20.].into_iter().enumerate() {
        k[i][i] = d * if b { 0.5 + 0.125 * i as f64 } else { 1. };
        for j in 0..i {
            k[i][j] = (i + j + 1) as f64 * pick(0.125, -0.125);
            k[j][i] = k[i][j];
        }
    }
    let mass = MassReference {
        mass_per_length: pick(2., 1.),
        moments: [pick(0.025, 0.035), pick(0.04, 0.055), pick(0.003, -0.006)],
        rotation: 0.,
        first_moments: [pick(0.02, 0.01), pick(-0.03, 0.04)],
        center: [0.; 2],
    };
    tapered::Section {
        stiffness: Matrix(k),
        mass: mass.matrix().unwrap(),
        rotation: pick(-0.375, 0.25),
        centroid: [pick(-0.01, 0.04), pick(0.02, -0.03)],
        shear_center: [pick(0.03, -0.02), pick(-0.05, 0.05)],
        damping: Default::default(),
    }
}

fn tapered_element() -> tapered::Element {
    tapered::Element::new(L, from_fn(tapered_section), 4).unwrap()
}

fn tapered_bound() -> Corotated {
    let nodes = [Vec3::ZERO, Vec3::X * L].map(|position| Frame {
        position,
        rotation: Quat::IDENTITY,
    });
    // The binding has the default artificial inertia factor of the section class.
    tapered_element().bind(nodes, Binding::default()).unwrap()
}

#[test]
fn tapered_loads() {
    let element = tapered_element();
    let mut worst = Worst("tapered loads", 0., 2e-13);
    for row in rows(10, 0) {
        let mut r = Reader(&row);
        let u = r.number();
        let load = Load {
            force: r.vec(),
            torque: r.vec(),
        };
        assert_eq!(load, WRENCH);
        let documented = element.point_load(u, load, false).unwrap();
        worst.add(&loads(&documented.ends), &r.take::<12>());
        let compiled = element.point_load(u, load, true).unwrap();
        worst.add(&loads(&compiled.ends), &r.take::<12>());
        worst.add(&[compiled.jacobian, compiled.volume_jacobian], r.0);
        // The documented loads carry the whole force; so do the compiled ones, all on the first node.
        let force = documented.ends[0].force + documented.ends[1].force;
        assert!((force - load.force).norm() < 1e-11);
        assert!(compiled.ends[1].force.norm() < 1e-11);
    }
    for u in [-1.5, 1.01, f64::NAN] {
        assert!(element.point_load(u, WRENCH, false).is_none());
    }
    let bad = Load {
        force: Vec3::new(f64::INFINITY, 0., 0.),
        ..WRENCH
    };
    assert!(element.point_load(0., bad, false).is_none());
}

#[test]
fn tapered_imposed_rotation() {
    let mut forces = Worst("tapered internal forces", 0., 1e-11);
    let mut wrench = Worst("tapered section wrench", 0., 1e-11);
    let mut element = tapered_bound();
    let mut free = element.reference_rotation();
    let steps = rows(12, 0);
    assert_eq!(steps.len(), 4);
    for (k, row) in steps.iter().enumerate() {
        let mut r = Reader(row);
        r.number();
        let imposed = r.quat();
        let is_imposed = imposed.norm() > 0.5;
        assert_eq!(is_imposed, k == 1 || k == 2);
        assert!(element.set_imposed_rotation(is_imposed.then_some((imposed, free))));
        let nodes: [MovingFrame; 2] = from_fn(|_| {
            let (frame, velocity, spin) = r.node();
            MovingFrame {
                frame,
                velocity,
                angular_velocity: frame.rotation.rotate(spin),
                acceleration: Vec3::ZERO,
                angular_acceleration: Vec3::ZERO,
            }
        });
        let response = element.response(nodes).unwrap();
        let nodal = response.rotation * response.imposed_turn.conjugate();
        if !is_imposed {
            free = response.rotation;
        }
        forces.add(&wxyz(nodal), &r.take::<4>());
        forces.add(&loads(&response.internal), &r.take::<12>());
        let station = tapered_element()
            .station(0.25, response.displacement)
            .unwrap();
        if k == 0 {
            // Compare the three-component adapter with all six strains.
            let strains = &rows(11, 0)[0];
            assert_eq!(station.compiled_axial_bending([1., 2., 3.]), [1., 2., 3.]);
            let mut strain = Worst("tapered section strain", 0., 5e-15);
            strain.add(&station.strain, &strains[3..]);
            strain.add(&station.axial_bending(), &strains[..3]);
            strain.add(
                &station.axial_bending(),
                &[strains[3], strains[7], strains[8]],
            );
        }
        wrench.add(&station.turned(response.imposed_turn).wrench, r.0);
    }
    let before = element
        .response(from_fn(|_| MovingFrame::default()))
        .is_none();
    assert!(before);
    for q in [Quat::new(2., 0., 0., 0.), Quat::new(f64::NAN, 0., 0., 0.)] {
        assert!(!element.set_imposed_rotation(Some((q, free))));
        assert!(!element.set_imposed_rotation(Some((free, q))));
    }
}

fn iga(plastic: bool) -> (Iga, Vec<Node>) {
    let poses = |code: u32| -> Vec<Node> {
        let row = rows(code, 0).remove(0);
        let mut r = Reader(&row);
        (0..4)
            .map(|_| Node {
                frame: r.pose(),
                ..Default::default()
            })
            .collect()
    };
    let reference: Vec<_> = poses(20).iter().map(|n| n.frame).collect();
    let section = cosserat::Section::principal(
        from_fn(|i| 64. + 32. * i as f64),
        Axes::default(),
        CosseratDamping::Linear([0.; 6]),
    )
    .unwrap();
    let inertia = Inertia::from_principal(7., [-0.04, 0.1], [0.35, 0.09, -0.56]).unwrap();
    let options = Options {
        integration_points: Some(4),
        plasticity: plastic.then(Plasticity::default),
        ..Default::default()
    };
    let knots = vec![0., 1., 2., 2., 4., 5., 6., 7.];
    (
        Iga::new(&reference, Some(knots), section, inertia, options).unwrap(),
        poses(21),
    )
}

#[test]
fn iga_displacement_is_invariant_to_nodal_quaternion_signs() {
    let (beam, nodes) = iga(false);
    let mut alternate = nodes.clone();
    for n in alternate.iter_mut().step_by(2) {
        let q = n.frame.rotation;
        n.frame.rotation = Quat::new(-q.w, -q.x, -q.y, -q.z);
    }
    for eta in [-1., 0., 0.25, 1.] {
        let [u, turn] = beam.section_displacement(&nodes, eta).unwrap();
        let [other_u, other_turn] = beam.section_displacement(&alternate, eta).unwrap();
        assert_eq!(u, other_u);
        assert!((turn - other_turn).norm() < 4e-15);
    }
}

#[test]
fn iga_sections() {
    let (beam, nodes) = iga(false);
    let mut worst = Worst("IGA frames and strains", 0., 4e-15);
    let mut stress = Worst("IGA stresses", 0., 2e-13);
    // GetStateBlock: the seven coordinates of every node, as in the loadable block.
    let state: Vec<_> = nodes
        .iter()
        .map(|n| FeaFrameNode::new(n.frame).unwrap())
        .collect();
    let element = ElementNodes::new(
        ElementClass::BeamIga,
        state.iter().map(NodeRef::Frame).collect(),
    )
    .unwrap();
    let mut block = vec![0.; 28];
    element
        .loadable_get_state_block_pos_level(0, &mut block)
        .unwrap();
    worst.add(&block, &rows(22, 0)[0]);
    for row in rows(23, 0) {
        let mut r = Reader(&row);
        let eta = r.number();
        let (start, now) = (r.pose(), r.pose());
        let frame = beam.section_frame(&nodes, eta).unwrap();
        worst.add(&xyz(frame.position), &xyz(now.position));
        worst.add(&wxyz(frame.rotation), &wxyz(now.rotation));
        // The documented displacement is the change of the compiled frame.
        let [u, turn] = beam.section_displacement(&nodes, eta).unwrap();
        worst.add(&xyz(u), &xyz(now.position - start.position));
        let rotated = Quat::from_rotation_vector(turn).unwrap() * start.rotation;
        worst.add(&wxyz(rotated), &wxyz(now.rotation));
    }
    // At a Gauss point the queries give the compiled strains and stresses.
    for row in rows(24, 0) {
        let deformation = beam.section_deformation(&nodes, row[0]).unwrap();
        worst.add(&deformation, &row[1..7]);
        let strain = beam.section_strain(&nodes, row[0]).unwrap();
        worst.add(&xyz(strain), &[row[1], row[5], row[6]]);
        let [f, t] = beam.section_force_torque(&nodes, row[0]).unwrap();
        stress.add(&[xyz(f), xyz(t)].concat(), &row[7..13]);
        worst.add(&xyz(strain), &row[13..16]);
        stress.add(&[xyz(f), xyz(t)].concat(), &row[16..]);
    }
    let off_grid = &rows(25, 0)[0];
    let [u, turn] = beam.section_displacement(&nodes, 0.5).unwrap();
    let [f, t] = beam.section_force_torque(&nodes, 0.5).unwrap();
    worst.add(&[xyz(u), xyz(turn)].concat(), &off_grid[..6]);
    stress.add(&[xyz(f), xyz(t)].concat(), &off_grid[6..12]);
    worst.add(
        &xyz(beam.section_strain(&nodes, 0.5).unwrap()),
        &off_grid[12..],
    );
    // Historical compatibility retains the old no-op for explicitly requested quirks.
    let pair = [Vec3::new(1., 2., 3.), Vec3::new(4., 5., 6.)];
    let [u, turn] = beam.compiled_section(&nodes, 0.5, pair).unwrap();
    let [f, t] = beam.compiled_section(&nodes, 0.5, pair).unwrap();
    let strain = beam.compiled_section(&nodes, 0.5, pair[0]).unwrap();
    assert_eq!(([u, turn], [f, t], strain), (pair, pair, pair[0]));
    assert!(beam.compiled_section(&nodes, 1.5, pair).is_none());
    assert!(beam.compiled_section(&nodes[1..], 0.5, pair).is_none());
    // The reference has no displacement and no strain.
    let start: Vec<_> = Reader(&rows(20, 0)[0])
        .0
        .as_chunks::<7>()
        .0
        .iter()
        .map(|p| Node {
            frame: Reader(p).pose(),
            ..Default::default()
        })
        .collect();
    let [u, turn] = beam.section_displacement(&start, 0.5).unwrap();
    assert!(u.norm() + turn.norm() + beam.section_strain(&start, 0.5).unwrap().norm() < 1e-14);
    for eta in [-1.01, 1.5, f64::NAN] {
        assert!(beam.section_frame(&nodes, eta).is_none());
        assert!(beam.section_displacement(&nodes, eta).is_none());
        assert!(beam.section_strain(&nodes, eta).is_none());
        assert!(beam.section_force_torque(&nodes, eta).is_none());
    }
    assert!(beam.section_frame(&nodes[..3], 0.).is_none());
    let (plastic, nodes) = iga(true);
    assert!(plastic.section_strain(&nodes, 0.5).is_some());
    assert!(plastic.section_force_torque(&nodes, 0.5).is_none());
}

#[test]
fn cable_rest_length() {
    let block = |v: &[f64]| from_fn(|i| Vec3::new(v[3 * i], v[3 * i + 1], v[3 * i + 2]));
    let section = CableSection {
        young: 1e8,
        density: 1000.,
        alpha: 0.01,
        ..CableSection::with_diameter(0.02)
    };
    let mut cable = CableElement::new(&section, block(&rows(30, 0)[0])).unwrap();
    let state = &rows(31, 0)[0];
    let (q, v) = (block(&state[..12]), block(&state[12..]));
    let row = &rows(32, 0)[0];
    let before = cable.internal_forces(q, v).unwrap();
    for bad in [0., -1., f64::NAN, f64::INFINITY, 1e-200, 1e200] {
        assert!(!cable.set_rest_length(bad));
        assert_eq!(cable.internal_forces(q, v).unwrap(), before);
    }
    let start = cable.rest_length();
    assert!(BeamElement::set_rest_length(&mut cable, 1.02 * start));
    let mut worst = Worst("cable", 0., 2e-12);
    worst.add(&[cable.rest_length(), BeamElement::mass(&cable)], &row[..2]);
    worst.add(&cable.internal_forces(q, v).unwrap(), &row[2..14]);
    worst.add(&cable.section_strain(0.25, q).unwrap(), &row[14..]);
    // A cable at its reference is compressed by the longer rest length: the section force says so.
    let [f, _] = BeamElement::section_force_torque(&cable, 0.25, block(&rows(30, 0)[0])).unwrap();
    assert!(f.x < -0.01 * section.young * section.area, "{}", f.x);
}

#[test]
fn rejected_settings_keep_the_state() {
    let mut motion = euler(1);
    let state = |m: &Motion| {
        (
            loads(&m.internal_forces().next().unwrap()),
            m.member_frames(0).unwrap(),
            m.imposed_rotation(0),
            m.rest_length(0),
            m.nodes().to_vec(),
        )
    };
    let nodes: Vec<_> = Reader(&rows(2, 1)[0][9..35])
        .0
        .as_chunks::<13>()
        .0
        .iter()
        .map(|n| Reader(n).node())
        .collect();
    assert!(motion.set_nodes(&nodes));
    let before = state(&motion);
    let turn = Quat::from_rotation_vector(Vec3::new(0.1, 0., 0.)).unwrap();
    assert!(!motion.set_imposed_rotation(1, Some(turn)));
    assert!(!motion.set_imposed_rotation(1, None));
    for q in [Quat::new(2., 0., 0., 0.), Quat::new(1., f64::NAN, 0., 0.)] {
        assert!(!motion.set_imposed_rotation(0, Some(q)));
    }
    for quirks in [false, true] {
        for l in [0., -1., f64::NAN, f64::INFINITY, 1e-300, 1e300] {
            assert!(!motion.set_rest_length(0, l, quirks), "{l}");
        }
        assert!(!motion.set_rest_length(1, 1., quirks));
    }
    assert!(!motion.set_nodes(&nodes[..1]));
    for bad in 0..4 {
        let mut n = nodes.clone();
        match bad {
            0 => n[1].0.position.y = f64::NAN,
            1 => n[1].0.rotation.w += 0.1,
            2 => n[0].2.x = f64::INFINITY,
            _ => n[1].0.position = n[0].0.position,
        }
        assert!(!motion.set_nodes(&n), "{bad}");
    }
    assert_eq!(state(&motion), before);
    assert!(motion.section_strain(1, 0.).is_none() && motion.section_strain(0, 1.1).is_none());
    assert!(motion.compiled_section_strain(0, 2., Vec3::X).is_none());
    assert!(motion.volume_load(0, [0., 1.1, 0.], WRENCH).is_none());
    assert!(motion.volume_load(0, [0., 0., f64::NAN], WRENCH).is_none());
    assert!(motion.volume_load(1, [0.; 3], WRENCH).is_none());
    assert!(motion.member_section(1).is_none() && motion.rest_length(1).is_none());
}

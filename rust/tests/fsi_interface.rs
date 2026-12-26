//! Replays fsi-interface.csv: the solids of an FSI coupling (`ChFsiInterface`) compiled from the REAL
//! ChFsiInterface.cpp, ChFsiSystem.cpp and ChFsiFluidSystem.cpp and the exchanges of
//! ChFsiInterfaceSPH.cpp (src/tests/rust/fsi-interface.sh), against `fsi::Interface` and
//! `fsi::FsiSystem` with the stub fluid `fsi::SpringFluid`: two bodies and an FEA mesh of nine point
//! nodes with two segment sets and one triangle surface.
//!
//! The coupled rows run freely for 10 steps. The nodes of the C++ advance in ChSystemNSC; here the
//! test advances each under its fluid force and gravity with the same step of the Euler implicit
//! linearized timestepper, v += h (F / m + g), x += h v, which for a point mass is exact.
//!
//! Tolerance, declared before the comparison: |value - reference| at most 1e-11 max(1, |reference|);
//! counts, indices, texts and refusals are exact.
use chrono_rs::bce::{CablePattern, ShellPattern};
use chrono_rs::sph::problem::{FeaSurface, Grid, Problem};
use chrono_rs::{
    fea::contact::{
        surface::{BeamElement, ContactSurface, SurfaceKind},
        ContactNode, NodeKind,
    },
    fsi::{
        CouplingScheme, Error, FeaMesh, FluidPhase, FsiBody, FsiBodyState, FsiMesh1D, FsiMesh2D,
        FsiMeshForce, FsiMeshState, FsiSystem, Interface, InterfaceKind, Load, NodeState,
        SpringFluid,
    },
    math::{Quat, Vec3},
    mbs_yaml::{
        fsi::NodeDirections,
        utils::{BodyGeometry, HullShape},
    },
    physics::{Body, System},
    sph::run::BodyState,
};

const TOLERANCE: f64 = 1e-11;
const G: Vec3 = Vec3::new(0., 0., -9.81);

fn rows(tag: &str) -> Vec<Vec<f64>> {
    include_str!("fsi-interface.csv")
        .lines()
        .filter_map(|l| l.strip_prefix(tag)?.strip_prefix(','))
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn largest(got: &[f64], expected: &[f64], what: &str) -> f64 {
    assert_eq!(got.len(), expected.len(), "{what}");
    let mut most = 0f64;
    for (k, (g, e)) in got.iter().zip(expected).enumerate() {
        let error = (g - e).abs();
        assert!(
            error <= TOLERANCE * e.abs().max(1.),
            "{what}[{k}]: {g} against {e}"
        );
        most = most.max(error);
    }
    most
}

fn flat(list: &[Vec3]) -> Vec<f64> {
    list.iter().flat_map(|v| [v.x, v.y, v.z]).collect()
}

fn quat(q: Quat) -> [f64; 4] {
    [q.w, q.x, q.y, q.z]
}

fn bodies() -> System {
    let mut system = System::new(G);
    let angle = |a: f64, axis: Vec3| {
        let v = axis.normalized() * (a / 2.).sin();
        Quat::new((a / 2.).cos(), v.x, v.y, v.z)
    };
    for i in 0..2 {
        let j = i as f64;
        let mut b = Body::new(
            [2., 3.5][i],
            [Vec3::new(0.1, -0.2, 0.3), Vec3::new(-0.25, 0.15, 0.45)][i],
        )
        .unwrap();
        b.inertia = [Vec3::new(0.02, 0.03, 0.04), Vec3::new(0.05, 0.04, 0.06)][i];
        b.orientation = [
            angle(0.4, Vec3::new(1., 2., 3.)),
            angle(-0.7, Vec3::new(-1., 0.5, 2.)),
        ][i];
        b.velocity = [Vec3::new(0.3, -0.1, 0.2), Vec3::new(-0.2, 0.25, -0.1)][i];
        b.angular_velocity = [Vec3::new(1.5, -0.5, 2.), Vec3::new(-0.8, 1.2, 0.3)][i];
        b.acceleration = Vec3::new(0.4 - j, 0.3, -0.2 * j);
        b.angular_acceleration = Vec3::new(-0.6, 0.7 * j, 0.9);
        system.add_body(b);
    }
    system
}

/// The states and force accumulators of both bodies.
fn text(system: &System) -> String {
    (0..2)
        .map(|i| {
            let b = system.body(i).unwrap();
            let slots: Vec<_> = (0..b.accumulator_count())
                .map(|k| b.accumulator(k))
                .collect();
            format!("{b:?} {slots:?}")
        })
        .collect()
}

fn mass(i: usize) -> f64 {
    0.1 + 0.02 * i as f64
}

fn nodes() -> Vec<NodeState> {
    (0..9)
        .map(|i| {
            let x = i as f64;
            NodeState {
                pos: Vec3::new(0.3 * x, 0.05 * x * x - 0.1, 0.2 * ((i * 5) % 7) as f64),
                vel: Vec3::new(0.1 * x, -0.2, 0.05 * x),
                acc: Vec3::new(0.5, 0.1 * x, -0.3),
            }
        })
        .collect()
}

fn table(nodes: &[NodeState]) -> Vec<ContactNode> {
    nodes
        .iter()
        .map(|n| ContactNode {
            pos_dt: n.vel,
            ..ContactNode::new(NodeKind::Xyz, n.pos)
        })
        .collect()
}

fn surface(kind: SurfaceKind) -> ContactSurface {
    let mut s = ContactSurface::new(kind, None, None);
    for n in table(&nodes()) {
        s.add_node(n).unwrap();
    }
    s
}

fn segments(list: &[[usize; 2]]) -> ContactSurface {
    let mut s = surface(SurfaceKind::SegmentSet);
    for e in list {
        s.add_segment(*e, [true; 2], 0.).unwrap();
    }
    s
}

fn triangles(list: &[[usize; 3]]) -> ContactSurface {
    let mut s = surface(SurfaceKind::Mesh);
    for e in list {
        s.add_face(*e, [None; 3], [true; 3], [true; 3], 0.).unwrap();
    }
    s
}

fn surfaces() -> (ContactSurface, ContactSurface, ContactSurface) {
    (
        segments(&[[4, 1], [1, 0], [0, 6]]),
        segments(&[[6, 2]]),
        triangles(&[[3, 5, 1], [5, 3, 7], [8, 5, 7]]),
    )
}

const KINDS: [InterfaceKind; 2] = [InterfaceKind::Generic, InterfaceKind::Sph];
const DIRECTIONS: [NodeDirections; 3] = [
    NodeDirections::None,
    NodeDirections::Average,
    NodeDirections::Exact,
];

fn coupling(kind: usize, directions: usize, quirks: bool) -> (FsiSystem<SpringFluid>, System) {
    let mut system = bodies();
    let anchors = vec![Vec3::new(0.1, -0.2, 0.25), Vec3::new(-0.3, 0.1, 0.5)];
    let axis = Vec3::new(0.3, -0.2, 0.1);
    let fluid = SpringFluid::new(anchors, [50., 3., 0.2, 0.07, 0.002], axis).unwrap();
    let mut fsi = FsiSystem::new(fluid, &mut system, &[0, 1], 1e-3).unwrap();
    fsi.set_compiled_quirks(quirks);
    fsi.set_interface_kind(KINDS[kind]);
    fsi.use_node_directions(&system, DIRECTIONS[directions])
        .unwrap();
    let (s1, s2, t1) = surfaces();
    assert_eq!(fsi.add_fea_mesh_1d(&system, &s1), Ok(Some(0)));
    assert_eq!(fsi.add_fea_mesh_1d(&system, &s2), Ok(Some(1)));
    assert_eq!(fsi.add_fea_mesh_2d(&system, &t1), Ok(Some(0)));
    assert!(fsi.set_nodes(&nodes()));
    fsi.initialize(&system).unwrap();
    (fsi, system)
}

#[test]
fn the_solids_have_the_compiled_counts_numbers_and_text() {
    let counts = rows("1");
    assert_eq!(counts.len(), 6);
    for r in &counts {
        let (fsi, _) = coupling(r[0] as usize, r[1] as usize, false);
        let i = fsi.interface();
        let got = [
            i.num_bodies(),
            i.num_meshes_1d(),
            i.num_elements_1d(),
            i.num_nodes_1d(),
            i.num_meshes_2d(),
            i.num_elements_2d(),
            i.num_nodes_2d(),
        ];
        assert_eq!(got.map(|n| n as f64)[..], r[2..]);
        assert_eq!(i.kind(), KINDS[r[0] as usize]);
        assert_eq!(i.node_directions(), DIRECTIONS[r[1] as usize]);
    }
    let (mut fsi, _) = coupling(0, 0, false);
    let i = fsi.interface();
    assert_eq!(
        i.bodies()
            .iter()
            .map(|b: &FsiBody| (b.body, b.accumulator))
            .collect::<Vec<_>>(),
        [(0, 0), (1, 0)]
    );
    let (mut elements, mut local) = (Vec::new(), Vec::new());
    let mut mesh = |dim: usize, m: usize, e: &[&[usize]], nodes: &[usize]| {
        let row = |head: &[usize]| head.iter().map(|&x| x as f64).collect::<Vec<_>>();
        elements.extend(
            e.iter()
                .enumerate()
                .map(|(k, e)| row(&[&[dim, m, k], *e].concat())),
        );
        local.extend(nodes.iter().enumerate().map(|(j, &n)| row(&[dim, m, j, n])));
    };
    for (k, m) in i.meshes_1d().iter().enumerate() {
        let e: Vec<&[usize]> = m.elements().iter().map(|e| &e[..]).collect();
        mesh(1, k, &e, m.nodes());
    }
    for (k, m) in i.meshes_2d().iter().enumerate() {
        let e: Vec<&[usize]> = m.elements().iter().map(|e| &e[..]).collect();
        mesh(2, k, &e, m.nodes());
    }
    assert_eq!((elements, local), (rows("2"), rows("3")));
    let text: String = rows("9")[0].iter().map(|&c| c as u8 as char).collect();
    assert_eq!(i.summary().unwrap(), text);
    fsi.set_verbose(false);
    assert!(!fsi.interface().verbose() && fsi.interface().summary().is_none());
}

#[test]
fn store_solid_states_gives_the_compiled_states() {
    let reference = rows("4");
    assert_eq!(reference.len(), 6 * (2 + 11));
    let mut most = 0f64;
    for r in &reference {
        let (kind, dirs) = (r[0] as usize, r[1] as usize);
        let (fsi, system) = coupling(kind, dirs, true);
        let i = fsi.interface();
        let mut s = i.allocate_state_vectors();
        assert!(i.check_state_vectors(&s));
        i.store_solid_states(&system, fsi.nodes(), &mut s).unwrap();
        let m = r[3] as usize;
        let what = format!("{:?}", &r[..5]);
        if r[2] == 0. {
            let b = &s.bodies[m];
            // The host arrays of ChFsiInterfaceSPH hold the angular vectors in body axes.
            let (w, a) = if kind == 1 {
                let b = BodyState::from(b);
                (b.angular_velocity, b.angular_acceleration)
            } else {
                (b.ang_vel, b.ang_acc)
            };
            let mut got = flat(&[b.pos]);
            got.extend(quat(b.rot));
            got.extend(flat(&[b.lin_vel, w, b.lin_acc, a]));
            most = most.max(largest(&got, &r[4..], &what));
            continue;
        }
        let j = r[4] as usize;
        let mesh = if r[2] == 1. {
            &s.meshes_1d[m]
        } else {
            &s.meshes_2d[m]
        };
        let mut got = vec![mesh.pos[j], mesh.vel[j], mesh.acc[j]];
        assert_eq!(mesh.has_node_directions, dirs == 1);
        if kind == 0 {
            got.extend(mesh.dir.get(j));
        }
        most = most.max(largest(&flat(&got), &r[5..], &what));
    }
    println!("states: largest error {most:e}");
}

/// The documented directions are unit vectors: along the average of the compiled triangle normals,
/// and along the sum of the unit segment vectors.
#[test]
fn node_directions_are_unit_vectors() {
    for kind in 0..2 {
        let (fsi, system) = coupling(kind, 1, false);
        let i = fsi.interface();
        let mut s = i.allocate_state_vectors();
        i.store_solid_states(&system, fsi.nodes(), &mut s).unwrap();
        for d in s.meshes_1d.iter().chain(&s.meshes_2d).flat_map(|m| &m.dir) {
            assert!((d.norm() - 1.).abs() < 1e-15);
        }
        let n = nodes();
        let unit = |a: usize, b: usize| (n[b].pos - n[a].pos).normalized();
        // Node 1 is local node 1 of the first mesh, between the segments 4-1 and 1-0.
        let expected = (unit(4, 1) + unit(1, 0)).normalized();
        assert!((s.meshes_1d[0].dir[1] - expected).norm() < 1e-15);
        for r in rows("4").iter().filter(|r| r[..3] == [0., 1., 2.]) {
            let compiled = Vec3::new(r[14], r[15], r[16]).normalized();
            assert!((s.meshes_2d[0].dir[r[4] as usize] - compiled).norm() < 1e-14);
        }
    }
}

#[test]
fn vectors_of_other_sizes_are_refused_as_in_cpp() {
    let reference = rows("5");
    assert_eq!(reference.len(), 14);
    for r in reference {
        let (mut fsi, mut system) = coupling(0, 1, true);
        let i = fsi.interface();
        let mut s = i.allocate_state_vectors();
        let mut f = i.allocate_force_vectors();
        match r[0] as usize {
            1 => drop((s.bodies.pop(), f.bodies.pop())),
            2 => drop((s.meshes_1d.pop(), f.meshes_1d.pop())),
            3 => drop((s.meshes_2d.pop(), f.meshes_2d.pop())),
            4 => drop((s.meshes_1d[1].pos.pop(), f.meshes_1d[1].force.pop())),
            5 => drop(s.meshes_1d[1].vel.pop()),
            6 => drop(s.meshes_1d[1].acc.pop()),
            7 => drop((s.meshes_2d[0].pos.pop(), f.meshes_2d[0].force.pop())),
            8 => drop(s.meshes_2d[0].vel.pop()),
            9 => drop(s.meshes_2d[0].acc.pop()),
            10 => {
                s.bodies.push(FsiBodyState::default());
                f.bodies.push(Default::default());
            }
            11 => {
                s.meshes_1d.push(FsiMeshState::default());
                f.meshes_1d.push(FsiMeshForce::default());
            }
            12 => drop(s.meshes_1d[0].dir.pop()),
            13 => {
                s.meshes_1d.swap(0, 1);
                f.meshes_1d.swap(0, 1);
            }
            _ => {}
        }
        let what = format!("variant {}", r[0]);
        assert_eq!(i.check_state_vectors(&s), r[1] == 1., "{what}");
        assert_eq!(i.check_force_vectors(&f), r[2] == 1., "{what}");
        let before = s.clone();
        let stored = i.store_solid_states(&system, fsi.nodes(), &mut s);
        assert_eq!(stored.is_err(), r[3] == 1., "{what}");
        assert_eq!(s == before, r[3] == 1., "{what}");
        let (old, bodies) = (fsi.clone(), text(&system));
        for b in &mut f.bodies {
            b.force = Vec3::X;
        }
        let loaded = fsi.load_solid_forces(&mut system, &f);
        assert_eq!(loaded.is_err(), r[4] == 1., "{what}");
        assert_eq!(fsi == old && text(&system) == bodies, r[4] == 1., "{what}");
    }
}

#[test]
fn coupled_steps_follow_the_compiled_system() {
    let reference = rows("6");
    assert_eq!(reference.len(), 4 * 11 * 11);
    let h = 1e-3;
    let mut most = 0f64;
    for run in reference.chunks(11 * 11) {
        let (kind, scheme) = (run[0][0] as usize, run[0][1] as usize);
        for quirks in [true, false] {
            // The compiled directions act on the fluid of the generic runs.
            if kind == 0 && !quirks {
                continue;
            }
            let (mut fsi, mut system) = coupling(kind, 1 - kind, quirks);
            let schemes = [CouplingScheme::Concurrent, CouplingScheme::Sequential];
            fsi.set_coupling_scheme(schemes[scheme]);
            let mut n = nodes();
            let advance = |n: &mut Vec<NodeState>, f: &[Vec3]| {
                for (i, (n, f)) in n.iter_mut().zip(f).enumerate() {
                    n.acc = *f * (1. / mass(i)) + G;
                    n.vel += n.acc * h;
                    n.pos += n.vel * h;
                }
            };
            for r in run {
                let (k, i) = (r[2] as usize, r[4] as usize);
                if k > 0 && r[3] == 0. && i == 0 {
                    if scheme == 0 {
                        advance(&mut n, &fsi.node_forces());
                        assert!(fsi.set_nodes(&n));
                    }
                    fsi.step(&mut system, h).unwrap();
                    if scheme == 1 {
                        advance(&mut n, &fsi.node_forces());
                        assert!(fsi.set_nodes(&n));
                    }
                }
                let what = format!("{:?} quirks {quirks}", &r[..5]);
                let got = if r[3] == 0. {
                    let b = system.body(i).unwrap();
                    let (force, torque) = fsi.body_load(i).unwrap();
                    let mut v = flat(&[b.position]);
                    v.extend(quat(b.orientation));
                    let acc = b.accumulator(0).unwrap().force;
                    v.extend(flat(&[
                        b.velocity,
                        b.angular_velocity,
                        b.acceleration,
                        b.angular_acceleration,
                        acc,
                        force,
                        torque,
                    ]));
                    v
                } else {
                    flat(&[n[i].pos, n[i].vel, n[i].acc, fsi.node_forces()[i]])
                };
                most = most.max(largest(&got, &r[5..], &what));
            }
        }
    }
    println!("coupled steps: largest error {most:e}");
}

/// `GetFsiBodyForce` and `GetFsiBodyTorque` of the generic interface: the applied load by default,
/// the zero vectors of the compiled class with `compiled_quirks`.
#[test]
fn the_generic_interface_reports_the_applied_load() {
    let (mut fsi, mut system) = coupling(0, 0, false);
    fsi.step(&mut system, 1e-3).unwrap();
    for i in 0..2 {
        let (force, torque) = fsi.body_load(i).unwrap();
        let load: Load = fsi.interface().body_load(i).unwrap();
        assert_eq!((force, torque), (load.force, load.torque));
        assert_eq!(force, system.body(i).unwrap().accumulator(0).unwrap().force);
        assert!(force.norm() > 0.1 && torque.norm() > 0.01);
    }
    fsi.set_compiled_quirks(true);
    assert_eq!(fsi.body_load(0), Some((Vec3::ZERO, Vec3::ZERO)));
    assert_eq!(fsi.body_load(2), None);
    fsi.set_interface_kind(InterfaceKind::Sph);
    assert!(fsi.body_load(0).unwrap().0.norm() > 0.1);
}

/// `GetStepSize`, `DoStepDynamics` and `GetSimTime` of `ChFsiFluidSystem`. The C++ has the step -1
/// and refuses a step before `Initialize`; here `FsiSystem::new` takes a positive step only and a
/// constructed fluid is ready.
#[test]
fn the_fluid_system_keeps_its_step_and_clock() {
    let r = &rows("7")[0];
    assert_eq!((r[0], r[2], r[4]), (-1., 1., 0.));
    let mut fluid = SpringFluid::new(vec![], [0.; 5], Vec3::ZERO).unwrap();
    let mut system = System::new(G);
    for step in [-1., 0., f64::NAN] {
        let fsi = FsiSystem::new(fluid.clone(), &mut system, &[], step);
        assert_eq!(fsi, Err(Error::InvalidInput));
    }
    let fsi = FsiSystem::new(fluid.clone(), &mut system, &[], r[1]).unwrap();
    assert_eq!(fsi.step_sizes().0, 0.02);
    fluid.do_step(0.1).unwrap();
    fluid.do_step(0.25).unwrap();
    assert_eq!(fluid.clock(), (r[3], 2));
    // `LoadSolidStates`, `OnDoStepDynamics` and `StoreSolidForces` of a fluid on its own.
    let anchors = vec![Vec3::ZERO];
    let mut fluid = SpringFluid::new(anchors, [2., 0., 0., 0., 0.], Vec3::ZERO).unwrap();
    let state = BodyState {
        position: Vec3::X,
        ..Default::default()
    };
    assert!(fluid.load_solid_state(0, state) && !fluid.load_solid_state(1, state));
    fluid.do_step(0.5).unwrap();
    assert_eq!(fluid.solid_load(0), Some((Vec3::X * -3., Vec3::ZERO)));
    assert_eq!(fluid.solid_load(1), None);
}

#[test]
fn a_mesh_gives_the_compiled_surfaces() {
    let (s1, s2, t1) = surfaces();
    let empty = surface(SurfaceKind::SegmentSet);
    let points = table(&nodes());
    let row = [t1, empty, s2, s1];
    // Two cables, 2-1 and 1-0, and a tetrahedron of nodes 3 to 6 .
    let at = [
        [0., 0., 0.],
        [0.1, 0., 0.],
        [0.2, 0., 0.],
        [0., 0., 1.],
        [1., 0., 1.],
        [0., 1., 1.],
        [0., 0., 2.],
    ];
    let other: Vec<NodeState> = at
        .iter()
        .map(|p| NodeState {
            pos: Vec3::new(p[0], p[1], p[2]),
            ..Default::default()
        })
        .collect();
    let other = table(&other);
    let beams = [BeamElement::Cable([2, 1]), BeamElement::Cable([1, 0])];
    // The faces of ChTetrahedronFace, in the order of AddFacesFromBoundary.
    let faces = [[2, 1, 3], [3, 0, 2], [3, 1, 0], [0, 1, 2]];
    let boundary = faces.map(|f: [usize; 3]| f.map(|n| 3 + n));
    let meshes = [
        FeaMesh {
            nodes: &points,
            ..Default::default()
        },
        FeaMesh {
            nodes: &points,
            surfaces: &row,
            ..Default::default()
        },
        FeaMesh {
            nodes: &other,
            surfaces: &[],
            beams: &beams,
            boundary: &boundary,
        },
    ];
    for r in rows("8") {
        let mesh = &meshes[r[0] as usize / 2];
        let mut i = Interface::new(InterfaceKind::Generic);
        let mut got = vec![r[0]];
        if (r[0] as usize).is_multiple_of(2) {
            let s = mesh.segment_surface();
            let id = s.as_ref().and_then(|s| i.add_fea_mesh_1d(s));
            assert_eq!(id, (r[1] > 0.).then_some(0));
            let [e, n] = [i.num_elements_1d(), i.num_nodes_1d()].map(|n| n as f64);
            got.extend(if id.is_some() { [e, n] } else { [-1.; 2] });
            for m in i.meshes_1d() {
                got.extend(m.elements().iter().flatten().map(|&n| m.nodes()[n] as f64));
            }
        } else {
            let s = mesh.triangle_surface();
            let id = s.as_ref().and_then(|s| i.add_fea_mesh_2d(s));
            assert_eq!(id, (r[1] > 0.).then_some(0));
            let [e, n] = [i.num_elements_2d(), i.num_nodes_2d()].map(|n| n as f64);
            got.extend(if id.is_some() { [e, n] } else { [-1.; 2] });
            for m in i.meshes_2d() {
                got.extend(m.elements().iter().flatten().map(|&n| m.nodes()[n] as f64));
            }
        }
        assert_eq!(got, r);
    }
    // ChFsiProblemSPH::AddFeaMesh: what it prints, and the surfaces that it hands to the fluid.
    for r in rows("10") {
        let mesh = &meshes[r[0] as usize];
        let mut p = Problem::new(Grid::Cartesian, 0.1, 3).unwrap();
        p.set_verbose(true);
        let any = p.add_fea_mesh(&format!("mesh {}", r[0]), mesh, true, false);
        let text: String = r[1..].iter().map(|&c| char::from(c as u8)).collect();
        assert_eq!(p.log(), text);
        assert_eq!(any, Some(r[0] > 0.));
        let sizes = |s: &(FeaSurface, bool)| match s {
            (
                FeaSurface::Cable {
                    nodes,
                    segments,
                    average,
                    ..
                },
                false,
            ) => {
                assert!(*average);
                [segments.len(), nodes.len()]
            }
            (
                FeaSurface::Shell {
                    nodes, triangles, ..
                },
                false,
            ) => [triangles.len(), nodes.len()],
            _ => panic!("the embedded check was off"),
        };
        let sizes: Vec<_> = p.fea_surfaces().iter().map(sizes).collect();
        let routes: Vec<_> = (rows("8").iter())
            .filter(|s| (s[0] as usize) / 2 == r[0] as usize && s[1] > 0.)
            .map(|s| [s[1] as usize, s[2] as usize])
            .collect();
        assert_eq!(sizes, routes);
        // An unknown node refuses the mesh.
        let before = (p.log().to_owned(), p.fea_surfaces().len());
        let bad = FeaMesh {
            boundary: &[[0, 1, 99]],
            ..Default::default()
        };
        assert_eq!(p.add_fea_mesh("bad", &bad, false, true), None);
        assert_eq!((p.log().to_owned(), p.fea_surfaces().len()), before);
        assert!(!p.is_fsi_mesh(1));
    }
    // AddFeaSurface and IsFsiSolid: rows 11 ask for the mesh, s1, s2, t1 and an empty set after each step.
    let (s1, _, t1) = surfaces();
    let one = FsiMesh1D::segments(&s1);
    let two = FsiMesh2D::triangles(&t1);
    let cable = FeaSurface::from_segments(&one, CablePattern::Full, false);
    let shell = FeaSurface::from_triangles(&two, ShellPattern::Centered);
    let none = SurfaceKind::SegmentSet;
    let empty = FsiMesh1D::segments(&ContactSurface::new(none, None, None));
    let empty = FeaSurface::from_segments(&empty, CablePattern::Full, false);
    let no_faces = FeaSurface::Shell {
        nodes: Vec::new(),
        triangles: Vec::new(),
        pattern: ShellPattern::Centered,
        remove_center: false,
    };
    for (r, mesh) in meshes.iter().enumerate() {
        let mut p = Problem::new(Grid::Cartesian, 0.1, 3).unwrap();
        let mut ids = [None; 3];
        let asked = rows("11").into_iter().filter(|x| x[0] == r as f64);
        let mut steps = 0;
        for row in asked {
            match row[1] as usize {
                0 => assert!(!p.is_fsi_surface(0)),
                1 => {
                    p.add_fea_mesh("mesh", mesh, false, true).unwrap();
                    // The surfaces of the mesh itself are not solids of their own.
                    assert!((0..p.num_fea_surfaces()).all(|i| !p.is_fsi_surface(i)));
                    p.set_verbose(true);
                }
                2 => ids[0] = p.add_fea_surface(cable.clone(), true),
                3 => ids[1] = p.add_fea_surface(shell.clone(), false),
                _ => {
                    let before = p.num_fea_surfaces();
                    ids[2] = p.add_fea_surface(empty.clone(), true);
                    assert_eq!(p.add_fea_surface(no_faces.clone(), true), None);
                    assert_eq!(p.num_fea_surfaces(), before);
                }
            }
            let is = |i: Option<usize>| f64::from(i.is_some_and(|i| p.is_fsi_surface(i)));
            let got = [
                f64::from(p.is_fsi_mesh(0)),
                is(ids[0]),
                0.,
                is(ids[1]),
                is(ids[2]),
            ];
            assert_eq!(got, row[2..], "mesh {r} step {}", row[1]);
            steps += 1;
        }
        assert_eq!(steps, 5);
        let text = rows("12").into_iter().find(|x| x[0] == r as f64).unwrap();
        let text: String = text[1..].iter().map(|&c| char::from(c as u8)).collect();
        assert_eq!(p.log(), text);
    }
}

#[test]
fn refused_solids_leave_the_coupling_unchanged() {
    let (mut fsi, mut system) = coupling(1, 1, false);
    let (old, bodies) = (fsi.clone(), text(&system));
    // No xyz elements, a node table of another length, a segment of no length.
    let mut rotating = ContactSurface::new(SurfaceKind::SegmentSet, None, None);
    for x in [0., 1.] {
        let at = Vec3::new(x, 0., 0.);
        rotating
            .add_node(ContactNode::new(NodeKind::XyzRot, at))
            .unwrap();
    }
    rotating.add_segment([0, 1], [true; 2], 0.).unwrap();
    assert_eq!(fsi.add_fea_mesh_1d(&system, &rotating), Ok(None));
    assert_eq!(fsi.add_fea_mesh_2d(&system, &rotating), Ok(None));
    let mut small = ContactSurface::new(SurfaceKind::SegmentSet, None, None);
    for x in [0., 1.] {
        let at = Vec3::new(x, 0., 0.);
        small.add_node(ContactNode::new(NodeKind::Xyz, at)).unwrap();
    }
    small.add_segment([0, 1], [true; 2], 0.).unwrap();
    let refused = Err(Error::InvalidInput);
    assert_eq!(fsi.add_fea_mesh_1d(&system, &small), refused);
    assert_eq!(fsi.add_fea_mesh_1d(&system, &segments(&[[2, 2]])), refused);
    let mut bad = nodes();
    assert!(!fsi.set_nodes(&bad[1..]));
    bad[3].vel.y = f64::NAN;
    assert!(!fsi.set_nodes(&bad));
    let mut forces = fsi.interface().allocate_force_vectors();
    forces.meshes_2d[0].force[4].z = f64::INFINITY;
    assert_eq!(
        fsi.load_solid_forces(&mut system, &forces),
        refused.map(|_: Option<usize>| ())
    );
    let mut fluid = SpringFluid::new(vec![Vec3::ZERO], [0.; 5], Vec3::ZERO).unwrap();
    assert!(!fsi.attach_fluid_system(fluid.clone(), &system));
    assert_eq!((&fsi, &text(&system)), (&old, &bodies));
    // A fluid without FEA support refuses a mesh through the default hooks.
    assert!(
        fluid.load_mesh_states(&[], &[]) && !fluid.load_mesh_states(&[Default::default()], &[])
    );

    // AddRigidBody: a geometry needs a collision shape (`HasCollision`).
    let mut i = Interface::new(InterfaceKind::Sph);
    let mut g = BodyGeometry::default();
    let refused = Err(Error::InvalidInput);
    assert_eq!(i.add_rigid_body(&mut system, 0, Some(&g)), refused);
    assert_eq!(i.add_rigid_body(&mut system, 9, None), refused);
    assert_eq!((text(&system), i.num_bodies()), (bodies, 0));
    g.coll_hulls.push(HullShape {
        filename: "hull.txt".into(),
        material: 0,
    });
    assert_eq!(i.add_rigid_body(&mut system, 0, Some(&g)), Ok(0));
    assert_eq!(i.bodies()[0].accumulator, 1);
}

/// A replaced fluid takes the meshes and the current states; a replaced multibody system keeps them.
#[test]
fn attached_systems_keep_the_meshes() {
    let (mut fsi, mut system) = coupling(0, 0, false);
    let anchors = vec![Vec3::ZERO; 2];
    let fluid = SpringFluid::new(anchors, [0.; 5], Vec3::ZERO).unwrap();
    assert!(fsi.attach_fluid_system(fluid, &system));
    let mut other = bodies();
    assert!(fsi.attach_multibody_system(&mut other, &[1, 0]));
    assert_eq!(fsi.bodies().collect::<Vec<_>>(), [1, 0]);
    assert_eq!(fsi.interface().num_nodes_1d(), 6);
    fsi.step(&mut other, 1e-3).unwrap();
    system = other;
    assert_eq!(
        system.body(0).unwrap().accumulator(0).unwrap().force,
        Vec3::ZERO
    );
    // Node 2 is node 1 of the second segment mesh only.
    let n = nodes()[2];
    let expected = -(n.pos * 4. + n.vel * 0.3 + n.acc * 0.01) * 1.001 + Vec3::new(0., 0., 0.1);
    assert!((fsi.node_forces()[2] - expected).norm() < 1e-14);
}

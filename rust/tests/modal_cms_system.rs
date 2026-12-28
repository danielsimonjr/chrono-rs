//! Replay of the item lists of `ChCmsAssembly` and of its reduced assembly stepped in a
//! `ChSystemNSC` (modal-cms-system.sh): the counts after each list operation, the full matrices of
//! `GetSubassemblyMatrices` assembled from the items, the reduction of those matrices and the time
//! steps of the reduced assembly with a boundary body.
//!
//! Tolerances: the counts are exact. The full matrices sum the same blocks in the same order as the
//! descriptor of Chrono: 1e-15 relative to the largest entry. The reduction follows modal_cms.rs
//! (1e-8 relative, the roundoff of the solves with the internal stiffness, condition number up to
//! 1e7).
use chrono_rs::cms::{
    CmsAssembly, CmsBlock, CmsDamping, CmsError, CmsItem, CmsItems, CmsNode, CmsRow, CmsSettings,
    ItemCounts, ItemError, ItemId, ListSizes, Mat, ModalSolver, Modes, NodeRef,
};
use chrono_rs::joints::{MateLink, MotionLaws};
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::rotation::AngleSequence;
use chrono_rs::shaft::MotorFunction;

const TABLE: &str = include_str!("modal-cms-system.csv");
/// The scene with active boundary links.
const LINKS: &str = include_str!("modal-cms-links.csv");

struct Reader {
    v: Vec<f64>,
    at: usize,
}

impl Reader {
    fn new(line: &str) -> Self {
        Self {
            v: line.split(',').map(|x| x.parse().unwrap()).collect(),
            at: 0,
        }
    }
    fn next(&mut self) -> f64 {
        self.at += 1;
        self.v[self.at - 1]
    }
    fn mat(&mut self) -> Mat {
        let (r, c) = (self.next() as usize, self.next() as usize);
        let m = Mat::from_rows(r, c, &self.v[self.at..self.at + r * c]).unwrap();
        self.at += r * c;
        m
    }
    fn vec(&mut self) -> Vec<f64> {
        self.mat().data().to_vec()
    }
    fn vec3(&mut self) -> Vec3 {
        let v = self.vec();
        Vec3::new(v[0], v[1], v[2])
    }
    fn quat(&mut self) -> Quat {
        let v = self.vec();
        Quat::new(v[0], v[1], v[2], v[3])
    }
    fn m33(&mut self) -> [[f64; 3]; 3] {
        let m = self.mat();
        [0, 1, 2].map(|i| [0, 1, 2].map(|j| m.get(i, j)))
    }
    fn done(&self) {
        assert_eq!(self.at, self.v.len());
    }
}

fn error(a: &[f64], b: &[f64]) -> f64 {
    assert_eq!(a.len(), b.len());
    let scale = b.iter().fold(0_f64, |s, x| s.max(x.abs()));
    let diff = a
        .iter()
        .zip(b)
        .fold(0_f64, |s, (x, y)| s.max((x - y).abs()));
    if scale > 0. {
        diff / scale
    } else {
        diff
    }
}

fn rows(tag: &str) -> impl Iterator<Item = &'static str> + '_ {
    rows_of(TABLE, tag)
}

fn rows_of<'a>(table: &'static str, tag: &'a str) -> impl Iterator<Item = &'static str> + 'a {
    table
        .lines()
        .filter(move |l| l.split(',').next() == Some(tag))
}

/// The scene of the generator, built from its item rows: the identifiers of b1, the fixed boundary
/// body, b3, the fixed internal body, the boundary mesh, the internal mesh, the links (boundary,
/// then internal) and the load container.
struct Scene {
    items: CmsItems,
    bodies: Vec<ItemId>,
    boundary_mesh: ItemId,
    internal_mesh: ItemId,
    links: Vec<ItemId>,
    loads: ItemId,
}

fn scene() -> Scene {
    scene_of(TABLE)
}

fn scene_of(table: &'static str) -> Scene {
    let mut items = CmsItems::new();
    // Bodies in the order of the table, then nodes: the frames that elements and links name.
    let mut bodies = Vec::new();
    let mut frames: Vec<(bool, usize, NodeRef)> = Vec::new();
    let mut boundary_nodes = Vec::new();
    let mut internal_nodes = Vec::new();
    for line in rows_of(table, "2") {
        let mut r = Reader::new(line);
        r.next();
        match r.next() as usize {
            0 => {
                let boundary = r.next() == 1.;
                let fixed = r.next() == 1.;
                let mass = r.next();
                let inertia = r.m33();
                let (p, q) = (r.vec3(), r.quat());
                r.done();
                let mut node = CmsNode::new(p, q, mass, inertia);
                node.fixed = fixed;
                let item = CmsItem::body(node);
                let id = if boundary {
                    items.add_body(item)
                } else {
                    items.add_internal_body(item)
                }
                .unwrap();
                frames.push((true, 0, NodeRef { item: id, node: 0 }));
                bodies.push(id);
            }
            1 => {
                let boundary = r.next() == 1.;
                let (p, q) = (r.vec3(), r.quat());
                let mass = r.next();
                let inertia = r.m33();
                r.done();
                let list = if boundary {
                    &mut boundary_nodes
                } else {
                    &mut internal_nodes
                };
                frames.push((
                    false,
                    usize::from(!boundary),
                    NodeRef {
                        item: 0,
                        node: list.len(),
                    },
                ));
                list.push(CmsNode::new(p, q, mass, inertia));
            }
            _ => {}
        }
    }
    let boundary_mesh = items
        .add_mesh(CmsItem::mesh(boundary_nodes, vec![]))
        .unwrap();
    let internal_mesh = items.next_id();
    let node = |frames: &[(bool, usize, NodeRef)], k: usize| {
        let (body, mesh, r) = frames[k];
        if body {
            r
        } else {
            NodeRef {
                item: [boundary_mesh, internal_mesh][mesh],
                node: r.node,
            }
        }
    };
    let mut elements = Vec::new();
    let mut links = Vec::new();
    for line in rows_of(table, "2") {
        let mut r = Reader::new(line);
        r.next();
        match r.next() as usize {
            2 => {
                let (a, b) = (r.next() as usize, r.next() as usize);
                let (k, d, m) = (r.vec(), r.vec(), r.vec());
                r.done();
                elements.push(CmsBlock {
                    nodes: vec![node(&frames, a), node(&frames, b)],
                    stiffness: k,
                    damping: d,
                    mass: m,
                });
            }
            3 => {
                let boundary = r.next() == 1.;
                let active = r.next() == 1.;
                let (a, b) = (r.next() as usize, r.next() as usize);
                let cq = r.mat();
                r.done();
                let rows = (0..cq.rows())
                    .map(|i| CmsRow {
                        nodes: [node(&frames, a), node(&frames, b)],
                        jacobian: [
                            std::array::from_fn(|j| cq.get(i, j)),
                            std::array::from_fn(|j| cq.get(i, 6 + j)),
                        ],
                        unilateral: false,
                    })
                    .collect();
                let mut link = CmsItem::link(rows);
                link.set_disabled(!active);
                links.push((boundary, link));
            }
            _ => {}
        }
    }
    assert_eq!(
        items
            .add_internal_mesh(CmsItem::mesh(internal_nodes, elements))
            .unwrap(),
        internal_mesh
    );
    let links = links
        .into_iter()
        .map(|(boundary, link)| {
            if boundary {
                items.add_link(link)
            } else {
                items.add_internal_link(link)
            }
            .unwrap()
        })
        .collect();
    let loads = items
        .add_internal_other_item(CmsItem::other(vec![]))
        .unwrap();
    Scene {
        items,
        bodies,
        boundary_mesh,
        internal_mesh,
        links,
        loads,
    }
}

fn counts_row(items: &CmsItems) -> Vec<usize> {
    let part = |c: ItemCounts| {
        vec![
            c.bodies,
            c.links,
            c.meshes,
            c.other_items,
            c.coords_pos,
            c.coords_vel,
            c.constraints,
            c.constraints_bilateral,
            c.constraints_unilateral,
        ]
    };
    let mut row = part(items.counts_internal());
    row.extend(part(items.counts_boundary()));
    let c = items.counts();
    row.extend([
        c.coords_pos,
        c.coords_vel,
        c.constraints,
        c.constraints_bilateral,
        c.constraints_unilateral,
        0,
    ]);
    let ListSizes {
        bodies,
        links,
        meshes,
        other_items,
    } = items.list_sizes();
    assert_eq!(
        (bodies, links, meshes, other_items),
        (
            items.bodies().len(),
            items.links().len(),
            items.meshes().len(),
            items.other_items().len()
        )
    );
    row.extend([bodies, links, meshes, other_items]);
    row.extend([
        items.bodies_internal().len(),
        items.links_internal().len(),
        items.meshes_internal().len(),
        items.other_items_internal().len(),
    ]);
    row
}

#[test]
fn item_lists_count_as_ch_cms_assembly_after_each_operation() {
    let s = scene();
    let mut items = s.items.clone();
    let (b3, fix3, off, loads, mesh) = (
        s.bodies[2],
        s.links[2],
        s.links[3],
        s.loads,
        s.internal_mesh,
    );
    let expected: Vec<Vec<usize>> = rows("1")
        .map(|l| l.split(',').skip(2).map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(expected.len(), 12);
    let check =
        |op: usize, items: &CmsItems| assert_eq!(counts_row(items), expected[op], "operation {op}");
    check(0, &items);
    let body = items.remove_internal_body(b3).unwrap();
    check(1, &items);
    let link = items.remove_internal_link(fix3).unwrap();
    check(2, &items);
    items.add_internal(body).unwrap();
    items.add_internal(link).unwrap();
    check(3, &items);
    let container = items.remove_internal(loads).unwrap();
    check(4, &items);
    items.add_internal(container).unwrap();
    let interior = items.remove_internal_mesh(mesh).unwrap();
    check(5, &items);
    items.add_internal(interior).unwrap();
    items.remove_internal(off).unwrap();
    check(6, &items);
    items.remove_all_internal_bodies();
    check(7, &items);
    items.remove_all_internal_links();
    check(8, &items);
    items.remove_all_internal_meshes();
    check(9, &items);
    items.remove_all_internal_other_items();
    check(10, &items);
    items.clear();
    check(11, &items);
}

#[test]
fn rejected_list_operations_leave_the_lists_unchanged() {
    let s = scene();
    let mut items = s.items.clone();
    let before = items.clone();
    // A removed identifier, an item of another kind, a boundary item and an unknown identifier.
    assert_eq!(
        items.remove_internal_link(s.bodies[2]),
        Err(ItemError::NotFound)
    );
    assert_eq!(
        items.remove_internal_body(s.bodies[0]),
        Err(ItemError::NotFound)
    );
    assert_eq!(items.remove_internal(9999), Err(ItemError::NotFound));
    assert_eq!(
        items.add_body(CmsItem::link(vec![])),
        Err(ItemError::WrongKind)
    );
    let mut node = CmsNode::new(Vec3::ZERO, Quat::new(1., 0., 0., 0.), 1., [[0.; 3]; 3]);
    node.rotation = Quat::new(2., 0., 0., 0.);
    assert_eq!(
        items.add_internal_body(CmsItem::body(node)),
        Err(ItemError::InvalidItem)
    );
    node.rotation = Quat::new(1., 0., 0., 0.);
    node.mass = -1.;
    assert_eq!(
        items.add_internal(CmsItem::body(node)),
        Err(ItemError::InvalidItem)
    );
    node.mass = f64::NAN;
    assert_eq!(
        items.add_internal(CmsItem::body(node)),
        Err(ItemError::InvalidItem)
    );
    node.mass = 1.;
    let bad_block = CmsBlock {
        nodes: vec![NodeRef {
            item: s.bodies[0],
            node: 0,
        }],
        stiffness: vec![0.; 35],
        damping: vec![0.; 36],
        mass: vec![0.; 36],
    };
    assert_eq!(
        items.add_internal(CmsItem::other(vec![bad_block])),
        Err(ItemError::InvalidItem)
    );
    // The largest accepted number of nodes, and one more.
    let nodes: usize = items
        .bodies()
        .into_iter()
        .chain(items.meshes())
        .map(|id| items.item(id).unwrap().0.nodes().len())
        .sum();
    let room = chrono_rs::cms::MAX_NODES - nodes;
    assert_eq!(
        items.add_internal(CmsItem::mesh(vec![node; room + 1], vec![])),
        Err(ItemError::TooLarge)
    );
    assert_eq!(items, before);
    assert!(items
        .add_internal(CmsItem::mesh(vec![node; room], vec![]))
        .is_ok());
    // The load container leaves its own list only.
    let mut items = before.clone();
    assert_eq!(
        items.remove_internal_body(s.loads),
        Err(ItemError::NotFound)
    );
    let container = items.remove_internal_other_item(s.loads).unwrap();
    assert_eq!(items.counts_internal().other_items, 0);
    assert_eq!(
        items.remove_internal_other_item(s.loads),
        Err(ItemError::NotFound)
    );
    items.add_internal_other_item(container).unwrap();
    assert_eq!(items.counts_internal(), before.counts_internal());
    // A change that alters the kind or the shape of an item is rejected.
    let mut items = before.clone();
    assert_eq!(
        items.update_item(s.links[2], |l| *l = CmsItem::other(vec![])),
        Err(ItemError::InvalidItem)
    );
    assert_eq!(items, before);
    assert!(items
        .update_item(s.links[2], |l| assert!(l.set_disabled(true)))
        .is_ok());
    assert_eq!(
        items.counts_internal().links,
        before.counts_internal().links - 1
    );
    // A row on a node that is not in the assembly: the matrices are refused.
    let mut items = before.clone();
    items.remove_internal_body(s.bodies[2]).unwrap();
    assert_eq!(
        items.subassembly_matrices().err(),
        Some(ItemError::UnknownNode)
    );
}

#[test]
fn subassembly_matrices_assemble_the_items_as_the_descriptor_of_chrono() {
    let s = scene();
    let mut r = Reader::new(rows("3").next().unwrap());
    r.next();
    let (m, k, d, cq) = (r.mat(), r.mat(), r.mat(), r.mat());
    r.done();
    let [k_rs, d_rs, m_rs, cq_rs] = s.items.subassembly_matrices().unwrap();
    for (name, a, b) in [
        ("M", &m_rs, &m),
        ("K", &k_rs, &k),
        ("R", &d_rs, &d),
        ("Cq", &cq_rs, &cq),
    ] {
        assert_eq!((a.rows(), a.cols()), (b.rows(), b.cols()), "{name}");
        let e = error(a.data(), b.data());
        assert!(e <= 1e-15, "{name}: {e:e}");
    }
    // The written files: one line per nonzero entry, from index 1, 12 digits in scientific notation.
    let files = s
        .items
        .write_subassembly_matrices([true, false, false, true], true)
        .unwrap();
    assert_eq!(
        files.iter().map(|f| f.0).collect::<Vec<_>>(),
        ["_M.dat", "_Cq.dat"]
    );
    let first = files[0].1.lines().next().unwrap();
    assert_eq!(
        first,
        format!(
            "1 1 {}",
            chrono_rs::cxx_text::scientific_point(m.get(0, 0), 12)
        )
    );
    let nonzero = m.data().iter().filter(|v| **v != 0.).count();
    assert_eq!(files[0].1.lines().count(), nonzero);
    // An empty assembly writes nothing but keeps the constraint count of its links.
    let empty = CmsItems::new();
    assert!(empty
        .subassembly_matrices()
        .unwrap()
        .iter()
        .all(|m| m.data().is_empty()));
}

/// The reduction of the full model of the items, with the modes of Chrono.
fn reduction() -> (Scene, CmsAssembly, Reader) {
    reduction_of(TABLE)
}

fn reduction_of(table: &'static str) -> (Scene, CmsAssembly, Reader) {
    let s = scene_of(table);
    let mut r = Reader::new(rows_of(table, "4").next().unwrap());
    r.next();
    let _num_modes = r.next();
    let (alpha, beta) = (r.next(), r.next());
    let _gravity = r.vec3();
    let (fp, fq) = (r.vec3(), r.quat());
    let x0 = r.vec();
    let model = s.items.full_model(fp, fq).unwrap();
    assert!(error(&model.positions, &x0) <= 1e-15);
    let eigenvalues = r.vec();
    let vectors = r.mat();
    let modes = Modes {
        eigenvalues,
        vectors: (0..vectors.cols()).map(|j| vectors.col(j)).collect(),
    };
    let frequencies = r.vec();
    let settings = CmsSettings {
        internal_nodes_update: true,
        ..CmsSettings::default()
    };
    let a = CmsAssembly::reduce_with_modes(
        &model,
        settings,
        &CmsDamping::Rayleigh { alpha, beta },
        modes,
    )
    .unwrap();
    assert!(error(a.frequencies(), &frequencies) <= 1e-12);
    // One boundary body and one boundary node, the internal body and four internal nodes, 4 modes.
    assert_eq!(a.sizes(), (2, 5, 4));
    (s, a, r)
}

#[test]
fn reduction_of_the_items_matches_ch_cms_assembly() {
    let (_, a, mut r) = reduction();
    let (psi, m, k, d) = (r.mat(), r.mat(), r.mat(), r.mat());
    r.done();
    let (m_rs, k_rs, d_rs) = a.reduced_matrices();
    for (name, x, y) in [
        ("Psi", a.reduction_matrix(), &psi),
        ("M", m_rs, &m),
        ("K", k_rs, &k),
        ("R", d_rs, &d),
    ] {
        let e = error(x.data(), y.data());
        assert!(e <= 1e-8, "{name}: {e:e}");
    }
}

fn stepped() -> chrono_rs::cms::CmsSystem {
    started(TABLE, &[]).unwrap()
}

/// The laws of the active boundary links (row 13).
fn boundary_laws(s: &Scene) -> Vec<(ItemId, MateLink)> {
    let law = |line| {
        let mut r = Reader::new(line);
        r.next();
        let link = s.links[r.next() as usize];
        let mask: [bool; 6] = std::array::from_fn(|_| r.next() == 1.);
        let frames = [0, 1].map(|_| Frame::new(r.vec3(), r.quat()));
        let mut mate = if r.next() == 1. {
            let mut laws = [MotorFunction::Constant(0.); 6];
            for law in &mut laws {
                let (kind, p) = (r.next(), [0; 4].map(|_| r.next()));
                *law = match kind as usize {
                    0 => MotorFunction::Constant(p[0]),
                    1 => MotorFunction::Ramp {
                        intercept: p[0],
                        slope: p[1],
                    },
                    _ => MotorFunction::Sine {
                        amplitude: p[0],
                        frequency_hz: p[1],
                        phase: p[2],
                        shift: p[3],
                    },
                };
            }
            let [x, y, z, a, b, c] = laws;
            MateLink::motion_imposed(MotionLaws {
                position: [x, y, z],
                angles: [a, b, c],
                sequence: AngleSequence::CardanXyz,
            })
            .unwrap()
        } else {
            MateLink::new(mask)
        };
        r.done();
        assert_eq!(mate.constrained_coords(), mask);
        assert!(mate.initialize_frames([Frame::IDENTITY; 2], true, frames));
        (link, mate)
    };
    rows_of(LINKS, "13").map(law).collect()
}

fn started(
    table: &'static str,
    laws: &[(ItemId, MateLink)],
) -> Result<chrono_rs::cms::CmsSystem, CmsError> {
    let (s, a, _) = reduction_of(table);
    let mut items = s.items.clone();
    let spin = Vec3::new(0.3, -0.5, 1.2);
    let drift = Vec3::new(0.2, 0.1, -0.05);
    items
        .update_item(s.bodies[0], |b| {
            let mut node = b.nodes()[0];
            node.velocity = drift;
            node.angular_velocity = spin;
            *b = CmsItem::body(node);
        })
        .unwrap();
    items
        .update_item(s.boundary_mesh, |m| {
            let mut node = m.nodes()[0];
            node.velocity = drift + spin.cross(node.position);
            node.angular_velocity = Vec3::new(0.31, -0.48, 1.19);
            *m = CmsItem::mesh(vec![node], vec![]);
        })
        .unwrap();
    let mut r = Reader::new(rows_of(table, "4").next().unwrap());
    r.at = 4;
    let gravity = r.vec3();
    let mut system = chrono_rs::cms::CmsSystem::with_links(a, &items, gravity, laws)?;
    let mut applied = vec![0.; 30];
    applied[..3].copy_from_slice(&[0.8, -0.3, 0.5]);
    system.set_applied(&applied).unwrap();
    Ok(system)
}

#[test]
fn reduced_assembly_steps_as_ch_system_with_its_boundary_body() {
    replay_steps(TABLE, stepped(), 1e-8, |_, _| {});
}

/// The constraint rows of an imposed motion and of a mate between boundary items (`InjectConstraints`,
/// `LoadConstraintJacobians`, `IntLoadConstraint_C` and `_Ct`, `IntLoadResidual_CqL`, `IntStateGatherReactions`):
/// states within 9e-10 relative (measured 9.9e-11), multipliers 3e-11 relative to the largest (3.6e-12), violations
/// 1.5e-15 (1.7e-16).
#[test]
fn active_boundary_links_step_as_in_ch_system() {
    let laws = boundary_laws(&scene_of(LINKS));
    let expected: Vec<_> = rows_of(LINKS, "14").collect();
    assert_eq!((laws.len(), expected.len()), (2, 40));
    let mut worst = [0_f64; 2];
    replay_steps(
        LINKS,
        started(LINKS, &laws).unwrap(),
        9e-10,
        |step, system| {
            if step == 0 {
                assert_eq!(system.boundary_reactions(), [0.; 8]);
                return;
            }
            let mut r = Reader::new(expected[step - 1]);
            r.next();
            assert_eq!(r.next() as usize, step);
            let multipliers = r.vec();
            let violations = [r.vec(), r.vec()].concat();
            r.done();
            let own: Vec<f64> = (system.boundary_links())
                .flat_map(|l| l.constraint_violation())
                .collect();
            let gap = own.iter().zip(&violations).map(|(a, b)| (a - b).abs());
            worst[0] = worst[0].max(error(&system.boundary_reactions(), &multipliers));
            worst[1] = worst[1].max(gap.fold(0., f64::max));
        },
    );
    println!("multipliers {:e}, violations {:e}", worst[0], worst[1]);
    assert!(worst[0] <= 3e-11 && worst[1] <= 1.5e-15, "{worst:?}");
}

fn replay_steps(
    table: &'static str,
    mut system: chrono_rs::cms::CmsSystem,
    tolerance: f64,
    mut check: impl FnMut(usize, &chrono_rs::cms::CmsSystem),
) {
    let mut worst = (0_f64, String::new());
    for line in rows_of(table, "5") {
        let mut r = Reader::new(line);
        r.next();
        let step = r.next() as usize;
        let time = r.next();
        let (x, v, acc) = (r.vec(), r.vec(), r.vec());
        let (fp, fq) = (r.vec3(), r.quat());
        r.done();
        if step > 0 {
            system.step(2e-3).unwrap();
        }
        assert!((system.time() - time).abs() < 1e-15);
        let (xs, vs) = system.assembly().state();
        let (frame, _) = system.assembly().floating_frame();
        let f = [fp.x, fp.y, fp.z, fq.w, fq.x, fq.y, fq.z];
        let fs = [
            frame.position.x,
            frame.position.y,
            frame.position.z,
            frame.rotation.w,
            frame.rotation.x,
            frame.rotation.y,
            frame.rotation.z,
        ];
        let mut parts = vec![
            ("x", error(&xs, &x)),
            ("v", error(&vs, &v)),
            ("F", error(&fs, &f)),
        ];
        if step > 0 {
            parts.push(("acceleration", error(system.accelerations(), &acc)));
        }
        for (name, e) in parts {
            if e > worst.0 {
                worst = (e, format!("step {step} {name}"));
            }
            assert!(e <= tolerance, "step {step} {name}: {e:e}");
        }
        check(step, &system);
    }
    println!("worst {:e} at {}", worst.0, worst.1);
}

#[test]
fn largest_block_over_all_nodes_assembles() {
    let s = scene();
    let mut items = s.items.clone();
    let unit = CmsNode::new(
        Vec3::ZERO,
        Quat::new(1., 0., 0., 0.),
        1.,
        [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
    );
    let mesh = items
        .add_internal_mesh(CmsItem::mesh(vec![unit; 111], vec![]))
        .unwrap();
    let mut refs: Vec<NodeRef> = s
        .bodies
        .iter()
        .map(|&b| NodeRef { item: b, node: 0 })
        .collect();
    refs.push(NodeRef {
        item: s.boundary_mesh,
        node: 0,
    });
    refs.extend((0..4).map(|k| NodeRef {
        item: s.internal_mesh,
        node: k,
    }));
    refs.extend((0..111).map(|k| NodeRef {
        item: mesh,
        node: k,
    }));
    let mut diagonal = vec![0.; 720 * 720];
    (0..720).for_each(|i| diagonal[i * 721] = 1.);
    let big = CmsItem::other(vec![CmsBlock {
        nodes: refs,
        stiffness: diagonal.clone(),
        damping: vec![0.; 720 * 720],
        mass: diagonal,
    }]);
    items.add_internal_other_item(big.clone()).unwrap();
    let before = items.clone();
    assert_eq!(items.add_internal_other_item(big), Err(ItemError::TooLarge));
    assert_eq!(items, before);
    let [k, _, m, _] = items.subassembly_matrices().unwrap();
    assert_eq!(m.rows(), 6 * 118);
    assert_eq!(k.get(0, 0), 1.);
}

#[test]
fn fixed_mesh_nodes_have_no_coordinates() {
    // ChMesh::Setup counts the free nodes only; their variables are disabled in the descriptor.
    let s = scene();
    let mut items = s.items.clone();
    let before = items.counts_internal();
    let mut node = CmsNode::new(
        Vec3::new(2., 0., 0.),
        Quat::new(1., 0., 0., 0.),
        0.5,
        [[0.1, 0., 0.], [0., 0.1, 0.], [0., 0., 0.1]],
    );
    let free = node;
    node.fixed = true;
    let id = items.next_id();
    let block = CmsBlock {
        nodes: vec![NodeRef { item: id, node: 0 }, NodeRef { item: id, node: 1 }],
        stiffness: (0..144)
            .map(|i| if i % 13 == 0 { 2. } else { 0. })
            .collect(),
        damping: vec![0.; 144],
        mass: vec![0.; 144],
    };
    items
        .add_internal_mesh(CmsItem::mesh(vec![free, node], vec![block]))
        .unwrap();
    let after = items.counts_internal();
    assert_eq!(after.meshes, before.meshes + 1);
    assert_eq!(after.coords_vel, before.coords_vel + 6);
    assert_eq!(after.coords_pos, before.coords_pos + 7);
    let [k, _, m, cq] = items.subassembly_matrices().unwrap();
    let n = items.counts().coords_vel;
    assert_eq!((k.rows(), cq.cols()), (n, n));
    // The free node is last: its mass and its part of the element; the fixed node drops out.
    assert_eq!(m.get(n - 6, n - 6), 0.5);
    assert_eq!(k.get(n - 1, n - 1), 2.);
}

// Compare the diagonal and dropped couplings with the current C++ assembly after 40 steps.
// Independently check the pre-fix accumulator retained by compiled_quirks. Then ForceToRest.
#[test]
fn lumped_mass_and_rest_as_ch_cms_assembly() {
    let mut system = stepped();
    for _ in 0..40 {
        system.step(2e-3).unwrap();
    }
    let a = system.assembly();
    let mass = &a.modal_matrices().mass;
    let n = mass.rows();
    // The upper off-diagonal entries, as ChBody::IntLoadLumpedMass_Md adds those of its inertia
    // (ChBody.cpp:250).
    let off_diagonal: f64 = (0..n)
        .flat_map(|i| (0..n).map(move |j| (i, j)))
        .filter(|(i, j)| i < j)
        .map(|(i, j)| mass.get(i, j))
        .sum();
    assert!(off_diagonal.abs() > 1e-3);
    for line in rows("6") {
        let mut r = Reader::new(line);
        r.next();
        let fill = r.next();
        let (md_cpp, err_cpp) = (r.vec(), r.next());
        r.done();
        let mut md = vec![fill; n];
        let mut err = 0.5;
        a.load_lumped_mass(&mut md, 0, &mut err, 0.7, true).unwrap();
        assert!(error(&md, &md_cpp) <= 1e-8, "Md {:e}", error(&md, &md_cpp));
        let archived = 0.5 + md.iter().skip(1).sum::<f64>();
        assert!((err - archived).abs() <= 1e-12);
        assert!((err - err_cpp).abs() > 1.);
        let mut own = vec![fill; n];
        let mut own_err = 0.5;
        a.load_lumped_mass(&mut own, 0, &mut own_err, 0.7, false)
            .unwrap();
        assert_eq!(own, md);
        assert!((own_err - err_cpp).abs() <= 1e-8 * err_cpp.abs().max(1.));
        assert!((own_err - 0.5 - off_diagonal).abs() <= 1e-14 * off_diagonal.abs().max(1.));
    }
    // At an offset, into a longer vector; rejected calls leave Md and err unchanged.
    let mut md = vec![1.; n + 3];
    let mut err = 0.;
    a.load_lumped_mass(&mut md, 3, &mut err, 2., false).unwrap();
    assert_eq!(&md[..3], &[1.; 3]);
    assert_eq!(md[3], 1. + 2. * mass.get(0, 0));
    let before = (md.clone(), err);
    for (offset, c, e) in [
        (4, 1., 0.),
        (usize::MAX, 1., 0.),
        (0, f64::NAN, 0.),
        (0, 1., f64::INFINITY),
    ] {
        let mut e = if e == 0. { err } else { e };
        assert_eq!(
            a.load_lumped_mass(&mut md, offset, &mut e, c, false),
            Err(CmsError::InvalidInput)
        );
    }
    assert_eq!((md, err), before);
    // ForceToRest: positions kept, velocities and modal accelerations zero.
    let mut r = Reader::new(rows("7").next().unwrap());
    r.next();
    let (x, v, acc) = (r.vec(), r.vec(), r.vec());
    r.done();
    system.force_to_rest().unwrap();
    let (xs, vs) = system.assembly().state();
    assert!(error(&xs, &x) <= 1e-8, "x {:e}", error(&xs, &x));
    assert!(v.iter().chain(&acc).all(|&z| z == 0.));
    assert!(vs.iter().chain(system.accelerations()).all(|&z| z == 0.));
}

// SaveReducedModel and LoadReducedModel: the loaded assembly equals the saved one in every member
// (the factors of K_IIc rebuilt), and steps on as the saved one, bit for bit. Damaged, truncated
// and foreign archives are rejected, and so is an assembly of other sizes in a system.
#[test]
fn reduced_model_archive_restores_the_assembly() {
    let mut system = stepped();
    for _ in 0..20 {
        system.step(2e-3).unwrap();
    }
    let bytes = system.assembly().save_reduced_model().unwrap();
    let loaded = CmsAssembly::load_reduced_model(&bytes).unwrap();
    assert_eq!(format!("{loaded:?}"), format!("{:?}", system.assembly()));
    let mut restored = stepped();
    restored.set_assembly(loaded).unwrap();
    for _ in 0..20 {
        system.step(2e-3).unwrap();
        restored.step(2e-3).unwrap();
        assert_eq!(restored.assembly().state(), system.assembly().state());
        assert_eq!(restored.accelerations(), system.accelerations());
    }
    for k in [0, 12, bytes.len() / 2, bytes.len() - 1] {
        let mut damaged = bytes.clone();
        damaged[k] ^= 0x10;
        assert_eq!(
            CmsAssembly::load_reduced_model(&damaged).err(),
            Some(CmsError::InvalidInput)
        );
    }
    for cut in [0, 3, 16, bytes.len() - 5] {
        assert!(CmsAssembly::load_reduced_model(&bytes[..cut]).is_err());
    }
    // The archive of another reduction does not fit the system.
    let (_, other, _) = reduction();
    let small = CmsAssembly::reduce_with_modes(
        &scene()
            .items
            .full_model(Vec3::ZERO, Quat::new(1., 0., 0., 0.))
            .unwrap(),
        CmsSettings::default(),
        &CmsDamping::None,
        Modes {
            eigenvalues: other.eigenvalues()[..2].to_vec(),
            vectors: other.eigenvectors()[..2].to_vec(),
        },
    )
    .unwrap();
    let before = format!("{:?}", restored.assembly());
    assert_eq!(restored.set_assembly(small), Err(CmsError::InvalidInput));
    assert_eq!(format!("{:?}", restored.assembly()), before);
}

#[test]
fn loaded_assembly_keeps_the_modal_accelerations() {
    let mut system = stepped();
    for _ in 0..5 {
        system.step(2e-3).unwrap();
    }
    let accelerations = system.accelerations().to_vec();
    assert!(accelerations.iter().any(|a| *a != 0.));
    let loaded =
        CmsAssembly::load_reduced_model(&system.assembly().save_reduced_model().unwrap()).unwrap();
    assert_eq!(loaded.modal_accelerations(), &accelerations[..]);
    let mut restored = stepped();
    restored.set_assembly(loaded).unwrap();
    assert_eq!(restored.accelerations(), &accelerations[..]);
    system.step(2e-3).unwrap();
    restored.step(2e-3).unwrap();
    assert_eq!(restored.assembly().state(), system.assembly().state());
    assert_eq!(restored.accelerations(), system.accelerations());
}

// The internal reactions (IntStateScatterReactions in the reduced state) after each step, as
// IntStateGatherReactions of the two active internal links gives them. Tolerance: the multipliers
// are linear in the elastic coordinates through the multiplier rows of Psi, so they carry the
// 1e-8 relative roundoff of the reduction and of the steps.
#[test]
fn internal_reactions_are_those_of_ch_cms_assembly() {
    let mut system = stepped();
    assert_eq!(
        system.assembly().internal_reactions().map(|l| l.len()),
        Some(12)
    );
    let mut worst = 0_f64;
    for line in rows("8") {
        let mut r = Reader::new(line);
        r.next();
        let _step = r.next();
        let expected = r.v[r.at..].to_vec();
        system.step(2e-3).unwrap();
        let e = error(&system.assembly().internal_reactions().unwrap(), &expected);
        worst = worst.max(e);
        assert!(e <= 1e-8, "{e:e}");
    }
    println!("worst {worst:e}");
    // Without the internal update Chrono recovers nothing.
    let (s, _, _) = reduction();
    let model = s
        .items
        .full_model(Vec3::ZERO, Quat::new(1., 0., 0., 0.))
        .unwrap();
    let (_, a, _) = reduction();
    let off = CmsAssembly::reduce_with_modes(
        &model,
        CmsSettings::default(),
        &CmsDamping::None,
        Modes {
            eigenvalues: a.eigenvalues().to_vec(),
            vectors: a.eigenvectors().to_vec(),
        },
    )
    .unwrap();
    assert_eq!(off.internal_reactions(), None);
}

// IntStateGetIncrement between the states of steps 39 and 40, from the states of the table: a
// closed form (differences and the rotation vector of q⁻¹ q_new), 1e-14 absolute.
#[test]
fn state_increment_is_that_of_ch_cms_assembly() {
    let (_, a, _) = reduction();
    let mut r = Reader::new(rows("9").next().unwrap());
    r.next();
    let (x_new, x, dv) = (r.vec(), r.vec(), r.vec());
    r.done();
    let ours = a.state_increment(&x_new, &x).unwrap();
    assert!(
        error(&ours, &dv) <= 1e-14 || ours.iter().zip(&dv).all(|(p, q)| (p - q).abs() <= 1e-14)
    );
    // The increment applied to x gives x_new back.
    let back = a.state_add(&x, &ours).unwrap();
    assert!(back.iter().zip(&x_new).all(|(p, q)| (p - q).abs() <= 1e-14));
    assert!(a.state_increment(&x_new[1..], &x).is_err());
    assert!(a.state_increment(&x_new, &x[1..]).is_err());
    let mut bad = x.clone();
    bad[0] = f64::NAN;
    assert!(a.state_increment(&x_new, &bad).is_err());
    assert!(a.state_add(&x, &ours[1..]).is_err());
}

// ComputeQuadraticVelocityJacobian at the state of step 40 for the corotated velocities of the
// table. The state matches to 1e-8 (the steps), so the Jacobian is compared at 1e-8 relative.
#[test]
fn quadratic_velocity_jacobian_is_that_of_ch_cms_assembly() {
    let mut system = stepped();
    for _ in 0..40 {
        system.step(2e-3).unwrap();
    }
    let mut r = Reader::new(rows("11").next().unwrap());
    r.next();
    let (v_loc, jacobian) = (r.vec(), r.mat());
    r.done();
    let a = system.assembly();
    assert!(error(&a.local_velocities(), &v_loc) <= 1e-8);
    let ours = a.quadratic_velocity_jacobian(&v_loc).unwrap();
    let e = error(ours.data(), jacobian.data());
    println!("Jacobian {e:e}");
    assert!(e <= 1e-8, "{e:e}");
    assert!(a.quadratic_velocity_jacobian(&v_loc[1..]).is_err());
}

#[test]
fn supports_checkpoint_only_before_the_reduction() {
    let mut r = Reader::new(rows("10").next().unwrap());
    r.next();
    let (before, after) = (r.next() == 1., r.next() == 1.);
    r.done();
    let (s, a, _) = reduction();
    assert_eq!(s.items.supports_checkpoint(), before);
    assert_eq!(a.supports_checkpoint(), after);
}

// SetModalSolver(ChSolverSparseLU) against the default ChSolverSparseQR, with the same modes: both
// reductions match their C++ rows to 1e-8 relative (the roundoff of the solves with K_IIc).
#[test]
fn modal_solver_choice_matches_ch_cms_assembly() {
    let (s, qr, _) = reduction();
    assert_eq!(qr.settings().modal_solver, ModalSolver::SparseQr);
    let mut r = Reader::new(rows("12").next().unwrap());
    r.next();
    assert_eq!(r.next(), 1.);
    let (psi, m, k, d) = (r.mat(), r.mat(), r.mat(), r.mat());
    r.done();
    let mut r4 = Reader::new(rows("4").next().unwrap());
    r4.at = 4;
    let _gravity = r4.vec3();
    let (fp, fq) = (r4.vec3(), r4.quat());
    let model = s.items.full_model(fp, fq).unwrap();
    let settings = CmsSettings {
        internal_nodes_update: true,
        modal_solver: ModalSolver::SparseLu,
        ..CmsSettings::default()
    };
    let lu = CmsAssembly::reduce_with_modes(
        &model,
        settings,
        &CmsDamping::Rayleigh {
            alpha: 0.01,
            beta: 2e-4,
        },
        Modes {
            eigenvalues: qr.eigenvalues().to_vec(),
            vectors: qr.eigenvectors().to_vec(),
        },
    )
    .unwrap();
    assert_eq!(lu.settings().modal_solver, ModalSolver::SparseLu);
    let (m_rs, k_rs, d_rs) = lu.reduced_matrices();
    for (name, x, y) in [
        ("Psi", lu.reduction_matrix(), &psi),
        ("M", m_rs, &m),
        ("K", k_rs, &k),
        ("R", d_rs, &d),
    ] {
        let e = error(x.data(), y.data());
        assert!(e <= 1e-8, "{name}: {e:e}");
    }
    let archived = CmsAssembly::load_reduced_model(&lu.save_reduced_model().unwrap()).unwrap();
    assert_eq!(archived.settings().modal_solver, ModalSolver::SparseLu);
}

// The timers of a reduction with a clock that counts its calls (1 ns per call): each phase spans
// one tick; Chrono times the eigenvalue solve only.
#[test]
fn timers_read_the_clock_of_the_caller() {
    let (s, _, _) = reduction();
    let model = s
        .items
        .full_model(Vec3::ZERO, Quat::new(1., 0., 0., 0.))
        .unwrap();
    let solver = chrono_rs::modal_eigen::KrylovSchurSolver::default();
    for quirks in [false, true] {
        let mut settings = CmsSettings::default();
        settings.quirks.compiled_quirks = quirks;
        let mut tick = 0_u64;
        let mut clock = || {
            tick += 1;
            tick
        };
        let mut a = CmsAssembly::reduce_with_clock(
            &model,
            settings,
            &CmsDamping::None,
            4,
            &solver,
            &mut clock,
        )
        .unwrap();
        let other = if quirks { 0. } else { 1e-9 };
        assert_eq!(a.time_modal_solver(), 1e-9);
        assert_eq!(a.time_matrix_assembly(), other);
        assert_eq!(a.time_setup(), other);
        a.reset_timers();
        assert_eq!(
            (
                a.time_modal_solver(),
                a.time_matrix_assembly(),
                a.time_setup()
            ),
            (0., 0., 0.)
        );
    }
    let mut backwards = 10_u64;
    let mut clock = || {
        backwards -= 1;
        backwards
    };
    assert_eq!(
        CmsAssembly::reduce_with_clock(
            &model,
            CmsSettings::default(),
            &CmsDamping::None,
            4,
            &solver,
            &mut clock
        )
        .err(),
        Some(CmsError::InvalidInput)
    );
}

#[test]
fn boundary_links_need_their_law() {
    let s = scene_of(LINKS);
    let laws = boundary_laws(&s);
    let refused = |laws: &[(ItemId, MateLink)]| started(LINKS, laws).is_err();
    assert!(!refused(&laws));
    // Another order names the same links.
    assert!(!refused(&[laws[1].clone(), laws[0].clone()]));
    assert!(refused(&laws[..1]));
    assert!(refused(&[laws[0].clone(), laws[0].clone()]));
    // An internal or disabled link, an unknown one, another number of rows and a tangent stiffness.
    for id in [s.links[0], s.links[3], 9999] {
        assert!(refused(&[laws[0].clone(), (id, laws[1].1.clone())]));
    }
    assert!(refused(&[laws[0].clone(), (laws[1].0, laws[0].1.clone())]));
    let mut stiff = laws.clone();
    stiff[1].1.set_use_tangent_stiffness(true);
    assert!(refused(&stiff));
    // A rejected step keeps the state, the multipliers and the violations.
    let mut system = started(LINKS, &laws).unwrap();
    system.step(2e-3).unwrap();
    let before = (system.assembly().state(), system.boundary_reactions());
    assert!(system.step(1e300).is_err());
    assert_eq!(
        (system.assembly().state(), system.boundary_reactions()),
        before
    );
}

#[test]
fn system_refuses_active_boundary_links() {
    let (s, a, _) = reduction();
    let mut items = s.items.clone();
    items
        .update_item(s.links[0], |l| {
            l.set_disabled(false);
        })
        .unwrap();
    assert!(chrono_rs::cms::CmsSystem::new(a, &items, Vec3::ZERO).is_err());
}

// Rotation matrix (rows) of a unit quaternion.
fn matrix(q: Quat) -> [[f64; 3]; 3] {
    let (w, x, y, z) = (q.w, q.x, q.y, q.z);
    [
        [
            1. - 2. * (y * y + z * z),
            2. * (x * y - w * z),
            2. * (x * z + w * y),
        ],
        [
            2. * (x * y + w * z),
            1. - 2. * (x * x + z * z),
            2. * (y * z - w * x),
        ],
        [
            2. * (x * z - w * y),
            2. * (y * z + w * x),
            1. - 2. * (x * x + y * y),
        ],
    ]
}

// ComputeMassCenterFrame: the centre of mass of Chrono's F0 and its principal axes, up to the
// order and the signs of the axes, which Chrono takes from the unsymmetric Eigen solver.
// The axes are columns of row-major matrices: index loops read clearer than iterators here.
#[allow(clippy::needless_range_loop)]
#[test]
fn mass_center_frame_is_the_initial_floating_frame_of_chrono() {
    let s = scene();
    let mut r = Reader::new(rows("4").next().unwrap());
    for _ in 0..4 {
        r.next();
    }
    let _gravity = r.vec3();
    let (fp, fq) = (r.vec3(), r.quat());
    let mut mismatch = Vec::new();
    for quirks in [true, false] {
        let f = s.items.mass_center_frame(quirks).unwrap();
        let e = (f.position - fp).norm() / fp.norm();
        assert!(e <= 1e-12, "position {e:e}");
        assert!(f.mass > 0.);
        // R_rsᵀ R_chrono is a signed permutation.
        let (a, b) = (matrix(f.rotation), matrix(fq));
        let mut worst = 0_f64;
        for i in 0..3 {
            for k in 0..3 {
                let d: f64 = (0..3).map(|l| a[l][i] * b[l][k]).sum();
                worst = worst.max(d.abs().min((d.abs() - 1.).abs()));
            }
        }
        mismatch.push(worst);
        // The axes diagonalize the inertia about the centre of mass, in ascending order.
        let mut moments = [0.; 3];
        for (i, m) in moments.iter_mut().enumerate() {
            let ji: Vec<f64> = (0..3)
                .map(|row| (0..3).map(|c| f.inertia[row][c] * a[c][i]).sum())
                .collect();
            *m = (0..3).map(|row| a[row][i] * ji[row]).sum();
            for row in 0..3 {
                assert!((ji[row] - *m * a[row][i]).abs() <= 1e-10 * f.inertia[0][0].abs().max(1.));
            }
        }
        assert!(moments[0] <= moments[1] && moments[1] <= moments[2]);
    }
    println!("axes against Chrono, compiled quirks then default: {mismatch:?}");
    assert!(mismatch[0] <= 1e-8, "{mismatch:?}");
    // The scene has a rotated body: Chrono's unrotated inertia moves the axes.
    assert!(mismatch[1] > 1e-4, "{mismatch:?}");
    // One body rotated by q with inertia diag(1, 2, 3) in its frame: the principal axes are the
    // body axes (ascending moments), at the body position; Chrono's tensor stays diag(1, 2, 3).
    let q = Quat::new(0.9, 0.3, -0.2, 0.25).normalized();
    let mut one = CmsItems::new();
    let mut node = CmsNode::new(
        Vec3::new(1., 2., 3.),
        q,
        5.,
        [[1., 0., 0.], [0., 2., 0.], [0., 0., 3.]],
    );
    node.velocity = Vec3::ZERO;
    one.add_body(CmsItem::body(node)).unwrap();
    let f = one.mass_center_frame(false).unwrap();
    assert_eq!(f.mass, 5.);
    assert!((f.position - Vec3::new(1., 2., 3.)).norm() <= 1e-15);
    let (a, b) = (matrix(f.rotation), matrix(q));
    for i in 0..3 {
        let d: f64 = (0..3).map(|l| a[l][i] * b[l][i]).sum();
        assert!((d.abs() - 1.).abs() <= 1e-12, "axis {i}: {d}");
    }
    let chrono = one.mass_center_frame(true).unwrap();
    assert_eq!(chrono.inertia, [[1., 0., 0.], [0., 2., 0.], [0., 0., 3.]]);
    // Without mass, the first free node; without any node, nothing.
    let mut massless = CmsItems::new();
    massless
        .add_body(CmsItem::body(CmsNode::new(
            Vec3::new(4., 0., 0.),
            q,
            0.,
            [[0.; 3]; 3],
        )))
        .unwrap();
    let f = massless.mass_center_frame(false).unwrap();
    assert_eq!(
        (f.mass, f.position, f.rotation),
        (0., Vec3::new(4., 0., 0.), q)
    );
    assert!(CmsItems::new().mass_center_frame(false).is_none());
}

// ArchiveOut and ArchiveIn of the item lists: the restored container equals the archived one
// (lists, identifiers, disabled items, nodes, blocks and rows), assembles the same matrices and
// gives the next identifier; damaged, truncated and foreign archives leave the lists unchanged.
#[test]
fn item_lists_archive_restores_the_container() {
    let s = scene();
    let bytes = s.items.archive_out().unwrap();
    let mut restored = CmsItems::new();
    restored.add_body(scene_body()).unwrap();
    restored.archive_in(&bytes).unwrap();
    assert_eq!(restored, s.items);
    assert_eq!(
        restored.subassembly_matrices().unwrap(),
        s.items.subassembly_matrices().unwrap()
    );
    assert_eq!(restored.next_id(), s.items.next_id());
    assert_eq!(counts_row(&restored), counts_row(&s.items));
    let before = restored.clone();
    for k in [0, 12, bytes.len() / 2, bytes.len() - 1] {
        let mut damaged = bytes.clone();
        damaged[k] ^= 0x04;
        assert_eq!(restored.archive_in(&damaged), Err(ItemError::InvalidItem));
    }
    for cut in [0, 3, 16, bytes.len() - 5] {
        assert!(restored.archive_in(&bytes[..cut]).is_err());
    }
    let (_, a, _) = reduction();
    assert!(restored
        .archive_in(&a.save_reduced_model().unwrap())
        .is_err());
    assert_eq!(restored, before);
}

fn scene_body() -> CmsItem {
    CmsItem::body(CmsNode::new(
        Vec3::ZERO,
        Quat::new(1., 0., 0., 0.),
        1.,
        [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
    ))
}

// Setup counts the unilateral constraints apart from the bilateral ones (ChAssembly::Setup).
#[test]
fn unilateral_rows_are_counted_apart() {
    let mut items = CmsItems::new();
    let a = items.add_body(scene_body()).unwrap();
    let b = items.add_internal_body(scene_body()).unwrap();
    let row = |unilateral| CmsRow {
        nodes: [NodeRef { item: a, node: 0 }, NodeRef { item: b, node: 0 }],
        jacobian: [[1.; 6], [-1.; 6]],
        unilateral,
    };
    items
        .add_internal_link(CmsItem::link(vec![row(false), row(true), row(false)]))
        .unwrap();
    for c in [items.counts_internal(), items.counts()] {
        assert_eq!(
            (
                c.constraints,
                c.constraints_bilateral,
                c.constraints_unilateral
            ),
            (3, 2, 1)
        );
    }
    assert_eq!(items.counts_boundary().constraints, 0);
}

// A wrong length or a non-finite load is refused and the loads of the next step are the old ones.
#[test]
fn rejected_loads_leave_the_system_unchanged() {
    let (mut a, mut b) = (stepped(), stepped());
    let dt = 1e-3;
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut loads = vec![0.; 30];
        loads[29] = bad;
        assert!(a.set_applied(&loads).is_err());
    }
    assert!(a.set_applied(&[0.; 29]).is_err());
    a.step(dt).unwrap();
    b.step(dt).unwrap();
    assert_eq!(a.accelerations(), b.accelerations());
    assert_eq!(a.assembly().state(), b.assembly().state());
}

//! Replays src/tests/rust/fea-ffrf-mesh.sh: ChFfrfReduction::Build and BuildWithRotations of ChFfrfReduction.h on
//! meshes of tetrahedra, hexahedra, bars and Euler beams, and the refused meshes. The generator lists the codes.
use chrono_rs::beam::euler::{GenericSection, MemberSection, Shape, SimpleSection};
use chrono_rs::beam::{Section as Placement, SectionMass};
use chrono_rs::ffrf::reduction::{
    Reduction, ReductionError, ReductionResult, SourceElement, SourceMesh, SourceNode,
};
use chrono_rs::hexa::Material;
use chrono_rs::math::{Frame, Quat, Vec3};

type Rows = Vec<(usize, Vec<f64>)>;

fn case(id: usize) -> Rows {
    include_str!("fea-ffrf-mesh.csv")
        .lines()
        .filter_map(|l| {
            let mut f = l.split(',').map(|x| x.parse::<f64>().unwrap());
            (f.next()? as usize == id).then(|| (f.next().unwrap() as usize, f.collect()))
        })
        .collect()
}

fn all(rows: &Rows, code: usize) -> impl Iterator<Item = &[f64]> {
    rows.iter()
        .filter(move |r| r.0 == code)
        .map(|r| r.1.as_slice())
}

fn row(rows: &Rows, code: usize) -> &[f64] {
    all(rows, code).next().unwrap()
}

fn ids(v: &[f64]) -> Vec<u32> {
    v.iter().map(|&x| x as u32).collect()
}

fn generic(center: f64) -> MemberSection {
    MemberSection::Generic(GenericSection {
        ea: 18000.,
        gj: 1.2,
        eiy: 1.35,
        eiz: 2.5,
        placement: Placement {
            rotation: 0.37,
            centroid: [0.004, -0.007],
            shear_center: [-0.01, 0.003],
        },
        mass: SectionMass {
            mass_per_length: 1.125,
            polar_inertia_per_length: 0.0004 - 1.125 * center * center,
            mass_center: [center, 0.],
            ..SectionMass::default()
        },
        alpha: 0.5,
        beta: 0.004,
    })
}

fn rectangle() -> MemberSection {
    let mut s = SimpleSection {
        young: 2e7,
        shear: 8e6,
        density: 1250.,
        ..SimpleSection::default()
    };
    s.set_shape(Shape::Rectangular {
        width_y: 0.04,
        width_z: 0.025,
    })
    .unwrap();
    MemberSection::Simple(s, Placement::default())
}

fn mesh(id: usize, rows: &Rows) -> SourceMesh {
    let nodes = row(rows, 0)
        .as_chunks::<18>()
        .0
        .iter()
        .map(|n| {
            let p = Vec3::new(n[1], n[2], n[3]);
            let mut node = if n[0] == 1. {
                SourceNode::frame(Frame::new(p, Quat::new(n[4], n[5], n[6], n[7])))
            } else {
                SourceNode::point(p)
            };
            node.mass = n[8];
            node.inertia.as_flattened_mut().copy_from_slice(&n[9..]);
            node
        })
        .collect();
    let mut elements = vec![];
    for (code, r) in rows {
        let element = match code {
            1 => {
                let n = 3 + r[1] as usize - 1;
                SourceElement::Solid {
                    nodes: ids(&r[2..n]),
                    material: Material::new(r[n], r[n + 1], r[n + 2]).unwrap(),
                }
            }
            2 => SourceElement::Operators {
                nodes: ids(&r[1..3]),
                stiffness: r[3..39].to_vec(),
                mass: r[39..].to_vec(),
                force: vec![0.; 6],
            },
            3 => SourceElement::Beam {
                nodes: [r[1] as u32, r[2] as u32],
                up: Vec3::new(r[3], r[4], r[5]),
                section: if id == 8 { rectangle() } else { generic(0.) },
                section_shape: vec![vec![[0., 1.], [r[0], 2.]]],
            },
            _ => continue,
        };
        assert_eq!(r[0], elements.len() as f64);
        elements.push(element);
    }
    SourceMesh {
        nodes,
        elements,
        ..SourceMesh::default()
    }
}

fn run(
    mesh: &SourceMesh,
    boundary: &[u32],
    settings: &[f64],
    quirks: bool,
) -> Result<ReductionResult, ReductionError> {
    let build = if settings[2] == 1. {
        Reduction::build_with_rotations
    } else {
        Reduction::build
    };
    build(
        mesh,
        boundary,
        settings[0] as u32,
        settings[1] == 1.,
        quirks,
    )
}

fn error(got: &[f64], want: &[f64]) -> f64 {
    assert_eq!(got.len(), want.len());
    let scale = want.iter().fold(1e-300_f64, |m, x| m.max(x.abs()));
    assert!(got.iter().all(|x| x.is_finite()));
    got.iter()
        .zip(want)
        .fold(0_f64, |m, (g, w)| m.max((g - w).abs()))
        / scale
}

fn dense(size: usize, entries: &[f64]) -> Vec<f64> {
    let mut a = vec![0.; size * size];
    for &[r, c, v] in entries.as_chunks::<3>().0 {
        a[r as usize * size + c as usize] += v;
    }
    a
}

fn points(p: &[Vec3]) -> Vec<f64> {
    p.iter().flat_map(|p| [p.x, p.y, p.z]).collect()
}

fn quats(q: &[Quat]) -> Vec<f64> {
    q.iter().flat_map(|q| [q.w, q.x, q.y, q.z]).collect()
}

/// The largest relative error of the assembled operators and of the reduced ones.
fn compare(r: &ReductionResult, rows: &Rows) -> [f64; 2] {
    let mut worst = [0_f64; 2];
    let mut near = |kind: usize, got: &[f64], code: usize| {
        let e = error(got, row(rows, code));
        worst[kind] = worst[kind].max(e);
    };
    let c = r.reference_center;
    near(0, &[c.x, c.y, c.z], 6);
    near(0, &points(&r.reference_positions), 7);
    near(0, &quats(&r.reference_rotations), 8);
    let offsets: Vec<f64> = r.node_dof_offsets.iter().map(|&o| f64::from(o)).collect();
    assert_eq!(offsets, row(rows, 9));
    let counts = [
        r.num_requested_modes,
        r.num_dynamic_modes,
        r.num_gravity_shapes,
    ];
    assert_eq!(counts.map(f64::from), row(rows, 10));
    near(1, &r.fixed_interface_eigenvalues, 11);
    near(1, &r.psi, 14);
    near(1, &r.model.mbar, 15);
    near(1, &r.model.kbar, 16);
    near(1, &r.model.gamma, 17);
    near(1, &r.model.m0, 18);
    if all(rows, 19).next().is_some() {
        near(1, &r.model.c, 19);
        near(1, &r.model.h, 20);
    }
    near(0, &points(&r.model.boundary_reference), 21);
    near(0, &quats(&r.model.boundary_rotations), 22);
    let surface: Vec<f64> = r.surface.iter().flatten().map(|&i| f64::from(i)).collect();
    assert_eq!(surface, row(rows, 23));
    assert_eq!(r.solid_recovery.len(), all(rows, 24).count());
    for (s, want) in r.solid_recovery.iter().zip(all(rows, 24)) {
        assert_eq!(f64::from(s.element_index), want[0]);
        assert_eq!(s.nodes.map(f64::from), want[1..5]);
        worst[0] = worst[0].max(error(s.stress.as_flattened(), &want[5..]));
    }
    assert_eq!(r.beam_recovery.len(), all(rows, 25).count());
    for (b, want) in r.beam_recovery.iter().zip(all(rows, 25)) {
        let head = [b.element_index, b.node_a, b.node_b];
        assert_eq!(head.map(f64::from), want[..3]);
        assert_eq!(b.section_shape[0][1][0], want[0]);
        worst[0] = worst[0]
            .max(error(&quats(&[b.reference_rotation]), &want[3..7]))
            .max(error(b.stiffness.as_flattened(), &want[7..]));
    }
    let size = *r.node_dof_offsets.last().unwrap() as usize;
    for (got, code) in [(&r.m, 12), (&r.k, 13)] {
        worst[0] = worst[0].max(error(got, &dense(size, row(rows, code))));
    }
    worst
}

#[test]
fn compiled_meshes() {
    let mut worst = [0_f64; 2];
    for id in 0..9 {
        let rows = case(id);
        let source = mesh(id, &rows);
        let r = run(&source, &ids(row(&rows, 4)), row(&rows, 5), true).unwrap();
        let e = compare(&r, &rows);
        println!("case {id}: operators {:.1e}, reduction {:.1e}", e[0], e[1]);
        worst = [worst[0].max(e[0]), worst[1].max(e[1])];
    }
    assert!(worst[0] < OPERATORS && worst[1] < REDUCTION);
}
// Measured 1.5e-15 for the assembled operators and the recovery data, and 5.3e-12 for the reduced model, in the frame
// whose axial and bending stiffnesses differ by four orders of magnitude.
const OPERATORS: f64 = 1e-14;
const REDUCTION: f64 = 4e-11;

/// The exact Gauss rule of the quadratic tetrahedron differs from the eight typed digits of the compiled one.
#[test]
fn quadratic_tetrahedra_by_default() {
    let rows = case(1);
    let r = run(&mesh(1, &rows), &ids(row(&rows, 4)), row(&rows, 5), false).unwrap();
    let e = compare(&r, &rows);
    println!("exact rule {e:?}");
    assert!(e[0] > 1e-11 && e[0] < 1e-7);
}

/// The first part of a message and the numbers of its diagnostic.
fn split(text: &str) -> (&str, Vec<f64>) {
    match text.rfind(" (").filter(|_| text.contains(", limit ")) {
        None => (text, vec![]),
        Some(at) => {
            let (measured, limit) = text[at + 2..text.len() - 1].split_once(", limit ").unwrap();
            (
                &text[..at],
                vec![measured.parse().unwrap(), limit.parse().unwrap()],
            )
        }
    }
}

#[test]
fn compiled_rejections() {
    let tets = case(0);
    let truss = case(4);
    let frame = case(5);
    let mut seen = 0;
    for line in include_str!("fea-ffrf-mesh.txt").lines() {
        let (label, want) = line.split_once('\t').unwrap();
        let (id, rows, mut boundary) = match label {
            "coordinates" | "reference_force" | "nonfinite_operators" | "element_rigid" => {
                (4, &truss, vec![0, 1, 2])
            }
            l if l.contains("frame") || l.contains("torque") || l.contains("rotation") => {
                (5, &frame, vec![1, 3, 4])
            }
            "turned_node" | "offset_mass" | "applied_boundary_force" => (5, &frame, vec![1, 3, 4]),
            _ => (0, &tets, vec![0, 2, 9]),
        };
        let mut m = mesh(id, rows);
        let mut settings = [0., 0., 0.];
        let spoil = |m: &mut SourceMesh, element: usize, at: usize, value: f64| {
            if let SourceElement::Operators { stiffness, .. } = &mut m.elements[element] {
                stiffness[at] += value;
            }
        };
        let one = Vec3::Y;
        match label {
            "few_boundary" => boundary = vec![0, 2],
            "no_rotational_boundary" => (boundary, settings[2]) = (vec![], 1.),
            "fixed_node" => m.nodes[4].fixed = true,
            "nonfinite_node" => m.nodes[4].pose.position.x = f64::NAN,
            "moved_node" => m.nodes[4].pose.position.x += 1e-6,
            "turned_node" => {
                let q = &mut m.nodes[2].pose.rotation;
                *q = *q * Quat::from_rotation_vector(Vec3::X * 1e-6).unwrap();
            }
            "unlisted_node" => m.elements.push(SourceElement::Solid {
                nodes: vec![0, 1, 99, 7],
                material: Material::new(1., 0., 1.).unwrap(),
            }),
            "coordinates" => m.elements.push(SourceElement::Operators {
                nodes: vec![3, 4],
                stiffness: vec![0.; 144],
                mass: vec![0.; 144],
                force: vec![0.; 12],
            }),
            "reference_force" => {
                if let SourceElement::Operators { force, .. } = &mut m.elements[4] {
                    force[0] = 0.5;
                }
            }
            "nonfinite_operators" => spoil(&mut m, 4, 7, f64::INFINITY),
            "element_rigid" => spoil(&mut m, 3, 7, 7.),
            "offset_mass" => {
                for e in &mut m.elements {
                    if let SourceElement::Beam { section, .. } = e {
                        *section = generic(0.007);
                    }
                }
            }
            "boundary_null" => boundary[2] = u32::MAX,
            "boundary_duplicate" => boundary.push(2),
            "applied_force" => m.nodes[4].force = one,
            "applied_frame_force" => m.nodes[2].force = one,
            "applied_torque" => m.nodes[2].torque = one,
            "applied_boundary_torque" => m.nodes[3].torque = one,
            "applied_boundary_force" => m.nodes[3].force = one,
            "load" => m.loads = vec![vec![0], vec![5]],
            "load_on_rotations" => m.loads = vec![vec![1, 4]],
            "contact" => m.contacts = vec![vec![], vec![2, 8]],
            "constraint" => {
                m.constraints = [0, 0, 0, 7, 7, 7].map(|n| vec![(n, 0), (n, 2)]).to_vec();
            }
            "boundary_constraint" => m.constraints = vec![vec![(0, 0)], vec![(9, 2)]],
            "too_many_modes" => settings[0] = 28.,
            _ => panic!("{label}"),
        }
        let got = match run(&m, &boundary, &settings, true) {
            Ok(_) => "no exception".to_owned(),
            Err(e) => e.0,
        };
        let ((a, x), (b, y)) = (split(&got), split(want));
        assert_eq!(a, b, "{label}");
        assert_eq!(x.len(), y.len(), "{label}");
        // The compiled text has seven digits.
        for (x, y) in x.iter().zip(&y) {
            assert!((x - y).abs() <= 1e-6 * y, "{label}: {got} against {want}");
        }
        seen += 1;
    }
    assert_eq!(seen, 25);
}

#[test]
fn rejections_of_this_port() {
    let rows = case(5);
    let good = mesh(5, &rows);
    let boundary = [1, 3, 4];
    let refused = |m: &SourceMesh, text: &str| {
        let e = Reduction::build(m, &boundary, 0, false, false).unwrap_err();
        assert!(e.0.contains(text), "{e}");
    };
    // The compiled function would read a beam without a length.
    let mut m = good.clone();
    m.elements.push(SourceElement::Beam {
        nodes: [1, 1],
        up: Vec3::Z,
        section: generic(0.),
        section_shape: vec![],
    });
    refused(&m, "invalid reference length");
    m.elements.pop();
    if let SourceElement::Beam { up, .. } = &mut m.elements[0] {
        *up = Vec3::ZERO;
    }
    refused(&m, "element 0 has nonfinite operators");
    let mut m = good.clone();
    m.elements.push(SourceElement::Solid {
        nodes: vec![0, 1, 2],
        material: Material::new(1., 0., 1.).unwrap(),
    });
    refused(&m, "unsupported coordinates");
    let mut m = good.clone();
    m.loads = vec![vec![77]];
    refused(&m, "unlisted node 77");
    m.loads.clear();
    m.constraints = vec![vec![(1, 6)]];
    refused(&m, "unlisted coordinate");
    m.constraints = vec![vec![(1, 3)]];
    refused(&m, "constraint 0 references source node 1");
    // The rotations of a boundary with six coordinates are retained.
    assert!(Reduction::build_with_rotations(&m, &boundary, 0, false, false).is_ok());
    m.constraints.clear();
    m.nodes[0].mass = f64::NAN;
    refused(&m, "zero or nonfinite");
    m.nodes[0].mass = 0.3;
    m.nodes[1].rotations = false;
    refused(&m, "incompatible coordinates");
    // The compiled overload takes nodes with rotations only.
    let e = Reduction::build_with_rotations(&mesh(0, &case(0)), &boundary, 0, false, false);
    assert_eq!(e.unwrap_err().0, "FFRF boundary node 0 is not xyzrot");
    // 170 nodes of three coordinates are the most.
    let point = |i: usize| SourceNode {
        mass: 1.,
        ..SourceNode::point(Vec3::new(i as f64, (i * i) as f64, 0.))
    };
    let mut m = SourceMesh {
        nodes: (0..171).map(point).collect(),
        ..SourceMesh::default()
    };
    refused(&m, "513 FE coordinates");
    m.nodes.pop();
    refused(&m, "zero or nonfinite");
    let loads = |lists: usize, length: usize| SourceMesh {
        loads: vec![vec![1; length]; lists],
        ..good.clone()
    };
    let build = |m: &SourceMesh| Reduction::build_with_rotations(m, &boundary, 0, false, false);
    assert!(build(&loads(SourceMesh::MAX_ITEMS, 16)).is_ok());
    assert!(build(&loads(SourceMesh::MAX_ITEMS + 1, 0)).is_err());
    assert!(build(&loads(1, SourceMesh::MAX_ITEM_ENTRIES + 1)).is_err());
    let mut m = good.clone();
    let mut shape = |points: usize| {
        if let SourceElement::Beam { section_shape, .. } = &mut m.elements[0] {
            *section_shape = vec![vec![[0.; 2]; points]];
        }
        build(&m)
    };
    // The other beams of the frame have three entries each.
    let others = 3 * (good.elements.len() - 1);
    assert!(shape(SourceMesh::MAX_ITEM_ENTRIES - 1 - others).is_ok());
    assert!(shape(SourceMesh::MAX_ITEM_ENTRIES - others).is_err());
}

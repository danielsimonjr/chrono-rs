//! Replay ChMeshFileLoader::ANCFShellFromGMFFile and BSTShellFromObjFile, and ChMeshExporter::WriteMesh and
//! WriteFrame, against src/tests/rust/fea-mesh-files.sh.
use chrono_rs::{
    beam::ancf::{CableElement, CableSection},
    fea::elements::FeaElement,
    fea::export::{write_frame, write_mesh, ExportCell, ExportNode, MAX_ITEMS, MAX_MESH_TEXT},
    math::Vec3,
    mbd_matrix::Matrix,
    mesh_io::{AncfShellMesh, BstShellMesh, Placement},
    shell_ancf::{Element, Layer, Material},
    shell_material::{KirchhoffElasticity, KirchhoffMaterial},
};
use std::rc::Rc;

// Relative to the size of the values; measured 4.3e-16, 6.5e-16 and 1.1e-16.
const GEOMETRY: f64 = 4e-15;
const FORCES: f64 = 6e-15;
const STRAIN: f64 = 1e-15;
// Measured 2.5e-7: both codes take forward differences of the forces.
const MATRIX: f64 = 1e-6;

fn rows() -> Vec<Vec<f64>> {
    include_str!("fea-mesh-files.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn of(rows: &[Vec<f64>], kind: f64, file: f64) -> Vec<&[f64]> {
    rows.iter()
        .filter(|r| r[0] == kind && r[1] == file)
        .map(|r| &r[3..])
        .collect()
}

fn text(name: &str) -> &'static str {
    let all = include_str!("fea-mesh-files.txt");
    let head = format!("=== {name}\n");
    let start = all.find(&head).unwrap() + head.len();
    let end = all[start..].find("=== ").map_or(all.len(), |e| start + e);
    &all[start..end]
}

fn v(d: &[f64]) -> Vec3 {
    Vec3::new(d[0], d[1], d[2])
}

fn placement(rows: &[Vec<f64>], file: f64) -> Placement {
    let r = rows.iter().find(|r| r[0] == 0. && r[1] == file).unwrap();
    Placement {
        scale: r[2],
        position: v(&r[3..6]),
        rotation: Matrix(std::array::from_fn(|i| {
            std::array::from_fn(|j| r[6 + 3 * i + j])
        })),
    }
}

fn near(got: &[f64], want: &[f64], scale: f64, worst: &mut f64) {
    assert_eq!(got.len(), want.len());
    for (a, b) in got.iter().zip(want) {
        *worst = worst.max((a - b).abs() / scale);
    }
}

const PLATE: &str = include_str!("../../data/fea/Plate.mesh");
const TORUS: &str = include_str!("../../data/fea/Torus.mesh");

#[test]
fn ancf_shells_match_the_medit_loader() {
    let rows = rows();
    let mut worst = 0.;
    for (file, source) in [PLATE, TORUS, text("skew.mesh")].into_iter().enumerate() {
        let file = file as f64;
        let mesh = AncfShellMesh::medit(source, placement(&rows, file), true).unwrap();
        let (nodes, elements) = (of(&rows, 1., file), of(&rows, 2., file));
        assert_eq!(
            (mesh.points.len(), mesh.elements.len()),
            (nodes.len(), elements.len())
        );
        let largest = |k: usize| nodes.iter().fold(0f64, |m, r| m.max(r[k].abs()));
        let size = largest(0).max(largest(1)).max(largest(2));
        for (i, r) in nodes.iter().enumerate() {
            let (p, d) = (mesh.points[i], mesh.directors[i]);
            near(&[p.x, p.y, p.z], &r[..3], size, &mut worst);
            near(&[d.x, d.y, d.z], &r[3..6], 1., &mut worst);
            near(&[mesh.average_area[i]], &r[6..7], largest(6), &mut worst);
            assert_eq!(mesh.boundary.contains(&i), r[7] == 1.);
        }
        for (i, r) in elements.iter().enumerate() {
            assert_eq!(mesh.elements[i].map(|n| n as f64), r[..4]);
            near(&mesh.dimensions[i], &r[4..6], r[4], &mut worst);
            // The compiled loader adds no layer.
            assert_eq!(r[6], 0.);
        }
    }
    println!("ancf shells: {worst:e}");
    assert!(worst <= GEOMETRY, "{worst:e}");
}

#[test]
fn each_corner_adds_its_own_area() {
    // A general quadrilateral has another corner area at C than at D.
    let source = "MeshVersionFormatted 2 Dimension 3 Vertices 4 0 0 0 1 4 0 0 1 3 2 0 1 0 1 0 1 \
        Quadrilaterals 1 1 2 3 4 1 End";
    let areas = |quirks| {
        AncfShellMesh::medit(source, Placement::default(), quirks)
            .unwrap()
            .average_area
    };
    // |(a - b) x (a - d)| / 4 of the two sides at each corner.
    assert_eq!(areas(false), [1., 2., 1.75, 0.75]);
    assert_eq!(areas(true), [1., 2., 0.75, 1.75]);
}

#[test]
fn refused_medit_files() {
    let at = Placement::default();
    let read = |s: &str, p| AncfShellMesh::medit(s, p, false);
    let skew = text("skew.mesh");
    assert!(read(skew, at).is_ok());
    for (from, to) in [
        ("4 5 8 7 7", "4 5 8 7"),
        ("4 5 8 7 7", "4 5 8 10 7"),
        ("4 5 8 7 7", "4 5 8 0 7"),
        ("4 5 8 7 7", "4 5 5 7 7"),
        ("2 1.9 -0.3", "2 nan -0.3"),
        ("2 1.9 -0.3", "2 1e999 -0.3"),
        ("Quadrilaterals\n4", "Quadrilaterals\n400000000"),
        // Vertex 9 without an element: the compiled director is not a number.
        ("5 6 9 8 7", "5 6 4 8 7"),
        ("Dimension 3", "Dimension 4"),
    ] {
        assert!(skew.contains(from));
        let bad = skew.replace(from, to);
        let result = read(&bad, at);
        if from == "5 6 9 8 7" {
            assert_eq!(
                result.unwrap_err().reason,
                "a vertex has no quadrilateral with an area"
            );
        } else {
            assert!(result.is_err(), "{to}");
        }
    }
    assert!(read(
        "MeshVersionFormatted 2 Dimension 3 Vertices 1 0 0 0 1 End",
        at
    )
    .is_err());
    let many = |n: usize| {
        let head = "MeshVersionFormatted 2 Dimension 3 Vertices";
        let quad = "0 0 0 1 1 0 0 1 1 1 0 1 0 1 0 1";
        let rest = "9 9 9 1 ".repeat(n - 4);
        format!("{head} {n} {quad} {rest} Quadrilaterals 1 1 2 3 4 1 End")
    };
    let reason = |n| read(&many(n), at).unwrap_err().reason;
    assert_eq!(
        reason(AncfShellMesh::MAX_ITEMS),
        "a vertex has no quadrilateral with an area"
    );
    assert_eq!(
        reason(AncfShellMesh::MAX_ITEMS + 1),
        "too many vertices or quadrilaterals"
    );
    for scale in [0., f64::NAN, 1e308] {
        assert!(read(skew, Placement { scale, ..at }).is_err(), "{scale}");
    }
}

#[test]
fn bst_shells_match_the_wavefront_loader() {
    let rows = rows();
    let mut material = KirchhoffMaterial::new(
        KirchhoffElasticity::isotropic(1e7, 0.3).unwrap(),
        None,
        None,
    );
    material.set_density(1000.).unwrap();
    let material = Rc::new(material);
    let (mut worst, mut worst_force, mut largest) = (0., 0., 0f64);
    let (mut worst_matrix, mut worst_residual) = (0., 0.);
    for (k, name) in ["cube.obj", "tetrahedron.obj", "edge.obj", "open.obj"]
        .into_iter()
        .enumerate()
    {
        let file = 3. + k as f64;
        let mesh = BstShellMesh::wavefront(text(name), placement(&rows, file)).unwrap();
        let points = of(&rows, 3., file);
        assert_eq!(mesh.points.len(), points.len());
        for (p, r) in mesh.points.iter().zip(points) {
            near(&[p.x, p.y, p.z], r, 1., &mut worst);
        }
        let (mut nodes, mut shells) = mesh.build(0, 0.02, &material).unwrap();
        let elements = of(&rows, 4., file);
        assert_eq!(shells.len(), elements.len());
        for (e, r) in shells.iter_mut().zip(elements) {
            let index = |n: Option<usize>| n.map_or(-1., |n| n as f64);
            let main = [0, 1, 2].map(|i| index(e.node_main_triangle(i)));
            let far = [0, 1, 2].map(|i| index(e.node_neighbour(i)));
            assert_eq!([main, far].concat(), r[..6], "{name}");
            assert_eq!(r[6..], [1., 0.02, 0.]);
            assert!((e.thickness() - 0.02).abs() < 1e-17);
            e.setup_initial(&mut nodes).unwrap();
        }
        for (i, n) in nodes.iter_mut().enumerate() {
            let t = i as f64 + 1.;
            let shift = Vec3::new(t.sin(), (2. * t).cos(), (3. * t).sin()) * 0.05;
            let p = n.value(0).unwrap() + shift;
            n.set_value(0, p).unwrap();
        }
        for (e, r) in shells.iter_mut().zip(of(&rows, 8., file)) {
            let size = r.iter().fold(0f64, |m, x| m.max(x.abs()));
            largest = largest.max(size);
            let f = e.compute_internal_forces(&nodes).unwrap();
            near(&f, r, size, &mut worst_force);
        }
        // Stiffness, damping and mass, and the scatter of the forces: in the tetrahedron a node is there more than once.
        for (e, r) in shells.iter_mut().zip(of(&rows, 9., file)) {
            let size = r.iter().fold(0f64, |m, x| m.max(x.abs()));
            let h = e.compute_krm_matrices_global(&nodes, 1., 0.1, 2.).unwrap();
            near(&h, r, size, &mut worst_matrix);
        }
        for (i, n) in nodes.iter_mut().enumerate() {
            n.set_offsets(3 * i as u32, 3 * i as u32);
        }
        let r = of(&rows, 10., file)[0];
        let size = r.iter().fold(0f64, |m, x| m.max(x.abs()));
        let mut residual = vec![0.; 3 * nodes.len()];
        for e in &mut shells {
            FeaElement::ele_int_load_residual_f(e, &nodes, &mut residual, -0.5).unwrap();
        }
        near(&residual, r, size, &mut worst_residual);
        // The same elements behind five other nodes.
        let (_, shifted) = mesh.build(5, 0.02, &material).unwrap();
        for (a, b) in shells.iter().zip(&shifted) {
            assert_eq!(a.node(0).map(|n| n + 5), b.node(0));
            assert_eq!(a.node_neighbour(1).map(|n| n + 5), b.node_neighbour(1));
        }
    }
    println!("bst shells: points {worst:e}, forces {worst_force:e} of up to {largest:e} N, matrices {worst_matrix:e}, residual {worst_residual:e}");
    assert!(worst <= GEOMETRY, "{worst:e}");
    assert!(worst_force <= FORCES, "{worst_force:e}");
    assert!(worst_matrix <= MATRIX, "{worst_matrix:e}");
    assert!(worst_residual <= FORCES, "{worst_residual:e}");

    let cube = text("cube.obj");
    let at = Placement::default();
    let mesh = BstShellMesh::wavefront(cube, at).unwrap();
    for thickness in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(mesh.build(0, thickness, &material).is_none());
    }
    assert!(BstShellMesh::wavefront("v 0 0 0\n", at).is_err());
    assert!(BstShellMesh::wavefront(&cube.replace("f 4 5 8", "f 4 5 9"), at).is_err());
    let position = Vec3::new(f64::NAN, 0., 0.);
    assert!(BstShellMesh::wavefront(cube, Placement { position, ..at }).is_err());
    // Two triangles on the same nodes: each far vertex is a main node.
    let double = "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\nf 1 3 2\n";
    if let Ok(m) = BstShellMesh::wavefront(double, at) {
        assert!(m.build(0, 0.02, &material).is_none());
    }
}

// The cells of an exported mesh from the elements of the port, and the largest difference to the compiled numbers.
fn cells(rows: &[Vec<f64>], mesh: f64) -> (Vec<ExportCell>, f64) {
    let states: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == 7. && r[1] == mesh).collect();
    let mut worst = 0.;
    let list = of(rows, 6., mesh)
        .iter()
        .enumerate()
        .map(|(i, r)| {
            let n: Vec<usize> = r[1..9]
                .iter()
                .filter(|&&x| x >= 0.)
                .map(|&x| x as usize)
                .collect();
            let state = states.iter().find(|s| s[2] == i as f64).map(|s| &s[3..]);
            let cell = match r[0] as usize {
                0 => {
                    let s = state.unwrap();
                    let q = |at: usize| std::array::from_fn(|k| v(&s[at + 3 * k..]));
                    let section = CableSection {
                        area: std::f64::consts::PI * 1e-4,
                        inertia: std::f64::consts::PI / 4. * 1e-8,
                        young: 1e8,
                        density: 1000.,
                        rayleigh_damping: 0.,
                        alpha: 0.,
                    };
                    let cable = CableElement::new(&section, q(0)).unwrap();
                    ExportCell::cable([n[0], n[1]], &cable, q(24)).unwrap()
                }
                1 => {
                    let s = state.unwrap();
                    let q = |at: usize| -> [f64; 24] { std::array::from_fn(|k| s[at + k]) };
                    let layer = Layer {
                        thickness: 0.01,
                        angle: 0.,
                        material: Material::isotropic(1000., 1e7, 0.3).unwrap(),
                    };
                    let mut shell = Element::new(&q(0), s[72], s[73], &[layer], 0.).unwrap();
                    let nodes = [n[0], n[1], n[2], n[3]];
                    assert!(ExportCell::shell(nodes, &shell, &q(24)).is_none());
                    shell.internal_forces(&q(24), &q(48)).unwrap();
                    ExportCell::shell(nodes, &shell, &q(24)).unwrap()
                }
                2 => ExportCell::Brick(std::array::from_fn(|k| n[k])),
                _ => ExportCell::Other,
            };
            match cell {
                ExportCell::Cable {
                    stretch: d,
                    strain: [x, y],
                    ..
                } => near(&[d, x, y, 0.], &r[9..], 1., &mut worst),
                ExportCell::Shell {
                    deflection: d,
                    strain: [x, y, z],
                    ..
                } => near(&[d, x, y, z], &r[9..], 1., &mut worst),
                _ => assert_eq!(r[9..], [0.; 4]),
            }
            cell
        })
        .collect();
    (list, worst)
}

fn nodes(rows: &[Vec<f64>], mesh: f64) -> Vec<ExportNode> {
    of(rows, 5., mesh)
        .iter()
        .map(|r| ExportNode {
            position: v(r),
            velocity: v(&r[3..]),
            acceleration: v(&r[6..]),
        })
        .collect()
}

#[test]
fn files_match_the_exporter() {
    let rows = rows();
    let mut worst = 0f64;
    for mesh in [0., 1.] {
        let (cells, error) = cells(&rows, mesh);
        worst = worst.max(error);
        let nodes = nodes(&rows, mesh);
        let quirks = write_mesh(&cells, true).unwrap();
        assert_eq!(quirks, text(&format!("cells{mesh}")));
        let frame = write_frame(&nodes, &quirks, &cells, true).unwrap();
        assert_eq!(frame, text(&format!("frame{mesh}")));
        // Without bricks and other elements, and with the cable first, both forms are the same.
        let plain = write_mesh(&cells, false).unwrap();
        let documented = write_frame(&nodes, &plain, &cells, false).unwrap();
        assert_eq!(plain == quirks && documented == frame, mesh == 1.);
    }
    println!("strains: {worst:e}");
    assert!(worst <= STRAIN, "{worst:e}");
}

#[test]
fn documented_files_count_what_they_hold() {
    let rows = rows();
    let (cells, _) = cells(&rows, 0.);
    let nodes = nodes(&rows, 0.);
    let mesh = write_mesh(&cells, false).unwrap();
    let frame = write_frame(&nodes, &mesh, &cells, false).unwrap();
    // Seven elements, one of them a tetrahedron without a cell.
    let after = |text: &str, head: &str| -> Vec<String> {
        let start = text.find(head).unwrap();
        text[start..].lines().map(String::from).collect()
    };
    let lines = after(&frame, "CELLS ");
    assert_eq!(lines[0], "CELLS 6 34");
    let size: usize = lines[1..7]
        .iter()
        .map(|l| l.split_whitespace().count())
        .sum();
    assert_eq!((size, lines[7].as_str()), (34, ""));
    let lines = after(&frame, "CELL_TYPES ");
    assert_eq!(
        lines[..8],
        ["CELL_TYPES 6", "12", "9", "3", "12", "9", "3", ""]
    );
    let lines = after(&frame, "CELL_DATA ");
    assert_eq!(lines[0], "CELL_DATA 6");
    assert_eq!(
        lines[3..9],
        [
            "1e-20",
            "0.0102738",
            "-0.00182544",
            "1e-20",
            "0.00164352",
            "0.00513687"
        ]
    );
    assert_eq!(lines[9], "VECTORS Strain float");
    assert_eq!(
        lines[10..16],
        [
            "1e-20 1e-20 1e-20",
            "-0.00090441 0.00311619 0.00021216",
            "-0.00824221 0.000983933 1e-20",
            "1e-20 1e-20 1e-20",
            "0.00151408 -0.0070676 0.000226946",
            "0.0384265 0.00293595 1e-20",
        ]
    );
    assert_eq!(lines[16..18], ["", "POINT_DATA 17"]);
}

#[test]
fn refused_exports() {
    let node = ExportNode::default();
    let shell = |strain| ExportCell::Shell {
        nodes: [0, 1, 2, 3],
        deflection: 0.,
        strain,
    };
    let good = [shell([0.; 3])];
    for quirks in [false, true] {
        let write = |nodes: &[ExportNode], text: &str, cells: &[ExportCell]| {
            write_frame(nodes, text, cells, quirks)
        };
        assert!(write(&[node; 4], "x\n", &good).is_some());
        assert!(write(&[node; 3], "x\n", &good).is_none());
        assert!(write(&[node; 4], "", &good).is_none());
        for bad in [f64::NAN, f64::INFINITY] {
            assert!(write(&[node; 4], "x\n", &[shell([0., bad, 0.])]).is_none());
            let cable = ExportCell::Cable {
                nodes: [0, 1],
                stretch: bad,
                strain: [0.; 2],
            };
            assert!(write(&[node; 4], "x\n", &[cable]).is_none());
            let mut nodes = [node; 4];
            nodes[2].acceleration.y = bad;
            assert!(write(&nodes, "x\n", &good).is_none());
        }
        let many = vec![ExportCell::Other; MAX_ITEMS + 1];
        assert!(write_mesh(&many, quirks).is_none());
        assert!(write(&[node], "x\n", &many).is_none());
        assert!(write_mesh(&many[1..], quirks).is_some());
        assert!(write(&vec![node; MAX_ITEMS + 1], "x\n", &[]).is_none());
    }
    // The longest text of the accepted cells is the longest text that a frame takes.
    let bricks = vec![ExportCell::Brick([MAX_ITEMS - 1; 8]); MAX_ITEMS];
    let mut text = write_mesh(&bricks, false).unwrap();
    assert_eq!(text.len(), MAX_MESH_TEXT);
    assert!(write_frame(&[node], &text, &[], false).is_some());
    text.push(' ');
    assert!(write_frame(&[node], &text, &[], false).is_none());
    assert_eq!(
        write_mesh(&[], false).unwrap(),
        "\nCELLS 0 0\n\nCELL_TYPES 0\n"
    );
}

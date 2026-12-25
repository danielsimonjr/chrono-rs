//! Text written by the C++ ChWriterCSV and ChUtilsInputOutput, compared byte for byte.
use chrono_rs::chrono_io::csv::{CsvWriter, FloatFormat};
use chrono_rs::chrono_io::utils::{
    read_body_shapes_checkpoint, write_body_shapes_checkpoint, write_curve_povray,
    write_mesh_povray, CollisionShape, ContactMethod, PovMesh,
};
use chrono_rs::{
    color::Color,
    curve::BezierCurve,
    math::{Quat, Vec3},
};

#[test]
fn writer_csv_text_equals_cpp() {
    let mut csv = CsvWriter::new(",").unwrap();
    csv.int(3).unwrap().boolean(true).unwrap();
    csv.vec3(Vec3::new(0.5, 1e-5, 1234567.)).unwrap();
    csv.quat(Quat::new(1., 0., 0.5, -0.25)).unwrap();
    csv.color(Color::new(0.5, 0.25, 1.))
        .unwrap()
        .endl()
        .unwrap();
    csv.text("text")
        .unwrap()
        .real(0.1)
        .unwrap()
        .real(1. / 3.)
        .unwrap();
    csv.reals(&[1., 2.5, 1e100]).unwrap().endl().unwrap();
    csv.set_precision(17).unwrap();
    csv.real(0.1).unwrap().endl().unwrap();
    csv.set_format(FloatFormat::Fixed);
    csv.set_precision(3).unwrap();
    csv.real(2.5)
        .unwrap()
        .real(-0.0005)
        .unwrap()
        .endl()
        .unwrap();
    csv.set_format(FloatFormat::Scientific);
    csv.set_precision(2).unwrap();
    csv.real(12345.).unwrap().real(0.).unwrap().endl().unwrap();
    assert_eq!(
        csv.file_text("a,b,c"),
        include_str!("exchange-writer-csv.txt")
    );
}

#[test]
fn writer_csv_set_delimiter_equals_cpp() {
    let mut csv = CsvWriter::new(",").unwrap();
    csv.int(1).unwrap().real(2.5).unwrap();
    csv.set_delimiter(" ; ").unwrap();
    assert_eq!(csv.delimiter(), " ; ");
    let delimiter = csv.delimiter().to_owned();
    csv.int(3)
        .unwrap()
        .text(&delimiter)
        .unwrap()
        .endl()
        .unwrap();
    // A refused delimiter leaves the writer as it was.
    let before = csv.as_text().to_owned();
    for bad in ["", "a\nb", "12345678901234567"] {
        assert!(csv.set_delimiter(bad).is_none());
        assert_eq!(csv.delimiter(), " ; ");
        assert_eq!(csv.as_text(), before);
    }
    csv.set_delimiter("|").unwrap();
    csv.int(4).unwrap().text("x").unwrap().endl().unwrap();
    assert_eq!(
        csv.file_text("h"),
        include_str!("exchange-writer-csv-delimiter.txt")
    );
}

fn mesh_parts() -> (Vec<Vec3>, Vec<Vec3>, Vec<[usize; 3]>) {
    (
        vec![
            Vec3::new(1., 2., 3.),
            Vec3::new(0., 0., 0.),
            Vec3::new(1., 0., 0.),
            Vec3::new(0.5, -1., 0.25),
        ],
        vec![
            Vec3::new(0., 0., 1.),
            Vec3::new(0., 1., 0.),
            Vec3::new(1., 0., 0.),
            Vec3::new(0., 0., -1.),
        ],
        vec![[0, 1, 2], [1, 3, 2]],
    )
}

#[test]
fn povray_mesh_text_equals_cpp() {
    let (vertices, normals, faces) = mesh_parts();
    let mesh = PovMesh {
        vertices: &vertices,
        normals: &normals,
        faces: &faces,
    };
    let color = Color::new(0.5, 0.25, 1.);
    let (pos, rot) = (Vec3::new(10., -2., 0.5), Quat::new(0.5, 0.5, 0.5, 0.5));
    let plain = write_mesh_povray(&mesh, "mesh", color, pos, rot, false).unwrap();
    assert_eq!(plain, include_str!("exchange-mesh.inc"));
    let smooth = write_mesh_povray(&mesh, "smooth", color, pos, rot, true).unwrap();
    assert_eq!(smooth, include_str!("exchange-smooth.inc"));
}

/// Tokens of a PovRay line: numbers compare to one unit in the sixth printed digit, other
/// tokens compare exactly. The C++ reference core is built with fused multiply-add, which can
/// move a value across a rounding boundary of the six-digit text.
fn same_line(ours: &str, theirs: &str) -> bool {
    let tokens = |s: &str| -> Vec<String> {
        s.split(|c: char| c.is_whitespace() || "<>,".contains(c))
            .filter(|t| !t.is_empty())
            .map(str::to_owned)
            .collect()
    };
    let (a, b) = (tokens(ours), tokens(theirs));
    a.len() == b.len()
        && a.iter()
            .zip(&b)
            .all(|(x, y)| match (x.parse::<f64>(), y.parse::<f64>()) {
                (Ok(x), Ok(y)) => {
                    let unit = if y == 0. {
                        1e-6
                    } else {
                        10f64.powi(y.abs().log10().floor() as i32 - 5)
                    };
                    (x - y).abs() <= 1.5 * unit
                }
                _ => x == y,
            })
}

#[test]
fn povray_curve_text_equals_cpp_except_the_first_point() {
    let points = vec![
        Vec3::new(0.5, 1.5, 0.25),
        Vec3::new(1., 2., 0.5),
        Vec3::new(3., 2., 1.),
    ];
    let curve = BezierCurve::new(points, false).unwrap();
    let text = write_curve_povray(&curve, "path", 0.05, Color::new(0.8, 0.8, 0.2)).unwrap();
    let cpp = include_str!("exchange-path.inc");
    let (ours, theirs): (Vec<&str>, Vec<&str>) = (text.lines().collect(), cpp.lines().collect());
    assert_eq!(ours.len(), theirs.len());
    for (i, (a, b)) in ours.iter().zip(&theirs).enumerate() {
        if i == 3 {
            // C++ prints <x, z, x> for the first point, so y = 1.5 appears as x = 0.5.
            assert_eq!(*b, "        <0.5, 0.25, 0.5> ,0.05");
            assert_eq!(*a, "        <0.5, 0.25, 1.5> ,0.05");
        } else {
            assert!(same_line(a, b), "line {i}: {a} != {b}");
        }
    }
}

#[test]
fn curve_samples_equal_cpp_to_rounding() {
    // Declared tolerance 1e-15: the reference core uses fused multiply-add and Rust does not.
    let curve = BezierCurve::new(
        vec![
            Vec3::new(0.5, 1.5, 0.25),
            Vec3::new(1., 2., 0.5),
            Vec3::new(3., 2., 1.),
        ],
        false,
    )
    .unwrap();
    let mut peak: f64 = 0.;
    let mut rows = 0;
    for line in include_str!("exchange-path-samples.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|t| t.parse().unwrap()).collect();
        let p = curve
            .sample_segment(v[0] as usize, v[1] * (1.0 / 20.0))
            .unwrap()
            .position;
        for (a, b) in [p.x, p.y, p.z].into_iter().zip(&v[2..]) {
            peak = peak.max((a - b).abs());
        }
        rows += 1;
    }
    assert_eq!(rows, 42);
    assert!(peak <= 1e-15, "largest difference {peak}");
}

#[test]
fn checkpoints_read_from_cpp_and_write_the_same_text() {
    let cases = [
        (
            ContactMethod::Nsc,
            include_str!("exchange-checkpoint-nsc.txt"),
        ),
        (
            ContactMethod::Smc,
            include_str!("exchange-checkpoint-smc.txt"),
        ),
    ];
    for (method, text) in cases {
        let bodies = read_body_shapes_checkpoint(text, method).unwrap();
        assert_eq!(bodies.len(), 4);
        assert_eq!(bodies[0].tag, 7);
        assert_eq!(bodies[0].mass, 2.5);
        assert_eq!(bodies[3].tag, 10);
        assert!(bodies[3].fixed && !bodies[0].fixed);
        assert_eq!(bodies[0].shapes.len(), 2);
        assert_eq!(
            write_body_shapes_checkpoint(method, &bodies, 6).unwrap(),
            text
        );
        // The other contact method and a truncated file are rejected.
        let other = if method == ContactMethod::Nsc {
            ContactMethod::Smc
        } else {
            ContactMethod::Nsc
        };
        assert!(read_body_shapes_checkpoint(text, other).is_none());
        assert!(read_body_shapes_checkpoint(&text[..text.len() - 20], method).is_none());
    }
}

#[test]
fn cpp_reader_defect_changes_cylinder_cone_and_capsule_dimensions() {
    // ReadBodyShapesCheckpoint reads radius, height where the writer wrote radius, radius,
    // height. Writing the C++ system again therefore loses every height.
    let written = read_body_shapes_checkpoint(
        include_str!("exchange-checkpoint-nsc.txt"),
        ContactMethod::Nsc,
    );
    let reread = read_body_shapes_checkpoint(
        include_str!("exchange-checkpoint-nsc-reread.txt"),
        ContactMethod::Nsc,
    );
    let (written, reread) = (written.unwrap(), reread.unwrap());
    let heights = |bodies: &[chrono_rs::chrono_io::utils::BodyRecord]| -> Vec<f64> {
        bodies
            .iter()
            .flat_map(|b| b.shapes.iter())
            .filter_map(|s| match s.shape {
                CollisionShape::Cylinder { height, .. }
                | CollisionShape::Capsule { height, .. }
                | CollisionShape::Cone { height, .. }
                | CollisionShape::RoundedCylinder { height, .. } => Some(height),
                _ => None,
            })
            .collect()
    };
    assert_eq!(heights(&written), [2.0; 4]);
    assert_eq!(heights(&reread), [0.5; 4]);
}

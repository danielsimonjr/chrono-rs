//! Replays rust/tests/parser-opensim-shapes.csv, written by
//! src/tests/rust/parser-opensim-shapes.sh from the compiled ChParserOpenSim:
//! the collision cylinders, families and contact materials, the visual
//! shapes, the text of PrintReport and the console text of Parse for the
//! settings of each case of rust/tests/parser-opensim-shapes.txt, through
//! `opensim::shapes::run_program` with compiled_quirks. Numbers agree to
//! 1e-11 (relative above 1); a cylinder is compared by its center and axis
//! (see `numbers`); text rows agree byte for byte.
use chrono_rs::opensim::shapes::{self, Settings, VisType, VisualShape};
use chrono_rs::opensim::Model;
use chrono_rs::physics::contact_material::ContactMethod;

const FIXTURE: &str = include_str!("parser-opensim-shapes.csv");
const PROGRAMS: &str = include_str!("parser-opensim-shapes.txt");
const TOLERANCE: f64 = 1e-11;

fn deck(name: &str) -> &'static str {
    match name {
        "parser-opensim.osim" => include_str!("parser-opensim.osim"),
        "parser-opensim-standin.osim" => include_str!("parser-opensim-standin.osim"),
        "parser-opensim-shapes.osim" => include_str!("parser-opensim-shapes.osim"),
        _ => panic!("unknown deck {name}"),
    }
}

/// The settings lines and deck of each case.
fn cases() -> Vec<(String, Vec<String>, &'static str)> {
    let mut out: Vec<(String, Vec<String>, &'static str)> = vec![];
    for line in PROGRAMS.lines() {
        let f: Vec<&str> = line.split(',').collect();
        if f[0] == "case" {
            out.push((f[1].into(), vec![], deck(f[2])));
        } else {
            out.last_mut().unwrap().1.push(line.into());
        }
    }
    out
}

fn program(settings: &[String], quirks: bool, deck: &str) -> String {
    let mut p = settings.join("\n");
    p.push_str(if quirks { "\nquirks,1" } else { "\nquirks,0" });
    p.push_str("\nshapes\nreport\nconsole\ndeck\n");
    p.push_str(deck);
    p
}

fn text_row(row: &str) -> bool {
    ["report,", "console,", "mesh,", "reject,"]
        .iter()
        .any(|t| row.starts_with(t))
}

/// The numbers of a row. A cylinder (radius, height, center, quaternion,
/// color) gives its axis, the Z axis of the quaternion, in place of the
/// quaternion: a rotation about its own axis does not move a cylinder, and
/// for a link along the Y axis the roll that `SetFromAxisX` picks follows
/// the 1e-17 rounding of the joint position (its suggested Y axis is
/// parallel to the link, ChVector3.h:911).
fn numbers(fields: &[&str]) -> Vec<f64> {
    let v: Vec<f64> = fields[2..].iter().map(|x| x.parse().unwrap()).collect();
    if !matches!(fields[0], "collision" | "cylinder") {
        return v;
    }
    let q = chrono_rs::math::Quat {
        w: v[5],
        x: v[6],
        y: v[7],
        z: v[8],
    };
    let axis = q.rotate(chrono_rs::math::Vec3::Z);
    let mut out = v[..5].to_vec();
    out.extend([axis.x, axis.y, axis.z]);
    out.extend(&v[9..]);
    out
}

/// Largest difference between two row lists; panics on a text or shape mismatch.
fn compare(case: &str, mine: &str, want: &[&str]) -> f64 {
    let mine: Vec<&str> = mine.lines().collect();
    assert_eq!(
        mine.len(),
        want.len(),
        "case {case} row count:\n{}",
        mine.join("\n")
    );
    let mut largest = 0f64;
    for (a, b) in mine.iter().zip(want) {
        if text_row(b) {
            assert_eq!(a, b, "case {case}");
            continue;
        }
        let (fa, fb): (Vec<&str>, Vec<&str>) = (a.split(',').collect(), b.split(',').collect());
        assert_eq!(fa.len(), fb.len(), "case {case}: {a} vs {b}");
        assert_eq!(fa[..2], fb[..2], "case {case}: {a} vs {b}");
        let (na, nb) = (numbers(&fa), numbers(&fb));
        for (&x, &y) in na.iter().zip(&nb) {
            let e = (x - y).abs() / y.abs().max(1.);
            assert!(e <= TOLERANCE, "case {case}: {a} vs {b}");
            largest = largest.max(e);
        }
    }
    largest
}

#[test]
fn shapes_report_and_console_equal_cpp() {
    let mut largest = 0f64;
    let mut rows = 0;
    for (case, settings, deck) in cases() {
        let want: Vec<&str> = FIXTURE
            .lines()
            .filter_map(|l| l.strip_prefix(&format!("{case},")))
            .collect();
        assert!(!want.is_empty(), "case {case}");
        let mine = shapes::run_program(&program(&settings, true, deck)).unwrap();
        largest = largest.max(compare(&case, &mine, &want));
        rows += want.len();
    }
    assert_eq!(rows, FIXTURE.lines().count());
    println!("{rows} rows, largest error {largest:e}");
}

/// The replay fails when one number, one family or one text line changes.
#[test]
fn replay_detects_changes() {
    let (case, settings, deck) = cases().swap_remove(4);
    let want: Vec<String> = FIXTURE
        .lines()
        .filter_map(|l| l.strip_prefix(&format!("{case},")).map(str::to_owned))
        .collect();
    let mine = shapes::run_program(&program(&settings, true, deck)).unwrap();
    for (i, row) in want.iter().enumerate() {
        let changed = if text_row(row) {
            format!("{row}x")
        } else {
            let mut f: Vec<String> = row.split(',').map(str::to_owned).collect();
            let last = f.len() - 1;
            let v: f64 = f[last].parse().unwrap();
            f[last] = format!("{}", v * 1.001 + 1e-9);
            f.join(",")
        };
        let mut other = want.clone();
        other[i] = changed;
        let other: Vec<&str> = other.iter().map(String::as_str).collect();
        let result = std::panic::catch_unwind(|| compare(&case, &mine, &other));
        assert!(result.is_err(), "row {i} change passed");
    }
}

/// By default the cylinder of a link is centred at the midpoint of its two
/// points and the collision cylinder is as long as the visual one; the
/// compiled parser centres it at half their difference and halves the
/// collision height.
#[test]
fn documented_cylinders_differ_from_compiled_ones() {
    let deck = deck("parser-opensim.osim");
    let mut settings = Settings::default();
    settings.enable_collision(true);
    settings.set_visualization_type(VisType::Primitives);
    let doc = Model::parse(deck).unwrap();
    let compiled = Model::parse_with(deck, true).unwrap();
    let a = shapes::shapes(&doc, &settings, ContactMethod::Nsc, "m.osim").unwrap();
    let b = shapes::shapes(&compiled, &settings, ContactMethod::Nsc, "m.osim").unwrap();
    // The lever: center of mass (0.125, 0, -0.25) and the joint in its reference frame.
    let lever = &doc.bodies[1];
    let joint = lever
        .reference
        .inverse()
        .transform_point(doc.joints[0].frame.position);
    let (da, cb) = (a[1].collision[0], b[1].collision[0]);
    assert!((da.frame.position - (joint + lever.mass_center) / 2.).norm() < 1e-14);
    assert!((cb.frame.position - (joint - lever.mass_center) / 2.).norm() < 1e-14);
    assert!((da.height - 2. * cb.height).abs() < 1e-14);
    let VisualShape::Cylinder { cylinder, .. } = &a[1].visual[1] else {
        panic!("a link cylinder")
    };
    assert_eq!(cylinder.height, da.height);
    // The axis of the cylinder lies along the segment.
    let axis = da.frame.rotation.rotate(chrono_rs::math::Vec3::Z);
    let segment = (joint - lever.mass_center) / (joint - lever.mass_center).norm();
    assert!((axis.cross(segment)).norm() < 1e-14);
}

/// By default the two ends of every link cylinder, parent side and child side, are the
/// center of mass of its body and the joint location in the body reference frame, as
/// the comment of ChParserOpenSim.cpp:742 documents ("halfway between points").
#[test]
fn documented_link_cylinders_join_the_center_of_mass_and_the_joint() {
    let mut settings = Settings::default();
    settings.set_visualization_type(VisType::Primitives);
    let mut links = 0;
    for name in [
        "parser-opensim.osim",
        "parser-opensim-standin.osim",
        "parser-opensim-shapes.osim",
    ] {
        let doc = Model::parse(deck(name)).unwrap();
        let all = shapes::shapes(&doc, &settings, ContactMethod::Nsc, "m.osim").unwrap();
        for (i, s) in all.iter().enumerate() {
            let body = &doc.bodies[i];
            let joints: Vec<_> = doc
                .joints
                .iter()
                .filter(|j| j.parent == i || j.child == i)
                .map(|j| body.reference.inverse().transform_point(j.frame.position))
                .collect();
            for v in &s.visual {
                let VisualShape::Cylinder { cylinder: c, .. } = v else {
                    continue;
                };
                let axis = c.frame.rotation.rotate(chrono_rs::math::Vec3::Z);
                let ends = [
                    c.frame.position + axis * (c.height / 2.),
                    c.frame.position - axis * (c.height / 2.),
                ];
                let near =
                    |a: chrono_rs::math::Vec3, b: chrono_rs::math::Vec3| (a - b).norm() < 1e-12;
                let at_mass = ends.iter().position(|&e| near(e, body.mass_center));
                let other = ends[1 - at_mass.unwrap_or_else(|| panic!("{name} body {i}: {c:?}"))];
                assert!(
                    joints.iter().any(|&j| near(j, other)),
                    "{name} body {i}: {c:?}"
                );
                links += 1;
            }
        }
    }
    assert!(links >= 6, "{links}");
}

/// A colliding body whose joint and center of mass coincide gets no
/// cylinder: it keeps the default family, and the compiled parser, which
/// calls SetFamily on its missing collision model, has no result.
#[test]
fn body_without_cylinder_keeps_the_default_family() {
    let text = deck("parser-opensim-shapes.osim")
        .replace("<location>0 0.5 0</location>", "<location>0 0 0</location>");
    let mut settings = Settings::default();
    settings.enable_collision(true);
    let doc = Model::parse(&text).unwrap();
    let s = shapes::shapes(&doc, &settings, ContactMethod::Smc, "m.osim").unwrap();
    let dangle = doc.bodies.iter().position(|b| b.name == "dangle").unwrap();
    assert!(s[dangle].collide && s[dangle].collision.is_empty());
    assert_eq!((s[dangle].family, s[dangle].material), (None, None));
    let compiled = Model::parse_with(&text, true).unwrap();
    assert!(shapes::shapes(&compiled, &settings, ContactMethod::Smc, "m.osim").is_none());
}

/// Refused settings leave every option unchanged.
#[test]
fn refused_settings_change_nothing() {
    let mut s = Settings::default();
    let before = s.clone();
    assert!(!s.set_contact_friction_coefficient(-0.5));
    assert!(!s.set_contact_friction_coefficient(f32::NAN));
    assert!(!s.set_contact_restitution_coefficient(1.5));
    assert!(!s.set_contact_restitution_coefficient(-0.1));
    assert!(!s.set_contact_material_properties(0., 0.3));
    assert!(!s.set_contact_material_properties(2e5, 0.5));
    assert!(!s.set_contact_material_properties(f32::INFINITY, 0.3));
    assert!(!s.set_contact_material_coefficients(1., 1., -1., 1.));
    assert!(!s.set_contact_material_coefficients(1., f32::NAN, 1., 1.));
    assert!(!s.set_collision_families(3, 3));
    assert!(!s.set_collision_families(-1, 2));
    assert!(!s.set_collision_families(1, 16));
    assert_eq!(s, before);
    assert!(!s.collide);
    assert!(s.set_collision_families(4, 7));
    assert!(s.collide && s.families == (4, 7));
    let material = s.material(ContactMethod::Nsc);
    assert_eq!(
        (material.friction, material.restitution, material.smc),
        (0.6, 0.4, None)
    );
    let smc = s.material(ContactMethod::Smc).smc.unwrap();
    assert_eq!([smc.kn, smc.gn, smc.kt, smc.gt], [2e5, 40., 2e5, 20.]);
    // A refused line of a program prints reject and keeps the option.
    let text = format!(
        "friction,-1\nfamilies,2,2\ncollision,1\nshapes\ndeck\n{}",
        deck("parser-opensim.osim")
    );
    let out = shapes::run_program(&text).unwrap();
    assert!(out.starts_with("reject,friction,-1\nreject,families,2,2\nbody,0,0,1,32767\n"));
    assert!(out.contains("material,1,0.60000002384185791,0.40000000596046448\n"));
    for bad in [
        "friction,x",
        "visualization,lines",
        "method,dem",
        "verbose,2",
        "unknown",
        "file",
    ] {
        let text = format!("{bad}\nshapes\ndeck\n{}", deck("parser-opensim.osim"));
        assert!(shapes::run_program(&text).is_err(), "{bad}");
    }
    // A program of exactly MAX_PROGRAM_LENGTH bytes runs; one byte more is refused.
    let lines = |n: usize, extra: &str| format!("{}{extra}report", "verbose,0\n".repeat(n));
    let exact = lines(104857, "");
    assert_eq!(exact.len(), shapes::MAX_PROGRAM_LENGTH);
    let doc = deck("parser-opensim.osim");
    assert!(shapes::run_program(&format!("{exact}\ndeck\n{doc}")).is_ok());
    let over = lines(104856, "method,nsc\n");
    assert_eq!(over.len(), shapes::MAX_PROGRAM_LENGTH + 1);
    assert!(shapes::run_program(&format!("{over}\ndeck\n{doc}")).is_err());
    assert!(shapes::run_program("shapes\n").is_err());
    assert!(shapes::run_program("shapes\ndeck\n<OpenSimDocument/>").is_err());
}

/// The mesh folder is the folder of the document followed by its stem, as
/// ChParserOpenSim.cpp:114 documents ("opensim/Rajagopal2015.osim" reads its meshes
/// from "opensim/Rajagopal2015/"). The compiled class joins `parent_path()`, "/" and
/// the stem (ChParserOpenSim.cpp:122), so a document without a folder reads its meshes
/// from the root of the file system and one in the root from "//x/"; compiled_quirks
/// gives these names.
#[test]
fn data_path_follows_the_file_name() {
    for quirks in [false, true] {
        let path = |name: &str| shapes::data_path(name, quirks);
        assert_eq!(path("decks/standin.osim").unwrap(), "decks/standin/");
        assert_eq!(path("/models/a.b.osim").unwrap(), "/models/a.b/");
        assert!(path("a//b.osim").is_none());
        assert!(path("a\nb").is_none());
        assert!(path(&"x".repeat(1025)).is_none());
    }
    let documented = |name: &str| shapes::data_path(name, false).unwrap();
    assert_eq!(documented("model.osim"), "model/");
    assert_eq!(documented("/x.osim"), "/x/");
    assert_eq!(documented(".osim"), ".osim/");
    let compiled = |name: &str| shapes::data_path(name, true).unwrap();
    assert_eq!(compiled("model.osim"), "/model/");
    assert_eq!(compiled("/x.osim"), "//x/");
    assert_eq!(compiled(".osim"), "/.osim/");
    // The mesh rows of a document without a folder, both ways.
    let doc = deck("parser-opensim-shapes.osim");
    let mesh = |quirks: u8| {
        let program =
            format!("visualization,mesh\nquirks,{quirks}\nfile,m.osim\nshapes\ndeck\n{doc}");
        let out = shapes::run_program(&program).unwrap();
        out.lines()
            .find(|l| l.starts_with("mesh,"))
            .unwrap()
            .to_owned()
    };
    assert!(
        mesh(0).starts_with("mesh,") && mesh(0).contains(",m/"),
        "{}",
        mesh(0)
    );
    assert!(mesh(1).contains(",/m/"), "{}", mesh(1));
    // A VisibleObject without a geometry file refuses the mesh shapes only.
    let text = deck("parser-opensim-shapes.osim").replace(
        "<DisplayGeometry><geometry_file>lever.vtp</geometry_file></DisplayGeometry>",
        "<DisplayGeometry/>",
    );
    let doc = Model::parse(&text).unwrap();
    let mut settings = Settings::default();
    assert!(shapes::shapes(&doc, &settings, ContactMethod::Nsc, "m.osim").is_some());
    settings.set_visualization_type(VisType::Mesh);
    assert!(shapes::shapes(&doc, &settings, ContactMethod::Nsc, "m.osim").is_none());
}

/// The report keeps the first of two joints with one name and the console
/// keeps the verbose lines out unless verbose.
#[test]
fn report_and_quiet_console() {
    let doc = Model::parse(deck("parser-opensim-shapes.osim")).unwrap();
    assert_eq!(doc.joints.len(), 4);
    let report = shapes::report(&doc);
    assert!(report.contains("Parsed 3 joints:\n   name: \"bond\""));
    assert!(report.contains("   name: \"cross\", type: \"UniversalJoint\", standin: no\n"));
    let mut settings = Settings::default();
    assert_eq!(
        shapes::console(&doc, &settings),
        "Actuator push\nActuator pull\nUnknown actuator type: CoordinateActuator\n"
    );
    settings.set_verbose(true);
    assert!(
        shapes::console(&doc, &settings).starts_with("New body ground\nNo joints for this body \n")
    );
}

/// OpenSim documents that a disabled force is not applied; the compiled
/// parser never reads isDisabled, so with compiled_quirks the disabled
/// actuator `pull` acts like an enabled one.
#[test]
fn disabled_actuator_applies_nothing_by_default() {
    let mut model = Model::parse(deck("parser-opensim-shapes.osim")).unwrap();
    let names: Vec<(&str, bool)> = model
        .actuators
        .iter()
        .map(|a| (a.name.as_str(), a.disabled))
        .collect();
    assert_eq!(
        names,
        [
            ("push", false),
            ("pull", true),
            ("twist", false),
            ("spin", false)
        ]
    );
    assert_eq!(model.ignored_coordinate_actuators, ["drive"]);
    // Velocity of the weight after one step with only `pull` excited.
    let speed = |model: &Model, excitation: f64| {
        let mut world = model.system().unwrap();
        assert!(model.apply_actuators(&mut world, &[0., excitation, 0., 0.]));
        world.step(1e-3).unwrap();
        world.bodies()[2].velocity
    };
    assert_eq!(speed(&model, 1.), speed(&model, 0.));
    model.compiled_quirks = true;
    assert!((speed(&model, 1.) - speed(&model, 0.)).norm() > 1e-4);
    // isDisabled must be a boolean, min_control and max_control numbers.
    for (a, b) in [
        (
            "<isDisabled>true</isDisabled>",
            "<isDisabled>1</isDisabled>",
        ),
        (
            "<min_control>-1</min_control>",
            "<min_control>low</min_control>",
        ),
        (
            "<max_control>1</max_control>",
            "<max_control>1</max_control><max_control>2</max_control>",
        ),
    ] {
        let text = deck("parser-opensim-shapes.osim").replacen(a, b, 1);
        assert!(Model::parse(&text).is_none(), "{b}");
    }
}

/// The last `quirks` line of a program decides for the whole program, as for the other
/// settings, where the last line wins.
#[test]
fn the_last_quirks_line_decides() {
    let doc = deck("parser-opensim.osim");
    let run =
        |p: &str| shapes::run_program(&format!("{p}\ncollision,1\nshapes\ndeck\n{doc}")).unwrap();
    assert_ne!(run("quirks,0"), run("quirks,1"));
    assert_eq!(run("quirks,1\nquirks,0"), run("quirks,0"));
    assert_eq!(run("quirks,0\nquirks,1"), run("quirks,1"));
}

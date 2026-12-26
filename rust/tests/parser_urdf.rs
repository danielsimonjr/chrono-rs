//! Replays rust/tests/parser-urdf.csv, which src/tests/rust/parser-urdf.sh writes from the compiled ChParserURDF: the XML
//! string, the names, the model tree and the text of the print functions of four models. Text must agree byte for byte
//! and numbers to 1e-15, a few units in the last place of the rotations that urdfdom takes from roll, pitch and yaw.
use chrono_rs::urdf::{ActuationType, Inertial, JointType, Model, Parser, Shape};
use chrono_rs::{math::Frame, math::Vec3};

const FIXTURE: &str = include_str!("parser-urdf.csv");
const ROVER: &str = include_str!("parser-urdf.urdf");
const TOLERANCE: f64 = 1e-15;

fn data(path: &str) -> String {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/");
    std::fs::read_to_string(format!("{root}{path}")).unwrap()
}

fn models() -> [String; 4] {
    [
        ROVER.to_owned(),
        data("urdf/box.urdf"),
        data("robot/r2d2/r2d2.urdf"),
        data("robot/robosimian/rs.urdf"),
    ]
}

fn numbers(out: &mut Vec<String>, values: impl IntoIterator<Item = f64>) {
    out.extend(values.into_iter().map(|v| format!("{v:?}")));
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn pose(out: &mut Vec<String>, f: Frame) {
    let q = f.rotation;
    numbers(out, xyz(f.position));
    numbers(out, [q.w, q.x, q.y, q.z]);
}

fn shape(out: &mut Vec<String>, origin: Frame, shape: &Shape) {
    let (kind, dims, file) = match shape {
        Shape::Sphere { radius } => ("0", [*radius, 0., 0.], "-"),
        Shape::Box { size } => ("1", xyz(*size), "-"),
        Shape::Cylinder { radius, length } => ("2", [*radius, *length, 0.], "-"),
        Shape::Mesh {
            filename, scale, ..
        } => ("3", xyz(*scale), filename.as_str()),
        Shape::Unsupported => unreachable!(),
    };
    out.push(kind.into());
    pose(out, origin);
    numbers(out, dims);
    out.push(file.into());
}

fn flag(v: bool) -> String {
    (v as u8).to_string()
}

/// GetModelTree in the rows of the generator.
fn tree(m: &Model) -> Vec<Vec<String>> {
    let mut rows = Vec::new();
    let text = |s: &str| if s.is_empty() { "-" } else { s }.to_owned();
    for x in &m.materials {
        let mut row = vec!["material".into(), x.name.clone()];
        numbers(&mut row, x.color.map(f64::from));
        row.push(text(&x.texture));
        rows.push(row);
    }
    for l in m.links_by_name() {
        assert_eq!(m.links[m.link(&l.name).unwrap()].name, l.name);
        let parent = l
            .parent_joint
            .map_or("-", |j| &m.links[m.joints[j].parent].name);
        let mut row = vec!["link".into(), l.name.clone(), parent.into()];
        row.extend([l.child_joints.len().to_string(), flag(l.inertial.is_some())]);
        let i = l.inertial.unwrap_or(Inertial {
            mass: 0.,
            origin: Frame::IDENTITY,
            inertia: [[0.; 3]; 3],
        });
        numbers(&mut row, [i.mass]);
        pose(&mut row, i.origin);
        let t = i.inertia;
        numbers(
            &mut row,
            [t[0][0], t[1][1], t[2][2], t[0][1], t[0][2], t[1][2]],
        );
        rows.push(row);
        for v in &l.visuals {
            let mut row = vec!["visual".into(), l.name.clone()];
            shape(&mut row, v.origin, &v.shape);
            match v.material.map(|k| &m.materials[k]) {
                Some(x) => {
                    row.push(x.name.clone());
                    numbers(&mut row, x.color.map(f64::from));
                }
                None => row.push("-".into()),
            }
            rows.push(row);
        }
        for c in &l.collisions {
            let mut row = vec!["collision".into(), l.name.clone()];
            shape(&mut row, c.origin, &c.shape);
            rows.push(row);
        }
    }
    for j in m.joints_by_name() {
        let mut row = vec!["joint".into(), j.name.clone(), (j.kind as u8).to_string()];
        row.extend([j.parent, j.child].map(|i| m.links[i].name.clone()));
        pose(&mut row, j.origin);
        numbers(&mut row, xyz(j.axis));
        row.push(flag(j.limits.is_some()));
        let l = j.limits.unwrap_or_default();
        numbers(&mut row, l.range());
        numbers(&mut row, [l.effort, l.velocity].map(|v| v.unwrap_or(0.)));
        row.push(flag(j.safety.is_some()));
        numbers(
            &mut row,
            j.safety.map_or([0.; 4], |s| {
                [
                    s.soft_lower_limit,
                    s.soft_upper_limit,
                    s.k_position,
                    s.k_velocity,
                ]
            }),
        );
        row.push(flag(j.calibration.is_some()));
        for edge in j.calibration.map_or([None; 2], |c| [c.rising, c.falling]) {
            row.push(flag(edge.is_some()));
            numbers(&mut row, [edge.unwrap_or(0.)]);
        }
        row.push(flag(j.dynamics.is_some()));
        let d = j.dynamics.map_or([None; 2], |d| [d.damping, d.friction]);
        numbers(&mut row, d.map(|v| v.unwrap_or(0.)));
        row.push(flag(j.mimic.is_some()));
        let mimic = j.mimic.as_ref();
        row.push(mimic.map_or("-".into(), |x| x.joint.clone()));
        numbers(
            &mut row,
            mimic.map_or([0.; 2], |x| [x.multiplier, x.offset]),
        );
        rows.push(row);
    }
    rows
}

/// Rows of one kind without their case and kind, as whole lines.
fn lines(case: usize, kind: &str) -> String {
    let prefix = format!("{case},{kind},");
    let rows = FIXTURE.lines().filter_map(|l| l.strip_prefix(&prefix));
    rows.map(|l| format!("{l}\n")).collect()
}

/// Largest difference of two rows; None for another text or count.
fn difference(mine: &[String], want: &str) -> Option<f64> {
    let want: Vec<&str> = want.split(',').collect();
    if mine.len() != want.len() {
        return None;
    }
    let mut largest: f64 = 0.;
    for (a, b) in mine.iter().zip(want) {
        match (a.parse::<f64>(), b.parse::<f64>()) {
            (Ok(a), Ok(b)) => largest = largest.max((a - b).abs()),
            _ if a == b => {}
            _ => return None,
        }
    }
    Some(largest)
}

#[test]
fn model_tree_and_prints_match_the_compiled_parser() {
    let (mut count, mut largest) = (0, 0f64);
    for (case, text) in models().iter().enumerate() {
        let mut parser = Parser::new("robot.urdf", text).unwrap();
        assert_eq!(parser.filename(), "robot.urdf");
        let xml = parser.xml_string().as_bytes();
        let hash = xml.iter().fold(0xcbf29ce484222325u64, |h, &c| {
            (h ^ u64::from(c)).wrapping_mul(0x100000001b3)
        });
        assert_eq!(lines(case, "xml"), format!("{},{hash}\n", xml.len()));
        let name = parser.name();
        assert_eq!(lines(case, "names"), format!("{name},{name}\n"));
        assert_eq!(lines(case, "tree"), parser.print_model_body_tree());
        assert_eq!(lines(case, "bodies"), parser.print_model_bodies());
        assert_eq!(lines(case, "joints"), parser.print_model_joints());
        let rows = tree(parser.model());
        let prefix = format!("{case},");
        let want: Vec<&str> = FIXTURE
            .lines()
            .filter_map(|l| l.strip_prefix(&prefix))
            .filter(|l| {
                ["material", "link", "visual", "collision", "joint"]
                    .contains(&l.split(',').next().unwrap())
            })
            .collect();
        assert_eq!(rows.len(), want.len());
        for (mine, want) in rows.iter().zip(want) {
            let e = difference(mine, want).unwrap_or_else(|| panic!("{mine:?}\n{want}"));
            assert!(e <= TOLERANCE, "{e}: {want}");
            largest = largest.max(e);
            count += 1;
        }
        let first = parser
            .model()
            .joints_by_name()
            .find(|j| j.kind.can_be_actuated());
        if let Some(first) = first.map(|j| j.name.clone()) {
            parser
                .set_joint_actuation_type(&first, ActuationType::Speed)
                .unwrap();
            assert_eq!(lines(case, "joints1"), parser.print_model_joints());
        }
    }
    assert_eq!(FIXTURE.lines().count(), 640);
    println!("{count} records of the model trees, largest difference {largest:e}");
}

#[test]
fn a_changed_record_is_found() {
    let model = Parser::new("", ROVER).unwrap();
    let mut row = tree(model.model()).pop().unwrap();
    let want = row.join(",");
    assert_eq!(difference(&row, &want), Some(0.));
    let last = row.len() - 1;
    row[last] = "1e-9".into();
    assert!(difference(&row, &want).unwrap() > TOLERANCE);
    row[1] = "another".into();
    assert!(difference(&row, &want).is_none());
}

#[test]
fn undefined_and_shared_materials() {
    let text = "<robot name='m'><material name='red'><color rgba='1 0 0 1'/></material><link name='a'>
        <visual><geometry><sphere radius='1'/></geometry><material name='later'/></visual>
        <visual><geometry><sphere radius='1'/></geometry><material name='red'><color rgba='0 0 1 1'/></material></visual>
        <visual><geometry><sphere radius='1'/></geometry><material name='later'><color rgba='0 1 0 1'/></material></visual>
        </link></robot>";
    let parser = Parser::new("", text).unwrap();
    let m = parser.model();
    let colors: Vec<_> = m.links[0]
        .visuals
        .iter()
        .map(|v| v.material.map(|i| m.materials[i].color))
        .collect();
    // A name that is defined further on is unknown; a global material wins over the definition in the visual.
    assert_eq!(
        colors,
        [None, Some([1., 0., 0., 1.]), Some([0., 1., 0., 1.])]
    );
}

#[test]
fn materials_without_a_name_belong_to_their_visuals() {
    // CAD exporters write these; urdfdom does not share them and leaves them out of the materials of the model.
    let visual = |material: &str| {
        format!("<visual><geometry><sphere radius='1'/></geometry>{material}</visual>")
    };
    let text = format!(
        "<robot name=''><material name=''><color rgba='1 1 1 1'/></material>
         <material name='zinc'><color rgba='0 0 1 1'/></material><link name='a'>{}{}{}{}</link></robot>",
        visual("<material name=''><color rgba='1 0 0 1'/></material>"),
        visual("<material name=''><color rgba='0 1 0 0.5'/><texture filename='t.png'/></material>"),
        visual("<material name=''/>"),
        visual("<material name='zinc'/>"),
    );
    let parser = Parser::new("", &text).unwrap();
    assert_eq!(parser.name(), "");
    let m = parser.model();
    let read = |i: usize| {
        let id = m.links[0].visuals[i].material?;
        Some((m.materials[id].color, m.materials[id].texture.as_str()))
    };
    assert_eq!(read(0), Some(([1., 0., 0., 1.], "")));
    assert_eq!(read(1), Some(([0., 1., 0., 0.5], "t.png")));
    assert_eq!(read(2), None);
    assert_eq!(read(3), Some(([0., 0., 1., 1.], "")));
    // The two of the model in the order of their names, then those of the visuals.
    let names: Vec<_> = m.materials.iter().map(|m| m.name.as_str()).collect();
    assert_eq!(names, ["", "zinc", "", ""]);
}

#[test]
fn comments_end_as_in_tinyxml2() {
    let text =
        "<robot name='r'><!-- ---- arm ---- --><link name='a'/><!--b---></robot><!-- a -- b -->";
    assert_eq!(Parser::new("", text).unwrap().model().links.len(), 1);
    assert!(Parser::new(
        "",
        "<robot name='r'><link name='a'/><!-- a --></robot><!-- b --"
    )
    .is_err());
}

#[test]
fn malformed_text_is_refused() {
    let robot = |body: &str| Parser::new("", &format!("<robot name='r'>{body}</robot>"));
    let pair = |joint: &str| {
        robot(&format!(
            "<link name='a'/><link name='b'/><joint name='j' {joint}</joint>"
        ))
    };
    let ends = "<parent link='a'/><child link='b'/>";
    assert!(robot("<link name='a'/>").is_ok());
    assert!(pair(&format!("type='planar'>{ends}")).is_ok());
    for body in [
        "",
        "<link/>",
        "<link name='a'/><link name='a'/>",
        "<link name='a'/><link name='b'/>",
        "<link name='a'><visual/></link>",
        "<link name='a'><visual><geometry><cone radius='1'/></geometry></visual></link>",
        "<link name='a'><collision><geometry><sphere radius='1e400'/></geometry></collision></link>",
        "<link name='a'><inertial><mass value='1'/></inertial></link>",
        "<material name='m'/><material name='m'/><link name='a'/>",
        "<material name='m'><color rgba='1 0 0'/></material><link name='a'/>",
        "<material name='m'><color rgba='1 0 0 2'/></material><link name='a'/>",
        "<material name='m'><color rgba='1 0 NaN 1'/></material><link name='a'/>",
        // Two links that hold each other, apart from the root.
        "<link name='a'/><link name='b'/><link name='c'/>
         <joint name='j' type='fixed'><parent link='b'/><child link='c'/></joint>
         <joint name='k' type='fixed'><parent link='c'/><child link='b'/></joint>",
    ] {
        assert!(robot(body).is_err(), "{body}");
    }
    for joint in [
        format!("type='screw'>{ends}"),
        format!("type='revolute'>{ends}"),
        format!("type='prismatic'>{ends}<limit lower='0' upper='1'/>"),
        format!("type='revolute'>{ends}<limit effort='1'/>"),
        format!("type='continuous'>{ends}<axis xyz='0 0 0'/>"),
        format!("type='continuous'>{ends}<axis xyz='1e300 0 0'/>"),
        format!("type='continuous'>{ends}<axis xyz='0 NaN 0'/>"),
        format!("type='continuous'>{ends}<safety_controller k_position='1'/>"),
        format!("type='continuous'>{ends}<calibration rising='x'/>"),
        format!("type='continuous'>{ends}<mimic multiplier='2'/>"),
        format!("type='continuous'>{ends}<dynamics/>"),
        "type='fixed'><parent link='a'/>".to_owned(),
        "type='fixed'><parent link='a'/><child link='c'/>".to_owned(),
        "type='fixed'><parent link='a'/><child link='a'/>".to_owned(),
    ] {
        assert!(pair(&joint).is_err(), "{joint}");
    }
    for text in [
        "",
        "<robot/>",
        "<robot name='r'><link name=''/></robot>",
        "<model name='r'><link name='a'/></model>",
        "<robot name='r' version='2.0'><link name='a'/></robot>",
        "<robot name='r'><link name='a'/>",
    ] {
        assert!(Parser::new("", text).is_err(), "{text}");
    }
}

/// A chain of `n` links below a root.
fn chain(n: usize) -> String {
    let mut text = String::from("<robot name='r'><link name='l0'/>");
    for i in 1..=n {
        let p = i - 1;
        text += &format!("<link name='l{i}'/><joint name='j{i}' type='fixed'><parent link='l{p}'/><child link='l{i}'/></joint>");
    }
    text + "</robot>"
}

#[test]
fn size_limits() {
    let deep = Parser::new("", &chain(256)).unwrap();
    assert_eq!(deep.print_model_body_tree().lines().count(), 2 + 256 + 1);
    assert!(Parser::new("", &chain(257)).is_err());
    let star = |n: usize| {
        let mut text = String::from("<robot name='r'><link name='l0'/>");
        for i in 1..n {
            text += &format!("<link name='l{i}'/><joint name='j{i}' type='fixed'><parent link='l0'/><child link='l{i}'/></joint>");
        }
        text + "</robot>"
    };
    assert_eq!(
        Parser::new("", &star(10_000)).unwrap().model().links.len(),
        10_000
    );
    assert!(Parser::new("", &star(10_001)).is_err());
    let named = |n: usize| {
        let name = "x".repeat(n);
        Parser::new(
            "",
            &format!("<robot name='r'><link name='{name}'/></robot>"),
        )
    };
    assert!(named(4096).is_ok());
    assert!(named(4097).is_err());
    let padded = |n: usize| {
        let text = "<robot name='r'><link name='a'/></robot>";
        Parser::new("", &format!("{}{text}", " ".repeat(n - text.len())))
    };
    assert!(padded(8 << 20).is_ok());
    assert!(padded((8 << 20) + 1).is_err());
}

#[test]
fn only_movable_joints_can_be_actuated() {
    let mut parser = Parser::new("", ROVER).unwrap();
    let before = parser.print_model_joints();
    for name in ["bracket_mount", "slider", "tether", "none"] {
        assert!(parser
            .set_joint_actuation_type(name, ActuationType::Force)
            .is_err());
    }
    assert_eq!(parser.print_model_joints(), before);
    parser
        .set_all_joints_actuation_type(ActuationType::Position)
        .unwrap();
    let text = parser.print_model_joints();
    assert_eq!(text.matches("[A]").count(), 4);
    assert_eq!(text.matches("[P]").count(), 4);
    assert_eq!(JointType::Planar.name(), "planar");
}

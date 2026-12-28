//! ChParserYAML, the base of the YAML parsers, against the compiled class
//! (`src/tests/rust/parser-output.sh`): the settings of LoadSimData and ReadFrameAcceleration, the
//! terminal text of SetVerbose with SetOutputDir, PrintOutputFileInfo and PrintOutputFileName, the
//! file of WriteOutput, and the frames and images of Output and Render.
//! Tolerance, declared before the comparison: text, flags, counts and settings are equal; the frame
//! acceleration (m/s^2) and its direction are equal to 1e-15.
use chrono_rs::chrono_io::output::{Channel, Components, OutputError, OutputFormat, OutputMode};
use chrono_rs::chrono_io::output_ascii::OutputAscii;
use chrono_rs::mbs_yaml::parser::{OutputDir, ParserYaml, RenderFrame, MAX_NAME};
use chrono_rs::mbs_yaml::sample_function;
use std::collections::BTreeMap;

const TABLE: &str = include_str!("parser-output.csv");

type Rows = BTreeMap<String, String>;

/// The rows of each case, with the line breaks and commas restored.
fn cases() -> Vec<(String, Rows)> {
    let mut out: Vec<(String, Rows)> = Vec::new();
    for line in TABLE.lines() {
        let mut parts = line.splitn(3, ',');
        let (name, key, value) = (
            parts.next().unwrap(),
            parts.next().unwrap(),
            parts.next().unwrap(),
        );
        if out.last().is_none_or(|(n, _)| n != name) {
            out.push((name.into(), Rows::new()));
        }
        let rows = &mut out.last_mut().unwrap().1;
        assert!(rows
            .insert(key.into(), value.replace("\\n", "\n").replace("\\c", ","))
            .is_none());
    }
    out
}

fn number(rows: &Rows, key: &str) -> f64 {
    rows[key].parse().unwrap()
}

/// The getters of the class, under the names of the rows.
fn check_settings(rows: &Rows, at: &str, p: &ParserYaml) {
    let flag = |key: &str| number(rows, &format!("{at}{key}")) == 1.;
    let num = |key: &str| number(rows, &format!("{at}{key}"));
    let text = |key: &str| rows[&format!("{at}{key}")].as_str();
    assert_eq!(p.output_enabled(), flag("OutputEnabled"), "{at}");
    assert_eq!(p.format().as_str(), text("GetOutputFormat"));
    assert_eq!(p.mode().as_str(), text("GetOutputMode"));
    assert_eq!(p.output.fps, num("GetOutputFPS"));
    assert_eq!(p.visual.render, flag("VisualizationEnabled"));
    assert_eq!(p.visual.render_fps, num("GetRenderFPS"));
    assert_eq!(
        p.visual.camera_vertical.to_string(),
        text("GetCameraVerticalDir")
    );
    for (key, v) in [
        ("GetCameraLocation", p.visual.camera_location),
        ("GetCameraTarget", p.visual.camera_target),
    ] {
        let theirs = ["x", "y", "z"].map(|a| num(&format!("{key}.{a}")));
        assert_eq!([v.x, v.y, v.z], theirs, "{at}{key}");
    }
    assert_eq!(p.visual.enable_shadows, flag("EnableShadows"));
    assert_eq!(p.visual.write_images, flag("WriteImages"));
    assert_eq!(p.image_dir(), text("GetImageDir"));
    assert_eq!(p.name, text("GetName"));
    assert_eq!(p.output_dir(), text("output_dir"));
    // What ReadFrameAcceleration kept.
    assert_eq!(p.frame_acceleration.is_some(), flag("GetFrameAcceleration"));
    if let Some(a) = &p.frame_acceleration {
        for (axis, x) in ["x", "y", "z"]
            .iter()
            .zip([a.direction.x, a.direction.y, a.direction.z])
        {
            let theirs = num(&format!("GetFrameAccelerationDirection.{axis}"));
            assert!((x - theirs).abs() <= 1e-15, "{axis}: {x} against {theirs}");
        }
        for t in [0., 0.3, 1.25] {
            let ours = sample_function(&a.function, t).unwrap()[0];
            let theirs = num(&format!("GetFrameAcceleration({t:.6})"));
            assert!((ours - theirs).abs() <= 1e-15, "{ours} against {theirs}");
        }
    }
}

/// The calls of Output and Render at the times of the table.
fn check_frames(rows: &Rows, at: &str, p: &mut ParserYaml) -> usize {
    let mut calls = 0;
    while let Some(time) = rows.get(&format!("{at}{calls}.time")) {
        let time: f64 = time.parse().unwrap();
        let get = |key: &str| rows[&format!("{at}{calls}.{key}")].as_str();
        let frame = p.output_due(time);
        if frame.is_some() {
            p.open_output();
            p.output_done();
        }
        assert_eq!(
            frame.unwrap_or(-1).to_string(),
            get("Output"),
            "{at}{calls}"
        );
        // The window of the reference is closed at the tenth call.
        let (run, drawn, image) = match p.render(calls != 9, time) {
            RenderFrame::Stop => ("0", "0", None),
            RenderFrame::Wait => ("1", "0", None),
            RenderFrame::Draw(image) => ("1", "1", image),
        };
        assert_eq!(
            [run, drawn, image.as_deref().unwrap_or_default()],
            [get("Render"), get("rendered"), get("image")],
            "{at}{calls}"
        );
        calls += 1;
    }
    calls
}

#[test]
fn the_base_parser_matches_the_compiled_class() {
    let mut calls = 0;
    let cases = cases();
    assert_eq!(cases.len(), 6);
    for (name, rows) in &cases {
        if name == "default" {
            check_settings(rows, "", &ParserYaml::default());
        }
        let mut p = ParserYaml::load(name, &rows["yaml"], true).unwrap();
        let mut second = p.clone();
        check_settings(rows, "loaded.", &p);
        // Without SetVerbose nothing is printed.
        let quiet = p.set_output_dir(".", |_| true).unwrap();
        assert_eq!(quiet.text, rows["quiet.SetOutputDir"]);
        check_settings(rows, "quiet.", &p);
        p.set_verbose(true);
        assert!(p.verbose());
        // A directory that does not exist is an error with output only. Here it changes nothing.
        let before = p.clone();
        let theirs = &rows["missing.SetOutputDir"];
        match p.set_output_dir("no/such", |_| false) {
            Ok(d) => assert_eq!(&d.text, theirs),
            Err(e) => {
                assert_eq!(&format!("error: {}", e.message), theirs);
                assert_eq!(p, before);
            }
        }
        let OutputDir { text, create } = p
            .set_output_dir("run", |dir| {
                assert_eq!(dir, "run");
                true
            })
            .unwrap();
        assert_eq!(text, rows["SetOutputDir"], "{name}");
        assert_eq!(create.is_some(), rows["images"] == "1");
        check_settings(rows, "set.", &p);
        assert_eq!(p.print_output_file_info(), rows["PrintOutputFileInfo"]);
        assert_eq!(
            p.print_output_file_name("Files of part 2: ", "part_2"),
            rows["PrintOutputFileName"]
        );
        assert_eq!(p.output_file().unwrap(), None);
        calls += check_frames(rows, "frame.", &mut p);
        let file = p.output_file().unwrap().map(|f| f.0);
        assert_eq!(file.unwrap_or_default(), rows["WriteOutput"], "{name}");
        // The second parser uses independent counters.
        calls += check_frames(rows, "second.", &mut second);
    }
    assert_eq!(calls, 6 * 2 * 14);
}

/// By default each parser keeps its own frequency, as ChParserYAML.h documents, whatever another
/// parser wrote before.
#[test]
fn a_second_parser_starts_at_its_first_frame() {
    let mut first = ParserYaml::load("a", "output:\n  format: ASCII\n  fps: 10\n", false).unwrap();
    let mut second = first.clone();
    for t in [0., 0.1, 0.2] {
        assert!(first.output_due(t).is_some());
        first.output_done();
    }
    assert_eq!(first.frames(), [3, 0]);
    assert_eq!(first.output_due(0.), None);
    assert_eq!(second.output_due(0.), Some(0));
    assert!(!second.set_frames([-1, 0]));
    assert_eq!(second.frames(), [0, 0]);
}

#[test]
fn independent_output_and_render_rates() {
    let load = |fps, extension| {
        let yaml = format!("output:\n  format: ASCII\n  fps: {fps}\nvisualization:\n  render_fps: {fps}\n  output:\n    save_images: true\n    image_type: {extension}\n");
        ParserYaml::load("test", &yaml, false).unwrap()
    };
    let mut a = load(10, "png");
    let mut b = load(20, "bmp");
    a.set_output_dir("a", |_| true).unwrap();
    b.set_output_dir("b", |_| true).unwrap();
    assert_eq!(a.output_due(0.), Some(0));
    a.output_done();
    assert_eq!(
        a.render(true, 0.),
        RenderFrame::Draw(Some("a/images/img_00001.png".into()))
    );
    assert_eq!(b.render(false, 0.), RenderFrame::Stop);
    assert_eq!(b.frames(), [0, 0]);
    assert_eq!(b.output_due(0.), Some(0));
    b.output_done();
    assert_eq!(
        b.render(true, 0.),
        RenderFrame::Draw(Some("b/images/img_00001.bmp".into()))
    );
    assert_eq!(a.output_due(0.05), None);
    assert_eq!(a.render(true, 0.05), RenderFrame::Wait);
    assert_eq!(b.output_due(0.05), Some(1));
    assert_eq!(
        b.render(true, 0.05),
        RenderFrame::Draw(Some("b/images/img_00002.bmp".into()))
    );
    assert_eq!(a.output_due(0.1), Some(1));
    assert_eq!(
        a.render(true, 0.1),
        RenderFrame::Draw(Some("a/images/img_00002.png".into()))
    );
    assert_eq!(ParserYaml::default().output_due(0.), None);
    assert!(a.set_frames([0, 0]));
    assert_eq!(a.output_due(0.), Some(0));
}

/// The image directory of a parser with a visualization block is the `images` subdirectory of the
/// default output directory; the compiled class forgets it (`compiled_quirks`).
#[test]
fn images_go_to_the_documented_directory() {
    let text = "visualization:\n  output:\n    save_images: true\n";
    for (quirks, dir) in [(false, "./images"), (true, ".")] {
        let mut p = ParserYaml::load("a", text, quirks).unwrap();
        assert_eq!(p.image_dir(), dir);
        let image = Some(format!("{dir}/img_00001.bmp"));
        assert_eq!(p.render(true, 0.), RenderFrame::Draw(image));
        let plain = ParserYaml::load("a", "name: b\n", quirks).unwrap();
        assert_eq!(plain.image_dir(), "./images");
    }
}

/// WriteOutput of a derived parser: the file holds what ChOutputASCII writes; without output
/// nothing is written, and a refused first write opens no file.
#[test]
fn write_output_fills_the_file_of_the_settings() {
    let mut p = ParserYaml::load(
        "a",
        "name: m\noutput:\n  format: ASCII\n  mode: SERIES\n",
        false,
    )
    .unwrap();
    let set = Components::default();
    let channel = |value| Channel {
        name: "speed".into(),
        units: "m/s".into(),
        value,
    };
    let bad = vec![channel(0.); 20_000];
    assert_eq!(p.write_output(0, 0., &[&set], &bad), Err(OutputError::Size));
    assert_eq!(p.output_file().unwrap(), None);
    let mut expected = OutputAscii::new(OutputMode::Series);
    for (i, t) in [0., 0.25].into_iter().enumerate() {
        assert_eq!(
            p.write_output(i as i32, t, &[&set], &[channel(t)]),
            Ok(true)
        );
        expected.write(i as i32, t, &[&set], &[channel(t)]).unwrap();
    }
    let (name, bytes) = p.output_file().unwrap().unwrap();
    assert_eq!(name, "./m.SERIES.txt");
    assert_eq!(bytes, expected.finish().into_bytes());
    let mut none = ParserYaml::default();
    assert_eq!(none.format(), OutputFormat::None);
    assert_eq!(none.write_output(0, 0., &[&set], &[]), Ok(false));
    assert_eq!(none.output_file().unwrap(), None);
}

#[test]
fn malformed_and_oversized_input_is_refused() {
    for text in [
        "output: [",
        "output:\n  mode: SERIES\n",
        "output:\n  format: ASCII\n  fps: fast\n",
        "visualization:\n  camera:\n    vertical: x\n",
        "simulation:\n  frame_acceleration:\n    direction: [1, 0, 0]\n",
        "simulation:\n  frame_acceleration:\n    direction: [0, 0, 0]\n    function:\n      type: CONSTANT\n      value: 1\n",
    ] {
        assert!(ParserYaml::load("bad", text, false).is_err(), "{text}");
    }
    // The largest text: 1 MiB in 32768 lines, the most that a document has. One byte or one line more is refused.
    let mut largest = format!("{:31}\n", "name: big");
    for i in 1..32768 {
        largest += &format!("{:31}\n", format!("k{i}: 1"));
    }
    assert_eq!(largest.len(), 1 << 20);
    assert_eq!(
        ParserYaml::load("big", &largest, false).unwrap().name,
        "big"
    );
    largest.push(' ');
    assert!(ParserYaml::load("big", &largest, false).is_err());
    let lines = "name: big\n".to_owned() + &"k: 1\n".repeat(32768);
    assert!(ParserYaml::load("big", &lines, false).is_err());
    // A time far away gives one frame, not all that were missed.
    let text = "output:\n  format: ASCII\n  mode: SERIES\n  fps: 100\n";
    let mut far = ParserYaml::load("far", text, false).unwrap();
    assert_eq!(far.output_due(1e300), Some(0));
    far.output_done();
    assert!(matches!(far.render(true, 1e300), RenderFrame::Draw(_)));
    assert_eq!(far.frames(), [1, 1]);
    let mut p = ParserYaml::default();
    assert!(p.set_output_dir(&"d".repeat(MAX_NAME), |_| true).is_ok());
    let before = p.clone();
    assert!(p
        .set_output_dir(&"d".repeat(MAX_NAME + 1), |_| true)
        .is_err());
    assert_eq!(p, before);
    assert!(p.output_due(f64::NAN).is_none());
    assert_eq!(p.render(true, f64::NAN), RenderFrame::Wait);
}

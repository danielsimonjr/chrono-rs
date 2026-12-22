//! postprocess::ChPovRay files from src/tests/rust/exchange-povray.sh, compared byte for
//! byte. The program holds the scene state that the C++ exporter read.
use chrono_rs::exchange_povray::{povray_from_program, Item, ItemKind, PovRay};
use chrono_rs::math::{Frame, Quat, Vec3};

const PROGRAM: &str = include_str!("exchange-povray-program.csv");

#[test]
fn script_assets_and_frames_equal_cpp() {
    let text = povray_from_program(PROGRAM).unwrap();
    assert_eq!(text, include_str!("exchange-povray-files.txt"));
    for part in [
        "mesh2",
        "texture_list",
        "uv_indices",
        "image_map {jpeg",
        "cm_",
        "sh_csysCOG",
        "union{",
        "orthographic",
    ] {
        assert!(text.contains(part), "{part}");
    }
}

#[test]
fn template_is_copied_unless_compiled_quirks() {
    let program = PROGRAM.replace("set,quirks,1", "set,quirks,0");
    let text = povray_from_program(&program).unwrap();
    assert!(text.starts_with("// file: render_frames.pov\n// Header comment\n#version 3.7;\n\n#declare a = 1;  \nglobal_settings"));
}

/// Frame files of the program with every asset embedded in the frames.
fn embedded_frames(quirks: &str) -> Vec<String> {
    let program = PROGRAM.replace(
        "set,quirks,1",
        &format!("set,quirks,{quirks}\nset,single,0"),
    );
    let text = povray_from_program(&program).unwrap();
    let parts = text
        .split("// file: ")
        .filter(|f| f.contains(".pov\n") && !f.starts_with("render_frames.pov"));
    parts.map(str::to_string).collect()
}

#[test]
fn embedded_frames_define_the_materials_they_use() {
    let frames = embedded_frames("0");
    assert_eq!(frames.len(), 2);
    for frame in &frames {
        let defined = frame.matches("#macro mt_").count();
        assert!(defined > 0);
        for call in frame.match_indices("mt_").map(|(i, _)| &frame[i..]) {
            let id: String = call[3..].chars().take_while(char::is_ascii_digit).collect();
            assert!(frame.contains(&format!("#macro mt_{id}()")), "mt_{id}");
        }
    }
    let compiled = embedded_frames("1");
    assert!(compiled[0].contains("#macro mt_"));
    assert!(!compiled[1].contains("#macro mt_"));
    assert!(compiled[1].contains("mt_"));
}

#[test]
fn invalid_input_is_rejected_without_change() {
    let mut pov = PovRay::default();
    let bad = Item {
        id: 1,
        kind: ItemKind::Body {
            reference: Frame {
                position: Vec3::new(f64::NAN, 0., 0.),
                rotation: Quat::default(),
            },
            com: Frame {
                position: Vec3::default(),
                rotation: Quat::default(),
            },
        },
        visual: true,
        shapes: vec![],
        fea_shapes: 0,
        cameras: vec![],
        commands: None,
    };
    assert!(pov.export_data(std::slice::from_ref(&bad), &[]).is_none());
    assert_eq!(pov.frame_number, 0);
    assert!(pov.export_script(&[bad]).is_none());
    for program in [
        "bogus\n",
        "shape,1,sphere,0,0,0,1,0,0,0,,0.5\n",
        "items\nitem,1,body,1,0,0\n",
        "items\nitem,1,other,1,0\nshape,1,mesh,0,0,0,1,0,0,0,\nvertex,0,0,0\nface,0,1,2\nscript\n",
    ] {
        assert!(povray_from_program(program).is_none(), "{program}");
    }
}

#[test]
fn every_contact_symbol_writes_the_cxx_declarations() {
    // ChPovRay::ExportScript, the switch on contacts_scale_mode.
    let expected = [
        Some((1, 0, 1)), // VECTOR_SCALELENGTH
        Some((2, 0, 1)), // VECTOR_SCALERADIUS
        Some((0, 0, 1)), // VECTOR_NOSCALE
        Some((1, 1, 0)), // SPHERE_SCALERADIUS
        None,            // SPHERE_NOSCALE writes nothing
    ];
    for (mode, declarations) in expected.into_iter().enumerate() {
        let program = PROGRAM.replace("set,contacts,1,3,", &format!("set,contacts,1,{mode},"));
        let text = povray_from_program(&program).unwrap();
        match declarations {
            Some((m, s, c)) => assert!(text.contains(&format!(
                "#declare contacts_scale_mode={m};\n#declare draw_contacts_asspheres ={s};\n#declare draw_contacts_ascylinders ={c};\n\n#declare contacts_file"
            ))),
            None => assert!(text.contains("#declare contacts_defaultcolor= rgb<0.0,0.9,0.2>; \n\n#declare contacts_file")),
        }
    }
}

/// Two bodies share one shape with different instance frames, beside a shifted cylinder,
/// a shifted and rotated ellipsoid and a shifted mesh. ChPovRay writes the frame into the
/// macro of the first instance only, drops the cylinder position, scales the ellipsoid
/// centre and drops the mesh frame (`ChPovRay.cpp`, ExportShapes). By default each call
/// places the shape at its own frame; `compiled_quirks` keeps the C++ macros.
#[test]
fn every_shape_instance_is_placed_at_its_frame() {
    let scene = "set,single,1\nitems\n\
        item,1,body,1,0,0,0,0,1,0,0,0,0,0,0,1,0,0,0\n\
        shape,7,sphere,1,2,3,1,0,0,0,,0.5\n\
        shape,8,cylinder,4,5,6,0.7071067811865476,0.7071067811865476,0,0,,0.1,2\n\
        shape,9,ellipsoid,1,1,1,0.7071067811865476,0,0,0.7071067811865476,,1,2,3\n\
        shape,10,mesh,0,0,2,1,0,0,0,\nvertex,0,0,0\nvertex,1,0,0\nvertex,0,1,0\nface,0,1,2\n\
        item,2,body,1,0,0,0,0,1,0,0,0,0,0,0,1,0,0,0\n\
        shape,7,sphere,-1,-2,-3,1,0,0,0,,0.5\n\
        script\ndata\n";
    let text = povray_from_program(scene).unwrap();
    let frame = &text[text.find("// file: output/state00000.pov").unwrap()..];
    for call in [
        "object{ sh_7() quatRotation(<1,0,0,0>) translate  <1,2,3> }",
        "object{ sh_7() quatRotation(<1,0,0,0>) translate  <-1,-2,-3> }",
        "object{ sh_8() quatRotation(<0.707107,0.707107,0,0>) translate  <4,5,6> }",
        "object{ sh_9() quatRotation(<0.707107,0,0,0.707107>) translate  <1,1,1> }",
        "object{ sh_10() quatRotation(<1,0,0,0>) translate  <0,0,2> }",
    ] {
        assert!(frame.contains(call), "{call}");
    }
    // The macros hold the geometry in the shape frame.
    for shape in [
        "sphere  {\n <0,0,0>\n 0.5\n",
        "cylinder  {\n <0,0,-1>,\n <0,0,1>,\n 0.1\n",
        "sphere  {\n <0,0,0>\n 1\n scale <1,2,3>\n",
    ] {
        assert!(text.contains(shape), "{shape}");
    }
    let compiled = povray_from_program(&format!("set,quirks,1\n{scene}")).unwrap();
    assert!(!compiled.contains("object{ sh_"));
    for shape in [
        "sphere  {\n <1,2,3>\n 0.5\n",
        "cylinder  {\n <-0,1,-2.22045e-16>,\n <0,-1,2.22045e-16>,\n 0.1\n",
        "sphere  {\n <1,1,1>\n 1\n scale <1,2,3>\n",
    ] {
        assert!(compiled.contains(shape), "{shape}");
    }
    assert_eq!(compiled.matches("#macro sh_7()").count(), 1);
}

#[test]
fn hostile_programs_are_rejected() {
    use chrono_rs::exchange_povray::{MAX_OUTPUT_BYTES, MAX_PROGRAM_LINES};
    // A particle count that overflows `7 n + 1`, and a fractional count.
    assert!(povray_from_program("items\nitem,1,particles,1,0,1e19\n").is_none());
    assert!(povray_from_program("items\nitem,1,particles,1,0,1.5,0,0,0,1,0,0,0\n").is_none());
    assert!(povray_from_program("items\nitem,1,particles,1,0,1,0,0,0,1,0,0,0\ndata\n").is_some());
    // Each `data` line writes every particle again: the files grow with the product.
    let cloud = "0,0,0,1,0,0,0,".repeat(2000);
    let program = format!(
        "items\nitem,1,particles,1,0,2000,{}\n{}",
        cloud.trim_end_matches(','),
        "data\n".repeat(2000)
    );
    assert!(program.len() < MAX_OUTPUT_BYTES / 100);
    assert!(povray_from_program(&program).is_none());
    // One shape that lists a material with a 100 kB texture name 5000 times: 500 MB of
    // copies from a 110 kB program. A million items: 17 MB of program.
    let texture = "t".repeat(100_000);
    let ids = "9 ".repeat(5000);
    let copies = format!("items\nitem,1,other,1,0\nmaterial,9,1,1,1,1,{texture}\nshape,1,sphere,0,0,0,1,0,0,0,{ids},1\n");
    assert!(povray_from_program(&copies).is_none());
    assert!(povray_from_program(&"item,1,other,1,0\n".repeat(1_000_000)).is_none());
    // Lines past the limit were dropped before.
    let long = "items\n".repeat(MAX_PROGRAM_LINES + 1);
    assert!(povray_from_program(&long).is_none());
}

/// Branches that the C++ scene does not reach (`ChPovRay.cpp`, ExportData and
/// ExportShapes): a contact force along the third axis of the contact plane, a force just
/// above and one below the 1e-8 threshold, and a mesh with fewer colors than vertices,
/// which gets no texture list.
#[test]
fn contact_threshold_force_axes_and_partial_mesh_colors() {
    let program = "set,contacts,1,0,0.01,0.001,0.1,1,0,10\nitems\nitem,1,other,1,0\n\
        shape,5,mesh,0,0,0,1,0,0,0,\nvertex,0,0,0\nvertex,1,0,0\nvertex,0,1,0\n\
        color,1,0,0\ncolor,0,1,0\nface,0,1,2\n\
        contact,1,2,3,1,0,0,0,1,0,0,0,1,0,0,2\n\
        contact,4,5,6,1,0,0,0,1,0,0,0,1,1e-7,0,0\n\
        contact,7,8,9,1,0,0,0,1,0,0,0,1,1e-9,0,0\nscript\ndata\n";
    let text = povray_from_program(program).unwrap();
    let contacts = text
        .split("// file: output/state00000.contacts\n")
        .nth(1)
        .unwrap();
    assert_eq!(
        contacts,
        "1, 2, 3, 1, 0, 0, 0, 0, 2, \n4, 5, 6, 1, 0, 0, 1e-07, 0, 0, \n"
    );
    assert!(!text.contains("texture_list"));
    assert!(text.contains(" face_indices {\n1,\n  <0,1,2>,\n }\n"));
}

#[test]
fn camera_up_turns_with_its_frame() {
    // The camera of item 3 (frame at (-1, 1.5, 0.125), turned by 0.4 rad about Y) with the up vector X. ChPovRay.cpp:688
    // transforms it as a point (compiled_quirks); by default it is a direction and only turns.
    let program = PROGRAM.replace(
        "camera,0,1,-3,0.5,0,0,0,1,0,45,1",
        "camera,0,1,-3,0.5,0,0,1,0,0,45,1",
    );
    assert_ne!(program, PROGRAM);
    let sky = |quirks: &str| -> Vec3 {
        let text =
            povray_from_program(&program.replace("set,quirks,1", &format!("set,quirks,{quirks}")))
                .unwrap();
        let line = text
            .lines()
            .filter(|l| l.starts_with(" sky <"))
            .last()
            .unwrap();
        let v: Vec<f64> = line[6..line.find('>').unwrap()]
            .split(',')
            .map(|x| x.parse().unwrap())
            .collect();
        Vec3::new(v[0], v[1], v[2])
    };
    let turned = Vec3::new(0.4f64.cos(), 0., -0.4f64.sin());
    // The text holds six significant digits.
    assert!((sky("0") - turned).norm() < 1e-6, "{:?}", sky("0"));
    assert!(
        (sky("1") - (turned + Vec3::new(-1., 1.5, 0.125))).norm() < 1e-6,
        "{:?}",
        sky("1")
    );
}

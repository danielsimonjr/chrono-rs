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

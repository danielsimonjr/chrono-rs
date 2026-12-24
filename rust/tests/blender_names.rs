//! postprocess::ChBlender file names against the compiled class (blender-names.sh):
//! SetBasePath, SetOutputScriptFile, SetPictureFilebase and SetFramenumber through the
//! shared OutputNames, the render path line of the assets script, and SetShowCOGs.
use chrono_rs::{
    assets::{BlenderCamera, BlenderExport, BlenderScene, VisualModel},
    chrono_postprocess::{names_from_program, OutputNames},
    math::Vec3,
};

const SCENE0: &str = "class,blender\nset,quirks,1\nset,base_path,base/dir\nset,script_file,scene\n\
    set,picture_file,shot\nset,frame,3\ndir,/work\nscript\ndata\ndata\nscript\ndata\n";
const SCENE1: &str = "class,blender\nset,quirks,1\ndir,/work\nscript\ndata\n";

/// Rows of blender-names.csv: (scene, kind, text) for paths; (3, show, size) and (4, equal).
fn rows() -> Vec<Vec<String>> {
    include_str!("blender-names.csv")
        .lines()
        .map(|row| {
            let f: Vec<&str> = row.split(',').collect();
            if f[0] == "0" || f[0] == "1" {
                let bytes = (0..f[2].len())
                    .step_by(2)
                    .map(|k| u8::from_str_radix(&f[2][k..k + 2], 16).unwrap())
                    .collect();
                vec![f[0].into(), f[1].into(), String::from_utf8(bytes).unwrap()]
            } else {
                f.iter().map(|s| s.to_string()).collect()
            }
        })
        .collect()
}

/// The `kind,path` lines that the program gives for one scene of the C++ rows.
fn expected(scene: &str) -> String {
    rows()
        .iter()
        .filter(|r| r[0] == scene && r.len() == 3 && ["0", "1", "2"].contains(&r[1].as_str()))
        .map(|r| match r[1].as_str() {
            "0" => format!("script,{}\n", r[2]),
            "1" => format!("render,{}\n", r[2].split('\'').nth(1).unwrap()),
            _ => format!("data,{}\n", r[2]),
        })
        .collect()
}

#[test]
fn file_names_equal_cpp() {
    assert_eq!(names_from_program(SCENE0).unwrap(), expected("0"));
    assert_eq!(names_from_program(SCENE1).unwrap(), expected("1"));
    assert!(expected("0").contains("script,base/dir//scene.assets.py\n"));
    // Without the compiled quirks: one "/" and the documented picture default "pic".
    let plain = names_from_program(&SCENE0.replace("set,quirks,1", "set,quirks,0")).unwrap();
    assert!(plain.contains("script,base/dir/scene.assets.py\n"));
    assert!(plain.contains("data,base/dir/output/state00005.py\n"));
    assert!(!plain.contains("//"));
    let defaults = names_from_program("class,blender\nscript\n").unwrap();
    assert_eq!(
        defaults,
        "script,exported.assets.py\nrender,anim/pic_######\ndata,output/state00000.py\n"
    );
}

#[test]
fn render_path_line_equals_cpp() {
    let mut names = OutputNames::new("exported");
    names.compiled_quirks = true;
    names.set_base_path("base/dir").unwrap();
    names.picture = Some("shot".into());
    names.begin_script();
    assert_eq!(names.blender_assets(), "base/dir/exported.assets.py");
    let scene = BlenderScene {
        render_path: Some(names.render_path("/work")),
        cameras: vec![BlenderCamera {
            body: None,
            position: Vec3::new(0., 0., 5.),
            aim: Vec3::default(),
            up: Vec3::Y,
            angle_deg: 30.,
            orthographic: false,
        }],
        ..BlenderScene::default()
    };
    let export =
        BlenderExport::with_scene(&VisualModel::default(), &[], false, &[], &scene).unwrap();
    let line = rows()
        .into_iter()
        .find(|r| r[0] == "0" && r[1] == "1")
        .unwrap()[2]
        .clone();
    assert!(export.assets().contains(&format!("{line}\n")), "{line}");
    // Absolute base paths ignore the working directory, as std::filesystem::absolute.
    let mut absolute = OutputNames::new("exported");
    absolute.set_base_path("/data/run").unwrap();
    assert_eq!(absolute.render_path("/work"), "/data/run/anim/pic_######");
    assert_eq!(absolute.render_path(""), "/data/run/anim/pic_######");
    assert_eq!(
        OutputNames::new("x").render_path("C:\\w"),
        "C:/w/anim/pic_######"
    );
    // A quote or a backslash would end the Python string: rejected.
    for bad in ["/a'b", "/a\\b", "/a\nb"] {
        let scene = BlenderScene {
            render_path: Some(bad.into()),
            ..scene.clone()
        };
        assert!(
            BlenderExport::with_scene(&VisualModel::default(), &[], false, &[], &scene).is_none(),
            "{bad:?}"
        );
    }
    let without = BlenderExport::with_scene(
        &VisualModel::default(),
        &[],
        false,
        &[],
        &BlenderScene {
            render_path: None,
            ..scene
        },
    )
    .unwrap();
    assert!(!without.assets().contains("render.filepath"));
}

#[test]
fn show_cogs_is_stored_as_the_compiled_class_stores_it() {
    let mut scene = BlenderScene::default();
    assert_eq!(scene.cogs, (false, 0.04));
    let cogs: Vec<(bool, f64)> = rows()
        .iter()
        .filter(|r| r[0] == "3")
        .map(|r| (r[1] == "1", r[2].parse().unwrap()))
        .collect();
    scene.set_show_cogs(true, 0.1).unwrap();
    assert_eq!(scene.cogs, cogs[0]);
    scene.set_show_cogs(false, 0.5).unwrap();
    assert_eq!(scene.cogs, cogs[1]);
    // A rejected size keeps the setting.
    assert_eq!(scene.set_show_cogs(true, -1.), None);
    assert_eq!(scene.set_show_cogs(true, f64::NAN), None);
    assert_eq!(scene.cogs, cogs[1]);
    // The compiled assets are the same with and without COGs; so are these.
    let equal = rows().iter().find(|r| r[0] == "4").unwrap()[1] == "1";
    assert!(equal);
    let camera = BlenderCamera {
        body: None,
        position: Vec3::new(0., 0., 5.),
        aim: Vec3::default(),
        up: Vec3::Y,
        angle_deg: 30.,
        orthographic: false,
    };
    let off = BlenderScene {
        cameras: vec![camera],
        ..BlenderScene::default()
    };
    let mut on = off.clone();
    on.set_show_cogs(true, 0.1).unwrap();
    let text = |s: &BlenderScene| {
        BlenderExport::with_scene(&VisualModel::default(), &[], false, &[], s)
            .unwrap()
            .assets()
            .to_string()
    };
    assert_eq!(text(&off), text(&on));
}

#[test]
fn names_program_rejects_bad_lines() {
    for bad in [
        "bogus",
        "script\nclass,blender",
        "set,frame,-1",
        "set,quirks,2",
        "set,base_path,a\0b",
        "set,frame,4294967295\ndata\ndata",
    ] {
        assert_eq!(names_from_program(bad), None, "{bad:?}");
    }
    let big = "dir,x\n".repeat((1 << 20) / 6 + 1);
    assert_eq!(names_from_program(&big), None);
    // ChPovRay names: the main script, the ini picture and the frame stems.
    assert_eq!(
        names_from_program("class,povray\nset,base_path,b\nscript\ndata\n").unwrap(),
        "script,b/render_frames.pov\npicture,anim/pic\ndata,b/output/state00000\n"
    );
}

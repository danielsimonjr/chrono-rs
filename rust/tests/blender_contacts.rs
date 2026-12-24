//! ChBlender exports of two sphere pairs sliding, separating and reentering.
//! Set CHRONO_BLENDER_OUT to blender-contacts.sh's OUT to save native scripts.
use chrono_rs::{
    assets::{
        BlenderCamera, BlenderContact, BlenderContacts, BlenderExport, BlenderScene, ContactGlyph,
        GlyphScale, VisualModel,
    },
    color::Color,
    math::{Frame, Quat, Vec3},
};
use std::{fs, path::PathBuf};

fn animation() -> BlenderExport {
    let scene = BlenderScene {
        resolution: Some([128, 96]),
        cameras: vec![BlenderCamera {
            body: None,
            position: Vec3::new(0., 0.5, 4.),
            aim: Vec3::Y * 0.5,
            up: Vec3::Y,
            angle_deg: 48.,
            orthographic: false,
        }],
        ..Default::default()
    };
    BlenderExport::with_scene(&VisualModel::default(), &[], true, &[], &scene).unwrap()
}

fn style(mode: usize) -> BlenderContacts {
    use GlyphScale::{Constant, Force};
    BlenderContacts {
        glyph: match mode {
            0 => ContactGlyph::Vector {
                length: Force(0.012),
                width: Constant(0.045),
                tip: true,
            },
            1 => ContactGlyph::Vector {
                length: Constant(0.6),
                width: Force(0.001),
                tip: false,
            },
            _ => ContactGlyph::Sphere { size: Force(0.003) },
        },
        color: (mode != 0).then(|| Color::new(0.125, 0.75, 0.25)),
        range: [0., 100.],
    }
}

fn compare(line: &str, expected: &[f64]) {
    let values = line
        .split(',')
        .map(|s| s.trim_matches(['(', ')']).parse::<f64>().unwrap())
        .collect::<Vec<_>>();
    assert_eq!(values.len(), expected.len());
    for (a, b) in values.iter().zip(expected) {
        assert!((a - b).abs() < 5e-6 * b.abs().max(1.), "{a} vs {b}");
    }
}

#[test]
fn world_reactions_match_chrono_contact_frame_scripts() {
    let export = animation();
    let rows = include_str!("blender-contacts.csv")
        .lines()
        .map(|line| {
            line.split(',')
                .map(|s| s.parse::<f64>().unwrap())
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    assert_eq!(rows.len(), 15);
    let root = std::env::var_os("CHRONO_BLENDER_OUT").map(PathBuf::from);
    for (mode, name) in ["arrows", "bars", "spheres"].into_iter().enumerate() {
        let target = root.as_ref().map(|folder| folder.join(name).join("native"));
        if let Some(dir) = &target {
            fs::create_dir_all(dir.join("output")).unwrap();
            fs::write(dir.join(BlenderExport::ASSETS_PATH), export.assets()).unwrap();
        }
        for (step, count) in [2, 1, 0, 2].into_iter().enumerate() {
            let hits = rows
                .iter()
                .filter(|r| r[0] == mode as f64 && r[1] == step as f64)
                .collect::<Vec<_>>();
            assert_eq!(hits.len(), count);
            let contacts = hits
                .iter()
                .map(|row| {
                    assert_eq!(row.len(), 40);
                    let xyz = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
                    BlenderContact {
                        point_a: xyz(3),
                        normal: xyz(6),
                        force: xyz(9),
                    }
                })
                .collect::<Vec<_>>();
            let script = export
                .frame_with_contacts(&[], &[], &contacts, style(mode))
                .unwrap();
            if let Some(dir) = &target {
                fs::write(dir.join(BlenderExport::frame_path(step as u32)), &script).unwrap();
            }
            if count == 0 {
                assert!(script.is_empty());
                continue;
            }
            let row = hits[0];
            let arrays = script
                .lines()
                .filter_map(|s| s.trim().strip_prefix('[')?.strip_suffix("],"))
                .collect::<Vec<_>>();
            assert_eq!(arrays.len(), count);
            for (i, values) in arrays.iter().enumerate() {
                assert_eq!(hits[i][2], i as f64);
                compare(values, &hits[i][12..22]);
            }
            let frame = script
                .split_once("update_make_glyphs(glyphsetting, 'contacts',")
                .unwrap()
                .1
                .split_once(", list(")
                .unwrap()
                .0;
            compare(frame, &row[33..40]);
            assert!(script.contains("min=0.0, max=100.0"));
            assert!(script.contains(if row[26] == 1. {
                "color_type='PROPERTY'"
            } else {
                "const_color=(0.125,0.75,0.25)"
            }));
            if mode == 2 {
                // The C++ sphere setter leaves default vector parameters in
                // the script. Verify the deliberate point-mode correction.
                assert_eq!(row[22..26], [1., 0.1, 0., 0.001]);
                assert!(
                    script.contains("glyph_type='POINT', width_type='PROPERTY', width_scale=0.003")
                );
            } else {
                assert!(script.contains("glyph_type='VECTOR LOCAL'"));
                for (dimension, k) in [("length", 22), ("width", 24)] {
                    let kind = if row[k] == 1. { "PROPERTY" } else { "CONST" };
                    assert!(script.contains(&format!(
                        "{dimension}_type='{kind}', {dimension}_scale={:?},",
                        row[k + 1]
                    )));
                }
                assert_eq!(script.contains("do_tip=True"), row[32] == 1.);
            }
        }
    }
}

#[test]
fn local_threshold_and_invalid_records() {
    let camera = animation();
    let axes = BlenderContact {
        point_a: Vec3::ZERO,
        normal: Vec3::Y,
        force: Vec3::new(1e-8, -1e-8, 1e-8),
    };
    let frame = |c| camera.frame_with_contacts(&[], &[], &[c], style(0));
    assert!(frame(axes).unwrap().is_empty());
    assert!(!frame(BlenderContact {
        force: Vec3::X * 1.01e-8,
        ..axes
    })
    .unwrap()
    .is_empty());
    // Neither world component crosses the threshold, but local X does.
    assert!(!frame(BlenderContact {
        normal: Vec3::X - Vec3::Y,
        ..axes
    })
    .unwrap()
    .is_empty());
    for invalid in [
        BlenderContact {
            normal: Vec3::ZERO,
            ..axes
        },
        BlenderContact {
            force: Vec3::X * f64::NAN,
            ..axes
        },
        BlenderContact {
            point_a: Vec3::Z * f64::MAX,
            ..axes
        },
    ] {
        assert!(frame(invalid).is_none())
    }
    assert!(camera
        .frame_with_contacts(
            &[],
            &[],
            &[],
            BlenderContacts {
                range: [1., 1.],
                ..style(0)
            }
        )
        .is_none());
    let custom = Frame::new(Vec3::Z * 2., Quat::new(0.8, 0., 0., 0.6));
    let model = VisualModel::default();
    let scene = BlenderScene {
        frame: Some(custom),
        cameras: vec![BlenderCamera {
            body: None,
            position: Vec3::Z,
            aim: Vec3::ZERO,
            up: Vec3::Y,
            angle_deg: 60.,
            orthographic: false,
        }],
        ..Default::default()
    };
    let export = BlenderExport::with_scene(&model, &[], true, &[], &scene).unwrap();
    let state = export
        .frame_with_contacts(
            &[],
            &[],
            &[BlenderContact {
                force: Vec3::Y,
                ..axes
            }],
            style(1),
        )
        .unwrap();
    assert!(state
        .contains("update_make_glyphs(glyphsetting, 'contacts',(0.0,0.0,2.0),(0.8,0.0,0.0,0.6)"));
}

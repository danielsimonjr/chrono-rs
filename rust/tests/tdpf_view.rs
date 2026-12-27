//! `WaveView` against `ChTdpfVisualizationVSG.cpp` with stand-in headers for the visual system and with two Airy waves
//! in place of SEA-Stack (src/tests/rust/tdpf-view.sh).
use chrono_rs::{
    color::Colormap,
    mbs_yaml::{
        sph::ReadOptions,
        tdpf::{TdpfDescription, TdpfVisual},
    },
    render::{Material, Scene},
    tdpf::{
        view::*,
        waves::{WaveComponent, WaveField},
    },
};

// Bounds, with the largest measured error beside each.
const VERTEX: f64 = 0.; // 0
const NORMAL: f64 = 0.; // 0
const COLOR: f64 = 0.; // 0

fn rows() -> Vec<Vec<f64>> {
    (include_str!("tdpf-view.csv").lines())
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn waves() -> WaveField {
    let component = |r: &Vec<f64>| WaveComponent {
        omega: r[1],
        k: r[2],
        direction: r[3],
        amplitude: r[4],
        phase: r[5],
    };
    let rows = rows();
    let components = rows.iter().filter(|r| r[0] == 10.).map(component);
    WaveField {
        components: components.collect(),
        depth: 0.,
    }
}

fn text(v: &[f64]) -> String {
    v.iter().map(|&c| char::from(c as u8)).collect()
}

fn check<const N: usize>(error: &mut f64, bound: f64, a: [f32; N], b: &[f64]) {
    assert_eq!(N, b.len());
    for (a, b) in a.iter().zip(b) {
        let e = (f64::from(*a) - b).abs();
        *error = error.max(e);
        assert!(e <= bound, "{a} {b}");
    }
}

#[test]
fn surfaces_equal_the_compiled_view() {
    let (rows, waves) = (rows(), waves());
    assert_eq!(waves.components.len(), 2);
    let (mut vertex, mut normal, mut color, mut corners) = (0., 0., 0., 0);
    for id in 0..7 {
        let own: Vec<_> = rows.iter().filter(|r| r[0] == id as f64).collect();
        let of = |code: f64| own.iter().filter(move |r| r[1] == code).map(|r| &r[2..]);
        let s = of(0.).next().unwrap();
        let params = WaveMeshParams {
            center: [s[0], s[1]],
            size: [s[2], s[3]],
            resolution: s[4] as usize,
            wireframe: s[5] == 1.,
            mode: ColorMode::ALL[s[6] as usize],
            range: [s[7], s[8]],
            colormap: Colormap::ALL[s[9] as usize],
            opacity: s[10] as f32,
        };
        let mut view = WaveView::new(params).unwrap();
        view.set_compiled_quirks();
        assert!(!view.is_visible() && view.color_bar().is_none());
        view.set_visible(true);
        assert!(view.set_update_frequency(s[12]));
        let bar = of(4.).next().unwrap();
        let (title, range) = view.color_bar().unwrap();
        assert_eq!((title, range), (text(&bar[4..]).as_str(), [bar[0], bar[1]]));
        assert_eq!(params.colormap as usize as f64, bar[2]);
        for r in of(3.) {
            let uv = view.geometry().uv[r[0] as usize];
            assert_eq!(uv.map(f64::from), r[1..]);
        }
        let mut updates = 0;
        for step in of(1.) {
            if step[0] >= 0. {
                view.set_visible(s[11] == 1. || step[0] != 2.);
                assert_eq!(view.update(&waves, step[1]), step[2] == 1.);
                assert_eq!(view.is_visible(), step[3] == 1.);
                updates += usize::from(step[2] == 1.);
            }
            let (g, colors) = (view.geometry(), view.corner_colors());
            for r in of(2.).filter(|r| r[0] == step[0]) {
                let k = r[1] as usize;
                check(&mut vertex, VERTEX, g.positions[k], &r[2..5]);
                // The C++ has zero normals before its first update and in a wireframe.
                if updates > 0 && !params.wireframe {
                    check(&mut normal, NORMAL, g.normals[k], &r[5..8]);
                }
                let [red, green, blue, alpha] = colors[k];
                check(&mut color, COLOR, [red, green, blue], &r[8..11]);
                // The shader multiplies the alpha of the vertex and the opacity of the material.
                assert_eq!(alpha, r[11] as f32 * params.opacity);
                corners += 1;
            }
        }
        assert!(updates >= 2, "{id} {updates}");
    }
    println!("wave view: vertex {vertex:e}, normal {normal:e}, color {color:e}");
    assert_eq!(corners, 936);
}

/// The text as the block `visualization` of a simulation file.
fn visualization(text: &str) -> String {
    let lines: String = text.lines().map(|l| format!("  {l}\n")).collect();
    if text.is_empty() {
        lines
    } else {
        format!("visualization:\n{lines}")
    }
}

#[test]
fn settings_and_names_equal_the_compiled_ones() {
    let rows = rows();
    let of = |code: f64| rows.iter().filter(move |r| r[0] == code);
    for r in of(20.) {
        assert_eq!(ColorMode::ALL[r[1] as usize].name(), text(&r[2..]));
    }
    let model = "chrono-version: 11.0\nmodel:\n  h5_file: a.h5\n";
    let read = |name: &str| match name {
        "m.yaml" => Some(model.to_string()),
        "s.yaml" => Some("chrono-version: 11.0\n".to_string()),
        _ => None,
    };
    for ((source, r), info) in of(23.).zip(of(21.)).zip(of(22.)) {
        let yaml = text(&source[2..]);
        let s = if yaml.is_empty() {
            TdpfVisual::default()
        } else {
            let block = visualization(&yaml);
            let sim =
                format!("chrono-version: 11.0\ntype: TDPF\nmodel: m.yaml\nsolver: s.yaml\n{block}");
            TdpfDescription::load("x/sim.yaml", &sim, &read, ReadOptions::default())
                .unwrap()
                .tdpf_visual
        };
        assert_eq!((s.range[0], s.range[1], s.update_fps), (r[3], r[4], r[5]));
        let view = WaveView::from_settings(&s, WaveMeshParams::default()).unwrap();
        assert_eq!(
            (
                view.params().colormap as usize as f64,
                view.params().mode as u32 as f64
            ),
            (r[2], r[6])
        );
        assert_eq!(settings_text(&s), text(&info[2..]));
    }
    assert_eq!(of(21.).count(), 5);
    // The stream of the C++ prints six digits.
    let precise = TdpfVisual {
        update_fps: 59.94015,
        ..TdpfVisual::default()
    };
    assert!(settings_text(&precise).contains("frequency: 59.9402\n"));
    let bad = TdpfVisual {
        update_fps: 0.,
        ..TdpfVisual::default()
    };
    assert!(WaveView::from_settings(&bad, WaveMeshParams::default()).is_none());
}

#[test]
fn defaults_are_the_documented_ones_and_bad_input_is_rejected() {
    let params = WaveMeshParams {
        mode: ColorMode::Height,
        range: [-1., 1.],
        resolution: 12,
        opacity: 0.7,
        ..WaveMeshParams::default()
    };
    let mut view = WaveView::new(params).unwrap();
    assert!(view.is_visible());
    let waves = waves();
    // 30 updates per second.
    assert!(!view.update(&waves, 0.033) && view.update(&waves, 0.034));
    // The opacity that the caller sets stays.
    assert!(view.corner_colors().iter().all(|c| c[3] == 0.7));
    assert!(view.geometry().normals.iter().all(|n| n[2] > 0.));

    let base = WaveMeshParams::default();
    assert_eq!(
        (base.size, base.resolution, base.colormap),
        ([100.; 2], 100, Colormap::Blue)
    );
    let nan = f64::NAN;
    for bad in [
        WaveMeshParams {
            center: [nan, 0.],
            ..base
        },
        WaveMeshParams {
            center: [1e300, 0.],
            ..base
        },
        WaveMeshParams {
            size: [0., 1.],
            ..base
        },
        WaveMeshParams {
            size: [1., f64::INFINITY],
            ..base
        },
        WaveMeshParams {
            resolution: 1,
            ..base
        },
        WaveMeshParams {
            resolution: MAX_RESOLUTION + 1,
            ..base
        },
        WaveMeshParams {
            mode: ColorMode::Height,
            ..base
        },
        WaveMeshParams {
            range: [0., nan],
            ..base
        },
        WaveMeshParams {
            opacity: 1.1,
            ..base
        },
    ] {
        assert!(WaveView::new(bad).is_none(), "{bad:?}");
    }
    assert!(WaveView::new(WaveMeshParams {
        resolution: MAX_RESOLUTION,
        ..base
    })
    .is_some());
    for bad in [0., -1., nan, f64::INFINITY] {
        assert!(!view.set_update_frequency(bad));
    }
    // Waves that overflow leave the surface as it is.
    let before = view.mesh().clone();
    let mut wild = waves.clone();
    wild.components[0].amplitude = f64::MAX;
    wild.components[1] = wild.components[0];
    assert!(!view.update(&wild, 1.) && !view.update(&waves, nan));
    assert_eq!(view.mesh().vertices(), before.vertices());

    for wireframe in [false, true] {
        let mut scene = Scene::default();
        let mut view = WaveView::new(WaveMeshParams {
            wireframe,
            ..params
        })
        .unwrap();
        assert!(!view.render(&mut scene, &waves, 1.));
        assert!(view.attach(&mut scene) && !view.attach(&mut scene));
        let height = |scene: &Scene| scene.mesh_bounds(scene.objects()[0].mesh).unwrap().size().z;
        assert_eq!(height(&scene), 0.);
        assert!(view.render(&mut scene, &waves, 1.));
        assert!(height(&scene) > 0.5);
        view.set_visible(false);
        assert!(view.render(&mut scene, &waves, 2.));
        assert!(!scene.objects()[0].visible);
        // The alpha that the compiled library writes at an update holds for both ways of drawing.
        assert_eq!(scene.materials()[0].opacity, params.opacity);
        view.set_compiled_quirks();
        view.set_visible(true);
        assert!(view.render(&mut scene, &waves, 3.));
        assert_eq!(scene.materials()[0].opacity, 0.4 * params.opacity);
    }
    // A scene with room for a part of the view stays as it is.
    let mut scene = Scene::default();
    while scene.add_material(Material::default()).is_some() {}
    let mut view = WaveView::new(params).unwrap();
    assert!(!view.attach(&mut scene));
    assert!(scene.vertices().is_empty() && scene.indices().is_empty());
}

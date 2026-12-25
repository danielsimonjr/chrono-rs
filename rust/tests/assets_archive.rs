//! The archives of the classes of chrono/assets, ChGlyphs, ChVisualShapeSurface and the symbols of
//! ChVisualShapeFEA against src/tests/rust/assets-archive.sh, which describes the files.
//! Tolerance, declared before the comparison: the archives are the texts of C++ without the space
//! between the tokens; the numbers of the FEA symbols are exact.
use chrono_rs::{
    assets::{
        glyph_shape::{GlyphMode, GlyphShape},
        record::{
            Asset, BarrelShape, FeaGlyph, FeaShape, GlyphSource, SolidShape, SurfaceShape,
            VisualShape,
        },
        shape::{Camera, ModelFileShape, ShapeProperties},
        ModelInstance, Texture, VisualModel, ASSET_CLASSES,
    },
    color::{Color, Colormap},
    geometry::AnyGeometry,
    glyphs::Glyphs,
    math::{Frame, Quat, Vec3},
    nurbs_surface::NurbsSurface,
    rays::{Material, TextureMap},
    render::fea::DataType,
    surface::{MeshProperty, PropertyKind},
};
use std::sync::Arc;

const TABLE: &str = include_str!("assets-archive.txt");
const FEA: &str = include_str!("assets-archive-fea.csv");

struct Case {
    name: &'static str,
    text: String,
    result: &'static str,
    again: String,
}

/// The text without the space between its tokens; C++ writes 0.0001 as 1e-04.
fn compact(text: &str) -> String {
    let mut quoted = false;
    text.chars()
        .filter(|&c| {
            quoted ^= c == '"';
            quoted || !c.is_ascii_whitespace()
        })
        .collect::<String>()
        .replace("1e-04", "0.0001")
        .replace("1e-05", "0.00001")
        .replace("1e-06", "1e-6")
}

fn cases() -> Vec<Case> {
    TABLE
        .strip_prefix("@ ")
        .unwrap()
        .split("\n@ ")
        .map(|block| {
            let (name, rest) = block.split_once('\n').unwrap();
            let (text, rest) = rest.split_once("\n= ").unwrap();
            let (result, again) = rest.split_once('\n').unwrap_or((rest, ""));
            Case {
                name,
                text: compact(text),
                result,
                again: compact(again),
            }
        })
        .collect()
}

fn text_of(name: &str) -> String {
    cases().into_iter().find(|c| c.name == name).unwrap().text
}

fn shape(name: &str) -> VisualShape {
    match Asset::from_archive(&text_of(name), false).unwrap() {
        Asset::Shape(s) => s.as_ref().clone(),
        other => panic!("{other:?}"),
    }
}

/// `ArchiveIn` and `ArchiveOut` of every class: the text of C++ comes back unchanged.
#[test]
fn every_class_reads_and_writes_the_archive_of_cpp() {
    let cases = cases();
    assert_eq!(cases.len(), 57);
    for case in &cases {
        let read = Asset::from_archive(&case.text, false);
        if case.name == "ChColormap" {
            // The text does not name the map, and C++ cannot read it either.
            assert!(read.is_none() && case.result.starts_with("error"));
            let map = Asset::Colormap(Colormap::Plasma);
            assert_eq!(map.to_archive(true).unwrap(), case.text);
            let text = map.to_archive(false).unwrap();
            let back = Asset::from_archive(&text, false).unwrap();
            assert!(matches!(back, Asset::Colormap(Colormap::Plasma)));
            continue;
        }
        let asset = read.unwrap_or_else(|| panic!("{}", case.name));
        assert_eq!(asset.to_archive(true).unwrap(), case.text, "{}", case.name);
        // The own format keeps everything too.
        let own = asset.to_archive(false).unwrap();
        let again = Asset::from_archive(&own, false).unwrap();
        assert_eq!(again.to_archive(true).unwrap(), case.text, "{}", case.name);
        if case.result == "same" {
            assert_eq!(own, case.text, "{}", case.name);
        }
    }
    let results = |start: &str| cases.iter().filter(|c| c.result.starts_with(start)).count();
    assert_eq!(
        ["same", "differs", "error", "unread"].map(results),
        [41, 2, 5, 9]
    );
}

/// The default constructors, `ChTexture()` and `ChVisualShapeSurface()` included.
#[test]
fn defaults_are_those_of_cpp() {
    let cases = cases();
    let mut compared = 0;
    for class in ASSET_CLASSES {
        let asset = Asset::default_of(class).unwrap();
        assert_eq!(asset.class_name(), class);
        if let Some(case) = cases.iter().find(|c| c.name == class) {
            assert_eq!(asset.to_archive(true).unwrap(), case.text, "{class}");
            compared += 1;
        }
    }
    // The table has no default barrel, whose C++ constructor leaves its lengths unset.
    assert_eq!(compared, ASSET_CLASSES.len() - 1);
    assert!(Asset::default_of("ChVisualShape").is_none());
    let Some(Asset::Texture(texture)) = Asset::default_of("ChTexture") else {
        panic!()
    };
    assert_eq!(texture, Texture::default());
    assert_eq!((texture.filename.as_str(), texture.scale), ("", [1.; 2]));
}

/// What C++ reads from its own ChVisualShapeFEA: the glyph type with the number of the data type.
#[test]
fn fea_glyph_type_quirk() {
    for (name, compiled) in [
        ("ChVisualShapeFEA", FeaGlyph::NodeDotPos),
        ("fea", FeaGlyph::None),
    ] {
        let case = cases().into_iter().find(|c| c.name == name).unwrap();
        let Asset::Fea(fea) = Asset::from_archive(&case.text, true).unwrap() else {
            panic!()
        };
        assert_eq!(fea.glyph, compiled, "{name}");
        // C++ keeps the number 9, which is no glyph type and draws nothing.
        let again = case
            .again
            .replace("\"9\",\"fem_glyph\"", "\"NONE\",\"fem_glyph\"");
        assert_eq!(Asset::Fea(fea).to_archive(true).unwrap(), again, "{name}");
    }
}

/// The members of ChVisualShapeFEA by name, and the color map that C++ loses.
#[test]
fn fea_members() {
    let mut fea = FeaShape {
        data: DataType::SpeedX,
        glyph: FeaGlyph::NodeVectSpeed,
        range: [-1., 2.5],
        symbols_scale: 0.3,
        symbols_thickness: 0.01,
        shrink_elements: true,
        shrink_factor: 0.8,
        wireframe: true,
        backface_cull: true,
        zbuffer_hide: false,
        smooth_faces: true,
        undeformed_reference: true,
        beam_resolution: 6,
        beam_resolution_section: 12,
        shell_resolution: 3,
        mesh_color: Color::new(0.1, 0.2, 0.3),
        symbols_color: Color::new(0.4, 0.5, 0.6),
        tag: 42,
        ..FeaShape::default()
    };
    let text = Asset::Fea(fea.clone()).to_archive(true).unwrap();
    assert_eq!(text, text_of("fea"));
    fea.colormap = Colormap::Viridis;
    fea.normal_accumulators = vec![3, 1];
    let text = Asset::Fea(fea.clone()).to_archive(false).unwrap();
    let Some(Asset::Fea(back)) = Asset::from_archive(&text, false) else {
        panic!()
    };
    assert_eq!(back, fea);
    let s = back.settings();
    assert_eq!((s.shrink, s.range, s.smooth), (Some(0.8), [-1., 2.5], true));
}

/// Assets that the setters fill as the C++ setters do: a member that both directions of the
/// archive take for another one would not show in a round trip.
#[test]
fn members_reach_their_fields() {
    let v = Vec3::new;
    let mut m = Material::default();
    m.set_ambient_color(v(0.1, 0.2, 0.3)).unwrap();
    m.set_diffuse_color(v(0.4, 0.5, 0.6)).unwrap();
    m.set_specular_color(v(0.7, 0.8, 0.9)).unwrap();
    m.set_emissive_color(v(0.15, 0.25, 0.35)).unwrap();
    m.set_fresnel_max(0.75).unwrap();
    m.set_fresnel_min(0.125).unwrap();
    m.set_fresnel_exp(3.5).unwrap();
    m.set_specular_exponent(33.3).unwrap();
    m.set_opacity(0.65).unwrap();
    m.set_illumination(4).unwrap();
    m.set_roughness(0.31).unwrap();
    m.set_metallic(0.21).unwrap();
    m.set_texture_scale(0.5, 0.1).unwrap();
    for (map, name) in [
        (TextureMap::Kd, "kd.png"),
        (TextureMap::NormalMap, "dir/n.png"),
        (TextureMap::Opacity, "op.png"),
        (TextureMap::AmbientOcclusion, "ao.png"),
    ] {
        m.set_texture_file(map, name).unwrap();
    }
    let mut c = Camera::default();
    c.set_position(v(1., 2., 3.)).unwrap();
    c.set_aim_point(v(0.1, 0., 0.)).unwrap();
    c.set_up_vector(v(0., 0., 1.)).unwrap();
    c.set_angle(33.).unwrap();
    c.set_fov(1.25).unwrap();
    c.set_hv_ratio(16. / 9.).unwrap();
    c.set_orthographic(true);
    let mut flags = ShapeProperties::default();
    flags.set_visible(false);
    flags.set_mutable(true);
    flags.set_double_faced(true);
    let barrel = VisualShape::Barrel(BarrelShape {
        properties: flags.clone(),
        y_low: -0.5,
        y_high: 0.6,
        radius_vertical: 0.35,
        radius_horizontal: 0.2,
        offset: 0.2,
    });
    let mut file = ModelFileShape::new("models/bunny.obj").unwrap();
    file.properties = flags;
    file.set_scale(v(1., 2., 0.1)).unwrap();
    let texture = Texture {
        filename: "wood.png".into(),
        scale: [0.1, 4.],
    };
    for (name, asset) in [
        ("material", Asset::Material(m.into())),
        ("camera", Asset::Camera(c)),
        ("barrel", Asset::Shape(barrel.into())),
        (
            "model file",
            Asset::Shape(VisualShape::ModelFile(file).into()),
        ),
        ("texture", Asset::Texture(texture)),
    ] {
        assert_eq!(asset.to_archive(true).unwrap(), text_of(name), "{name}");
    }
    let VisualShape::TriangleMesh(mesh) = shape("triangle mesh") else {
        panic!()
    };
    assert!(mesh.is_wireframe() && mesh.is_backface_cull() && mesh.is_fixed_connectivity());
    assert_eq!((mesh.name(), mesh.scale()), ("panel", v(1., 2., 3.)));
    assert_eq!(mesh.modified_vertices(), [3, 1]);
    assert_eq!(mesh.mesh().unwrap().normals[1], v(1., 0., 0.));
    let VisualShape::Path(path) = shape("path") else {
        panic!()
    };
    assert_eq!((path.num_render_points(), path.thickness()), (33, 3.25));
}

fn rows(prefix: &str) -> Vec<Vec<f64>> {
    FEA.lines()
        .filter_map(|l| l.strip_prefix(prefix)?.strip_prefix(','))
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn v3(row: &[f64]) -> Vec3 {
    Vec3::new(row[0], row[1], row[2])
}

/// The nodes in the order of the mesh, with the vectors of `kind`.
fn nodes(kind: &str) -> Vec<GlyphSource> {
    let mut nodes = vec![GlyphSource::default(); 6];
    for r in rows(kind) {
        nodes[r[0] as usize] = GlyphSource {
            position: v3(&r[1..]),
            vector: Some(v3(&r[4..])),
            ..GlyphSource::default()
        };
    }
    for r in rows("frame") {
        nodes[r[0] as usize] = GlyphSource {
            position: v3(&r[1..]),
            rotation: Some(Quat::new(r[4], r[5], r[6], r[7])),
            ..GlyphSource::default()
        };
    }
    nodes
}

fn tetrahedra(kind: &str, compiled: bool) -> Vec<GlyphSource> {
    let axis = |r: &[f64], i: usize| {
        let direction = if compiled { 16 + 3 * i } else { 5 + 4 * i };
        (r[4 + 4 * i], v3(&r[direction..]))
    };
    rows(kind)
        .iter()
        .map(|r| GlyphSource {
            position: v3(&r[1..]),
            principal: Some([axis(r, 0), axis(r, 1), axis(r, 2)]),
            ..GlyphSource::default()
        })
        .collect()
}

/// `SetFEMglyphType`, `SetDefaultSymbolsColor`, `SetSymbolsScale` and `SetSymbolsThickness`: the
/// ChGlyphs of ChVisualShapeFEA::Update for every glyph type.
#[test]
fn fea_symbols_of_every_glyph_type() {
    let mut largest = 0f64;
    let gradient: Vec<_> = rows("gradient")
        .iter()
        .map(|r| GlyphSource {
            position: v3(&r[1..]),
            vector: Some(v3(&r[4..])),
            ..GlyphSource::default()
        })
        .collect();
    let table = [
        ("NONE", nodes("node")),
        ("NODE_DOT_POS", nodes("node")),
        ("NODE_CSYS", nodes("node")),
        ("NODE_VECT_SPEED", nodes("node")),
        ("NODE_VECT_ACCEL", nodes("node_accel")),
        ("ELEM_TENS_STRAIN", tetrahedra("strain", false)),
        ("ELEM_TENS_STRESS", tetrahedra("stress", true)),
        ("ELEM_VECT_DP", gradient),
    ];
    for ((name, sources), glyph) in table.iter().zip(FeaGlyph::ALL) {
        let mut fea = FeaShape {
            glyph,
            data: if *name == "ELEM_TENS_STRESS" {
                DataType::SpeedNorm
            } else {
                DataType::Surface
            },
            range: [-0.1, 0.3],
            symbols_scale: 0.7,
            symbols_thickness: 0.03,
            zbuffer_hide: false,
            mesh_color: Color::new(0.1, 0.2, 0.3),
            symbols_color: Color::new(0.4, 0.5, 0.6),
            ..FeaShape::default()
        };
        let ours = fea.update_glyphs(sources).unwrap().clone();
        let VisualShape::Glyphs(theirs) = shape(&format!("update {name}")) else {
            panic!()
        };
        assert_eq!(ours.glyphs_size(), 0.03);
        assert_eq!(ours.draw_mode(), theirs.draw_mode(), "{name}");
        assert_eq!(ours.zbuffer_hide, theirs.zbuffer_hide);
        assert_eq!(ours.points().len(), theirs.points().len(), "{name}");
        for (a, b) in ours.points().iter().zip(theirs.points()) {
            largest = largest.max((*a - *b).norm());
        }
        let [a, b] = [&ours, &theirs].map(|s| s.properties_per_glyph());
        assert_eq!(a.len(), b.len(), "{name}");
        for (a, b) in a.iter().zip(b) {
            assert_eq!(
                (&a.name, a.kind, a.min, a.max),
                (&b.name, b.kind, b.min, b.max)
            );
            assert_eq!(a.data.len(), b.data.len());
            for (x, y) in a.data.iter().zip(&b.data) {
                largest = largest.max((x - y).abs());
            }
        }
        // A second update starts again.
        assert_eq!(fea.update_glyphs(sources).unwrap(), &ours);
    }
    assert_eq!(largest, 0.);

    // The default keeps the principal directions of the stress in the world frame.
    let [world, twice] = [false, true].map(|c| tetrahedra("stress", c)[0].principal.unwrap()[2].1);
    assert!((world - twice).norm() > 0.5);

    // Refused, unchanged.
    let mut fea = FeaShape {
        glyph: FeaGlyph::NodeVectSpeed,
        ..FeaShape::default()
    };
    let before = fea.clone();
    let mut bad = nodes("node");
    bad[3].vector = Some(Vec3::new(1e300, f64::NAN, 0.));
    assert!(fea.update_glyphs(&bad).is_none());
    fea.symbols_scale = 1e300;
    bad[3].vector = Some(Vec3::new(1e300, 0., 0.));
    assert!(fea.update_glyphs(&bad).is_none());
    assert_eq!(fea.glyphs, before.glyphs);
}

/// The setters of ChGlyphs give the shapes of the table; Reserve, getProperties, AddProperty and
/// GetGlyphsSize.
#[test]
fn glyph_setters() {
    let turn = |axis: Vec3| Quat::from_axis_angle(axis, 0.5);
    let [x, y, z] = [
        Vec3::new(1., 0., 0.),
        Vec3::new(0., 1., 0.),
        Vec3::new(0., 0., 1.),
    ];
    let p = Vec3::new(1., 2., 3.);
    let archive = |s: &GlyphShape| {
        Asset::Shape(Arc::new(VisualShape::Glyphs(s.clone())))
            .to_archive(true)
            .unwrap()
    };
    let mut points = GlyphShape::default();
    points
        .set_glyph_point(1, p, Color::new(0.1, 0.2, 0.3))
        .unwrap();
    points.zbuffer_hide = false;
    assert_eq!(archive(&points), text_of("glyph points"));
    let mut arrows = GlyphShape::default();
    let red = Color::new(1., 0., 0.);
    arrows
        .set_glyph_vector_local(0, p, Vec3::new(4., 5., 6.), turn(z), red)
        .unwrap();
    arrows
        .set_glyph_vector(2, x, z * 0.1, Color::new(0., 1., 0.))
        .unwrap();
    assert_eq!(archive(&arrows), text_of("glyph vectors"));
    let mut frames = GlyphShape::default();
    frames
        .set_glyph_coordsys(0, Frame::new(p, turn(y)))
        .unwrap();
    assert_eq!(archive(&frames), text_of("glyph frames"));
    let mut tensors = GlyphShape::default();
    tensors.properties.set_visible(false);
    tensors.properties.set_mutable(true);
    tensors.properties.set_double_faced(true);
    tensors
        .set_glyph_tensor(0, p, turn(x), Vec3::new(3., -2., 1.))
        .unwrap();
    let heat = MeshProperty {
        name: "heat".into(),
        kind: PropertyKind::Scalar,
        data: vec![7.5],
        min: -1.,
        max: 9.,
    };
    tensors.add_property(heat.clone()).unwrap();
    assert_eq!(archive(&tensors), text_of("glyph tensors"));
    assert_eq!(tensors.properties_per_glyph()[2], heat);

    // The batches for the renderer. The second vector was never set.
    let Some(Glyphs::Vectors(batch)) = arrows.glyphs() else {
        panic!()
    };
    assert_eq!(batch[1], (Vec3::ZERO, Vec3::ZERO, Color::WHITE));
    assert!(matches!(points.glyphs(), Some(Glyphs::Points(p)) if p.len() == 2));
    assert!(matches!(tensors.glyphs(), Some(Glyphs::Tensors(t)) if t.len() == 1));
    frames.reserve(3).unwrap();
    assert!(matches!(frames.glyphs(), Some(Glyphs::Frames(f)) if f.len() == 1));

    // Reserve keeps the first glyphs, and new colors are white.
    arrows.reserve(1).unwrap();
    assert_eq!((arrows.points().len(), arrows.points()[0]), (1, p));
    assert_eq!(arrows.properties_per_glyph()[0].data, [4., 5., 6.]);
    arrows.reserve(2).unwrap();
    assert_eq!(arrows.properties_per_glyph()[2].data[3..], [1.; 3]);

    assert_eq!(arrows.glyphs_size(), 0.002);
    arrows.set_glyphs_size(0.5).unwrap();
    let before = arrows.clone();
    assert!(arrows.set_glyphs_size(-1.).is_none());
    assert!(arrows.set_glyphs_size(f64::NAN).is_none());
    let nan = Vec3::new(f64::NAN, 0., 0.);
    assert!(arrows.set_glyph_point(7, nan, red).is_none());
    assert!(arrows.set_glyph_vector(7, p, nan, red).is_none());
    assert!(arrows
        .set_glyph_point(7, p, Color::new(2., 0., 0.))
        .is_none());
    assert!(arrows.set_glyph_point(usize::MAX, p, red).is_none());
    assert!(
        arrows.add_property(heat).is_none(),
        "one value for two glyphs"
    );
    // Three properties: 3 + 3 + 4 + 3 numbers for each glyph.
    let most = GlyphShape::MAX_VALUES / 13;
    assert!(arrows.reserve(most + 1).is_none());
    assert_eq!(arrows, before);
    arrows.reserve(most).unwrap();
    assert_eq!(arrows.points().len(), most);
    arrows.set_draw_mode(GlyphMode::Tensor).unwrap();
    assert!(arrows.glyphs().is_none(), "no eigenvalues");
}

/// ChVisualShapeSurface: its geometry and the empty box of ChSurfaceNurbs.
#[test]
fn surface_shape() {
    let net = [
        [0., 0., 0.],
        [0., 1., 0.],
        [1., 0., 0.],
        [1., 1., 0.1],
        [2., 0., 0.],
        [2., 1., 0.2],
    ];
    let points = net.iter().map(|p| v3(p)).collect();
    let geometry = Arc::new(NurbsSurface::new([2, 1], [3, 2], points, [None, None], None).unwrap());
    let mut s = SurfaceShape::default();
    assert!(s.surface_geometry().is_none() && s.bounding_box().is_none());
    s.set_surface_geometry(Some(geometry.clone()));
    assert_eq!(s, SurfaceShape::new(geometry.clone()));
    assert!(Arc::ptr_eq(s.surface_geometry().unwrap(), &geometry));
    let b = s.bounding_box().unwrap();
    assert_eq!((b.min.x, b.max.x), (f64::MAX, -f64::MAX));
    s.properties.set_visible(false);
    s.properties.set_mutable(true);
    s.properties.set_double_faced(true);
    s.wireframe = true;
    s.set_resolution([7, 9]).unwrap();
    assert!(s.set_resolution([0, 9]).is_none());
    assert_eq!(s.resolution(), [7, 9]);
    let text = Asset::Shape(Arc::new(VisualShape::Surface(s))).to_archive(true);
    assert_eq!(text.unwrap(), text_of("surface"));
}

/// One box in two instances and one material in two places of its list stay one object.
#[test]
fn shared_objects_stay_shared() {
    let Asset::Model(shapes) = Asset::from_archive(&text_of("model"), false).unwrap() else {
        panic!()
    };
    let [a, b, c] = [0, 1, 2].map(|i| shapes[i].shape.clone().unwrap());
    assert!(Arc::ptr_eq(&a, &c) && !Arc::ptr_eq(&a, &b));
    let m = a.properties().materials();
    assert!(Arc::ptr_eq(&m[0], &m[2]) && !Arc::ptr_eq(&m[0], &m[1]));
    assert!(shapes[2].wireframe && !shapes[0].wireframe);
    assert_eq!(shapes[2].frame.position, Vec3::new(0., 0., 0.5));
    assert_eq!(a.class_name(), "ChVisualShapeBox");

    // ChVisualModelInstance: two owners of one model.
    let model = Arc::new(VisualModel::default());
    let [one, two] = [0, 1].map(|_| ModelInstance::new(model.clone()));
    assert!(Arc::ptr_eq(one.model(), two.model()));
    assert!(one.update(Frame::IDENTITY).unwrap().instances.is_empty());
    let bad = Frame {
        position: Vec3::new(f64::NAN, 0., 0.),
        ..Frame::IDENTITY
    };
    assert!(one.update(bad).is_none());
}

#[test]
fn rejections_and_limits() {
    let camera = text_of("camera");
    let read = |text: &str| Asset::from_archive(text, false);
    for (from, to) in [
        ("ChCamera\",", "ChCamara\","),
        ("\"fov\":1.25,", ""),
        ("\"fov\":1.25", "\"fov\":1e999"),
        ("\"fov\":1.25", "\"fov\":1.25,\"extra\":1"),
        ("\"_version_ChCamera\":0", "\"_version_ChCamera\":1"),
        ("true}", "1}"),
        ("}}", "}"),
    ] {
        assert!(camera.contains(from));
        assert!(read(&camera.replacen(from, to, 1)).is_none(), "{to}");
    }
    let material = text_of("material");
    for (from, to) in [
        ("\"R\":0.1", "\"R\":1.5"),
        ("\"d\":0.65", "\"d\":-0.1"),
        ("\"illum\":4", "\"illum\":11"),
        // Two scales in one material.
        ("\"x\":0.5", "\"x\":0.25"),
    ] {
        assert!(material.contains(from));
        assert!(read(&material.replacen(from, to, 1)).is_none(), "{to}");
    }
    // The number of segments of the curve, and the size of a matrix, are those of their data.
    let mut counted = 0;
    for (name, key) in [
        ("line bezier", "\"complexityU\":"),
        ("surface", "\"rows\":"),
        ("surface", "\"columns\":"),
    ] {
        let text = text_of(name);
        for (at, _) in text.match_indices(key) {
            let digit = at + key.len();
            for other in ["9", "4294967295"] {
                let bad = format!("{}{other}{}", &text[..digit], &text[digit + 1..]);
                assert!(
                    read(&text).is_some() && read(&bad).is_none(),
                    "{name} {key} {other}"
                );
            }
            counted += 1;
        }
    }
    assert!(counted >= 3, "{counted}");
    let model = text_of("model");
    let last = model.rfind("\"_reference_ID\":").unwrap() + 16;
    // An unknown object, and one of another class.
    for id in ["1000000999", "1000000003"] {
        let text = format!("{}{id}{}", &model[..last], &model[last + 10..]);
        assert!(read(&text).is_none(), "{id}");
    }
    assert!(SolidShape::new(AnyGeometry::empty("ChLineSegment").unwrap()).is_none());

    // The longest archive, 2 MiB, and one byte above.
    let at = camera.find("\"fov\"").unwrap();
    for (size, ok) in [(2 << 20, true), ((2 << 20) + 1, false)] {
        let space = " ".repeat(size - camera.len());
        let text = format!("{}{space}{}", &camera[..at], &camera[at..]);
        assert_eq!((text.len(), read(&text).is_some()), (size, ok));
    }
    // A record can leave out what C++ needs to identify objects; an archive cannot.
    let plain = camera
        .replace("\"_object_ID\":1000000001,\"_version_ChCamera\":0,", "")
        .replace("\"_version_N6chrono9ChVector3IdEE\":0,", "");
    assert!(read(&plain).is_none());
    let asset = Asset::from_record(&plain).unwrap();
    assert_eq!(asset.to_archive(true).unwrap(), camera);
}

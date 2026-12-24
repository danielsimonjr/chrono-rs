// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! postprocess::ChPovRay: POV-Ray scene, ini, asset and frame scripts as text.
//!
//! The C++ exporter reads the visual models of the physics items of a system and writes
//! files. [`PovRay`] takes the same information as plain [`Item`] records and returns the
//! file texts; the caller writes them where `base_path` says. Numbers print like
//! `std::ostream` with six significant digits ([`crate::cxx_text::stream`]); colors and
//! opacities are single precision, as `ChColor` and `ChVisualMaterial` store them.
//!
//! Identity: the C++ macros are named after object addresses (`sh_<address>`,
//! `mt_<address>`, `cm_<address>`) and the items are kept in a set ordered by address.
//! Here each shape, material and item carries a caller-chosen `id` used in its macro name,
//! and items are exported in the order given. Shapes and materials with the same id are
//! written to the asset text once, as shared C++ objects are.
//!
//! Supported shapes: spheres, ellipsoids, cylinders, boxes and triangle meshes, solid or
//! as wireframes (one cylinder per winged edge, [`PovRay::wireframe_thickness`]), as the
//! C++ class writes them. FEA visual shapes are not written; a mesh read from a model
//! file is passed as a triangle mesh.
//!
//! File names: [`PovRay::names`] ([`OutputNames`]) puts the base path (`SetBasePath`) in
//! front of each file name, as the C++ class opens its files.
//!
//! Differences from the C++ class, with the reason:
//! - The template text is copied as given. `ExportScript` reads it with `operator>>` on
//!   `char`, which drops every space and line break and repeats the last character, so the
//!   leading `//` comment of the Chrono template comments out the whole template
//!   (`ChPovRay.cpp`, the `templatefile >> m` loop). With [`PovRay::compiled_quirks`] the
//!   compiled text is produced. When the template file cannot be opened, that loop never
//!   sees the end of file and does not return.
//! - With assets embedded in every frame (`single_asset_file` false), each frame file
//!   defines the material macros its shapes call. `ExportData` clears the shape cache but
//!   not the material cache, so from the second frame on the shapes call `mt_` macros that
//!   the frame never defines (`ChPovRay.cpp`, `m_pov_shapes.clear()` in `ExportData`).
//!   With [`PovRay::compiled_quirks`] the compiled files are produced.
//! - Each shape macro holds the geometry in the shape frame, and each call places it at
//!   the frame of its instance: `object{ sh_<id>() quatRotation(<q>) translate <p> }`
//!   (a plain `sh_<id>()` for the identity frame). `ExportShapes` writes the frame of the
//!   first instance into a shared macro, so later instances of a shared shape sit at the
//!   first frame; the cylinder takes the axis of its frame but not the position; the
//!   ellipsoid puts its centre at the position and then scales it with the semiaxes, and
//!   ignores the rotation; the mesh ignores its frame (`ChPovRay.cpp`, ExportShapes). With
//!   [`PovRay::compiled_quirks`] the compiled macros and calls are produced.
//! - The picture default and the base path of a second script: see [`OutputNames`].
//! - Invalid input (non-finite numbers, a mesh face that indexes past its vertices) gives
//!   `None` with the exporter unchanged.
use crate::{
    chrono_postprocess::{valid_name, OutputNames, PostProcess},
    color::Color,
    cxx_text::{general, stream},
    math::{Frame, Quat, Vec3},
    surface::edge_faces,
};
use std::{collections::BTreeSet, fmt::Write};

/// How contacts are drawn (`ChPovRay::ContactSymbol`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactSymbol {
    VectorScaleLength,
    VectorScaleRadius,
    VectorNoScale,
    SphereScaleRadius,
    SphereNoScale,
}

/// A camera attached to an item (`ChCamera`), in the item frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    pub location: Vec3,
    pub aim: Vec3,
    pub up: Vec3,
    /// Field of view, degrees.
    pub angle: f64,
    pub orthographic: bool,
}

/// A visual material (`ChVisualMaterial`): diffuse color, opacity and an optional
/// diffuse texture file. The path is written as given; the C++ class makes it absolute
/// with `std::filesystem::absolute`.
#[derive(Clone, Debug, PartialEq)]
pub struct Material {
    pub id: u64,
    pub diffuse: Color,
    pub opacity: f32,
    pub texture: String,
}

/// Triangle mesh data (`ChTriangleMeshConnected`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mesh {
    pub vertices: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub uv: Vec<[f64; 2]>,
    /// One color per vertex, or none.
    pub colors: Vec<Color>,
    pub faces: Vec<[i32; 3]>,
    pub normal_faces: Vec<[i32; 3]>,
    pub uv_faces: Vec<[i32; 3]>,
    /// `ChVisualShapeTriangleMesh::IsWireframe`: the edges are drawn as cylinders.
    pub wireframe: bool,
}

/// Geometry of a visual shape.
#[derive(Clone, Debug, PartialEq)]
pub enum Geometry {
    Sphere {
        radius: f64,
    },
    Ellipsoid {
        semiaxes: Vec3,
    },
    /// Height along the Z axis of the shape frame.
    Cylinder {
        radius: f64,
        height: f64,
    },
    Box {
        half_lengths: Vec3,
    },
    Mesh(Box<Mesh>),
    /// A shape that the exporter skips.
    Other,
}

/// A shape instance of a visual model: geometry, frame in the item and materials.
#[derive(Clone, Debug, PartialEq)]
pub struct Shape {
    pub id: u64,
    pub geometry: Geometry,
    pub frame: Frame,
    pub materials: Vec<Material>,
}

/// What an item is, with the state that the frame data needs.
#[derive(Clone, Debug, PartialEq)]
pub enum ItemKind {
    /// A `ChBody`: reference frame and centre of mass frame, absolute.
    Body { reference: Frame, com: Frame },
    /// A `ChParticleCloud`: the absolute frame of every particle.
    Particles(Vec<Frame>),
    /// A `ChLinkMateGeneric`: the absolute frames of both ends, when both bodies exist.
    LinkMate(Option<(Frame, Frame)>),
    /// An FEA mesh (`fea::ChMesh`): its shapes are listed at the origin.
    FeaMesh,
    /// Any other physics item: its shapes are exported but it has no frame data.
    Other,
}

/// A physics item in the render list.
#[derive(Clone, Debug, PartialEq)]
pub struct Item {
    pub id: u64,
    pub kind: ItemKind,
    /// False when the item has no visual model.
    pub visual: bool,
    pub shapes: Vec<Shape>,
    /// Number of FEA visual shapes; they count for the union but are not written.
    pub fea_shapes: usize,
    pub cameras: Vec<Camera>,
    /// Custom POV commands (`SetCustomCommands`).
    pub commands: Option<String>,
}

/// A contact reported by the contact container: point on A, contact plane (columns:
/// normal and two tangents) and reaction force in the plane frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Contact {
    pub point: Vec3,
    pub plane: [[f64; 3]; 3],
    pub force: Vec3,
}

/// Files written by `ExportScript`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ScriptFiles {
    /// Path of the main script ([`OutputNames::file_name`] of the script name); the ini
    /// and asset files add `.ini` and `.assets`.
    pub path: String,
    /// `<script>`, the main POV script.
    pub script: String,
    /// `<script>.ini`.
    pub ini: String,
    /// `<script>.assets`, header and assets.
    pub assets: String,
}

/// Files written by `ExportData` for one frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FrameFiles {
    /// Path of the frame files without the extension ([`OutputNames::file_name`] of `name`).
    pub path: String,
    /// `out_path/out_data_filename` followed by the frame number in five digits.
    pub name: String,
    pub pov: String,
    pub dat: String,
    /// `<name>.contacts` when contacts are shown.
    pub contacts: Option<String>,
    /// Text appended to the asset file (single asset file mode).
    pub assets_append: String,
}

/// ChPovRay settings and the cache of exported shapes and materials.
#[derive(Clone, Debug, PartialEq)]
pub struct PovRay {
    /// The base path, the script, picture and data names and the frame number
    /// (`SetBasePath`, `SetOutputScriptFile`, `SetPictureFilebase`,
    /// `SetOutputDataFilebase`, `SetFramenumber`); the script defaults to
    /// `render_frames.pov`. Its `compiled_quirks` follows [`PovRay::compiled_quirks`] in
    /// each export.
    pub names: OutputNames,
    /// Template text, or `None` for no template. The C++ default reads
    /// `POVRay_chrono_template.pov` from the data directory.
    pub template: Option<String>,
    /// Reproduce the compiled template reading, material cache and shape frames (see the
    /// module notes).
    pub compiled_quirks: bool,
    pub camera: Camera,
    pub light_location: Vec3,
    pub light_color: Color,
    pub light_shadows: bool,
    pub background: Color,
    pub ambient_light: Color,
    pub antialias: bool,
    pub antialias_depth: u32,
    pub antialias_threshold: f64,
    pub picture_width: u32,
    pub picture_height: u32,
    /// Show, size.
    pub cogs: (bool, f64),
    pub frames: (bool, f64),
    pub links: (bool, f64),
    pub contacts_show: bool,
    pub contacts_mode: ContactSymbol,
    pub contacts_scale: f64,
    pub contacts_width: f64,
    pub contacts_max_size: f64,
    pub contacts_colormap: bool,
    pub contacts_colormap_start: f64,
    pub contacts_colormap_end: f64,
    /// `SetWireframeThickness`: diameter of the edge cylinders of a wireframe mesh.
    pub wireframe_thickness: f64,
    pub custom_script: String,
    pub custom_data: String,
    pub single_asset_file: bool,
    /// The scene of [`PostProcess::set_system`].
    pub scene: Scene,
    shapes: BTreeSet<u64>,
    materials: BTreeSet<u64>,
    camera_found: bool,
}

impl Default for PovRay {
    /// The C++ constructor defaults, without the template.
    fn default() -> Self {
        Self {
            names: OutputNames::new("render_frames.pov"),
            template: None,
            compiled_quirks: false,
            camera: Camera {
                location: Vec3::new(0., 1.5, -2.),
                aim: Vec3::new(0., 0., 0.),
                up: Vec3::new(0., 1., 0.),
                angle: 30.,
                orthographic: false,
            },
            light_location: Vec3::new(2., 3., -1.),
            light_color: Color::new(1., 1., 1.),
            light_shadows: true,
            background: Color::new(1., 1., 1.),
            ambient_light: Color::new(2., 2., 2.),
            antialias: false,
            antialias_depth: 2,
            antialias_threshold: 0.1,
            picture_width: 800,
            picture_height: 600,
            cogs: (false, 0.04),
            frames: (false, 0.05),
            links: (false, 0.04),
            contacts_show: false,
            contacts_mode: ContactSymbol::VectorScaleLength,
            contacts_scale: 0.01,
            contacts_width: 0.001,
            contacts_max_size: 0.1,
            contacts_colormap: true,
            contacts_colormap_start: 0.,
            contacts_colormap_end: 10.,
            wireframe_thickness: 0.001,
            custom_script: String::new(),
            custom_data: String::new(),
            single_asset_file: true,
            scene: Scene::default(),
            shapes: BTreeSet::new(),
            materials: BTreeSet::new(),
            camera_found: false,
        }
    }
}

/// The state that the exporter reads through [`PostProcess`]: the items and the contacts
/// of the system.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Scene {
    pub items: Vec<Item>,
    pub contacts: Vec<Contact>,
}

/// ChPovRay as a ChPostProcessBase: [`PostProcess::set_system`] keeps the scene that the
/// exports read.
impl PostProcess for PovRay {
    type System = Scene;
    type Script = ScriptFiles;
    type Data = FrameFiles;

    fn set_system(&mut self, system: Scene) {
        self.scene = system;
    }

    fn system(&self) -> &Scene {
        &self.scene
    }

    /// `ExportScript(filename)`: sets the script name, as the C++ class does, and exports.
    fn export_script(&mut self, filename: &str) -> Option<ScriptFiles> {
        if !valid_name(filename) || !self.scene.items.iter().all(valid_item) {
            return None;
        }
        let previous = std::mem::replace(&mut self.names.script, filename.into());
        let items = std::mem::take(&mut self.scene.items);
        let files = PovRay::export_script(self, &items);
        self.scene.items = items;
        if files.is_none() {
            self.names.script = previous;
        }
        files
    }

    fn export_data(&mut self, filename: &str) -> Option<FrameFiles> {
        let scene = std::mem::take(&mut self.scene);
        let files = self.export_data_named(&scene.items, &scene.contacts, filename);
        self.scene = scene;
        files
    }
}

/// `ChVector3::Length`: `sqrt(x² + y² + z²)`.
fn length(v: Vec3) -> f64 {
    (v.x * v.x + v.y * v.y + v.z * v.z).sqrt()
}

fn v3(v: Vec3) -> String {
    format!("{},{},{}", stream(v.x), stream(v.y), stream(v.z))
}

fn q4(q: Quat) -> String {
    format!(
        "{},{},{},{}",
        stream(q.w),
        stream(q.x),
        stream(q.y),
        stream(q.z)
    )
}

fn rgb(c: Color) -> String {
    let f = |x: f32| stream(f64::from(x));
    format!("{},{},{}", f(c.r), f(c.g), f(c.b))
}

fn finite_frame(f: &Frame) -> bool {
    f.position.is_finite()
        && [f.rotation.w, f.rotation.x, f.rotation.y, f.rotation.z]
            .iter()
            .all(|x| x.is_finite())
}

fn valid_item(item: &Item) -> bool {
    let frames_ok = match &item.kind {
        ItemKind::Body { reference, com } => finite_frame(reference) && finite_frame(com),
        ItemKind::Particles(p) => p.iter().all(finite_frame),
        ItemKind::LinkMate(Some((a, b))) => finite_frame(a) && finite_frame(b),
        _ => true,
    };
    let shapes_ok = item.shapes.iter().all(|s| {
        finite_frame(&s.frame)
            && match &s.geometry {
                Geometry::Sphere { radius } => radius.is_finite(),
                Geometry::Ellipsoid { semiaxes } => semiaxes.is_finite(),
                Geometry::Cylinder { radius, height } => {
                    radius.is_finite() && height.is_finite() && s.frame.rotation_matrix().is_some()
                }
                Geometry::Box { half_lengths } => half_lengths.is_finite(),
                Geometry::Mesh(m) => {
                    let n = m.vertices.len() as i64;
                    m.vertices.iter().chain(&m.normals).all(|v| v.is_finite())
                        && m.uv.iter().flatten().all(|x| x.is_finite())
                        && m.faces
                            .iter()
                            .flatten()
                            .all(|&i| (0..n).contains(&i64::from(i)))
                }
                Geometry::Other => true,
            }
    });
    let cameras_ok = item.cameras.iter().all(|c| {
        c.location.is_finite() && c.aim.is_finite() && c.up.is_finite() && c.angle.is_finite()
    });
    frames_ok && shapes_ok && cameras_ok
}

/// `#declare` value of a flag, as `(int)bool` prints.
fn flag(b: bool) -> u8 {
    u8::from(b)
}

impl PovRay {
    fn camera_block(&self, out: &mut String, camera: &Camera) {
        out.push_str("camera { \n");
        if camera.orthographic {
            let d = length(camera.location - camera.aim);
            let a = stream(camera.angle);
            let _ = writeln!(out, " orthographic ");
            let _ = writeln!(
                out,
                " right x * {} * tan ((( {a} *0.5)/180)*3.14) ",
                stream(d)
            );
            let _ = writeln!(
                out,
                " up y * image_height/image_width * {} * tan ((({a}*0.5)/180)*3.14) ",
                stream(d)
            );
            let dir = (camera.aim - camera.location) * 0.00001;
            let _ = writeln!(out, " direction <{}> ", v3(dir));
        } else {
            out.push_str(" right -x*image_width/image_height \n");
            let _ = writeln!(out, " angle {} ", stream(camera.angle));
        }
        let _ = write!(
            out,
            " location <{}>\n look_at <{}>\n sky <{}> \n}}\n\n\n",
            v3(camera.location),
            v3(camera.aim),
            v3(camera.up)
        );
    }

    fn template_text(&self) -> String {
        let Some(text) = &self.template else {
            return String::new();
        };
        if !self.compiled_quirks {
            return text.clone();
        }
        let mut out: String = text.chars().filter(|c| !c.is_ascii_whitespace()).collect();
        if let Some(last) = out.chars().last() {
            out.push(last);
        }
        out
    }

    /// `ExportScript`: the main script, the ini file and the asset file with the shapes
    /// of the items. Clears the cache of exported shapes and materials first.
    pub fn export_script(&mut self, items: &[Item]) -> Option<ScriptFiles> {
        if !items.iter().all(valid_item) {
            return None;
        }
        self.shapes.clear();
        self.materials.clear();
        self.names.compiled_quirks = self.compiled_quirks;
        self.names.begin_script();
        let name = &self.names.script;
        let assets_name = format!("{name}.assets");
        let mut files = ScriptFiles {
            path: self.names.file_name(name),
            assets: format!(
                "// File containing meshes and objects for rendering POV scenes.\n// This file is automatically included by {name}.pov , \n// and you should not modify it.\n\n"
            ),
            ..ScriptFiles::default()
        };
        let ini = &mut files.ini;
        ini.push_str("; Script for rendering an animation with POV-Ray. \n; Generated automatically by Chrono.\n\nVersion=3.7\n");
        let _ = writeln!(
            ini,
            "Antialias={}",
            if self.antialias { "On" } else { "Off" }
        );
        let _ = writeln!(
            ini,
            "Antialias_Threshold={}",
            stream(self.antialias_threshold)
        );
        let _ = writeln!(ini, "Antialias_Depth={}", self.antialias_depth);
        let _ = writeln!(ini, "Height={}", self.picture_height);
        let _ = writeln!(ini, "Width ={}", self.picture_width);
        let _ = writeln!(ini, "Input_File_Name=\"{name}\"");
        let _ = writeln!(ini, "Output_File_Name=\"{}\"", self.names.picture_path());
        ini.push_str("Initial_Frame=0000\nFinal_Frame=0999\nInitial_Clock=0\nFinal_Clock=1\nPause_when_Done=Off\n\n");

        let mut s = self.template_text();
        let _ = write!(
            s,
            "global_settings {{\n ambient_light rgb<{}>\n assumed_gamma 1.0\n}}\n\n\nbackground {{\n rgb <{}> \n}}\n\n\n",
            rgb(self.ambient_light),
            rgb(self.background)
        );
        self.camera_block(&mut s, &self.camera.clone());
        let _ = write!(
            s,
            "light_source {{\n <{}>\n color rgb<{}> \n",
            v3(self.light_location),
            rgb(self.light_color)
        );
        if !self.light_shadows {
            s.push_str(" shadowless \n");
        }
        s.push_str("}\n\n\n");
        if !self.custom_script.is_empty() {
            let _ = write!(
                s,
                "// Custom user-added script:\n\n{}\n\n",
                self.custom_script
            );
        }
        let data = format!("{}/{}", self.names.out_path, self.names.data);
        let _ = write!(
            s,
            "// Include shape assets (triangle meshes):\n\n#include \"{assets_name}\"\n\n// Include POV code to for the n.th scene file:\n\n#declare scene_file = concat(\"{data}\", str(frame_number,-5,0), \".pov\") \n#include scene_file\n\n"
        );
        if self.contacts_show {
            s.push_str("// Load contacts and create objects to show them:\n\n");
            let _ = writeln!(
                s,
                "#declare contacts_scale={};",
                stream(self.contacts_scale)
            );
            let _ = writeln!(
                s,
                "#declare contacts_width={};",
                stream(self.contacts_width)
            );
            let _ = writeln!(
                s,
                "#declare contacts_maxsize={};",
                stream(self.contacts_max_size)
            );
            let _ = writeln!(
                s,
                "#declare contacts_do_colormap={};",
                flag(self.contacts_colormap)
            );
            let _ = writeln!(
                s,
                "#declare contacts_colormap_startscale={};",
                stream(self.contacts_colormap_start)
            );
            let _ = writeln!(
                s,
                "#declare contacts_colormap_endscale={};",
                stream(self.contacts_colormap_end)
            );
            s.push_str("#declare contacts_defaultcolor= rgb<0.0,0.9,0.2>; \n");
            let mode = match self.contacts_mode {
                ContactSymbol::VectorScaleLength => Some((1, 0, 1)),
                ContactSymbol::VectorScaleRadius => Some((2, 0, 1)),
                ContactSymbol::VectorNoScale => Some((0, 0, 1)),
                ContactSymbol::SphereScaleRadius => Some((1, 1, 0)),
                ContactSymbol::SphereNoScale => None,
            };
            if let Some((m, spheres, cylinders)) = mode {
                let _ = write!(
                    s,
                    "#declare contacts_scale_mode={m};\n#declare draw_contacts_asspheres ={spheres};\n#declare draw_contacts_ascylinders ={cylinders};\n"
                );
            }
            s.push('\n');
            let _ = write!(
                s,
                "#declare contacts_file = concat(\"{data}\", str(frame_number,-5,0), \".contacts\") \n#fopen MyContactsFile contacts_file read \n"
            );
            s.push_str(" \n\t\t\tunion{\n\t\t\t\t#read (MyContactsFile, apx, apy, apz, anx, any, anz,  afx, afy, afz ) \n\t\t\t\t#while (defined(MyContactsFile)) \n\t\t\t\t\t#read (MyContactsFile, apx, apy, apz, anx, any, anz,  afx, afy, afz ) \n\t\t\t\t\tmake_contact(apx, apy, apz, anx, any, anz,  afx, afy, afz) \n\t\t\t\t#end  \n\t\t\t} \n");
        }
        files.script = s;
        if self.single_asset_file {
            let mut assets = std::mem::take(&mut files.assets);
            self.export_assets(&mut assets, items);
            files.assets = assets;
        }
        Some(files)
    }

    fn export_assets(&mut self, out: &mut String, items: &[Item]) {
        for item in items {
            self.export_shapes(out, item);
        }
    }

    fn export_materials(&mut self, out: &mut String, materials: &[Material]) {
        for m in materials {
            if !self.materials.insert(m.id) {
                continue;
            }
            let _ = writeln!(out, "#macro mt_{}()", m.id);
            if m.texture.is_empty() {
                let t = stream(f64::from(1. - m.opacity));
                let _ = writeln!(out, "pigment {{color rgbt <{},{t}> }}", rgb(m.diffuse));
            } else {
                let ext = m.texture.rsplit_once('.').map_or("", |(_, e)| e);
                let ext = if ext.contains('/') { "" } else { ext };
                let ext = if ext == "jpg" { "jpeg" } else { ext };
                let _ = writeln!(
                    out,
                    "texture {{ uv_mapping pigment {{ image_map {{{ext} \"{}\" }}}}}}",
                    m.texture
                );
            }
            out.push_str("#end \n");
        }
    }

    fn export_shapes(&mut self, out: &mut String, item: &Item) {
        if !item.visual {
            return;
        }
        for shape in &item.shapes {
            self.export_materials(out, &shape.materials);
        }
        let apply = |out: &mut String, materials: &[Material]| {
            for m in materials {
                let _ = writeln!(out, "mt_{}()", m.id);
            }
        };
        for shape in &item.shapes {
            if !self.shapes.insert(shape.id) {
                continue;
            }
            // By default the macro holds the geometry in the shape frame and each call
            // places it (`export_obj_data`). The C++ macros take parts of the frame of
            // the first instance.
            let quirks = self.compiled_quirks;
            let pos = if quirks {
                shape.frame.position
            } else {
                Vec3::default()
            };
            let head = |out: &mut String| {
                let _ = writeln!(out, "#macro sh_{}()", shape.id);
            };
            match &shape.geometry {
                Geometry::Mesh(m) if m.wireframe => {
                    // `ComputeWingedEdges(edges, true)`: every edge once, in index order.
                    head(out);
                    let faces: Vec<[usize; 3]> =
                        m.faces.iter().map(|f| f.map(|i| i as usize)).collect();
                    let colored = m.colors.len() == m.vertices.len();
                    let radius = stream(self.wireframe_thickness * 0.5);
                    for [a, b] in edge_faces(&faces).into_keys() {
                        let (va, vb) = (v3(m.vertices[a]), v3(m.vertices[b]));
                        let _ = write!(out, " cylinder {{<{va}>,<{vb}>,{radius}\n no_shadow ");
                        if colored {
                            let _ = write!(
                                out,
                                "finish{{ ambient rgb<{}> diffuse 0}}",
                                rgb(m.colors[a])
                            );
                        }
                        out.push_str("}\n");
                    }
                    out.push_str("#end \n");
                }
                Geometry::Mesh(m) => {
                    head(out);
                    let vectors = |out: &mut String, name: &str, v: &[Vec3]| {
                        let _ = writeln!(out, " {name} {{\n{},", v.len());
                        for p in v {
                            let _ = writeln!(out, "  <{}>,", v3(*p));
                        }
                        out.push_str(" }\n");
                    };
                    let indices = |out: &mut String, name: &str, f: &[[i32; 3]]| {
                        let _ = writeln!(out, " {name} {{\n{},", f.len());
                        for t in f {
                            let _ = writeln!(out, "  <{},{},{}>,", t[0], t[1], t[2]);
                        }
                        out.push_str(" }\n");
                    };
                    out.push_str("mesh2  {\n");
                    vectors(out, "vertex_vectors", &m.vertices);
                    vectors(out, "normal_vectors", &m.normals);
                    let _ = writeln!(out, " uv_vectors {{\n{},", m.uv.len());
                    for uv in &m.uv {
                        let _ = writeln!(out, "  <{},{}>,", stream(uv[0]), stream(uv[1]));
                    }
                    out.push_str(" }\n");
                    let colored = m.colors.len() == m.vertices.len();
                    if colored {
                        let _ = writeln!(out, " texture_list {{\n{},", m.colors.len());
                        for c in &m.colors {
                            let _ = writeln!(out, " texture{{pigment{{rgb <{}>}}}},", rgb(*c));
                        }
                        out.push_str(" }\n");
                    }
                    let _ = writeln!(out, " face_indices {{\n{},", m.faces.len());
                    for t in &m.faces {
                        let _ = write!(out, "  <{},{},{}>", t[0], t[1], t[2]);
                        if colored {
                            let _ = write!(out, "{},{},{}", t[0], t[1], t[2]);
                        }
                        out.push_str(",\n");
                    }
                    out.push_str(" }\n");
                    if !m.normal_faces.is_empty() {
                        indices(out, "normal_indices", &m.normal_faces);
                    }
                    if m.uv_faces.len() != m.faces.len() && !m.uv_faces.is_empty() {
                        indices(out, "uv_indices", &m.uv_faces);
                    }
                    apply(out, &shape.materials);
                    out.push_str("}\n#end \n");
                }
                Geometry::Sphere { radius } => {
                    head(out);
                    let _ = writeln!(out, "sphere  {{\n <{}>\n {}", v3(pos), stream(*radius));
                    apply(out, &shape.materials);
                    out.push_str("}\n#end \n");
                }
                Geometry::Ellipsoid { semiaxes } => {
                    head(out);
                    let _ = writeln!(
                        out,
                        "sphere  {{\n <{}>\n 1\n scale <{}>",
                        v3(pos),
                        v3(*semiaxes)
                    );
                    apply(out, &shape.materials);
                    out.push_str("}\n#end \n");
                }
                Geometry::Cylinder { radius, height } => {
                    head(out);
                    // As compiled: the axis of the shape frame, without its position.
                    let axis = if quirks {
                        shape.frame.rotation_matrix().map(|m| m.columns()[2])
                    } else {
                        None
                    };
                    let h = height / 2.;
                    let end = |s: f64| match axis {
                        Some(a) => v3(Vec3::new(s * h * a.x, s * h * a.y, s * h * a.z)),
                        None => v3(Vec3::new(0., 0., s * h)),
                    };
                    let _ = writeln!(
                        out,
                        "cylinder  {{\n <{}>,\n <{}>,\n {}",
                        end(-1.),
                        end(1.),
                        stream(*radius)
                    );
                    apply(out, &shape.materials);
                    out.push_str("}\n#end \n");
                }
                Geometry::Box { half_lengths } => {
                    head(out);
                    let _ = writeln!(
                        out,
                        "box  {{\n <{}>\n <{}>",
                        v3(-*half_lengths),
                        v3(*half_lengths)
                    );
                    if quirks {
                        let _ = writeln!(
                            out,
                            " quatRotation(<{}>) \n translate  <{}> ",
                            q4(shape.frame.rotation),
                            v3(pos)
                        );
                    }
                    apply(out, &shape.materials);
                    out.push_str("}\n#end \n");
                }
                Geometry::Other => {}
            }
        }
        if let Some(commands) = &item.commands {
            let _ = write!(out, "#macro cm_{}()\n{commands}\n#end \n", item.id);
        }
    }

    fn export_obj_data(&mut self, out: &mut String, item: &Item, parent: Option<Frame>) {
        let commands = usize::from(item.commands.is_some());
        let csys = usize::from(parent.is_some());
        let shapes = if item.visual { item.shapes.len() } else { 0 };
        let union = shapes + item.fea_shapes + item.cameras.len() + commands + csys > 1;
        if union {
            out.push_str("union{\n");
        }
        for shape in item.shapes.iter().filter(|s| s.geometry != Geometry::Other) {
            if self.compiled_quirks || is_identity(&shape.frame) {
                let _ = writeln!(out, "sh_{}()", shape.id);
            } else {
                let f = &shape.frame;
                let _ = writeln!(
                    out,
                    "object{{ sh_{}() quatRotation(<{}>) translate  <{}> }}",
                    shape.id,
                    q4(f.rotation),
                    v3(f.position)
                );
            }
        }
        if let Some(c) = item.cameras.last() {
            // `point >> frame`: the rotation matrix times the point, plus the position.
            let frame = parent.and_then(|f| Some((f, f.rotation_matrix()?)));
            let to_parent = |p: Vec3| match frame {
                Some((f, m)) => m * p + f.position,
                None => p,
            };
            // The up vector is a direction: it turns with the frame. ChPovRay.cpp:688 transforms it as a point, which
            // adds the frame position; compiled_quirks keeps that.
            let up = match frame {
                Some((_, m)) if !self.compiled_quirks => m * c.up,
                _ => to_parent(c.up),
            };
            self.camera_found = true;
            self.camera = Camera {
                location: to_parent(c.location),
                aim: to_parent(c.aim),
                up,
                angle: c.angle,
                orthographic: c.orthographic,
            };
        }
        if commands > 0 {
            let _ = writeln!(out, "cm_{}()", item.id);
        }
        if let Some(f) = parent {
            let _ = writeln!(
                out,
                " quatRotation(<{}>) \n translate  <{}> ",
                q4(f.rotation),
                v3(f.position)
            );
        }
        if union {
            out.push_str("}\n");
        }
    }

    /// `ExportData`: the frame script, the particle data, the contacts and the assets
    /// added since the last export. Advances the frame number.
    pub fn export_data(&mut self, items: &[Item], contacts: &[Contact]) -> Option<FrameFiles> {
        let name = self.names.frame_name();
        self.export_data_named(items, contacts, &name)
    }

    /// `ExportData(filename)`: as [`Self::export_data`], with the files named `name`
    /// (without the extensions) in place of the numbered name. Rejects a name with a line
    /// break or a NUL character. Advances the frame number too, as the C++ class does.
    pub fn export_data_named(
        &mut self,
        items: &[Item],
        contacts: &[Contact],
        name: &str,
    ) -> Option<FrameFiles> {
        let contacts_ok = contacts.iter().all(|c| {
            c.point.is_finite()
                && c.force.is_finite()
                && c.plane.iter().flatten().all(|x| x.is_finite())
        });
        if !items.iter().all(valid_item) || !contacts_ok || !valid_name(name) {
            return None;
        }
        self.names.compiled_quirks = self.compiled_quirks;
        let mut files = FrameFiles {
            path: self.names.file_name(name),
            name: name.into(),
            ..FrameFiles::default()
        };
        if self.single_asset_file {
            let mut assets = String::new();
            self.export_assets(&mut assets, items);
            files.assets_append = assets;
        }
        let mut pov = String::new();
        self.camera_found = false;
        if !self.single_asset_file {
            self.shapes.clear();
            if !self.compiled_quirks {
                self.materials.clear();
            }
            self.export_assets(&mut pov, items);
        }
        if !self.custom_data.is_empty() {
            let _ = write!(
                pov,
                "// Custom user-added script:\n\n{}\n\n",
                self.custom_data
            );
        }
        let _ = write!(
            pov,
            "#declare dat_file = \"{name}.dat\"\n#fopen MyDatFile dat_file read\n\n"
        );
        for item in items.iter().filter(|i| i.visual) {
            match &item.kind {
                ItemKind::Body { reference, com } => {
                    self.export_obj_data(
                        &mut pov,
                        item,
                        (!is_identity(reference)).then_some(*reference),
                    );
                    if self.cogs.0 {
                        let _ = writeln!(
                            pov,
                            "sh_csysCOG({},{},{})",
                            v3(com.position),
                            q4(com.rotation),
                            stream(self.cogs.1)
                        );
                    }
                    if self.frames.0 {
                        let _ = writeln!(
                            pov,
                            "sh_csysFRM({},{},{})",
                            v3(reference.position),
                            q4(reference.rotation),
                            stream(self.frames.1)
                        );
                    }
                }
                ItemKind::Particles(particles) => {
                    let _ = write!(
                        pov,
                        " \n#declare Index = 0; \n#while(Index < {}) \n  #read (MyDatFile, apx, apy, apz, aq0, aq1, aq2, aq3) \n  object{{\n",
                        particles.len()
                    );
                    self.export_obj_data(&mut pov, item, None);
                    pov.push_str("  quatRotation(<aq0,aq1,aq2,aq3>)\n  translate(<apx,apy,apz>)\n  }\n  #declare Index = Index + 1; \n#end \n \n");
                    for p in particles {
                        let f = |x: f64| stream(x) + ", ";
                        let q = p.rotation;
                        let _ = writeln!(
                            files.dat,
                            "{}{}{}{}{}{}{}",
                            f(p.position.x),
                            f(p.position.y),
                            f(p.position.z),
                            f(q.w),
                            f(q.x),
                            f(q.y),
                            f(q.z)
                        );
                    }
                }
                ItemKind::FeaMesh => self.export_obj_data(&mut pov, item, None),
                ItemKind::LinkMate(Some((a, b))) if self.links.0 => {
                    for (frame, size) in [(a, self.links.1 * 0.7), (b, self.links.1)] {
                        let _ = writeln!(
                            pov,
                            "sh_csysFRM({},{},{})",
                            v3(frame.position),
                            q4(frame.rotation),
                            stream(size)
                        );
                    }
                }
                _ => {}
            }
        }
        if self.contacts_show {
            let mut text = String::new();
            for c in contacts {
                if c.force.x.abs() > 1e-8 || c.force.y.abs() > 1e-8 || c.force.z.abs() > 1e-8 {
                    let m = &c.plane;
                    let f = c.force;
                    let row = |i: usize| m[i][0] * f.x + m[i][1] * f.y + m[i][2] * f.z;
                    let values = [
                        c.point.x,
                        c.point.y,
                        c.point.z,
                        m[0][0],
                        m[1][0],
                        m[2][0],
                        row(0),
                        row(1),
                        row(2),
                    ];
                    for v in values {
                        let _ = write!(text, "{}, ", stream(v));
                    }
                    text.push('\n');
                }
            }
            files.contacts = Some(text);
        }
        if self.camera_found {
            let camera = self.camera;
            self.camera_block(&mut pov, &camera);
        }
        pov.push_str("\n\n#fclose MyDatFile \n");
        files.pov = pov;
        self.names.frame_number += 1;
        Some(files)
    }
}

fn is_identity(f: &Frame) -> bool {
    f.position == Vec3::default()
        && [f.rotation.w, f.rotation.x, f.rotation.y, f.rotation.z] == [1., 0., 0., 0.]
}

/// Most lines of a ChPovRay program.
pub const MAX_PROGRAM_LINES: usize = 1_000_000;
/// Most bytes of a ChPovRay program: about 180 bytes of item records per 17-byte line.
pub const MAX_PROGRAM_BYTES: usize = 4 << 20;
/// Most bytes of the files that one ChPovRay program writes, material copies included.
pub const MAX_OUTPUT_BYTES: usize = 24 << 20;

fn frame_size(f: &FrameFiles) -> usize {
    f.pov.len() + f.dat.len() + f.contacts.as_ref().map_or(0, String::len)
}

fn unescape(text: &str) -> String {
    text.replace("\\n", "\n").replace("\\t", "\t")
}

/// The inverse of [`unescape`] for the `get` section.
fn escape(text: &str) -> String {
    text.replace('\n', "\\n").replace('\t', "\\t")
}

/// Run a ChPovRay program and return the files as one text: each file starts with a
/// line `// file: <name>`. The script, ini and final asset file come first, then the
/// frame files in order. One instruction per line, fields separated by commas, text
/// fields with `\n` for a line break:
/// `set,camera,location,aim,angle,ortho`, `set,light,location,r,g,b,shadows`,
/// `set,background|ambient,r,g,b`, `set,picture,width,height`,
/// `set,antialias,on,depth,threshold`, `set,cogs|frames|links,show,size`,
/// `set,contacts,show,mode(0-4),scale,width,max,colormap,start,end`,
/// `set,script_text|data_text|template,text`, `set,single,0|1`, `set,quirks,0|1`,
/// `set,base_path|script_file|picture_file|data_file,name`, `set,wireframe,thickness`,
/// `set,frame,number`; `get` appends a section `// get` after the files with the base
/// path, the file names, the wireframe thickness (17 digits), the custom texts and the
/// frame number, one `key,value` line each;
/// `items` clears the items and contacts; `item,id,kind,visual,fea_shapes,values` with
/// kind `body` (reference and COM frames, 7 values each), `particles` (count, then 7
/// values each), `link` (0, or 1 and two frames), `fea` or `other`;
/// `material,id,r,g,b,opacity,texture`; `shape,id,kind,frame(7),material ids separated
/// by spaces,values` with kind `sphere` (r), `ellipsoid` (3), `cylinder` (r, h), `box` (3),
/// `mesh`, `wiremesh` (a wireframe mesh) or `other`; mesh rows `vertex|normal|color,x,y,z`, `uv,u,v`,
/// `face|nface|uvface,a,b,c`; `camera,location,aim,up,angle,ortho` and `commands,text`
/// for the last item; `contact,point,plane(9, row by row),force`; `script` and `data`.
/// Returns `None` for a malformed line, more than [`MAX_PROGRAM_BYTES`] bytes or
/// [`MAX_PROGRAM_LINES`] lines, or files
/// longer than [`MAX_OUTPUT_BYTES`] in total.
pub fn povray_from_program(program: &str) -> Option<String> {
    use std::collections::BTreeMap;
    if program.len() > MAX_PROGRAM_BYTES || program.lines().nth(MAX_PROGRAM_LINES).is_some() {
        return None;
    }
    fn nums(fields: &[&str]) -> Option<Vec<f64>> {
        fields.iter().map(|s| s.parse().ok()).collect()
    }
    fn v(a: &[f64]) -> Vec3 {
        Vec3::new(a[0], a[1], a[2])
    }
    fn frame(a: &[f64]) -> Frame {
        Frame {
            position: v(a),
            rotation: Quat::new(a[3], a[4], a[5], a[6]),
        }
    }
    fn color(a: &[f64]) -> Color {
        Color::new(a[0] as f32, a[1] as f32, a[2] as f32)
    }
    let flag = |s: &str| match s {
        "0" => Some(false),
        "1" => Some(true),
        _ => None,
    };
    let mut pov = PovRay::default();
    let mut items: Vec<Item> = Vec::new();
    let mut contacts = Vec::new();
    let mut materials: BTreeMap<u64, Material> = BTreeMap::new();
    let mut script = ScriptFiles::default();
    let mut frames = Vec::new();
    let mut settings = String::new();
    // Each `data` line writes every item again: bound the text of all files.
    let mut size = 0_usize;
    for line in program.lines() {
        if size > MAX_OUTPUT_BYTES {
            return None;
        }
        let f: Vec<&str> = line.split(',').collect();
        match f.as_slice() {
            ["set", "camera", rest @ ..] if rest.len() == 8 => {
                let a = nums(&rest[..7])?;
                pov.camera.location = v(&a);
                pov.camera.aim = v(&a[3..]);
                pov.camera.angle = a[6];
                pov.camera.orthographic = flag(rest[7])?;
            }
            ["set", "light", rest @ ..] if rest.len() == 7 => {
                let a = nums(&rest[..6])?;
                pov.light_location = v(&a);
                pov.light_color = color(&a[3..]);
                pov.light_shadows = flag(rest[6])?;
            }
            ["set", "background", r, g, b] => pov.background = color(&nums(&[r, g, b])?),
            ["set", "ambient", r, g, b] => pov.ambient_light = color(&nums(&[r, g, b])?),
            ["set", "picture", w, h] => {
                pov.picture_width = w.parse().ok()?;
                pov.picture_height = h.parse().ok()?;
            }
            ["set", "antialias", on, depth, threshold] => {
                pov.antialias = flag(on)?;
                pov.antialias_depth = depth.parse().ok()?;
                pov.antialias_threshold = threshold.parse().ok()?;
            }
            ["set", which @ ("cogs" | "frames" | "links"), show, size] => {
                let value = (flag(show)?, size.parse().ok()?);
                match *which {
                    "cogs" => pov.cogs = value,
                    "frames" => pov.frames = value,
                    _ => pov.links = value,
                }
            }
            ["set", "contacts", show, mode, rest @ ..] if rest.len() == 6 => {
                pov.contacts_show = flag(show)?;
                pov.contacts_mode = [
                    ContactSymbol::VectorScaleLength,
                    ContactSymbol::VectorScaleRadius,
                    ContactSymbol::VectorNoScale,
                    ContactSymbol::SphereScaleRadius,
                    ContactSymbol::SphereNoScale,
                ]
                .get(mode.parse::<usize>().ok()?)
                .copied()?;
                let a = nums(&[rest[0], rest[1], rest[2], rest[4], rest[5]])?;
                (
                    pov.contacts_scale,
                    pov.contacts_width,
                    pov.contacts_max_size,
                ) = (a[0], a[1], a[2]);
                pov.contacts_colormap = flag(rest[3])?;
                (pov.contacts_colormap_start, pov.contacts_colormap_end) = (a[3], a[4]);
            }
            ["set", "script_text", text @ ..] => pov.custom_script = unescape(&text.join(",")),
            ["set", "data_text", text @ ..] => pov.custom_data = unescape(&text.join(",")),
            ["set", "template", text @ ..] => pov.template = Some(unescape(&text.join(","))),
            ["set", "single", on] => pov.single_asset_file = flag(on)?,
            ["set", "base_path", path @ ..] => pov.names.set_base_path(&path.join(","))?,
            ["set", which @ ("script_file" | "picture_file" | "data_file"), name @ ..] => {
                let name = name.join(",");
                if !valid_name(&name) {
                    return None;
                }
                match *which {
                    "script_file" => pov.names.script = name,
                    "picture_file" => pov.names.picture = Some(name),
                    _ => pov.names.data = name,
                }
            }
            ["set", "wireframe", thickness] => {
                let t: f64 = thickness.parse().ok()?;
                if !t.is_finite() {
                    return None;
                }
                pov.wireframe_thickness = t;
            }
            ["set", "frame", n] => pov.names.frame_number = n.parse().ok()?,
            ["get"] => {
                pov.names.compiled_quirks = pov.compiled_quirks;
                let _ = write!(
                    settings,
                    "// get\nbase_path,{}\nscript_file,{}\npicture_file,{}\ndata_file,{}\nwireframe,{}\nscript_text,{}\ndata_text,{}\nframe,{}\n",
                    pov.names.base_path(),
                    pov.names.script,
                    pov.names.picture(),
                    pov.names.data,
                    general(pov.wireframe_thickness, 17),
                    escape(&pov.custom_script),
                    escape(&pov.custom_data),
                    pov.names.frame_number
                );
                size += settings.len();
            }
            ["set", "quirks", on] => pov.compiled_quirks = flag(on)?,
            ["items"] => {
                items.clear();
                contacts.clear();
            }
            ["item", id, kind, visual, fea, rest @ ..] => {
                let a = nums(rest)?;
                let kind = match (*kind, a.len()) {
                    ("body", 14) => ItemKind::Body {
                        reference: frame(&a),
                        com: frame(&a[7..]),
                    },
                    ("particles", n)
                        if n >= 1
                            && a[0].fract() == 0.
                            && a[0] >= 0.
                            && (n - 1) / 7 == a[0] as usize
                            && (n - 1) % 7 == 0 =>
                    {
                        ItemKind::Particles(a[1..].chunks(7).map(frame).collect())
                    }
                    ("link", 1) if a[0] == 0. => ItemKind::LinkMate(None),
                    ("link", 15) if a[0] == 1. => {
                        ItemKind::LinkMate(Some((frame(&a[1..]), frame(&a[8..]))))
                    }
                    ("fea", 0) => ItemKind::FeaMesh,
                    ("other", 0) => ItemKind::Other,
                    _ => return None,
                };
                items.push(Item {
                    id: id.parse().ok()?,
                    kind,
                    visual: flag(visual)?,
                    shapes: Vec::new(),
                    fea_shapes: fea.parse().ok()?,
                    cameras: Vec::new(),
                    commands: None,
                });
            }
            ["material", id, r, g, b, opacity, texture] => {
                let id: u64 = id.parse().ok()?;
                let material = Material {
                    id,
                    diffuse: color(&nums(&[r, g, b])?),
                    opacity: opacity.parse::<f64>().ok()? as f32,
                    texture: (*texture).into(),
                };
                materials.insert(id, material);
            }
            ["shape", id, kind, rest @ ..] if rest.len() >= 8 => {
                let a = nums(&rest[..7])?;
                // Each reference copies the material, texture name included: charge the
                // copies to the file budget before making them.
                let ids: Option<Vec<u64>> = rest[7]
                    .split_ascii_whitespace()
                    .map(|m| m.parse().ok())
                    .collect();
                let ids = ids?;
                for id in &ids {
                    size += materials.get(id)?.texture.len() + 64;
                    if size > MAX_OUTPUT_BYTES {
                        return None;
                    }
                }
                let refs: Vec<Material> = ids.iter().map(|id| materials[id].clone()).collect();
                let p = nums(&rest[8..])?;
                let geometry = match (*kind, p.len()) {
                    ("sphere", 1) => Geometry::Sphere { radius: p[0] },
                    ("ellipsoid", 3) => Geometry::Ellipsoid { semiaxes: v(&p) },
                    ("cylinder", 2) => Geometry::Cylinder {
                        radius: p[0],
                        height: p[1],
                    },
                    ("box", 3) => Geometry::Box {
                        half_lengths: v(&p),
                    },
                    ("mesh", 0) => Geometry::Mesh(Box::default()),
                    ("wiremesh", 0) => Geometry::Mesh(Box::new(Mesh {
                        wireframe: true,
                        ..Mesh::default()
                    })),
                    ("other", 0) => Geometry::Other,
                    _ => return None,
                };
                items.last_mut()?.shapes.push(Shape {
                    id: id.parse().ok()?,
                    geometry,
                    frame: frame(&a),
                    materials: refs,
                });
            }
            [kind @ ("vertex" | "normal" | "color" | "uv" | "face" | "nface" | "uvface"), rest @ ..] =>
            {
                let Geometry::Mesh(m) = &mut items.last_mut()?.shapes.last_mut()?.geometry else {
                    return None;
                };
                let a = nums(rest)?;
                let index = |a: &[f64]| -> Option<[i32; 3]> {
                    let i = |x: f64| (x.fract() == 0. && x.abs() < 1e9).then_some(x as i32);
                    Some([i(a[0])?, i(a[1])?, i(a[2])?])
                };
                match (*kind, a.len()) {
                    ("vertex", 3) => m.vertices.push(v(&a)),
                    ("normal", 3) => m.normals.push(v(&a)),
                    ("color", 3) => m.colors.push(color(&a)),
                    ("uv", 2) => m.uv.push([a[0], a[1]]),
                    ("face", 3) => m.faces.push(index(&a)?),
                    ("nface", 3) => m.normal_faces.push(index(&a)?),
                    ("uvface", 3) => m.uv_faces.push(index(&a)?),
                    _ => return None,
                }
            }
            ["camera", rest @ ..] if rest.len() == 11 => {
                let a = nums(&rest[..10])?;
                items.last_mut()?.cameras.push(Camera {
                    location: v(&a),
                    aim: v(&a[3..]),
                    up: v(&a[6..]),
                    angle: a[9],
                    orthographic: flag(rest[10])?,
                });
            }
            ["commands", text @ ..] => items.last_mut()?.commands = Some(unescape(&text.join(","))),
            ["contact", rest @ ..] if rest.len() == 15 => {
                let a = nums(rest)?;
                contacts.push(Contact {
                    point: v(&a),
                    plane: [[a[3], a[4], a[5]], [a[6], a[7], a[8]], [a[9], a[10], a[11]]],
                    force: v(&a[12..]),
                });
            }
            ["script"] => {
                script = pov.export_script(&items)?;
                size = script.script.len()
                    + script.ini.len()
                    + script.assets.len()
                    + frames.iter().map(frame_size).sum::<usize>();
            }
            ["data"] => {
                let files = pov.export_data(&items, &contacts)?;
                size += frame_size(&files) + files.assets_append.len();
                script.assets.push_str(&files.assets_append);
                frames.push(files);
            }
            _ => return None,
        }
    }
    if size > MAX_OUTPUT_BYTES {
        return None;
    }
    let name = if script.path.is_empty() {
        pov.names.compiled_quirks = pov.compiled_quirks;
        pov.names.file_name(&pov.names.script)
    } else {
        script.path.clone()
    };
    let mut out = String::new();
    for (file, text) in [
        (name.clone(), &script.script),
        (format!("{name}.ini"), &script.ini),
        (format!("{name}.assets"), &script.assets),
    ] {
        let _ = write!(out, "// file: {file}\n{text}");
    }
    for f in &frames {
        let _ = write!(
            out,
            "// file: {}.pov\n{}// file: {}.dat\n{}",
            f.path, f.pov, f.path, f.dat
        );
        if let Some(c) = &f.contacts {
            let _ = write!(out, "// file: {}.contacts\n{c}", f.path);
        }
    }
    out.push_str(&settings);
    Some(out)
}

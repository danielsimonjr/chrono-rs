//! ChArchiveOutJSON text of every class of `chrono/assets` that ChArchive can write: the
//! ChVisualShape classes, ChVisualModel, ChVisualShapeFEA, ChVisualMaterial, ChTexture,
//! ChCamera and ChColormap. One document holds one pointer, as `archive << CHNVP(asset)`
//! writes it; an object that several others hold is written once and then referenced.
use super::{
    glyph_shape::{GlyphMode, GlyphShape},
    record::VisualShape,
    record::{Asset, BarrelShape, FeaGlyph, FeaShape, ShapeInstance, SolidShape, SurfaceShape},
    shape::{
        Camera, LineShape, ModelFileShape, PathShape, ShapeLine, ShapeProperties,
        TriangleMeshShape, MAX_MATERIALS,
    },
    Texture,
};
use crate::{
    color::{Color, Colormap},
    geometry::{
        archive::{Node, Reader, Writer, MAX_BYTES},
        AnyGeometry,
    },
    line_path::Piece,
    line_spline::Line,
    math::Vec3,
    mbs_yaml::utils::{COLORMAPS, FEA_DATA_TYPES, FEA_GLYPH_TYPES},
    nurbs_surface::NurbsSurface,
    rays::{Material, TextureMap},
    render::fea::DataType,
    surface::{property_archive, ConnectedAsset},
};
use std::sync::Arc;

const SHAPE: &str = "N6chrono13ChVisualShapeE";
const INSTANCE: &str = "N6chrono21ChVisualShapeInstanceE";
const TEXTURE: &str = "ChTexture";
const MATERIAL: &str = "ChVisualMaterial";

/// The classes of [Asset::default_of], by their names in an archive.
pub const ASSET_CLASSES: [&str; 21] = [
    "ChVisualShapeBox",
    "ChVisualShapeSphere",
    "ChVisualShapeEllipsoid",
    "ChVisualShapeCylinder",
    "ChVisualShapeCapsule",
    "ChVisualShapeCone",
    "ChVisualShapeRoundedBox",
    "ChVisualShapeRoundedCylinder",
    "ChVisualShapeBarrel",
    "ChVisualShapeModelFile",
    "ChVisualShapeLine",
    "ChVisualShapePath",
    "ChVisualShapeTriangleMesh",
    "ChVisualShapeSurface",
    "ChGlyphs",
    "ChVisualShapeFEA",
    MATERIAL,
    TEXTURE,
    "ChCamera",
    "ChColormap",
    "ChVisualModel",
];

// Class of the shape, member that holds the solid, class of the solid.
const SOLIDS: [(&str, &str, &str); 8] = [
    ("ChVisualShapeBox", "gbox", "ChBox"),
    ("ChVisualShapeSphere", "gsphere", "ChSphere"),
    ("ChVisualShapeEllipsoid", "gellipsoid", "ChEllipsoid"),
    ("ChVisualShapeCylinder", "gcylinder", "ChCylinder"),
    ("ChVisualShapeCapsule", "gcapsule", "ChCapsule"),
    ("ChVisualShapeCone", "gcone", "ChCone"),
    ("ChVisualShapeRoundedBox", "gbox", "ChRoundedBox"),
    (
        "ChVisualShapeRoundedCylinder",
        "groundedcyl",
        "ChRoundedCylinder",
    ),
];

// In the order of TextureMap::ALL.
const TEXTURE_MAPS: [&str; 10] = [
    "kd_texture",
    "ks_texture",
    "ke_texture",
    "normal_texture",
    "metallic_texture",
    "roughness_texture",
    "opacity_texture",
    "weight_texture",
    "disp_texture",
    "ao_texture",
];

fn single(x: f64) -> Option<f64> {
    let x = x as f32;
    x.is_finite().then_some(x.into())
}

fn color(w: &mut Writer, key: &str, c: Color) -> Option<()> {
    w.color(key, [c.r, c.g, c.b])
}

fn read_color(r: &mut Reader, n: &Node, key: &str) -> Option<Color> {
    let [red, green, blue] = r.color(n, key)?;
    Some(Color::new(red, green, blue))
}

fn integers(n: &Node, key: &str) -> Option<Vec<i32>> {
    n.numbers(key)?
        .iter()
        .map(|&x| (f64::from(x as i32) == x).then_some(x as i32))
        .collect()
}

fn write_integers(w: &mut Writer, key: &str, values: &[i32]) -> Option<()> {
    w.numbers(key, &values.iter().map(|&i| i.into()).collect::<Vec<_>>())
}

impl Texture {
    fn write(&self, w: &mut Writer) -> Option<()> {
        w.version(TEXTURE, 0);
        w.text("m_filename", &self.filename);
        w.object("m_scale", |w| {
            w.version(crate::geometry::archive::class::VECTOR2, 0);
            w.float("x", self.scale[0].into())?;
            w.float("y", self.scale[1].into())
        })
    }

    fn read(r: &mut Reader, n: &Node) -> Option<Self> {
        r.version(n, TEXTURE, 0)?;
        let filename = n.text("m_filename")?;
        (filename.len() <= super::shape::MAX_NAME && !filename.contains('\0')).then_some(())?;
        let [x, y] = r.vector2(n, "m_scale")?;
        Some(Self {
            filename: filename.to_owned(),
            scale: [single(x)? as f32, single(y)? as f32],
        })
    }
}

fn write_material(w: &mut Writer, m: &Material) -> Option<()> {
    w.version(MATERIAL, 0);
    for (key, c) in [
        ("Ka", m.ambient),
        ("Kd", m.diffuse),
        ("Ks", m.specular),
        ("Ke", m.emissive),
    ] {
        w.color(key, [c.x as f32, c.y as f32, c.z as f32])?;
    }
    for (key, x) in [
        ("fresnel_max", m.fresnel_max),
        ("fresnel_min", m.fresnel_min),
        ("fresnel_exp", m.fresnel_exp),
        ("Ns", m.specular_exponent),
        ("d", m.opacity),
    ] {
        w.float(key, x)?;
    }
    w.raw("illum", m.illumination);
    w.float("roughness", m.roughness)?;
    w.float("metallic", m.metallic)?;
    w.raw("use_specular_workflow", m.specular_workflow);
    for (key, map) in TEXTURE_MAPS.into_iter().zip(TextureMap::ALL) {
        let texture = Texture {
            filename: m.texture_file(map).to_owned(),
            scale: m.texture_scale.map(|x| x as f32),
        };
        w.object(key, |w| texture.write(w))?;
    }
    Some(())
}

// The ranges are those of the setters; the defaults of roughness and metallic are below
// the least value that their setters give.
fn read_material(r: &mut Reader, n: &Node) -> Option<Material> {
    r.version(n, MATERIAL, 0)?;
    let mut m = Material::default();
    for (key, c) in [
        ("Ka", &mut m.ambient),
        ("Kd", &mut m.diffuse),
        ("Ks", &mut m.specular),
        ("Ke", &mut m.emissive),
    ] {
        let [x, y, z] = r.color(n, key)?.map(f64::from);
        *c = Vec3::new(x, y, z);
    }
    for (key, x, range) in [
        ("fresnel_max", &mut m.fresnel_max, 0.0..=1.),
        ("fresnel_min", &mut m.fresnel_min, 0.0..=1.),
        ("fresnel_exp", &mut m.fresnel_exp, 1.0..=1000.),
        ("Ns", &mut m.specular_exponent, 0.0..=1000.),
        ("d", &mut m.opacity, 0.0..=1.),
        ("roughness", &mut m.roughness, 0.0..=1.),
        ("metallic", &mut m.metallic, 0.0..=1.),
    ] {
        *x = single(n.number(key)?)?;
        range.contains(x).then_some(())?;
    }
    m.set_illumination(n.signed("illum")?)?;
    m.specular_workflow = n.boolean("use_specular_workflow")?;
    for (i, (key, map)) in TEXTURE_MAPS.into_iter().zip(TextureMap::ALL).enumerate() {
        let texture = r.object(n, key, Texture::read)?;
        if !texture.filename.is_empty() {
            m.set_texture_file(map, &texture.filename)?;
        }
        // SetTextureScale gives every map the same scale.
        let scale = texture.scale.map(f64::from);
        if i == 0 {
            m.texture_scale = scale;
        }
        (m.texture_scale == scale).then_some(())?;
    }
    Some(m)
}

fn write_camera(w: &mut Writer, c: &Camera) -> Option<()> {
    w.version("ChCamera", 0);
    w.vector("position", c.position())?;
    w.vector("aimpoint", c.aim_point())?;
    w.vector("upvector", c.up_vector())?;
    w.number("angle", c.angle())?;
    w.number("fov", c.fov())?;
    w.number("hvratio", c.hv_ratio())?;
    w.raw("isometric", c.is_orthographic());
    Some(())
}

fn read_camera(r: &mut Reader, n: &Node) -> Option<Camera> {
    r.version(n, "ChCamera", 0)?;
    let mut c = Camera::default();
    c.set_position(r.vector(n, "position")?)?;
    c.set_aim_point(r.vector(n, "aimpoint")?)?;
    // Kept as it is: C++ normalizes in SetUpVector only.
    c.up_vector = r.vector(n, "upvector")?;
    c.set_angle(n.number("angle")?)?;
    c.set_fov(n.number("fov")?)?;
    c.set_hv_ratio(n.number("hvratio")?)?;
    c.set_orthographic(n.boolean("isometric")?);
    Some(c)
}

impl ShapeProperties {
    fn write(&self, w: &mut Writer) -> Option<()> {
        w.version(SHAPE, 0);
        w.raw("is_visible", self.is_visible());
        w.raw("is_mutable", self.is_mutable());
        w.raw("is_double_faced", self.is_double_faced());
        w.objects("material_list", self.materials(), |w, m| {
            w.pointer(MATERIAL, m, write_material)
        })
    }

    fn read(r: &mut Reader, n: &Node) -> Option<Self> {
        r.version(n, SHAPE, 0)?;
        let mut p = Self::default();
        p.set_visible(n.boolean("is_visible")?);
        p.set_mutable(n.boolean("is_mutable")?);
        p.set_double_faced(n.boolean("is_double_faced")?);
        let materials = r.objects(n, "material_list", |r, n| r.pointer(n, typed_material)?)?;
        (materials.len() <= MAX_MATERIALS).then_some(())?;
        for m in materials {
            p.add_material(m)?;
        }
        Some(p)
    }
}

fn typed_material(r: &mut Reader, n: &Node) -> Option<Material> {
    n.expect("_type", MATERIAL)?;
    read_material(r, n)
}

// The members of a geometry kept by pointer, with its class name.
fn read_geometry(r: &mut Reader, n: &Node) -> Option<AnyGeometry> {
    AnyGeometry::read(r, n, n.text("_type")?)
}

impl VisualShape {
    /// The C++ class name.
    pub fn class_name(&self) -> &'static str {
        match self {
            Self::Solid(s) => {
                let class = s.geometry().class_name();
                SOLIDS.iter().find(|x| x.2 == class).map_or("", |x| x.0)
            }
            Self::Barrel(_) => "ChVisualShapeBarrel",
            Self::ModelFile(_) => "ChVisualShapeModelFile",
            Self::Line(_) => "ChVisualShapeLine",
            Self::Path(_) => "ChVisualShapePath",
            Self::TriangleMesh(_) => "ChVisualShapeTriangleMesh",
            Self::Surface(_) => "ChVisualShapeSurface",
            Self::Glyphs(_) => "ChGlyphs",
        }
    }

    fn write(&self, w: &mut Writer, compiled_quirks: bool) -> Option<()> {
        w.version(self.class_name(), 0);
        self.properties().write(w)?;
        match self {
            Self::Solid(s) => {
                let class = self.class_name();
                let key = SOLIDS.iter().find(|x| x.0 == class)?.1;
                w.object(key, |w| s.geometry().write(w))
            }
            Self::Barrel(s) => [
                ("Hlow", s.y_low),
                ("Hsup", s.y_high),
                ("Rvert", s.radius_vertical),
                ("Rhor", s.radius_horizontal),
                ("Roffset", s.offset),
            ]
            .into_iter()
            .try_for_each(|(key, x)| w.number(key, x)),
            Self::ModelFile(s) => {
                w.text("filename", s.filename());
                w.vector("scale", s.scale())
            }
            Self::Line(s) => {
                match s.line_geometry() {
                    Some(line) => {
                        let line = line.geometry();
                        w.shared("m_line", line.class_name(), Some(line), |w, g| g.write(w))?;
                    }
                    // The segment that the C++ constructor makes.
                    None => w.object("m_line", |w| {
                        let (start, end) = (Vec3::ZERO, Vec3::ZERO);
                        w.identity("ChLineSegment");
                        AnyGeometry::Piece(Piece::Segment { start, end }, false).write(w)
                    })?,
                }
                w.raw("m_num_render_points", s.num_render_points());
                w.number("m_thickness", s.thickness())?;
                w.text("m_name", s.name());
                Some(())
            }
            Self::Path(s) => {
                match s.path_geometry() {
                    Some(path) => w.shared("gpath", "ChLinePath", Some(path), |w, path| {
                        AnyGeometry::Path(Some(path.clone()), path.is_closed()).write(w)
                    })?,
                    None => w.object("gpath", |w| {
                        w.identity("ChLinePath");
                        AnyGeometry::Path(None, false).write(w)
                    })?,
                }
                w.raw("npoints", s.num_render_points());
                w.number("thickness", s.thickness())
            }
            Self::TriangleMesh(s) => {
                match s.mesh() {
                    Some(mesh) => {
                        w.shared("trimesh", "ChTriangleMeshConnected", Some(mesh), |w, m| {
                            m.write(w)
                        })?
                    }
                    None => w.object("trimesh", |w| {
                        w.identity("ChTriangleMeshConnected");
                        AnyGeometry::Mesh(None).write(w)
                    })?,
                }
                w.raw("wireframe", s.is_wireframe());
                w.raw("backface_cull", s.is_backface_cull());
                w.text("name", s.name());
                w.vector("scale", s.scale())?;
                w.raw("fixed_connectivity", s.is_fixed_connectivity());
                write_integers(w, "modified_vertices", s.modified_vertices())
            }
            Self::Surface(s) => {
                let surface = s.surface_geometry();
                w.shared("gsurface", "ChSurfaceNurbs", surface, |w, g| {
                    AnyGeometry::Surface(g.clone()).write(w)
                })?;
                w.raw("wireframe", s.wireframe);
                let [u, v] = s.resolution();
                w.raw("resolution_U", u);
                w.raw("resolution_V", v);
                Some(())
            }
            Self::Glyphs(s) => {
                s.valid().then_some(())?;
                w.vectors("points", s.points())?;
                w.text("draw_mode", s.draw_mode().as_str());
                w.raw("zbuffer_hide", s.zbuffer_hide);
                let data = s.properties_per_glyph();
                property_archive::write(w, "m_properties", data, !compiled_quirks)
            }
        }
    }

    // `n` holds the `_type`.
    fn read(r: &mut Reader, n: &Node) -> Option<Self> {
        let class = n.text("_type")?;
        let class = *ASSET_CLASSES.iter().find(|c| **c == class)?;
        let mut shape = match Asset::default_of(class)? {
            Asset::Shape(shape) => Arc::unwrap_or_clone(shape),
            _ => return None,
        };
        r.version(n, class, 0)?;
        let properties = ShapeProperties::read(r, n)?;
        match &mut shape {
            Self::Solid(s) => {
                let (_, key, solid) = *SOLIDS.iter().find(|x| x.0 == class)?;
                *s = SolidShape::new(r.object(n, key, |r, n| AnyGeometry::read(r, n, solid))?)?;
            }
            Self::Barrel(s) => {
                s.y_low = n.number("Hlow")?;
                s.y_high = n.number("Hsup")?;
                s.radius_vertical = n.number("Rvert")?;
                s.radius_horizontal = n.number("Rhor")?;
                s.offset = n.number("Roffset")?;
            }
            Self::ModelFile(s) => {
                s.set_filename(n.text("filename")?)?;
                s.set_scale(r.vector(n, "scale")?)?;
            }
            Self::Line(s) => {
                let line = r.shared(n, "m_line", read_geometry)??;
                s.set_line_geometry(ShapeLine::new(line)?);
                s.set_num_render_points(n.id("m_num_render_points")?)?;
                s.set_thickness(n.number("m_thickness")?)?;
                s.set_name(n.text("m_name")?)?;
            }
            Self::Path(s) => {
                // A line shape may hold the same path as its curve.
                let path = r.shared(n, "gpath", read_geometry)??;
                match path.as_ref() {
                    AnyGeometry::Path(Some(path), _) => s.set_path_geometry(path.clone().into()),
                    AnyGeometry::Path(None, false) => {}
                    _ => return None,
                }
                s.set_num_render_points(n.id("npoints")?)?;
                s.set_thickness(n.number("thickness")?)?;
            }
            Self::TriangleMesh(s) => {
                // The mesh of the C++ constructor, without vertices.
                let mesh = n.peek("trimesh")?;
                if mesh.has("m_vertices") && mesh.numbers("m_vertices").is_some() {
                    mesh.expect("m_filename", "")?;
                    r.object(n, "trimesh", |r, n| {
                        r.optional_identity(n)?;
                        n.expect("_type", "ChTriangleMeshConnected")?;
                        AnyGeometry::read(r, n, "ChTriangleMeshConnected")
                    })?;
                } else {
                    s.set_mesh(r.shared(n, "trimesh", |r, n| {
                        n.expect("_type", "ChTriangleMeshConnected")?;
                        ConnectedAsset::read(r, n)
                    })??);
                }
                s.set_wireframe(n.boolean("wireframe")?);
                s.set_backface_cull(n.boolean("backface_cull")?);
                s.set_name(n.text("name")?)?;
                s.set_scale(r.vector(n, "scale")?)?;
                if n.boolean("fixed_connectivity")? {
                    s.set_fixed_connectivity();
                }
                s.set_modified_vertices(&integers(n, "modified_vertices")?)?;
            }
            Self::Surface(s) => {
                s.set_surface_geometry(r.shared(
                    n,
                    "gsurface",
                    |r, n| -> Option<NurbsSurface> {
                        match read_geometry(r, n)? {
                            AnyGeometry::Surface(surface) => Some(surface),
                            _ => None,
                        }
                    },
                )?);
                s.wireframe = n.boolean("wireframe")?;
                s.set_resolution([n.signed("resolution_U")?, n.signed("resolution_V")?])?;
            }
            Self::Glyphs(s) => {
                s.points = r.vectors(n, "points")?;
                let mode = n.text("draw_mode")?;
                s.mode = *GlyphMode::ALL.iter().find(|m| m.as_str() == mode)?;
                s.zbuffer_hide = n.boolean("zbuffer_hide")?;
                s.data = property_archive::read(r, n, "m_properties", false)?;
                s.valid().then_some(())?;
            }
        }
        *shape.properties_mut() = properties;
        Some(shape)
    }
}

// The repeated key of the glyph type in the archive of ChVisualShapeFEA.
const REPEATED: &str = "\"fem_data_type\"";
const GLYPH: &str = "\"fem_glyph_name\"";

/// Gives the second of two `fem_data_type` fields its own key, so that the text is an
/// object without repeated keys. The key cannot occur within a text, whose quotes have
/// escapes.
fn separate_glyph_key(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 16);
    let mut rest = text;
    while let Some(i) = rest.find(REPEATED) {
        let (head, tail) = rest.split_at(i + REPEATED.len());
        out.push_str(head);
        rest = tail;
        // `: "value" , "fem_data_type"`
        let second = tail.find(REPEATED).filter(|&j| {
            let between = tail[..j].trim();
            between.starts_with(':')
                && between.ends_with(',')
                && between.matches('"').count() == 2
                && !between.contains(['{', '}'])
        });
        if let Some(j) = second {
            out.push_str(&tail[..j]);
            out.push_str(GLYPH);
            rest = &tail[j + REPEATED.len()..];
        }
    }
    out.push_str(rest);
    out
}

impl FeaShape {
    fn write(&self, w: &mut Writer, compiled_quirks: bool) -> Option<()> {
        w.version("ChVisualShapeFEA", 0);
        w.null("obj");
        let glyph = FEA_GLYPH_TYPES[self.glyph as usize];
        if compiled_quirks {
            // ChVisualShapeFEA.cpp:1227: an empty name table gives the number of the data
            // type, and the glyph type has the key of the data type.
            w.text("fem_data_type", &(self.data as usize).to_string());
            w.text("fem_data_type", glyph);
            w.object("fem_glyph", |_| Some(()))?;
        } else {
            w.text("fem_data_type", FEA_DATA_TYPES[self.data as usize]);
            w.text("fem_glyph", glyph);
        }
        w.number("colorscale_min", self.range[0])?;
        w.number("colorscale_max", self.range[1])?;
        w.number("symbols_scale", self.symbols_scale)?;
        w.number("symbols_thickness", self.symbols_thickness)?;
        w.raw("shrink_elements", self.shrink_elements);
        w.number("shrink_factor", self.shrink_factor)?;
        w.raw("wireframe", self.wireframe);
        w.raw("backface_cull", self.backface_cull);
        w.raw("zbuffer_hide", self.zbuffer_hide);
        w.raw("smooth_faces", self.smooth_faces);
        w.raw("undeformed_reference", self.undeformed_reference);
        w.raw("beam_resolution", self.beam_resolution);
        w.raw("beam_resolution_section", self.beam_resolution_section);
        w.raw("shell_resolution", self.shell_resolution);
        color(w, "meshcolor", self.mesh_color)?;
        color(w, "symbolscolor", self.symbols_color)?;
        for (key, shape) in [
            ("m_trimesh_shape", &self.surface),
            ("m_glyphs_shape", &self.glyphs),
        ] {
            w.shared(key, shape.class_name(), Some(shape), |w, s| {
                s.write(w, compiled_quirks)
            })?;
        }
        write_integers(w, "normal_accumulators", &self.normal_accumulators)?;
        w.raw("m_tag", self.tag);
        if !compiled_quirks {
            w.text("m_colormap_type", COLORMAPS[self.colormap as usize]);
        }
        Some(())
    }

    fn read(r: &mut Reader, n: &Node, compiled_quirks: bool) -> Option<Self> {
        r.version(n, "ChVisualShapeFEA", 0)?;
        // The model of the owner is not part of the asset.
        r.null(n, "obj")?;
        let data = n.text("fem_data_type")?;
        let index = FEA_DATA_TYPES
            .iter()
            .position(|name| *name == data)
            .or_else(|| data.parse().ok())?;
        let named = if n.has("fem_glyph_name") {
            r.object(n, "fem_glyph", |_, _| Some(()))?;
            n.text("fem_glyph_name")?
        } else {
            n.text("fem_glyph")?
        };
        let glyph = FEA_GLYPH_TYPES.iter().position(|name| *name == named)?;
        let glyph = if compiled_quirks {
            // ChVisualShapeFEA.cpp:1259 finds the data type under the key. A number that
            // is not a glyph type draws nothing.
            FeaGlyph::ALL.get(index).copied().unwrap_or_default()
        } else {
            FeaGlyph::ALL[glyph]
        };
        let colormap = if n.has("m_colormap_type") {
            let name = n.text("m_colormap_type")?;
            Colormap::ALL[COLORMAPS.iter().position(|c| *c == name)?]
        } else {
            Colormap::Jet
        };
        let mut shape = |key, class: &str| {
            let shape = r.shared(n, key, VisualShape::read)??;
            (shape.class_name() == class).then_some(shape)
        };
        let surface = shape("m_trimesh_shape", "ChVisualShapeTriangleMesh")?;
        let glyphs = shape("m_glyphs_shape", "ChGlyphs")?;
        Some(Self {
            data: *DataType::ALL.get(index)?,
            glyph,
            colormap,
            range: [n.number("colorscale_min")?, n.number("colorscale_max")?],
            symbols_scale: n.number("symbols_scale")?,
            symbols_thickness: n.number("symbols_thickness")?,
            shrink_elements: n.boolean("shrink_elements")?,
            shrink_factor: n.number("shrink_factor")?,
            wireframe: n.boolean("wireframe")?,
            backface_cull: n.boolean("backface_cull")?,
            zbuffer_hide: n.boolean("zbuffer_hide")?,
            smooth_faces: n.boolean("smooth_faces")?,
            undeformed_reference: n.boolean("undeformed_reference")?,
            beam_resolution: n.signed("beam_resolution")?,
            beam_resolution_section: n.signed("beam_resolution_section")?,
            shell_resolution: n.signed("shell_resolution")?,
            mesh_color: read_color(r, n, "meshcolor")?,
            symbols_color: read_color(r, n, "symbolscolor")?,
            surface,
            glyphs,
            normal_accumulators: integers(n, "normal_accumulators")?,
            tag: n.signed("m_tag")?,
        })
    }
}

impl ShapeInstance {
    fn write(&self, w: &mut Writer, compiled_quirks: bool) -> Option<()> {
        w.version(INSTANCE, 0);
        let class = self.shape.as_ref().map_or("", |s| s.class_name());
        w.shared("shape", class, self.shape.as_ref(), |w, s| {
            s.write(w, compiled_quirks)
        })?;
        w.frame("frame", self.frame)?;
        w.raw("wireframe", self.wireframe);
        Some(())
    }

    fn read(r: &mut Reader, n: &Node) -> Option<Self> {
        r.version(n, INSTANCE, 0)?;
        Some(Self {
            shape: r.shared(n, "shape", VisualShape::read)?,
            frame: r.frame(n, "frame")?,
            wireframe: n.boolean("wireframe")?,
        })
    }
}

impl Asset {
    /// The C++ class name.
    pub fn class_name(&self) -> &'static str {
        match self {
            Self::Shape(s) => s.class_name(),
            Self::Model(_) => "ChVisualModel",
            Self::Fea(_) => "ChVisualShapeFEA",
            Self::Material(_) => MATERIAL,
            Self::Texture(_) => TEXTURE,
            Self::Camera(_) => "ChCamera",
            Self::Colormap(_) => "ChColormap",
        }
    }

    /// The asset of the C++ default constructor. None for a name not in [ASSET_CLASSES].
    pub fn default_of(class: &str) -> Option<Self> {
        let shape = match class {
            "ChVisualShapeBarrel" => VisualShape::Barrel(BarrelShape::default()),
            "ChVisualShapeModelFile" => VisualShape::ModelFile(ModelFileShape::default()),
            "ChVisualShapeLine" => VisualShape::Line(LineShape::default()),
            "ChVisualShapePath" => VisualShape::Path(PathShape::default()),
            "ChVisualShapeTriangleMesh" => VisualShape::TriangleMesh(TriangleMeshShape::default()),
            "ChVisualShapeSurface" => VisualShape::Surface(SurfaceShape::default()),
            "ChGlyphs" => VisualShape::Glyphs(GlyphShape::default()),
            "ChVisualShapeFEA" => return Some(Self::Fea(FeaShape::default())),
            MATERIAL => return Some(Self::Material(Material::default().into())),
            TEXTURE => return Some(Self::Texture(Texture::default())),
            "ChCamera" => return Some(Self::Camera(Camera::default())),
            "ChColormap" => return Some(Self::Colormap(Colormap::Jet)),
            "ChVisualModel" => return Some(Self::Model(Vec::new())),
            solid => {
                let solid = SOLIDS.iter().find(|x| x.0 == solid)?.2;
                VisualShape::Solid(SolidShape::new(AnyGeometry::empty(solid)?)?)
            }
        };
        Some(Self::Shape(shape.into()))
    }

    /// `ArchiveOut`: the document `{"asset": {...}}` with the C++ members in the C++ order.
    /// None for a value that is not finite, a cam curve, which needs its motion law, and
    /// above 2 MiB.
    ///
    /// Three classes lose data in C++, which this adds: the class names of the ChGlyphs
    /// properties, the glyph type and the color map of ChVisualShapeFEA and the map of
    /// ChColormap. `compiled_quirks` writes them as C++ does. As in C++ a material leaves
    /// out its emissive power, anisotropy, BSDF, Hapke parameters and labels.
    pub fn to_archive(&self, compiled_quirks: bool) -> Option<String> {
        Writer::document_within(MAX_BYTES, "asset", |w| match self {
            Self::Shape(s) => w.pointer(s.class_name(), s, |w, s| s.write(w, compiled_quirks)),
            Self::Material(m) => w.pointer(MATERIAL, m, write_material),
            _ => {
                w.identity(self.class_name());
                match self {
                    Self::Model(shapes) => {
                        w.version("ChVisualModel", 0);
                        w.objects("m_shapes", shapes, |w, s| s.write(w, compiled_quirks))
                    }
                    Self::Fea(s) => s.write(w, compiled_quirks),
                    Self::Texture(t) => t.write(w),
                    Self::Camera(c) => write_camera(w, c),
                    Self::Colormap(c) => {
                        w.version("ChColormap", 0);
                        if !compiled_quirks {
                            w.text("m_type", COLORMAPS[*c as usize]);
                        }
                        Some(())
                    }
                    Self::Shape(_) | Self::Material(_) => None,
                }
            }
        })
    }

    /// `ArchiveIn` of the text of [Asset::to_archive] or of C++, whose one member can have
    /// any name. None for malformed text, an unknown class or member, a value out of the
    /// range of its setter, a ChColormap of C++, which does not name its map, and above
    /// 2 MiB. Path shapes with one common path get a copy each.
    ///
    /// `compiled_quirks` gives a ChVisualShapeFEA the glyph type that C++ reads: the one
    /// with the number of the data type.
    pub fn from_archive(text: &str, compiled_quirks: bool) -> Option<Self> {
        Self::from_text(Reader::default(), text, compiled_quirks)
    }

    /// [Asset::from_archive] of a plain record, whose class versions, and whose object IDs
    /// that no other object references, can be absent.
    pub fn from_record(text: &str) -> Option<Self> {
        Self::from_text(Reader::lenient(), text, false)
    }

    fn from_text(reader: Reader, text: &str, compiled_quirks: bool) -> Option<Self> {
        if text.len() > MAX_BYTES {
            return None;
        }
        let text = separate_glyph_key(text);
        // The longer key must not make a text of the largest size too long.
        reader.read_document(MAX_BYTES + 16, &text, None, |r, n, _| {
            r.optional_identity(n)?;
            let class = n.text("_type")?;
            Some(match class {
                "ChVisualModel" => {
                    r.version(n, "ChVisualModel", 0)?;
                    Self::Model(r.objects(n, "m_shapes", ShapeInstance::read)?)
                }
                "ChVisualShapeFEA" => Self::Fea(FeaShape::read(r, n, compiled_quirks)?),
                MATERIAL => Self::Material(read_material(r, n)?.into()),
                TEXTURE => Self::Texture(Texture::read(r, n)?),
                "ChCamera" => Self::Camera(read_camera(r, n)?),
                "ChColormap" => {
                    r.version(n, "ChColormap", 0)?;
                    let name = n.text("m_type")?;
                    Self::Colormap(Colormap::ALL[COLORMAPS.iter().position(|c| *c == name)?])
                }
                _ => {
                    // The shape reads the field `_type` again.
                    n.unread();
                    Self::Shape(VisualShape::read(r, n)?.into())
                }
            })
        })
    }
}

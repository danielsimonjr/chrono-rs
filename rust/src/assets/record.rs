//! The assets of `chrono/assets` as owned values: every ChVisualShape in one enum, the
//! shape instances of a ChVisualModel, ChVisualShapeSurface and the state of a
//! ChVisualShapeFEA. [Asset::to_archive] and [Asset::from_archive] write and read them.
use super::{
    glyph_shape::GlyphShape,
    shape::{Camera, LineShape, ModelFileShape, PathShape, ShapeProperties, TriangleMeshShape},
    Texture,
};
use crate::{
    color::{Color, Colormap},
    geometry::{Aabb, AnyGeometry},
    math::{Frame, Quat, Vec3},
    nurbs_surface::NurbsSurface,
    rays::Material,
    render::fea::{DataType, Settings},
};
use std::sync::Arc;

/// `ChVisualShapeBox` and the other shapes that hold one solid by value: a sphere,
/// ellipsoid, box, cylinder, capsule, cone, rounded box or rounded cylinder.
#[derive(Clone, Debug)]
pub struct SolidShape {
    pub properties: ShapeProperties,
    geometry: AnyGeometry,
}

impl SolidShape {
    /// None for a geometry that is not one of the eight solids.
    pub fn new(geometry: AnyGeometry) -> Option<Self> {
        let solid = matches!(
            geometry,
            AnyGeometry::Sphere(_)
                | AnyGeometry::Ellipsoid(_)
                | AnyGeometry::Box(_)
                | AnyGeometry::Cylinder(_)
                | AnyGeometry::Capsule(_)
                | AnyGeometry::Cone(_)
                | AnyGeometry::RoundedBox(_)
                | AnyGeometry::RoundedCylinder(_)
        );
        solid.then(|| Self {
            properties: ShapeProperties::default(),
            geometry,
        })
    }

    pub fn geometry(&self) -> &AnyGeometry {
        &self.geometry
    }
}

/// `ChVisualShapeBarrel`: its five lengths in meters, all zero by default.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BarrelShape {
    pub properties: ShapeProperties,
    pub y_low: f64,
    pub y_high: f64,
    /// Half of the vertical and of the horizontal axis of the ellipse.
    pub radius_vertical: f64,
    pub radius_horizontal: f64,
    pub offset: f64,
}

/// `ChVisualShapeSurface`: a parametric surface with its tessellation, five by five and
/// not in wireframe by default.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceShape {
    pub properties: ShapeProperties,
    surface: Option<Arc<NurbsSurface>>,
    pub wireframe: bool,
    resolution: [i32; 2],
}

impl Default for SurfaceShape {
    /// `ChVisualShapeSurface()`: no surface.
    fn default() -> Self {
        Self {
            properties: ShapeProperties::default(),
            surface: None,
            wireframe: false,
            resolution: [5; 2],
        }
    }
}

impl SurfaceShape {
    /// `ChVisualShapeSurface(surf)`.
    pub fn new(surface: Arc<NurbsSurface>) -> Self {
        Self {
            surface: Some(surface),
            ..Self::default()
        }
    }

    /// `GetSurfaceGeometry`: None for the shape of the default constructor.
    pub fn surface_geometry(&self) -> Option<&Arc<NurbsSurface>> {
        self.surface.as_ref()
    }

    /// `SetSurfaceGeometry`: None clears it.
    pub fn set_surface_geometry(&mut self, surface: Option<Arc<NurbsSurface>>) {
        self.surface = surface;
    }

    /// `GetResolutionU` and `GetResolutionV`.
    pub fn resolution(&self) -> [i32; 2] {
        self.resolution
    }

    /// `SetResolutionU` and `SetResolutionV`: each at least one.
    pub fn set_resolution(&mut self, resolution: [i32; 2]) -> Option<()> {
        resolution
            .iter()
            .all(|&n| n > 0)
            .then(|| self.resolution = resolution)
    }

    /// `GetBoundingBox`: that of the surface, the empty box of ChGeometry because
    /// ChSurfaceNurbs has none of its own. None without a surface, where C++ reads a null
    /// pointer.
    pub fn bounding_box(&self) -> Option<Aabb> {
        let surface = self.surface.as_ref()?;
        Some(AnyGeometry::Surface(surface.as_ref().clone()).bounding_box())
    }
}

/// `ChVisualShapeFEA::GlyphType`, in its order.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FeaGlyph {
    #[default]
    None,
    NodeDotPos,
    NodeCsys,
    NodeVectSpeed,
    NodeVectAccel,
    ElemTensStrain,
    ElemTensStress,
    /// Gradient of a Poisson problem.
    ElemVectDp,
}

impl FeaGlyph {
    pub const ALL: [Self; 8] = [
        Self::None,
        Self::NodeDotPos,
        Self::NodeCsys,
        Self::NodeVectSpeed,
        Self::NodeVectAccel,
        Self::ElemTensStrain,
        Self::ElemTensStress,
        Self::ElemVectDp,
    ];
}

/// What [FeaShape::update_glyphs] draws for one node or element of the mesh, in the order
/// of the mesh. World frame, SI units.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GlyphSource {
    /// Position of the node, or the mean position of the four nodes of a tetrahedron.
    pub position: Vec3,
    /// Rotation of a frame node (ChNodeFEAxyzrot); None for the nodes without one.
    pub rotation: Option<Quat>,
    /// Speed, acceleration or gradient of the glyph type; None for a frame node.
    pub vector: Option<Vec3>,
    /// Principal values and unit directions of the strain or stress of a tetrahedron.
    pub principal: Option<[(f64, Vec3); 3]>,
}

/// `ChVisualShapeFEA` without its mesh: how to draw the finite elements that
/// [crate::render::fea] gets from the caller.
#[derive(Clone, Debug, PartialEq)]
pub struct FeaShape {
    pub data: DataType,
    /// `SetFEMglyphType`.
    pub glyph: FeaGlyph,
    pub colormap: Colormap,
    /// `SetColormapRange`.
    pub range: [f64; 2],
    /// `SetSymbolsScale`: length of a vector symbol for a value of one.
    pub symbols_scale: f64,
    /// `SetSymbolsThickness`, in meters.
    pub symbols_thickness: f64,
    pub shrink_elements: bool,
    pub shrink_factor: f64,
    /// `SetWireframe` of the surface mesh.
    pub wireframe: bool,
    pub backface_cull: bool,
    pub zbuffer_hide: bool,
    pub smooth_faces: bool,
    pub undeformed_reference: bool,
    pub beam_resolution: i32,
    pub beam_resolution_section: i32,
    pub shell_resolution: i32,
    /// `SetDefaultMeshColor`.
    pub mesh_color: Color,
    /// `SetDefaultSymbolsColor`.
    pub symbols_color: Color,
    /// The surface mesh and the glyphs that the last update made.
    pub surface: Arc<VisualShape>,
    pub glyphs: Arc<VisualShape>,
    pub normal_accumulators: Vec<i32>,
    pub tag: i32,
}

impl Default for FeaShape {
    fn default() -> Self {
        let mut surface = TriangleMeshShape::default();
        surface.properties.set_mutable(true);
        Self {
            data: DataType::Surface,
            glyph: FeaGlyph::None,
            colormap: Colormap::Jet,
            range: [0., 1.],
            symbols_scale: 1.,
            symbols_thickness: 0.002,
            shrink_elements: false,
            shrink_factor: 0.9,
            wireframe: false,
            backface_cull: false,
            zbuffer_hide: true,
            smooth_faces: false,
            undeformed_reference: false,
            beam_resolution: 8,
            beam_resolution_section: 10,
            shell_resolution: 2,
            mesh_color: Color::WHITE,
            symbols_color: Color::new(0., 0.5, 0.5),
            surface: Arc::new(VisualShape::TriangleMesh(surface)),
            glyphs: Arc::new(VisualShape::Glyphs(GlyphShape::default())),
            normal_accumulators: Vec::new(),
            tag: -1,
        }
    }
}

impl FeaShape {
    /// The settings of [crate::render::fea::surface].
    pub fn settings(&self) -> Settings {
        Settings {
            data: self.data,
            colormap: self.colormap,
            range: self.range,
            color: self.mesh_color,
            smooth: self.smooth_faces,
            shrink: self.shrink_elements.then_some(self.shrink_factor),
            undeformed: self.undeformed_reference,
        }
    }

    /// The glyphs of `ChVisualShapeFEA::Update`: one glyph with the number of its node or
    /// element, or three for the principal axes of a tetrahedron, colored by their values.
    /// A node without the value of the glyph type leaves a zero glyph if a later one has
    /// it, as in C++. The result is also kept in [FeaShape::glyphs]. None, unchanged, for a
    /// value that is not finite or more glyphs than a [GlyphShape] holds.
    ///
    /// The directions of a stress are those in the world frame. C++ turns the stress
    /// tensor into the world frame and then turns its directions a second time
    /// (ChVisualShapeFEA.cpp:1110 and 1124).
    pub fn update_glyphs(&mut self, sources: &[GlyphSource]) -> Option<&GlyphShape> {
        let scale = self.symbols_scale;
        let color = self.symbols_color;
        let mut shape = match self.glyphs.as_ref() {
            VisualShape::Glyphs(g) => g.clone(),
            _ => GlyphShape::default(),
        };
        shape.reserve(0)?;
        shape.set_glyphs_size(self.symbols_thickness)?;
        shape.zbuffer_hide = self.zbuffer_hide;
        if self.glyph == FeaGlyph::NodeCsys {
            shape.set_draw_mode(super::glyph_shape::GlyphMode::Coordsys)?;
        } else if self.glyph == FeaGlyph::NodeDotPos {
            shape.set_draw_mode(super::glyph_shape::GlyphMode::Point)?;
        } else if self.glyph != FeaGlyph::None {
            shape.set_draw_mode(super::glyph_shape::GlyphMode::Vector)?;
        }
        let mut next = 0;
        for (i, s) in sources.iter().enumerate() {
            match self.glyph {
                FeaGlyph::None => {}
                FeaGlyph::NodeDotPos => shape.set_glyph_point(i, s.position, color)?,
                FeaGlyph::NodeCsys => {
                    if let Some(rotation) = s.rotation {
                        let position = s.position;
                        shape.set_glyph_coordsys(i, Frame { position, rotation })?;
                    }
                }
                FeaGlyph::NodeVectSpeed | FeaGlyph::NodeVectAccel | FeaGlyph::ElemVectDp => {
                    if let Some(v) = s.vector {
                        shape.set_glyph_vector(i, s.position, v * scale, color)?;
                    }
                }
                FeaGlyph::ElemTensStrain | FeaGlyph::ElemTensStress => {
                    for (value, direction) in s.principal.into_iter().flatten() {
                        let color = if self.data == DataType::Surface {
                            self.mesh_color
                        } else {
                            let [min, max] = self.range;
                            value.is_finite().then_some(())?;
                            self.colormap.sample_range(value, min, max)
                        };
                        let v = direction * value * scale;
                        shape.set_glyph_vector(next, s.position, v, color)?;
                        next += 1;
                    }
                }
            }
        }
        self.glyphs = Arc::new(VisualShape::Glyphs(shape));
        match self.glyphs.as_ref() {
            VisualShape::Glyphs(g) => Some(g),
            _ => None,
        }
    }
}

/// A `ChVisualShape`.
#[derive(Clone, Debug)]
pub enum VisualShape {
    Solid(SolidShape),
    Barrel(BarrelShape),
    ModelFile(ModelFileShape),
    Line(LineShape),
    Path(PathShape),
    TriangleMesh(TriangleMeshShape),
    Surface(SurfaceShape),
    Glyphs(GlyphShape),
}

impl PartialEq for VisualShape {
    /// Equal archives.
    fn eq(&self, other: &Self) -> bool {
        let text = |s: &Self| Asset::Shape(Arc::new(s.clone())).to_archive(false);
        text(self) == text(other)
    }
}

impl VisualShape {
    /// The members of the ChVisualShape base class.
    pub fn properties(&self) -> &ShapeProperties {
        match self {
            Self::Solid(s) => &s.properties,
            Self::Barrel(s) => &s.properties,
            Self::ModelFile(s) => &s.properties,
            Self::Line(s) => &s.properties,
            Self::Path(s) => &s.properties,
            Self::TriangleMesh(s) => &s.properties,
            Self::Surface(s) => &s.properties,
            Self::Glyphs(s) => &s.properties,
        }
    }

    pub fn properties_mut(&mut self) -> &mut ShapeProperties {
        match self {
            Self::Solid(s) => &mut s.properties,
            Self::Barrel(s) => &mut s.properties,
            Self::ModelFile(s) => &mut s.properties,
            Self::Line(s) => &mut s.properties,
            Self::Path(s) => &mut s.properties,
            Self::TriangleMesh(s) => &mut s.properties,
            Self::Surface(s) => &mut s.properties,
            Self::Glyphs(s) => &mut s.properties,
        }
    }
}

/// `ChVisualShapeInstance`: a shape, which instances can share, in the frame of its model.
#[derive(Clone, Debug, PartialEq)]
pub struct ShapeInstance {
    pub shape: Option<Arc<VisualShape>>,
    pub frame: Frame,
    pub wireframe: bool,
}

/// An asset of a class that `chrono/assets` registers in the object factory.
#[derive(Clone, Debug)]
pub enum Asset {
    Shape(Arc<VisualShape>),
    /// The shape instances of a `ChVisualModel`. C++ does not archive its FEA shapes.
    Model(Vec<ShapeInstance>),
    Fea(FeaShape),
    Material(Arc<Material>),
    Texture(Texture),
    Camera(Camera),
    Colormap(Colormap),
}

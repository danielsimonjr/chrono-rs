//! The visual shapes of `chrono/assets` that hold data rather than a
//! primitive: the properties every ChVisualShape carries (mutable and
//! double-faced flags, material list), ChVisualShapeModelFile,
//! ChVisualShapeLine, ChVisualShapePath and ChVisualShapeTriangleMesh.
//! Rejected input returns None and leaves the shape unchanged.
use crate::{
    geometry::{Aabb, AnyGeometry},
    line_bezier::LineBezier,
    line_path::{LinePath, Piece},
    line_spline::Line,
    math::Vec3,
    rays::Material,
    surface::ConnectedAsset,
};
use std::sync::Arc;

/// Most materials of one shape.
pub const MAX_MATERIALS: usize = 4096;
/// Longest name or file name, in bytes.
pub const MAX_NAME: usize = 4096;
/// Most modified vertex indices of one mesh shape.
pub const MAX_MODIFIED_VERTICES: usize = 1 << 20;
/// Most render points of a line or path shape.
pub const MAX_RENDER_POINTS: u32 = 1 << 20;

fn name_ok(name: &str) -> bool {
    name.len() <= MAX_NAME && !name.contains('\0')
}

/// The state of the ChVisualShape base class: visible, not mutable,
/// single faced and without materials by default.
#[derive(Clone, Debug, PartialEq)]
pub struct ShapeProperties {
    visible: bool,
    mutable: bool,
    double_faced: bool,
    materials: Vec<Arc<Material>>,
}

impl Default for ShapeProperties {
    fn default() -> Self {
        Self {
            visible: true,
            mutable: false,
            double_faced: false,
            materials: Vec::new(),
        }
    }
}

impl ShapeProperties {
    /// SetVisible.
    pub fn set_visible(&mut self, visible: bool) {
        self.visible = visible;
    }
    /// IsVisible.
    pub fn is_visible(&self) -> bool {
        self.visible
    }
    /// SetMutable: whether the shape may change after the first rendering.
    pub fn set_mutable(&mut self, mutable: bool) {
        self.mutable = mutable;
    }
    /// IsMutable.
    pub fn is_mutable(&self) -> bool {
        self.mutable
    }
    /// SetDoubleFaced: render both faces of each triangle.
    pub fn set_double_faced(&mut self, double_faced: bool) {
        self.double_faced = double_faced;
    }
    /// IsDoubleFaced.
    pub fn is_double_faced(&self) -> bool {
        self.double_faced
    }
    /// AddMaterial: shapes that get the same `Arc` share the material. Returns
    /// the new number of materials, None at [MAX_MATERIALS].
    pub fn add_material(&mut self, material: impl Into<Arc<Material>>) -> Option<usize> {
        (self.materials.len() < MAX_MATERIALS).then(|| {
            self.materials.push(material.into());
            self.materials.len()
        })
    }
    /// SetMaterial: replaces material `i`, or adds the first one when the
    /// list is empty and `i` is 0. C++ ignores any other index; the port
    /// returns None.
    pub fn set_material(&mut self, i: usize, material: impl Into<Arc<Material>>) -> Option<()> {
        let material = material.into();
        if i == 0 && self.materials.is_empty() {
            self.materials.push(material);
            return Some(());
        }
        *self.materials.get_mut(i)? = material;
        Some(())
    }
    /// GetMaterial: None past the end, where C++ reads out of bounds.
    pub fn material(&self, i: usize) -> Option<&Material> {
        self.materials.get(i).map(Arc::as_ref)
    }
    /// GetMaterials.
    pub fn materials(&self) -> &[Arc<Material>] {
        &self.materials
    }
    /// GetNumMaterials.
    pub fn num_materials(&self) -> usize {
        self.materials.len()
    }
    /// ChVisualShape::GetBoundingBox of a shape without geometry: the empty
    /// box, `min` at the largest double and `max` at the lowest.
    pub fn bounding_box(&self) -> Aabb {
        Aabb::default()
    }
}

/// ChVisualShapeModelFile: a mesh named by a file, with a scale.
#[derive(Clone, Debug, PartialEq)]
pub struct ModelFileShape {
    pub properties: ShapeProperties,
    filename: String,
    scale: Vec3,
}

impl Default for ModelFileShape {
    fn default() -> Self {
        Self {
            properties: ShapeProperties::default(),
            filename: String::new(),
            scale: Vec3::new(1., 1., 1.),
        }
    }
}

impl ModelFileShape {
    /// ChVisualShapeModelFile(fname).
    pub fn new(filename: &str) -> Option<Self> {
        let mut shape = Self::default();
        shape.set_filename(filename)?;
        Some(shape)
    }
    /// SetFilename.
    pub fn set_filename(&mut self, filename: &str) -> Option<()> {
        name_ok(filename).then(|| self.filename = filename.to_owned())
    }
    /// GetFilename.
    pub fn filename(&self) -> &str {
        &self.filename
    }
    /// SetScale(ChVector3d): finite factors only.
    pub fn set_scale(&mut self, scale: Vec3) -> Option<()> {
        scale.is_finite().then(|| self.scale = scale)
    }
    /// SetScale(double).
    pub fn set_scale_uniform(&mut self, scale: f64) -> Option<()> {
        self.set_scale(Vec3::new(scale, scale, scale))
    }
    /// GetScale.
    pub fn scale(&self) -> Vec3 {
        self.scale
    }
    /// GetBoundingBox. C++ reads the file; without a file system the
    /// caller passes its contents. A name ending in .obj or .OBJ is read as
    /// Wavefront, .stl or .STL as STL; any other name or a file that does
    /// not parse gives the empty box. As in C++ the scale is not applied.
    pub fn bounding_box(&self, contents: &[u8]) -> Aabb {
        self.box_of(contents, false)
    }

    /// GetBoundingBox as compiled: ChTriangleMeshConnected::LoadSTLMesh
    /// reads every STL file as binary, so an ASCII STL gives the empty box.
    pub fn bounding_box_compiled(&self, contents: &[u8]) -> Aabb {
        self.box_of(contents, true)
    }

    fn box_of(&self, contents: &[u8], binary_only: bool) -> Aabb {
        self.read_mesh(contents, binary_only)
            .map_or_else(Aabb::default, |m| m.mesh.bounds())
    }

    /// The mesh in the contents of the file, chosen by the extension as in [Self::bounding_box]; with `binary_only` as
    /// in [Self::bounding_box_compiled].
    pub(crate) fn read_mesh(&self, contents: &[u8], binary_only: bool) -> Option<ConnectedAsset> {
        let binary = contents.len() >= 84
            && contents[80..84].try_into().is_ok_and(|n: [u8; 4]| {
                (contents.len() - 84) as u64 == 50 * u64::from(u32::from_le_bytes(n))
            });
        let ext = self.filename.rsplit_once('.');
        match ext {
            Some((stem, "obj" | "OBJ")) if !stem.is_empty() && !stem.ends_with('/') => {
                std::str::from_utf8(contents)
                    .ok()
                    .and_then(|text| ConnectedAsset::from_obj(text, false, false).ok())
            }
            Some((stem, "stl" | "STL"))
                if !stem.is_empty() && !stem.ends_with('/') && (binary || !binary_only) =>
            {
                ConnectedAsset::from_stl(contents, true).ok()
            }
            _ => None,
        }
    }
}

/// The curve of a [LineShape]. ChLineBezier bounds its knots; every other
/// ChLine keeps the empty box of ChGeometry::GetBoundingBox.
#[derive(Clone, Debug)]
pub struct ShapeLine(Arc<AnyGeometry>);

impl ShapeLine {
    /// None for a geometry that is not a ChLine.
    pub fn new(line: impl Into<Arc<AnyGeometry>>) -> Option<Self> {
        let line = line.into();
        line.is_closed()?;
        Some(Self(line))
    }
    /// The curve with its class.
    pub fn geometry(&self) -> &Arc<AnyGeometry> {
        &self.0
    }
    /// The curve as a ChLine; None for an empty path or Bezier line and for a
    /// cam, whose motion law the geometry does not hold.
    pub fn line(&self) -> Option<&dyn Line> {
        self.0.as_line()
    }
    /// GetBoundingBox of the curve.
    pub fn bounding_box(&self) -> Aabb {
        match self.0.as_ref() {
            AnyGeometry::Bezier(Some(line)) => line.knot_bounds(),
            _ => Aabb::default(),
        }
    }
}

impl From<LineBezier> for ShapeLine {
    fn from(line: LineBezier) -> Self {
        Self(AnyGeometry::Bezier(Some(line)).into())
    }
}

impl From<Piece> for ShapeLine {
    fn from(piece: Piece) -> Self {
        Self(AnyGeometry::Piece(piece, false).into())
    }
}

/// ChVisualShapeLine: a curve drawn with a number of points and a
/// thickness (200 points and 10 by default).
#[derive(Clone, Debug)]
pub struct LineShape {
    pub properties: ShapeProperties,
    line: Option<ShapeLine>,
    name: String,
    num_render_points: u32,
    thickness: f64,
}

impl Default for LineShape {
    /// ChVisualShapeLine(): C++ holds a zero-length ChLineSegment, whose
    /// box is empty; the port holds no curve.
    fn default() -> Self {
        Self {
            properties: ShapeProperties::default(),
            line: None,
            name: String::new(),
            num_render_points: 200,
            thickness: 10.,
        }
    }
}

impl LineShape {
    /// ChVisualShapeLine(line).
    pub fn new(line: ShapeLine) -> Self {
        Self {
            line: Some(line),
            ..Self::default()
        }
    }
    /// SetLineGeometry.
    pub fn set_line_geometry(&mut self, line: ShapeLine) {
        self.line = Some(line);
    }
    /// GetLineGeometry.
    pub fn line_geometry(&self) -> Option<&ShapeLine> {
        self.line.as_ref()
    }
    /// SetName.
    pub fn set_name(&mut self, name: &str) -> Option<()> {
        name_ok(name).then(|| self.name = name.to_owned())
    }
    /// GetName.
    pub fn name(&self) -> &str {
        &self.name
    }
    /// SetNumRenderPoints, up to [MAX_RENDER_POINTS].
    pub fn set_num_render_points(&mut self, n: u32) -> Option<()> {
        (n <= MAX_RENDER_POINTS).then(|| self.num_render_points = n)
    }
    /// GetNumRenderPoints.
    pub fn num_render_points(&self) -> u32 {
        self.num_render_points
    }
    /// SetThickness: finite only.
    pub fn set_thickness(&mut self, thickness: f64) -> Option<()> {
        thickness.is_finite().then(|| self.thickness = thickness)
    }
    /// GetThickness.
    pub fn thickness(&self) -> f64 {
        self.thickness
    }
    /// GetBoundingBox: that of the curve.
    pub fn bounding_box(&self) -> Aabb {
        self.line
            .as_ref()
            .map_or_else(Aabb::default, ShapeLine::bounding_box)
    }
}

/// ChVisualShapePath: a ChLinePath drawn with a number of points and a
/// thickness (200 points and 10 by default).
#[derive(Clone, Debug)]
pub struct PathShape {
    pub properties: ShapeProperties,
    path: Option<Arc<LinePath>>,
    num_render_points: u32,
    thickness: f64,
}

impl Default for PathShape {
    /// ChVisualShapePath(): an empty path.
    fn default() -> Self {
        Self {
            properties: ShapeProperties::default(),
            path: None,
            num_render_points: 200,
            thickness: 10.,
        }
    }
}

impl PathShape {
    /// ChVisualShapePath(path).
    pub fn new(path: Arc<LinePath>) -> Self {
        Self {
            path: Some(path),
            ..Self::default()
        }
    }
    /// SetPathGeometry.
    pub fn set_path_geometry(&mut self, path: Arc<LinePath>) {
        self.path = Some(path);
    }
    /// GetPathGeometry: None for the empty path of the default shape.
    pub fn path_geometry(&self) -> Option<&Arc<LinePath>> {
        self.path.as_ref()
    }
    /// SetNumRenderPoints, up to [MAX_RENDER_POINTS].
    pub fn set_num_render_points(&mut self, n: u32) -> Option<()> {
        (n <= MAX_RENDER_POINTS).then(|| self.num_render_points = n)
    }
    /// GetNumRenderPoints.
    pub fn num_render_points(&self) -> u32 {
        self.num_render_points
    }
    /// SetThickness: finite only.
    pub fn set_thickness(&mut self, thickness: f64) -> Option<()> {
        thickness.is_finite().then(|| self.thickness = thickness)
    }
    /// GetThickness.
    pub fn thickness(&self) -> f64 {
        self.thickness
    }
    /// GetBoundingBox: ChLinePath keeps the empty box of ChGeometry.
    pub fn bounding_box(&self) -> Aabb {
        Aabb::default()
    }
}

/// ChVisualShapeTriangleMesh: a connected mesh with display flags.
#[derive(Clone, Debug)]
pub struct TriangleMeshShape {
    pub properties: ShapeProperties,
    mesh: Option<Arc<ConnectedAsset>>,
    wireframe: bool,
    backface_cull: bool,
    name: String,
    scale: Vec3,
    fixed_connectivity: bool,
    modified_vertices: Vec<i32>,
}

impl Default for TriangleMeshShape {
    /// ChVisualShapeTriangleMesh(): an empty mesh, unit scale.
    fn default() -> Self {
        Self {
            properties: ShapeProperties::default(),
            mesh: None,
            wireframe: false,
            backface_cull: false,
            name: String::new(),
            scale: Vec3::new(1., 1., 1.),
            fixed_connectivity: false,
            modified_vertices: Vec::new(),
        }
    }
}

impl TriangleMeshShape {
    /// ChVisualShapeTriangleMesh(mesh). Materials of the mesh are not
    /// loaded: the port keeps materials on [ShapeProperties].
    pub fn new(mesh: Arc<ConnectedAsset>) -> Self {
        Self {
            mesh: Some(mesh),
            ..Self::default()
        }
    }
    /// SetMesh.
    pub fn set_mesh(&mut self, mesh: Arc<ConnectedAsset>) {
        self.mesh = Some(mesh);
    }
    /// GetMesh: None for the empty mesh of the default shape.
    pub fn mesh(&self) -> Option<&Arc<ConnectedAsset>> {
        self.mesh.as_ref()
    }
    /// SetWireframe.
    pub fn set_wireframe(&mut self, wireframe: bool) {
        self.wireframe = wireframe;
    }
    /// IsWireframe.
    pub fn is_wireframe(&self) -> bool {
        self.wireframe
    }
    /// SetBackfaceCull.
    pub fn set_backface_cull(&mut self, cull: bool) {
        self.backface_cull = cull;
    }
    /// IsBackfaceCull.
    pub fn is_backface_cull(&self) -> bool {
        self.backface_cull
    }
    /// SetName.
    pub fn set_name(&mut self, name: &str) -> Option<()> {
        name_ok(name).then(|| self.name = name.to_owned())
    }
    /// GetName.
    pub fn name(&self) -> &str {
        &self.name
    }
    /// SetScale: finite factors only.
    pub fn set_scale(&mut self, scale: Vec3) -> Option<()> {
        scale.is_finite().then(|| self.scale = scale)
    }
    /// GetScale.
    pub fn scale(&self) -> Vec3 {
        self.scale
    }
    /// SetFixedConnectivity: the triangles keep their vertices.
    pub fn set_fixed_connectivity(&mut self) {
        self.fixed_connectivity = true;
    }
    /// IsFixedConnectivity.
    pub fn is_fixed_connectivity(&self) -> bool {
        self.fixed_connectivity
    }
    /// SetModifiedVertices: indices of the vertices that change between
    /// frames, up to [MAX_MODIFIED_VERTICES]. As in C++ they are not
    /// checked against the mesh.
    pub fn set_modified_vertices(&mut self, vertices: &[i32]) -> Option<()> {
        (vertices.len() <= MAX_MODIFIED_VERTICES)
            .then(|| self.modified_vertices = vertices.to_vec())
    }
    /// GetModifiedVertices.
    pub fn modified_vertices(&self) -> &[i32] {
        &self.modified_vertices
    }
    /// GetBoundingBox: that of the mesh vertices, unscaled; the empty box
    /// without a mesh.
    pub fn bounding_box(&self) -> Aabb {
        self.mesh
            .as_ref()
            .map_or_else(Aabb::default, |m| m.mesh.bounds())
    }
}

/// ChCamera: a camera asset with position, aim point, up direction, angle
/// in degrees, a focus value (FOV), a width to height ratio and a
/// projection flag. Defaults: at (0, 1, 1) aiming at the origin, Y up,
/// 50 degrees, FOV 3, ratio 4/3, perspective.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    position: Vec3,
    aim_point: Vec3,
    pub(super) up_vector: Vec3,
    angle: f64,
    fov: f64,
    hv_ratio: f64,
    orthographic: bool,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            position: Vec3::new(0., 1., 1.),
            aim_point: Vec3::new(0., 0., 0.),
            up_vector: Vec3::new(0., 1., 0.),
            angle: 50.,
            fov: 3.,
            hv_ratio: crate::math::utils::FOUR_THIRDS,
            orthographic: false,
        }
    }
}

impl Camera {
    /// SetPosition: finite only.
    pub fn set_position(&mut self, p: Vec3) -> Option<()> {
        p.is_finite().then(|| self.position = p)
    }
    /// GetPosition.
    pub fn position(&self) -> Vec3 {
        self.position
    }
    /// SetAimPoint: finite only.
    pub fn set_aim_point(&mut self, p: Vec3) -> Option<()> {
        p.is_finite().then(|| self.aim_point = p)
    }
    /// GetAimPoint.
    pub fn aim_point(&self) -> Vec3 {
        self.aim_point
    }
    /// SetUpVector: stored normalized as ChVector3::GetNormalized does,
    /// the X axis for a vector shorter than the smallest normal double.
    pub fn set_up_vector(&mut self, up: Vec3) -> Option<()> {
        if !up.is_finite() {
            return None;
        }
        let len = (up.x * up.x + up.y * up.y + up.z * up.z).sqrt();
        self.up_vector = if len < f64::MIN_POSITIVE {
            Vec3::new(1., 0., 0.)
        } else {
            let s = 1. / len;
            Vec3::new(up.x * s, up.y * s, up.z * s)
        };
        Some(())
    }
    /// GetUpVector.
    pub fn up_vector(&self) -> Vec3 {
        self.up_vector
    }
    /// SetAngle in degrees: finite only.
    pub fn set_angle(&mut self, degrees: f64) -> Option<()> {
        degrees.is_finite().then(|| self.angle = degrees)
    }
    /// GetAngle in degrees.
    pub fn angle(&self) -> f64 {
        self.angle
    }
    /// SetFOV: finite only.
    pub fn set_fov(&mut self, fov: f64) -> Option<()> {
        fov.is_finite().then(|| self.fov = fov)
    }
    /// GetFOV.
    pub fn fov(&self) -> f64 {
        self.fov
    }
    /// SetHVratio: finite only.
    pub fn set_hv_ratio(&mut self, ratio: f64) -> Option<()> {
        ratio.is_finite().then(|| self.hv_ratio = ratio)
    }
    /// GetHVratio.
    pub fn hv_ratio(&self) -> f64 {
        self.hv_ratio
    }
    /// SetOrthographic.
    pub fn set_orthographic(&mut self, on: bool) {
        self.orthographic = on;
    }
    /// IsOrthographic.
    pub fn is_orthographic(&self) -> bool {
        self.orthographic
    }
    /// ChCamera::Update: the base class does nothing; a camera that
    /// follows its owner is placed by the caller.
    pub fn update(&mut self) {}
}

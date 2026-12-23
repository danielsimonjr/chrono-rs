//! Visualization mesh of SCMTerrain (SCMLoader::CreateVisualizationMesh and
//! UpdateMeshVertexCoordinates in SCMTerrain.cpp): one vertex per grid node,
//! two triangles per cell, white vertices until their node is modified, then
//! the colour of the selected plot quantity through a colour map.
//!
//! As in C++ the mesh is state: a vertex takes its colour when its node is
//! modified by a step (with the step's values), again at the start of the
//! next step (with the step's stress, elastic sinkage and plastic flow reset
//! to zero) and when [Grid::set_modified_nodes] sets it. A later plot type
//! does not recolour older vertices. Normals start as the face-averaged
//! normals of the initial surface (+Z of the terrain frame on a flat grid)
//! and, without wireframe, a modified vertex takes the average of the normals
//! of its six adjacent faces in the order of SCMLoader::GetMeshFaceIndices;
//! a vertex on the grid edge keeps its normal.
use super::Grid;
use crate::{
    color::{Color, Colormap},
    math::Vec3,
    surface::{ConnectedAsset, TriangleMesh},
};

/// Most vertices, and most triangles, of a mesh that [Grid::write_mesh]
/// writes: the limit of [ConnectedAsset::write_wavefront]. A 182 x 182 grid
/// (65,522 triangles) is the largest square one.
pub const MAX_MESH_ELEMENTS: usize = 1 << 16;

/// Quantity that colours modified vertices (SCMTerrain::DataPlotType, same order).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum PlotType {
    /// No colouring: vertices keep their colour.
    #[default]
    None = 0,
    /// Current level in metres.
    Level,
    /// Reference level of sinkage in metres.
    LevelInitial,
    /// Total sinkage of the last contact in metres.
    Sinkage,
    /// Elastic sinkage in metres.
    SinkageElastic,
    /// Plastic sinkage in metres.
    SinkagePlastic,
    /// Plastic flow rate of the step in metres per second.
    StepPlasticFlow,
    /// Normal pressure in pascals.
    Pressure,
    /// Yield pressure in pascals.
    PressureYield,
    /// Soil shear stress of the last contact in pascals (before any
    /// contactable material blend).
    Shear,
    /// Janosi shear displacement in metres.
    KJanosi,
    /// Red where the node is loaded, blue elsewhere.
    IsTouched,
    /// Red where loaded, black in the erosion domain, white elsewhere.
    IslandId,
    /// Bulldozing remainder material in metres.
    MassRemainder,
}

impl PlotType {
    /// The type of a C++ enumerator value, 0 to 13.
    pub fn from_index(index: u32) -> Option<Self> {
        use PlotType::*;
        [
            None,
            Level,
            LevelInitial,
            Sinkage,
            SinkageElastic,
            SinkagePlastic,
            StepPlasticFlow,
            Pressure,
            PressureYield,
            Shear,
            KJanosi,
            IsTouched,
            IslandId,
            MassRemainder,
        ]
        .get(index as usize)
        .copied()
    }
}

/// Plot and appearance settings of the mesh. Defaults follow SCMLoader:
/// no plot, range 0 to 0.2, the jet map, white, no texture, wireframe.
#[derive(Clone, Debug, PartialEq)]
pub struct VisualSettings {
    /// Plotted quantity.
    pub plot: PlotType,
    /// Value at the low end of the colour map.
    pub min: f64,
    /// Value at the high end of the colour map.
    pub max: f64,
    /// Colour map (ChColormap::Type).
    pub colormap: Colormap,
    /// Shape colour (SCMTerrain::SetColor).
    pub color: Color,
    /// Texture file and its X and Y scales (SCMTerrain::SetTexture).
    pub texture: Option<(String, f32, f32)>,
    /// Render as wireframe (SCMTerrain::SetMeshWireframe).
    pub wireframe: bool,
}

impl Default for VisualSettings {
    fn default() -> Self {
        Self {
            plot: PlotType::None,
            min: 0.,
            max: 0.2,
            colormap: Colormap::Jet,
            color: Color::WHITE,
            texture: None,
            wireframe: true,
        }
    }
}

// Per-node mesh state; quantities the grid cells do not keep.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Visual {
    pub(super) settings: VisualSettings,
    pub(super) colors: Vec<[f32; 3]>,
    pub(super) normals: Vec<Vec3>,
    pub(super) sinkage: Vec<f64>,
    pub(super) tau: Vec<f64>,
}

impl Grid {
    /// Create (or with `false` drop) the visualization mesh, as the
    /// `visualization_mesh` argument of the SCMTerrain constructor. A new
    /// mesh is white with the initial normals; enabling an existing mesh
    /// keeps it.
    pub fn enable_visualization_mesh(&mut self, on: bool) {
        if !on {
            self.visual = None;
        } else if self.visual.is_none() {
            let n = self.state.cells.len();
            let mut visual = Visual {
                settings: VisualSettings::default(),
                colors: vec![[1.; 3]; n],
                normals: vec![Vec3::Z; n],
                sinkage: vec![0.; n],
                tau: vec![0.; n],
            };
            if self.initial.is_some() {
                let initial = |k: usize| self.vertex_local(k, self.initial_level(k));
                for (i, normal) in visual.normals.iter_mut().enumerate() {
                    *normal = self.face_normal(&initial, i);
                }
            }
            self.visual = Some(Box::new(visual));
        }
    }

    /// Mesh settings, or None without a mesh.
    pub fn visual_settings(&self) -> Option<&VisualSettings> {
        self.visual.as_ref().map(|v| &v.settings)
    }

    /// Replace the mesh settings (SCMTerrain::SetPlotType, SetColormap,
    /// SetColor, SetTexture and SetMeshWireframe). Returns false without a
    /// mesh, for a plot range that is not finite, a colour component that
    /// is not finite or a texture with an empty name or non-finite scale,
    /// leaving the settings unchanged. Vertices keep their colours.
    pub fn set_visual_settings(&mut self, settings: VisualSettings) -> bool {
        let valid = settings.min.is_finite()
            && settings.max.is_finite()
            && [settings.color.r, settings.color.g, settings.color.b]
                .iter()
                .all(|c| c.is_finite())
            && settings
                .texture
                .as_ref()
                .is_none_or(|(name, sx, sy)| !name.is_empty() && sx.is_finite() && sy.is_finite());
        match &mut self.visual {
            Some(visual) if valid => {
                visual.settings = settings;
                true
            }
            _ => false,
        }
    }

    // Terrain-local vertex of node i at level z.
    fn vertex_local(&self, i: usize, z: f64) -> Vec3 {
        Vec3 { z, ..self.point(i) }
    }

    // Faces of the cell whose lower-left node is v0, as C++ lists them.
    fn cell_faces(&self, v0: usize) -> [[usize; 3]; 2] {
        let n = self.columns;
        [[v0, v0 + 1, v0 + n + 1], [v0, v0 + n + 1, v0 + n]]
    }

    // Average of the unit normals of the faces around node i.
    fn face_normal(&self, position: &dyn Fn(usize) -> Vec3, i: usize) -> Vec3 {
        let (c, r) = ((i % self.columns) as isize, (i / self.columns) as isize);
        let (mut sum, mut count) = (Vec3::ZERO, 0usize);
        for (dc, dr) in [(-1, -1), (0, -1), (-1, 0), (0, 0)] {
            let (cc, rr) = (c + dc, r + dr);
            if cc < 0 || rr < 0 || cc + 1 >= self.columns as isize || rr + 1 >= self.rows as isize {
                continue;
            }
            for f in self.cell_faces(rr as usize * self.columns + cc as usize) {
                if f.contains(&i) {
                    let [a, b, c] = f.map(position);
                    sum += (b - a).cross(c - a).normalized();
                    count += 1;
                }
            }
        }
        if count == 0 {
            Vec3::Z
        } else {
            sum / count as f64
        }
    }

    // UpdateMeshVertexNormal: the mean of the unit normals of the six faces
    // around node i, summed in the order of SCMLoader::GetMeshFaceIndices
    // (cells (i-1, j-1) both faces, (i-1, j) first, (i, j) both, (i, j-1)
    // second). None for a node on the grid edge: GetMeshFaceIndices returns
    // no face there and the C++ divides 0 by 0 (SCMTerrain.cpp:2183); the
    // port keeps the normal the node has.
    fn update_normal(&self, i: usize) -> Option<Vec3> {
        let n = self.columns;
        let (c, r) = (i % n, i / n);
        if c == 0 || r == 0 || c + 1 >= n || r + 1 >= self.rows {
            return None;
        }
        let position = |k: usize| self.vertex_local(k, self.state.cells[k].level);
        let cell = |c: usize, r: usize| self.cell_faces(r * n + c);
        let faces = [
            cell(c - 1, r - 1)[0],
            cell(c - 1, r - 1)[1],
            cell(c - 1, r)[0],
            cell(c, r)[0],
            cell(c, r)[1],
            cell(c, r - 1)[1],
        ];
        // ChVector3::Normalize scales by 1 / length (unit X for a zero
        // vector) and operator/= scales by 1 / 6, as here.
        let mut sum = Vec3::ZERO;
        for f in faces {
            let [a, b, c] = f.map(position);
            let v = (b - a).cross(c - a);
            let length = (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
            sum += if length < f64::MIN_POSITIVE {
                Vec3::X
            } else {
                v * (1. / length)
            };
        }
        Some(sum * (1. / 6.))
    }

    // The plotted value or colour of node i, or None to keep the colour.
    fn plot_color(&self, i: usize, erosion: bool) -> Option<[f32; 3]> {
        let visual = self.visual.as_ref()?;
        let s = &visual.settings;
        let cell = &self.state.cells[i];
        let value = match s.plot {
            PlotType::None => return None,
            PlotType::Level => cell.level,
            PlotType::LevelInitial => self.reference_level(i),
            PlotType::Sinkage => visual.sinkage[i],
            PlotType::SinkageElastic => cell.stress.elastic_sinkage,
            PlotType::SinkagePlastic => cell.history.plastic_sinkage,
            PlotType::StepPlasticFlow => cell.stress.plastic_flow,
            PlotType::Pressure => cell.stress.pressure,
            PlotType::PressureYield => cell.history.yield_pressure,
            PlotType::Shear => visual.tau[i],
            PlotType::KJanosi => cell.history.shear_displacement,
            PlotType::MassRemainder => self.movement.get(i).map_or(0., |m| m.remainder),
            PlotType::IsTouched => {
                return Some(if cell.stress.pressure > 0. {
                    [1., 0., 0.]
                } else {
                    [0., 0., 1.]
                });
            }
            PlotType::IslandId => {
                let mut color = [1.; 3];
                if erosion {
                    color = [0.; 3];
                }
                if cell.stress.pressure > 0. {
                    color = [1., 0., 0.];
                }
                return Some(color);
            }
        };
        let c = s.colormap.sample_range(value, s.min, s.max);
        Some([c.r, c.g, c.b])
    }

    // UpdateMeshVertexCoordinates and, without wireframe, UpdateMeshVertexNormal.
    pub(super) fn refresh_vertex(&mut self, i: usize, erosion: bool) {
        let color = self.plot_color(i, erosion);
        let normal = match &self.visual {
            Some(v) if !v.settings.wireframe => self.update_normal(i),
            _ => None,
        };
        if let Some(visual) = &mut self.visual {
            if let Some(color) = color {
                visual.colors[i] = color;
            }
            if let Some(normal) = normal {
                visual.normals[i] = normal;
            }
        }
    }

    // A node record that SetModifiedNodes replaced: no stored sinkage or shear.
    pub(super) fn record_vertex(&mut self, i: usize) {
        if let Some(visual) = &mut self.visual {
            visual.sinkage[i] = 0.;
            visual.tau[i] = 0.;
        }
        self.refresh_vertex(i, false);
    }

    /// The visualization mesh in the world frame: positions at the node
    /// levels, normals, vertex colours, and UV coordinates spanning [0, 1]
    /// over the grid (SCMTerrain::GetMesh). None without a mesh or for a
    /// grid of one row or column.
    pub fn visualization_mesh(&self) -> Option<ConnectedAsset> {
        let visual = self.visual.as_ref()?;
        if self.columns < 2 || self.rows < 2 {
            return None;
        }
        let pose = self.placement();
        let n = self.state.cells.len();
        let vertices = (0..n)
            .map(|i| pose.transform_point(self.vertex_local(i, self.state.cells[i].level)))
            .collect();
        let mut faces = Vec::with_capacity(2 * (self.columns - 1) * (self.rows - 1));
        for r in 0..self.rows - 1 {
            for c in 0..self.columns - 1 {
                faces.extend(self.cell_faces(r * self.columns + c));
            }
        }
        let mut asset = ConnectedAsset::new(TriangleMesh::new(vertices, faces).ok()?);
        asset.normals = visual
            .normals
            .iter()
            .map(|&v| pose.rotation.rotate(v))
            .collect();
        asset.colors = visual.colors.clone();
        let (sx, sy) = (1. / (self.columns - 1) as f64, 1. / (self.rows - 1) as f64);
        asset.uv = (0..n)
            .map(|i| {
                [
                    (i % self.columns) as f64 * sx,
                    (i / self.columns) as f64 * sy,
                ]
            })
            .collect();
        Some(asset)
    }

    /// The mesh as Wavefront OBJ text (SCMTerrain::WriteMesh, through
    /// ChTriangleMeshConnected::WriteWavefront: positions and normals with
    /// six significant digits). None without a mesh or past
    /// [MAX_MESH_ELEMENTS] vertices or triangles.
    pub fn write_mesh(&self) -> Option<String> {
        let triangles = 2 * self.columns.saturating_sub(1) * self.rows.saturating_sub(1);
        if self.state.cells.len() > MAX_MESH_ELEMENTS || triangles > MAX_MESH_ELEMENTS {
            return None;
        }
        ConnectedAsset::write_wavefront(&[self.visualization_mesh()?])
    }
}

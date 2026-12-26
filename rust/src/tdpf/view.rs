//! What `ChTdpfVisualizationVSG` draws, without its window: the water surface
//! as a square grid that follows the waves of a [WaveField].
//! [WaveView::attach] and [WaveView::render] put it into a [Scene] of the
//! port's renderer.
use super::waves::WaveField;
use crate::{
    color::{Color, Colormap},
    cxx_text::general,
    math::Vec3,
    mbs_yaml::tdpf::TdpfVisual,
    render::{
        shapes::{self, Geometry, Segments},
        Material, Object, Scene,
    },
    surface::TriangleMesh,
};

/// Largest number of vertices along a side of the grid. The C++ has no limit.
pub const MAX_RESOLUTION: usize = 256;

/// `ChTdpfVisualizationVSG::ColorMode`: the quantity that colors the water
/// surface.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u32)]
pub enum ColorMode {
    #[default]
    None,
    /// Elevation (m).
    Height,
    /// Speed of the water at the surface (m/s).
    VelocityMag,
    /// One component of that velocity (m/s), with its sign.
    VelocityX,
    VelocityY,
    VelocityZ,
}

impl ColorMode {
    pub const ALL: [Self; 6] = [
        Self::None,
        Self::Height,
        Self::VelocityMag,
        Self::VelocityX,
        Self::VelocityY,
        Self::VelocityZ,
    ];

    /// `GetWaveMeshColorModeAsString`.
    pub fn name(self) -> &'static str {
        match self {
            Self::None => "None",
            Self::Height => "Height",
            Self::VelocityMag => "Velocity magnitude",
            Self::VelocityX => "Velocity component X",
            Self::VelocityY => "Velocity component Y",
            Self::VelocityZ => "Velocity component Z",
        }
    }
}

/// `WaveMesh`: the grid of the water surface and its colors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WaveMeshParams {
    /// `SetWaveMeshParams`: center and size (m) in the X-Y plane, and the
    /// number of vertices along each side.
    pub center: [f64; 2],
    pub size: [f64; 2],
    pub resolution: usize,
    /// `SetWaveMeshWireframe`.
    pub wireframe: bool,
    /// `SetWaveMeshColorMode`.
    pub mode: ColorMode,
    pub range: [f64; 2],
    /// `SetWaveMeshColormap`: 1 is solid.
    pub colormap: Colormap,
    pub opacity: f32,
}

impl Default for WaveMeshParams {
    fn default() -> Self {
        Self {
            center: [0.; 2],
            size: [100.; 2],
            resolution: 100,
            wireframe: false,
            mode: ColorMode::None,
            range: [0.; 2],
            colormap: Colormap::Blue,
            opacity: 1.,
        }
    }
}

impl WaveMeshParams {
    /// Whether the values are finite, the size positive, the resolution
    /// between 2 and [MAX_RESOLUTION] and the opacity between 0 and 1. A
    /// colored quantity needs a range that is not empty.
    pub fn valid(&self) -> bool {
        let finite = |v: &[f64; 2]| v.iter().all(|x| x.is_finite() && x.abs() <= 1e9);
        finite(&self.center)
            && finite(&self.size)
            && self.size.iter().all(|&s| s > 0.)
            && (2..=MAX_RESOLUTION).contains(&self.resolution)
            && self.range.iter().all(|v| v.is_finite())
            && (self.mode == ColorMode::None || self.range[0] != self.range[1])
            && (0.0..=1.0).contains(&self.opacity)
    }
}

/// `ChTdpfVisualizationVSG`: the settings and the water surface of the last
/// update.
#[derive(Clone, Debug)]
pub struct WaveView {
    params: WaveMeshParams,
    visible: bool,
    frequency: f64,
    last_update: f64,
    compiled_quirks: bool,
    mesh: TriangleMesh,
    colors: Vec<Color>,
    /// The alpha of the vertex colors, which multiplies the opacity.
    alpha: f32,
    // The mesh and the object in the scene.
    objects: Option<(usize, usize)>,
}

impl WaveView {
    /// `CreateWaveMesh`: a flat white surface, None for parameters that are
    /// not [valid](WaveMeshParams::valid). It is visible and follows the waves
    /// 30 times per second, as the header documents.
    pub fn new(params: WaveMeshParams) -> Option<Self> {
        if !params.valid() {
            return None;
        }
        let n = params.resolution;
        let step = params.size.map(|s| s * (1. / (n - 1) as f64));
        let at = |i: usize, axis: usize| {
            params.center[axis] + (i as f64 * step[axis] - 0.5 * params.size[axis])
        };
        let vertices: Vec<_> = (0..n * n)
            .map(|k| Vec3::new(at(k % n, 0), at(k / n, 1), 0.))
            .collect();
        let faces = (0..(n - 1) * n)
            .filter(|v| v % n != n - 1)
            .flat_map(|v| [[v, v + 1, v + n + 1], [v, v + n + 1, v + n]])
            .collect();
        Some(Self {
            params,
            visible: true,
            frequency: 30.,
            last_update: 0.,
            compiled_quirks: false,
            colors: vec![Color::WHITE; vertices.len()],
            mesh: TriangleMesh::new(vertices, faces).ok()?,
            alpha: 1.,
            objects: None,
        })
    }

    /// The view that `ChTdpfVisualizationVSG::Settings` describe on a grid,
    /// None for invalid settings.
    pub fn from_settings(s: &TdpfVisual, grid: WaveMeshParams) -> Option<Self> {
        let mut view = Self::new(WaveMeshParams {
            mode: match s.color_type {
                "NONE" => ColorMode::None,
                "HEIGHT" => ColorMode::Height,
                "VELOCITY" => ColorMode::VelocityMag,
                _ => return None,
            },
            range: s.range,
            colormap: *(Colormap::ALL.iter()).find(|m| m.type_name() == s.color_map)?,
            ..grid
        })?;
        view.set_update_frequency(s.update_fps).then_some(view)
    }

    /// The constructor as compiled: the surface starts hidden and follows the
    /// waves 20 times per second (`ChTdpfVisualizationVSG.cpp:141`), and from
    /// its first update on its opacity is 0.4 of the set one (`:441`).
    pub fn set_compiled_quirks(&mut self) {
        self.compiled_quirks = true;
        self.visible = false;
        self.frequency = 20.;
    }

    pub fn params(&self) -> &WaveMeshParams {
        &self.params
    }

    /// `SetWaveMeshVisibility`. A hidden surface does not follow the waves.
    pub fn set_visible(&mut self, visible: bool) {
        self.visible = visible;
    }

    pub fn is_visible(&self) -> bool {
        self.visible
    }

    /// `SetWaveMeshUpdateFrequency`: updates per second of simulated time.
    /// Returns false, unchanged, unless it is positive and finite.
    pub fn set_update_frequency(&mut self, frequency: f64) -> bool {
        let valid = frequency.is_finite() && frequency > 0.;
        if valid {
            self.frequency = frequency;
        }
        valid
    }

    /// The title and the range of the color bar, None while the surface is
    /// hidden.
    pub fn color_bar(&self) -> Option<(&'static str, [f64; 2])> {
        self.visible.then_some(("waves", self.params.range))
    }

    /// `OnRender`: move the surface to the waves at `time` (s) and color it.
    /// Returns false, unchanged, while the surface is hidden, before the next
    /// update is due and for waves that are not finite.
    pub fn update(&mut self, waves: &WaveField, time: f64) -> bool {
        let due = time - self.last_update >= 1. / self.frequency;
        if !self.visible || !time.is_finite() || !due {
            return false;
        }
        let WaveMeshParams { mode, range, .. } = self.params;
        let mut vertices = self.mesh.vertices().to_vec();
        let mut colors = self.colors.clone();
        for (p, color) in vertices.iter_mut().zip(&mut colors) {
            p.z = waves.elevation(*p, time);
            let velocity = match mode {
                ColorMode::None | ColorMode::Height => Vec3::ZERO,
                _ => waves.velocity(*p, time),
            };
            let value = match mode {
                ColorMode::None => continue,
                ColorMode::Height => p.z,
                ColorMode::VelocityMag => velocity.norm(),
                ColorMode::VelocityX => velocity.x,
                ColorMode::VelocityY => velocity.y,
                ColorMode::VelocityZ => velocity.z,
            };
            if !value.is_finite() {
                return false;
            }
            *color = self.params.colormap.sample_range(value, range[0], range[1]);
        }
        let faces = self.mesh.faces().to_vec();
        let Ok(mesh) = TriangleMesh::new(vertices, faces) else {
            return false;
        };
        self.mesh = mesh;
        self.colors = colors;
        self.last_update = time;
        if self.compiled_quirks {
            self.alpha = 0.4;
        }
        true
    }

    /// The grid of the last update.
    pub fn mesh(&self) -> &TriangleMesh {
        &self.mesh
    }

    /// `CreateTrimeshColShape`: separate corners for each triangle, with the
    /// normal of the triangle.
    pub fn geometry(&self) -> Geometry {
        let n = self.params.resolution;
        let mut g = shapes::soup(&self.mesh);
        for (uv, &v) in g.uv.iter_mut().zip(self.mesh.faces().as_flattened()) {
            let scale = 1. / n as f64;
            *uv = [v % n, v / n].map(|i| (i as f64 * scale) as f32);
        }
        g
    }

    /// The color of each corner of [WaveView::geometry]. The alpha holds the
    /// opacity.
    pub fn corner_colors(&self) -> Vec<[f32; 4]> {
        (self.mesh.faces().iter().flatten())
            .map(|&v| {
                let c = self.colors[v];
                [c.r, c.g, c.b, self.alpha * self.params.opacity]
            })
            .collect()
    }

    /// The edges of the triangles and the colors of their ends, for a
    /// wireframe.
    pub fn lines(&self) -> (Segments, Vec<[Color; 2]>) {
        let indices: Vec<_> = (self.mesh.faces().iter().flatten())
            .map(|&v| v as u32)
            .collect();
        let edges = shapes::edges(&indices);
        let ends = |e: &[u32; 2]| e.map(|v| self.mesh.vertices()[v as usize]);
        let colors = |e: &[u32; 2]| e.map(|v| self.colors[v as usize]);
        (
            edges.iter().map(ends).collect(),
            edges.iter().map(colors).collect(),
        )
    }

    fn add_objects(&self, scene: &mut Scene) -> Option<(usize, usize)> {
        let material = Material {
            opacity: self.params.opacity,
            ..Material::default()
        };
        let (mesh, material) = if self.params.wireframe {
            let (segments, colors) = self.lines();
            let material = Material {
                opacity: self.params.opacity,
                ..Material::unlit(Color::WHITE)
            };
            (scene.add_lines(&segments, &colors)?, material)
        } else {
            let colors: Vec<_> = self.solid_colors();
            (scene.add_geometry(&self.geometry(), &colors)?, material)
        };
        let material = scene.add_material(material)?;
        let object = scene.add_object(Object {
            visible: self.visible,
            ..Object::new(mesh, material)
        })?;
        Some((mesh, object))
    }

    // The scene multiplies the alpha of a vertex by the opacity of the material.
    fn solid_colors(&self) -> Vec<[f32; 4]> {
        let colors = self.corner_colors();
        colors.iter().map(|&[r, g, b, _]| [r, g, b, 1.]).collect()
    }

    /// `OnBindAssets`: add the surface to a scene, once. Returns false for a
    /// second call or a full scene.
    pub fn attach(&mut self, scene: &mut Scene) -> bool {
        if self.objects.is_none() {
            self.objects = scene.all_or_none(|scene| self.add_objects(scene));
            return self.objects.is_some();
        }
        false
    }

    /// `OnRender` for an attached scene: [WaveView::update], then the new
    /// vertices and the visibility. Returns false before [WaveView::attach] or
    /// when the scene refuses the data.
    pub fn render(&mut self, scene: &mut Scene, waves: &WaveField, time: f64) -> bool {
        let Some((mesh, object)) = self.objects else {
            return false;
        };
        let updated = self.update(waves, time);
        let done = !updated || {
            let drawn = if self.params.wireframe {
                let (segments, colors) = self.lines();
                scene.update_lines(mesh, &segments, &colors)
            } else {
                let g = self.geometry();
                scene.update_geometry(mesh, &g.positions, &g.normals, &self.solid_colors())
            };
            let id = scene.objects().get(object).map(|o| o.material);
            // A solid material of the C++ does not blend, whatever the alpha of the vertices.
            let opacity = match self.params.opacity {
                1. => 1.,
                opacity => self.alpha * opacity,
            };
            drawn
                && id.is_some_and(|id| {
                    let material = scene.materials()[id];
                    scene.set_material(
                        id,
                        Material {
                            opacity,
                            ..material
                        },
                    )
                })
        };
        done && scene.set_visible(object, self.visible)
    }
}

/// `ChTdpfVisualizationVSG::Settings::PrintInfo`.
pub fn settings_text(s: &TdpfVisual) -> String {
    let mode = match s.color_type {
        "HEIGHT" => ColorMode::Height,
        "VELOCITY" => ColorMode::VelocityMag,
        _ => ColorMode::None,
    };
    let [low, high] = s.range.map(|v| general(v, 6));
    format!(
        "TDPF visualization\n  wave color mode:       {}\n  colormap:              {}\n  \
         color data range:      {low}  {high}\n  mesh update frequency: {}\n",
        mode.name(),
        s.color_map,
        general(s.update_fps, 6)
    )
}

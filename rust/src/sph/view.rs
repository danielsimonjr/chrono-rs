//! What `ChSphVisualizationVSG` draws, without its window: four clouds of
//! markers with their colors and visibility, the box of the computational
//! domain and the active box of each body. [SphView::attach] and
//! [SphView::render] put them into a [Scene] of the port's renderer.
use super::{
    output::Counts,
    run::{System, MAX_MARKERS},
};
use std::collections::BTreeMap;

use crate::{
    color::{Color, Colormap},
    cxx_text::general,
    dem::view::{Component, VelocityColor},
    geometry::Aabb,
    math::{Frame, Quat, Vec3, Vec3f},
    mbs_yaml::sph::SphVisual,
    render::{shapes, symbols::box_edges, Material, Object, Particle, Scene},
};

/// Largest number of planes of one [MarkerPlanes].
pub const MAX_PLANES: usize = 64;

/// `ChSphVisualizationVSG::ParticleCloudTag`: the kind of a cloud of markers,
/// in the order in which the fluid system lists its markers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum CloudTag {
    Sph,
    BceWall,
    BceRigid,
    BceFlex,
}

impl CloudTag {
    pub const ALL: [Self; 4] = [Self::Sph, Self::BceWall, Self::BceRigid, Self::BceFlex];
}

/// `ChSphVisualizationVSG::ColorMode`: the quantity that colors the SPH
/// particles.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u32)]
pub enum ColorMode {
    /// One color, or a color of the caller.
    #[default]
    None,
    /// Height along a direction (m).
    Height,
    /// Speed (m/s).
    VelocityMag,
    /// Magnitude of one velocity component (m/s).
    VelocityX,
    VelocityY,
    VelocityZ,
    /// Density (kg/m^3).
    Density,
    /// Pressure (Pa).
    Pressure,
}

impl ColorMode {
    pub const ALL: [Self; 8] = [
        Self::None,
        Self::Height,
        Self::VelocityMag,
        Self::VelocityX,
        Self::VelocityY,
        Self::VelocityZ,
        Self::Density,
        Self::Pressure,
    ];

    fn component(self) -> Option<Component> {
        Some(match self {
            Self::VelocityMag => Component::Norm,
            Self::VelocityX => Component::X,
            Self::VelocityY => Component::Y,
            Self::VelocityZ => Component::Z,
            _ => return None,
        })
    }
}

/// The markers that the callbacks read, in f32 as the `Real` of the C++:
/// `pos` (m), `vel` (m/s) and `prop` (density in kg/m^3, pressure in Pa,
/// viscosity). Every kind of marker follows the one before it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Markers {
    pub positions: Vec<Vec3f>,
    pub velocities: Vec<Vec3f>,
    pub properties: Vec<Vec3f>,
    pub counts: Counts,
}

/// `ChSphVisualizationVSG::ParticleColorCallback`: the color of each SPH
/// particle.
pub trait MarkerColor {
    /// `GetTile`: the title of the color bar.
    fn title(&self) -> &str;
    /// `GetDataRange`: the values at both ends of the color bar.
    fn data_range(&self) -> [f64; 2];
    /// `GetColor` of particle `n`.
    fn color(&self, n: usize, markers: &Markers, colormap: Colormap) -> Color;
    /// `IsBimodal`: whether the color bar has two halves about its middle.
    fn is_bimodal(&self) -> bool {
        false
    }
    /// `DetermineColorMode`: the quantity, if it is one that the C++ also
    /// colors on the GPU.
    fn mode(&self) -> ColorMode {
        ColorMode::None
    }
}

/// `ParticleHeightColorCallback`, `ParticleVelocityColorCallback`,
/// `ParticleDensityColorCallback` and `ParticlePressureColorCallback`: the
/// color of one quantity within a range.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScalarColor {
    mode: ColorMode,
    range: [f64; 2],
    up: Vec3f,
    bimodal: bool,
}

impl ScalarColor {
    /// None for [ColorMode::None] or an end of the range that is not finite.
    pub fn new(mode: ColorMode, range: [f64; 2]) -> Option<Self> {
        (mode != ColorMode::None && range.iter().all(|v| v.is_finite())).then_some(Self {
            mode,
            range,
            up: Vec3::Z.into(),
            bimodal: false,
        })
    }

    /// The height along `up`, not normalized, as in the C++. None for a value
    /// that is not finite in f32.
    pub fn height(range: [f64; 2], up: Vec3) -> Option<Self> {
        let up = Vec3f::from(up);
        let color = Self::new(ColorMode::Height, range)?;
        (up.0.iter().all(|v| v.is_finite())).then_some(Self { up, ..color })
    }

    /// The pressure. A bimodal map takes the colors from its middle to its
    /// start for pressures from 0 to `range[0]`, and from its middle to its
    /// end for those from 0 to `range[1]`. It needs a range about zero: None
    /// otherwise. The C++ asserts the lower end only.
    pub fn pressure(range: [f64; 2], bimodal: bool) -> Option<Self> {
        let color = Self::new(ColorMode::Pressure, range)?;
        (!bimodal || range[0] < 0. && range[1] > 0.).then_some(Self { bimodal, ..color })
    }

    /// `ParticleHeightColorCallback::GetUpVector`: the direction of the
    /// height, +Z unless [ScalarColor::height] sets it.
    pub fn up_vector(&self) -> Vec3f {
        self.up
    }

    /// `ParticleVelocityColorCallback::GetComponent`, None for a quantity
    /// other than the velocity.
    pub fn component(&self) -> Option<Component> {
        self.mode.component()
    }

    /// The quantity of particle `n`, computed in f32.
    pub fn value(&self, n: usize, m: &Markers) -> f64 {
        if let Some(component) = self.component() {
            let range = self.range;
            return VelocityColor { range, component }.value(m.velocities[n]);
        }
        f64::from(match self.mode {
            ColorMode::Height => m.positions[n].dot(self.up),
            ColorMode::Density => m.properties[n].0[0],
            _ => m.properties[n].0[1],
        })
    }
}

impl MarkerColor for ScalarColor {
    fn title(&self) -> &str {
        match self.mode {
            ColorMode::Height => "Height",
            ColorMode::Density => "Density",
            ColorMode::Pressure => "Pressure",
            _ => "Velocity",
        }
    }
    fn data_range(&self) -> [f64; 2] {
        self.range
    }
    fn color(&self, n: usize, markers: &Markers, colormap: Colormap) -> Color {
        let v = self.value(n, markers);
        let [low, high] = self.range;
        if !self.bimodal {
            return colormap.sample_range(v, low, high);
        }
        // The factor is an f32 in the C++.
        let factor = |end: f64| f64::from((v / end) as f32);
        colormap.sample(if v < 0. {
            0.5 * (1. - factor(low))
        } else {
            0.5 * (1. + factor(high))
        })
    }
    fn is_bimodal(&self) -> bool {
        self.bimodal
    }
    fn mode(&self) -> ColorMode {
        self.mode
    }
}

/// `MarkerPlanesVisibilityCallback`: planes (point, normal) that hide markers.
#[derive(Clone, Debug, PartialEq)]
pub struct MarkerPlanes {
    planes: Vec<(Vec3, Vec3)>,
    all: bool,
}

impl MarkerPlanes {
    /// With `all` false (`Mode::ANY`) a marker in front of any plane is
    /// hidden. With `all` true (`Mode::ALL`) only a marker in front of every
    /// plane is hidden. None for more than [MAX_PLANES] planes or a value
    /// that is not finite.
    pub fn new(planes: Vec<(Vec3, Vec3)>, all: bool) -> Option<Self> {
        (planes.len() <= MAX_PLANES && planes.iter().all(|(p, n)| p.is_finite() && n.is_finite()))
            .then_some(Self { planes, all })
    }

    /// `get`: whether the marker at `p` (m) is drawn.
    pub fn shows(&self, p: Vec3f) -> bool {
        let behind = |&(point, normal): &(Vec3, Vec3)| (Vec3::from(p) - point).dot(normal) <= 0.;
        if self.all {
            self.planes.iter().any(behind)
        } else {
            self.planes.iter().all(behind)
        }
    }
}

/// Whether to show a marker, from its number and the positions of its cloud.
pub type MarkerFilter = dyn Fn(usize, &[Vec3f]) -> bool;

/// `MarkerVisibilityCallback`: whether to draw a marker.
pub enum MarkerVisibility {
    Planes(MarkerPlanes),
    /// A function of the number of the marker in its cloud and the positions
    /// of that cloud.
    Function(Box<MarkerFilter>),
}

/// The active box of a body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ActiveBox {
    /// Position of the body (m).
    pub body: Vec3,
    /// `SetActiveDomainBody`: the box about the body (m).
    pub bounds: Aabb,
    /// The tag that [SphView::set_active_box_visibility] takes.
    pub tag: i32,
}

/// What the view reads from the fluid system at each image.
#[derive(Clone, Debug, PartialEq)]
pub struct SphState {
    pub markers: Markers,
    /// `GetInitialSpacing` (m).
    pub spacing: f64,
    /// `GetSimTime` and the free flow duration (s).
    pub time: f64,
    pub free_flow_duration: f64,
    /// `GetComputationalDomain` (m).
    pub domain: Aabb,
    pub bodies: Vec<ActiveBox>,
}

impl SphState {
    /// The state of a fluid system; the tag of a body is its index.
    pub fn of(system: &System) -> Self {
        let (state, config) = (system.state(), system.config());
        let single = |v: &[Vec3]| v.iter().map(|&p| p.into()).collect();
        let property = |p: &[f64; 4]| Vec3f([p[0] as f32, p[1] as f32, p[2] as f32]);
        Self {
            markers: Markers {
                positions: single(&state.position),
                velocities: single(&state.velocity),
                properties: state.rho_pres_mu.iter().map(property).collect(),
                counts: system.counts(),
            },
            spacing: config.d0,
            time: system.time(),
            free_flow_duration: system.free_flow_duration(),
            domain: Aabb {
                min: config.domain_min,
                max: config.domain_max,
            },
            bodies: system.active_boxes(),
        }
    }

    /// Whether the state is finite and its lists agree.
    pub fn valid(&self) -> bool {
        let m = &self.markers;
        let finite = |v: &[Vec3f]| v.iter().flat_map(|p| p.0).all(f32::is_finite);
        let box_ok = |b: &Aabb| b.min.is_finite() && b.max.is_finite() && !b.is_inverted();
        m.counts.total() == Some(m.positions.len())
            && m.positions.len() <= MAX_MARKERS
            && m.velocities.len() == m.positions.len()
            && m.properties.len() == m.positions.len()
            && [&m.positions, &m.velocities, &m.properties]
                .iter()
                .all(|v| finite(v))
            && self.spacing.is_finite()
            && self.spacing > 0.
            && self.time.is_finite()
            && self.free_flow_duration.is_finite()
            && box_ok(&self.domain)
            && (self.bodies.iter()).all(|b| b.body.is_finite() && box_ok(&b.bounds))
    }
}

/// One wire box of the image.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WireBox {
    /// -1 for the computational domain.
    pub tag: i32,
    pub frame: Frame,
    pub half_size: Vec3,
    pub color: Color,
    pub visible: bool,
}

/// `ChSphVisualizationVSG`: the settings of the image.
pub struct SphView {
    shown: [bool; 4],
    colors: [Color; 4],
    box_color: Color,
    boxes: bool,
    /// `SetActiveBoxVisibility` of single boxes, the last call last.
    box_visibility: BTreeMap<i32, bool>,
    color: Option<Box<dyn MarkerColor>>,
    colormap: Colormap,
    colormap_gui: bool,
    sph_visibility: Option<MarkerVisibility>,
    bce_visibility: Option<MarkerVisibility>,
    frame: Option<Frame>,
    // The four clouds, and one object for each box.
    objects: Option<([usize; 4], Vec<usize>)>,
}

impl Default for SphView {
    fn default() -> Self {
        Self {
            shown: [true, false, true, true],
            colors: [
                Color::new(0.10, 0.40, 0.65),
                Color::new(0.65, 0.30, 0.03),
                Color::new(0.10, 0.60, 0.30),
                Color::new(0.40, 0.10, 0.65),
            ],
            box_color: Color::WHITE,
            boxes: false,
            box_visibility: BTreeMap::new(),
            color: None,
            colormap: Colormap::Jet,
            colormap_gui: true,
            sph_visibility: None,
            bce_visibility: None,
            frame: None,
            objects: None,
        }
    }
}

impl SphView {
    /// The colors that the constructor of the C++ gives the markers on rigid
    /// and on flexible bodies (`ChSphVisualizationVSG.cpp:187-188`). The
    /// header documents (0.10, 0.60, 0.30) and (0.40, 0.10, 0.65), which are
    /// the defaults here.
    pub const COMPILED_BODY_COLORS: [Color; 2] =
        [Color::new(0.10, 1., 0.30), Color::new(1., 1., 0.4)];

    /// The documented defaults: SPH particles and the markers on bodies and
    /// meshes in one color each, the walls and the boxes hidden.
    pub fn new() -> Self {
        Self::default()
    }

    /// The view that `ChSphVisualizationVSG::Settings` describe, None for
    /// settings that [ScalarColor] or [MarkerPlanes] reject.
    pub fn from_settings(s: &SphVisual) -> Option<Self> {
        let mut view = Self {
            shown: [
                s.sph_markers,
                s.bndry_bce_markers,
                s.rigid_bce_markers,
                s.flex_bce_markers,
            ],
            boxes: s.active_boxes,
            colormap: *(Colormap::ALL.iter()).find(|m| m.type_name() == s.color_map)?,
            ..Self::default()
        };
        let range = s.color_range;
        view.color = match s.color_type {
            "NONE" => None,
            kind => Some(Box::new(match kind {
                "HEIGHT" => ScalarColor::height(range?, s.color_up)?,
                "VELOCITY" => ScalarColor::new(ColorMode::VelocityMag, range?)?,
                "DENSITY" => ScalarColor::new(ColorMode::Density, range?)?,
                "PRESSURE" => ScalarColor::pressure(range?, s.bimodal)?,
                _ => return None,
            })),
        };
        if !s.planes.is_empty() {
            let planes = MarkerPlanes::new(s.planes.clone(), s.planes_all)?;
            let of = |on: bool| on.then(|| MarkerVisibility::Planes(planes.clone()));
            view.sph_visibility = of(s.planes_sph);
            view.bce_visibility = of(s.planes_bce);
        }
        Some(view)
    }

    /// `EnableFluidMarkers`, `EnableBoundaryMarkers`, `EnableRigidBodyMarkers`
    /// and `EnableFeaMeshMarkers`.
    pub fn enable_markers(&mut self, kind: CloudTag, on: bool) {
        self.shown[kind as usize] = on;
    }

    /// Whether the markers of a kind are drawn.
    pub fn markers_enabled(&self, kind: CloudTag) -> bool {
        self.shown[kind as usize]
    }

    /// `SetColorFluidMarkers`, `SetColorBoundaryMarkers`,
    /// `SetColorRigidBodyMarkers` and `SetColorFeaMeshMarkers`. The C++ stores
    /// the color of the fluid and then draws the default one
    /// (`ChSphVisualizationVSG.cpp:269`).
    pub fn set_marker_color(&mut self, kind: CloudTag, color: Color) {
        self.colors[kind as usize] = color;
    }

    /// `SetSPHColorCallback`, or None for one color.
    pub fn set_sph_color(&mut self, color: Option<Box<dyn MarkerColor>>, colormap: Colormap) {
        self.color = color;
        self.colormap = colormap;
    }

    /// `GetColormapType` and `GetColormap`.
    pub fn colormap(&self) -> Colormap {
        self.colormap
    }

    /// `DetermineColorMode`.
    pub fn color_mode(&self) -> ColorMode {
        self.color.as_ref().map_or(ColorMode::None, |c| c.mode())
    }

    /// `EnableColormapGUI`.
    pub fn enable_color_bar(&mut self, on: bool) {
        self.colormap_gui = on;
    }

    /// The callback whose title, range and halves the color bar shows, None
    /// without a color bar.
    pub fn color_bar(&self) -> Option<&dyn MarkerColor> {
        self.color.as_deref().filter(|_| self.colormap_gui)
    }

    /// `SetSPHVisibilityCallback`, None for all particles.
    pub fn set_sph_visibility(&mut self, visibility: Option<MarkerVisibility>) {
        self.sph_visibility = visibility;
    }

    /// `SetBCEVisibilityCallback`, None for all markers. It applies to the
    /// walls only, as in the C++.
    pub fn set_bce_visibility(&mut self, visibility: Option<MarkerVisibility>) {
        self.bce_visibility = visibility;
    }

    /// `SetMarkersFrame`: the frame in which the positions and the boxes
    /// stand, None for the absolute frame. Velocities keep their axes. Returns
    /// false, unchanged, for a frame that is not finite.
    pub fn set_markers_frame(&mut self, frame: Option<Frame>) -> bool {
        let valid = frame.is_none_or(|f| f.position.is_finite() && f.rotation.is_finite());
        if valid {
            self.frame = frame;
        }
        valid
    }

    /// Whether to draw the box of the domain and those of the bodies, and
    /// their color. The panel of the C++ is the only caller that sets the
    /// first, and nothing changes the color there.
    pub fn enable_active_boxes(&mut self, on: bool, color: Color) {
        self.boxes = on;
        self.box_color = color;
        self.box_visibility.clear();
    }

    /// `SetActiveBoxVisibility`: show or hide the boxes with a tag, or all
    /// boxes for -1.
    pub fn set_active_box_visibility(&mut self, visible: bool, tag: i32) {
        if tag == -1 {
            self.boxes = visible;
            self.box_visibility.clear();
        } else {
            self.box_visibility.insert(tag, visible);
        }
    }

    /// The radius (m) of the spheres of a kind: half of the marker spacing
    /// for SPH particles and a quarter for boundary markers.
    pub fn marker_radius(kind: CloudTag, spacing: f64) -> f64 {
        spacing / if kind == CloudTag::Sph { 2. } else { 4. }
    }

    /// The clouds in the order of [CloudTag::ALL], None for an invalid state.
    pub fn clouds(&self, state: &SphState) -> Option<[Vec<Particle>; 4]> {
        if !state.valid() {
            return None;
        }
        let mut markers = std::borrow::Cow::Borrowed(&state.markers);
        if let Some(frame) = self.frame {
            for p in &mut markers.to_mut().positions {
                *p = frame.transform_point((*p).into()).into();
            }
        }
        let c = state.markers.counts;
        let mut rest = markers.positions.as_slice();
        let mut cloud = |kind: CloudTag, count: usize| {
            let (positions, tail) = rest.split_at(count);
            rest = tail;
            let (color, visibility) = match kind {
                CloudTag::Sph => (self.color.as_ref(), self.sph_visibility.as_ref()),
                CloudTag::BceWall => (None, self.bce_visibility.as_ref()),
                _ => (None, None),
            };
            let radius = Self::marker_radius(kind, state.spacing);
            let sphere = |(n, &p): (usize, &Vec3f)| Particle {
                frame: Frame::new(p.into(), Quat::IDENTITY),
                color: color.map_or(self.colors[kind as usize], |c| {
                    c.color(n, &markers, self.colormap)
                }),
                scale: Vec3::splat(radius),
                visible: match visibility {
                    None => true,
                    Some(MarkerVisibility::Planes(planes)) => planes.shows(p),
                    Some(MarkerVisibility::Function(f)) => f(n, positions),
                },
            };
            positions.iter().enumerate().map(sphere).collect()
        };
        Some([
            cloud(CloudTag::Sph, c.fluid),
            cloud(CloudTag::BceWall, c.walls),
            cloud(CloudTag::BceRigid, c.bodies),
            cloud(CloudTag::BceFlex, c.meshes),
        ])
    }

    /// The box of the domain, then that of each body, with the axes of the
    /// absolute frame about the position of the body. The boxes of the bodies
    /// stay hidden during the free flow phase, when no particle sleeps.
    pub fn wire_boxes(&self, state: &SphState) -> Vec<WireBox> {
        let suspended = state.time < state.free_flow_duration;
        let at = |origin: Vec3, bounds: Aabb, tag, color| {
            let frame = Frame::new(origin + bounds.center(), Quat::IDENTITY);
            let single = self.box_visibility.get(&tag);
            WireBox {
                tag,
                frame: self.frame.map_or(frame, |f| f * frame),
                half_size: bounds.size() * 0.5,
                color,
                visible: *single.unwrap_or(&self.boxes) && (tag == -1 || !suspended),
            }
        };
        let green = Color::new(0., 1., 0.);
        let domain = at(Vec3::ZERO, state.domain, -1, self.box_color.mix(green));
        let bodies = (state.bodies.iter()).map(|b| at(b.body, b.bounds, b.tag, self.box_color));
        std::iter::once(domain).chain(bodies).collect()
    }

    /// `OnInitialize` and `OnBindAssets`: add the clouds and the boxes to a
    /// scene, once. Returns false for a second call, an invalid state or a
    /// full scene.
    pub fn attach(&mut self, scene: &mut Scene, state: &SphState) -> bool {
        if self.objects.is_some() || !state.valid() {
            return false;
        }
        self.objects = scene.all_or_none(|scene| self.add_objects(scene, state));
        self.objects.is_some()
    }

    fn add_objects(&self, scene: &mut Scene, state: &SphState) -> Option<([usize; 4], Vec<usize>)> {
        let material = scene.add_material(Material::default())?;
        let sphere = scene.add_geometry(&shapes::unit_sphere(12), &[])?;
        let mut clouds = [0; 4];
        for id in &mut clouds {
            *id = scene.add_object(Object::new(sphere, material))?;
        }
        let edges = box_edges(Vec3::splat(-1.), Vec3::splat(1.));
        let edges = scene.add_lines(&edges, &[])?;
        let boxes = (self.wire_boxes(state).iter())
            .map(|b| {
                let material = scene.add_material(Material {
                    line_width: 2.,
                    ..Material::unlit(b.color)
                })?;
                scene.add_object(Object {
                    visible: b.visible,
                    casts_shadow: false,
                    ..Object::new(edges, material).at(b.frame, b.half_size)
                })
            })
            .collect::<Option<_>>()?;
        Some((clouds, boxes))
    }

    /// `OnRender`: update an attached scene. Returns false before
    /// [SphView::attach], for an invalid state or another number of bodies.
    pub fn render(&self, scene: &mut Scene, state: &SphState) -> bool {
        let Some((ids, boxes)) = &self.objects else {
            return false;
        };
        let wires = self.wire_boxes(state);
        let Some(clouds) = self.clouds(state).filter(|_| wires.len() == boxes.len()) else {
            return false;
        };
        let mut done = true;
        for ((&id, particles), shown) in ids.iter().zip(clouds).zip(self.shown) {
            done &= scene.set_particles(id, particles) && scene.set_visible(id, shown);
        }
        for (&id, b) in boxes.iter().zip(wires) {
            let Some(&object) = scene.objects().get(id) else {
                return false;
            };
            let object = Object {
                visible: b.visible,
                ..object.at(b.frame, b.half_size)
            };
            done &= scene.set_object(id, object);
        }
        done
    }
}

/// `ChSphVisualizationVSG::Settings::PrintInfo`.
pub fn settings_text(s: &SphVisual) -> String {
    let mut text = String::from("SPH visualization\n");
    for (name, on) in [
        ("SPH particles:      ", s.sph_markers),
        ("BCE boundary:       ", s.bndry_bce_markers),
        ("BCE rigid solids:   ", s.rigid_bce_markers),
        ("BCE flexible solids:", s.flex_bce_markers),
        ("active boxes:       ", s.active_boxes),
    ] {
        text += &format!("  render {name} {}\n", u8::from(on));
    }
    if let Some([smoothing, cube, threshold]) = s.splashsurf.map(|p| p.map(|v| general(v, 6))) {
        text += "  splashsurf parameters\n";
        text += &format!("    smoothing length used for the SPH kernel: {smoothing}\n");
        text += &format!("    cube edge length used for marching cubes: {cube}\n");
        text += &format!("    isosurface threshold for the density:     {threshold}\n");
    }
    text
}

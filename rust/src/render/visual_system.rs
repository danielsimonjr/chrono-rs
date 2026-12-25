// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChVisualSystem: the state of a run-time visualization system as plain records that a
//! three.js or Babylon.js scene, or [super::Scene], takes. It holds the attached systems with
//! their counters, the item bindings, the cameras, the grids, the visualization-only models, the
//! sky mode, the frames of the current image, the image output and the real-time factors. It
//! opens no window and draws nothing: the host owns the loop, the clock and the canvas.
//!
//! Every method that can refuse its input returns None or false and leaves the state unchanged.
use crate::{
    color::Color,
    math::{Frame, Vec3},
    physics::System,
};
use std::collections::BTreeMap;

/// Most attached systems, cameras or grids of one visual system.
pub const MAX_SYSTEMS: usize = 1024;
/// Most item bindings, visualization-only models or frames of one image.
pub const MAX_RECORDS: usize = 100_000;
/// Most bytes of a file or folder name.
pub const MAX_NAME: usize = 4096;
/// Most lines of a grid in one direction.
pub const MAX_GRID_LINES: u32 = 10_000;

/// `ChVisualSystem::Type`. The renderer of this crate replaces all of them, so the type is a
/// label that a reader of a model file can keep.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum SystemType {
    Irrlicht,
    Vsg,
    OptiX,
    #[default]
    None,
}

impl SystemType {
    /// In the order of the C++ enumeration.
    pub const ALL: [Self; 4] = [Self::Irrlicht, Self::Vsg, Self::OptiX, Self::None];

    /// The name of the C++ enumerator.
    pub fn name(self) -> &'static str {
        match self {
            Self::Irrlicht => "IRRLICHT",
            Self::Vsg => "VSG",
            Self::OptiX => "OptiX",
            Self::None => "NONE",
        }
    }
}

/// `SkyMode`: the geometry that carries the sky texture.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum SkyMode {
    /// A textured half-sphere.
    Dome,
    /// A textured cube.
    Box,
    /// No sky texture.
    #[default]
    None,
}

impl SkyMode {
    /// In the order of the C++ enumeration.
    pub const ALL: [Self; 3] = [Self::Dome, Self::Box, Self::None];

    /// The name of the C++ enumerator.
    pub fn name(self) -> &'static str {
        match self {
            Self::Dome => "DOME",
            Self::Box => "BOX",
            Self::None => "NONE",
        }
    }
}

/// What a visual system reads from an attached ChSystem.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SystemInfo {
    /// `GetChTime` in s.
    pub time: f64,
    /// `ChSystem::GetRTF`: wall clock time of the last step over its simulated time.
    pub rtf: f64,
    /// `GetNumBodiesActive`: neither fixed nor asleep.
    pub bodies: u32,
    /// `GetNumLinksActive`.
    pub links: u32,
    pub meshes: u32,
    /// `GetNumShafts`: neither fixed nor asleep.
    pub shafts: u32,
    /// `GetNumCoordsVelLevel`.
    pub states: u32,
    /// `GetNumConstraints`: the scalar constraints of the links and of the contacts.
    pub constraints: u32,
    pub contacts: u32,
}

impl SystemInfo {
    /// The time, the active bodies, the links and the shafts of a rigid `system`, with six
    /// velocity coordinates for each active body and one for each active shaft. The rigid world
    /// has no FEA mesh. The caller sets the contacts, which need a collision pass
    /// ([System::contacts]), the constraints and the real-time factor of its own clock.
    pub fn from_system(system: &System) -> Self {
        let count = |n: usize| u32::try_from(n).unwrap_or(u32::MAX);
        let (bodies, shafts) = (system.body_counts().active, system.shaft_counts().shafts);
        Self {
            time: system.time(),
            bodies: count(bodies),
            links: count(system.link_count()),
            shafts: count(shafts),
            states: count(bodies.saturating_mul(6).saturating_add(shafts)),
            ..Self::default()
        }
    }

    fn valid(&self) -> bool {
        self.time.is_finite() && self.rtf.is_finite() && self.rtf >= 0.
    }
}

/// A camera of the scene: its place and its look-at point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraPose {
    pub position: Vec3,
    pub target: Vec3,
}

/// The parameters of `AddGrid`: lines in the XY plane of `frame`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Grid {
    /// Spacing in the x and y directions in m.
    pub step: [f64; 2],
    /// Number of divisions in the x and y directions.
    pub divisions: [u32; 2],
    pub frame: Frame,
    pub color: Color,
}

/// What `AddVisualModel` shows: a whole model or a model of one shape. The number is the ID that
/// the host gave to the model or shape, such as an index in [crate::assets::VisualModel].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Content {
    Model(u32),
    Shape(u32),
}

/// A visual model that belongs to no physics item.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SceneModel {
    pub content: Content,
    pub frame: Frame,
}

/// The visual model of one physics item of an attached system.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Binding {
    /// Index of the attached system.
    pub system: u32,
    /// Handle of the physics item in that system.
    pub item: u32,
    /// ID of the visual model that the host draws at the pose of the item.
    pub model: u32,
}

/// A reference frame of `RenderFrame`, drawn as three axes of `length` in the current image.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameAxes {
    pub frame: Frame,
    /// Length of an axis in m.
    pub length: f64,
}

/// `SetImageOutput` and `SetImageOutputDirectory`, and the fields `write_images` and `image_dir`
/// of the C++ settings.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ImageOutput {
    pub enabled: bool,
    pub directory: String,
}

impl Default for ImageOutput {
    fn default() -> Self {
        Self {
            enabled: false,
            directory: ".".into(),
        }
    }
}

/// ChVisualSystem.
#[derive(Clone, Debug)]
pub struct VisualSystem {
    /// `ChVisualSystem::Type`, a label.
    pub kind: SystemType,
    pub sky: SkyMode,
    /// `SetVerbose`: whether the host should report on initialization.
    pub verbose: bool,
    initialized: bool,
    quit: bool,
    in_scene: bool,
    background: Color,
    systems: Vec<(u64, SystemInfo)>,
    bindings: BTreeMap<(u32, u32), u32>,
    cameras: Vec<CameraPose>,
    active_camera: usize,
    grids: Vec<Grid>,
    models: Vec<SceneModel>,
    frames: Vec<FrameAxes>,
    cog_axes: Option<f64>,
    images: ImageOutput,
    image_request: Option<String>,
    frame_number: u32,
    rtf: f64,
    clock: Option<f64>,
    last_time: f64,
}

impl Default for VisualSystem {
    fn default() -> Self {
        Self {
            kind: SystemType::default(),
            sky: SkyMode::default(),
            verbose: false,
            initialized: false,
            quit: false,
            in_scene: false,
            background: Color::new(0.10, 0.20, 0.30),
            systems: Vec::new(),
            bindings: BTreeMap::new(),
            cameras: Vec::new(),
            active_camera: 0,
            grids: Vec::new(),
            models: Vec::new(),
            frames: Vec::new(),
            cog_axes: None,
            images: ImageOutput::default(),
            image_request: None,
            frame_number: 0,
            rtf: 0.,
            clock: None,
            last_time: 0.,
        }
    }
}

fn unit(frame: Frame) -> Option<Frame> {
    (frame.position.is_finite() && frame.rotation.norm().is_normal())
        .then(|| Frame::new(frame.position, frame.rotation))
}

fn valid_color(c: Color) -> bool {
    [c.r, c.g, c.b].iter().all(|x| (0. ..=1.).contains(x))
}

fn valid_name(name: &str) -> bool {
    !name.is_empty() && name.len() <= MAX_NAME && !name.contains('\0')
}

/// Append to a list with a limit and return the index.
fn push<T>(list: &mut Vec<T>, value: T, limit: usize) -> Option<usize> {
    (list.len() < limit).then(|| {
        list.push(value);
        list.len() - 1
    })
}

impl VisualSystem {
    /// `AttachSystem`: attach the system with the identity `key` and return its index. A system
    /// that is attached already keeps its place and its counters, as in C++. A system attached
    /// after [Self::initialize] needs its items bound.
    pub fn attach_system(&mut self, key: u64, info: SystemInfo) -> Option<usize> {
        if let Some(at) = self.systems.iter().position(|(k, _)| *k == key) {
            return Some(at);
        }
        push(
            &mut self.systems,
            info.valid().then_some((key, info))?,
            MAX_SYSTEMS,
        )
    }

    /// New counters of an attached system, for example after its step.
    pub fn update_system(&mut self, index: usize, info: SystemInfo) -> Option<()> {
        let info = info.valid().then_some(info)?;
        self.systems.get_mut(index)?.1 = info;
        Some(())
    }

    /// `GetSystems`: the identity and the counters of each attached system.
    pub fn systems(&self) -> &[(u64, SystemInfo)] {
        &self.systems
    }

    /// `GetSystem(i)`. None for an index without a system, where C++ reads outside of its list.
    pub fn system(&self, index: usize) -> Option<&SystemInfo> {
        self.systems.get(index).map(|(_, info)| info)
    }

    /// `Initialize`. False, without a change, when the system is initialized already: a derived
    /// C++ class must do the work only once. The bindings of the items are those of
    /// [Self::bind_all].
    pub fn initialize(&mut self) -> bool {
        !std::mem::replace(&mut self.initialized, true)
    }

    /// `IsInitialized`.
    pub fn is_initialized(&self) -> bool {
        self.initialized
    }

    fn valid_binding(&self, b: &Binding) -> bool {
        (b.system as usize) < self.systems.len()
    }

    /// `BindAll`: replace every binding by those of the visual models of all attached systems.
    /// Refused for an index without a system, for two models of one item and above
    /// [MAX_RECORDS].
    pub fn bind_all(&mut self, bindings: &[Binding]) -> Option<()> {
        if bindings.len() > MAX_RECORDS || !bindings.iter().all(|b| self.valid_binding(b)) {
            return None;
        }
        let map: BTreeMap<_, _> = bindings
            .iter()
            .map(|b| ((b.system, b.item), b.model))
            .collect();
        if map.len() != bindings.len() {
            return None;
        }
        self.bindings = map;
        Some(())
    }

    /// `BindItem`: the visual model of a new item, or the new model of a bound item.
    pub fn bind_item(&mut self, b: Binding) -> Option<()> {
        let key = (b.system, b.item);
        let room = self.bindings.len() < MAX_RECORDS || self.bindings.contains_key(&key);
        (room && self.valid_binding(&b)).then(|| self.bindings.insert(key, b.model))?;
        Some(())
    }

    /// `UnbindItem`. False when the item has no binding.
    pub fn unbind_item(&mut self, system: u32, item: u32) -> bool {
        self.bindings.remove(&(system, item)).is_some()
    }

    /// The bindings in the order of the systems and of the item handles.
    pub fn bindings(&self) -> impl ExactSizeIterator<Item = Binding> + '_ {
        self.bindings
            .iter()
            .map(|(&(system, item), &model)| Binding {
                system,
                item,
                model,
            })
    }

    /// `AddCamera`: returns the camera ID. The first camera is the active one. Refused for a
    /// target at the position, which has no direction of view.
    pub fn add_camera(&mut self, position: Vec3, target: Vec3) -> Option<usize> {
        let camera = CameraPose { position, target };
        valid_camera(&camera)
            .then(|| push(&mut self.cameras, camera, MAX_SYSTEMS))
            .flatten()
    }

    pub fn cameras(&self) -> &[CameraPose] {
        &self.cameras
    }

    /// The camera of the image.
    pub fn active_camera(&self) -> Option<usize> {
        (!self.cameras.is_empty()).then_some(self.active_camera)
    }

    pub fn set_active_camera(&mut self, id: usize) -> Option<()> {
        self.cameras.get(id)?;
        self.active_camera = id;
        Some(())
    }

    /// `UpdateCamera`, `SetCameraPosition` and `SetCameraTarget` of the camera `id`, or of the
    /// active camera for None. A part that is None stays.
    pub fn update_camera(
        &mut self,
        id: Option<usize>,
        position: Option<Vec3>,
        target: Option<Vec3>,
    ) -> Option<()> {
        let camera = self.cameras.get_mut(id.unwrap_or(self.active_camera))?;
        let new = CameraPose {
            position: position.unwrap_or(camera.position),
            target: target.unwrap_or(camera.target),
        };
        valid_camera(&new).then(|| *camera = new)
    }

    /// `GetCameraPosition` of the active camera; the zero vector without a camera, as the base
    /// class returns.
    pub fn camera_position(&self) -> Vec3 {
        let camera = self.cameras.get(self.active_camera);
        camera.map_or(Vec3::ZERO, |c| c.position)
    }

    /// `GetCameraTarget` of the active camera; the zero vector without a camera.
    pub fn camera_target(&self) -> Vec3 {
        let camera = self.cameras.get(self.active_camera);
        camera.map_or(Vec3::ZERO, |c| c.target)
    }

    /// `AddGrid`. [super::shapes::grid] gives its lines.
    pub fn add_grid(&mut self, grid: Grid) -> Option<usize> {
        let steps = grid.step.iter().all(|s| s.is_finite() && *s > 0.);
        let lines = grid
            .divisions
            .iter()
            .all(|n| (1..=MAX_GRID_LINES).contains(n));
        let frame = unit(grid.frame)?;
        (steps && lines && valid_color(grid.color))
            .then(|| push(&mut self.grids, Grid { frame, ..grid }, MAX_SYSTEMS))
            .flatten()
    }

    pub fn grids(&self) -> &[Grid] {
        &self.grids
    }

    /// `SetBackgroundColor`; the components are in `[0,1]`.
    pub fn set_background(&mut self, color: Color) -> Option<()> {
        valid_color(color).then(|| self.background = color)
    }

    pub fn background(&self) -> Color {
        self.background
    }

    /// `AddVisualModel` of a model or of one shape: returns the ID for
    /// [Self::update_visual_model].
    pub fn add_visual_model(&mut self, content: Content, frame: Frame) -> Option<usize> {
        let frame = unit(frame)?;
        push(&mut self.models, SceneModel { content, frame }, MAX_RECORDS)
    }

    /// `UpdateVisualModel`: the new pose of a visualization-only model.
    pub fn update_visual_model(&mut self, id: usize, frame: Frame) -> Option<()> {
        let frame = unit(frame)?;
        self.models.get_mut(id)?.frame = frame;
        Some(())
    }

    pub fn visual_models(&self) -> &[SceneModel] {
        &self.models
    }

    /// `Run`: whether the host continues its loop, from [Self::initialize] to [Self::quit].
    pub fn run(&self) -> bool {
        self.initialized && !self.quit
    }

    /// `Quit`.
    pub fn quit(&mut self) {
        self.quit = true;
    }

    /// `BeginScene`: start the records of a new image. False, without a change, when an image is
    /// open already.
    pub fn begin_scene(&mut self) -> bool {
        if std::mem::replace(&mut self.in_scene, true) {
            return false;
        }
        self.frames.clear();
        self.cog_axes = None;
        true
    }

    /// `EndScene`. The records stay for the host until the next [Self::begin_scene]. False when
    /// no image is open.
    pub fn end_scene(&mut self) -> bool {
        std::mem::replace(&mut self.in_scene, false)
    }

    /// `RenderFrame`: add the axes of a frame to the image. Axis `i` goes from the origin along
    /// the column `i` of the rotation, in red, green and blue.
    pub fn render_frame(&mut self, frame: Frame, axis_length: f64) -> Option<usize> {
        let frame = unit(frame)?;
        let axes = FrameAxes {
            frame,
            length: (axis_length.is_finite() && axis_length > 0.).then_some(axis_length)?,
        };
        push(&mut self.frames, axes, MAX_RECORDS)
    }

    /// The frames of the image.
    pub fn frames(&self) -> &[FrameAxes] {
        &self.frames
    }

    /// `RenderCOGFrames`: draw the centre of mass frame of every body in this image, with axes
    /// of this length ([super::symbols::FrameKind::Com]).
    pub fn render_cog_frames(&mut self, axis_length: f64) -> Option<()> {
        (axis_length.is_finite() && axis_length > 0.).then(|| self.cog_axes = Some(axis_length))
    }

    /// The axis length of [Self::render_cog_frames] in this image.
    pub fn cog_axes(&self) -> Option<f64> {
        self.cog_axes
    }

    /// `Render` at the wall clock time `clock` in s: update the real-time factor and, with image
    /// output enabled, request the image `directory/img_NNNNN.png` from the second image on, as
    /// ChVisualSystemVSG does. The factor is the wall clock time since the last call over the
    /// time by which the simulation advanced since then, and stays when the simulation did not
    /// advance. The first call has no wall clock interval and gives 0. Refused for a clock that
    /// is not finite or that goes back.
    pub fn render(&mut self, clock: f64) -> Option<()> {
        let mut last_time = self.last_time;
        self.render_after(&mut last_time, clock)?;
        self.last_time = last_time;
        Some(())
    }

    /// [Self::render] as compiled: ChVisualSystem.cpp:72 keeps the simulation time of the last
    /// call in one static variable of all visual systems, so the advance is measured from the
    /// last call of any of them. `last_time` is that variable, 0 at the start of the program.
    pub fn render_compiled(&mut self, last_time: &mut f64, clock: f64) -> Option<()> {
        self.render_after(last_time, clock)
    }

    fn render_after(&mut self, last_time: &mut f64, clock: f64) -> Option<()> {
        let elapsed = clock - self.clock.unwrap_or(clock);
        if !(clock.is_finite() && elapsed.is_finite() && elapsed >= 0.) {
            return None;
        }
        let time = self.simulation_time();
        if time > *last_time {
            let rtf = elapsed / (time - *last_time);
            if !rtf.is_finite() {
                return None;
            }
            self.rtf = rtf;
        }
        *last_time = time;
        self.clock = Some(clock);
        if self.images.enabled && self.frame_number > 0 {
            let (folder, n) = (&self.images.directory, self.frame_number);
            self.image_request = Some(format!("{folder}/img_{n:05}.png"));
        }
        self.frame_number = self.frame_number.saturating_add(1);
        Some(())
    }

    /// `GetSimulationTime`: the time of the first attached system, or 0.
    pub fn simulation_time(&self) -> f64 {
        self.system(0).map_or(0., |s| s.time)
    }

    /// `GetRTF`: the overall real-time factor of [Self::render].
    pub fn rtf(&self) -> f64 {
        self.rtf
    }

    /// `GetSimulationRTF`: the factor of one attached system, 0 for an index without a system.
    pub fn simulation_rtf(&self, index: usize) -> f64 {
        self.system(index).map_or(0., |s| s.rtf)
    }

    /// `GetSimulationRTFs`.
    pub fn simulation_rtfs(&self) -> Vec<f64> {
        self.systems.iter().map(|(_, s)| s.rtf).collect()
    }

    fn sum(&self, count: impl Fn(&SystemInfo) -> u32) -> u64 {
        self.systems.iter().map(|(_, s)| u64::from(count(s))).sum()
    }

    /// `GetNumBodies`: the active bodies of all attached systems.
    pub fn num_bodies(&self) -> u64 {
        self.sum(|s| s.bodies)
    }

    /// `GetNumLinks`: the active links.
    pub fn num_links(&self) -> u64 {
        self.sum(|s| s.links)
    }

    /// `GetNumMeshes`.
    pub fn num_meshes(&self) -> u64 {
        self.sum(|s| s.meshes)
    }

    /// `GetNumShafts`: the active shafts.
    pub fn num_shafts(&self) -> u64 {
        self.sum(|s| s.shafts)
    }

    /// `GetNumStates`: the coordinates at the velocity level.
    pub fn num_states(&self) -> u64 {
        self.sum(|s| s.states)
    }

    /// `GetNumConstraints`: the scalar constraints.
    pub fn num_constraints(&self) -> u64 {
        self.sum(|s| s.constraints)
    }

    /// `GetNumContacts`.
    pub fn num_contacts(&self) -> u64 {
        self.sum(|s| s.contacts)
    }

    /// `WriteImageToFile`: ask the host for an image of the last frame. Its extension gives the
    /// format. The next request replaces one that the host did not take.
    pub fn write_image_to_file(&mut self, name: &str) -> Option<()> {
        valid_name(name).then(|| self.image_request = Some(name.to_owned()))
    }

    /// The file name of the image that the host has to write, once.
    pub fn take_image_request(&mut self) -> Option<String> {
        self.image_request.take()
    }

    /// `SetImageOutputDirectory`.
    pub fn set_image_output_directory(&mut self, directory: &str) -> Option<()> {
        valid_name(directory).then(|| self.images.directory = directory.to_owned())
    }

    /// `SetImageOutput`.
    pub fn set_image_output(&mut self, enabled: bool) {
        self.images.enabled = enabled;
    }

    pub fn image_output(&self) -> &ImageOutput {
        &self.images
    }
}

fn valid_camera(c: &CameraPose) -> bool {
    let distance = (c.position - c.target).norm();
    distance.is_finite() && distance > 0.
}

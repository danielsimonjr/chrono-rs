//! What `ChDemVisualizationVSG` draws, without its window: the grains with
//! their colour and visibility, the network of contact forces and the region
//! filter. [DemView::attach] and [DemView::render] put them into a
//! [Scene] of the port's renderer.
use super::{record::ContactRecord, Dem, Surface};
use crate::{
    color::{Color, Colormap},
    geometry::Aabb,
    math::{Frame, Quat, Vec3, Vec3f},
    render::{
        plugins::{Bond, Colors, ForceNetwork, NetworkSettings},
        shapes, Material, Object, Particle, Scene,
    },
};

/// The colour that the C++ gives every grain without a colour callback.
pub const DEFAULT_COLOR: Color = Color::new(0.10, 0.40, 0.65);

/// `NetworkColoring`: the quantity that colours the force network.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum NetworkColoring {
    /// Normal contact force (N).
    #[default]
    NormalForce,
    /// Tangential contact force over its Coulomb limit.
    CoulombRatio,
    /// Magnitude of the stored tangential displacement (m).
    TangentialDisplacement,
}

/// The state of the grains that the callbacks read: `pos` and `vel` of the
/// C++ functors, in f32 (m, m/s).
#[derive(Clone, Copy, Debug)]
pub struct Cloud<'a> {
    pub positions: &'a [Vec3f],
    pub velocities: &'a [Vec3f],
    /// `GetColormap` of the view.
    pub colormap: Colormap,
}

/// `ChDemVisualizationVSG::ParticleColorCallback`: the colour of each grain.
pub trait ParticleColor {
    /// `GetTile`: the title of the colour bar.
    fn title(&self) -> &str;
    /// `GetDataRange`: the values at both ends of the colour bar.
    fn data_range(&self) -> [f64; 2];
    /// `GetColor` of grain `n`.
    fn color(&self, n: usize, cloud: &Cloud) -> Color;
    /// `IsBimodal`: whether the colour bar has two halves about its middle.
    fn is_bimodal(&self) -> bool {
        false
    }
}

/// `ChDemVisualizationVSG::ParticleVisibilityCallback`: whether to draw a
/// grain, from its number and the state of all grains.
pub type ParticleVisibility = Box<dyn Fn(usize, &Cloud) -> bool>;

/// `ParticleHeightColorCallback`: colour by the height along `up`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeightColor {
    pub range: [f64; 2],
    /// Not normalized, as in the C++. Its default there is Z.
    pub up: Vec3,
}

impl HeightColor {
    /// The height, rounded to f32 as `Vdot` returns it.
    pub fn value(&self, position: Vec3f) -> f64 {
        f64::from(Vec3::from(position).dot(self.up) as f32)
    }
}

impl ParticleColor for HeightColor {
    fn title(&self) -> &str {
        "Height"
    }
    fn data_range(&self) -> [f64; 2] {
        self.range
    }
    fn color(&self, n: usize, cloud: &Cloud) -> Color {
        let height = self.value(cloud.positions[n]);
        cloud
            .colormap
            .sample_range(height, self.range[0], self.range[1])
    }
}

/// `ParticleVelocityColorCallback::Component`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Component {
    X,
    Y,
    Z,
    #[default]
    Norm,
}

/// `ParticleVelocityColorCallback`: colour by the speed or by the magnitude
/// of one velocity component.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VelocityColor {
    pub range: [f64; 2],
    pub component: Component,
}

impl VelocityColor {
    /// The speed or component magnitude (m/s), computed in f32.
    pub fn value(&self, velocity: Vec3f) -> f64 {
        let v = velocity.0;
        f64::from(match self.component {
            Component::Norm => velocity.dot(velocity).sqrt(),
            Component::X => v[0].abs(),
            Component::Y => v[1].abs(),
            Component::Z => v[2].abs(),
        })
    }
}

impl ParticleColor for VelocityColor {
    fn title(&self) -> &str {
        "Velocity"
    }
    fn data_range(&self) -> [f64; 2] {
        self.range
    }
    fn color(&self, n: usize, cloud: &Cloud) -> Color {
        let speed = self.value(cloud.velocities[n]);
        cloud
            .colormap
            .sample_range(speed, self.range[0], self.range[1])
    }
}

/// The input of [DemView::update_network].
#[derive(Clone, Copy, Debug)]
pub struct NetworkInput<'a> {
    /// `GetContacts`.
    pub contacts: &'a [ContactRecord],
    /// Grain centres (m).
    pub positions: &'a [Vec3f],
    /// Grain radius (m).
    pub radius: f64,
    /// Static friction of grain pairs and of boundaries.
    pub friction: [f64; 2],
}

/// `ChDemVisualizationVSG`: the settings and the last image. Lengths are in
/// m and forces in N.
pub struct DemView {
    show_particles: bool,
    default_color: Color,
    color: Option<Box<dyn ParticleColor>>,
    colormap: Colormap,
    visibility: Option<ParticleVisibility>,
    positions: Vec<Vec3f>,
    velocities: Vec<Vec3f>,
    capacity: usize,
    network_visible: bool,
    lines: bool,
    coloring: NetworkColoring,
    ranges: [[f64; 2]; 3],
    colors: Colors,
    // Zero or less: 0.2 times the grain radius.
    radius: f64,
    // The radius and the normal force at both ends of the scale.
    radius_scale: Option<[[f64; 2]; 2]>,
    threshold: f64,
    relative_threshold: bool,
    slab: Option<(Vec3, Vec3, f64)>,
    region_box: Option<Aabb>,
    region_particles: bool,
    current_range: [f64; 2],
    current_radius: f32,
    contacts: usize,
    drawn: usize,
    bonds: Vec<Bond>,
    objects: Option<(usize, ForceNetwork)>,
}

fn scaled(v: Vec3f, factor: f32) -> Vec3f {
    Vec3f(v.0.map(|x| x * factor))
}

impl Default for DemView {
    fn default() -> Self {
        Self {
            show_particles: true,
            default_color: DEFAULT_COLOR,
            color: None,
            colormap: Colormap::Jet,
            visibility: None,
            positions: vec![],
            velocities: vec![],
            capacity: 0,
            network_visible: false,
            lines: false,
            coloring: NetworkColoring::NormalForce,
            ranges: [[0., 0.], [0., 1.], [0., 0.]],
            colors: Colors::Map(Colormap::Jet),
            radius: 0.,
            radius_scale: None,
            threshold: 0.,
            relative_threshold: false,
            slab: None,
            region_box: None,
            region_particles: false,
            current_range: [0., 1.],
            current_radius: 0.,
            contacts: 0,
            drawn: 0,
            bonds: vec![],
            objects: None,
        }
    }
}

impl DemView {
    /// The settings of the C++ constructor: grains shown in one colour, the
    /// network hidden.
    pub fn new() -> Self {
        Self::default()
    }

    /// `SetDefaultColor`: the colour of grains without a colour callback.
    /// The C++ stores it and then draws [DEFAULT_COLOR]
    /// (`ChDemVisualizationVSG.cpp:298`).
    pub fn set_default_color(&mut self, color: Color) {
        self.default_color = color;
    }

    /// `SetColorCallback`, or None for the default colour (the C++ reads
    /// through the null pointer).
    pub fn set_color(&mut self, color: Option<Box<dyn ParticleColor>>, colormap: Colormap) {
        self.color = color;
        self.colormap = colormap;
    }

    /// The colour callback, for the title and range of a colour bar.
    pub fn color(&self) -> Option<&dyn ParticleColor> {
        self.color.as_deref()
    }

    /// `GetColormapType` and `GetColormap`: the colormap of the grains.
    pub fn colormap(&self) -> Colormap {
        self.colormap
    }

    /// `SetVisibilityCallback`, None for all grains.
    pub fn set_visibility(&mut self, visibility: Option<ParticleVisibility>) {
        self.visibility = visibility;
    }

    /// `EnableParticles`.
    pub fn enable_particles(&mut self, on: bool) {
        self.show_particles = on;
    }

    /// `SetNetworkVisibility`.
    pub fn set_network_visibility(&mut self, visible: bool) {
        self.network_visible = visible;
    }

    /// `SetNetworkMode`: lines, or cylinders (the default).
    pub fn set_network_lines(&mut self, lines: bool) {
        self.lines = lines;
    }

    /// `SetNetworkColoring(quantity)`: the quantity with its last range.
    pub fn set_network_coloring(&mut self, quantity: NetworkColoring) {
        self.coloring = quantity;
    }

    /// `SetNetworkColoring(quantity, vmin, vmax)`: with a range that is
    /// empty the range follows the data, from 0 to the largest value.
    /// Returns false, with nothing changed, for a value that is not finite.
    pub fn set_network_range(&mut self, quantity: NetworkColoring, range: [f64; 2]) -> bool {
        if !range.iter().all(|v| v.is_finite()) {
            return false;
        }
        self.coloring = quantity;
        self.ranges[quantity as usize] = range;
        true
    }

    /// `SetNetworkColormap`.
    pub fn set_network_colormap(&mut self, map: Colormap) {
        self.colors = Colors::Map(map);
    }

    /// `SetNetworkColorRamp`: a linear ramp from the low to the high colour.
    pub fn set_network_color_ramp(&mut self, low: Color, high: Color) {
        self.colors = Colors::Ramp(low, high);
    }

    /// `SetNetworkRadius(radius)`: the radius of cylinders, 0.2 times the
    /// grain radius for zero or less. Returns false for a value that is not
    /// finite.
    pub fn set_network_radius(&mut self, radius: f64) -> bool {
        if radius.is_finite() {
            self.radius = radius;
            self.radius_scale = None;
        }
        radius.is_finite()
    }

    /// `SetNetworkRadius(rmin, rmax, fmin, fmax)`: a radius that grows with
    /// the normal force between two forces. Returns false for a value that
    /// is not finite.
    pub fn set_network_radius_range(&mut self, radius: [f64; 2], force: [f64; 2]) -> bool {
        let finite = radius.iter().chain(&force).all(|v| v.is_finite());
        if finite {
            self.radius_scale = Some([radius, force]);
        }
        finite
    }

    /// `SetNetworkForceThreshold`: draw only larger normal forces. A
    /// relative threshold is a multiple of the mean normal force over all
    /// contacts with a positive one. Returns false for a value that is not
    /// finite.
    pub fn set_network_force_threshold(&mut self, threshold: f64, relative: bool) -> bool {
        if threshold.is_finite() {
            self.threshold = threshold;
            self.relative_threshold = relative;
        }
        threshold.is_finite()
    }

    /// `SetNetworkCapacity`: the most segments, 0 for six per grain between
    /// 1024 and 2,000,000. It applies at [DemView::attach].
    pub fn set_network_capacity(&mut self, segments: usize) {
        self.capacity = segments;
    }

    /// The capacity for a number of grains.
    pub fn network_capacity(&self, grains: usize) -> usize {
        match self.capacity {
            0 => grains.saturating_mul(6).clamp(1024, 2_000_000),
            n => n,
        }
    }

    /// `SetRegionSlab`: draw only within a distance of a plane. Returns
    /// false, with the region unchanged, for a value that is not finite or a
    /// normal without a length, which the C++ takes as X.
    pub fn set_region_slab(&mut self, point: Vec3, normal: Vec3, half_thickness: f64) -> bool {
        let valid = point.is_finite()
            && normal.is_finite()
            && normal.norm() >= f64::MIN_POSITIVE
            && half_thickness.is_finite();
        if valid {
            self.slab = Some((point, normal.normalized(), half_thickness));
        }
        valid
    }

    /// `SetRegionBox`: draw only in a box, in addition to the slab.
    pub fn set_region_box(&mut self, region: Aabb) {
        self.region_box = Some(region);
    }

    /// `ClearRegion`.
    pub fn clear_region(&mut self) {
        self.slab = None;
        self.region_box = None;
    }

    /// `SetRegionParticleFiltering`: apply the region to the grains too.
    pub fn set_region_particle_filtering(&mut self, on: bool) {
        self.region_particles = on;
    }

    /// `InRegion`: whether a point passes the slab and the box.
    pub fn in_region(&self, p: Vec3) -> bool {
        if let Some((point, normal, half)) = self.slab {
            if (p - point).dot(normal).abs() > half {
                return false;
            }
        }
        self.region_box.is_none_or(|b| {
            let axis = |v, low, high| v >= low && v <= high;
            axis(p.x, b.min.x, b.max.x)
                && axis(p.y, b.min.y, b.max.y)
                && axis(p.z, b.min.z, b.max.z)
        })
    }

    /// `UpdateNetwork`: the segments of the network for a list of contacts.
    /// A grain pair joins both centres; a boundary contact joins the centre
    /// and the contact point, opposite to the normal force. The region
    /// filter tests the contact point. A contact that names a grain without
    /// a position is left out. Points, values and radii are in f32 as in the
    /// C++.
    pub fn update_network(&mut self, input: &NetworkInput) {
        self.bonds.clear();
        self.contacts = 0;
        self.drawn = 0;
        if !self.network_visible {
            return;
        }
        self.contacts = input.contacts.len();
        let force = |c: &ContactRecord| {
            let v = Vec3f::from(c.normal_force);
            (v, f64::from(v.dot(v).sqrt()))
        };
        let mut threshold = self.threshold;
        if self.relative_threshold {
            let forces = input.contacts.iter().map(|c| force(c).1);
            let (sum, count) = forces
                .filter(|&f| f > 0.)
                .fold((0., 0), |(sum, n), f| (sum + f, n + 1));
            threshold = if count > 0 {
                self.threshold * sum / f64::from(count)
            } else {
                0.
            };
        }
        let radius = match self.radius {
            r if r > 0. => r as f32,
            _ => (0.2 * input.radius) as f32,
        };
        let mut largest = 0f64;
        for contact in input.contacts {
            let (normal, magnitude) = force(contact);
            // Also skips a force that is not a number.
            if magnitude <= 0. || magnitude <= threshold || magnitude.is_nan() {
                continue;
            }
            let Some(&p1) = input.positions.get(contact.particle) else {
                continue;
            };
            let (p2, point) = if contact.boundary {
                let end = p1 - scaled(normal, (input.radius / magnitude) as f32);
                (end, end)
            } else {
                let Some(&end) = input.positions.get(contact.partner) else {
                    continue;
                };
                (end, scaled(p1 + end, 0.5))
            };
            if !self.in_region(point.into()) {
                continue;
            }
            let length = |v: Vec3| {
                let v = Vec3f::from(v);
                f64::from(v.dot(v).sqrt())
            };
            let value = match self.coloring {
                NetworkColoring::NormalForce => magnitude,
                NetworkColoring::CoulombRatio => {
                    let mu = input.friction[usize::from(contact.boundary)];
                    if mu > 0. {
                        length(contact.tangential_force) / (mu * magnitude)
                    } else {
                        0.
                    }
                }
                NetworkColoring::TangentialDisplacement => length(contact.tangential_displacement),
            };
            largest = largest.max(value);
            let own = self.radius_scale.map(|[radius, force]| {
                let t = if force[1] > force[0] {
                    ((magnitude - force[0]) / (force[1] - force[0])).clamp(0., 1.)
                } else {
                    1.
                };
                (radius[0] + t * (radius[1] - radius[0])) as f32
            });
            self.bonds.push(Bond {
                points: [p1.0, p2.0],
                value: value as f32,
                color: None,
                radius: own,
            });
        }
        self.drawn = self.bonds.len();
        let range = self.ranges[self.coloring as usize];
        self.current_range = if range[1] <= range[0] {
            [0., if largest > 0. { largest } else { 1. }]
        } else {
            range
        };
        self.current_radius = radius;
    }

    /// `OnRender` without the drawing: read the grains and the contacts of
    /// the last step. Returns false when the network is shown and contacts
    /// are not available, where the C++ prints its warning: they need
    /// friction and [Dem::set_recording_contact_info].
    pub fn update(&mut self, dem: &Dem) -> bool {
        if self.show_particles || self.network_visible {
            let state = dem.particles();
            self.positions = state.iter().map(|p| p.position.into()).collect();
            self.velocities = state.iter().map(|p| p.velocity.into()).collect();
        }
        let positions = std::mem::take(&mut self.positions);
        let available = dem.contacts();
        let mut contacts = available.unwrap_or_default().to_vec();
        // The order of the C++ list, which matters at the capacity.
        contacts.sort_by_key(|c| (c.particle, c.boundary, c.partner));
        let friction = |s| f64::from(dem.static_friction(s) as f32);
        self.update_network(&NetworkInput {
            contacts: &contacts,
            positions: &positions,
            radius: f64::from(dem.radius() as f32),
            friction: [friction(Surface::Pair), friction(Surface::Wall)],
        });
        self.positions = positions;
        available.is_some() || !self.network_visible
    }

    /// The grains of the last update as spheres of the given radius (m).
    pub fn particles(&self, radius: f64) -> Vec<Particle> {
        let cloud = Cloud {
            positions: &self.positions,
            velocities: &self.velocities,
            colormap: self.colormap,
        };
        let shown = |n: usize, p: Vec3f| {
            (!self.region_particles || self.in_region(p.into()))
                && self.visibility.as_ref().is_none_or(|f| f(n, &cloud))
        };
        (self.positions.iter().enumerate())
            .map(|(n, &p)| Particle {
                frame: Frame::new(p.into(), Quat::IDENTITY),
                color: (self.color.as_ref()).map_or(self.default_color, |c| c.color(n, &cloud)),
                scale: Vec3::new(radius, radius, radius),
                visible: shown(n, p),
            })
            .collect()
    }

    /// The segments of the last update.
    pub fn bonds(&self) -> &[Bond] {
        &self.bonds
    }

    /// The network settings of the last update.
    pub fn network_settings(&self) -> NetworkSettings {
        NetworkSettings {
            lines: self.lines,
            colors: self.colors,
            range: self.current_range,
            radius: [f64::from(self.current_radius); 2],
        }
    }

    /// Contacts and drawn contacts of the last update, the first counts of
    /// the statistics panel; zero while the network is hidden.
    pub fn network_contacts(&self) -> [usize; 2] {
        [self.contacts, self.drawn]
    }

    /// `GetNumNetworkSegments` and `GetNumNetworkSegmentsDropped`: segments
    /// in the image and segments over the capacity; zero while the network
    /// is hidden or not attached.
    pub fn network_segments(&self) -> [usize; 2] {
        match &self.objects {
            Some((_, network)) if self.network_visible => {
                let (shown, dropped, _) = network.counts();
                [shown, dropped]
            }
            _ => [0, 0],
        }
    }

    fn add_objects(&self, scene: &mut Scene, dem: &Dem) -> Option<(usize, ForceNetwork)> {
        let material = scene.add_material(Material::default())?;
        let mesh = scene.add_geometry(&shapes::unit_sphere(12), &[])?;
        let grains = scene.add_object(Object::new(mesh, material))?;
        let capacity = self.network_capacity(dem.particles().len());
        Some((grains, ForceNetwork::new(scene, capacity, 12)?))
    }

    /// `OnInitialize` and `OnBindAssets`: add the grains and the network to
    /// a scene, once. Returns false for a second call or a full scene.
    pub fn attach(&mut self, scene: &mut Scene, dem: &Dem) -> bool {
        if self.objects.is_some() {
            return false;
        }
        self.objects = scene.all_or_none(|scene| self.add_objects(scene, dem));
        self.objects.is_some()
    }

    /// `OnRender`: update the grains and the network of an attached scene.
    /// Returns false before [DemView::attach] or when the scene refuses the
    /// data. A missing contact record leaves the network empty.
    pub fn render(&mut self, scene: &mut Scene, dem: &Dem) -> bool {
        self.update(dem);
        let particles = self.particles(dem.radius());
        let settings = self.network_settings();
        let Some((grains, network)) = &mut self.objects else {
            return false;
        };
        network.settings = settings;
        network.set(scene, &self.bonds)
            && network.set_visible(scene, self.network_visible)
            && scene.set_particles(*grains, particles)
            && scene.set_visible(*grains, self.show_particles)
    }
}

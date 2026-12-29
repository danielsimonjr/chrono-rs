//! GranularTerrain (GranularTerrain.h): a rectangular container of spheres in
//! a [System], with an optional layer of spheres fixed to its bottom and an
//! optional patch that moves along +X with a body. ISO frame, SI units.
//!
//! The bottom, the four walls and the fixed spheres have no collision shapes:
//! [GranularTerrain::boundary_contacts] computes their contacts from the body
//! positions, as the custom collision callback of the C++ class does, and
//! [GranularTerrain::step] adds them to the next step of the system.
use super::FrictionFunctor;
use crate::cxx_text::stream;
use crate::geometry::Contact;
use crate::math::Vec3;
use crate::physics::{
    Body, ContactCompliance, ContactResistance, Error, HertzMaterial, Hit, Material, SmcMaterial,
    System,
};
use crate::sampling::{RandomEngine, Sampler, Volume};
use std::f64::consts::PI;

/// Largest number of particles of one [GranularTerrain].
pub const MAX_GRANULAR_PARTICLES: usize = 1 << 12;
/// Tag of the first particle; later particles count up.
pub const GRANULAR_PARTICLE_TAG: i32 = 100;
// Inflation of the initial separation, and height of the first layer in
// (inflated) radii: GranularTerrain.cpp:60 and :64.
const SAFETY_FACTOR: f64 = 1.001;
const OFFSET_FACTOR: f64 = 3.;
// Lines kept for [GranularTerrain::take_messages]; the oldest go first.
const MAX_MESSAGES: usize = 1 << 13;

/// Points of one layer of particles: centre, half dimensions (zero height)
/// and least separation, all in metres. See [GranularTerrain::initialize_with].
pub type LayerSampler<'a> = dyn FnMut(Vec3, Vec3, f64) -> Option<Vec<Vec3>> + 'a;

/// Contact material of the container and its particles: the non-smooth and
/// smooth coefficients that [Body] stores.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GranularMaterial {
    pub friction: f32,
    pub restitution: f32,
    /// Rolling and spinning resistance of NSC contacts.
    pub resistance: ContactResistance,
    /// Compliance of NSC contacts.
    pub compliance: ContactCompliance,
    /// NSC cohesion impulse, N s.
    pub cohesion_impulse: f64,
    /// Elastic constants of SMC contacts.
    pub hertz: HertzMaterial,
    /// Prescribed SMC coefficients and adhesion.
    pub smc: SmcMaterial,
}

impl Default for GranularMaterial {
    /// The constructor of the C++ class: friction 0.9, no restitution and a
    /// Young's modulus of 0.2 MPa.
    fn default() -> Self {
        Self {
            friction: 0.9,
            restitution: 0.,
            resistance: ContactResistance::default(),
            compliance: ContactCompliance::default(),
            cohesion_impulse: 0.,
            hertz: HertzMaterial::default(),
            smc: SmcMaterial::default(),
        }
    }
}

impl GranularMaterial {
    fn surface(&self) -> Material {
        Material {
            friction: Some(f64::from(self.friction)),
            restitution: Some(f64::from(self.restitution)),
            ..Material::default()
        }
    }

    /// Coefficients in the ranges that the contact solvers accept.
    pub fn valid(&self) -> bool {
        self.surface().valid()
            && self.resistance.valid()
            && self.compliance.valid()
            && self.cohesion_impulse.is_finite()
            && self.cohesion_impulse >= 0.
            && self.hertz.valid()
            && self.smc.valid()
    }

    fn apply(&self, body: &mut Body) {
        body.material = self.surface();
        body.resistance = self.resistance;
        body.compliance = self.compliance;
        body.cohesion_impulse = self.cohesion_impulse;
        body.hertz_material = self.hertz;
        body.smc_material = self.smc;
    }
}

#[derive(Clone, Copy, Debug)]
struct MovingPatch {
    body: usize,
    buffer: f64,
    shift: f64,
    velocity: Vec3,
}

// Spheres fixed to the bottom: their number and separation along X and Y.
#[derive(Clone, Copy, Debug)]
struct Lattice {
    count: [u32; 2],
    separation: [f64; 2],
}

#[derive(Clone, Copy, Debug)]
struct Patch {
    length: f64,
    width: f64,
    radius: f64,
    envelope: f64,
    front: f64,
    rear: f64,
    left: f64,
    right: f64,
    bottom: f64,
    lattice: Option<Lattice>,
    // The particles are bodies first..first + count.
    first: usize,
    count: usize,
}

/// GranularTerrain. Bodies are indices of the [System] given to
/// [Self::new]; pass the same system to every method.
#[derive(Clone)]
pub struct GranularTerrain {
    ground: usize,
    material: GranularMaterial,
    functor: Option<FrictionFunctor>,
    min_particles: usize,
    envelope: Option<f64>,
    rough: Option<[u32; 2]>,
    moving: Option<MovingPatch>,
    moved: bool,
    visualization: bool,
    verbose: bool,
    messages: Vec<String>,
    compiled_quirks: bool,
    patch: Option<Patch>,
}

impl std::fmt::Debug for GranularTerrain {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("GranularTerrain")
            .field("ground", &self.ground)
            .field("material", &self.material)
            .field("patch", &self.patch)
            .field("moving", &self.moving)
            .finish_non_exhaustive()
    }
}

// Points of a layer that fit the particle limit: the background grid of the
// sampler has a cell diagonal equal to the separation.
fn layer_fits(length: f64, width: f64, separation: f64) -> bool {
    let cell = separation / 2_f64.sqrt();
    let cells = ((length / cell).floor() + 1.) * ((width / cell).floor() + 1.);
    cells <= (4 * MAX_GRANULAR_PARTICLES) as f64
}

// The points of one layer: at least one, all inside it.
fn valid_layer(points: &[Vec3], center: Vec3, half: Vec3) -> bool {
    !points.is_empty()
        && points.iter().all(|&p| {
            let d = p - center;
            d.x.abs() <= half.x + 1e-9 && d.y.abs() <= half.y + 1e-9 && d.z == 0.
        })
}

impl GranularTerrain {
    /// Add the fixed ground body, without collision shape, to `system`.
    pub fn new(system: &mut System) -> Self {
        let mut ground = Body::new(1., Vec3::ZERO).expect("a unit mass at the origin");
        ground.set_name("ground");
        ground.fixed = true;
        let material = GranularMaterial::default();
        material.apply(&mut ground);
        Self {
            ground: system.add_body(ground),
            material,
            functor: None,
            min_particles: 0,
            envelope: None,
            rough: None,
            moving: None,
            moved: false,
            visualization: false,
            verbose: false,
            messages: Vec::new(),
            compiled_quirks: false,
            patch: None,
        }
    }

    /// The behaviour of the compiled class where it departs from its
    /// documentation: [Self::point] is the centre of the highest particle and
    /// the origin without one (GranularTerrain.cpp:491), every body with a tag
    /// of at least 100 is a particle (:160), and the fixed spheres go on past
    /// the walls (:173).
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// Whether the compiled behaviour is on.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// SetContactMaterial. Refused for an invalid material and after
    /// [Self::initialize], whose particles keep their material.
    pub fn set_contact_material(
        &mut self,
        system: &mut System,
        material: GranularMaterial,
    ) -> bool {
        if self.patch.is_some() || !material.valid() {
            return false;
        }
        let Some(ground) = system.body_mut(self.ground) else {
            return false;
        };
        material.apply(ground);
        self.material = material;
        true
    }

    /// GetContactMaterial.
    pub fn contact_material(&self) -> &GranularMaterial {
        &self.material
    }

    /// SetCollisionEnvelope, metres: a negative value selects the default, 5%
    /// of the particle radius. Used by the bottom and the fixed spheres; zero
    /// without NSC. Refused after [Self::initialize].
    pub fn set_collision_envelope(&mut self, envelope: f64) -> bool {
        if self.patch.is_some() || !envelope.is_finite() {
            return false;
        }
        self.envelope = (envelope >= 0.).then_some(envelope);
        true
    }

    /// The envelope in use after [Self::initialize], metres.
    pub fn collision_envelope(&self) -> Option<f64> {
        self.patch.map(|p| p.envelope)
    }

    /// SetMinNumParticles, at most [MAX_GRANULAR_PARTICLES]. Refused after
    /// [Self::initialize].
    pub fn set_min_particles(&mut self, count: usize) -> bool {
        let ok = self.patch.is_none() && count <= MAX_GRANULAR_PARTICLES;
        if ok {
            self.min_particles = count;
        }
        ok
    }

    /// EnableVerbose: keep the messages of the C++ class, at most the last
    /// 8192 lines, for [Self::take_messages].
    pub fn set_verbose(&mut self, on: bool) {
        self.verbose = on;
    }

    /// The lines written since the last call, without line ends.
    pub fn take_messages(&mut self) -> Vec<String> {
        std::mem::take(&mut self.messages)
    }

    fn log(&mut self, lines: Vec<String>) {
        if self.verbose {
            self.messages.extend(lines);
            let old = self.messages.len().saturating_sub(MAX_MESSAGES);
            self.messages.drain(..old);
        }
    }

    /// EnableRoughSurface: the number of spheres fixed to the bottom along X
    /// and Y, from edge to edge. Refused below 2 (the C++ class divides by the
    /// number less one), above [MAX_GRANULAR_PARTICLES] spheres and after
    /// [Self::initialize].
    pub fn set_rough_surface(&mut self, nx: u32, ny: u32) -> bool {
        let ok = self.patch.is_none()
            && nx >= 2
            && ny >= 2
            && u64::from(nx) * u64::from(ny) <= MAX_GRANULAR_PARTICLES as u64;
        if ok {
            self.rough = Some([nx, ny]);
        }
        ok
    }

    /// EnableMovingPatch: when `body` comes closer than `buffer` to the front
    /// wall, [Self::synchronize] moves the patch by `shift` along +X and gives
    /// the relocated particles `velocity`. Refused for a body that is not in
    /// the system, the ground, a particle, a shift that leaves no room for a
    /// particle or that exceeds the particle limit.
    pub fn set_moving_patch(
        &mut self,
        system: &System,
        body: usize,
        buffer: f64,
        shift: f64,
        velocity: Vec3,
    ) -> bool {
        let ok = system.body(body).is_some()
            && body != self.ground
            && buffer.is_finite()
            && shift.is_finite()
            && shift > 0.
            && velocity.is_finite()
            && self.patch.is_none_or(|p| {
                !(p.first..p.first + p.count).contains(&body)
                    && Self::shift_fits(shift, p.width, p.radius)
            });
        if ok {
            self.moving = Some(MovingPatch {
                body,
                buffer,
                shift,
                velocity,
            });
        }
        ok
    }

    fn shift_fits(shift: f64, width: f64, radius: f64) -> bool {
        let r = SAFETY_FACTOR * radius;
        shift / 2. - r > 0. && layer_fits(shift, width, 2. * r)
    }

    /// EnableVisualization of the boundaries: [Self::boundary_box].
    pub fn set_visualization(&mut self, on: bool) {
        self.visualization = on;
    }

    /// IsVisualizationEnabled.
    pub fn visualization(&self) -> bool {
        self.visualization
    }

    /// GetGroundBody: its index in the system.
    pub fn ground_body(&self) -> usize {
        self.ground
    }

    /// Initialize: layers of Poisson disk points, at least `layers` of them and
    /// until there are [Self::set_min_particles] particles. `center` is the
    /// centre of the bottom, `density` in kg/m³. The points are those of
    /// ChPDSampler with the random engine of libstdc++. Refused, with the
    /// system unchanged, for lengths that leave no room for a particle, more
    /// than [MAX_GRANULAR_PARTICLES] particles, and a second call.
    #[allow(clippy::too_many_arguments)]
    pub fn initialize(
        &mut self,
        system: &mut System,
        center: Vec3,
        length: f64,
        width: f64,
        layers: u32,
        radius: f64,
        density: f64,
        velocity: Vec3,
    ) -> bool {
        self.initialize_with(
            system,
            center,
            length,
            width,
            layers,
            radius,
            density,
            velocity,
            &mut Self::sampler(true),
        )
    }

    // ChPDSampler seeds its engine with 0 in every constructor and draws all
    // the layers from one stream. ChGenerator (`mixture`) also draws one number
    // for each body, to choose its ingredient.
    fn sampler(mixture: bool) -> impl FnMut(Vec3, Vec3, f64) -> Option<Vec<Vec3>> {
        let mut engine = RandomEngine::new(0);
        move |center, half, separation| {
            let points = Sampler::poisson_disk(separation, Sampler::POINTS_PER_ITERATION)?.sample(
                &mut engine,
                center,
                Volume::Box(half),
            )?;
            if mixture {
                for _ in &points {
                    engine.canonical();
                }
            }
            Some(points)
        }
    }

    /// [Self::initialize] with the points of `sample`, called once per layer.
    /// Each layer must hold at least one point, all of them in the layer; their
    /// separation is not checked.
    #[allow(clippy::too_many_arguments)]
    pub fn initialize_with(
        &mut self,
        system: &mut System,
        center: Vec3,
        length: f64,
        width: f64,
        layers: u32,
        radius: f64,
        density: f64,
        velocity: Vec3,
        sample: &mut LayerSampler<'_>,
    ) -> bool {
        let r = SAFETY_FACTOR * radius;
        let half = Vec3::new(length / 2. - r, width / 2. - r, 0.);
        let positive = |v: f64| v.is_finite() && v > 0.;
        if self.patch.is_some()
            || !center.is_finite()
            || ![length, width, radius, density].into_iter().all(positive)
            || !velocity.is_finite()
            || !positive(half.x)
            || !positive(half.y)
            || !layer_fits(length, width, 2. * r)
            || system.body(self.ground).is_none()
            || self
                .moving
                .is_some_and(|m| !Self::shift_fits(m.shift, width, radius))
        {
            return false;
        }
        let mass = density * (4. / 3. * PI * radius * radius * radius);
        let inertia = mass * ((2. / 5.) * radius * radius);
        let Ok(mut particle) = Body::new(mass, center) else {
            return false;
        };
        particle.inertia = Vec3::new(inertia, inertia, inertia);
        particle.radius = radius;
        particle.velocity = velocity;
        self.material.apply(&mut particle);

        let mut messages = Vec::new();
        let lattice = self.rough.map(|count| {
            let separation = [
                length / f64::from(count[0] - 1),
                width / f64::from(count[1] - 1),
            ];
            messages.push("Enable rough surface.".into());
            for (axis, n, s) in [
                ('X', count[0], separation[0]),
                ('Y', count[1], separation[1]),
            ] {
                messages.push(format!(
                    "   {axis} direction ({n}) separation: {}",
                    stream(s)
                ));
            }
            Lattice { count, separation }
        });

        let mut points = Vec::new();
        let mut layer_center = center;
        layer_center.z += OFFSET_FACTOR * r;
        let mut layer = 0;
        while layer < layers || points.len() < self.min_particles {
            messages.push(format!(
                "Create layer at height: {}",
                stream(layer_center.z)
            ));
            let Some(new) = sample(layer_center, half, 2. * r) else {
                return false;
            };
            if !valid_layer(&new, layer_center, half)
                || points.len() + new.len() > MAX_GRANULAR_PARTICLES
            {
                return false;
            }
            points.extend(new);
            layer_center.z += 2. * r;
            layer += 1;
        }

        let envelope = if system.nsc().is_some() {
            self.envelope.unwrap_or(0.05 * radius)
        } else {
            0.
        };
        self.patch = Some(Patch {
            length,
            width,
            radius,
            envelope,
            front: center.x + length / 2.,
            rear: center.x - length / 2.,
            left: center.y + width / 2.,
            right: center.y - width / 2.,
            bottom: center.z,
            lattice,
            first: system.bodies().len(),
            count: points.len(),
        });
        if let Some(ground) = system.body_mut(self.ground) {
            ground.position = center;
        }
        for (i, p) in points.into_iter().enumerate() {
            let mut body = particle.clone();
            body.position = p;
            body.set_tag(GRANULAR_PARTICLE_TAG + i as i32);
            system.add_body(body);
        }
        self.log(messages);
        true
    }

    // The bodies that the callback and the queries treat as particles.
    fn particles<'a>(
        &self,
        p: &Patch,
        system: &'a System,
    ) -> impl Iterator<Item = (usize, &'a Body)> {
        let own = p.first..p.first + p.count;
        let quirks = self.compiled_quirks;
        system.bodies().iter().enumerate().filter(move |(i, b)| {
            if quirks {
                b.tag() >= GRANULAR_PARTICLE_TAG
            } else {
                own.contains(i)
            }
        })
    }

    /// Synchronize: move the patch when its body is close to the front wall.
    /// The particles behind the new rear wall go to new layers at the front
    /// and keep their rotation and angular velocity. Returns
    /// [Self::patch_moved], or None, with nothing changed, before
    /// [Self::initialize] and for a system without the bodies of the terrain.
    pub fn synchronize(&mut self, system: &mut System, time: f64) -> Option<bool> {
        self.synchronize_with(system, time, &mut Self::sampler(false))
    }

    /// [Self::synchronize] with the points of `sample`, called once per layer
    /// until there is one for every relocated particle.
    pub fn synchronize_with(
        &mut self,
        system: &mut System,
        time: f64,
        sample: &mut LayerSampler<'_>,
    ) -> Option<bool> {
        let patch = self.patch?;
        if system.bodies().len() < patch.first + patch.count {
            return None;
        }
        let Some(moving) = self.moving else {
            self.moved = false;
            return Some(false);
        };
        let tracked = system.body(moving.body)?.reference_moving_frame().frame;
        if patch.front - tracked.position.x >= moving.buffer {
            self.moved = false;
            return Some(false);
        }
        let mut next = patch;
        next.rear += moving.shift;
        let behind: Vec<usize> = self
            .particles(&patch, system)
            .filter(|(_, b)| b.position.x - patch.radius < next.rear)
            .map(|(i, _)| i)
            .collect();
        let r = SAFETY_FACTOR * patch.radius;
        let half = Vec3::new(moving.shift / 2. - r, patch.width / 2. - r, 0.);
        let mut center = Vec3::new(
            patch.front + moving.shift / 2.,
            (patch.left + patch.right) / 2.,
            patch.bottom + OFFSET_FACTOR * r,
        );
        let mut points = Vec::new();
        while points.len() < behind.len() {
            let new = sample(center, half, 2. * r)?;
            if !valid_layer(&new, center, half) {
                return None;
            }
            points.extend(new);
            center.z += 2. * r;
        }
        next.front += moving.shift;
        for (&i, &p) in behind.iter().zip(&points) {
            let body = system.body_mut(i)?;
            body.position = p;
            body.velocity = moving.velocity;
        }
        system.body_mut(self.ground)?.position.x += moving.shift;
        self.patch = Some(next);
        self.moved = true;
        self.log(vec![
            format!("Move patch at time {}", stream(time)),
            format!("   moved {} particles", behind.len()),
            format!(
                "   rear: {}  front: {}",
                stream(next.rear),
                stream(next.front)
            ),
        ]);
        Some(true)
    }

    /// Contacts of the particles with the bottom, the walls and the fixed
    /// spheres at the present positions, from the ground body to the particle,
    /// as the custom collision callback adds them. Only the bottom and the
    /// fixed spheres use the envelope.
    pub fn boundary_contacts(&self, system: &System) -> Vec<Hit> {
        let mut hits = Vec::new();
        let Some(p) = &self.patch else {
            return hits;
        };
        let radius = p.radius;
        for (b, body) in self.particles(p, system) {
            let c = body.position;
            let mut add = |normal: Vec3, point_a: Vec3, point_b: Vec3, depth, effective_radius| {
                hits.push(Hit {
                    a: self.ground,
                    b,
                    contact: Contact {
                        normal,
                        point_a,
                        point_b,
                        depth,
                        effective_radius,
                    },
                });
            };
            let dist = c.z - p.bottom;
            if dist <= radius + 2. * p.envelope {
                let on_ground = Vec3::new(c.x, c.y, p.bottom);
                let on_body = Vec3::new(c.x, c.y, c.z - radius);
                add(Vec3::Z, on_ground, on_body, dist - radius, radius);
            }
            let dist = p.left - c.y;
            if dist <= radius {
                let on_wall = Vec3::new(c.x, p.left, c.z);
                let on_body = Vec3::new(c.x, c.y + radius, c.z);
                add(-Vec3::Y, on_wall, on_body, dist - radius, radius);
            }
            let dist = c.y - p.right;
            if dist <= radius {
                let on_wall = Vec3::new(c.x, p.right, c.z);
                let on_body = Vec3::new(c.x, c.y - radius, c.z);
                add(Vec3::Y, on_wall, on_body, dist - radius, radius);
            }
            let dist = p.front - c.x;
            if dist <= radius {
                let on_wall = Vec3::new(p.front, c.y, c.z);
                let on_body = Vec3::new(c.x + radius, c.y, c.z);
                add(-Vec3::X, on_wall, on_body, dist - radius, radius);
            }
            let dist = c.x - p.rear;
            if dist <= radius {
                let on_wall = Vec3::new(p.rear, c.y, c.z);
                let on_body = Vec3::new(c.x - radius, c.y, c.z);
                add(Vec3::X, on_wall, on_body, dist - radius, radius);
            }
            let Some(lattice) = &p.lattice else {
                continue;
            };
            if c.z - p.bottom > 3. * radius {
                continue;
            }
            // The four fixed spheres around the particle.
            let [sx, sy] = lattice.separation;
            let ix = ((c.x - p.rear) / sx).floor();
            let iy = ((c.y - p.right) / sy).floor();
            let x = [p.rear + ix * sx, p.rear + ix * sx + sx];
            let y = [p.right + iy * sy, p.right + iy * sy + sy];
            for (i, j) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
                let inside = |k: f64, n: u32| k >= 0. && k < f64::from(n);
                if !(self.compiled_quirks
                    || inside(ix + i as f64, lattice.count[0])
                        && inside(iy + j as f64, lattice.count[1]))
                {
                    continue;
                }
                let fixed = Vec3::new(x[i], y[j], p.bottom + radius);
                let delta = c - fixed;
                let dist2 = delta.norm_squared();
                let reach = 2. * radius + 2. * p.envelope;
                if dist2 >= reach * reach || dist2 < 1e-12 {
                    continue;
                }
                let dist = dist2.sqrt();
                let normal = delta / dist;
                add(
                    normal,
                    fixed + normal * radius,
                    c - normal * radius,
                    dist - 2. * radius,
                    radius / 2.,
                );
            }
        }
        hits
    }

    /// One step of the system with [Self::boundary_contacts], which replace
    /// its pending custom contacts. To add others, pass both lists to
    /// [System::set_custom_contacts] and step the system.
    pub fn step(&self, system: &mut System, dt: f64) -> Result<(), Error> {
        if !system.set_custom_contacts(&self.boundary_contacts(system)) {
            return Err(Error::InvalidBody);
        }
        let result = system.step(dt);
        if result.is_err() {
            system.set_custom_contacts(&[]);
        }
        result
    }

    /// GetPatchFront: the +X wall. This and the other walls are NaN before
    /// [Self::initialize].
    pub fn patch_front(&self) -> f64 {
        self.patch.map_or(f64::NAN, |p| p.front)
    }

    /// GetPatchRear: the -X wall.
    pub fn patch_rear(&self) -> f64 {
        self.patch.map_or(f64::NAN, |p| p.rear)
    }

    /// GetPatchLeft: the +Y wall.
    pub fn patch_left(&self) -> f64 {
        self.patch.map_or(f64::NAN, |p| p.left)
    }

    /// GetPatchRight: the -Y wall.
    pub fn patch_right(&self) -> f64 {
        self.patch.map_or(f64::NAN, |p| p.right)
    }

    /// GetPatchBottom.
    pub fn patch_bottom(&self) -> f64 {
        self.patch.map_or(f64::NAN, |p| p.bottom)
    }

    /// PatchMoved: whether the last [Self::synchronize] moved the patch.
    pub fn patch_moved(&self) -> bool {
        self.moved
    }

    /// GetNumParticles.
    pub fn particle_count(&self) -> usize {
        self.patch.map_or(0, |p| p.count)
    }

    /// Indices of the particles in the system.
    pub fn particle_bodies(&self) -> std::ops::Range<usize> {
        self.patch.map_or(0..0, |p| p.first..p.first + p.count)
    }

    /// Centres of the spheres fixed to the bottom, in the frame of the ground
    /// body, as the visual shapes of the C++ class, and their radius.
    pub fn fixed_spheres(&self) -> (Vec<Vec3>, f64) {
        let Some(p) = &self.patch else {
            return (Vec::new(), 0.);
        };
        let mut centers = Vec::new();
        if let Some(l) = &p.lattice {
            let mut x = -0.5 * p.length;
            for _ in 0..l.count[0] {
                let mut y = -0.5 * p.width;
                for _ in 0..l.count[1] {
                    centers.push(Vec3::new(x, y, p.radius));
                    y += l.separation[1];
                }
                x += l.separation[0];
            }
        }
        (centers, p.radius)
    }

    /// The visual box of the boundaries, 0.1 m thick below the bottom: its
    /// centre in the frame of the ground body and its lengths. None before
    /// [Self::initialize] or without [Self::set_visualization].
    pub fn boundary_box(&self) -> Option<(Vec3, Vec3)> {
        let p = self.patch.filter(|_| self.visualization)?;
        let half = 0.05;
        Some((
            Vec3::new(0., 0., -half),
            Vec3::new(p.length, p.width, 2. * half),
        ))
    }

    // The highest particle with its centre above the bottom.
    fn highest(&self, p: &Patch, system: &System) -> Option<Vec3> {
        let mut top = None;
        let mut z = p.bottom;
        for (_, b) in self.particles(p, system) {
            if b.position.z > z {
                z = b.position.z;
                top = Some(b.position);
            }
        }
        top
    }

    /// GetPoint: the highest point over all particles, whatever the location;
    /// `loc` on the bottom without a particle above it. The origin before
    /// [Self::initialize].
    pub fn point(&self, system: &System, loc: Vec3) -> Vec3 {
        let Some(p) = &self.patch else {
            return Vec3::ZERO;
        };
        match (self.highest(p, system), self.compiled_quirks) {
            (Some(c), true) => c,
            (None, true) => Vec3::ZERO,
            (Some(c), false) => c + Vec3::Z * p.radius,
            (None, false) => Vec3::new(loc.x, loc.y, p.bottom),
        }
    }

    /// GetHeight: the height of [Self::point]; the compiled class adds the
    /// radius to its particle centre.
    pub fn height(&self, system: &System, loc: Vec3) -> f64 {
        let radius = self.patch.map_or(0., |p| p.radius);
        let z = self.point(system, loc).z;
        if self.compiled_quirks {
            z + radius
        } else {
            z
        }
    }

    /// GetNormal: the vertical.
    pub fn normal(&self, _loc: Vec3) -> Vec3 {
        Vec3::Z
    }

    /// RegisterFrictionFunctor of ChTerrain.
    pub fn register_friction_functor(&mut self, functor: Option<FrictionFunctor>) {
        self.functor = functor;
    }

    /// GetCoefficientFriction: the functor, else the friction of the contact
    /// material.
    pub fn coefficient_friction(&self, loc: Vec3) -> f32 {
        self.functor
            .as_ref()
            .map_or(self.material.friction, |f| f(loc))
    }
}

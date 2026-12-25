// Copyright (c) 2021 projectchrono.org. BSD license, see LICENSE.
//! What `ChCollisionSystemMulticore` offers besides a run: its type, removal
//! of models, the active box, stage times, debug drawing, the box of a
//! model, the `ConvexShape` view of a stored shape and the class archive.
//! Lengths are in meters.

use super::prims::ConvexBody;
use super::system::{
    chrono_rotate, vmax, vmin, BodyState, CollisionOutcome, CollisionSystem, ShapeType,
};
use crate::geometry::archive::{Reader, Writer};
use crate::math::{Quat, Vec3};
use crate::physics::{CollisionLine, VIS_AABB, VIS_CONTACTS, VIS_SHAPES};

/// `ChCollisionSystem::Type`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CollisionSystemType {
    /// `BULLET`: the detection of [`crate::physics::System`].
    Bullet = 0,
    /// `MULTICORE`: [`CollisionSystem`].
    Multicore = 1,
}

/// `VIS_MAX_MODES`: one past the last single flag of [`VIS_SHAPES`],
/// [`VIS_AABB`] and [`VIS_CONTACTS`].
pub const VIS_MAX_MODES: u8 = VIS_CONTACTS + 1;

/// Most lines of one [`CollisionSystem::visualize`] call.
pub const MAX_LINES: usize = 1 << 18;

const BASE: &str = "N6chrono17ChCollisionSystemE";

impl CollisionSystemType {
    fn class_name(self) -> &'static str {
        match self {
            Self::Bullet => "ChCollisionSystemBullet",
            Self::Multicore => "ChCollisionSystemMulticore",
        }
    }

    /// `ArchiveOut` of the class as the ChArchiveOutJSON document
    /// `{"collision_system": {...}}`. C++ writes the two class versions
    /// and none of the settings, models or contacts.
    pub fn to_archive(self) -> Option<String> {
        Writer::document("collision_system", |w| {
            w.version(self.class_name(), 0);
            w.version(BASE, 0);
            Some(())
        })
    }

    /// `ArchiveIn`: the class of an archive written by C++ or
    /// [`Self::to_archive`]. None for malformed text, another class or
    /// version, or further fields.
    pub fn from_archive(text: &str) -> Option<Self> {
        Reader::document(text, |r, node| {
            let kind = [Self::Bullet, Self::Multicore]
                .into_iter()
                .find(|k| node.has(&format!("_version_{}", k.class_name())))?;
            r.version(node, kind.class_name(), 0)?;
            r.version(node, BASE, 0)?;
            Some(kind)
        })
    }
}

/// Seconds of the two parts of the last run: `GetTimerCollisionBroad` and
/// `GetTimerCollisionNarrow`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CollisionTimers {
    pub broad: f64,
    pub narrow: f64,
}

impl CollisionTimers {
    /// `ResetTimers`.
    pub fn reset(&mut self) {
        *self = Self::default();
    }
}

fn red() -> Vec3 {
    Vec3::new(1., 0., 0.)
}

fn quat_x(angle: f64) -> Quat {
    let (s, c) = (angle / 2.).sin_cos();
    Quat::new(c, s, 0., 0.)
}

// Lines in the frame of one shape.
struct Pen<'a> {
    out: &'a mut Vec<CollisionLine>,
    position: Vec3,
    rotation: Quat,
    color: Vec3,
}

const STEPS: i32 = 12;

impl Pen<'_> {
    fn line(&mut self, from: Vec3, to: Vec3) {
        let [from, to] = [from, to].map(|p| self.position + chrono_rotate(self.rotation, p));
        let color = self.color;
        self.out.push(CollisionLine { from, to, color });
    }

    // DrawBox.
    fn cuboid(&mut self, h: Vec3) {
        let p = [(-1., -1.), (1., -1.), (1., 1.), (-1., 1.)];
        let at = |i: usize, z: f64| Vec3::new(p[i % 4].0 * h.x, p[i % 4].1 * h.y, z * h.z);
        for i in 0..4 {
            self.line(at(i, -1.), at(i + 1, -1.));
        }
        for i in 0..4 {
            self.line(at(i, -1.), at(i, 1.));
        }
        for i in 0..4 {
            self.line(at(i, 1.), at(i + 1, 1.));
        }
    }

    // DrawHemisphere: the half of a sphere around the local +Y axis.
    fn hemisphere(&mut self, radius: f64) {
        for j in 0..3 {
            let (s0, c0) = f64::from(30 * j).to_radians().sin_cos();
            let (s1, c1) = f64::from(30 * (j + 1)).to_radians().sin_cos();
            let ring = |s: f64, c: f64, i: i32| {
                let (sa, ca) = f64::from(30 * i).to_radians().sin_cos();
                Vec3::new(radius * c * ca, radius * s, radius * c * sa)
            };
            for i in 0..STEPS {
                self.line(ring(s0, c0, i), ring(s1, c1, i));
                self.line(ring(s0, c0, i), ring(s0, c0, i + 1));
            }
        }
    }

    // A hemisphere at `offset` along local Z with its pole turned by
    // `angle` about local X.
    fn cap(&mut self, offset: f64, angle: f64, radius: f64) {
        let (position, rotation) = (self.position, self.rotation);
        self.position = position + chrono_rotate(rotation, Vec3::new(0., 0., offset));
        self.rotation = rotation * quat_x(angle);
        self.hemisphere(radius);
        (self.position, self.rotation) = (position, rotation);
    }
}

fn circle(radius: f64, i: i32, z: f64) -> Vec3 {
    let (s, c) = f64::from(30 * i).to_radians().sin_cos();
    Vec3::new(radius * c, radius * s, z)
}

impl CollisionSystem {
    /// `GetType`.
    pub fn system_type(&self) -> CollisionSystemType {
        CollisionSystemType::Multicore
    }

    /// `Clear`: remove every model with its shapes and hull points. The
    /// settings stay. With `compiled_quirks` nothing changes, as C++ empties
    /// only its list of models (ChCollisionSystemMulticore.cpp:185): the
    /// next run still finds the contacts of the shapes, and `ReportContacts`
    /// then reads the freed models.
    pub fn clear(&mut self) {
        if !self.compiled_quirks {
            self.shapes.clear();
            self.convex.clear();
        }
    }

    /// `Remove`: take the shapes and hull points of the models of `body` out
    /// of the system. The other shapes keep their order and move up. False,
    /// with nothing changed, for a body without shapes, and always with
    /// `compiled_quirks`: C++ throws (ChCollisionSystemMulticore.cpp:193).
    pub fn remove(&mut self, body: usize) -> bool {
        if self.compiled_quirks || !self.shapes.iter().any(|s| s.body == body) {
            return false;
        }
        let points = std::mem::take(&mut self.convex);
        self.shapes.retain(|s| s.body != body);
        for s in &mut self.shapes {
            if s.kind == ShapeType::ConvexHull {
                let (start, n) = s.hull;
                s.hull.0 = self.convex.len();
                s.b.y = s.hull.0 as f64;
                self.convex.extend_from_slice(&points[start..start + n]);
            }
        }
        true
    }

    /// `GetActiveBoundingBox`: the corners of the active box, or None while
    /// it is off (C++ then returns false with unset corners).
    pub fn active_box(&self) -> Option<(Vec3, Vec3)> {
        self.active_box
    }

    /// `ChCollisionModelMulticore::OnFamilyChange`, which C++ calls when the
    /// family of a model changes after `Add`: the shapes of `body` take the
    /// new group bits and mask ([`Self::set_family`]). With
    /// `compiled_quirks` the shapes keep the family of `Add`, as the C++
    /// override is empty (ChCollisionModelMulticore.h:74). False for a body
    /// without shapes.
    pub fn on_family_change(&mut self, body: usize, family: i16, mask: i16) -> bool {
        if self.compiled_quirks {
            return self.shapes.iter().any(|s| s.body == body);
        }
        self.set_family(body, family, mask)
    }

    /// `Run` with its two timers, which it resets first. `clock` counts
    /// nanoseconds. None, with the times at zero, where [`Self::run`] gives
    /// None.
    pub fn run_timed(
        &self,
        bodies: &[BodyState],
        clock: &mut dyn FnMut() -> u64,
        timers: &mut CollisionTimers,
    ) -> Option<CollisionOutcome> {
        timers.reset();
        let t0 = clock();
        let stage = self.run_broadphase(bodies, None)?;
        let t1 = clock();
        let out = self.run_narrowphase(bodies, stage)?;
        let t2 = clock();
        timers.broad = t1.saturating_sub(t0) as f64 * 1e-9;
        timers.narrow = t2.saturating_sub(t1) as f64 * 1e-9;
        Some(out)
    }

    fn matches(&self, outcome: &CollisionOutcome) -> bool {
        outcome.shape_position.len() == self.shapes.len()
    }

    /// `ConvexShape(index, data)` of ChConvexShape.h: shape `index` with the
    /// global pose of the last run (`A`, `R`) and its sizes. `Type` is the
    /// kind in [`Self::shapes`], `Size` is [`Self::shape_size`]. A
    /// triangle has its vertices in the global frame. With
    /// `compiled_quirks` the half-length of a capsule is its radius. None
    /// for an index out of range or the outcome of other shapes.
    pub fn shape_view(&self, index: usize, outcome: &CollisionOutcome) -> Option<ConvexBody> {
        if !self.matches(outcome) || index >= self.shapes.len() {
            return None;
        }
        let triangle = outcome
            .triangles
            .get(outcome.triangle_of[index])
            .copied()
            .unwrap_or([Vec3::ZERO; 3]);
        self.convex_body(
            index,
            outcome.shape_position[index],
            outcome.shape_rotation[index],
            triangle,
        )
    }

    /// `ConvexShape::Size` (`length_rigid`): the points of a hull and 1 for
    /// every other shape. None for an index out of range.
    pub fn shape_size(&self, index: usize) -> Option<usize> {
        Some(self.shapes.get(index)?.hull.1)
    }

    /// `ChCollisionModelMulticore::GetBoundingBox`: the box around the AABBs
    /// of the shapes of `body` in the last run. None for a body without
    /// shapes or the outcome of other shapes. With `compiled_quirks` the box
    /// is inverted, from the largest to the smallest number: C++ sets the
    /// corners in the constructor (ChCollisionModelMulticore.cpp:35) and
    /// never after.
    pub fn model_box(&self, body: usize, outcome: &CollisionOutcome) -> Option<(Vec3, Vec3)> {
        if outcome.aabb_min.len() != self.shapes.len() {
            return None;
        }
        let max = Vec3::new(f64::MAX, f64::MAX, f64::MAX);
        let mut own = (0..self.shapes.len())
            .filter(|&i| self.shapes[i].body == body)
            .peekable();
        own.peek()?;
        if self.compiled_quirks {
            return Some((max, -max));
        }
        Some(own.fold((max, -max), |(lo, hi), i| {
            (vmin(lo, outcome.aabb_min[i]), vmax(hi, outcome.aabb_max[i]))
        }))
    }

    /// `Visualize`: the lines that C++ sends to its VisualizationCallback,
    /// in its order: red shapes ([`VIS_SHAPES`]) grown by the envelope, blue
    /// AABBs ([`VIS_AABB`]) and yellow contact normals
    /// ([`VIS_CONTACTS`]) of length `normal_scale` from the second contact
    /// point. As in C++ an ellipsoid, a rounded shape and a hull have no
    /// shape lines. None for an unknown flag, a scale that is not finite,
    /// the outcome of other shapes and more than [`MAX_LINES`] lines.
    ///
    /// With `compiled_quirks` false the lines follow the shapes of the
    /// narrowphase instead of these defects (ChCollisionSystemMulticore.cpp):
    /// 1. a capsule takes its size from entry k of the boxes, cylinders,
    ///    cones and ellipsoids, k its number among the capsules (line 804),
    ///    and the radius for the half-length; without such an entry C++
    ///    reads past the array and no line is drawn here;
    /// 2. both of its caps bulge along local Y, although its axis is Z
    ///    (lines 735-741), and stand one envelope too far out;
    /// 3. a cone stands on the plane z = 0 with twice its radius for the
    ///    height (lines 706 and 813); the narrowphase centers it.
    pub fn visualize(
        &self,
        outcome: &CollisionOutcome,
        flags: u8,
        normal_scale: f64,
    ) -> Option<Vec<CollisionLine>> {
        if flags & !(VIS_SHAPES | VIS_AABB | VIS_CONTACTS) != 0
            || !normal_scale.is_finite()
            || !self.matches(outcome)
        {
            return None;
        }
        let on = |flag, lines: usize| if flags & flag != 0 { lines } else { 0 };
        let shape_lines = |kind| match kind {
            ShapeType::Sphere => 144,
            ShapeType::Box => 12,
            ShapeType::Cylinder => 36,
            ShapeType::Capsule => 156,
            ShapeType::Cone => 24,
            ShapeType::Triangle => 3,
            _ => 0,
        };
        let count = on(
            VIS_SHAPES,
            self.shapes.iter().map(|s| shape_lines(s.kind)).sum(),
        ) + on(VIS_AABB, 12 * self.shapes.len())
            + on(VIS_CONTACTS, outcome.contacts.len());
        if count > MAX_LINES {
            return None;
        }
        let mut out = Vec::with_capacity(count);
        if flags & VIS_SHAPES != 0 {
            self.shape_lines(outcome, &mut out);
        }
        if flags & VIS_AABB != 0 {
            for (&lo, &hi) in outcome.aabb_min.iter().zip(&outcome.aabb_max) {
                Pen {
                    out: &mut out,
                    position: 0.5 * (hi + lo),
                    rotation: Quat::IDENTITY,
                    color: Vec3::new(0., 0., 1.),
                }
                .cuboid(0.5 * (hi - lo));
            }
        }
        if flags & VIS_CONTACTS != 0 {
            out.extend(outcome.contacts.iter().map(|c| CollisionLine {
                from: c.point_b,
                to: c.point_b + normal_scale * c.normal,
                color: Vec3::new(1., 1., 0.),
            }));
        }
        Some(out)
    }

    // VisualizeShapes.
    fn shape_lines(&self, outcome: &CollisionOutcome, out: &mut Vec<CollisionLine>) {
        let env = self.envelope;
        // `box_like_rigid`, which C++ reads for a capsule.
        let mut box_like = self.shapes.iter().filter_map(|s| {
            matches!(
                s.kind,
                ShapeType::Ellipsoid | ShapeType::Box | ShapeType::Cylinder | ShapeType::Cone
            )
            .then_some(s.b)
        });
        for (i, s) in self.shapes.iter().enumerate() {
            let mut pen = Pen {
                out,
                position: outcome.shape_position[i],
                rotation: outcome.shape_rotation[i],
                color: red(),
            };
            match s.kind {
                ShapeType::Sphere => {
                    pen.cap(0., 0., s.b.x + env);
                    pen.cap(0., std::f64::consts::PI, s.b.x + env);
                }
                ShapeType::Box => pen.cuboid(s.b + Vec3::new(env, env, env)),
                ShapeType::Cylinder => {
                    let (r, h) = (s.b.x + env, s.b.z + env);
                    for k in 0..STEPS {
                        pen.line(circle(r, k, -h), circle(r, k, h));
                        pen.line(circle(r, k, -h), circle(r, k + 1, -h));
                        pen.line(circle(r, k, h), circle(r, k + 1, h));
                    }
                }
                ShapeType::Capsule => {
                    let (b, h) = if self.compiled_quirks {
                        let Some(b) = box_like.next() else { continue };
                        (b, b.y + env)
                    } else {
                        (s.b, s.b.z)
                    };
                    let r = b.x + env;
                    for k in 1..=STEPS {
                        pen.line(circle(r, k, -h), circle(r, k, h));
                    }
                    let (up, down) = if self.compiled_quirks {
                        (0., std::f64::consts::PI)
                    } else {
                        (std::f64::consts::FRAC_PI_2, -std::f64::consts::FRAC_PI_2)
                    };
                    pen.cap(h, up, r);
                    pen.cap(-h, down, r);
                }
                ShapeType::Cone => {
                    let r = s.b.x + env;
                    let (base, apex) = if self.compiled_quirks {
                        (0., 2. * (s.b.y + env))
                    } else {
                        (-(s.b.z + env), s.b.z + env)
                    };
                    for k in 0..STEPS {
                        pen.line(circle(r, k, base), Vec3::new(0., 0., apex));
                        pen.line(circle(r, k, base), circle(r, k + 1, base));
                    }
                }
                ShapeType::Triangle => {
                    let [a, b, c] = outcome.triangles[outcome.triangle_of[i]];
                    let color = red();
                    out.extend([(a, b), (b, c), (c, a)].map(|(from, to)| CollisionLine {
                        from,
                        to,
                        color,
                    }));
                }
                ShapeType::Ellipsoid
                | ShapeType::RoundedBox
                | ShapeType::RoundedCylinder
                | ShapeType::ConvexHull => {}
            }
        }
    }
}

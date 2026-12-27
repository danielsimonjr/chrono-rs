// Copyright (c) 2021 projectchrono.org. BSD license, see LICENSE.
//! The multicore collision system: `ChCollisionSystemMulticore` with the
//! shape storage of `ChCollisionData` (shape_container), the shape mapping of
//! `ChCollisionModelMulticore::Populate`, the AABBs of `GenerateAABB`, the
//! active bounding box and the narrowphase dispatch of ChNarrowphase.cpp
//! (`PreprocessCount`, `PreprocessLocalToParent`, `DispatchMPR`,
//! `DispatchPRIMS`, `DispatchHybridMPR` and the compaction of
//! `ProcessRigidRigid`). The broadphase is [`grid_broadphase`](super::broadphase::grid_broadphase), the pair
//! routines [`prims_collision`] and [`mpr_collision`]. Lengths are in meters,
//! bodies are posed at their centers of mass (plain `ChBody`), shapes are
//! given in the body frame. Results follow a run with one thread.

use super::broadphase::{
    grid_broadphase_bounded, hash_index, hash_min, GridBody, GridOutcome, GridShape, GridType,
};
use super::broadphase::{MAX_GRID_BODIES, MAX_GRID_SHAPES};
use super::mpr::mpr_collision;
use super::prims::{
    mult, prims_collision, rotate, valid, ConvexBody, ConvexShape, PrimsOptions,
    DEFAULT_EDGE_RADIUS,
};
use crate::math::{Quat, Vec3};

/// Most convex hull points of all models together.
pub const MAX_CONVEX_POINTS: usize = 1 << 18;
/// Most contacts of one run.
pub const MAX_SYSTEM_CONTACTS: usize = 1 << 17;

/// A collision shape of a `ChCollisionModel`, with the parameters of its
/// `ChCollisionShape` class. Types without a multicore counterpart are
/// skipped by `Populate` and have no variant here.
#[derive(Clone, Debug, PartialEq)]
pub enum ModelShape {
    /// `ChCollisionShapeSphere`.
    Sphere { radius: f64 },
    /// `ChCollisionShapeEllipsoid` with its semi-axes.
    Ellipsoid { semi_axes: Vec3 },
    /// `ChCollisionShapeBox` with its half-lengths.
    Box { half: Vec3 },
    /// `ChCollisionShapeCylinder` along local Z: radius and full height.
    Cylinder { radius: f64, height: f64 },
    /// `ChCollisionShapeCapsule` along local Z: radius and height of the
    /// cylindrical part.
    Capsule { radius: f64, height: f64 },
    /// `ChCollisionShapeCone` along local Z: base radius and full height.
    Cone { radius: f64, height: f64 },
    /// `ChCollisionShapeConvexHull` with its points in the shape frame.
    ConvexHull(Vec<Vec3>),
    /// `ChCollisionShapeRoundedBox`: outer half-lengths and sweep radius.
    RoundedBox { half: Vec3, sweep: f64 },
    /// `ChCollisionShapeRoundedCylinder`: radius, height and sweep radius.
    RoundedCylinder {
        radius: f64,
        height: f64,
        sweep: f64,
    },
    /// `ChCollisionShapeTriangle` with vertices in the shape frame.
    Triangle([Vec3; 3]),
    /// `ChCollisionShapeTriangleMesh`: one triangle shape per face.
    TriangleMesh(Vec<[Vec3; 3]>),
}

/// A shape instance of a model: the shape and its frame in the body frame.
#[derive(Clone, Debug, PartialEq)]
pub struct ShapeInstance {
    pub shape: ModelShape,
    pub position: Vec3,
    pub rotation: Quat,
}

/// Body state read by `PreProcess`: center of mass, orientation and the
/// `IsActive` and `IsCollisionEnabled` flags.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyState {
    pub position: Vec3,
    pub rotation: Quat,
    pub active: bool,
    pub collide: bool,
}

/// `ChNarrowphase::Algorithm`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Narrowphase {
    Mpr,
    Prims,
    #[default]
    Hybrid,
}

/// `ChCollisionShape::Type` numbers of the stored shapes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShapeType {
    Sphere = 0,
    Ellipsoid = 1,
    Box = 2,
    RoundedBox = 3,
    Cylinder = 4,
    RoundedCylinder = 5,
    Capsule = 6,
    ConvexHull = 7,
    Triangle = 12,
    Cone = 14,
}

/// One entry of `ChCollisionData::shape_data`: type, `ObA_rigid`,
/// `ObR_rigid`, the B and C vectors of `ctCollisionShape`, the hull range
/// (`start_rigid`, `length_rigid`), body (`id_rigid`), family and mask
/// (`fam_rigid`) and the index in its model (`local_rigid`). Triangles keep
/// their vertices in A, B and C, relative to the body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StoredShape {
    pub kind: ShapeType,
    pub a: Vec3,
    pub r: Quat,
    pub b: Vec3,
    pub c: Vec3,
    pub hull: (usize, usize),
    pub body: usize,
    pub family: i16,
    pub mask: i16,
    pub local: usize,
}

/// One rigid contact: bodies (`bids_rigid_rigid`), shapes
/// (`contact_shapeIDs`), normal from the first shape to the second, points
/// on each, signed distance (negative in penetration) and effective radius.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RigidContact {
    pub bodies: (usize, usize),
    pub shapes: (usize, usize),
    pub normal: Vec3,
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub depth: f64,
    pub effective_radius: f64,
}

/// Most contacts of one particle with rigid shapes
/// (`ChNarrowphase::max_rigid_neighbors`).
pub const MAX_RIGID_NEIGHBORS: usize = 32;
/// Most particle-bin entries of one rigid-particle pass.
pub const MAX_PARTICLE_BIN_ENTRIES: usize = 1 << 20;

/// One contact of [`CollisionSystem::rigid_particle`]: the particle (sorted
/// index), the body of the shape (`neighbor_rigid_particle`), the normal
/// from the shape to the particle, the point on the shape (m) and the
/// signed distance (m, negative in penetration).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ParticleContact {
    pub particle: usize,
    pub body: usize,
    pub normal: Vec3,
    pub point: Vec3,
    pub depth: f64,
}

/// Results of [`CollisionSystem::run`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CollisionOutcome {
    /// Body active flags after the active bounding box (`active_rigid`).
    pub active: Vec<bool>,
    /// Global AABB of each shape (`aabb_min`, `aabb_max` before the offset).
    pub aabb_min: Vec<Vec3>,
    pub aabb_max: Vec<Vec3>,
    /// Global pose of each shape (`obj_data_A_global`, `obj_data_R_global`)
    /// and the global triangle vertices.
    pub shape_position: Vec<Vec3>,
    pub shape_rotation: Vec<Quat>,
    pub triangles: Vec<[Vec3; 3]>,
    /// Index in `triangles` of each triangle shape (`usize::MAX` otherwise).
    pub triangle_of: Vec<usize>,
    /// The grid, its pairs and bin entries; `None` without colliding shapes.
    pub grid: Option<GridOutcome>,
    pub contacts: Vec<RigidContact>,
}

/// `ChCollisionSystemMulticore` with its `ChCollisionData`.
///
/// With `compiled_quirks` false the documented behavior replaces four C++
/// defects; with true each gives the compiled result:
/// 1. `Add` stores a capsule as (radius, B.y) with B = (radius, radius,
///    height/2) (ChCollisionSystemMulticore.cpp:144), so the half-length of
///    every capsule is its radius; documented: height / 2.
/// 2. `GenerateAABB` gives a capsule the half-extents (r, r + h, r) along
///    local Y (ChCollisionSystemMulticore.cpp:509) while the narrowphase
///    puts its axis on local Z; documented: (r, r, r + h).
/// 3. The AABB of a convex hull rotates the shape offset by the shape
///    rotation as well, `Rotate(p + lpos, rot)` (ChCollisionSystemMulticore.cpp:432);
///    documented: `Rotate(lpos, body) + Rotate(p, rot)`, the pose the
///    narrowphase uses.
/// 4. `SetBroadphaseGridSize` selects FIXED_RESOLUTION
///    (ChCollisionSystemMulticore.cpp:59), so the bin size is ignored;
///    documented: FIXED_BIN_SIZE (see [`CollisionSystem::set_grid_size`]).
///
/// The MPR capsule axis follows the same flag (see [`mpr_collision`]).
#[derive(Clone, Debug)]
pub struct CollisionSystem {
    pub(super) shapes: Vec<StoredShape>,
    pub(super) convex: Vec<Vec3>,
    pub(super) envelope: f64,
    edge_radius: f64,
    effective_radius: f64,
    grid: GridType,
    algorithm: Narrowphase,
    pub(super) active_box: Option<(Vec3, Vec3)>,
    pub(super) compiled_quirks: bool,
}

fn finite_unit(q: Quat) -> bool {
    let n = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    n.is_finite() && (n - 1.).abs() <= 1e-9
}

// ChQuaternion::Rotate (matrix polynomial of Chrono core).
pub(super) fn chrono_rotate(q: Quat, v: Vec3) -> Vec3 {
    let m = crate::rotation::raw_quat_matrix(q);
    Vec3::new(
        m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
        m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
        m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
    )
}

// AbsRotate of multicore_math.
pub(crate) fn abs_rotate(q: Quat, v: Vec3) -> Vec3 {
    let (e0e0, e1e1, e2e2, e3e3) = (q.w * q.w, q.x * q.x, q.y * q.y, q.z * q.z);
    let (e0e1, e0e2, e0e3) = (q.w * q.x, q.w * q.y, q.w * q.z);
    let (e1e2, e1e3, e2e3) = (q.x * q.y, q.x * q.z, q.y * q.z);
    Vec3::new(
        ((e0e0 + e1e1) * 2. - 1.).abs() * v.x
            + ((e1e2 - e0e3) * 2.).abs() * v.y
            + ((e1e3 + e0e2) * 2.).abs() * v.z,
        ((e1e2 + e0e3) * 2.).abs() * v.x
            + ((e0e0 + e2e2) * 2. - 1.).abs() * v.y
            + ((e2e3 - e0e1) * 2.).abs() * v.z,
        ((e1e3 - e0e2) * 2.).abs() * v.x
            + ((e2e3 + e0e1) * 2.).abs() * v.y
            + ((e0e0 + e3e3) * 2. - 1.).abs() * v.z,
    )
}

fn splat(x: f64) -> Vec3 {
    Vec3::new(x, x, x)
}

pub(super) fn vmin(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z))
}

pub(super) fn vmax(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z))
}

impl CollisionSystem {
    /// An empty system with the C++ defaults: envelope 0.03
    /// (`ChCollisionModel::GetDefaultSuggestedEnvelope`), edge and effective
    /// radius 0.1, a 10 × 10 × 10 grid and the hybrid narrowphase.
    pub fn new(compiled_quirks: bool) -> Self {
        Self {
            shapes: Vec::new(),
            convex: Vec::new(),
            envelope: 0.03,
            edge_radius: DEFAULT_EDGE_RADIUS,
            effective_radius: 0.1,
            grid: GridType::default(),
            algorithm: Narrowphase::Hybrid,
            active_box: None,
            compiled_quirks,
        }
    }

    /// `SetEnvelope`. None, unchanged, for a negative or non-finite value.
    pub fn set_envelope(&mut self, envelope: f64) -> Option<()> {
        (envelope.is_finite() && envelope >= 0.).then(|| self.envelope = envelope)
    }

    /// `ChNarrowphase::SetDefaultEdgeRadius` and
    /// `ChCollisionInfo::SetDefaultEffectiveCurvatureRadius` (MPR contacts).
    /// None, unchanged, unless both are finite and positive.
    pub fn set_radii(&mut self, edge: f64, effective: f64) -> Option<()> {
        let ok = |x: f64| x.is_finite() && x > 0.;
        (ok(edge) && ok(effective)).then(|| {
            self.edge_radius = edge;
            self.effective_radius = effective;
        })
    }

    /// `SetBroadphaseGridResolution`. None, unchanged, for a zero count.
    pub fn set_grid_resolution(&mut self, bins: [u32; 3]) -> Option<()> {
        (!bins.contains(&0)).then(|| self.grid = GridType::FixedResolution(bins))
    }

    /// `SetBroadphaseGridSize`: a fixed bin size, or with `compiled_quirks`
    /// the C++ switch to FIXED_RESOLUTION with the previous resolution
    /// (10 bins per axis if none was set). None, unchanged, unless the size
    /// is finite and positive.
    pub fn set_grid_size(&mut self, size: Vec3) -> Option<()> {
        if !(size.is_finite() && size.x > 0. && size.y > 0. && size.z > 0.) {
            return None;
        }
        self.grid = if self.compiled_quirks {
            match self.grid {
                GridType::FixedResolution(r) => GridType::FixedResolution(r),
                _ => GridType::default(),
            }
        } else {
            GridType::FixedBinSize(size)
        };
        Some(())
    }

    /// `SetBroadphaseGridDensity`. None, unchanged, unless finite and positive.
    pub fn set_grid_density(&mut self, density: f64) -> Option<()> {
        (density.is_finite() && density > 0.).then(|| self.grid = GridType::FixedDensity(density))
    }

    /// `SetNarrowphaseAlgorithm`.
    pub fn set_narrowphase(&mut self, algorithm: Narrowphase) {
        self.algorithm = algorithm;
    }

    /// `EnableActiveBoundingBox`. None, unchanged, for a non-finite corner.
    pub fn enable_active_box(&mut self, min: Vec3, max: Vec3) -> Option<()> {
        (min.is_finite() && max.is_finite()).then(|| self.active_box = Some((min, max)))
    }

    /// Grid rule in effect.
    pub fn grid(&self) -> GridType {
        self.grid
    }

    /// The stored shapes, in `Add` order.
    pub fn shapes(&self) -> &[StoredShape] {
        &self.shapes
    }

    /// Move the triangle shapes of `body`: the vertices of each, relative to
    /// the body frame, in the order the body added them (the writes into
    /// `shape_data.triangle_rigid` of
    /// `ChVehicleCosimTerrainNodeGranularOMP::UpdateMeshProxy`, which moves a
    /// mesh between steps). False, with nothing changed, when the body has
    /// another number of triangle shapes, or for a vertex that is not
    /// finite or a degenerate triangle.
    pub fn set_body_triangles(&mut self, body: usize, triangles: &[[Vec3; 3]]) -> bool {
        let slots: Vec<usize> = (0..self.shapes.len())
            .filter(|&i| self.shapes[i].body == body && self.shapes[i].kind == ShapeType::Triangle)
            .collect();
        let valid_triangle = |t: &[Vec3; 3]| {
            valid(&ConvexBody {
                shape: ConvexShape::Triangle(*t),
                position: Vec3::ZERO,
                rotation: Quat::IDENTITY,
            })
        };
        if slots.len() != triangles.len() || !triangles.iter().all(valid_triangle) {
            return false;
        }
        for (&i, t) in slots.iter().zip(triangles) {
            let s = &mut self.shapes[i];
            [s.a, s.b, s.c] = *t;
        }
        true
    }

    /// `SetFamily` and `DisallowCollisionsWith` of the model of `body`: the
    /// family group bits and mask of all its shapes (family k is bit k). False,
    /// with nothing changed, for a body without shapes.
    pub fn set_family(&mut self, body: usize, family: i16, mask: i16) -> bool {
        let mut found = false;
        for s in self.shapes.iter_mut().filter(|s| s.body == body) {
            (s.family, s.mask) = (family, mask);
            found = true;
        }
        found
    }

    /// `SetNumThreads` of ChCollisionSystemChronoMulticore, which is empty in
    /// C++: the system runs with the threads of ChSystemMulticore. Here every
    /// run uses one thread and the results are those of one thread in C++.
    pub fn set_num_threads(&mut self, _threads: usize) {}

    /// `ReportProximities` of ChCollisionSystemChronoMulticore, which is
    /// empty in C++: the multicore system reports no pair of near shapes to a
    /// proximity container. Always empty, whatever the last run found.
    pub fn report_proximities(&self) -> Vec<(usize, usize)> {
        Vec::new()
    }

    /// Hull points of all models (`convex_rigid`).
    pub fn convex_points(&self) -> &[Vec3] {
        &self.convex
    }

    /// `Add` of a model with `Populate`: each instance becomes one stored
    /// shape, a mesh one triangle per face. `family` and `mask` are the
    /// group bits and mask of `ChCollisionModel`. Returns the index of the
    /// first stored shape, or None, with nothing stored, for a body index of
    /// [`MAX_GRID_BODIES`] or more, a non-finite frame or a rotation that is
    /// not a unit quaternion, an invalid shape (as for [`prims_collision`]:
    /// sizes positive, a sweep radius no larger than the sizes, triangles
    /// not degenerate, hulls of 1 to
    /// [`MAX_HULL_POINTS`](super::prims::MAX_HULL_POINTS) finite points), more
    /// than [`MAX_GRID_SHAPES`] shapes or [`MAX_CONVEX_POINTS`] hull points
    /// in all.
    pub fn add(
        &mut self,
        body: usize,
        family: i16,
        mask: i16,
        instances: &[ShapeInstance],
    ) -> Option<usize> {
        if body >= MAX_GRID_BODIES {
            return None;
        }
        let mut count = 0usize;
        let mut points = 0usize;
        for inst in instances {
            if !(inst.position.is_finite() && finite_unit(inst.rotation)) {
                return None;
            }
            count += match &inst.shape {
                ModelShape::TriangleMesh(t) => t.len(),
                _ => 1,
            };
            if let ModelShape::ConvexHull(p) = &inst.shape {
                points += p.len();
            }
            if count > MAX_GRID_SHAPES - self.shapes.len()
                || points > MAX_CONVEX_POINTS - self.convex.len()
            {
                return None;
            }
            let probe = |shape| {
                valid(&ConvexBody {
                    shape,
                    position: Vec3::ZERO,
                    rotation: Quat::IDENTITY,
                })
            };
            let ok = match &inst.shape {
                &ModelShape::Sphere { radius } => probe(ConvexShape::Sphere { radius }),
                &ModelShape::Ellipsoid { semi_axes } => probe(ConvexShape::Ellipsoid { semi_axes }),
                &ModelShape::Box { half } => probe(ConvexShape::Box { half }),
                &ModelShape::Cylinder { radius, height } => probe(ConvexShape::Cylinder {
                    radius,
                    half_length: height / 2.,
                }),
                &ModelShape::Capsule { radius, height } => probe(ConvexShape::Capsule {
                    radius,
                    half_length: height / 2.,
                }),
                &ModelShape::Cone { radius, height } => probe(ConvexShape::Cone {
                    radius,
                    half_height: height / 2.,
                }),
                ModelShape::ConvexHull(p) => probe(ConvexShape::ConvexHull(p.clone())),
                &ModelShape::RoundedBox { half, sweep } => {
                    probe(ConvexShape::RoundedBox { half, sweep })
                }
                &ModelShape::RoundedCylinder {
                    radius,
                    height,
                    sweep,
                } => probe(ConvexShape::RoundedCylinder {
                    radius,
                    half_length: height / 2.,
                    sweep,
                }),
                ModelShape::Triangle(t) => probe(ConvexShape::Triangle(*t)),
                ModelShape::TriangleMesh(ts) => ts.iter().all(|t| probe(ConvexShape::Triangle(*t))),
            };
            if !ok {
                return None;
            }
        }
        let first = self.shapes.len();
        let mut local = 0;
        for inst in instances {
            let (a, r) = (inst.position, inst.rotation);
            let mut push = |kind, a, r, b, c, hull: (usize, usize)| {
                self.shapes.push(StoredShape {
                    kind,
                    a,
                    r,
                    b,
                    c,
                    hull,
                    body,
                    family,
                    mask,
                    local,
                });
                local += 1;
            };
            let tri = |t: &[Vec3; 3]| t.map(|p| a + chrono_rotate(r, p));
            let id = Quat::IDENTITY;
            match &inst.shape {
                &ModelShape::Sphere { radius } => push(
                    ShapeType::Sphere,
                    a,
                    id,
                    Vec3::new(radius, 0., 0.),
                    Vec3::ZERO,
                    (0, 1),
                ),
                &ModelShape::Ellipsoid { semi_axes } => {
                    push(ShapeType::Ellipsoid, a, r, semi_axes, Vec3::ZERO, (0, 1))
                }
                &ModelShape::Box { half } => push(ShapeType::Box, a, r, half, Vec3::ZERO, (0, 1)),
                &ModelShape::Cylinder { radius, height } => push(
                    ShapeType::Cylinder,
                    a,
                    r,
                    Vec3::new(radius, radius, height / 2.),
                    Vec3::ZERO,
                    (0, 1),
                ),
                &ModelShape::Capsule { radius, height } => push(
                    ShapeType::Capsule,
                    a,
                    r,
                    Vec3::new(radius, radius, height / 2.),
                    Vec3::ZERO,
                    (0, 1),
                ),
                &ModelShape::Cone { radius, height } => push(
                    ShapeType::Cone,
                    a,
                    r,
                    Vec3::new(radius, radius, height / 2.),
                    Vec3::ZERO,
                    (0, 1),
                ),
                ModelShape::ConvexHull(p) => {
                    let start = self.convex.len();
                    self.convex.extend_from_slice(p);
                    let b = Vec3::new(p.len() as f64, start as f64, 0.);
                    push(ShapeType::ConvexHull, a, r, b, Vec3::ZERO, (start, p.len()));
                }
                &ModelShape::RoundedBox { half, sweep } => push(
                    ShapeType::RoundedBox,
                    a,
                    r,
                    half,
                    Vec3::new(sweep, 0., 0.),
                    (0, 1),
                ),
                &ModelShape::RoundedCylinder {
                    radius,
                    height,
                    sweep,
                } => push(
                    ShapeType::RoundedCylinder,
                    a,
                    r,
                    Vec3::new(radius, radius, height / 2.),
                    Vec3::new(sweep, 0., 0.),
                    (0, 1),
                ),
                ModelShape::Triangle(t) => {
                    let [p1, p2, p3] = tri(t);
                    push(ShapeType::Triangle, p1, id, p2, p3, (0, 1));
                }
                ModelShape::TriangleMesh(ts) => {
                    for t in ts {
                        let [p1, p2, p3] = tri(t);
                        push(ShapeType::Triangle, p1, id, p2, p3, (0, 1));
                    }
                }
            }
        }
        Some(first)
    }

    // Capsule as stored in `capsule_rigid`: (radius, half-length).
    fn capsule(&self, s: &StoredShape) -> (f64, f64) {
        (s.b.x, if self.compiled_quirks { s.b.y } else { s.b.z })
    }

    /// The convex body of shape `index` at the given global pose (the
    /// `ConvexShape` of ChConvexShape.h). Triangles use `triangle`.
    pub fn convex_body(
        &self,
        index: usize,
        position: Vec3,
        rotation: Quat,
        triangle: [Vec3; 3],
    ) -> Option<ConvexBody> {
        let s = self.shapes.get(index)?;
        let b = s.b;
        let shape = match s.kind {
            ShapeType::Sphere => ConvexShape::Sphere { radius: b.x },
            ShapeType::Ellipsoid => ConvexShape::Ellipsoid { semi_axes: b },
            ShapeType::Box => ConvexShape::Box { half: b },
            ShapeType::Cylinder => ConvexShape::Cylinder {
                radius: b.x,
                half_length: b.z,
            },
            ShapeType::Cone => ConvexShape::Cone {
                radius: b.x,
                half_height: b.z,
            },
            ShapeType::Capsule => {
                let (radius, half_length) = self.capsule(s);
                ConvexShape::Capsule {
                    radius,
                    half_length,
                }
            }
            ShapeType::RoundedBox => ConvexShape::RoundedBox {
                half: b,
                sweep: s.c.x,
            },
            ShapeType::RoundedCylinder => ConvexShape::RoundedCylinder {
                radius: b.x,
                half_length: b.z,
                sweep: s.c.x,
            },
            ShapeType::ConvexHull => {
                ConvexShape::ConvexHull(self.convex[s.hull.0..s.hull.0 + s.hull.1].to_vec())
            }
            ShapeType::Triangle => ConvexShape::Triangle(triangle),
        };
        Some(ConvexBody {
            shape,
            position,
            rotation,
        })
    }

    // GenerateAABB for one shape.
    fn aabb(&self, s: &StoredShape, body: &BodyState) -> (Vec3, Vec3) {
        let env = self.envelope;
        let (position, body_rot) = (body.position, body.rotation);
        let rotation = mult(body_rot, s.r);
        let centered = |half: Vec3| {
            let temp = abs_rotate(rotation, half);
            let pos = rotate(s.a, body_rot) + position;
            (pos - temp, pos + temp)
        };
        match s.kind {
            ShapeType::Sphere => {
                let pos = rotate(s.a, body_rot) + position;
                let r = s.b.x + env;
                (pos - splat(r), pos + splat(r))
            }
            ShapeType::Ellipsoid | ShapeType::Box | ShapeType::Cylinder | ShapeType::Cone => {
                centered(s.b + splat(env))
            }
            ShapeType::RoundedBox | ShapeType::RoundedCylinder => centered(s.b + splat(env)),
            ShapeType::Capsule => {
                let (r, h) = self.capsule(s);
                let half = if self.compiled_quirks {
                    Vec3::new(r, r + h, r)
                } else {
                    Vec3::new(r, r, r + h)
                };
                centered(half + splat(env))
            }
            ShapeType::ConvexHull => {
                let points = &self.convex[s.hull.0..s.hull.0 + s.hull.1];
                let place = |p: Vec3| {
                    if self.compiled_quirks {
                        rotate(p + s.a, rotation) + position
                    } else {
                        rotate(p, rotation) + (rotate(s.a, body_rot) + position)
                    }
                };
                let p0 = place(points[0]);
                let (mut lo, mut hi) = (p0, p0);
                for &p in points {
                    let p = place(p);
                    lo = vmin(lo, p);
                    hi = vmax(hi, p);
                }
                (lo - splat(env), hi + splat(env))
            }
            ShapeType::Triangle => {
                let [a, b, c] = [s.a, s.b, s.c].map(|p| rotate(p, body_rot) + position);
                (vmin(a, vmin(b, c)), vmax(a, vmax(b, c)))
            }
        }
    }

    /// `PreProcess`, `Run` (active bounding box, `GenerateAABB`, broadphase
    /// and narrowphase) and the contact list of `ReportContacts`, for the
    /// given bodies indexed as `ChBody::GetIndex`.
    ///
    /// Returns None, with nothing changed, for a body referenced by a shape
    /// but missing from `bodies`, more than [`MAX_GRID_BODIES`] bodies, a
    /// non-finite body position or a rotation that is not a unit quaternion,
    /// a broadphase that [`grid_broadphase`](super::broadphase::grid_broadphase) rejects, or more than
    /// [`MAX_SYSTEM_CONTACTS`] contacts.
    pub fn run(&self, bodies: &[BodyState]) -> Option<CollisionOutcome> {
        self.run_bounded(bodies, None)
    }

    /// [`Self::run`] with the box of the 3-DOF particles merged into the
    /// grid bounds (see [`super::broadphase::grid_broadphase_bounded`]).
    pub fn run_bounded(
        &self,
        bodies: &[BodyState],
        particles: Option<(Vec3, Vec3)>,
    ) -> Option<CollisionOutcome> {
        let stage = self.run_broadphase(bodies, particles)?;
        self.run_narrowphase(bodies, stage)
    }

    /// Make room for `more` shapes, so that adding them does not copy a
    /// growing list.
    pub fn reserve(&mut self, more: usize) {
        self.shapes.reserve_exact(more.min(MAX_GRID_SHAPES));
    }

    /// The family bit and mask of every shape, which [`Self::set_families`]
    /// takes back.
    pub fn families(&self) -> Vec<(i16, i16)> {
        self.shapes.iter().map(|s| (s.family, s.mask)).collect()
    }

    /// Give the shapes the family bits and masks of [`Self::families`].
    pub fn set_families(&mut self, families: &[(i16, i16)]) {
        for (s, &(family, mask)) in self.shapes.iter_mut().zip(families) {
            (s.family, s.mask) = (family, mask);
        }
    }

    /// Whether the body states are valid for [`Self::run`]: at most
    /// [`MAX_GRID_BODIES`], one for every body with shapes, with finite
    /// positions and unit rotations.
    pub fn takes(&self, bodies: &[BodyState]) -> bool {
        bodies.len() <= MAX_GRID_BODIES
            && self.shapes.iter().all(|s| s.body < bodies.len())
            && bodies
                .iter()
                .all(|b| b.position.is_finite() && finite_unit(b.rotation))
    }

    /// The first part of [`Self::run_bounded`]: the active bounding box, the
    /// AABBs and the grid with its pairs. The poses, triangles and contacts
    /// stay empty until [`Self::run_narrowphase`]. A caller that measures
    /// the two parts reads its clock between them.
    pub fn run_broadphase(
        &self,
        bodies: &[BodyState],
        particles: Option<(Vec3, Vec3)>,
    ) -> Option<CollisionOutcome> {
        if !self.takes(bodies) {
            return None;
        }
        let n = self.shapes.len();
        let mut active: Vec<bool> = bodies.iter().map(|b| b.active).collect();
        let mut aabb_min = Vec::with_capacity(n);
        let mut aabb_max = Vec::with_capacity(n);
        for s in &self.shapes {
            let (lo, hi) = self.aabb(s, &bodies[s.body]);
            aabb_min.push(lo);
            aabb_max.push(hi);
        }
        // GetOverlappingAABB: bodies outside the active box go to sleep.
        if let Some((amin, amax)) = self.active_box {
            let mut inside = vec![false; bodies.len()];
            for (i, s) in self.shapes.iter().enumerate() {
                let (bmin, bmax) = (aabb_min[i], aabb_max[i]);
                if amin.x <= bmax.x
                    && bmin.x <= amax.x
                    && amin.y <= bmax.y
                    && bmin.y <= amax.y
                    && amin.z <= bmax.z
                    && bmin.z <= amax.z
                {
                    inside[s.body] = true;
                }
            }
            for (i, b) in bodies.iter().enumerate() {
                if active[i] && b.collide {
                    active[i] = inside[i];
                }
            }
        }
        // Broadphase.
        let grid_shapes: Vec<GridShape> = self
            .shapes
            .iter()
            .enumerate()
            .map(|(i, s)| GridShape {
                aabb_min: aabb_min[i],
                aabb_max: aabb_max[i],
                body: Some(s.body),
                family: s.family,
                mask: s.mask,
            })
            .collect();
        let grid_bodies: Vec<GridBody> = bodies
            .iter()
            .zip(&active)
            .map(|(b, &a)| GridBody {
                active: a,
                collide: b.collide,
            })
            .collect();
        let grid = grid_broadphase_bounded(
            &grid_shapes,
            &grid_bodies,
            self.grid,
            self.compiled_quirks,
            particles,
        )?;
        Some(CollisionOutcome {
            active,
            aabb_min,
            aabb_max,
            grid: (grid.bins_per_axis != [0; 3]).then_some(grid),
            ..CollisionOutcome::default()
        })
    }

    /// The second part of [`Self::run_bounded`]: the global poses and the
    /// contacts of the pairs in `stage`, the result of
    /// [`Self::run_broadphase`] for the same `bodies`. None for the result
    /// of another number of bodies or shapes and for more than
    /// [`MAX_SYSTEM_CONTACTS`] contacts.
    pub fn run_narrowphase(
        &self,
        bodies: &[BodyState],
        mut stage: CollisionOutcome,
    ) -> Option<CollisionOutcome> {
        let n = self.shapes.len();
        if stage.active.len() != bodies.len()
            || stage.aabb_min.len() != n
            || self.shapes.iter().any(|s| s.body >= bodies.len())
        {
            return None;
        }
        // PreprocessLocalToParent.
        let mut shape_position = Vec::with_capacity(n);
        let mut shape_rotation = Vec::with_capacity(n);
        let mut triangles = Vec::new();
        let mut tri_of = vec![usize::MAX; n];
        for (i, s) in self.shapes.iter().enumerate() {
            let b = &bodies[s.body];
            shape_position.push(rotate(s.a, b.rotation) + b.position);
            shape_rotation.push(mult(b.rotation, s.r));
            if s.kind == ShapeType::Triangle {
                tri_of[i] = triangles.len();
                triangles.push([s.a, s.b, s.c].map(|p| rotate(p, b.rotation) + b.position));
            }
        }
        let pairs = stage.grid.as_ref().map_or(&[][..], |g| &g.pairs[..]);
        stage.contacts =
            self.narrowphase(pairs, &shape_position, &shape_rotation, &triangles, &tri_of)?;
        stage.shape_position = shape_position;
        stage.shape_rotation = shape_rotation;
        stage.triangles = triangles;
        stage.triangle_of = tri_of;
        Some(stage)
    }

    /// `ChNarrowphase::ProcessRigidParticle`: contacts between the shapes of
    /// a run and the 3-DOF particles at `positions` (sorted order of
    /// [`crate::multicore_contact::particles`]), each a sphere of radius
    /// `kernel_radius / 2` with collision family `family` (group, mask).
    /// A particle is binned on the grid of the run with the reach
    /// `kernel_radius + envelope`; for every grid bin that holds shapes,
    /// in bin order, its particles meet the shapes of the bin in bin
    /// order, at most [`MAX_RIGID_NEIGHBORS`] contacts per particle. A pair
    /// counts in the bin of the lower corner of the AABB overlap, when the
    /// families collide. PRIMS runs first with twice the envelope,
    /// whatever the configured algorithm, and its result is kept only for
    /// exactly one contact; a pair PRIMS does not handle goes to MPR with
    /// the envelope. Contacts come per particle, in the order found.
    /// Empty without a grid. `None` for a non-finite position or radius,
    /// a run of another system, more than [`MAX_PARTICLE_BIN_ENTRIES`]
    /// particle-bin entries, or a particle reach outside the grid (C++
    /// casts the negative bin coordinate to unsigned).
    pub fn rigid_particle(
        &self,
        outcome: &CollisionOutcome,
        positions: &[Vec3],
        kernel_radius: f64,
        family: (i16, i16),
    ) -> Option<Vec<ParticleContact>> {
        if !(kernel_radius.is_finite() && kernel_radius > 0.)
            || positions.iter().any(|p| !p.is_finite())
            || outcome.aabb_min.len() != self.shapes.len()
            || outcome.shape_position.len() != self.shapes.len()
        {
            return None;
        }
        let Some(grid) = &outcome.grid else {
            return Some(Vec::new());
        };
        let reach = kernel_radius + self.envelope;
        let origin = super::broadphase::axes(grid.origin);
        let inv = super::broadphase::axes(grid.bin_size).map(|b| 1.0 / b);
        let bins = grid.bins_per_axis;
        let rel = |p: Vec3, s: f64| {
            [
                p.x + s - origin[0],
                p.y + s - origin[1],
                p.z + s - origin[2],
            ]
        };
        // f_bin_intersections and f_bin_number of the particles.
        let mut entries: Vec<(u64, usize)> = Vec::new();
        for (p, &pos) in positions.iter().enumerate() {
            let lo = rel(pos, -reach);
            let hi = rel(pos, reach);
            let gmin = hash_min(lo, inv);
            let gmax = [0, 1, 2].map(|i| (hi[i] * inv[i]).ceil() as i32 as i64 - 1);
            if gmin.iter().any(|&g| g < 0) {
                return None;
            }
            let count = (0..3)
                .map(|i| (gmax[i] - gmin[i] + 1).max(0) as usize)
                .product::<usize>();
            if entries.len() + count > MAX_PARTICLE_BIN_ENTRIES {
                return None;
            }
            for x in gmin[0]..=gmax[0] {
                for y in gmin[1]..=gmax[1] {
                    for z in gmin[2]..=gmax[2] {
                        entries.push((hash_index([x, y, z], bins), p));
                    }
                }
            }
        }
        // Thrust_Sort_By_Key: stable, particles keep their order in a bin.
        entries.sort_by_key(|e| e.0);
        let body = |i: usize| {
            let t = outcome
                .triangles
                .get(outcome.triangle_of[i])
                .copied()
                .unwrap_or([Vec3::ZERO; 3]);
            self.convex_body(i, outcome.shape_position[i], outcome.shape_rotation[i], t)
        };
        let options = PrimsOptions {
            separation: 2. * self.envelope,
            edge_radius: self.edge_radius,
            compiled_quirks: self.compiled_quirks,
        };
        let offset = |v: Vec3| [v.x - origin[0], v.y - origin[1], v.z - origin[2]];
        let mut found: Vec<Vec<ParticleContact>> = vec![Vec::new(); positions.len()];
        let rigid = &grid.entries;
        for group in entries.chunk_by(|a, b| a.0 == b.0) {
            let bin = group[0].0;
            let start = rigid.partition_point(|e| e.0 < bin);
            let end = rigid.partition_point(|e| e.0 <= bin);
            if start == end {
                continue;
            }
            for &(_, p) in group {
                let pos = positions[p];
                let (bmin, bmax) = (rel(pos, -reach), rel(pos, reach));
                let sphere = ConvexBody {
                    shape: ConvexShape::Sphere {
                        radius: kernel_radius * 0.5,
                    },
                    position: pos,
                    rotation: Quat::IDENTITY,
                };
                for &(_, a) in &rigid[start..end] {
                    if found[p].len() >= MAX_RIGID_NEIGHBORS {
                        break;
                    }
                    let shape = &self.shapes[a];
                    let (amin, amax) = (offset(outcome.aabb_min[a]), offset(outcome.aabb_max[a]));
                    let corner = [0, 1, 2].map(|k| amin[k].max(bmin[k]));
                    if hash_index(hash_min(corner, inv), bins) != bin
                        || !(0..3).all(|k| amin[k] <= bmax[k] && bmin[k] <= amax[k])
                        || (family.1 & shape.family) == 0
                        || (shape.mask & family.0) == 0
                    {
                        continue;
                    }
                    let sa = body(a)?;
                    let p_out = prims_collision(&sa, &sphere, &options)?;
                    let contact = if p_out.handled {
                        match p_out.contacts.as_slice() {
                            [c] => Some((c.normal, c.point_a, c.depth)),
                            _ => None,
                        }
                    } else {
                        mpr_collision(&sa, &sphere, self.envelope, self.compiled_quirks)?
                            .map(|c| (c.normal, c.point_a, c.depth))
                    };
                    if let Some((normal, point, depth)) = contact {
                        found[p].push(ParticleContact {
                            particle: p,
                            body: shape.body,
                            normal,
                            point,
                            depth,
                        });
                    }
                }
            }
        }
        Some(found.into_iter().flatten().collect())
    }

    // ProcessRigidRigid with the dispatch of the selected algorithm, in pair
    // order. PreprocessCount reserves 8 slots for a box pair while box_box
    // declares up to 24 contacts; the face contacts are the vertices of the
    // intersection of two rectangles, at most 8 (a sweep of 10^5 poses in
    // the tests), so the slots suffice. A box and a triangle get 6 slots
    // (ChNarrowphase.cpp:129) but triangle_box writes up to 10; the result
    // is discarded (not handled), yet on the last pair C++ writes past its
    // arrays. Here nothing is written.
    fn narrowphase(
        &self,
        pairs: &[(usize, usize)],
        position: &[Vec3],
        rotation: &[Quat],
        triangles: &[[Vec3; 3]],
        tri_of: &[usize],
    ) -> Option<Vec<RigidContact>> {
        let body = |i: usize| {
            let t = triangles.get(tri_of[i]).copied().unwrap_or([Vec3::ZERO; 3]);
            self.convex_body(i, position[i], rotation[i], t)
        };
        let options = PrimsOptions {
            separation: 2. * self.envelope,
            edge_radius: self.edge_radius,
            compiled_quirks: self.compiled_quirks,
        };
        // One contact for a pair is the usual most: no copy of a growing list.
        let mut out = Vec::with_capacity(pairs.len().min(MAX_SYSTEM_CONTACTS));
        for &(a, b) in pairs {
            let (sa, sb) = (body(a)?, body(b)?);
            let ids = (self.shapes[a].body, self.shapes[b].body);
            let make = |normal, point_a, point_b, depth, effective_radius| RigidContact {
                bodies: ids,
                shapes: (a, b),
                normal,
                point_a,
                point_b,
                depth,
                effective_radius,
            };
            let mut handled = false;
            if self.algorithm != Narrowphase::Mpr {
                let p = prims_collision(&sa, &sb, &options)?;
                if p.handled {
                    handled = true;
                    if out.len() + p.contacts.len() > MAX_SYSTEM_CONTACTS {
                        return None;
                    }
                    out.extend(p.contacts.iter().map(|c| {
                        make(c.normal, c.point_a, c.point_b, c.depth, c.effective_radius)
                    }));
                }
            }
            if !handled && self.algorithm != Narrowphase::Prims {
                if let Some(c) = mpr_collision(&sa, &sb, self.envelope, self.compiled_quirks)? {
                    if out.len() >= MAX_SYSTEM_CONTACTS {
                        return None;
                    }
                    out.push(make(
                        c.normal,
                        c.point_a,
                        c.point_b,
                        c.depth,
                        self.effective_radius,
                    ));
                }
            }
        }
        out.shrink_to_fit();
        Some(out)
    }
}

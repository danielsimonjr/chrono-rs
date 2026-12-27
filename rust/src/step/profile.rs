//! A flat body from closed profiles and a thickness: `ChBodyEasyCascadeProfile`
//! (`src/chrono_cascade/ChBodyEasyCascade.h`), with exact moments of segments and arcs in place of OpenCASCADE.
use super::{body, Triangulate, MAX_TRIANGLES};
use crate::collision::{CollisionModel, CollisionShape, ShapeGeometry};
use crate::composite::{from_components, Component, MassProperties};
use crate::line_path::{Element, LinePath, Piece};
use crate::math::{Frame, Quat, Vec3};
use crate::mbd_matrix::Matrix33;
use crate::physics::contact_material::ContactMaterial;
use crate::physics::Body;
use crate::quadrature::GaussLegendre;
use crate::surface::{planar, TriangleMesh};
use std::f64::consts::PI;
use std::fmt;
use std::sync::Arc;

/// Most profiles of one body.
pub const MAX_PROFILES: usize = 64;
/// Most corners of the polygons of one profile.
const MAX_CORNERS: usize = 4096;
/// Most collision paths of one body, with those that `compiled_quirks` repeats.
const MAX_PATHS: usize = 4096;
/// Most segments and arcs of the profiles of one body.
const MAX_PIECES: usize = 1 << 16;
/// Largest gap between the ends of a path, and largest difference in height of the paths (m): the confusion distance
/// of OpenCASCADE.
const GAP: f64 = 1e-7;

/// Why a profile is refused. The body is then unchanged.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProfileError {
    /// A segment whose ends differ in Z.
    Slope,
    /// An arc whose frame has a rotation about X or Y.
    Tilt,
    /// A path with a gap or with open ends.
    Open,
    /// A piece that is neither a segment nor an arc.
    Kind,
    /// No outer path, paths that cross, touch or lie at different heights, a hole outside the outer paths, a thickness
    /// of zero, a density that is not positive, a number that is not finite or a limit.
    Invalid,
}

impl fmt::Display for ProfileError {
    /// The messages of the C++ exceptions.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Slope => "Error! ChBodyEasyCascadeProfile: sub segment of ChLinePath not parallel to XY plane!",
            Self::Tilt => "Error! ChBodyEasyCascadeProfile: a sub arc of ChLinePath not parallel to XY plane!",
            Self::Open => "Error! ChBodyEasyCascadeProfile: profile is not closed.",
            Self::Kind => "Error! ChBodyEasyCascadeProfile: ChLinePath must contain only ChLineArc and/or ChLineSegment.",
            Self::Invalid => "Invalid profile",
        })
    }
}

impl std::error::Error for ProfileError {}

/// The arguments of `AddProfile`.
#[derive(Clone, Debug, PartialEq)]
pub struct Profile {
    /// Outer paths, closed, in one plane parallel to XY of the reference frame, in either direction.
    pub wires: Vec<LinePath>,
    /// Paths of the holes, in either direction.
    pub holes: Vec<LinePath>,
    /// Extrusion along Z (m). A negative one goes down.
    pub thickness: f64,
    /// Density (kg/m³).
    pub density: f64,
    /// Settings of the visual mesh, None for no mesh.
    pub triangulate: Option<Triangulate>,
    /// Make a collision shape from each path.
    pub collide: bool,
}

/// A `ChCollisionShapePath2D` of the body.
#[derive(Clone, Debug, PartialEq)]
pub struct PathShape {
    pub path: LinePath,
    /// 0.99 times the thickness (m).
    pub sweep_radius: f64,
    /// Frame in the reference frame: at half the thickness.
    pub frame: Frame,
}

/// `ChBodyEasyCascadeProfile`: a body of extruded profiles. The reference frame is the frame of the paths.
#[derive(Clone, Debug, Default)]
pub struct ProfileBody {
    profiles: Vec<Profile>,
    /// The solid of each profile.
    solids: Vec<Arc<Solid>>,
    /// The solids whose shapes the body has, in the order added.
    shown: Vec<Arc<Solid>>,
    /// Center of mass in the reference frame, None without profiles.
    properties: Option<MassProperties>,
    compiled_quirks: bool,
}

/// Area and moments of a region: 1, x, y, x², y², xy.
type Moments = [f64; 6];

/// The segments and arcs of a closed path.
fn pieces(path: &LinePath, quirks: bool) -> Result<Vec<Piece>, ProfileError> {
    let mut out = Vec::new();
    for (element, _) in path.elements() {
        let Element::Primitive(mut piece) = element.clone() else {
            return Err(ProfileError::Kind);
        };
        match &mut piece {
            Piece::Segment { start, end } if start.z != end.z => return Err(ProfileError::Slope),
            Piece::Segment { .. } => {}
            Piece::Arc { origin, .. } => {
                let q = &mut origin.rotation;
                if q.x != 0. || q.y != 0. || q.norm_squared() == 0. {
                    return Err(ProfileError::Tilt);
                }
                // The C++ takes the center of the arc and drops its rotation about Z.
                *q = if quirks {
                    Quat::IDENTITY
                } else {
                    q.normalized()
                };
            }
        }
        out.push(piece);
    }
    let next = out.iter().cycle().skip(1);
    let joined = (out.iter().zip(next)).all(|(a, b)| (a.point(1.) - b.point(0.)).norm() <= GAP);
    match joined && !out.is_empty() {
        true => Ok(out),
        false => Err(ProfileError::Open),
    }
}

/// The signed moments of the region inside `path` about `at`, by Green's theorem. The rule is exact for segments and
/// accurate to rounding for arcs of an eighth of a turn.
fn moments(path: &[Piece], at: Vec3, rule: &GaussLegendre) -> Moments {
    let mut out = [0.; 6];
    for piece in path {
        let parts = match piece {
            Piece::Segment { .. } => 1.,
            Piece::Arc { radius, .. } => (piece.length(false) / radius / (PI / 4.)).ceil().max(1.),
        };
        for k in 0..parts as usize {
            for &[s, w] in rule.points() {
                let t = (k as f64 + (s + 1.) / 2.) / parts;
                let p = piece.point(t) - at;
                let d = tangent(piece, t);
                let (x, y, w) = (p.x, p.y, w / (2. * parts));
                for (m, v) in out.iter_mut().zip([
                    (x * d.y - y * d.x) / 2.,
                    x * x / 2. * d.y,
                    -y * y / 2. * d.x,
                    x * x * x / 3. * d.y,
                    -y * y * y / 3. * d.x,
                    x * x * y / 2. * d.y,
                ]) {
                    *m += w * v;
                }
            }
        }
    }
    out
}

/// The derivative of [Piece::point].
fn tangent(piece: &Piece, t: f64) -> Vec3 {
    match *piece {
        Piece::Segment { start, end } => end - start,
        Piece::Arc {
            origin,
            radius,
            counterclockwise,
            ..
        } => {
            let sweep = piece.length(false) / radius;
            let r = piece.point(t) - origin.position;
            Vec3::Z.cross(r) * if counterclockwise { sweep } else { -sweep }
        }
    }
}

/// The corners of the polygon of a path: the chords of an arc stay within `deflection` and turn by at most `angular`.
fn corners(path: &[Piece], deflection: f64, angular: f64) -> Option<Vec<Vec3>> {
    let mut out = Vec::new();
    for piece in path {
        let n = match piece {
            Piece::Segment { .. } => 1.,
            Piece::Arc { radius, .. } => {
                let sweep = piece.length(false) / radius;
                let chord = 2. * (1. - (deflection / radius).min(1.)).acos();
                let least = if sweep > PI { 3. } else { 1. };
                (sweep / angular.min(chord)).ceil().max(least)
            }
        };
        if n.is_nan() || out.len() as f64 + n > MAX_CORNERS as f64 {
            return None;
        }
        out.extend((0..n as usize).map(|k| piece.point(k as f64 / n)));
    }
    Some(out)
}

fn signed_area(ring: &[Vec3]) -> f64 {
    let next = ring.iter().cycle().skip(1);
    let cross = |(a, b): (&Vec3, &Vec3)| (*a - ring[0]).cross(*b - ring[0]).z;
    ring.iter().zip(next).map(cross).sum::<f64>() / 2.
}

fn inside(ring: &[Vec3], p: Vec3) -> bool {
    let next = ring.iter().cycle().skip(1);
    let crossings = ring.iter().zip(next).filter(|(a, b)| {
        (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x)
    });
    crossings.count() % 2 == 1
}

/// The closed mesh of the extruded polygons, which are `outer` paths and then holes.
fn prism(mut rings: Vec<Vec<Vec3>>, outer: usize, thickness: f64) -> Option<TriangleMesh> {
    for (k, ring) in rings.iter_mut().enumerate() {
        if ring.len() < 3 {
            return None;
        }
        if (signed_area(ring) > 0.) != (k < outer) {
            ring.reverse();
        }
    }
    let mut vertices: Vec<Vec3> = rings.concat();
    let n = vertices.len();
    let mut start = 0;
    let ids: Vec<Vec<usize>> = (rings.iter())
        .map(|r| {
            start += r.len();
            (start - r.len()..start).collect()
        })
        .collect();
    let (mut faces, mut budget) = (Vec::new(), 1 << 26);
    // The outer paths are holes of a frame around them: this refuses paths that cross or lie in each other.
    let around =
        |f: fn(f64, f64) -> f64, pick: fn(&Vec3) -> f64| vertices.iter().map(pick).reduce(f);
    let (x0, x1) = (around(f64::min, |p| p.x)?, around(f64::max, |p| p.x)?);
    let (y0, y1) = (around(f64::min, |p| p.y)?, around(f64::max, |p| p.y)?);
    let (dx, dy, z) = (x1 - x0, y1 - y0, vertices[0].z);
    let mut framed = vertices.clone();
    framed.extend(
        [
            (x0 - dx, y0 - dy),
            (x1 + dx, y0 - dy),
            (x1 + dx, y1 + dy),
            (x0 - dx, y1 + dy),
        ]
        .map(|(x, y)| Vec3::new(x, y, z)),
    );
    let mut all = vec![(n..n + 4).collect::<Vec<_>>()];
    all.extend(
        ids[..outer]
            .iter()
            .map(|r| r.iter().rev().copied().collect()),
    );
    planar::triangulate(&framed, all, Vec3::Z, &mut Vec::new(), &mut budget)?;
    let mut placed = 0;
    for (k, ring) in rings[..outer].iter().enumerate() {
        let mut region = vec![ids[k].clone()];
        for (j, hole) in rings.iter().enumerate().skip(outer) {
            if inside(ring, hole[0]) {
                region.push(ids[j].clone());
                placed += 1;
            }
        }
        planar::triangulate(&vertices, region, Vec3::Z, &mut faces, &mut budget)?;
    }
    if placed != rings.len() - outer {
        return None;
    }
    // The far side, and the walls along each edge.
    let caps = faces.len();
    for k in 0..caps {
        let [a, b, c] = faces[k];
        faces.push([a + n, c + n, b + n]);
    }
    for ring in &ids {
        for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
            faces.extend([[b, a, a + n], [b, a + n, b + n]]);
        }
    }
    vertices.extend(rings.concat().iter().map(|&p| p + Vec3::Z * thickness));
    if thickness > 0. {
        faces.iter_mut().for_each(|f| f.swap(1, 2));
    }
    TriangleMesh::new(vertices, faces).ok()
}

/// What one profile adds to the body.
#[derive(Clone, Debug)]
struct Solid {
    component: Component,
    mesh: Option<TriangleMesh>,
    shapes: Vec<PathShape>,
    /// The number of segments and arcs in the paths of the profile.
    pieces: usize,
}

fn solid(p: &Profile, quirks: bool) -> Result<Solid, ProfileError> {
    let bad = ProfileError::Invalid;
    let settings = p.triangulate.unwrap_or_default();
    let checked = Triangulate::new(settings.deflection, settings.relative, settings.angular);
    let numbers =
        p.thickness.is_finite() && p.thickness != 0. && p.density.is_finite() && p.density > 0.;
    let count = p.wires.len() + p.holes.len();
    if checked.is_none() || !numbers || p.wires.is_empty() || count > MAX_PATHS {
        return Err(bad);
    }
    let paths = p.wires.iter().chain(&p.holes);
    let paths: Vec<Vec<Piece>> = paths
        .map(|path| pieces(path, quirks))
        .collect::<Result<_, _>>()?;
    let at = paths[0][0].point(0.);
    if !paths
        .iter()
        .flatten()
        .all(|p| (p.point(0.).z - at.z).abs() <= GAP)
    {
        return Err(bad);
    }
    // The polygons of the paths, with the chord error of the mesh.
    let mut deflection = settings.deflection;
    if settings.relative {
        let (mut lo, mut hi) = (at, at + Vec3::Z * p.thickness.abs());
        for p in paths
            .iter()
            .flatten()
            .flat_map(|p| (0..=8).map(|k| p.point(f64::from(k) / 8.)))
        {
            (lo, hi) = (lo.min(p), hi.max(p));
        }
        let size = hi - lo;
        deflection *= size.x.max(size.y).max(size.z);
    }
    let mut total = 0;
    let mut rings = Vec::new();
    for path in &paths {
        let mut ring = corners(path, deflection, settings.angular).ok_or(bad)?;
        ring.iter_mut().for_each(|p| p.z = at.z);
        total += ring.len();
        if total > MAX_CORNERS {
            return Err(bad);
        }
        rings.push(ring);
    }
    let mesh = prism(rings, p.wires.len(), p.thickness).ok_or(bad)?;

    let rule = GaussLegendre::new(8).ok_or(bad)?;
    let mut m = [0.; 6];
    for (k, path) in paths.iter().enumerate() {
        let own = moments(path, at, &rule);
        // The C++ reverses the path of a hole, so a clockwise one adds its area to the integrals.
        let hole = k >= p.wires.len();
        let sign = match hole && !(quirks && own[0] < 0.) {
            true => -own[0].signum(),
            false => own[0].signum(),
        };
        m.iter_mut().zip(own).for_each(|(m, own)| *m += sign * own);
    }
    let [area, x, y, xx, yy, xy] = m;
    let (cx, cy) = (x / area, y / area);
    let line = p.density * p.thickness.abs();
    let mass = line * area;
    let [sx, sy, sxy] = [xx - x * cx, yy - y * cy, xy - x * cy].map(|s| line * s);
    let sz = mass * p.thickness * p.thickness / 12.;
    let component = Component {
        frame: Frame::new(at + Vec3::new(cx, cy, p.thickness / 2.), Quat::IDENTITY),
        mass,
        inertia: Matrix33::symmetric(
            Vec3::new(sy + sz, sx + sz, sx + sy),
            Vec3::new(-sxy, 0., 0.),
        )
        .0,
        is_void: false,
    };
    let collide = |path: &LinePath| PathShape {
        path: path.clone(),
        sweep_radius: 0.99
            * if quirks {
                p.thickness
            } else {
                p.thickness.abs()
            },
        frame: Frame::new(Vec3::Z * (at.z + p.thickness / 2.), Quat::IDENTITY),
    };
    let shapes = match p.collide {
        true => p.wires.iter().chain(&p.holes).map(collide).collect(),
        false => vec![],
    };
    Ok(Solid {
        component,
        mesh: p.triangulate.map(|_| mesh),
        shapes,
        pieces: paths.iter().map(Vec::len).sum(),
    })
}

impl ProfileBody {
    /// A body without profiles. `compiled_quirks` keeps the results of the compiled C++ (ChBodyEasyCascade.cpp): each
    /// change of the profiles adds the shapes of all profiles again without removing the old ones (:181, :267), a
    /// clockwise hole adds mass (:158), the rotation of an arc about Z is dropped (:304), and a downward extrusion has a
    /// negative sweep radius (:259).
    pub fn new(compiled_quirks: bool) -> Self {
        Self {
            compiled_quirks,
            ..Self::default()
        }
    }

    /// `AddProfile`, also the first profile of the constructor. An error leaves the body unchanged.
    pub fn add_profile(&mut self, profile: Profile) -> Result<(), ProfileError> {
        if self.profiles.len() >= MAX_PROFILES {
            return Err(ProfileError::Invalid);
        }
        let mut solids = self.solids.clone();
        solids.push(Arc::new(solid(&profile, self.compiled_quirks)?));
        self.update(solids)?;
        self.profiles.push(profile);
        Ok(())
    }

    /// `ClearProfiles`: a body without mass and shapes. With `compiled_quirks` the shapes stay.
    pub fn clear_profiles(&mut self) {
        self.profiles.clear();
        self.solids.clear();
        self.properties = None;
        if !self.compiled_quirks {
            self.shown.clear();
        }
    }

    /// The profiles in the order added.
    pub fn profiles(&self) -> &[Profile] {
        &self.profiles
    }

    /// Replace profile `i` and rebuild the body, as `UpdateCollisionAndVisualizationShapes` does after an edit of the
    /// paths. An error, also for a profile that does not exist, leaves the body unchanged.
    pub fn replace_profile(&mut self, i: usize, profile: Profile) -> Result<(), ProfileError> {
        let mut solids = self.solids.clone();
        let place = solids.get_mut(i).ok_or(ProfileError::Invalid)?;
        *place = Arc::new(solid(&profile, self.compiled_quirks)?);
        self.update(solids)?;
        self.profiles[i] = profile;
        Ok(())
    }

    fn update(&mut self, solids: Vec<Arc<Solid>>) -> Result<(), ProfileError> {
        let mut shown = match self.compiled_quirks {
            true => self.shown.clone(),
            false => Vec::new(),
        };
        shown.extend(solids.iter().cloned());
        let triangles = |s: &Arc<Solid>| s.mesh.as_ref().map_or(0, |m| m.faces().len());
        // `shown` holds each solid and what the compiled result keeps.
        if shown.iter().map(triangles).sum::<usize>() > MAX_TRIANGLES
            || shown.iter().map(|s| s.pieces).sum::<usize>() > MAX_PIECES
            || shown.iter().map(|s| s.shapes.len()).sum::<usize>() > MAX_PATHS
        {
            return Err(ProfileError::Invalid);
        }
        let components: Vec<Component> = solids.iter().map(|s| s.component).collect();
        self.properties = Some(from_components(&components).ok_or(ProfileError::Invalid)?);
        self.solids = solids;
        self.shown = shown;
        Ok(())
    }

    /// Mass (kg), center of mass (m) in the reference frame and inertia (kg m²) about it. None without profiles, where
    /// the C++ has the mass 0.
    pub fn properties(&self) -> Option<&MassProperties> {
        self.properties.as_ref()
    }

    /// The mesh of each profile with settings for it, in the reference frame.
    pub fn visuals(&self) -> Vec<&TriangleMesh> {
        self.shown.iter().filter_map(|s| s.mesh.as_ref()).collect()
    }

    /// The collision shapes: the outer paths and then the holes of each profile.
    pub fn collisions(&self) -> Vec<&PathShape> {
        self.shown.iter().flat_map(|s| &s.shapes).collect()
    }

    /// `IsCollisionEnabled`: whether a profile has collision shapes.
    pub fn is_collision_enabled(&self) -> bool {
        self.profiles.iter().any(|p| p.collide)
    }

    /// The collision shapes as a `ChCollisionModel` with one material. None for a negative sweep radius.
    pub fn collision_model(&self, material: Option<ContactMaterial>) -> Option<CollisionModel> {
        let mut model = CollisionModel::default();
        for s in self.collisions() {
            let geometry = ShapeGeometry::Path2D {
                path: Some(s.path.clone()),
                sweep_radius: s.sweep_radius,
            };
            if !model.add_shape(CollisionShape::new(geometry, material)?, s.frame) {
                return None;
            }
        }
        Some(model)
    }

    /// The body for a [crate::physics::System] with its reference frame at `reference`, without its shapes. None
    /// without profiles.
    pub fn body(&self, reference: Frame) -> Option<Body> {
        body::reference_body(self.properties.as_ref()?, reference, None)
    }
}

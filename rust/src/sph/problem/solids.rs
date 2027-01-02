//! The solids of `ChFsiProblemSPH::Initialize` (`src/chrono_fsi/sph/ChFsiProblemSPH.cpp`): the
//! particles removed inside the shapes and the meshes of rigid bodies (`ProcessBody`,
//! `ProcessBodyMesh`) and at the markers of FEA surfaces (`ProcessFeaMesh1D`, `ProcessFeaMesh2D`),
//! with the text of `SetVerbose(true)` and the files of `SaveInitialMarkers`.
//!
//! A mesh or a name belongs to a body by the number of the body in the list that the problem is
//! built with ([Problem::build_fsi], [crate::sph::run::System::from_problem]).
//!
//! Upstream defect, with the documented behaviour as the default and the compiled one behind
//! `compiled_quirks`: `ProcessBody` and `ProcessBodyMesh` take the geometry of a body in its
//! center-of-mass frame (`ChBody::TransformPointParentToLocal`, ChFsiProblemSPH.cpp:445 and
//! `TransformPointLocalToParent`, :488), while `CreateRigidBodyBce` and
//! `utils::ChBodyGeometry` take it in the reference frame. For a `ChBodyAuxRef` whose center of
//! mass is not at the reference point, the C++ removes the particles beside the body.

use super::{body_markers, BcType, Error, Markers, Problem, RigidBody, MAX_POINTS};
use crate::bce::{CablePattern, CableSegment, FlexMarker, ShellPattern, ShellTriangle};
use crate::cxx_text::stream;
use crate::driver::{istream_double, C_SPACE};
use crate::fsi::{FeaMesh, FsiMesh1D, FsiMesh2D};
use crate::geometry::Aabb;
use crate::math::{Frame, Quat, Vec3};
use crate::physics::System;
use crate::sph::run::{BodyState, ProblemBody};
use std::collections::BTreeSet;
use std::fmt::Write;

/// Most cells of the box around a body mesh that the fill visits.
const MAX_FILL: i64 = 64 * MAX_POINTS as i64;
/// Most bytes of the name of a body.
pub const MAX_NAME: usize = 256;

/// `ChBodyGeometry::TrimeshShape` with the arguments of `AddRigidBodyMesh`: a closed triangle mesh
/// and a point inside it, in the body reference frame (m).
#[derive(Clone, Debug, PartialEq)]
pub struct BodyMesh {
    vertices: Vec<Vec3>,
    faces: Vec<[usize; 3]>,
    interior: Vec3,
}

impl BodyMesh {
    /// The mesh scaled by `scale`, then placed at `pose` in the body reference frame, as the
    /// constructor of `TrimeshShape` does. None for a face index out of range or a value that is
    /// not finite.
    pub fn new(
        vertices: &[Vec3],
        faces: &[[usize; 3]],
        interior: Vec3,
        scale: f64,
        pose: Frame,
    ) -> Option<Self> {
        let place = |v: Vec3| pose.transform_point(v * scale);
        let mesh = Self {
            vertices: vertices.iter().map(|&v| place(v)).collect(),
            faces: faces.to_vec(),
            interior: place(interior),
        };
        let ok = faces.iter().flatten().all(|&i| i < vertices.len())
            && mesh.vertices.iter().all(|v| v.is_finite())
            && mesh.interior.is_finite();
        ok.then_some(mesh)
    }

    pub fn vertices(&self) -> &[Vec3] {
        &self.vertices
    }

    pub fn faces(&self) -> &[[usize; 3]] {
        &self.faces
    }

    pub fn interior(&self) -> Vec3 {
        self.interior
    }

    /// `CreatePointsMesh`: the points of a grid of spacing `d0` along the reference axes inside
    /// the mesh.
    fn markers(&self, d0: f64) -> Result<Vec<Vec3>, Error> {
        crate::bce::mesh_interior(&self.vertices, &self.faces, d0).ok_or(Error::InvalidInput)
    }
}

/// An FEA contact surface in the fluid with the pattern of its BCE markers.
#[derive(Clone, Debug, PartialEq)]
pub enum FeaSurface {
    /// `AddFeaMesh` of 1-D elements. `average` is `NodeDirectionsMode::AVERAGE`.
    Cable {
        nodes: Vec<Vec3>,
        segments: Vec<CableSegment>,
        pattern: CablePattern,
        average: bool,
        /// `SetBcePattern1D`: leave the markers of the center line out. The embedded check removes the
        /// particles there all the same.
        remove_center: bool,
    },
    /// `AddFeaMesh` of 2-D elements.
    Shell {
        nodes: Vec<Vec3>,
        triangles: Vec<ShellTriangle>,
        pattern: ShellPattern,
        /// `SetBcePattern2D`: leave the markers of the mid-surface out of [ShellPattern::Centered].
        remove_center: bool,
    },
}

impl FeaSurface {
    /// `OnAddFeaMesh1D`: the segments of a coupled mesh, with their nodes where the mesh was added.
    pub fn from_segments(mesh: &FsiMesh1D, pattern: CablePattern, average: bool) -> Self {
        let owned = mesh.elements().iter().zip(mesh.owned_nodes());
        Self::Cable {
            nodes: mesh.reference().to_vec(),
            segments: owned
                .map(|(&nodes, &owns)| CableSegment { nodes, owns })
                .collect(),
            pattern,
            average,
            remove_center: false,
        }
    }

    /// `OnAddFeaMesh2D`: the triangles of a coupled mesh.
    pub fn from_triangles(mesh: &FsiMesh2D, pattern: ShellPattern) -> Self {
        let owned = mesh.owned_nodes().iter().zip(mesh.owned_edges());
        let triangle = |(&nodes, (&owns_node, &owns_edge))| ShellTriangle {
            nodes,
            owns_node,
            owns_edge,
        };
        Self::Shell {
            nodes: mesh.reference().to_vec(),
            triangles: mesh.elements().iter().zip(owned).map(triangle).collect(),
            pattern,
            remove_center: false,
        }
    }

    /// The surface with its `remove_center` flag set to `on`.
    pub fn without_center(mut self, on: bool) -> Self {
        let (Self::Cable { remove_center, .. } | Self::Shell { remove_center, .. }) = &mut self;
        *remove_center = on;
        self
    }

    /// The BCE markers at spacing `d0` (m) in `layers` layers (`CreateFeaMesh1DBce`,
    /// `CreateFeaMesh2DBce`). None for an invalid surface or too many markers.
    pub fn markers(&self, d0: f64, layers: usize) -> Option<Vec<FlexMarker>> {
        match self {
            Self::Cable {
                nodes,
                segments,
                pattern,
                average,
                remove_center,
            } => crate::bce::cable(
                nodes,
                segments,
                *average,
                *pattern,
                *remove_center,
                d0,
                layers,
            ),
            Self::Shell {
                nodes,
                triangles,
                pattern,
                remove_center,
            } => crate::bce::shell(nodes, triangles, *pattern, *remove_center, d0, layers),
        }
    }
}

/// What [Problem::prepare] found: the points of the problem without those inside the solids, and
/// for each body its BCE markers in the center-of-mass frame and the number of removed particles.
#[derive(Clone, Debug, PartialEq)]
pub struct Prepared {
    pub markers: Markers,
    pub bodies: Vec<Vec<Vec3>>,
    pub removed: Vec<usize>,
}

/// One number of `std::istream >> int`: white space, a sign and the digits. None without a digit or
/// outside the range of `int`.
fn istream_int(text: &str) -> Option<(i32, &str)> {
    let text = text.trim_start_matches(C_SPACE);
    let digits = text.strip_prefix(['+', '-']).unwrap_or(text);
    let end = text.len() - digits.len() + digits.bytes().take_while(u8::is_ascii_digit).count();
    Some((text[..end].parse().ok()?, &text[end..]))
}

fn triple<T: Copy>(line: &str, read: impl Fn(&str) -> Option<(T, &str)>) -> Option<[T; 3]> {
    let (x, line) = read(line)?;
    let (y, line) = read(line)?;
    Some([x, y, read(line)?.0])
}

/// `ostream << ChVector3d` with the default precision.
pub(super) fn vector(p: Vec3) -> String {
    [p.x, p.y, p.z].map(stream).join("  ")
}

impl Problem {
    /// `SetVerbose`: collect the text that the C++ prints ([Self::log]).
    pub fn set_verbose(&mut self, verbose: bool) {
        self.verbose = verbose;
    }

    /// What the constructions and the initialization printed since [Self::set_verbose].
    pub fn log(&self) -> &str {
        &self.log
    }

    pub(super) fn say(&mut self, text: std::fmt::Arguments<'_>) {
        if self.verbose {
            let _ = self.log.write_fmt(text);
        }
    }

    /// The name of body number `body`, for [Self::log]. False for a name of more than [MAX_NAME]
    /// bytes or a number of [MAX_POINTS] or more.
    pub fn name_body(&mut self, body: usize, name: &str) -> bool {
        let ok = name.len() <= MAX_NAME && body < MAX_POINTS;
        if ok {
            self.names.insert(body, name.to_owned());
        }
        ok
    }

    /// Select Cartesian BCE sampling for the spheres and cylinders of a rigid body.
    /// Use the zero-based position in the list passed to [Self::prepare] or [Self::build_fsi],
    /// independent of its multibody system ID. Passing false restores the polar default.
    /// As for [Self::add_body_mesh], preparation rejects an absent body.
    pub fn set_body_grid_bce(&mut self, body: usize, use_grid: bool) {
        if use_grid {
            self.grid_bce.insert(body);
        } else {
            self.grid_bce.remove(&body);
        }
    }

    /// `AddRigidBodyMesh`: a mesh of body number `body`, which gets the BCE markers of
    /// `CreatePointsMesh` after those of its primitives. With the embedded check of the body the
    /// particles inside the mesh are removed.
    pub fn add_body_mesh(&mut self, body: usize, mesh: BodyMesh) {
        self.meshes.push((body, mesh));
    }

    /// `AddFeaSurface`: an FEA surface of the problem, whose markers replace the particles where
    /// `check_embedded` is set. Returns its number in [Self::fea_surfaces]; None, unchanged but for
    /// [Self::log], for a surface without elements.
    pub fn add_fea_surface(&mut self, surface: FeaSurface, check_embedded: bool) -> Option<usize> {
        let (elements, kind) = match &surface {
            FeaSurface::Cable { segments, .. } => (segments.len(), "segments"),
            FeaSurface::Shell { triangles, .. } => (triangles.len(), "faces"),
        };
        if elements == 0 {
            self.say(format_args!(
                "FEA surface does not contain any {kind} with XYZ nodes\n"
            ));
            return None;
        }
        self.say(format_args!("Add FEA surface with {elements} {kind}\n"));
        self.surfaces.push((surface, check_embedded));
        Some(self.surfaces.len() - 1)
    }

    /// `IsFsiSolid` of a contact surface: whether surface `i` of [Self::fea_surfaces] came from
    /// [Self::add_fea_surface]. A surface of a mesh is not a solid of its own.
    pub fn is_fsi_surface(&self, i: usize) -> bool {
        i < self.surfaces.len() && !self.fea_meshes.as_flattened().contains(&Some(i))
    }

    /// `IsFsiSolid` of a `ChMesh`: whether mesh `i`, in the order of the accepted calls of
    /// [Self::add_fea_mesh], has a surface in the fluid.
    pub fn is_fsi_mesh(&self, i: usize) -> bool {
        self.fea_meshes.get(i).is_some_and(|m| *m != [None; 2])
    }

    /// `ChFsiProblemSPH::AddFeaMesh`: the 1-D and the 2-D surface of an FEA mesh
    /// ([FeaMesh::segment_surface], [FeaMesh::triangle_surface]) with the default marker patterns;
    /// `average` is `NodeDirectionsMode::AVERAGE`. Returns whether the mesh had either; None,
    /// unchanged, for an element with an unknown or repeated node.
    pub fn add_fea_mesh(
        &mut self,
        name: &str,
        mesh: &FeaMesh,
        average: bool,
        check_embedded: bool,
    ) -> Option<bool> {
        let (one, two) = (mesh.segment_surface(), mesh.triangle_surface());
        if (one.is_none() && !mesh.beams.is_empty()) || (two.is_none() && !mesh.boundary.is_empty())
        {
            return None;
        }
        self.say(format_args!("Add FEA mesh '{name}'\n"));
        let one = one.map(|s| FsiMesh1D::segments(&s));
        let mut found = [None; 2];
        match &one {
            Some(m) => {
                self.say(format_args!("  added {} segments\n", m.elements().len()));
                let surface = FeaSurface::from_segments(m, CablePattern::Full, average);
                found[0] = Some(self.surfaces.len());
                self.surfaces.push((surface, check_embedded));
            }
            None => self.say(format_args!("  mesh does not contain any 1D elements\n")),
        }
        let two = two.map(|s| FsiMesh2D::triangles(&s));
        match &two {
            Some(m) => {
                self.say(format_args!("  added {} faces\n", m.elements().len()));
                let surface = FeaSurface::from_triangles(m, ShellPattern::Centered);
                found[1] = Some(self.surfaces.len());
                self.surfaces.push((surface, check_embedded));
            }
            None => self.say(format_args!("  mesh does not contain any 2D elements\n")),
        }
        self.fea_meshes.push(found);
        Some(found != [None; 2])
    }

    /// The FEA surfaces with their embedded checks.
    pub fn fea_surfaces(&self) -> &[(FeaSurface, bool)] {
        &self.surfaces
    }

    // Whether the cables curve along averaged node directions, a setting of the whole system: None
    // where they disagree, Some(None) without cables.
    pub(crate) fn cables_average(&self) -> Option<Option<bool>> {
        let mut all = self.surfaces.iter().filter_map(|(s, _)| match s {
            FeaSurface::Cable { average, .. } => Some(*average),
            FeaSurface::Shell { .. } => None,
        });
        let first = all.next();
        all.all(|a| Some(a) == first).then_some(first)
    }

    /// The number of FEA surfaces added.
    pub fn num_fea_surfaces(&self) -> usize {
        self.surfaces.len()
    }

    /// `ChFsiProblemCartesian::Construct(sph_file, bce_file, pos, use_grid_coordinates)` with the
    /// name and the text of each file: the first three numbers of each line, separated by commas
    /// or spaces, are grid coordinates or positions (m). As in C++ a line without three numbers is
    /// skipped. `pos` is the offset of both grids.
    pub fn construct_points(
        &mut self,
        sph: (&str, &str),
        bce: (&str, &str),
        pos: Vec3,
        use_grid_coordinates: bool,
    ) -> Result<(), Error> {
        self.require(super::Grid::Cartesian)?;
        if !pos.is_finite() {
            return Err(Error::InvalidInput);
        }
        let s = self.spacing;
        let read = |text: &str, set: &BTreeSet<[i32; 3]>| {
            let mut set = set.clone();
            for line in text.split('\n') {
                let line = line.replace(',', " ");
                let point = if use_grid_coordinates {
                    triple(&line, istream_int)
                } else {
                    let Some(p) = triple(&line, istream_double) else {
                        continue;
                    };
                    let cell = |x: f64| super::iround(x / s).ok_or(Error::InvalidInput);
                    Some([cell(p[0])?, cell(p[1])?, cell(p[2])?])
                };
                set.extend(point);
                if set.len() > MAX_POINTS {
                    return Err(Error::TooLarge);
                }
            }
            Ok(set)
        };
        let points = read(sph.1, &self.sph)?;
        let walls = read(bce.1, &self.bce)?;
        if points.len() + walls.len() > MAX_POINTS {
            return Err(Error::TooLarge);
        }
        (self.sph, self.bce) = (points, walls);
        (self.offset_sph, self.offset_bce) = (pos, pos);
        let (n, m) = (self.sph.len(), self.bce.len());
        self.say(format_args!(
            "Construct ChFsiProblemSPH from data files\n  SPH particles filename: {}  [{n}]\n  \
             BCE markers filename: {}  [{m}]\n",
            sph.0, bce.0
        ));
        Ok(())
    }

    /// `ProcessBodyMesh`: removes the particles at the markers of `mesh` and at the grid points
    /// that a fill from its interior point reaches through the 6 neighbors. `frame` is the body
    /// reference frame. [Error::NotWatertight], with the problem unchanged, when the fill leaves
    /// the box of the markers. The cells of a cylindrical grid are narrower than the spacing
    /// below its outer radius and the markers leave gaps, so there the fill often fails, as in
    /// C++.
    pub fn remove_inside_mesh(&mut self, frame: Frame, mesh: &BodyMesh) -> Result<usize, Error> {
        if !frame.position.is_finite() || !frame.rotation.is_finite() {
            return Err(Error::InvalidInput);
        }
        let place = |p: Vec3| frame.transform_point(p) - self.offset_sph;
        let snap = |p: Vec3| self.snap_to_grid(p).ok_or(Error::InvalidInput);
        let placed = BodyMesh {
            vertices: mesh.vertices.iter().map(|&v| place(v)).collect(),
            faces: mesh.faces.clone(),
            interior: place(mesh.interior),
        };
        let markers = placed
            .markers(self.spacing)?
            .into_iter()
            .map(snap)
            .collect::<Result<BTreeSet<_>, _>>()?;
        let start = snap(placed.interior)?;
        let (mut lo, mut hi) = ([i32::MAX; 3], [-i32::MAX; 3]);
        for p in &markers {
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
        }
        let inside = |p: [i32; 3]| (0..3).all(|i| p[i] > lo[i] && p[i] < hi[i]);
        if !inside(start) {
            return Err(Error::NotWatertight);
        }
        let n = [0, 1, 2].map(|i| i64::from(hi[i]) - i64::from(lo[i]) + 1);
        if super::checked_product(&n).is_none_or(|n| n > MAX_FILL) {
            return Err(Error::TooLarge);
        }
        // Every offset in the box fits in i32 and the cell count in usize.
        let cell = |p: [i32; 3]| {
            let k = [0, 1, 2].map(|i| (i64::from(p[i]) - i64::from(lo[i])) as usize);
            (k[0] * n[1] as usize + k[1]) * n[2] as usize + k[2]
        };
        let mut found = vec![false; (n[0] * n[1] * n[2]) as usize];
        for &p in &markers {
            found[cell(p)] = true;
        }
        found[cell(start)] = true;
        let mut inner = vec![start];
        let mut next = 0;
        while let Some(&p) = inner.get(next) {
            next += 1;
            for axis in 0..3 {
                for step in [-1, 1] {
                    let mut q = p;
                    q[axis] += step;
                    // A neighbor of a cell strictly inside the box is in the box.
                    if !found[cell(q)] {
                        if !inside(q) {
                            return Err(Error::NotWatertight);
                        }
                        found[cell(q)] = true;
                        inner.push(q);
                    }
                }
            }
        }
        let before = self.sph.len();
        for p in inner.iter().chain(&markers) {
            self.sph.remove(p);
        }
        Ok(before - self.sph.len())
    }

    /// `ProcessFeaMesh1D` and `ProcessFeaMesh2D`: removes the particles at the grid points of the
    /// BCE markers of an FEA surface, the central markers included.
    pub fn remove_fea_surface(&mut self, surface: &FeaSurface) -> Result<usize, Error> {
        let whole = surface.clone().without_center(false);
        let cells = whole
            .markers(self.spacing, self.num_bce_layers())
            .ok_or(Error::InvalidInput)?
            .iter()
            .map(|m| self.snap_to_grid(m.position - self.offset_sph))
            .collect::<Option<Vec<_>>>()
            .ok_or(Error::InvalidInput)?;
        Ok(cells.iter().filter(|p| self.sph.remove(*p)).count())
    }

    /// The bodies of `system` as [Self::prepare] and [crate::sph::run::System::from_problem] take
    /// them: the state of each center of mass and the primitives, given in the body reference
    /// frame, in the center-of-mass frame. The problem keeps the reference frames for the meshes.
    pub fn place_bodies(
        &mut self,
        system: &System,
        bodies: &[RigidBody],
    ) -> Result<Vec<ProblemBody>, Error> {
        let mut references = Vec::with_capacity(bodies.len());
        let mut list = Vec::with_capacity(bodies.len());
        for b in bodies {
            let body = system.body(b.id).ok_or(Error::InvalidInput)?;
            let q = body.orientation;
            let back = q.conjugate();
            references.push(body.reference_to_com);
            list.push(ProblemBody {
                shapes: b
                    .shapes
                    .iter()
                    .map(|s| s.moved(body.reference_to_com))
                    .collect(),
                state: BodyState {
                    position: body.position,
                    orientation: q,
                    velocity: body.velocity,
                    acceleration: body.acceleration,
                    angular_velocity: back.rotate(body.angular_velocity),
                    angular_acceleration: back.rotate(body.angular_acceleration),
                },
                check_embedded: b.check_embedded,
            });
        }
        self.references = references;
        Ok(list)
    }

    /// `ChFsiProblemSPH::AddRigidBody` for each body and the part of `Initialize` before the fluid
    /// system: the BCE markers of the bodies (`CreateRigidBodyBce`), the removal of the particles
    /// inside the bodies and at the FEA surfaces that check embedding, and the positions, boxes
    /// and domain of [Self::initialize]. On error the problem is unchanged.
    pub fn prepare(&mut self, bodies: &[ProblemBody]) -> Result<Prepared, Error> {
        let mut work = self.clone();
        let prepared = work.process(bodies)?;
        *self = work;
        Ok(prepared)
    }

    fn process(&mut self, bodies: &[ProblemBody]) -> Result<Prepared, Error> {
        if self.meshes.iter().any(|(body, _)| *body >= bodies.len())
            || self.grid_bce.last().is_some_and(|&i| i >= bodies.len())
        {
            return Err(Error::InvalidInput);
        }
        let names = std::mem::take(&mut self.names);
        let name = |i: usize| names.get(&i).map_or("", String::as_str);
        for i in 0..bodies.len() {
            self.say(format_args!("Add rigid body '{}'\n", name(i)));
        }
        let solids =
            !bodies.is_empty() || !self.surfaces.is_empty() || !self.checked_cables.is_empty();
        if solids {
            self.say(format_args!(
                "Remove SPH particles inside FSI solid volumes\n"
            ));
        }
        let meshes = std::mem::take(&mut self.meshes);
        let mut local = Vec::with_capacity(bodies.len());
        let mut removed = Vec::with_capacity(bodies.len());
        for (i, b) in bodies.iter().enumerate() {
            if !b.shapes.iter().all(super::Shape::valid) {
                return Err(Error::InvalidInput);
            }
            let com = Frame::new(b.state.position, b.state.orientation);
            let reference = self
                .references
                .get(i)
                .copied()
                .unwrap_or(Frame::new(Vec3::ZERO, Quat::IDENTITY));
            let own = || meshes.iter().filter(|m| m.0 == i).map(|m| &m.1);
            // The markers are placed along the reference axes (a sphere has no axes of its own).
            let back = reference.inverse();
            let shapes: Vec<_> = b.shapes.iter().map(|s| s.moved(back)).collect();
            let mut markers = body_markers(
                &shapes,
                self.spacing,
                self.layers as usize,
                self.grid_bce.contains(&i),
            )?;
            for p in &mut markers {
                *p = reference.transform_point(*p);
            }
            for mesh in own() {
                let points = mesh.markers(self.spacing)?;
                if markers.len() + points.len() > crate::bce::MAX_MARKERS {
                    return Err(Error::TooLarge);
                }
                markers.extend(points.into_iter().map(|p| reference.transform_point(p)));
            }
            let mut n = 0;
            if b.check_embedded {
                // The frames of the primitives, given in center-of-mass axes, and of the meshes.
                let (shape_frame, mesh_frame) = if self.compiled_quirks {
                    (com * reference.inverse(), com)
                } else {
                    (com, com * reference)
                };
                let abs: Vec<Vec3> = markers.iter().map(|&p| com.transform_point(p)).collect();
                n = self.remove_inside(shape_frame, &b.shapes, &abs)?;
                for mesh in own() {
                    n += self.remove_inside_mesh(mesh_frame, mesh)?;
                }
                self.say(format_args!(
                    "  Body '{}'\n    Num. SPH particles removed: {n}\n",
                    name(i)
                ));
            }
            removed.push(n);
            local.push(markers);
        }
        // As in ChFsiProblemSPH::Initialize, the rigid bodies remove their cells first.
        for cable in std::mem::take(&mut self.checked_cables) {
            let n = self.remove_fea_surface(&cable)?;
            self.say(format_args!(
                "  1D FEA mesh\n    Num. SPH particles removed: {n}\n"
            ));
        }
        let surfaces = std::mem::take(&mut self.surfaces);
        for dim in [1, 2] {
            for (surface, check) in &surfaces {
                let cable = matches!(surface, FeaSurface::Cable { .. });
                if *check && cable == (dim == 1) {
                    let n = self.remove_fea_surface(surface)?;
                    self.say(format_args!(
                        "  {dim}D FEA mesh\n    Num. SPH particles removed: {n}\n"
                    ));
                }
            }
        }
        (self.names, self.meshes, self.surfaces) = (names, meshes, surfaces);
        let n = self.sph.len();
        if solids {
            self.say(format_args!("  Num. SPH particles: {n}\n"));
        }
        let markers = self.initialize()?;
        for (what, b) in [
            (" particles:", markers.sph_aabb),
            (" particles + BCE markers", markers.aabb),
        ] {
            self.say(format_args!(
                "AABB of SPH{what}\n  min: {}\n  max: {}\n",
                vector(b.min),
                vector(b.max)
            ));
        }
        self.body_bce.clone_from(&local);
        Ok(Prepared {
            markers,
            bodies: local,
            removed,
        })
    }

    /// `SaveInitialMarkers`: the texts of `sph_grid.txt` and `bce_grid.txt`, the grid coordinates of
    /// the particles and of the wall markers (sorted here, in the order of a hash set in C++), and
    /// of `body_bce.txt`, the BCE markers of the bodies of the last initialization in their
    /// center-of-mass frames (m, 6 digits).
    pub fn initial_marker_files(&self) -> [String; 3] {
        let grid = |set: &BTreeSet<[i32; 3]>| {
            set.iter().fold(String::new(), |mut out, [i, j, k]| {
                let _ = writeln!(out, "{i}  {j}  {k}");
                out
            })
        };
        let bodies = self.body_bce.iter().flatten();
        let bodies = bodies.fold(String::new(), |out, &p| out + &vector(p) + "\n");
        [grid(&self.sph), grid(&self.bce), bodies]
    }

    /// `ComputationalDomain` with `BC_NONE`: `aabb` grown by the boundary layers.
    pub(super) fn default_domain(&self, aabb: Aabb) -> (Aabb, [BcType; 3]) {
        let grow = Vec3::splat(f64::from(self.layers) * self.spacing);
        let domain = Aabb {
            min: aabb.min - grow,
            max: aabb.max + grow,
        };
        (domain, [BcType::None; 3])
    }
}

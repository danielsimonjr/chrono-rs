//! Rigid bodies on a finite Soil Contact Model grid. Local +Z is up.
//! Use [Grid::with_reference_frame] to orient and place the grid in the world.
//! Combines the SCM ray and force kernels with the four-connected contact
//! patches of SCMLoader. Each selected body uses its collision primitive or
//! a local triangle mesh. Use [SoilMap] for position-dependent parameters.
//! Enable [Bulldozing] to displace soil into berms next to loaded nodes.
//!
//! Configure a flat [Grid] or use [Grid::from_heights], [Grid::from_height_map]
//! or [Grid::from_mesh] for uneven ground. Call [Grid::add_body] for each participant, then
//! install it with [crate::physics::System::set_scm]. Each accepted step
//! updates terrain history and [crate::physics::System::scm_load] together.

mod bulldozing;
mod checkpoint;
mod deformable;
mod elevation;
mod mesh;
mod patch;
mod primitive;
mod report;
mod settings;
mod terrain;
mod visual;

use crate::{
    math::{Coordsys, Frame, Vec3},
    physics::{Body, ContactLoad, System},
    soil::{Contact, Node, Soil, Stress},
};
pub use bulldozing::{Bulldozing, SoilMovement};
pub use elevation::{HeightMap, Surface, TerrainQuery, WorldSurface};
pub use mesh::Mesh;
use report::Phase;
pub use report::{Backend, GpuSettings, PhasedStep, StepTimers};
pub use settings::{DEFAULT_FRICTION, DEFAULT_TEST_HEIGHT, MAX_NODE_LEVELS, RAY_LENGTH};
use std::{collections::BTreeMap, ops::Range};
pub use visual::{PlotType, VisualSettings, MAX_MESH_ELEMENTS};

const MAX_NODES: usize = 1 << 18;
const MAX_TESTS: usize = 1 << 24;
const MAX_DOMAINS: usize = 1024;

/// Soil parameters sampled on the SCM lattice. Each index selects a full
/// parameter record, starting with zero. Store indices in rows from low to
/// high Y, with X increasing fastest. Multiple soils can share a contact patch.
#[derive(Clone, Debug, PartialEq)]
pub struct SoilMap {
    soils: Vec<Soil>,
    indices: Vec<usize>,
}

impl SoilMap {
    /// Accept up to 262,144 soils and 262,144 node indices. Every soil
    /// must be valid, including records which are currently unused.
    pub fn new(soils: Vec<Soil>, indices: Vec<usize>) -> Option<Self> {
        if !(1..=MAX_NODES).contains(&soils.len())
            || !(1..=MAX_NODES).contains(&indices.len())
            || !soils.iter().all(Soil::valid)
            || indices.iter().any(|&i| i >= soils.len())
        {
            return None;
        }
        Some(Self { soils, indices })
    }

    pub fn soils(&self) -> &[Soil] {
        &self.soils
    }

    pub fn indices(&self) -> &[usize] {
        &self.indices
    }
}

/// Optional contactable material. Blend the material and soil shear stresses
/// in proportion to the fraction of the nominal patch covered by the material.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material {
    /// Cohesion in pascals.
    pub cohesion: f64,
    /// Friction angle in degrees, from zero up to but excluding 90.
    pub friction_deg: f64,
    /// Positive Janosi shear displacement scale in metres.
    pub janosi: f64,
    /// Material area fraction in the range `0..=1`.
    pub area_ratio: f64,
}

impl Material {
    fn valid(self) -> bool {
        self.cohesion.is_finite()
            && self.cohesion >= 0.
            && (0.0..90.0).contains(&self.friction_deg)
            && self.janosi.is_finite()
            && self.janosi > 0.
            && (0.0..=1.0).contains(&self.area_ratio)
    }

    fn blend(self, stress: Stress, displacement: f64) -> f64 {
        if self.area_ratio == 0. {
            return stress.shear;
        }
        let limit = self.cohesion + stress.pressure * self.friction_deg.to_radians().tan();
        let shear = limit * -(-displacement / self.janosi).exp_m1();
        (1. - self.area_ratio) * stress.shear + self.area_ratio * shear
    }
}

/// Oriented box carried by a body that limits ray casting to the nodes
/// below it, as `SCMTerrain::AddActiveDomain` in SCMTerrain.cpp. A node is
/// cast when it lies inside the projection of the box onto the grid plane
/// and its upward ray (from 0.4 m below the surface with the default test
/// height, see [Grid::set_test_height]) meets the box. Rays at
/// selected nodes still hit every selected body. Without domains every node
/// below a selected body is cast.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ActiveDomain {
    /// Body that carries the box. It need not be selected for contact.
    pub body: usize,
    /// Box center in the body reference frame, in metres.
    pub center: Vec3,
    /// Full box dimensions in metres, each finite and nonnegative.
    pub dimensions: Vec3,
}

impl ActiveDomain {
    fn valid(self) -> bool {
        self.center.is_finite() && self.dimensions.is_finite() && Vec3::ZERO.all_le(self.dimensions)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Cell {
    /// Current terrain-local Z, including sinkage and displaced soil.
    pub level: f64,
    /// Persistent plastic and shear history, including after separation.
    pub history: Node,
    /// Last step's stresses, including the optional material shear blend.
    pub stress: Stress,
    /// Body loading this node on the last successful step, if any; none for
    /// a node that a surface of [Grid::add_surface] loads.
    pub body: Option<usize>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    /// Number of nodes with a ray hit, including hits above the surface.
    pub hits: usize,
    /// Four-connected components of hit nodes, independent of body ID.
    pub patches: usize,
    /// Nodes passing the unilateral contact test.
    pub active: usize,
    /// Rays cast (SCMTerrain::GetNumRayCasts): with active domains, the
    /// nodes of each domain's projected range that pass the boundary and the
    /// slab test, counted once per domain as in C++; without, every grid
    /// node within the boundary (the C++ default domain is the projected
    /// bounding box of the whole collision system, which the grid does not
    /// see).
    pub ray_casts: usize,
}

#[derive(Clone, Debug)]
struct Collider {
    mesh: Option<Mesh>,
    material: Option<Material>,
}

#[derive(Clone, Copy, Debug)]
struct Hit {
    // Index of a deformable surface when `face` is set.
    body: usize,
    face: Option<usize>,
    level: f64,
    patch: usize,
}

#[derive(Clone, Debug, Default)]
struct State {
    cells: Vec<Cell>,
    active: Vec<usize>,
    loads: Vec<ContactLoad>,
    stats: Stats,
    // Nodes changed by the last step, in grid order.
    modified: Vec<usize>,
}

/// A soil law over the hit nodes of one step: for `soil`, a step of `dt`
/// seconds and each hit node with its contact, the new history and the
/// stresses of each hit in the same order, as [Node::step] gives them, or
/// None to reject the step. See [Grid::step_with].
pub type SoilLaw<'a> =
    dyn FnMut(&Soil, f64, &[(Node, Contact)]) -> Option<Vec<(Node, Stress)>> + 'a;

// A soil law that also gets the number of ray hits of the step.
type LawByHits<'a> =
    dyn FnMut(usize, &Soil, f64, &[(Node, Contact)]) -> Option<Vec<(Node, Stress)>> + 'a;

// The f64 law of [Grid::trial]: Node::step for each hit.
fn cpu_law(soil: &Soil, dt: f64, hits: &[(Node, Contact)]) -> Option<Vec<(Node, Stress)>> {
    hits.iter()
        .map(|&(mut node, contact)| {
            let stress = node.step(soil, contact, dt).ok()?;
            Some((node, stress))
        })
        .collect()
}

type CastNodes = (Option<Vec<bool>>, usize);

// A hit node of one step before the soil law, with the geometry that turns
// its stresses into a body load.
struct Pending {
    node: usize,
    body: usize,
    // Corners and weights on a deformable surface.
    corners: Option<[(usize, f64); 3]>,
    level: f64,
    cell: Cell,
    contact: Contact,
    normal: Vec3,
    tangent: Vec3,
    arm: Vec3,
}

// Contact history is sparse. Only the optional bulldozing pass needs a
// second set of levels, because it can move soil outside the footprint.
#[derive(Default)]
pub(crate) struct Trial {
    updates: Vec<(usize, Cell)>,
    // Total sinkage and soil-only shear stress of each update.
    plot: Vec<(f64, f64)>,
    // Nodes with a ray hit.
    hit_nodes: Vec<usize>,
    erosion: Option<bulldozing::Erosion>,
    loads: Vec<ContactLoad>,
    // Node forces of each deformable surface.
    forces: Vec<Vec<Option<Vec3>>>,
    stats: Stats,
    timers: StepTimers,
}

// The work of one step between two phases. The phases run in the order of
// [Phase::EVALUATION] and [Grid::commit] ends the step.
struct Evaluation {
    dt: f64,
    remaining: usize,
    selected: Option<Vec<bool>>,
    hits: Vec<Option<Hit>>,
    patches: Vec<patch::Patch>,
    front: bulldozing::Front,
    trial: Trial,
}

/// A stationary local XY lattice of up to 262,144 soil nodes. The origin sets
/// the XY position of node (0, 0) and the reference Z for height offsets.
/// Columns run along +X, rows along +Y. All distances are metres.
#[derive(Clone, Debug)]
pub struct Grid {
    reference: Frame,
    origin: Vec3,
    columns: usize,
    rows: usize,
    spacing: f64,
    soil: Soil,
    soil_map: Option<SoilMap>,
    bulldozing: Option<Bulldozing>,
    movement: Vec<SoilMovement>,
    erosion_nodes: usize,
    // Terrain-local starting levels. None preserves Chrono's flat-patch
    // behavior, which always returns +Z even after a rut has formed.
    initial: Option<Vec<f64>>,
    colliders: BTreeMap<usize, Collider>,
    surfaces: Vec<deformable::Deformable>,
    domains: Vec<ActiveDomain>,
    compiled_quirks: bool,
    vertices: usize,
    triangles: usize,
    test_height: f64,
    boundary: Option<[Vec3; 2]>,
    cosimulation: bool,
    friction: settings::Friction,
    // Nodes of the sparse SCMLoader map: hit, set or bulldozed at least once.
    recorded: Vec<bool>,
    // Sinkage reference levels that SetModifiedNodes set without bulldozing.
    references: BTreeMap<usize, f64>,
    visual: Option<Box<visual::Visual>>,
    report: report::Report,
    state: State,
}

impl Grid {
    pub fn new(
        origin: Vec3,
        columns: usize,
        rows: usize,
        spacing: f64,
        soil: Soil,
    ) -> Option<Self> {
        let n = columns.checked_mul(rows)?;
        if !(1..=MAX_NODES).contains(&n)
            || !soil.valid()
            || !origin.is_finite()
            || spacing <= 0.
            || !(spacing * spacing).is_normal()
        {
            return None;
        }
        // Each grid line must have a distinct, finite local coordinate.
        for (base, count) in [(origin.x, columns), (origin.y, rows)] {
            let mut prev = base;
            for i in 1..count {
                let p = base + i as f64 * spacing;
                if !p.is_finite() || p <= prev {
                    return None;
                }
                prev = p;
            }
        }
        let mut cells = Vec::new();
        cells.try_reserve_exact(n).ok()?;
        cells.resize(
            n,
            Cell {
                level: origin.z,
                ..Cell::default()
            },
        );
        Some(Self {
            reference: Frame::IDENTITY,
            origin,
            columns,
            rows,
            spacing,
            soil,
            soil_map: None,
            bulldozing: None,
            movement: Vec::new(),
            erosion_nodes: 0,
            initial: None,
            colliders: BTreeMap::new(),
            surfaces: Vec::new(),
            domains: Vec::new(),
            compiled_quirks: false,
            vertices: 0,
            triangles: 0,
            test_height: DEFAULT_TEST_HEIGHT,
            boundary: None,
            cosimulation: false,
            friction: settings::Friction::default(),
            recorded: vec![false; n],
            references: BTreeMap::new(),
            visual: None,
            report: Default::default(),
            state: State {
                cells,
                ..State::default()
            },
        })
    }

    /// Place this terrain in the world, as in SCMTerrain::SetReferenceFrame.
    /// Grid coordinates, heights and normals remain local. The position must
    /// be finite and the rotation must be a unit quaternion within 1e-10.
    /// Moving a previously loaded grid preserves its deformation and clears
    /// diagnostics that belonged to the previous placement.
    pub fn with_reference_frame(mut self, frame: Frame) -> Option<Self> {
        if !frame.position.is_finite()
            || !frame.rotation.is_finite()
            || (frame.rotation.norm() - 1.).abs() > 1e-10
        {
            return None;
        }
        if self.reference != frame {
            self.reference = frame;
            let pose = self.placement();
            for (i, cell) in self.state.cells.iter().enumerate() {
                let p = self.point(i);
                for z in [self.initial_level(i), self.reference_level(i), cell.level] {
                    if !pose.transform_point(Vec3 { z, ..p }).is_finite() {
                        return None;
                    }
                }
            }
            self.commit(Trial::default());
        }
        Some(self)
    }

    /// Terrain-to-world transform, initially the identity.
    pub fn reference_frame(&self) -> Frame {
        self.reference
    }

    // Preserve the input bits for checkpoint round trips. Use a normalized
    // quaternion for all geometry, including the inverse transformation.
    fn placement(&self) -> Frame {
        Frame::new(self.reference.position, self.reference.rotation)
    }

    fn local_pose(&self, body: Frame) -> Frame {
        if self.reference == Frame::IDENTITY {
            return body;
        }
        let frame = self.placement();
        Frame::new(
            frame.inverse_transform_point(body.position),
            frame.rotation.conjugate() * body.rotation,
        )
    }

    /// Set the soil for subsequent steps, retaining all node history and
    /// last-step diagnostics. A map needs exactly one index per node.
    /// Pass None to return to the original uniform soil.
    pub fn set_soil_map(&mut self, map: Option<SoilMap>) -> bool {
        if map
            .as_ref()
            .is_some_and(|m| m.indices.len() != self.state.cells.len())
        {
            return false;
        }
        self.soil_map = map;
        true
    }

    pub fn soil_map(&self) -> Option<&SoilMap> {
        self.soil_map.as_ref()
    }

    fn node_soil(&self, i: usize) -> &Soil {
        match &self.soil_map {
            Some(map) => &map.soils[map.indices[i]],
            None => &self.soil,
        }
    }

    /// Configured parameters before the contact law floors elastic
    /// stiffness at the Bekker frictional modulus.
    pub fn soil_at(&self, column: usize, row: usize) -> Option<Soil> {
        (column < self.columns && row < self.rows)
            .then(|| *self.node_soil(row * self.columns + column))
    }

    /// Select a body once. An explicit mesh replaces the body shape for SCM only.
    /// Its vertices use the center-of-mass frame. Otherwise the rigid body's
    /// own geometry is evaluated in its collision reference frame.
    /// Rigid collision masks do not affect this selection. Meshes together
    /// may contain up to 262,144 vertices and 262,144 triangles per grid.
    pub fn add_body(
        &mut self,
        id: usize,
        mesh: Option<Mesh>,
        material: Option<Material>,
    ) -> Option<()> {
        if self.colliders.len() >= MAX_NODES
            || self.colliders.contains_key(&id)
            || material.is_some_and(|m| !m.valid())
        {
            return None;
        }
        if let Some(m) = &mesh {
            let vertices = self.vertices + m.vertices().len();
            let triangles = self.triangles + m.triangles().len();
            if vertices > MAX_NODES || triangles > MAX_NODES {
                return None;
            }
            self.vertices = vertices;
            self.triangles = triangles;
        }
        self.colliders.insert(id, Collider { mesh, material });
        Some(())
    }

    /// Add an active domain, keeping earlier ones. Returns false, with the
    /// grid unchanged, for a nonfinite or negative box or a 1025th domain.
    pub fn add_active_domain(&mut self, domain: ActiveDomain) -> bool {
        if !domain.valid() || self.domains.len() >= MAX_DOMAINS {
            return false;
        }
        self.domains.push(domain);
        true
    }

    /// Remove every domain of one body and return how many were removed,
    /// as `SCMTerrain::RemoveActiveDomain`. Removing the last domain casts
    /// below every selected body again.
    pub fn remove_active_domains(&mut self, body: usize) -> usize {
        let before = self.domains.len();
        self.domains.retain(|d| d.body != body);
        before - self.domains.len()
    }

    /// Reproduce the compiled SCMLoader where it contradicts the contact
    /// law. Off by default: a node without tangential speed gives no
    /// tangential force. On: SCMTerrain.cpp normalizes the zero tangent with
    /// ChVector3::Normalize, which returns world +X, so a node with
    /// accumulated shear displacement pushes the body along +X at the full
    /// Janosi shear stress while it is pressed straight down. On:
    /// [Grid::terrain_query] also gives the compiled `GetPoint`, whose
    /// terrain-frame Z is the world height of `GetHeight`. On: bulldozing
    /// moves the soil as `SCMLoader` does. `RemoveMaterialFromNode` lowers a
    /// node by the whole amount although its loose material paid for it, so
    /// soil is lost; loose soil under a lifted body stays where it is; the
    /// sweep also flows to known nodes outside the erosion domain; and a
    /// negative plastic flow counts.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    pub(crate) fn uses_body(&self, id: usize) -> bool {
        self.colliders.contains_key(&id) || self.domains.iter().any(|d| d.body == id)
    }

    /// Active domains in the order they were added.
    pub fn active_domains(&self) -> &[ActiveDomain] {
        &self.domains
    }

    pub(crate) fn valid_for(&self, bodies: &[Body]) -> bool {
        // The body surface can change after the grid is installed. Include
        // implicit surfaces in the same aggregate limits as mesh overrides.
        let (mut vertices, mut triangles) = (self.vertices, self.triangles);
        !(self.colliders.is_empty() && self.surfaces.is_empty())
            && self
                .domains
                .iter()
                .all(|d| bodies.get(d.body).is_some_and(|b| b.validate().is_ok()))
            && self.colliders.iter().all(|(&id, collider)| {
                let Some(body) = bodies.get(id) else {
                    return false;
                };
                if body.validate().is_err() {
                    return false;
                }
                if collider.mesh.is_some() {
                    return true;
                }
                if let Some(mesh) = &body.mesh {
                    vertices += mesh.vertices().len();
                    triangles += mesh.faces().len();
                    vertices <= MAX_NODES && triangles <= MAX_NODES
                } else {
                    body.primitive().is_some()
                }
            })
    }

    /// Terrain-local reference position of the first node before loading.
    pub fn origin(&self) -> Vec3 {
        self.origin
    }

    /// Number of columns and rows in this order.
    pub fn dimensions(&self) -> [usize; 2] {
        [self.columns, self.rows]
    }

    /// Horizontal distance between adjacent nodes in metres.
    pub fn spacing(&self) -> f64 {
        self.spacing
    }

    /// Read the committed history and last step's stresses at one node.
    pub fn node(&self, column: usize, row: usize) -> Option<Cell> {
        if column >= self.columns || row >= self.rows {
            return None;
        }
        Some(self.state.cells[row * self.columns + column])
    }

    pub fn stats(&self) -> Stats {
        self.state.stats
    }

    pub(crate) fn load(&self, id: usize) -> ContactLoad {
        self.state.loads.get(id).copied().unwrap_or_default()
    }

    fn point(&self, i: usize) -> Vec3 {
        self.origin
            + Vec3::new(
                (i % self.columns) as f64 * self.spacing,
                (i / self.columns) as f64 * self.spacing,
                0.,
            )
    }

    fn range(&self, min: Vec3, max: Vec3) -> Option<[Range<usize>; 2]> {
        if !min.is_finite() || !max.is_finite() || min.x > max.x || min.y > max.y {
            return None;
        }
        // Round outward so intersections on a projected edge are still
        // tested. Saturating casts clip endpoints outside the finite grid.
        let bounds = |lo: f64, hi: f64, base: f64, n: usize| {
            if hi < base || lo > base + (n - 1) as f64 * self.spacing {
                return 0..0;
            }
            let start = ((lo - base) / self.spacing).floor() as usize;
            let end = (((hi - base) / self.spacing).ceil() + 1.) as usize;
            start.min(n)..end.min(n)
        };
        Some([
            bounds(min.x, max.x, self.origin.x, self.columns),
            bounds(min.y, max.y, self.origin.y, self.rows),
        ])
    }

    // Nodes that SCMLoader casts with user domains: the index range of the
    // projected box corners (UpdateActiveDomain), then the slab test of the
    // ray from its lower end along the grid normal (RayOBBtest).
    fn domain_nodes(
        &self,
        bodies: &[Body],
        remaining: &mut usize,
        casts: &mut usize,
    ) -> Option<Option<Vec<bool>>> {
        if self.domains.is_empty() {
            return Some(None);
        }
        let mut selected = vec![false; self.state.cells.len()];
        // UpdateActiveDomain and RayOBBtest go through the world frame with
        // ChFrame rotation matrices; Coordsys rounds the same way, which
        // decides rays that graze a box face.
        let scm = Coordsys::new(self.reference.position, self.reference.rotation);
        let axis = scm.transform_direction(Vec3::Z);
        let lattice = self.lattice_offset();
        for d in &self.domains {
            let body = Coordsys::from(bodies.get(d.body)?.collision_frame());
            let half = d.dimensions * 0.5;
            let (mut lo, mut hi) = (Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY));
            for j in 0..8 {
                let sign = |bit: usize| if j & bit == 0 { -1. } else { 1. };
                let corner =
                    d.center + Vec3::new(sign(1) * half.x, sign(2) * half.y, sign(4) * half.z);
                let p = scm.inverse_transform_point(body.transform_point(corner));
                lo = lo.min(p);
                hi = hi.max(p);
            }
            if !lo.is_finite() || !hi.is_finite() {
                return None;
            }
            // Lattice indices ceil(min / δ) to floor(max / δ), as C++.
            let span = |lo: f64, hi: f64, base: f64, offset: Option<i64>, n: usize| {
                let (first, last) = match offset {
                    Some(k) => (
                        (lo / self.spacing).ceil() - k as f64,
                        (hi / self.spacing).floor() - k as f64,
                    ),
                    None => (
                        ((lo - base) / self.spacing).ceil(),
                        ((hi - base) / self.spacing).floor(),
                    ),
                };
                let (first, last) = (first.max(0.), last.min((n - 1) as f64));
                if first <= last {
                    first as usize..last as usize + 1
                } else {
                    0..0
                }
            };
            let xs = span(
                lo.x,
                hi.x,
                self.origin.x,
                lattice.map(|l| l[0]),
                self.columns,
            );
            let ys = span(lo.y, hi.y, self.origin.y, lattice.map(|l| l[1]), self.rows);
            *remaining = remaining.checked_sub(xs.len().checked_mul(ys.len())?)?;
            let dir = body.inverse_transform_direction(axis);
            let over = |c: f64| if c == 0. { 1e10 } else { 1. / c };
            let over = Vec3::new(over(dir.x), over(dir.y), over(dir.z));
            for row in ys {
                for column in xs.clone() {
                    let index = row * self.columns + column;
                    let vertex = scm.transform_point(Vec3 {
                        z: self.state.cells[index].level,
                        ..self.point(index)
                    });
                    let from = (vertex + axis * self.test_height) - axis * RAY_LENGTH;
                    let o = body.inverse_transform_point(from) - d.center;
                    let slab = |h: f64, o: f64, k: f64| {
                        let (a, b) = ((-h - o) * k, (h - o) * k);
                        (a.min(b), a.max(b))
                    };
                    let (x0, x1) = slab(half.x, o.x, over.x);
                    let (y0, y1) = slab(half.y, o.y, over.y);
                    let (z0, z1) = slab(half.z, o.z, over.z);
                    let enter = x0.max(y0).max(z0);
                    let exit = x1.min(y1).min(z1);
                    // C++ casts once per domain, so overlaps count twice.
                    if exit >= 0. && enter <= exit && self.inside_boundary(index) {
                        selected[index] = true;
                        *casts += 1;
                    }
                }
            }
        }
        Some(Some(selected))
    }

    // The nodes that a step casts, None for all of them, and their number.
    fn cast_nodes(&self, bodies: &[Body], remaining: &mut usize) -> Option<CastNodes> {
        let n = self.state.cells.len();
        let mut casts = 0;
        let mut selected = self.domain_nodes(bodies, remaining, &mut casts)?;
        if selected.is_none() && self.boundary.is_some() {
            selected = Some((0..n).map(|i| self.inside_boundary(i)).collect());
        }
        if self.domains.is_empty() {
            casts = selected
                .as_ref()
                .map_or(n, |s| s.iter().filter(|&&x| x).count());
        }
        Some((selected, casts))
    }

    // With `rays`, the bodies are those of that system and the rays go
    // through its collision shapes (`ChCollisionSystem::RayHit`).
    fn hits(
        &self,
        bodies: &[Body],
        rays: Option<&System>,
        selected: Option<&[bool]>,
        mut remaining: usize,
    ) -> Option<Vec<Option<Hit>>> {
        let n = self.state.cells.len();
        let mut hits = vec![None; n];
        let mut nearest = vec![f64::INFINITY; n];
        if let Some(sys) = rays {
            self.system_hits(sys, &mut hits, &mut nearest, selected)?;
        }
        // Sorted IDs and strict comparisons give ties to the lowest body ID.
        for (&id, collider) in &self.colliders {
            let body = bodies.get(id)?;
            // SCMLoader casts its rays through the collision system, which does not hold a disabled body.
            if !body.collide || rays.is_some() {
                continue;
            }
            let mut consider = |index: usize, raw: f64, level: f64| {
                if selected.is_some_and(|s| !s[index]) {
                    return;
                }
                // SCMLoader's half-metre ray ends at the test height (10 cm
                // by default) above the current surface. Apply mesh margins
                // after choosing the first intersection along the ray.
                let top = self.state.cells[index].level + self.test_height;
                if raw >= top - RAY_LENGTH && raw <= top && raw < nearest[index] {
                    nearest[index] = raw;
                    hits[index] = Some(Hit {
                        body: id,
                        face: None,
                        level,
                        patch: usize::MAX,
                    });
                }
            };
            if let Some(mesh) = &collider.mesh {
                mesh.rasterize(
                    self.local_pose(body.frame()),
                    self,
                    &mut remaining,
                    consider,
                )?;
            } else if let Some(mesh) = &body.mesh {
                mesh::rasterize_surface(
                    mesh.vertices(),
                    mesh.faces(),
                    |_| 0.,
                    self.local_pose(body.collision_frame()),
                    self,
                    &mut remaining,
                    consider,
                )?;
            } else {
                primitive::rasterize(body, self, &mut remaining, |i, z| consider(i, z, z))?;
            }
        }
        self.surface_hits(&mut hits, &mut nearest, selected, &mut remaining)?;
        Some(hits)
    }

    pub(crate) fn trial(&self, bodies: &mut [Body], dt: f64) -> Option<Trial> {
        self.trial_with(bodies, dt, &mut cpu_law, None)
    }

    /// One step of the soil under `bodies`, outside a
    /// [crate::physics::System], with `law` in place of [Node::step] for the
    /// nodes that the bodies hit. The step finds the hits, calls `law` once
    /// for each soil of the hit nodes, applies the soil force and torque to
    /// each body with [Body::apply_force] and [Body::apply_torque], and
    /// commits the new node history. `law` gets the soil, the step `dt` in
    /// seconds and each hit node with its contact, and returns the new
    /// history and the stresses of each hit in the same order, as
    /// [Node::step] gives them; `chrono_gpu::scm::contact` is such a law.
    /// A rejected step, a `law` that returns None, a result of the wrong
    /// length or a history that [Node::step] would refuse (a value that is
    /// not finite, a negative yield pressure or shear travel) leave the grid
    /// and the bodies unchanged.
    pub fn step_with(
        &mut self,
        bodies: &mut [Body],
        dt: f64,
        law: &mut SoilLaw<'_>,
    ) -> Option<Stats> {
        let mut next: Vec<Body> = bodies.iter().map(Body::snapshot).collect();
        let trial = self.trial_with(&mut next, dt, law, None)?;
        Some(self.accept(trial, bodies, next))
    }

    /// [Self::step_with] with the contact-force back-end of
    /// [Self::set_contact_force_backend]: `gpu_law` gives the stresses of a
    /// step that qualifies for a GPU, and the CPU those of every other step
    /// and of a step whose `gpu_law` returns None, as in SCMLoader.
    /// [Self::contact_force_gpu_steps] counts the steps of `gpu_law`.
    pub fn step_on(
        &mut self,
        bodies: &mut [Body],
        dt: f64,
        gpu_law: &mut SoilLaw<'_>,
    ) -> Option<Stats> {
        let mut on_gpu = false;
        // SCMLoader counts the ray hits, also those above the surface.
        let mut law = |rays: usize, soil: &Soil, dt: f64, hits: &[(Node, Contact)]| {
            if self.soil_map.is_none() && self.report.qualifies(rays) {
                if let Some(result) = gpu_law(soil, dt, hits) {
                    on_gpu = true;
                    return Some(result);
                }
            }
            cpu_law(soil, dt, hits)
        };
        let mut next: Vec<Body> = bodies.iter().map(Body::snapshot).collect();
        let trial = self.trial_by_hits(&mut next, dt, &mut law, None)?;
        self.report.gpu_steps += usize::from(on_gpu);
        Some(self.accept(trial, bodies, next))
    }

    fn accept(&mut self, trial: Trial, bodies: &mut [Body], next: Vec<Body>) -> Stats {
        let stats = trial.stats;
        self.commit(trial);
        for (body, moved) in bodies.iter_mut().zip(next) {
            *body = moved;
        }
        stats
    }

    // One step under the bodies of a system that the grid does not move: a
    // grid in co-simulation mode that the system does not hold. The rays go
    // through the collision shapes of the system.
    pub(crate) fn observe(&mut self, sys: &System, dt: f64) -> Option<Stats> {
        debug_assert!(self.cosimulation);
        let mut copies: Vec<Body> = sys.bodies().iter().map(Body::snapshot).collect();
        let trial = self.trial_with(&mut copies, dt, &mut cpu_law, Some(sys))?;
        let stats = trial.stats;
        self.commit(trial);
        Some(stats)
    }

    /// Soil force and torque on body `id` during the last committed step,
    /// in world axes about the body position; zero for a body without a
    /// hit.
    pub fn body_load(&self, id: usize) -> ContactLoad {
        self.load(id)
    }

    fn trial_with(
        &self,
        bodies: &mut [Body],
        dt: f64,
        law: &mut SoilLaw<'_>,
        rays: Option<&System>,
    ) -> Option<Trial> {
        let mut law = |_, soil: &Soil, dt: f64, hits: &[(Node, Contact)]| law(soil, dt, hits);
        self.trial_by_hits(bodies, dt, &mut law, rays)
    }

    fn trial_by_hits(
        &self,
        bodies: &mut [Body],
        dt: f64,
        law: &mut LawByHits<'_>,
        rays: Option<&System>,
    ) -> Option<Trial> {
        let mut work = self.begin(bodies, dt)?;
        for phase in Phase::EVALUATION {
            let start = self.report.now();
            self.run(phase, &mut work, bodies, law, rays)?;
            work.trial.timers.add(phase, self.report.since(start));
        }
        Some(work.trial)
    }

    fn begin(&self, bodies: &[Body], dt: f64) -> Option<Evaluation> {
        self.valid_for(bodies).then(|| Evaluation {
            dt,
            remaining: MAX_TESTS,
            selected: None,
            hits: Vec::new(),
            patches: Vec::new(),
            front: Default::default(),
            trial: Trial::default(),
        })
    }

    // One phase of a step. The bodies of a rejected step may hold loads.
    fn run(
        &self,
        phase: Phase,
        work: &mut Evaluation,
        bodies: &mut [Body],
        law: &mut LawByHits<'_>,
        rays: Option<&System>,
    ) -> Option<()> {
        match phase {
            Phase::ActiveDomains => {
                let nodes = self.cast_nodes(bodies, &mut work.remaining)?;
                (work.selected, work.trial.stats.ray_casts) = nodes;
            }
            Phase::RayTesting => {
                let selected = work.selected.as_deref();
                work.hits = self.hits(bodies, rays, selected, work.remaining)?;
            }
            Phase::RayHits => {
                let hits = work.hits.iter().enumerate();
                work.trial.hit_nodes = hits.filter_map(|(i, h)| h.is_some().then_some(i)).collect();
                work.trial.stats.hits = work.trial.hit_nodes.len();
            }
            Phase::ContactPatches => {
                work.patches = patch::cluster(&mut work.hits, self.columns, self.spacing)?;
                work.trial.stats.patches = work.patches.len();
            }
            Phase::ContactForces => {
                let rays = work.trial.stats.hits;
                let mut law = |soil: &Soil, dt: f64, hits: &[_]| law(rays, soil, dt, hits);
                self.contact_forces(work, bodies, &mut law)?;
            }
            Phase::RaiseBoundary => {
                // Even with no load, lifting a collider can release stored material.
                let updates = &work.trial.updates;
                let still = !updates.iter().any(|(_, cell)| cell.stress.pressure > 0.)
                    && !self.movement.iter().any(|m| m.remainder > 0.);
                if let Some(settings) = self.bulldozing.filter(|_| !still) {
                    let n = work.patches.len();
                    work.front = settings.raise_boundary(self, &work.hits, updates, n, work.dt)?;
                }
            }
            Phase::ErosionDomain => {
                if let Some(settings) = self.bulldozing {
                    settings.erosion_domain(self, &mut work.front);
                }
            }
            Phase::Erosion => {
                if let Some(settings) = self.bulldozing {
                    let front = std::mem::take(&mut work.front);
                    work.trial.erosion = settings.apply_erosion(self, front)?;
                }
            }
            // The phase of [Grid::commit].
            Phase::Visualization => {}
        }
        Some(())
    }

    fn contact_forces(
        &self,
        work: &mut Evaluation,
        bodies: &mut [Body],
        law: &mut SoilLaw<'_>,
    ) -> Option<()> {
        let (hits, patches, dt) = (&work.hits, &work.patches, work.dt);
        let mut loads = vec![ContactLoad::default(); bodies.len()];
        let mut forces: Vec<Vec<Option<Vec3>>> = (self.surfaces.iter())
            .map(|s| vec![None; s.velocities.len()])
            .collect();
        let mut updates = Vec::new();
        let mut plot = Vec::new();
        let mut pending = Vec::new();
        let placement = self.placement();
        for (i, hit) in hits.iter().enumerate() {
            let Some(hit) = hit else { continue };
            let cell = self.state.cells[i];
            // Project the vertical hit offset onto the undeformed surface
            // normal. The evolving surface determines the next ray origin.
            let normal = self.normal(i, true)?;
            let sinkage = normal.z * (self.reference_level(i) - hit.level);
            if !sinkage.is_finite() {
                return None;
            }
            if sinkage < 0. || sinkage < cell.history.plastic_sinkage {
                continue;
            }
            // Chrono takes the velocity and moment arm at the OLD level.
            let point = Vec3 {
                z: cell.level,
                ..self.point(i)
            };
            let flat = self.reference == Frame::IDENTITY;
            let world_normal = if flat {
                normal
            } else {
                placement.rotation.rotate(normal).normalized()
            };
            let (arm, v, corners) = if let Some(face) = hit.face {
                let surface = &self.surfaces[hit.body];
                let weights = surface.weights(face, placement.transform_point(point))?;
                (Vec3::ZERO, surface.speed(weights), Some(weights))
            } else {
                let body = &bodies[hit.body];
                // Subtract in local coordinates before rotating to avoid adding
                // the world translation to a short lever arm. Rigid velocities,
                // normals used for slip, forces and moments are world vectors.
                let arm = if flat {
                    point - body.position
                } else {
                    let local = placement.inverse_transform_point(body.position);
                    placement.rotation.rotate(point - local)
                };
                (arm, body.velocity + body.angular_velocity.cross(arm), None)
            };
            let normal = world_normal;
            let (normal_speed, slip, tangent) =
                elevation::velocities(normal, v, self.compiled_quirks);
            let patch = patches[hit.patch];
            let contact = Contact {
                sinkage,
                normal_speed,
                slip_speed: slip,
                patch_area: patch.area,
                patch_perimeter: patch.perimeter,
            };
            pending.push(Pending {
                node: i,
                body: hit.body,
                corners,
                level: hit.level,
                cell,
                contact,
                normal,
                tangent,
                arm,
            });
        }
        // SCMLoader selects the soil after grouping connected hits.
        // Neighbors across a soil boundary still share the patch width.
        let results = self.evaluate(&pending, dt, law)?;
        for (p, (history, mut stress)) in pending.into_iter().zip(results) {
            let Pending {
                node: i,
                body,
                corners,
                level,
                mut cell,
                normal,
                tangent,
                arm,
                contact,
            } = p;
            plot.push((contact.sinkage, stress.shear));
            cell.history = history;
            let material = match corners {
                Some(_) => self.surfaces[body].material,
                None => self.colliders[&body].material,
            };
            if let Some(m) = material {
                stress.shear = m.blend(stress, cell.history.shear_displacement);
                if !stress.shear.is_finite() {
                    return None;
                }
            }
            let force =
                (normal * stress.pressure + tangent * stress.shear) * (self.spacing * self.spacing);
            if let Some(corners) = corners {
                for (k, weight) in corners {
                    let share = force * weight;
                    if !share.is_finite() {
                        return None;
                    }
                    *forces[body][k].get_or_insert(Vec3::ZERO) += share;
                }
            } else {
                loads[body].add(force, arm);
            }
            cell.body = corners.is_none().then_some(body);
            cell.level = level;
            cell.stress = stress;
            updates.push((i, cell));
        }
        for &id in self.colliders.keys() {
            let load = loads[id];
            if !load.force.is_finite() || !load.torque.is_finite() {
                return None;
            }
            if !self.cosimulation {
                bodies[id].apply_force(load.force);
                bodies[id].apply_torque(load.torque);
            }
        }
        let trial = &mut work.trial;
        trial.stats.active = updates.len();
        (trial.updates, trial.plot, trial.loads, trial.forces) = (updates, plot, loads, forces);
        Some(())
    }

    // The soil law of the pending hits, called once for each soil in the
    // order of the soil indices; the results follow the order of `pending`.
    fn evaluate(
        &self,
        pending: &[Pending],
        dt: f64,
        law: &mut SoilLaw<'_>,
    ) -> Option<Vec<(Node, Stress)>> {
        let soil_of = |i: usize| self.soil_map.as_ref().map_or(0, |m| m.indices[i]);
        let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for (k, p) in pending.iter().enumerate() {
            groups.entry(soil_of(p.node)).or_default().push(k);
        }
        let mut results = vec![(Node::default(), Stress::default()); pending.len()];
        for members in groups.values() {
            let hits: Vec<_> = members
                .iter()
                .map(|&k| (pending[k].cell.history, pending[k].contact))
                .collect();
            let out = law(self.node_soil(pending[members[0]].node), dt, &hits)?;
            // A history that Node::step refuses would stop every later step.
            let valid = |(n, s): &(Node, Stress)| {
                n.plastic_sinkage.is_finite()
                    && n.yield_pressure.is_finite()
                    && n.yield_pressure >= 0.
                    && n.shear_displacement.is_finite()
                    && n.shear_displacement >= 0.
                    && [s.pressure, s.shear, s.elastic_sinkage, s.plastic_flow]
                        .iter()
                        .all(|v| v.is_finite())
            };
            if out.len() != hits.len() || !out.iter().all(valid) {
                return None;
            }
            for (&k, r) in members.iter().zip(out) {
                results[k] = r;
            }
        }
        Some(results)
    }

    pub(crate) fn commit(&mut self, trial: Trial) {
        let start = self.report.now();
        for i in self.state.active.drain(..) {
            let cell = &mut self.state.cells[i];
            cell.stress = Stress::default();
            cell.body = None;
        }
        // SCMLoader recolours the last step's nodes after this reset.
        let previous = std::mem::take(&mut self.state.modified);
        for &i in &previous {
            self.refresh_vertex(i, false);
        }
        for &i in &trial.hit_nodes {
            self.recorded[i] = true;
        }
        let mut modified = Vec::with_capacity(trial.updates.len());
        for ((i, cell), (sinkage, tau)) in trial.updates.into_iter().zip(trial.plot) {
            self.state.cells[i] = cell;
            self.state.active.push(i);
            modified.push(i);
            if let Some(visual) = &mut self.visual {
                visual.sinkage[i] = sinkage;
                visual.tau[i] = tau;
            }
        }
        let mut domain = Vec::new();
        self.erosion_nodes = trial.erosion.map_or(0, |erosion| {
            domain = erosion.front.clone();
            erosion.commit(self)
        });
        for &i in &domain {
            self.recorded[i] = true;
        }
        modified.extend(&domain);
        modified.sort_unstable();
        modified.dedup();
        domain.sort_unstable();
        for &i in &modified {
            self.refresh_vertex(i, domain.binary_search(&i).is_ok());
        }
        self.state.modified = modified;
        self.state.loads = trial.loads;
        let mut forces = trial.forces.into_iter();
        for s in &mut self.surfaces {
            s.forces = forces.next().unwrap_or(vec![None; s.velocities.len()]);
        }
        self.state.stats = trial.stats;
        self.report.accept(trial.timers, start);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // A 0.2 x 0.1 m plate pressed 2 cm into a grid of two soils that change
    // at x = 0, sliding along +X.
    fn scene() -> (Grid, Vec<Body>) {
        let h = Vec3::new(0.1, 0.05, 0.05);
        let s = |bit: usize, k: usize| if k & bit != 0 { 1. } else { -1. };
        let vertices = (0..8)
            .map(|k| Vec3::new(s(1, k) * h.x, s(2, k) * h.y, s(4, k) * h.z))
            .collect();
        let faces = vec![
            [0, 2, 1],
            [1, 2, 3],
            [4, 5, 6],
            [5, 7, 6],
            [0, 1, 4],
            [1, 5, 4],
            [2, 6, 3],
            [3, 6, 7],
            [0, 4, 2],
            [2, 4, 6],
            [1, 3, 5],
            [3, 7, 5],
        ];
        let plate = Mesh::new(vertices, faces, 0.).unwrap();
        let mut grid = Grid::new(Vec3::new(-0.2, -0.1, 0.), 21, 11, 0.02, Soil::default()).unwrap();
        let soft = Soil {
            k_phi: 5e5,
            ..Soil::default()
        };
        let indices = (0..21 * 11).map(|i| usize::from(i % 21 >= 10)).collect();
        grid.set_soil_map(Some(
            SoilMap::new(vec![Soil::default(), soft], indices).unwrap(),
        ));
        grid.add_body(0, Some(plate), None).unwrap();
        let mut body = Body::new(5., Vec3::new(0.01, 0., 0.03)).unwrap();
        body.velocity = Vec3::new(0.2, 0., -0.05);
        (grid, vec![body])
    }

    #[test]
    fn step_with_calls_the_law_once_per_soil_and_matches_the_f64_step() {
        let (grid, mut bodies) = scene();
        let mut reference = bodies.clone();
        let expected = grid.trial(&mut reference, 1e-3).unwrap();
        let mut copy = grid.clone();
        let mut soils = Vec::new();
        let stats = copy
            .step_with(&mut bodies, 1e-3, &mut |soil, dt, hits| {
                soils.push((soil.k_phi, hits.len()));
                cpu_law(soil, dt, hits)
            })
            .unwrap();
        assert_eq!(soils.len(), 2);
        assert_eq!(soils[0].0, Soil::default().k_phi);
        assert_eq!(soils[1].0, 5e5);
        assert_eq!(soils[0].1 + soils[1].1, stats.hits);
        assert!(stats.hits > 20);
        assert_eq!(copy.body_load(0), expected.loads[0]);
        // The committed nodes carry the history of the law.
        assert_eq!(expected.updates.len(), stats.active);
        for &(i, cell) in &expected.updates {
            assert_eq!(copy.node(i % 21, i / 21), Some(cell));
            assert!(cell.history.yield_pressure > 0.);
        }
        assert!(copy.body_load(0).force.z > 0.);
        assert_eq!(
            bodies[0].accumulated_loads(),
            reference[0].accumulated_loads()
        );
    }

    #[test]
    fn a_rejected_law_leaves_the_grid_and_the_bodies_unchanged() {
        let (grid, bodies) = scene();
        // A history that Node::step would refuse on the next step, with no
        // load in this one.
        let poisoned = |node: Node| {
            move |_: &Soil, _: f64, hits: &[(Node, Contact)]| {
                Some(vec![(node, Stress::default()); hits.len()])
            }
        };
        let mut nan = poisoned(Node {
            plastic_sinkage: f64::NAN,
            ..Node::default()
        });
        let mut negative = poisoned(Node {
            yield_pressure: -1.,
            ..Node::default()
        });
        let mut travel = poisoned(Node {
            shear_displacement: f64::INFINITY,
            ..Node::default()
        });
        let fails: [&mut SoilLaw<'_>; 6] = [
            &mut nan,
            &mut negative,
            &mut travel,
            &mut |_, _, _| None,
            &mut |soil, dt, hits| cpu_law(soil, dt, &hits[1..]),
            &mut |soil, dt, hits| {
                let mut out = cpu_law(soil, dt, hits)?;
                out.push(out[0]);
                Some(out)
            },
        ];
        for law in fails {
            let (mut copy, mut moved) = (grid.clone(), bodies.clone());
            assert!(copy.step_with(&mut moved, 1e-3, law).is_none());
            assert_eq!(copy.node(10, 5), grid.node(10, 5));
            assert_eq!(copy.stats(), grid.stats());
            assert_eq!(moved[0].accumulated_loads(), bodies[0].accumulated_loads());
        }
        let (mut copy, mut moved) = (grid.clone(), bodies.clone());
        assert!(copy.step_with(&mut moved, 0., &mut cpu_law).is_none());
    }
}

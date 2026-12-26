//! Patch records of `RigidTerrain` (`src/chrono_vehicle/terrain/RigidTerrain.{h,cpp}`):
//! `RigidTerrain::Patch` and `PatchType`, the ground bodies that
//! `Initialize` and `BindPatch` place in a [System], `RemovePatch`, the
//! `ChTerrain` height, point, normal and friction functors
//! (`src/chrono_vehicle/ChTerrain.h`) and the mesh exports. Lengths are
//! metres.
use super::rigid::ENVELOPE;
use super::{valid_size, Sample, Surface, Terrain};
use crate::archive::{Reader, Writer};
use crate::assets::Texture;
use crate::color::Color;
use crate::math::{Frame, Quat, Vec3};
use crate::physics::contact_material::CompositionStrategy;
use crate::physics::{Body, System};
use crate::surface::ConnectedAsset;
use std::sync::Arc;

/// `RigidTerrain::PatchType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PatchType {
    /// `BOX`: rectangular box.
    Box = 0,
    /// `MESH`: triangular mesh from a Wavefront file or a point cloud.
    Mesh = 1,
    /// `HEIGHT_MAP`: triangular mesh generated from a gray-scale image.
    HeightMap = 2,
}

impl PatchType {
    /// The enum value of C++, 0 to 2.
    pub fn from_index(index: u32) -> Option<Self> {
        Some(match index {
            0 => Self::Box,
            1 => Self::Mesh,
            2 => Self::HeightMap,
            _ => return None,
        })
    }
}

/// `m_collision_family` of a new RigidTerrain: `SetCollisionFamily` default.
pub const DEFAULT_COLLISION_FAMILY: u8 = 14;

/// Most collision boxes of one tiled box patch.
pub const MAX_TILES: usize = 1 << 16;

/// `ChTerrain::HeightFunctor`: terrain height (m) below a world location.
pub type HeightFunctor = Arc<dyn Fn(Vec3) -> f64 + Send + Sync>;
/// `ChTerrain::PointFunctor`: terrain point below a world location.
pub type PointFunctor = Arc<dyn Fn(Vec3) -> Vec3 + Send + Sync>;
/// `ChTerrain::NormalFunctor`: terrain normal below a world location.
pub type NormalFunctor = Arc<dyn Fn(Vec3) -> Vec3 + Send + Sync>;
/// `ChTerrain::FrictionFunctor`: the `float` coefficient of friction below
/// a world location.
pub type FrictionFunctor = Arc<dyn Fn(Vec3) -> f32 + Send + Sync>;

/// Terrain settings that a checkpoint does not keep: the functors, which
/// are code, and the RigidTerrain initialization state, which belongs to
/// the system that holds the ground bodies.
#[derive(Clone)]
pub(super) struct Setup {
    height: Option<HeightFunctor>,
    point: Option<PointFunctor>,
    normal: Option<NormalFunctor>,
    friction: Option<FrictionFunctor>,
    family: u8,
    use_friction_functor: bool,
    initialized: bool,
    /// `m_num_patches`: incremented by each AddPatch, decremented by
    /// RemovePatch; the next patch is named `patch_<count + 1>`.
    count: usize,
    /// [Terrain::set_point_height].
    pub(super) point_height: Option<f64>,
}

impl Default for Setup {
    fn default() -> Self {
        Self {
            height: None,
            point: None,
            normal: None,
            friction: None,
            family: DEFAULT_COLLISION_FAMILY,
            use_friction_functor: false,
            initialized: false,
            count: 0,
            point_height: None,
        }
    }
}

impl std::fmt::Debug for Setup {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Setup")
            .field("height", &self.height.is_some())
            .field("point", &self.point.is_some())
            .field("normal", &self.normal.is_some())
            .field("friction", &self.friction.is_some())
            .field("family", &self.family)
            .field("use_friction_functor", &self.use_friction_functor)
            .field("initialized", &self.initialized)
            .field("count", &self.count)
            .finish()
    }
}

/// One collision box of a box patch, in the patch frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tile {
    /// Box center in the patch frame.
    pub center: Vec3,
    /// Full side lengths.
    pub size: Vec3,
}

/// `RigidTerrain::Patch`: the surface, its `float` friction, the visual
/// material and the ground body of one patch. Plane, grid and obstacle
/// surfaces of the port have no [PatchType] and no ground body.
#[derive(Clone, Debug)]
pub struct RigidPatch {
    pub(super) surface: Surface,
    pub(super) friction: f64,
    pub(super) kind: Option<PatchType>,
    pub(super) number: usize,
    pub(super) color: Color,
    pub(super) texture: Option<Texture>,
    pub(super) visualize: bool,
    pub(super) thickness: f64,
    pub(super) tiles: Option<[usize; 2]>,
    pub(super) mesh_name: String,
    /// Mesh with its normals, for the visual model and the exports.
    pub(super) asset: Option<Arc<ConnectedAsset>>,
    pub(super) body: Option<usize>,
}

/// `ChVisualMaterial::Default` diffuse colour, which every patch copies.
const DEFAULT_COLOR: Color = Color::WHITE;

impl RigidPatch {
    pub(super) fn new(
        surface: Surface,
        friction: f64,
        kind: Option<PatchType>,
        number: usize,
    ) -> Self {
        Self {
            surface,
            friction,
            kind,
            number,
            color: DEFAULT_COLOR,
            texture: None,
            visualize: true,
            thickness: 1.0,
            tiles: None,
            mesh_name: String::new(),
            asset: None,
            body: None,
        }
    }

    /// `m_type`; `None` for the plane, grid and obstacle surfaces of the port.
    pub fn kind(&self) -> Option<PatchType> {
        self.kind
    }

    /// `m_friction`: the static friction of the patch material as a `float`.
    pub fn friction(&self) -> f64 {
        self.friction
    }

    /// Name of the ground body, `patch_<n>` with the patch count after the
    /// AddPatch call that made it.
    pub fn name(&self) -> String {
        format!("patch_{}", self.number)
    }

    /// `Patch::SetColor`: diffuse colour of the visual material.
    pub fn set_color(&mut self, color: Color) {
        self.color = color;
    }

    /// Diffuse colour of the visual material, white by default.
    pub fn color(&self) -> Color {
        self.color
    }

    /// `Patch::SetTexture(filename, scale_x, scale_y)`; the C++ defaults
    /// are scales of 1. Rejects an empty file name or a scale that is not
    /// finite, leaving the texture unchanged.
    pub fn set_texture(&mut self, filename: &str, scale_x: f32, scale_y: f32) -> bool {
        let ok = !filename.is_empty()
            && filename.len() <= crate::physics::object::MAX_NAME
            && scale_x.is_finite()
            && scale_y.is_finite();
        if ok {
            self.texture = Some(Texture {
                filename: filename.to_owned(),
                scale: [scale_x, scale_y],
            });
        }
        ok
    }

    /// The texture of the visual material, if set.
    pub fn texture(&self) -> Option<&Texture> {
        self.texture.as_ref()
    }

    /// `visualization` argument of AddPatch: build the visual model on
    /// Initialize. True by default.
    pub fn visualize(&self) -> bool {
        self.visualize
    }

    /// Set the `visualization` flag of the patch; a later Initialize or
    /// BindPatch reads it.
    pub fn set_visualization(&mut self, on: bool) {
        self.visualize = on;
    }

    /// `Patch::GetGroundBody`: the body index in the [System] given to
    /// [Terrain::initialize] or [Terrain::bind_patch], `None` before.
    pub fn ground_body(&self) -> Option<usize> {
        self.body
    }

    /// `m_radius`, the bounding radius in m: half the diagonal of a box,
    /// the farthest vertex of a mesh, half the diagonal of the height or
    /// point-cloud span. `None` for the surfaces of the port.
    pub fn radius(&self) -> Option<f64> {
        match &self.surface {
            Surface::Rectangle {
                half_length,
                half_width,
                ..
            } => Some(Vec3::new(2. * half_length, 2. * half_width, self.thickness).norm() / 2.),
            Surface::Mesh(mesh) => Some(mesh.radius()),
            _ => None,
        }
    }

    /// Box thickness in m (1 for other patches).
    pub fn thickness(&self) -> f64 {
        self.thickness
    }

    /// Mesh name for the exports: the stem of the mesh or height-map file,
    /// empty for a point-cloud patch.
    pub fn mesh_name(&self) -> &str {
        &self.mesh_name
    }

    /// Set the mesh name of a mesh or height-map patch, the file stem that
    /// AddPatch takes from its file name. Rejects other patches and names
    /// longer than [crate::physics::object::MAX_NAME] bytes.
    pub fn set_mesh_name(&mut self, name: &str) -> bool {
        let ok = self.asset.is_some() && name.len() <= crate::physics::object::MAX_NAME;
        if ok {
            name.clone_into(&mut self.mesh_name);
        }
        ok
    }

    /// Patch-local mesh with its normals, for mesh and height-map patches.
    pub fn mesh(&self) -> Option<&ConnectedAsset> {
        self.asset.as_deref()
    }

    /// The collision boxes of a box patch in the patch frame: `nX × nY`
    /// tiles of `length / nX` by `width / nY` with `nX = ceil(length /
    /// max_tile_size)` for a tiled patch (X index outer), else one box,
    /// each half a thickness below the top face. Empty for other patches.
    pub fn tiles(&self) -> Vec<Tile> {
        let Surface::Rectangle {
            half_length,
            half_width,
            ..
        } = self.surface
        else {
            return Vec::new();
        };
        let (length, width) = (2.0 * half_length, 2.0 * half_width);
        let [nx, ny] = self.tiles.unwrap_or([1, 1]);
        if self.tiles.is_none() {
            return vec![Tile {
                center: Vec3::new(0., 0., -0.5 * self.thickness),
                size: Vec3::new(length, width, self.thickness),
            }];
        }
        let (sx, sy) = (length / nx as f64, width / ny as f64);
        let mut tiles = Vec::with_capacity(nx * ny);
        for ix in 0..nx {
            for iy in 0..ny {
                tiles.push(Tile {
                    center: Vec3::new(
                        (sx - length) / 2. + ix as f64 * sx,
                        (sy - width) / 2. + iy as f64 * sy,
                        -0.5 * self.thickness,
                    ),
                    size: Vec3::new(sx, sy, self.thickness),
                });
            }
        }
        tiles
    }

    /// The fixed ground body of a box, mesh or height-map patch: named
    /// [RigidPatch::name], unit mass, at the patch pose. A box patch carries
    /// one collision box of its full size half a thickness below the top
    /// face (`reference_to_com`); a tiled patch lists its boxes in
    /// [RigidPatch::tiles], whose union this box is. Mesh patches carry
    /// their collision mesh with its sweep radius.
    fn ground(&self, family: u8) -> Option<Body> {
        let mut body = match &self.surface {
            Surface::Rectangle {
                frame,
                half_length,
                half_width,
            } => {
                let size = Vec3::new(2. * half_length, 2. * half_width, self.thickness);
                let mut body = Body::cuboid(1.0, frame.position, size).ok()?;
                body.orientation = frame.rotation;
                body.reference_to_com =
                    Frame::new(Vec3::new(0., 0., -0.5 * self.thickness), Quat::IDENTITY);
                body.compound = Some(Frame::IDENTITY);
                body
            }
            Surface::Mesh(mesh) => {
                let (frame, collision, sweep) = mesh.collision();
                let mut body = Body::new(1.0, frame.position).ok()?;
                body.orientation = frame.rotation;
                body.mesh = Some(collision.clone());
                body.mesh_sweep_radius = sweep;
                body
            }
            _ => return None,
        };
        body.fixed = true;
        body.family = family;
        body.mask = ground_mask(family);
        body.set_name(&self.name());
        Some(body)
    }
}

fn valid_envelope(envelope: f64) -> bool {
    (0. ..=1.).contains(&envelope)
}

/// Family mask of a ground body: the 15 families of a new
/// `ChCollisionModel` (`0x7FFF`) without its own family.
fn ground_mask(family: u8) -> u16 {
    0x7FFF & !(1u16 << family)
}

/// Tile counts `ceil(length / size)` by `ceil(width / size)` of a tiled
/// box patch, or `None` for a size that is not positive or more than
/// [MAX_TILES] tiles.
pub(super) fn tile_counts(length: f64, width: f64, size: f64) -> Option<[usize; 2]> {
    if !(size.is_finite() && size > 0.0) || !valid_size(length, width) {
        return None;
    }
    let (nx, ny) = ((length / size).ceil(), (width / size).ceil());
    (nx * ny <= MAX_TILES as f64 && nx >= 1. && ny >= 1.).then_some([nx as usize, ny as usize])
}

/// Checkpoint tag of a patch record, written before the surface tag when
/// a patch differs from the defaults that [Terrain::push] gives it.
pub(super) const RECORD_TAG: u8 = 0x40;

/// The patch fields that a checkpoint keeps besides the surface.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Record {
    kind: Option<PatchType>,
    number: usize,
    color: Color,
    texture: Option<Texture>,
    visualize: bool,
    thickness: f64,
    tiles: Option<[usize; 2]>,
    mesh_name: String,
    connected: bool,
    /// The collision envelope of a mesh patch, unless it is the default.
    envelope: Option<f64>,
}

impl Record {
    fn of(patch: &RigidPatch) -> Self {
        Self {
            kind: patch.kind,
            number: patch.number,
            color: patch.color,
            texture: patch.texture.clone(),
            visualize: patch.visualize,
            thickness: patch.thickness,
            tiles: patch.tiles,
            mesh_name: patch.mesh_name.clone(),
            connected: !matches!(&patch.surface, Surface::Mesh(m) if m.soup()),
            envelope: match &patch.surface {
                Surface::Mesh(m) if m.envelope() != ENVELOPE => Some(m.envelope()),
                _ => None,
            },
        }
    }

    pub(super) fn read(r: &mut Reader<'_>) -> Option<Self> {
        let kind = match r.u8()? {
            255 => None,
            k => Some(PatchType::from_index(u32::from(k))?),
        };
        let number = r.usize()?;
        let color = Color::new(r.f64()? as f32, r.f64()? as f32, r.f64()? as f32);
        let texture = if r.bool()? {
            let filename = String::from_utf8(r.bytes()?.to_vec()).ok()?;
            let scale = [r.f64()? as f32, r.f64()? as f32];
            Some(Texture { filename, scale })
        } else {
            None
        };
        let visualize = r.bool()?;
        let thickness = r.f64()?;
        let tiles = if r.bool()? {
            Some([r.usize()?, r.usize()?])
        } else {
            None
        };
        let mesh_name = String::from_utf8(r.bytes()?.to_vec()).ok()?;
        // Bit 0: connected mesh. Bit 1: an envelope follows.
        let flags = r.u8()?;
        let connected = flags & 1 != 0;
        let envelope = if flags & 2 != 0 { Some(r.f64()?) } else { None };
        let valid = flags < 4
            && envelope.is_none_or(valid_envelope)
            && thickness.is_finite()
            && thickness > 0.
            && [color.r, color.g, color.b].iter().all(|c| c.is_finite())
            && texture
                .as_ref()
                .is_none_or(|t| t.scale.iter().all(|s| s.is_finite()))
            && tiles.is_none_or(|[x, y]| {
                x >= 1 && y >= 1 && x.checked_mul(y).is_some_and(|n| n <= MAX_TILES)
            });
        valid.then_some(Self {
            kind,
            number,
            color,
            texture,
            visualize,
            thickness,
            tiles,
            mesh_name,
            connected,
            envelope,
        })
    }
}

impl RigidPatch {
    /// Write the record tag and record when the patch differs from its defaults.
    pub(super) fn write_record(&self, w: &mut Writer, index: usize) -> Option<()> {
        let record = Record::of(self);
        let plain = Record {
            kind: default_kind(&self.surface),
            number: index + 1,
            color: DEFAULT_COLOR,
            texture: None,
            visualize: true,
            thickness: 1.0,
            tiles: None,
            mesh_name: String::new(),
            connected: true,
            envelope: None,
        };
        if record == plain {
            return Some(());
        }
        w.u8(RECORD_TAG)?;
        w.u8(record.kind.map_or(255, |k| k as u8))?;
        w.usize(record.number)?;
        for c in [record.color.r, record.color.g, record.color.b] {
            w.f64(f64::from(c))?;
        }
        w.bool(record.texture.is_some())?;
        if let Some(t) = &record.texture {
            w.bytes(t.filename.as_bytes())?;
            w.f64(f64::from(t.scale[0]))?;
            w.f64(f64::from(t.scale[1]))?;
        }
        w.bool(record.visualize)?;
        w.f64(record.thickness)?;
        w.bool(record.tiles.is_some())?;
        if let Some([x, y]) = record.tiles {
            w.usize(x)?;
            w.usize(y)?;
        }
        w.bytes(record.mesh_name.as_bytes())?;
        w.u8(u8::from(record.connected) | u8::from(record.envelope.is_some()) << 1)?;
        record.envelope.map_or(Some(()), |e| w.f64(e))
    }
}

/// [PatchType] of a surface restored without a record.
pub(super) fn default_kind(surface: &Surface) -> Option<PatchType> {
    match surface {
        Surface::Rectangle { .. } => Some(PatchType::Box),
        Surface::Mesh(_) => Some(PatchType::Mesh),
        _ => None,
    }
}

impl Terrain {
    /// Append a patch named after the incremented patch count; returns its index.
    pub(super) fn push(
        &mut self,
        surface: Surface,
        friction: f64,
        kind: Option<PatchType>,
    ) -> usize {
        self.setup.count += 1;
        self.patches
            .push(RigidPatch::new(surface, friction, kind, self.setup.count));
        self.patches.len() - 1
    }

    /// Apply a checkpoint record to the last patch, which a restore pushed.
    pub(super) fn restore_record(&mut self, record: Option<Record>) -> Option<()> {
        let patch = self.patches.last_mut()?;
        let Some(record) = record else {
            return Some(());
        };
        let tiled_box = matches!(patch.surface, Surface::Rectangle { .. });
        if record.tiles.is_some() && !tiled_box {
            return None;
        }
        patch.kind = record.kind;
        patch.number = record.number;
        patch.color = record.color;
        patch.texture = record.texture;
        patch.visualize = record.visualize;
        patch.thickness = record.thickness;
        patch.tiles = record.tiles;
        patch.mesh_name = record.mesh_name;
        match &mut patch.surface {
            Surface::Mesh(mesh) => {
                mesh.set_soup(!record.connected);
                mesh.set_envelope(record.envelope.unwrap_or(ENVELOPE));
            }
            _ if !record.connected || record.envelope.is_some() => return None,
            _ => {}
        }
        Some(())
    }

    /// `GetPatches`: the patches in insertion order.
    pub fn patches(&self) -> &[RigidPatch] {
        &self.patches
    }

    /// `GetPatch(i)`, `None` for an index past the end.
    pub fn patch(&self, i: usize) -> Option<&RigidPatch> {
        self.patches.get(i)
    }

    /// The patch `i` for [RigidPatch::set_color], [RigidPatch::set_texture]
    /// and [RigidPatch::set_visualization].
    pub fn patch_mut(&mut self, i: usize) -> Option<&mut RigidPatch> {
        self.patches.get_mut(i)
    }

    /// `RemovePatch`: erase patch `i` and decrement the patch count, so the
    /// next patch can take the name of an existing one. A bound ground body
    /// stays in `system` but leaves collision detection (mask 0), as the
    /// unbinding from the collision system does. `None` for an index past
    /// the end, with nothing changed.
    pub fn remove_patch(&mut self, i: usize, system: Option<&mut System>) -> Option<RigidPatch> {
        let patch = self.patches.get(i)?;
        if let (Some(id), Some(system)) = (patch.body, system) {
            let family = system.body(id)?.family;
            if !system.set_collision_filter(id, family, 0) {
                return None;
            }
        }
        self.setup.count -= 1;
        Some(self.patches.remove(i))
    }

    /// `SetCollisionFamily(family)`: the family of the ground bodies made by
    /// a later Initialize or BindPatch; collisions within it are disabled.
    /// Families above 15 are rejected.
    pub fn set_collision_family(&mut self, family: u8) -> bool {
        let ok = family < 16;
        if ok {
            self.setup.family = family;
        }
        ok
    }

    /// The collision family of the ground bodies, 14 by default.
    pub fn collision_family(&self) -> u8 {
        self.setup.family
    }

    /// `UseLocationDependentFriction`: compose contact friction with
    /// [Terrain::contact_friction]. Read by Initialize, which clears it
    /// when no friction functor is registered.
    pub fn use_location_dependent_friction(&mut self, on: bool) {
        self.setup.use_friction_functor = on;
    }

    /// The `m_use_friction_functor` flag.
    pub fn uses_location_dependent_friction(&self) -> bool {
        self.setup.use_friction_functor
    }

    /// True after [Terrain::initialize] found at least one patch.
    pub fn is_initialized(&self) -> bool {
        self.setup.initialized
    }

    /// `Initialize`: add the fixed ground body of every patch that has
    /// none to `system`, in the collision family with collisions inside
    /// it disabled. A terrain without patches or already initialized is
    /// left as it is. Returns the initialized flag.
    pub fn initialize(&mut self, system: &mut System) -> bool {
        if self.setup.initialized || self.patches.is_empty() {
            return self.setup.initialized;
        }
        for i in 0..self.patches.len() {
            self.bind(i, system);
        }
        self.setup.initialized = true;
        if self.setup.friction.is_none() {
            self.setup.use_friction_functor = false;
        }
        true
    }

    fn bind(&mut self, i: usize, system: &mut System) {
        let family = self.setup.family;
        let patch = &mut self.patches[i];
        if let Some(id) = patch.body {
            system.set_collision_filter(id, family, ground_mask(family));
        } else if let Some(body) = patch.ground(family) {
            patch.body = Some(system.add_body(body));
        }
    }

    /// `BindPatch`: bind a patch added after [Terrain::initialize]. Before
    /// Initialize the C++ call prints an error and does nothing: false.
    pub fn bind_patch(&mut self, i: usize, system: &mut System) -> bool {
        if !self.setup.initialized || i >= self.patches.len() {
            return false;
        }
        self.bind(i, system);
        true
    }

    /// The `connected_mesh` argument of the mesh and height-map AddPatch:
    /// false makes the patch a triangle soup, whose ray hits lie one
    /// collision envelope (3 cm) below those of the connected mesh, as
    /// Bullet's ray against a GImpact soup gives them (compared at a sweep
    /// radius of 0). False for any other patch.
    pub fn set_connected_mesh(&mut self, i: usize, connected: bool) -> bool {
        match self.patches.get_mut(i).map(|p| &mut p.surface) {
            Some(Surface::Mesh(mesh)) => {
                mesh.set_soup(!connected);
                true
            }
            _ => false,
        }
    }

    /// `ChCollisionModel::SetDefaultSuggestedEnvelope` before the terrain is built: the collision envelope in m of
    /// every mesh and height-map patch. The ray of `RayHit` meets the mesh one envelope above its faces and the hit
    /// goes back along the normal, so an envelope moves the height on a slope. A system with NSC contacts sets 0.03
    /// (ChSystemNSC.cpp:41), the default here, and one with SMC contacts 0 (ChSystemSMC.cpp:50). False, with the
    /// terrain unchanged, for a value that is negative or more than 1 m.
    pub fn set_mesh_envelope(&mut self, envelope: f64) -> bool {
        if !valid_envelope(envelope) {
            return false;
        }
        for patch in &mut self.patches {
            if let Surface::Mesh(mesh) = &mut patch.surface {
                mesh.set_envelope(envelope);
            }
        }
        true
    }

    /// True unless the patch `i` is a triangle soup.
    pub fn connected_mesh(&self, i: usize) -> Option<bool> {
        match &self.patches.get(i)?.surface {
            Surface::Mesh(mesh) => Some(!mesh.soup()),
            _ => Some(true),
        }
    }

    /// `RegisterHeightFunctor`: [Terrain::height] and [Terrain::query]
    /// return its value in place of the patch height.
    pub fn register_height_functor(&mut self, f: HeightFunctor) {
        self.setup.height = Some(f);
    }

    /// `RegisterPointFunctor`.
    pub fn register_point_functor(&mut self, f: PointFunctor) {
        self.setup.point = Some(f);
    }

    /// `RegisterNormalFunctor`.
    pub fn register_normal_functor(&mut self, f: NormalFunctor) {
        self.setup.normal = Some(f);
    }

    /// `RegisterFrictionFunctor`.
    pub fn register_friction_functor(&mut self, f: FrictionFunctor) {
        self.setup.friction = Some(f);
    }

    /// Replace the patch values of a sample with the registered functors,
    /// as the end of `RigidTerrain::GetProperties` does.
    pub(super) fn apply_functors(&self, loc: Vec3, s: &mut Sample) {
        if let Some(f) = &self.setup.height {
            s.height = f(loc);
        }
        if let Some(f) = &self.setup.point {
            s.point = f(loc);
        }
        if let Some(f) = &self.setup.normal {
            s.normal = f(loc);
        }
        if let Some(f) = &self.setup.friction {
            s.friction = f64::from(f(loc));
        }
    }

    /// True when all four functors are registered: GetProperties then
    /// skips the ray cast.
    pub(super) fn all_functors(&self) -> bool {
        let s = &self.setup;
        s.height.is_some() && s.point.is_some() && s.normal.is_some() && s.friction.is_some()
    }

    /// `RigidTerrain::GetHeight`: the height functor, else the patch hit,
    /// else 0. `None` for a location that is not finite.
    pub fn height(&self, loc: Vec3) -> Option<f64> {
        if let Some(f) = &self.setup.height {
            return Some(f(loc));
        }
        Some(self.find_point(loc)?.map_or(self.height, |s| s.height))
    }

    /// `RigidTerrain::GetPoint`: the point functor, else the patch hit,
    /// else the location projected on the fallback plane.
    pub fn point(&self, loc: Vec3) -> Option<Vec3> {
        if let Some(f) = &self.setup.point {
            return Some(f(loc));
        }
        Some(
            self.find_point(loc)?
                .map_or(Vec3::new(loc.x, loc.y, self.height), |s| s.point),
        )
    }

    /// `RigidTerrain::GetNormal`: the normal functor, else the patch hit,
    /// else the vertical.
    pub fn normal(&self, loc: Vec3) -> Option<Vec3> {
        if let Some(f) = &self.setup.normal {
            return Some(f(loc));
        }
        Some(self.find_point(loc)?.map_or(Vec3::Z, |s| s.normal))
    }

    /// `RigidTerrain::GetCoefficientFriction`: the friction functor, else
    /// the patch friction, else the fallback friction.
    pub fn coefficient_friction(&self, loc: Vec3) -> Option<f64> {
        if let Some(f) = &self.setup.friction {
            return Some(f64::from(f(loc)));
        }
        Some(self.find_point(loc)?.map_or(self.friction, |s| s.friction))
    }

    /// The friction that the RigidTerrain contact callback writes into a
    /// composite material when [Terrain::use_location_dependent_friction]
    /// is on after Initialize: the friction functor at the contact point
    /// combined with the sliding friction of the other shape by `strategy`.
    /// `None` when the callback is not registered.
    pub fn contact_friction(
        &self,
        point: Vec3,
        other: f32,
        strategy: &dyn CompositionStrategy,
    ) -> Option<f32> {
        let f = self.setup.friction.as_ref()?;
        (self.setup.initialized && self.setup.use_friction_functor)
            .then(|| strategy.combine_friction(f(point), other))
    }

    /// `ExportMeshWavefront`: one `(file name, text)` pair per mesh and
    /// height-map patch, the file `<mesh name>.obj` in patch coordinates.
    /// Box patches write nothing.
    pub fn export_mesh_wavefront(&self) -> Option<Vec<(String, String)>> {
        let mut files = Vec::new();
        for patch in &self.patches {
            if let Some(asset) = &patch.asset {
                let text = ConnectedAsset::write_wavefront(std::slice::from_ref(asset))?;
                files.push((format!("{}.obj", patch.mesh_name), text));
            }
        }
        Some(files)
    }

    /// `ExportMeshPovray(out_dir, smoothed)`: one `(file name, text)` pair
    /// per mesh and height-map patch, `<mesh name>.inc` in white, in patch
    /// coordinates. A mesh name that is not an identifier (the empty name of
    /// a point-cloud patch) is rejected.
    pub fn export_mesh_povray(&self, smoothed: bool) -> Option<Vec<(String, String)>> {
        let mut files = Vec::new();
        for patch in &self.patches {
            if let Some(asset) = &patch.asset {
                let mesh = crate::chrono_io::utils::PovMesh {
                    vertices: asset.mesh.vertices(),
                    normals: &asset.normals,
                    faces: asset.mesh.faces(),
                };
                let text = crate::chrono_io::utils::write_mesh_povray(
                    &mesh,
                    &patch.mesh_name,
                    Color::WHITE,
                    Vec3::ZERO,
                    Quat::IDENTITY,
                    smoothed,
                )?;
                files.push((format!("{}.inc", patch.mesh_name), text));
            }
        }
        Some(files)
    }
}

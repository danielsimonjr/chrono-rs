//! `ChVehicleCosimTerrainNodeChrono`: the base of the terrain nodes that run a
//! Chrono system (rigid, SCM and the granular OMP, DEM and SPH nodes). It names
//! the terrain types, reads the type and the patch size from a terrain
//! specification file, and keeps the settings that every such node shares:
//! fixed proxies, initial terrain height and the integration step of the
//! terrain system. The terrain physics itself sits in [super::RigidTerrain],
//! [super::ScmTerrain] and the [super::Terrain] trait.
//!
//! A specification is the text of a JSON file with comments, such as
//! `data/vehicle/cosim/terrain/rigid.json`, of at most [MAX_SPEC_BYTES].
//! Units are SI.

use super::{BodyState, CosimError};
use crate::chrono_io::utils::{AssetBody, AssetGeometry, AssetShape};
use crate::composite::MassProperties;
use crate::geometry::CollisionMesh;
use crate::math::{Frame, Quat, Vec3};
use crate::mbs_yaml::utils::ContactMaterial;
use crate::physics::{Body, System};
use crate::surface::TriangleMesh;
use crate::vehicle_json::Object;

/// Largest specification text accepted, in bytes.
pub const MAX_SPEC_BYTES: usize = 1 << 16;

/// `ChVehicleCosimTerrainNodeChrono::Type`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChronoTerrainType {
    /// Rigid terrain (`RIGID`).
    Rigid,
    /// Soil Contact Model (`SCM`).
    Scm,
    /// Granular terrain of Chrono::Multicore (`GRANULAR_OMP`).
    GranularOmp,
    /// Granular terrain of Chrono::DEM (`GRANULAR_DEM`).
    GranularDem,
    /// Continuum granular terrain of Chrono::FSI (`GRANULAR_SPH`).
    GranularSph,
    /// Any other name (`UNKNOWN`).
    Unknown,
}

impl ChronoTerrainType {
    /// All types in the order of the C++ enumeration.
    pub const ALL: [Self; 6] = [
        Self::Rigid,
        Self::Scm,
        Self::GranularOmp,
        Self::GranularDem,
        Self::GranularSph,
        Self::Unknown,
    ];

    /// `GetTypeAsString`.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Rigid => "RIGID",
            Self::Scm => "SCM",
            Self::GranularOmp => "GRANULAR_OMP",
            Self::GranularDem => "GRANULAR_DEM",
            Self::GranularSph => "GRANULAR_SPH",
            Self::Unknown => "UNKNOWN",
        }
    }

    /// `GetTypeFromString`: the exact, case-sensitive name; anything else,
    /// "UNKNOWN" included, is [Self::Unknown].
    pub fn from_name(name: &str) -> Self {
        Self::ALL[..5]
            .iter()
            .copied()
            .find(|t| t.as_str() == name)
            .unwrap_or(Self::Unknown)
    }

    /// The integer of the C++ enumeration (0 RIGID to 5 UNKNOWN).
    pub fn code(self) -> i32 {
        match self {
            Self::Rigid => 0,
            Self::Scm => 1,
            Self::GranularOmp => 2,
            Self::GranularDem => 3,
            Self::GranularSph => 4,
            Self::Unknown => 5,
        }
    }
}

fn spec_error() -> CosimError {
    CosimError::Invalid("terrain specification")
}

/// `ReadSpecfile`: the parsed document, or `None` where the C++ reports an
/// invalid file (no JSON object). Texts above [MAX_SPEC_BYTES] are an error.
pub(crate) fn read_spec(text: &str) -> Result<Option<Object>, CosimError> {
    if text.len() > MAX_SPEC_BYTES {
        return Err(spec_error());
    }
    Ok(Object::parse_vehicle(text))
}

/// The "Patch dimensions" object of a specification as length and width in
/// m, `None` when the object is absent. Entries that are not numbers are an
/// error: rapidjson's `GetDouble` has no defined result for them.
pub(crate) fn patch_size(d: &Object) -> Result<Option<[f64; 2]>, CosimError> {
    let Some(dims) = d.object("Patch dimensions") else {
        return Ok(None);
    };
    let length = dims.number("Length").ok_or_else(spec_error)?;
    let width = dims.number("Width").ok_or_else(spec_error)?;
    Ok(Some([length, width]))
}

/// `GetTypeFromSpecfile`: [ChronoTerrainType::Unknown] for an unreadable
/// text or one without "Type", as in the C++. A "Type" that is not a string
/// and an oversized text are errors.
pub fn spec_type(text: &str) -> Result<ChronoTerrainType, CosimError> {
    let Some(d) = read_spec(text)? else {
        return Ok(ChronoTerrainType::Unknown);
    };
    if !d.contains("Type") {
        return Ok(ChronoTerrainType::Unknown);
    }
    let name = d.string("Type").ok_or_else(spec_error)?;
    Ok(ChronoTerrainType::from_name(name))
}

/// `GetSizeFromSpecfile`: patch length and width in m, zero for an
/// unreadable text or one without "Patch dimensions", as in the C++.
pub fn spec_size(text: &str) -> Result<[f64; 2], CosimError> {
    let Some(d) = read_spec(text)? else {
        return Ok([0.; 2]);
    };
    Ok(patch_size(&d)?.unwrap_or([0.; 2]))
}

/// A specification of the given type with its patch size: the document and
/// the length and width (m) of a terrain node constructor that takes a
/// specification file. Any other type, a missing size and an unreadable
/// text are errors.
pub(crate) fn typed_spec(
    text: &str,
    kind: ChronoTerrainType,
) -> Result<(Object, [f64; 2]), CosimError> {
    let d = read_spec(text)?.ok_or_else(spec_error)?;
    if d.string("Type").map(ChronoTerrainType::from_name) != Some(kind) {
        return Err(spec_error());
    }
    let size = patch_size(&d)?.ok_or_else(spec_error)?;
    Ok((d, size))
}

/// Most obstacles of a terrain node.
pub const MAX_OBSTACLES: usize = 256;
/// Most bytes of the name of an obstacle.
pub const MAX_OBSTACLE_NAME: usize = 256;
/// `tag_obstacles`: the tag of the container and of every obstacle.
pub const TAG_OBSTACLES: i32 = 100;

/// `ChVehicleCosimTerrainNodeChrono::RigidObstacle`: a free body with a
/// triangle mesh for its shape.
#[derive(Clone, Debug)]
pub struct RigidObstacle {
    /// The surface of the OBJ file, in its original mesh coordinates.
    /// `ChTriangleMeshConnected::LoadWavefrontMesh` rounds the coordinates of its
    /// file to single precision; here the caller does it.
    pub mesh: TriangleMesh,
    /// Name of the visual mesh, which the C++ takes from the name of the OBJ
    /// file without its folder and extension: at most [MAX_OBSTACLE_NAME]
    /// bytes without quotes and control characters.
    pub name: String,
    /// Density in kg/m³.
    pub density: f64,
    /// Initial pose of the OBJ frame (m and unit quaternion).
    pub position: Vec3,
    pub rotation: Quat,
    /// Center and dimensions (m) of the box in OBJ coordinates that bounds the
    /// mesh: the active domain of the obstacle on SCM terrain.
    pub box_center: Vec3,
    pub box_dimensions: Vec3,
    pub material: ContactMaterial,
}

/// Obstacle dynamics use the COM. Public poses and visual assets use the OBJ origin.
#[derive(Clone, Copy, Debug)]
pub(super) struct ObstacleFrame {
    pub id: usize,
    pub center: Vec3,
}

impl RigidObstacle {
    /// Place the body at the centroid and translate collision vertices to
    /// its origin, keeping the OBJ axes. The old nodes assumed a zero center.
    pub(super) fn body(
        &self,
        radius: f64,
        compiled_quirks: bool,
    ) -> Result<(Body, Vec3), CosimError> {
        let bad = || CosimError::Invalid("terrain obstacle");
        let solid = self.solid(compiled_quirks)?;
        let mut body = solid.principal_body().ok_or_else(bad)?;
        body.reference_to_com = Frame::new(Vec3::ZERO, body.orientation.conjugate());
        body.orientation = self.rotation * body.orientation;
        body.position = self.position + self.rotation.rotate(solid.com);
        let mesh = if solid.com == Vec3::ZERO {
            self.mesh.clone()
        } else {
            let vertices = self
                .mesh
                .vertices()
                .iter()
                .map(|&p| p - solid.com)
                .collect();
            TriangleMesh::new(vertices, self.mesh.faces().to_vec()).map_err(|_| bad())?
        };
        body.mesh = Some(CollisionMesh::new(mesh).ok_or_else(bad)?);
        body.mesh_sweep_radius = radius;
        super::rigid_terrain::tire_surface(&mut body, &self.material);
        body.family = 2;
        body.set_tag(TAG_OBSTACLES);
        body.set_name("obstacle");
        body.validate().map_err(|_| bad())?;
        Ok((body, solid.com))
    }

    /// Mass, local center and centroidal inertia in the axes of the mesh.
    pub(super) fn solid(&self, compiled_quirks: bool) -> Result<MassProperties, CosimError> {
        let bad = || CosimError::Invalid("terrain obstacle");
        let mass = self.mesh.mass_properties_unchecked(true, 1.);
        let mut solid = mass.ok_or_else(bad)?;
        if !(self.density.is_finite() && self.density > 0.)
            || !self.rotation.is_finite()
            || (self.rotation.norm() - 1.).abs() > 1e-10
            || !self.box_center.is_finite()
            || !self.box_dimensions.is_finite()
            || !Vec3::ZERO.all_le(self.box_dimensions)
            || self.name.len() > MAX_OBSTACLE_NAME
            || self.name.contains(|c: char| c == '"' || c.is_control())
        {
            return Err(bad());
        }
        // Products of inertia at the level of roundoff do not turn the axes.
        let t = &mut solid.inertia;
        let small = 1e-12 * (t[0][0] + t[1][1] + t[2][2]);
        for (i, row) in t.iter_mut().enumerate() {
            for (j, x) in row.iter_mut().enumerate() {
                *x = if i != j && x.abs() <= small {
                    0.
                } else {
                    *x * self.density
                };
            }
        }
        Ok(MassProperties {
            mass: solid.mass * self.density,
            com: if compiled_quirks {
                Vec3::ZERO
            } else {
                solid.center
            },
            inertia: *t,
        })
    }

    /// The rows of the obstacle in state `s` in a file of
    /// `OutputVisualizationData`, with the identifier `id`: its visual mesh in
    /// the default color.
    pub(super) fn asset(&self, id: i32, s: &BodyState) -> AssetBody {
        AssetBody {
            id,
            active: true,
            frame: Frame::new(s.pos, s.rot),
            shapes: vec![AssetShape {
                frame: Frame::IDENTITY,
                color: None,
                geometry: AssetGeometry::TriangleMesh(self.name.clone()),
            }],
        }
    }

    /// OBJ pose and world velocities at the center of mass of body `id`.
    pub(super) fn state(sys: &System, obstacle: ObstacleFrame) -> Option<BodyState> {
        let b = sys.bodies().get(obstacle.id)?;
        let frame = b.collision_frame();
        Some(BodyState {
            pos: frame.position - frame.rotation.rotate(obstacle.center),
            rot: frame.rotation,
            lin_vel: b.velocity,
            ang_vel: b.angular_velocity,
        })
    }

    /// Write the pose of the obstacle and its velocities (world axes) into
    /// body `id`; false, with the body unchanged, for a state that is not
    /// [BodyState::valid].
    pub(super) fn set_state(sys: &mut System, obstacle: ObstacleFrame, s: &BodyState) -> bool {
        let Some(b) = sys.body_mut(obstacle.id).filter(|_| s.valid()) else {
            return false;
        };
        let orientation = s.rot * b.reference_to_com.rotation.conjugate();
        let position = s.pos + s.rot.rotate(obstacle.center);
        if !position.is_finite() {
            return false;
        }
        b.position = position;
        b.orientation = orientation;
        b.velocity = s.lin_vel;
        b.angular_velocity = s.ang_vel;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_round_trip() {
        for t in ChronoTerrainType::ALL {
            assert_eq!(ChronoTerrainType::from_name(t.as_str()), t);
        }
        assert_eq!(
            ChronoTerrainType::from_name("rigid"),
            ChronoTerrainType::Unknown
        );
        assert_eq!(ChronoTerrainType::from_name(""), ChronoTerrainType::Unknown);
    }

    #[test]
    fn specification_reads() {
        let rigid = include_str!("../../../data/vehicle/cosim/terrain/rigid.json");
        assert_eq!(spec_type(rigid), Ok(ChronoTerrainType::Rigid));
        let size = spec_size(rigid).unwrap();
        assert!(size[0] > 0. && size[1] > 0.);
        assert_eq!(spec_type("{}"), Ok(ChronoTerrainType::Unknown));
        assert_eq!(spec_type("not json"), Ok(ChronoTerrainType::Unknown));
        assert_eq!(spec_size("{}"), Ok([0.; 2]));
        assert!(spec_type(r#"{"Type": 3}"#).is_err());
        assert!(spec_size(r#"{"Patch dimensions": {"Length": 2}}"#).is_err());
        let big = " ".repeat(MAX_SPEC_BYTES + 1);
        assert!(spec_type(&big).is_err() && spec_size(&big).is_err());
        assert!(typed_spec(rigid, ChronoTerrainType::Scm).is_err());
        assert!(typed_spec(rigid, ChronoTerrainType::Rigid).is_ok());
    }
}

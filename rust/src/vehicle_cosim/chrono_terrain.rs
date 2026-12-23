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

use super::CosimError;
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

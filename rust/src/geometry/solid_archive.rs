//! Common version-zero JSON fields for standalone ChVolume solids.
use crate::vehicle_json::Object;

pub(super) const GEOMETRY: &str = "_version_N6chrono10ChGeometryE";
pub(super) const KIND: &str = "ChGeometry__Type";
pub(super) const VECTOR: &str = "_version_N6chrono9ChVector3IdEE";

pub(super) fn archive(text: &str) -> Option<Object> {
    if text.len() > 4096 {
        return None;
    }
    let root = Object::parse_archive(text)?;
    (root.only_keys(&["solid"]) && root.object("solid")?.id(GEOMETRY)? == 0).then_some(root)
}

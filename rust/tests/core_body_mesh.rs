//! ChLoadBodyMesh and ChLoadBodyForce as objects: [BodyMeshLoad] and [BodyForceLoad]. Reference:
//! src/tests/rust/core-body-mesh.sh, which writes rust/tests/core-body-mesh.csv (scene, hook, values; listed there).
use chrono_rs::{
    loads::{BodyForceLoad, BodyLoadable, BodyMeshLoad, LoadContainer, LoadCustom, LoadModel},
    math::{Quat, Vec3},
    physics::{Body, System},
};
use std::collections::BTreeMap;

const TABLE: &str = include_str!("core-body-mesh.csv");
// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! One named ChArchiveOutJSON value, stored by value without pointer tracking.

mod frames;
pub use frames::{FrameArchive, FrameGroup};

use super::{body, Object, MAX_BYTES};
use crate::{
    kinematics::MovingFrame,
    math::{Coordsys, Frame, Quat, Vec2, Vec3},
    quaternion_rate::QuaternionRate,
};

const PLANAR: &str = "_version_N6chrono9ChVector2IdEE";
pub(super) const VECTOR: &str = "_version_N6chrono9ChVector3IdEE";
const QUATERNION: &str = "_version_N6chrono12ChQuaternionIdEE";
const COORDS: &str = "_version_N6chrono10ChCoordsysIdEE";
const FRAME: &str = "_version_N6chrono7ChFrameIdEE";
const MOVING: &str = "_version_N6chrono13ChFrameMovingIdEE";

/// ChVector2d, ChVector3d, ChQuaterniond, ChCoordsys, ChFrame or ChFrameMoving in a JSON archive.
/// A standalone quaternion or coordinate system can have arbitrary finite components. A frame
/// has a signed unit rotation. Neither of its derivatives is a rotation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MathValue {
    Vector2(Vec2),
    Vector(Vec3),
    Quaternion(Quat),
    Coordsys(Coordsys),
    Frame(Frame),
    MovingFrame {
        position: Vec3,
        velocity: Vec3,
        acceleration: Vec3,
        rotation: QuaternionRate,
    },
}

impl MathValue {
    /// Convert parent-axis angular rates into quaternion derivatives.
    pub fn from_motion(m: MovingFrame) -> Option<Self> {
        m.is_finite().then_some(())?;
        Some(Self::MovingFrame {
            position: m.frame.position,
            velocity: m.velocity,
            acceleration: m.acceleration,
            rotation: m.quaternion_rate()?,
        })
    }

    /// Return parent-axis motion, retaining the original signed orientation.
    pub fn motion(self) -> Option<MovingFrame> {
        let Self::MovingFrame {
            position,
            velocity,
            acceleration,
            rotation,
        } = self
        else {
            return None;
        };
        let (angular_velocity, angular_acceleration) = rotation.parent();
        Some(MovingFrame {
            frame: Frame {
                position,
                rotation: rotation.rotation(),
            },
            velocity,
            acceleration,
            angular_velocity,
            angular_acceleration,
        })
    }

    fn valid(self) -> bool {
        match self {
            Self::Vector2(v) => v.is_finite(),
            Self::Vector(v) => v.is_finite(),
            Self::Quaternion(q) => q.is_finite(),
            Self::Coordsys(c) => c.position.is_finite() && c.rotation.is_finite(),
            Self::Frame(f) => f.position.is_finite() && (f.rotation.norm() - 1.).abs() <= 1e-10,
            Self::MovingFrame {
                position,
                velocity,
                acceleration,
                ..
            } => position.is_finite() && velocity.is_finite() && acceleration.is_finite(),
        }
    }
}

/// A standalone JSON stream with one named math value. The class versions
/// are those of Chrono's version-zero double types with clustered tags.
/// Shared pointers, unversioned streams and multi-root documents are excluded.
#[derive(Clone, Debug, PartialEq)]
pub struct MathArchive {
    name: String,
    value: MathValue,
}

impl MathArchive {
    /// Names must be nonempty, NUL-free and at most 1024 UTF-8 bytes.
    pub fn new(name: &str, value: MathValue) -> Option<Self> {
        if name.is_empty() || name.len() > 1024 || name.contains('\0') || !value.valid() {
            return None;
        }
        Some(Self {
            name: name.to_owned(),
            value,
        })
    }

    /// Read a single named value, preserving all original quaternion components.
    pub fn parse(text: &str) -> Option<Self> {
        (text.len() <= MAX_BYTES).then_some(())?;
        let root = Object::parse_archive(text)?;
        let mut keys = root.keys();
        let name = keys.next()?;
        if keys.next().is_some() {
            return None;
        }
        let record = root.object(name)?;
        let value = if record.contains(PLANAR) {
            version(record, PLANAR)?;
            record.only_keys(&[PLANAR, "x", "y"]).then_some(())?;
            MathValue::Vector2(Vec2::new(record.number("x")?, record.number("y")?))
        } else if record.contains(VECTOR) {
            version(record, VECTOR)?;
            MathValue::Vector(body::vector(record)?)
        } else if record.contains(QUATERNION) {
            version(record, QUATERNION)?;
            MathValue::Quaternion(body::quaternion(record)?)
        } else if record.contains(COORDS) {
            let (position, rotation) = pose(record)?;
            MathValue::Coordsys(Coordsys::new(position, rotation))
        } else {
            (record.id(FRAME)? == 0).then_some(())?;
            let (position, rotation) = pose(record.object("m_csys")?)?;
            if record.contains(MOVING) {
                if record.id(MOVING)? != 0
                    || !record.only_keys(&[MOVING, FRAME, "m_csys", "m_csys_dt", "m_csys_dtdt"])
                {
                    return None;
                }
                let (velocity, first) = derivative(record.object("m_csys_dt")?)?;
                let (acceleration, second) = derivative(record.object("m_csys_dtdt")?)?;
                MathValue::MovingFrame {
                    position,
                    velocity,
                    acceleration,
                    rotation: QuaternionRate::from_derivatives(rotation, first, second)?,
                }
            } else {
                record.only_keys(&[FRAME, "m_csys"]).then_some(())?;
                MathValue::Frame(Frame { position, rotation })
            }
        };
        Self::new(name, value)
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn value(&self) -> MathValue {
        self.value
    }

    /// Write the class tags where ChArchiveInJSON reads them. Only the
    /// first instance of each class includes its version.
    pub fn to_json(&self) -> Option<String> {
        let mut record = match self.value {
            MathValue::Vector2(v) => {
                let mut record = Object::archive_components([("x", v.x), ("y", v.y)]);
                record.ensure_archive_version(PLANAR)?;
                record
            }
            MathValue::Vector(v) => vector(v, true)?,
            MathValue::Quaternion(q) => quaternion(q, true)?,
            MathValue::Coordsys(c) => coordinates(c.position, c.rotation, true)?,
            MathValue::Frame(f) => {
                Object::archive_record([("m_csys", coordinates(f.position, f.rotation, true)?)])
            }
            MathValue::MovingFrame {
                position,
                velocity,
                acceleration,
                rotation,
            } => {
                let mut record = Object::archive_record([
                    ("m_csys", coordinates(position, rotation.rotation(), true)?),
                    ("m_csys_dt", coordinates(velocity, rotation.dt(), false)?),
                    (
                        "m_csys_dtdt",
                        coordinates(acceleration, rotation.dt2(), false)?,
                    ),
                ]);
                record.ensure_archive_version(MOVING)?;
                record
            }
        };
        if matches!(
            self.value,
            MathValue::Frame(_) | MathValue::MovingFrame { .. }
        ) {
            record.ensure_archive_version(FRAME)?;
        }
        Object::archive_record([(self.name(), record)]).to_archive()
    }
}

// The shared body parser checks all numeric leaves. Here every version
// must also occur exactly once at the first instance of the right type.
fn version(o: &Object, tag: &str) -> Option<()> {
    (o.id(tag)? == 0 && o.keys().all(|k| !k.starts_with("_version_") || k == tag)).then_some(())
}

fn pose(o: &Object) -> Option<(Vec3, Quat)> {
    version(o, COORDS)?;
    version(o.object("pos")?, VECTOR)?;
    version(o.object("rot")?, QUATERNION)?;
    body::coordinates(o)
}

fn derivative(o: &Object) -> Option<(Vec3, Quat)> {
    for value in [o, o.object("pos")?, o.object("rot")?] {
        if value.keys().any(|key| key.starts_with("_version_")) {
            return None;
        }
    }
    body::coordinates(o)
}

pub(super) fn vector(v: Vec3, first: bool) -> Option<Object> {
    let mut o = Object::archive_components([("x", v.x), ("y", v.y), ("z", v.z)]);
    if first {
        o.ensure_archive_version(VECTOR)?;
    }
    Some(o)
}

fn quaternion(q: Quat, first: bool) -> Option<Object> {
    let mut o = Object::archive_components([("e0", q.w), ("e1", q.x), ("e2", q.y), ("e3", q.z)]);
    if first {
        o.ensure_archive_version(QUATERNION)?;
    }
    Some(o)
}

fn coordinates(pos: Vec3, rot: Quat, first: bool) -> Option<Object> {
    let mut o = Object::archive_record([
        ("pos", vector(pos, first)?),
        ("rot", quaternion(rot, first)?),
    ]);
    if first {
        o.ensure_archive_version(COORDS)?;
    }
    Some(o)
}

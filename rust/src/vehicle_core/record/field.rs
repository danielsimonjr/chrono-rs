// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! JSON fields of the part records. Every record type lists its fields once
//! in [record!], which defines the struct, its reader and its writer.
use super::{ShapeKind, MAX_NAME, MAX_PART_ITEMS, UNIT_TOLERANCE};
use crate::{
    json::Value,
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
};

/// A value with a JSON form. A missing key reads as the default.
pub(super) trait Field: Sized {
    fn read(value: Option<&Value>) -> Option<Self>;
    fn write(&self) -> Value;
}

impl Field for f64 {
    fn read(value: Option<&Value>) -> Option<Self> {
        value.map_or(Some(0.), |v| v.as_f64().filter(|x| x.is_finite()))
    }
    fn write(&self) -> Value {
        Value::Float(*self)
    }
}

impl Field for i64 {
    fn read(value: Option<&Value>) -> Option<Self> {
        value.map_or(Some(0), Value::as_i64)
    }
    fn write(&self) -> Value {
        Value::Int(*self)
    }
}

impl Field for u16 {
    fn read(value: Option<&Value>) -> Option<Self> {
        i64::read(value)?.try_into().ok()
    }
    fn write(&self) -> Value {
        Value::Int(i64::from(*self))
    }
}

impl Field for bool {
    fn read(value: Option<&Value>) -> Option<Self> {
        value.map_or(Some(false), Value::as_bool)
    }
    fn write(&self) -> Value {
        Value::Bool(*self)
    }
}

impl Field for String {
    fn read(value: Option<&Value>) -> Option<Self> {
        let text = value.map_or(Some(""), Value::as_str)?;
        (text.len() <= MAX_NAME).then(|| text.to_owned())
    }
    fn write(&self) -> Value {
        Value::Str(self.clone())
    }
}

impl Field for Value {
    fn read(value: Option<&Value>) -> Option<Self> {
        value.cloned()
    }
    fn write(&self) -> Value {
        self.clone()
    }
}

fn numbers<const N: usize>(value: &Value) -> Option<[f64; N]> {
    let items = value.as_array()?;
    let mut out = [0.; N];
    if items.len() != N {
        return None;
    }
    for (x, v) in out.iter_mut().zip(items) {
        *x = f64::read(Some(v))?;
    }
    Some(out)
}

impl Field for Vec3 {
    fn read(value: Option<&Value>) -> Option<Self> {
        value.map_or(Some(Self::ZERO), |v| {
            numbers(v).map(|[x, y, z]| Self::new(x, y, z))
        })
    }
    fn write(&self) -> Value {
        Value::Array([self.x, self.y, self.z].map(Value::Float).to_vec())
    }
}

impl Field for Frame {
    fn read(value: Option<&Value>) -> Option<Self> {
        value.map_or(Some(Self::IDENTITY), |v| {
            let [x, y, z, a, b, c, d] = numbers(v)?;
            let rotation = Quat::new(a, b, c, d);
            // Stored as given: subsystem files round their quaternions.
            let unit = (rotation.norm() - 1.).abs() < UNIT_TOLERANCE;
            unit.then(|| Self {
                position: Vec3::new(x, y, z),
                rotation,
            })
        })
    }
    fn write(&self) -> Value {
        let (p, q) = (self.position, self.rotation);
        Value::Array(
            [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
                .map(Value::Float)
                .to_vec(),
        )
    }
}

impl<T: Field> Field for Vec<T> {
    fn read(value: Option<&Value>) -> Option<Self> {
        let Some(value) = value else {
            return Some(Vec::new());
        };
        let items = value.as_array()?;
        if items.len() > MAX_PART_ITEMS {
            return None;
        }
        items.iter().map(|v| T::read(Some(v))).collect()
    }
    fn write(&self) -> Value {
        Value::Array(self.iter().map(T::write).collect())
    }
}

impl<T: Field> Field for Option<T> {
    fn read(value: Option<&Value>) -> Option<Self> {
        match value {
            None | Some(Value::Null) => Some(None),
            Some(_) => T::read(value).map(Some),
        }
    }
    fn write(&self) -> Value {
        self.as_ref().map_or(Value::Null, T::write)
    }
}

/// The position of a name in a list of enum values.
macro_rules! named {
    ($type:ty { $($variant:ident = $name:literal),* $(,)? }) => {
        impl Field for $type {
            fn read(value: Option<&Value>) -> Option<Self> {
                let Some(value) = value else {
                    return [$(<$type>::$variant),*].into_iter().next();
                };
                match value.as_str()? {
                    $($name => Some(<$type>::$variant),)*
                    _ => None,
                }
            }
            fn write(&self) -> Value {
                Value::Str(match self { $(<$type>::$variant => $name),* }.to_owned())
            }
        }
    };
}
pub(super) use named;

named!(VisualizationType {
    None = "none",
    Primitives = "primitives",
    Mesh = "mesh",
    Collision = "collision",
});

named!(ShapeKind {
    Sphere = "sphere",
    Box = "box",
    Cylinder = "cylinder",
    Trimesh = "trimesh",
    ModelFile = "modelFile",
    Other = "other",
});

/// Define a record struct with public fields and its JSON form. The reader
/// rejects a key that is not a field.
macro_rules! record {
    ($(#[$doc:meta])* $name:ident {
        $($(#[$fdoc:meta])* $field:ident : $type:ty = $key:literal),* $(,)?
    }) => {
        $(#[$doc])*
        #[derive(Clone, Debug, PartialEq)]
        pub struct $name { $($(#[$fdoc])* pub $field: $type),* }
        impl Field for $name {
            fn read(value: Option<&Value>) -> Option<Self> {
                let empty = Value::Object(Vec::new());
                let value = value.unwrap_or(&empty);
                let Value::Object(fields) = value else {
                    return None;
                };
                if fields.iter().any(|(k, _)| ![$($key),*].contains(&k.as_str())) {
                    return None;
                }
                Some(Self { $($field: Field::read(value.get($key))?),* })
            }
            fn write(&self) -> Value {
                Value::object(vec![$(($key, Field::write(&self.$field))),*])
            }
        }
        impl Default for $name {
            fn default() -> Self {
                Self::read(None).expect("every field has a default")
            }
        }
    };
}
pub(super) use record;

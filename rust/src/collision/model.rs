//! `ChCollisionModel` (src/chrono/collision/ChCollisionModel.h): the list of
//! collision shapes of one contactable, each placed by a frame in the model,
//! with the collision family, envelope and safe margin (meters). The
//! collision pass of `physics::System` reads its own `Body` fields; this is
//! the standalone model record.

use super::shape::CollisionShape;
use crate::{
    geometry::Aabb,
    line_path::Piece,
    math::{Frame, Vec3},
    physics::{
        contact_material::{ContactMaterial, ContactMethod},
        Body,
    },
};

/// `ChCollisionShapeInstance`: a shape and its frame in the model.
#[derive(Clone, Debug)]
pub struct CollisionShapeInstance {
    pub shape: CollisionShape,
    pub frame: Frame,
}

/// The suggested envelope and safe margin of new models, in meters. C++
/// keeps one pair for the whole process (`SetDefaultSuggestedEnvelope`,
/// `SetDefaultSuggestedMargin`), which every new `ChSystem` overwrites;
/// here the caller owns the pair.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ModelDefaults {
    envelope: f64,
    margin: f64,
}

impl Default for ModelDefaults {
    /// 0.03 m and 0.01 m.
    fn default() -> Self {
        Self {
            envelope: Body::NSC_ENVELOPE,
            margin: Body::SAFE_MARGIN,
        }
    }
}

impl ModelDefaults {
    /// The pair that a new `ChSystemNSC` or `ChSystemSMC` sets: a smooth
    /// system has no envelope.
    pub fn for_system(method: ContactMethod) -> Self {
        let mut pair = Self::default();
        if method == ContactMethod::Smc {
            pair.envelope = 0.;
        }
        pair
    }

    /// `GetDefaultSuggestedEnvelope`.
    pub fn envelope(&self) -> f64 {
        self.envelope
    }

    /// `GetDefaultSuggestedMargin`.
    pub fn margin(&self) -> f64 {
        self.margin
    }

    /// `SetDefaultSuggestedEnvelope`, for models created later. False,
    /// unchanged, for a value that is negative or beyond single precision.
    pub fn set_envelope(&mut self, envelope: f64) -> bool {
        let ok = envelope >= 0. && (envelope as f32).is_finite();
        if ok {
            self.envelope = envelope;
        }
        ok
    }

    /// `SetDefaultSuggestedMargin`, with the limits of
    /// [`Self::set_envelope`].
    pub fn set_margin(&mut self, margin: f64) -> bool {
        let ok = margin >= 0. && (margin as f32).is_finite();
        if ok {
            self.margin = margin;
        }
        ok
    }

    /// `ChCollisionModel()` with this pair, in single precision.
    pub fn model(&self) -> CollisionModel {
        CollisionModel {
            shapes: Vec::new(),
            envelope: self.envelope as f32,
            safe_margin: self.margin as f32,
            family_group: 1,
            family_mask: 0x7FFF,
            contactable: None,
        }
    }
}

/// `ChCollisionModel`.
#[derive(Clone, Debug)]
pub struct CollisionModel {
    shapes: Vec<CollisionShapeInstance>,
    envelope: f32,
    safe_margin: f32,
    family_group: i16,
    family_mask: i16,
    contactable: Option<usize>,
}

impl Default for CollisionModel {
    /// `ChCollisionModel()`: no shapes, family group 1 (family 0), every
    /// family allowed (mask 0x7FFF) and the suggested envelope and margin.
    fn default() -> Self {
        ModelDefaults::default().model()
    }
}

fn family_bit(family: i32) -> Option<i16> {
    (0..15).contains(&family).then(|| 1 << family)
}

impl CollisionModel {
    /// `ChCollisionModel(other)`: the shapes, envelope, margin and families
    /// of `other`, with no contactable.
    #[must_use]
    pub fn copied(&self) -> Self {
        Self {
            contactable: None,
            ..self.clone()
        }
    }

    /// `Clear`: remove every shape.
    pub fn clear(&mut self) {
        self.shapes.clear();
    }

    /// `AddShape`: place `shape` in the model by `frame`. False, with nothing
    /// added, for a frame that is not finite.
    pub fn add_shape(&mut self, shape: CollisionShape, frame: Frame) -> bool {
        let ok = frame.position.is_finite() && frame.rotation.is_finite();
        if ok {
            self.shapes.push(CollisionShapeInstance { shape, frame });
        }
        ok
    }

    /// `AddCylinder`: a cylinder of `radius` from `p1` to `p2`, placed by the
    /// frame of the segment (`ChLineSegment::GetFrame`). Coincident end
    /// points give a cylinder of height 0 along X, as in C++. False, with
    /// nothing added, for invalid input.
    pub fn add_cylinder(
        &mut self,
        material: Option<ContactMaterial>,
        radius: f64,
        p1: Vec3,
        p2: Vec3,
    ) -> bool {
        let segment = Piece::Segment { start: p1, end: p2 };
        let Some(frame) = segment.segment_frame() else {
            return false;
        };
        let Some(shape) = CollisionShape::cylinder(material, radius, segment.length(false)) else {
            return false;
        };
        self.add_shape(shape, frame)
    }

    /// `AddShapes`: every shape of `model`, placed by `frame * instance frame`.
    /// False, with nothing added, for a frame or a product of frames that is
    /// not finite.
    pub fn add_shapes(&mut self, model: &CollisionModel, frame: Frame) -> bool {
        let finite = |f: &Frame| f.position.is_finite() && f.rotation.is_finite();
        if !finite(&frame) {
            return false;
        }
        let added: Vec<_> = model
            .shapes
            .iter()
            .map(|si| CollisionShapeInstance {
                shape: si.shape.clone(),
                frame: frame * si.frame,
            })
            .collect();
        let ok = added.iter().all(|si| finite(&si.frame));
        if ok {
            self.shapes.extend(added);
        }
        ok
    }

    /// `SetContactable`: the owner, by index in the caller's list.
    pub fn set_contactable(&mut self, contactable: Option<usize>) {
        self.contactable = contactable;
    }

    /// `GetContactable`.
    pub fn contactable(&self) -> Option<usize> {
        self.contactable
    }

    /// `SetFamily`: family in 0..15. False, unchanged, otherwise (C++ asserts).
    pub fn set_family(&mut self, family: i32) -> bool {
        family_bit(family)
            .map(|bit| self.family_group = bit)
            .is_some()
    }

    /// `GetFamily`: the lowest set bit of the family group.
    pub fn family(&self) -> i32 {
        self.family_group.trailing_zeros() as i32
    }

    /// `DisallowCollisionsWith`. False, unchanged, outside 0..15.
    pub fn disallow_collisions_with(&mut self, family: i32) -> bool {
        family_bit(family)
            .map(|bit| self.family_mask &= !bit)
            .is_some()
    }

    /// `AllowCollisionsWith`. False, unchanged, outside 0..15.
    pub fn allow_collisions_with(&mut self, family: i32) -> bool {
        family_bit(family)
            .map(|bit| self.family_mask |= bit)
            .is_some()
    }

    /// `CollidesWith`: whether the mask admits `family`. None outside 0..15.
    pub fn collides_with(&self, family: i32) -> Option<bool> {
        family_bit(family).map(|bit| self.family_mask & bit != 0)
    }

    /// `GetFamilyGroup`.
    pub fn family_group(&self) -> i16 {
        self.family_group
    }

    /// `SetFamilyGroup`: a single positive bit. False, unchanged, otherwise.
    pub fn set_family_group(&mut self, group: i16) -> bool {
        let ok = group > 0 && group & (group - 1) == 0;
        if ok {
            self.family_group = group;
        }
        ok
    }

    /// `GetFamilyMask`.
    pub fn family_mask(&self) -> i16 {
        self.family_mask
    }

    /// `SetFamilyMask`: 0..=0x7FFF. False, unchanged, otherwise.
    pub fn set_family_mask(&mut self, mask: i16) -> bool {
        let ok = mask >= 0;
        if ok {
            self.family_mask = mask;
        }
        ok
    }

    /// `SetSafeMargin`, in single precision as C++ stores it. False,
    /// unchanged, for a negative or non-finite value.
    pub fn set_safe_margin(&mut self, margin: f32) -> bool {
        let ok = margin.is_finite() && margin >= 0.;
        if ok {
            self.safe_margin = margin;
        }
        ok
    }

    /// `GetSafeMargin`.
    pub fn safe_margin(&self) -> f32 {
        self.safe_margin
    }

    /// `SetEnvelope`, in single precision. False, unchanged, for a negative or
    /// non-finite value.
    pub fn set_envelope(&mut self, envelope: f32) -> bool {
        let ok = envelope.is_finite() && envelope >= 0.;
        if ok {
            self.envelope = envelope;
        }
        ok
    }

    /// `GetEnvelope`.
    pub fn envelope(&self) -> f32 {
        self.envelope
    }

    /// `GetBoundingBox(local)`. With `local`, the union of the shape bounds
    /// moved by their frames (`ChAABB::Transform`); otherwise the inverted box
    /// that C++ returns for a model without a back-end.
    pub fn bounding_box(&self, local: bool) -> Aabb {
        if !local {
            return Aabb::default();
        }
        self.shapes.iter().fold(Aabb::default(), |aabb, si| {
            aabb.union(si.shape.bounding_box().transform_as_compiled(si.frame))
        })
    }

    /// `GetNumShapes`.
    pub fn num_shapes(&self) -> usize {
        self.shapes.len()
    }

    /// `GetShapeInstances`.
    pub fn shape_instances(&self) -> &[CollisionShapeInstance] {
        &self.shapes
    }

    /// `GetShapeInstance`. None past the end (C++ does not check).
    pub fn shape_instance(&self, index: usize) -> Option<&CollisionShapeInstance> {
        self.shapes.get(index)
    }

    /// `SetAllShapesMaterial`. False, unchanged, when the first shape has a
    /// material of the other contact method (C++ asserts).
    pub fn set_all_shapes_material(&mut self, material: ContactMaterial) -> bool {
        let first = self.shapes.first().and_then(|si| si.shape.contact_method());
        if first.is_some_and(|m| m != material.method()) {
            return false;
        }
        for si in &mut self.shapes {
            si.shape.set_material(Some(material));
        }
        true
    }
}

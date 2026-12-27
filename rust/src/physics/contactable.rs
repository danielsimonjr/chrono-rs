//! `ChContactable` (src/chrono/physics/ChContactable.h) as `ChBody` implements it: the queries that a contact asks of
//! a rigid body. [System::contactable] gives a [BodyContactable], a view of one body; the proxies of the FEA contact
//! surfaces have the same queries in [crate::fea::contact::Contactable].
//!
//! Lengths are in m, speeds in m/s, forces in N and torques in N m. A position state holds the position and the
//! rotation (w, x, y, z), a speed state the velocity in world axes and the angular velocity in body axes.
//!
//! Documented behaviour is the default. `ChContactable::GetContactPointSpeed(loc_point, state_x, state_w)` is the
//! absolute speed of a point given in the local frame, but `ChBody` (ChBody.cpp:721-730) adds `omega x loc_point` with
//! omega in world axes and the point still in body axes, which is wrong on every turned body.
//! [BodyContactable::with_compiled_quirks] gives that result.
use std::{any::Any, sync::Arc};

use super::{Body, System};
use crate::{
    collision::{CollisionModel, CollisionShape, ShapeGeometry},
    fea::contact::{ContactError, ContactJacobian, ContactableType},
    geometry::archive::{Reader, Writer},
    joints::contact::{angular_row, rotation, torque_row},
    loads::BodyLoadable,
    math::{Frame, Quat, Vec3},
    rotation::raw_quat_matrix,
};

/// The arbitrary data of `ChContactable::SetUserData`, shared by the snapshots of a body.
pub type UserData = Arc<dyn Any + Send + Sync>;

impl Body {
    /// `ChContactable::SetUserData`: attach arbitrary data, or detach it with None. A clone of the body starts
    /// without data, as the copy constructor of `ChBody`, and checkpoints do not hold it.
    pub fn set_user_data(&mut self, data: Option<UserData>) {
        self.user_data = data;
    }

    /// `ChContactable::HasData`.
    pub fn has_data(&self) -> bool {
        self.user_data.is_some()
    }

    /// `ChContactable::GetUserData<T>`: None without data and for data of another type, where the static cast of C++
    /// is undefined.
    pub fn user_data<T: Any + Send + Sync>(&self) -> Option<Arc<T>> {
        self.user_data.clone()?.downcast().ok()
    }

    /// `ChContactable::GetCollisionModel`: a collision model with the shape of the body, centered on the collision
    /// reference frame, with the envelope, margin and family of the body and no material (the surfaces belong to the
    /// body). None for a body without a shape, and for family 15 or a rounding that `ChCollisionModel` refuses.
    pub fn collision_model(&self) -> Option<CollisionModel> {
        if let Some(shapes) = &self.shapes {
            // The filter and the envelope of the body may have changed since.
            let mut model = shapes.model().clone();
            let set = model.set_envelope(self.collision_envelope as f32)
                && model.set_family(i32::from(self.family))
                && model.set_family_mask((self.mask & 0x7fff) as i16);
            return set.then_some(model);
        }
        let shape = if let Some(mesh) = &self.mesh {
            let surface =
                crate::surface::TriangleMesh::new(mesh.vertices().to_vec(), mesh.faces().to_vec())
                    .ok()?;
            CollisionShape::new(
                ShapeGeometry::TriangleMesh {
                    mesh: Some(surface),
                    is_static: false,
                    is_convex: false,
                    radius: self.mesh_sweep_radius,
                },
                None,
            )?
        } else if let Some(cuboid) = self.cuboid {
            CollisionShape::cuboid(None, cuboid.lengths())?
        } else if let Some(capsule) = self.capsule {
            CollisionShape::capsule(None, capsule.radius(), capsule.height())?
        } else if let Some(cylinder) = self.cylinder {
            CollisionShape::cylinder(None, cylinder.radius(), cylinder.height())?
        } else if self.radius > 0. {
            CollisionShape::sphere(None, self.radius)?
        } else {
            return None;
        };
        let margin = if self.cuboid.is_some() {
            self.mesh_box_margin
        } else if self.cylinder.is_some() {
            self.mesh_cylinder_margin
        } else {
            Self::SAFE_MARGIN
        };
        let mut model = CollisionModel::default();
        let set = model.add_shape(shape, Frame::IDENTITY)
            && model.set_envelope(self.collision_envelope as f32)
            && model.set_safe_margin(margin as f32)
            && model.set_family(i32::from(self.family))
            && model.set_family_mask((self.mask & 0x7fff) as i16);
        set.then_some(model)
    }
}

const CONTACTABLE: &str = "N6chrono13ChContactableE";

impl Body {
    /// `ChContactable::ArchiveOut` as the ChArchiveOutJSON document `{"contactable": {...}}`: the class version alone.
    /// The user data cannot be archived (ChContactable.cpp:36-42), and the archive of `ChBody` holds the collision model.
    pub fn contactable_to_archive(&self) -> Option<String> {
        Writer::document("contactable", |w| {
            w.version(CONTACTABLE, 0);
            Some(())
        })
    }

    /// `ChContactable::ArchiveIn`: accept what [Self::contactable_to_archive] or C++ wrote. The body and its user data
    /// keep their values, as in C++; false for any other document.
    pub fn contactable_from_archive(&mut self, text: &str) -> bool {
        Reader::document(text, |r, n| r.version(n, CONTACTABLE, 0)).is_some()
    }
}

impl System {
    /// The body `index` as a `ChContactable`, or None for an unknown or removed body or one whose state is not
    /// finite.
    pub fn contactable(&self, index: usize) -> Option<BodyContactable<'_>> {
        let body = self.bodies().get(index).filter(|b| !b.is_removed())?;
        let offset_w = body.is_active().then(|| {
            6 * self.bodies()[..index]
                .iter()
                .filter(|b| b.is_active())
                .count()
        });
        Some(BodyContactable {
            body,
            index,
            offset_w,
            loadable: BodyLoadable::from_body(body, offset_w.unwrap_or(0))?,
            compiled_quirks: false,
        })
    }
}

/// A borrowed view of one body of a [System] with the queries of `ChContactable`.
#[derive(Clone, Copy, Debug)]
pub struct BodyContactable<'a> {
    body: &'a Body,
    index: usize,
    offset_w: Option<usize>,
    loadable: BodyLoadable,
    compiled_quirks: bool,
}

fn check(v: &[f64], n: usize) -> Result<(), ContactError> {
    if v.len() != n {
        Err(ContactError::Length)
    } else if v.iter().any(|x| !x.is_finite()) {
        Err(ContactError::NonFinite)
    } else {
        Ok(())
    }
}

/// `v` when every value is finite: large finite inputs can overflow.
fn checked<const N: usize>(v: [f64; N]) -> Result<[f64; N], ContactError> {
    v.iter()
        .all(|x| x.is_finite())
        .then_some(v)
        .ok_or(ContactError::NonFinite)
}

fn checked_vector(v: Vec3) -> Result<Vec3, ContactError> {
    finite(&[v]).map(|()| v)
}

fn finite(vectors: &[Vec3]) -> Result<(), ContactError> {
    vectors
        .iter()
        .all(|v| v.is_finite())
        .then_some(())
        .ok_or(ContactError::NonFinite)
}

/// The position and the rotation matrix of a state, the polynomial of ChMatrix33 on the raw quaternion as in C++.
fn pose(x: &[f64]) -> (Vec3, [[f64; 3]; 3]) {
    let q = Quat::new(x[3], x[4], x[5], x[6]);
    (Vec3::new(x[0], x[1], x[2]), raw_quat_matrix(q))
}

fn to_parent(m: &[[f64; 3]; 3], v: Vec3) -> Vec3 {
    let [x, y, z] = m.map(|r| r[0] * v.x + r[1] * v.y + r[2] * v.z);
    Vec3::new(x, y, z)
}

fn to_local(m: &[[f64; 3]; 3], v: Vec3) -> Vec3 {
    let [x, y, z] = std::array::from_fn(|i| m[0][i] * v.x + m[1][i] * v.y + m[2][i] * v.z);
    Vec3::new(x, y, z)
}

/// The generalized force of `f` and `t` (world axes) at the world point `point`: the force, and the moment about the
/// center in body axes.
fn generalized(x: &[f64], f: Vec3, t: Vec3, point: Vec3) -> Result<[f64; 6], ContactError> {
    let (p, m) = pose(x);
    let mut torque = to_local(&m, point - p).cross(to_local(&m, f));
    if t != Vec3::ZERO {
        torque += to_local(&m, t);
    }
    checked([f.x, f.y, f.z, torque.x, torque.y, torque.z])
}

impl BodyContactable<'_> {
    /// With `true`, [Self::contact_point_speed] leaves the arm in body axes as the compiled `ChBody` does.
    #[must_use]
    pub fn with_compiled_quirks(self, on: bool) -> Self {
        Self {
            compiled_quirks: on,
            ..self
        }
    }

    /// `GetContactableType`: one variable with 6 DOFs.
    pub fn contactable_type(&self) -> ContactableType {
        ContactableType::One6
    }

    /// `IsContactActive`: the body is neither fixed nor asleep.
    pub fn is_contact_active(&self) -> bool {
        self.body.is_active()
    }

    /// `GetContactableNumCoordsPosLevel`: 7.
    pub fn num_coords_pos(&self) -> usize {
        self.loadable.loadable_num_coords_pos_level()
    }

    /// `GetContactableNumCoordsVelLevel`: 6.
    pub fn num_coords_vel(&self) -> usize {
        self.loadable.loadable_num_coords_vel_level()
    }

    /// `ContactableGetStateBlockPosLevel`.
    pub fn state_block_pos(&self) -> [f64; 7] {
        self.loadable.loadable_state_block_x()
    }

    /// `ContactableGetStateBlockVelLevel`.
    pub fn state_block_vel(&self) -> [f64; 6] {
        self.loadable.loadable_state_block_w()
    }

    /// `ContactableIncrementState`: `x` advanced by the speed increment `dw`.
    pub fn increment_state(&self, x: &[f64], dw: &[f64]) -> Result<[f64; 7], ContactError> {
        check(x, 7)?;
        check(dw, 6)?;
        checked(self.loadable.loadable_state_increment(x, dw))
    }

    /// `GetContactPoint`: the local point `loc_point` in world axes, for the position state `x`.
    pub fn contact_point(&self, loc_point: Vec3, x: &[f64]) -> Result<Vec3, ContactError> {
        check(x, 7)?;
        finite(&[loc_point])?;
        let (p, m) = pose(x);
        checked_vector(p + to_parent(&m, loc_point))
    }

    /// `GetContactPointSpeed(loc_point, state_x, state_w)`: the world speed of the local point `loc_point` for the
    /// states `x` and `w`.
    pub fn contact_point_speed(
        &self,
        loc_point: Vec3,
        x: &[f64],
        w: &[f64],
    ) -> Result<Vec3, ContactError> {
        check(x, 7)?;
        check(w, 6)?;
        finite(&[loc_point])?;
        let (_, m) = pose(x);
        let omega = to_parent(&m, Vec3::new(w[3], w[4], w[5]));
        let arm = if self.compiled_quirks {
            loc_point
        } else {
            to_parent(&m, loc_point)
        };
        checked_vector(Vec3::new(w[0], w[1], w[2]) + omega.cross(arm))
    }

    /// `GetContactPointSpeed(abs_point)`: the speed of the world point `abs_point` if attached to the body. A fixed
    /// body gives its stored speed, as a conveyor does.
    pub fn contact_point_speed_abs(&self, abs_point: Vec3) -> Result<Vec3, ContactError> {
        finite(&[abs_point])?;
        let b = self.body;
        checked_vector(b.velocity + b.angular_velocity.cross(abs_point - b.position))
    }

    /// `GetCollisionModelFrame`: the collision reference frame in world axes.
    pub fn collision_model_frame(&self) -> Frame {
        self.body.collision_frame()
    }

    /// `GetCollisionModel` with this body as its contactable, see [Body::collision_model].
    pub fn collision_model(&self) -> Option<CollisionModel> {
        let mut model = self.body.collision_model()?;
        model.set_contactable(Some(self.index));
        Some(model)
    }

    /// The frame in which [Self::contact_point] takes its local point: the center of mass and the body axes.
    pub(super) fn center_of_mass_frame(&self) -> Frame {
        let [x, y, z, e0, e1, e2, e3] = self.state_block_pos();
        Frame {
            position: Vec3::new(x, y, z),
            rotation: Quat::new(e0, e1, e2, e3),
        }
    }

    /// The offset of the body in the speeds of the active bodies; None for an inactive body.
    pub(super) fn offset_w(&self) -> Option<usize> {
        self.offset_w
    }

    /// `ContactForceLoadResidual_F`: add the force `f` and the torque `t` (world axes) at the world point
    /// `abs_point` to the system residual `r` at the speed offset of the body. A body that is not active has no
    /// offset and gives [ContactError::Index], as does a residual that is too short; `r` is then unchanged.
    pub fn load_residual_f(
        &self,
        f: Vec3,
        t: Vec3,
        abs_point: Vec3,
        r: &mut [f64],
    ) -> Result<(), ContactError> {
        finite(&[f, t, abs_point])?;
        let block = self
            .offset_w
            .and_then(|o| r.get_mut(o..o + 6))
            .ok_or(ContactError::Index)?;
        let q = generalized(&self.state_block_pos(), f, t, abs_point)?;
        let sum = checked(std::array::from_fn::<_, 6, _>(|i| block[i] + q[i]))?;
        block.copy_from_slice(&sum);
        Ok(())
    }

    /// `ContactComputeQ`: write the generalized force of `f` and `t` (world axes) at the world point `point`, for the
    /// position state `x`, into `q` from `offset`.
    pub fn compute_q(
        &self,
        f: Vec3,
        t: Vec3,
        point: Vec3,
        x: &[f64],
        q: &mut [f64],
        offset: usize,
    ) -> Result<(), ContactError> {
        check(x, 7)?;
        finite(&[f, t, point])?;
        let block = offset
            .checked_add(6)
            .and_then(|end| q.get_mut(offset..end))
            .ok_or(ContactError::Index)?;
        block.copy_from_slice(&generalized(x, f, t, point)?);
        Ok(())
    }

    /// `GetContactableMass` in kg: the mass of the body, also of a fixed one.
    pub fn contactable_mass(&self) -> f64 {
        self.body.mass()
    }

    /// `GetPhysicsItem`: the index of the body in its system.
    pub fn physics_item(&self) -> usize {
        self.index
    }

    /// `ComputeJacobianForContactPart`: the rows of the contact axes `contact_plane` (normal, U and V) at the world
    /// point `abs_point` over the 6 speed coordinates, negated for the first object of a contact (`second` false).
    /// The rows of the solver use the same functions.
    pub fn jacobian_for_contact_part(
        &self,
        abs_point: Vec3,
        contact_plane: [Vec3; 3],
        second: bool,
    ) -> Result<ContactJacobian, ContactError> {
        finite(&[abs_point])?;
        finite(&contact_plane)?;
        let q = rotation(self.body).conjugate();
        let arm = abs_point - self.body.position;
        rows(contact_plane, second, |n| (n, angular_row(q, arm, n, true)))
    }

    /// `ComputeJacobianForRollingContactPart`: as [Self::jacobian_for_contact_part] for the relative angular speed,
    /// which has no part in the linear speeds. The point has no effect, as in C++.
    pub fn jacobian_for_rolling_contact_part(
        &self,
        contact_plane: [Vec3; 3],
        second: bool,
    ) -> Result<ContactJacobian, ContactError> {
        finite(&contact_plane)?;
        let q = rotation(self.body).conjugate();
        rows(contact_plane, second, |n| (Vec3::ZERO, torque_row(q, n)))
    }
}

fn rows(
    plane: [Vec3; 3],
    second: bool,
    row: impl Fn(Vec3) -> (Vec3, Vec3),
) -> Result<ContactJacobian, ContactError> {
    let rows = plane.map(|axis| {
        let (a, b) = row(if second { axis } else { -axis });
        [a.x, a.y, a.z, b.x, b.y, b.z]
    });
    check(rows.as_flattened(), 18)?;
    let [n, u, v] = rows.map(|r| r.to_vec());
    Ok(ContactJacobian { n, u, v })
}

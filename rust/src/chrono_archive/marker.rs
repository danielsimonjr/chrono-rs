//! ChMarker function-driven frames attached to a body's COM.
use super::{
    auxref::CachedAcceleration,
    body::{coordinates, save_coordinates},
    check_item, fields, frame, vector, Body, Frame, Functions, Object, Quat, Vec3,
};
use crate::{kinematics::MovingFrame, quaternion_rate::QuaternionRate};

#[derive(Clone, Copy, Debug)]
pub(super) struct Marker {
    pub(super) id: u32,
    pub(super) body: usize,
    functions: [u32; 4],
    rest: Frame,
    axis: Vec3,
    pub(super) local: MovingFrame,
    pub(super) world: MovingFrame,
}

impl Marker {
    pub(super) fn read(
        o: &Object,
        owner: &Object,
        body: usize,
        state: &Body,
        time: f64,
        laws: &mut Functions,
    ) -> Option<Self> {
        check_item(o, time)?;
        let parent = o.object("m_body")?;
        if o.string("_type")? != "ChMarker"
            || o.string("m_motion_type")? != "FUNCTIONS"
            || parent.id("_reference_ID")? != owner.id("_object_ID")?
            || parent.string("_type")? != owner.string("_type")?
            || !fields(
                o,
                &[
                    "_type",
                    "_object_ID",
                    "m_name",
                    "m_tag",
                    "ChTime",
                    "visual_model",
                    "cameras",
                    "m_csys",
                    "m_csys_dt",
                    "m_csys_dtdt",
                    "m_motion_type",
                    "m_motion_X",
                    "m_motion_Y",
                    "m_motion_Z",
                    "m_motion_ang",
                    "m_motion_axis",
                    "m_body",
                ],
            )
        {
            return None;
        }
        let axis = vector(o.object("m_motion_axis")?)?;
        if (axis.norm() - 1.).abs() > 1e-12 {
            return None;
        }
        let pose = frame(o.object("m_csys")?)?;
        let (velocity, rate) = coordinates(o.object("m_csys_dt")?)?;
        let (acceleration, second) = coordinates(o.object("m_csys_dtdt")?)?;
        let (angular_velocity, angular_acceleration) =
            QuaternionRate::from_derivatives(pose.rotation, rate, second)?.parent();
        let local = MovingFrame {
            frame: pose,
            velocity,
            angular_velocity,
            acceleration,
            angular_acceleration,
        };
        let world = state.moving_frame().to_world(local);
        let mut functions = [0; 4];
        for (id, key) in
            functions
                .iter_mut()
                .zip(["m_motion_X", "m_motion_Y", "m_motion_Z", "m_motion_ang"])
        {
            let node = o.object(key)?;
            // Stick to laws with direct analytic derivatives. Operators can
            // require a separate, unbounded stencil for each marker.
            if node.string("_type")? == "ChFunctionOperator" {
                return None;
            }
            *id = laws.read(node)?;
        }
        // ChMarker::ArchiveIn reconstructs its omitted rest frame through
        // ImposeAbsoluteTransform. Its inverse motion multiplies on the right,
        // even though UpdateTime applies the forward rotation on the left.
        let [x, y, z, a] = functions.map(|id| laws.sample(id, time));
        let rest = Frame::new(
            pose.position - Vec3::new(x?[0], y?[0], z?[0]),
            pose.rotation * Quat::from_axis_angle(axis, -a?[0]),
        );
        if !world.is_finite() || !rest.position.is_finite() {
            return None;
        }
        Some(Self {
            id: o.id("_object_ID")?,
            body,
            functions,
            rest,
            axis,
            local,
            world,
        })
    }

    // A marker-based hinge may only reuse a fixed transform when the
    // functions are identically zero, not just stationary at load time.
    pub(super) fn fixed_to_body(&self, functions: &Functions) -> bool {
        self.functions
            .iter()
            .all(|id| functions.constant(*id) == Some(0.))
            && self.local.velocity == Vec3::ZERO
            && self.local.angular_velocity == Vec3::ZERO
            && self.local.acceleration == Vec3::ZERO
            && self.local.angular_acceleration == Vec3::ZERO
    }

    pub(super) fn advance(
        &self,
        old: &Body,
        new: &Body,
        laws: &Functions,
        time: f64,
    ) -> Option<Self> {
        let [x, y, z, a] = self.functions.map(|id| laws.sample(id, time));
        let (x, y, z, a) = (x?, y?, z?, a?);
        let rotation = if a[..3] == [0.; 3] {
            self.local.frame.rotation
        } else {
            Quat::from_axis_angle(self.axis, a[0]) * self.rest.rotation
        };
        let local = MovingFrame {
            frame: Frame::new(self.rest.position + Vec3::new(x[0], y[0], z[0]), rotation),
            velocity: Vec3::new(x[1], y[1], z[1]),
            acceleration: Vec3::new(x[2], y[2], z[2]),
            angular_velocity: self.axis * a[1],
            angular_acceleration: self.axis * a[2],
        };
        let world = CachedAcceleration::scatter(old, new, local)?;
        Some(Self {
            local,
            world,
            ..*self
        })
    }

    pub(super) fn save(&self, o: &mut Object, time: f64) -> Option<()> {
        if o.id("_object_ID")? != self.id {
            return None;
        }
        let local = self.local;
        let rate = local.quaternion_rate()?;
        o.set_number("ChTime", time)?;
        save_coordinates(
            o.object_mut("m_csys")?,
            local.frame.position,
            local.frame.rotation,
        )?;
        save_coordinates(o.object_mut("m_csys_dt")?, local.velocity, rate.dt())?;
        save_coordinates(o.object_mut("m_csys_dtdt")?, local.acceleration, rate.dt2())
    }
}

//! ChMarker function-driven frames attached to a body's COM, moved by [crate::physics::MarkerMotion], the
//! implementation the markers of a [crate::physics::System] use.
use super::{
    body::{coordinates, save_coordinates},
    check_item, fields, frame, vector, Body, Functions, Object, Vec3,
};
use crate::{kinematics::MovingFrame, physics::MarkerMotion, quaternion_rate::QuaternionRate};

#[derive(Clone, Copy, Debug)]
pub(super) struct Marker {
    pub(super) id: u32,
    pub(super) body: usize,
    functions: [u32; 4],
    motion: MarkerMotion,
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
        let motion = MarkerMotion::imposed(axis, pose, [x?[0], y?[0], z?[0], a?[0]]);
        if !world.is_finite() || !motion.rest.position.is_finite() {
            return None;
        }
        Some(Self {
            id: o.id("_object_ID")?,
            body,
            functions,
            motion,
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
        let local = self
            .motion
            .local_frame(self.local.frame.rotation, [x?, y?, z?, a?]);
        let world = crate::physics::stale_world(old, new, local)?;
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

use super::{Kind, Result, Robot};

impl Robot {
    pub(super) fn validate_rates(&self, values: &[f64]) -> Result<()> {
        if values.len() != self.joints.len() {
            return Err("expected one value per joint".into());
        }
        for (joint, &value) in self.joints.iter().zip(values) {
            if !value.is_finite() || (joint.kind == Kind::Fixed && value != 0.0) {
                return Err(format!("invalid joint value for {}", joint.name));
            }
        }
        Ok(())
    }

    /// Generalized forces from URDF viscous damping and sliding friction.
    /// At zero speed the contribution is zero (no static friction model).
    /// Add to actuator effort before calling [Self::accelerations].
    pub fn passive_effort(&self, qd: &[f64]) -> Result<Vec<f64>> {
        self.validate_rates(qd)?;
        self.joints
            .iter()
            .zip(qd)
            .map(|(joint, &speed)| {
                if speed == 0.0 {
                    return Ok(0.0);
                }
                let load = -joint.damping * speed - joint.friction * speed.signum();
                if !load.is_finite() {
                    return Err(format!("non-finite passive effort for {}", joint.name));
                }
                Ok(load)
            })
            .collect()
    }
}

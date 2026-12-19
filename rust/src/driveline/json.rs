//! Chrono's ShaftsDriveline2WD and ShaftsDriveline4WD configuration files.
use super::{Parameters, ShaftDriveline, WHEELED};
use crate::{coupled::Couplings, physics::System, shaft::checkpoint::Train, vehicle_json::Object};

/// Validated parameters for a two- or four-wheel shaft assembly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShaftSpec {
    wheels: usize,
    parameters: Parameters,
}

impl ShaftSpec {
    /// Read a complete Chrono shaft driveline description. Directions are
    /// chassis-local. Positive gear ratios acquire the axle sign on import.
    pub fn from_json(text: &str) -> Option<Self> {
        let root = Object::parse_nested(text)?;
        let wheels = match root.part()? {
            ("Driveline", "ShaftsDriveline2WD") => 2,
            ("Driveline", "ShaftsDriveline4WD") => 4,
            _ => return None,
        };
        let axes = root.object("Shaft Direction")?;
        let inertia = root.object("Shaft Inertia")?;
        let gear = root.object("Gear Ratio")?;
        let axis = |name: &str| {
            let v = axes.vector(name)?;
            (v.norm() >= f64::MIN_POSITIVE).then(|| v.normalized())
        };
        let positive = |object: &Object, name: &str| {
            let value = object.number(name)?;
            (value > 0.).then_some(value)
        };
        let limit = |name: &str| {
            let value = root.number_or(name, 100.)?;
            (value >= 0.).then_some(value)
        };
        let mut parameters = Parameters {
            motor_axis: axis("Motor Block")?,
            axle_axis: axis("Axle")?,
            shaft_inertia: positive(inertia, "Driveshaft")?,
            axle_limit: limit("Axle Differential Locking Limit")?,
            ..WHEELED
        };
        if wheels == 2 {
            parameters.box_inertias[0] = positive(inertia, "Differential Box")?;
            parameters.ratios[0] = -positive(gear, "Conical Gear")?;
        } else {
            // Chrono reads the center box parameter but attaches the center
            // differential directly to the driveshaft. Do not count it twice.
            positive(inertia, "Central Differential Box")?;
            parameters.center_limit = limit("Central Differential Locking Limit")?;
            for (i, end) in ["Front", "Rear"].into_iter().enumerate() {
                parameters.branch_inertias[i] = positive(inertia, &format!("{end} Driveshaft"))?;
                parameters.box_inertias[i] = positive(inertia, &format!("{end} Differential Box"))?;
                parameters.ratios[i] = -positive(gear, &format!("{end} Conical Gear"))?;
            }
        }
        Some(Self { wheels, parameters })
    }

    /// Convert reaction axes from vehicle coordinates to principal body axes.
    pub(crate) fn in_chassis_frame(mut self, rotation: crate::math::Quat) -> Self {
        self.parameters.motor_axis = rotation.rotate(self.parameters.motor_axis);
        self.parameters.axle_axis = rotation.rotate(self.parameters.axle_axis);
        self
    }

    /// Number of driven wheels required by this driveline.
    pub fn wheel_count(&self) -> usize {
        self.wheels
    }

    /// Attach existing axle shafts in left/right pairs from front to back.
    pub fn install(
        &self,
        world: &System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        axles: &[usize],
    ) -> Option<ShaftDriveline> {
        if axles.len() != self.wheels {
            return None;
        }
        ShaftDriveline::assemble(world, train, couplings, chassis, axles, self.parameters)
    }
}

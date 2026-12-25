//! Chrono's ShaftsDriveline2WD and ShaftsDriveline4WD configuration files, and the port templates
//! ShaftsDriveline6WD and ShaftsDriveline8WD for ChShaftsDriveline6WD and 8WD, which have no C++ reader.
use super::{Parameters, ShaftDriveline, WHEELED};
use crate::{coupled::Couplings, physics::System, shaft::checkpoint::Train, vehicle_json::Object};

/// Validated parameters for a shaft assembly of two to eight wheels.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShaftSpec {
    wheels: usize,
    parameters: Parameters,
    central_box: Option<f64>,
}

impl ShaftSpec {
    /// Read a complete Chrono shaft driveline description. Directions are
    /// chassis-local. Positive gear ratios acquire the axle sign on import.
    ///
    /// ShaftsDriveline6WD takes the keys of ShaftsDriveline4WD: the front
    /// ones describe the hang-on axle, the rear ones both rear axles, and the
    /// central limit holds for the hang-on and the central clutch.
    /// ShaftsDriveline8WD has equal axles: Shaft Inertia holds Driveshaft,
    /// Group Differential Input Shaft, Axle Differential Input Shaft and Axle
    /// Differential Box, Gear Ratio holds Axle Conical Gear, and Group
    /// Differential Locking Limit joins the axle and central limits.
    pub fn from_json(text: &str) -> Option<Self> {
        let root = Object::parse_nested(text)?;
        let wheels = match root.part()? {
            ("Driveline", "ShaftsDriveline2WD") => 2,
            ("Driveline", "ShaftsDriveline4WD") => 4,
            ("Driveline", "ShaftsDriveline6WD") => 6,
            ("Driveline", "ShaftsDriveline8WD") => 8,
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
        let mut central_box = None;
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
        } else if wheels == 8 {
            parameters.center_limit = limit("Central Differential Locking Limit")?;
            parameters.group_limit = limit("Group Differential Locking Limit")?;
            parameters.group_inertia = positive(inertia, "Group Differential Input Shaft")?;
            parameters.branch_inertias = [positive(inertia, "Axle Differential Input Shaft")?; 4];
            parameters.box_inertias = [positive(inertia, "Axle Differential Box")?; 4];
            parameters.ratios = [-positive(gear, "Axle Conical Gear")?; 4];
        } else {
            // Chrono reads the center box parameter but attaches the center
            // differential directly to the driveshaft. Do not count it twice.
            central_box = Some(positive(inertia, "Central Differential Box")?);
            parameters.center_limit = limit("Central Differential Locking Limit")?;
            for (i, end) in ["Front", "Rear"].into_iter().enumerate() {
                parameters.branch_inertias[i] = positive(inertia, &format!("{end} Driveshaft"))?;
                parameters.box_inertias[i] = positive(inertia, &format!("{end} Differential Box"))?;
                parameters.ratios[i] = -positive(gear, &format!("{end} Conical Gear"))?;
            }
            // The third axle of the 6WD driveline repeats the second.
            parameters.branch_inertias[2] = parameters.branch_inertias[1];
            parameters.box_inertias[2] = parameters.box_inertias[1];
            parameters.ratios[2] = parameters.ratios[1];
        }
        Some(Self {
            wheels,
            parameters,
            central_box,
        })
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

    /// `GetCentralDifferentialBoxInertia` of a 4WD or 6WD driveline, in kg·m². No shaft of the assembly has this
    /// inertia (see [Self::from_json]).
    pub fn central_box_inertia(&self) -> Option<f64> {
        self.central_box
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

//! Shaft-driven vehicles with repeated or independently steered axles.
use super::{
    AntirollBar, Axle, AxleSpec, BrakePart, Chassis, ChassisSpec, Couplings, FialaTire, Frame,
    MountedWheels, Quat, ShaftDriveline, ShaftSpec, Steering, SteeringSpec, System, Train,
    WheelBrake,
};

/// One rigid chassis, two to four axles and a 2WD or 4WD shaft driveline.
/// Axle indices follow the manifest from front to back.
#[derive(Clone, Debug)]
pub struct MultiAxleSpec {
    pub chassis: ChassisSpec,
    /// Each entry installs a separate actuator at its own chassis-relative mount.
    pub steering: Vec<(SteeringSpec, Frame)>,
    /// Each axle can use a steering subsystem by index or attach to the chassis.
    pub steering_indices: Vec<Option<usize>>,
    pub axles: Vec<AxleSpec<BrakePart>>,
    pub line: ShaftSpec,
    /// One or two distinct axle indices in increasing order.
    pub driven: Vec<usize>,
    /// A single tire model applied to all rims. None means bare rims.
    pub tire: Option<FialaTire>,
    /// Declared wheelbase or first-to-last suspension spacing in metres.
    pub wheelbase: f64,
}

/// Installed component IDs for a [MultiAxleSpec]. The wheels and brakes
/// contain one left/right pair per axle. Retain the IDs with a checkpoint.
#[derive(Clone, Debug, PartialEq)]
pub struct MultiAxleVehicle {
    pub chassis: Chassis,
    pub steering: Vec<Steering>,
    pub steering_indices: Vec<Option<usize>>,
    pub axles: Vec<Axle>,
    pub wheels: Vec<usize>,
    pub outer_wheels: Vec<Option<[usize; 2]>>,
    pub brakes: Vec<WheelBrake>,
    pub bars: Vec<Option<AntirollBar>>,
    pub line: ShaftDriveline,
    pub driven: Vec<usize>,
    pub wheelbase: f64,
}

impl MultiAxleSpec {
    pub(super) fn valid_layout(&self) -> bool {
        let n = self.axles.len();
        let m = self.steering.len();
        (2..=4).contains(&n)
            && (1..=n).contains(&m)
            && self.chassis.driver.is_some()
            && self.wheelbase.is_finite()
            && self.wheelbase > 0.
            && self
                .axles
                .windows(2)
                .all(|p| p[0].location.x > p[1].location.x)
            && self.steering_indices.len() == n
            && self.steering_indices.iter().flatten().all(|&i| i < m)
            && (0..m).all(|i| self.steering_indices.contains(&Some(i)))
            && self.driven.len() * 2 == self.line.wheel_count()
            && self.driven.iter().all(|&i| i < n)
            && self.driven.windows(2).all(|p| p[0] < p[1])
    }

    /// Set forward speed in m/s and supply left and right spindle speeds in
    /// rad/s for every axle. An invalid part leaves all three systems intact.
    pub fn install(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        frame: Frame,
        speed: f64,
        spin: &[f64],
    ) -> Option<MultiAxleVehicle> {
        let n = self.axles.len();
        if !self.valid_layout() || spin.len() != 2 * n || !spin.iter().all(|v| v.is_finite()) {
            return None;
        }
        let mut scene = world.clone();
        let mut shafts = train.clone();
        let mut links = couplings.clone();
        let chassis = self.chassis.install(&mut scene, frame, speed, false)?;
        if chassis.reference.rotation != Quat::IDENTITY {
            return None;
        }
        let steering = self
            .steering
            .iter()
            .map(|(part, mount)| part.install_link(&mut scene, chassis, *mount))
            .collect::<Option<Vec<_>>>()?;
        let mut axles = Vec::with_capacity(n);
        for (i, parts) in self.axles.iter().enumerate() {
            let link = self.steering_indices[i].map(|j| steering[j].link());
            axles.push(parts.install_suspension(
                &mut scene,
                &mut shafts,
                &mut links,
                chassis,
                [spin[2 * i], spin[2 * i + 1]],
                link,
            )?);
        }
        let inputs = self
            .driven
            .iter()
            .flat_map(|&i| axles[i].shafts())
            .collect::<Vec<_>>();
        let line = self
            .line
            .install(&scene, &mut shafts, &mut links, chassis.body, &inputs)?;
        let mut brakes = Vec::with_capacity(2 * n);
        for (parts, axle) in self.axles.iter().zip(&axles) {
            brakes.extend(parts.install_brake_pair(
                &mut scene,
                &mut shafts,
                &mut links,
                chassis.body,
                axle,
            )?);
        }
        let mut wheels = Vec::with_capacity(2 * n);
        let mut outer_wheels = Vec::with_capacity(n);
        let mut bars = Vec::with_capacity(n);
        for (parts, axle) in self.axles.iter().zip(&axles) {
            let MountedWheels { bar, inner, outer } =
                parts.install_wheels(&mut scene, chassis, axle, self.tire.as_ref())?;
            bars.push(bar);
            wheels.extend(inner);
            outer_wheels.push(outer);
        }
        *world = scene;
        *train = shafts;
        *couplings = links;
        Some(MultiAxleVehicle {
            chassis,
            steering,
            steering_indices: self.steering_indices.clone(),
            axles,
            wheels,
            outer_wheels,
            brakes,
            bars,
            line,
            driven: self.driven.clone(),
            wheelbase: self.wheelbase,
        })
    }
}

#[cfg(test)]
mod tests;

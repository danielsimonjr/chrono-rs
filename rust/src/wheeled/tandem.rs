//! Vehicles with repeated or independently steered axles.
use super::{
    AntirollBar, Axle, AxleSpec, BrakePart, Chassis, ChassisSpec, Couplings, FialaTire, Frame,
    MountedWheels, Quat, ShaftDriveline, ShaftSpec, Steering, SteeringSpec, System, Train,
    WheelBrake, XwdDrive,
};
use crate::driveline::{SimpleDriveline, SimpleLine};

/// Two to four axles and a 2WD or 4WD shaft driveline.
pub type MultiAxleSpec = MultiAxleDefinition<ShaftSpec>;
/// A SimpleDrivelineXWD with an equal torque share per driven axle.
/// The line parameter is the maximum differential bias, at least 1.
pub type XwdVehicleSpec = MultiAxleDefinition<f64>;
/// Installed vehicle with a shaft driveline.
pub type MultiAxleVehicle = MultiAxleAssembly<ShaftDriveline>;
/// Installed vehicle with an analytical driveline. Apply the input torque
/// with [XwdDrive::apply] using the returned line.
pub type XwdVehicle = MultiAxleAssembly<XwdDrive>;

/// One rigid chassis with axle indices running from front to back.
#[derive(Clone, Debug)]
pub struct MultiAxleDefinition<D> {
    pub chassis: ChassisSpec,
    /// Each entry installs a separate actuator at its own chassis-relative mount.
    pub steering: Vec<(SteeringSpec, Frame)>,
    /// Each axle can use a steering subsystem by index or attach to the chassis.
    pub steering_indices: Vec<Option<usize>>,
    pub axles: Vec<AxleSpec<BrakePart>>,
    pub line: D,
    /// Driven axle indices from front to back. An index twice puts two differentials on one axle, as the vehicle
    /// classes that pass [1, 1] to `ChShaftsDriveline4WD::Initialize` do; the reader of a file refuses it.
    pub driven: Vec<usize>,
    /// A single tire model applied to all rims. None means bare rims.
    pub tire: Option<FialaTire>,
    /// Declared wheelbase or first-to-last suspension spacing in metres.
    pub wheelbase: f64,
    /// `Minimum Turning Radius` in metres, 20 when the file has none
    /// (`ChWheeledVehicle::GetMinTurningRadius`). Any number is kept.
    pub turning_radius: f64,
    /// `Maximum Steering Angle (deg)` in radians, None when the file has
    /// none: the installation then takes the estimate of
    /// `ChWheeledVehicle::GetMaxSteeringAngle`.
    pub steering_angle: Option<f64>,
}

/// Two to four axles with the analytical ChSimpleDriveline or ChSimpleDrivelineXWD, as [super::WheeledVehicle] steps it.
pub type SimpleAxlesSpec = MultiAxleDefinition<SimpleDriveline>;

/// Installed component IDs for a [MultiAxleDefinition]. The wheels and brakes
/// contain one left/right pair per axle. Retain the IDs with a checkpoint.
#[derive(Clone, Debug, PartialEq)]
pub struct MultiAxleAssembly<L> {
    pub chassis: Chassis,
    pub steering: Vec<Steering>,
    pub steering_indices: Vec<Option<usize>>,
    pub axles: Vec<Axle>,
    pub wheels: Vec<usize>,
    pub outer_wheels: Vec<Option<[usize; 2]>>,
    pub brakes: Vec<WheelBrake>,
    pub bars: Vec<Option<AntirollBar>>,
    pub line: L,
    pub driven: Vec<usize>,
    pub wheelbase: f64,
    /// `GetMinTurningRadius` in metres.
    pub turning_radius: f64,
    /// `GetMaxSteeringAngle` in radians: the declared angle, or else
    /// `asin(wheelbase / (radius - track / 2))` with the track of the first
    /// axle. None when that ratio lies outside [-1, 1], where the compiled
    /// class returns NaN.
    pub steering_angle: Option<f64>,
}

impl<L> MultiAxleAssembly<L> {
    /// The same assembly with its driveline replaced by `f` of it.
    pub(super) fn with_line<M>(self, f: impl FnOnce(L) -> M) -> MultiAxleAssembly<M> {
        MultiAxleAssembly {
            chassis: self.chassis,
            steering: self.steering,
            steering_indices: self.steering_indices,
            axles: self.axles,
            wheels: self.wheels,
            outer_wheels: self.outer_wheels,
            brakes: self.brakes,
            bars: self.bars,
            line: f(self.line),
            driven: self.driven,
            wheelbase: self.wheelbase,
            turning_radius: self.turning_radius,
            steering_angle: self.steering_angle,
        }
    }
}

impl MultiAxleSpec {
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
        let mut trial = (world.clone(), train.clone(), couplings.clone());
        let car =
            self.install_on_trial(&mut trial.0, &mut trial.1, &mut trial.2, frame, speed, spin)?;
        (*world, *train, *couplings) = trial;
        Some(car)
    }

    /// The caller discards all three trial systems on failure.
    pub(crate) fn install_on_trial(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        frame: Frame,
        speed: f64,
        spin: &[f64],
    ) -> Option<MultiAxleVehicle> {
        self.assemble_on_trial(
            (world, train, couplings),
            frame,
            speed,
            spin,
            |scene, shafts, links, chassis, inputs| {
                self.line
                    .in_chassis_frame(chassis.reference.rotation)
                    .install(scene, shafts, links, chassis.body, &inputs)
            },
        )
    }
}

impl XwdVehicleSpec {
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
    ) -> Option<XwdVehicle> {
        self.assemble(
            (world, train, couplings),
            frame,
            speed,
            spin,
            |_, _, _, _, inputs| XwdDrive::new(self.line, inputs),
        )
    }
}

impl SimpleAxlesSpec {
    /// [XwdVehicleSpec::install] with the driveline in the form that a [super::WheeledVehicle] steps.
    pub(super) fn install_line(
        &self,
        systems: (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        spin: &[f64],
    ) -> Option<MultiAxleAssembly<SimpleLine>> {
        self.assemble(systems, frame, speed, spin, |_, train, _, _, inputs| {
            SimpleLine::new(self.line, train, &inputs)
        })
    }
}

impl<D> MultiAxleDefinition<D> {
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
            && !self.driven.is_empty()
            && self.driven.iter().all(|&i| i < n)
            && self.driven.windows(2).all(|p| p[0] <= p[1])
    }

    fn assemble<L>(
        &self,
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        spin: &[f64],
        drive: impl FnOnce(&System, &mut Train, &mut Couplings, Chassis, Vec<usize>) -> Option<L>,
    ) -> Option<MultiAxleAssembly<L>> {
        let mut scene = world.clone();
        let mut shafts = train.clone();
        let mut links = couplings.clone();
        let vehicle = self.assemble_on_trial(
            (&mut scene, &mut shafts, &mut links),
            frame,
            speed,
            spin,
            drive,
        )?;
        *world = scene;
        *train = shafts;
        *couplings = links;
        Some(vehicle)
    }

    fn assemble_on_trial<L>(
        &self,
        (scene, shafts, links): (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        spin: &[f64],
        drive: impl FnOnce(&System, &mut Train, &mut Couplings, Chassis, Vec<usize>) -> Option<L>,
    ) -> Option<MultiAxleAssembly<L>> {
        let n = self.axles.len();
        if !self.valid_layout() || spin.len() != 2 * n || !spin.iter().all(|v| v.is_finite()) {
            return None;
        }
        let chassis = self.chassis.install(scene, frame, speed, false)?;
        if chassis.reference.rotation != Quat::IDENTITY {
            return None;
        }
        let steering = self
            .steering
            .iter()
            .map(|(part, mount)| part.install_link(scene, chassis, *mount))
            .collect::<Option<Vec<_>>>()?;
        let mut axles = Vec::with_capacity(n);
        for (i, parts) in self.axles.iter().enumerate() {
            let link = self.steering_indices[i].map(|j| steering[j].link());
            axles.push(parts.install_suspension(
                scene,
                shafts,
                links,
                chassis,
                [spin[2 * i], spin[2 * i + 1]],
                link,
            )?);
        }
        self.finish(
            (scene, shafts, links),
            &vec![chassis; n],
            steering,
            axles,
            drive,
        )
    }

    // Keep driveline, brake and wheel insertion order identical for all axle
    // layouts. Each brake reacts on the chassis that carries its suspension.
    pub(super) fn finish<L>(
        &self,
        (scene, shafts, links): (&mut System, &mut Train, &mut Couplings),
        supports: &[Chassis],
        steering: Vec<Steering>,
        axles: Vec<Axle>,
        drive: impl FnOnce(&System, &mut Train, &mut Couplings, Chassis, Vec<usize>) -> Option<L>,
    ) -> Option<MultiAxleAssembly<L>> {
        let n = self.axles.len();
        if supports.len() != n || axles.len() != n {
            return None;
        }
        let chassis = *supports.first()?;
        let inputs = self
            .driven
            .iter()
            .flat_map(|&i| axles[i].shafts())
            .collect::<Vec<_>>();
        let line = drive(scene, shafts, links, chassis, inputs)?;
        let mut brakes = Vec::with_capacity(2 * n);
        for ((parts, axle), &support) in self.axles.iter().zip(&axles).zip(supports) {
            brakes.extend(parts.install_brake_pair(scene, shafts, links, support, axle)?);
        }
        let mut wheels = Vec::with_capacity(2 * n);
        let mut outer_wheels = Vec::with_capacity(n);
        let mut bars = Vec::with_capacity(n);
        for ((parts, axle), &support) in self.axles.iter().zip(&axles).zip(supports) {
            let MountedWheels { bar, inner, outer } =
                parts.install_wheels(scene, support, axle, self.tire.as_ref())?;
            bars.push(bar);
            wheels.extend(inner);
            outer_wheels.push(outer);
        }
        let steering_angle = match self.steering_angle {
            Some(angle) => Some(angle),
            None => super::estimate_steering_angle(
                scene,
                &chassis,
                axles.first()?.spindles(),
                self.wheelbase,
                self.turning_radius,
            )?,
        };
        Some(MultiAxleAssembly {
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
            turning_radius: self.turning_radius,
            steering_angle,
        })
    }
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod truck_tests;

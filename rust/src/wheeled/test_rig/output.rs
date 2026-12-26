//! The output side of `ChSuspensionTestRig`: the parts it shows and writes, the
//! rows of `SetPlotOutput`, the constraint violations, the shapes of the rig
//! bodies and the terrain that the tires of the platform rig see.

use super::{SuspensionRigKind, SuspensionRigSpec, SuspensionTestRig};
use crate::{
    color::Color,
    cxx_text::stream,
    math::Vec3,
    mbs_yaml::utils::VisualizationType,
    terrain::Sample,
    vehicle_core::{
        record::{VehicleRecord, ViolationGroup},
        BaseTerrain,
    },
    wheel::Side,
};

/// The visualization of the tested parts, with the defaults of the C++ rig.
/// `Initialize` hides every other part of the vehicle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RigVisualization {
    /// `SetSuspensionVisualizationType`, also for the anti-roll bar.
    pub suspension: VisualizationType,
    /// `SetSteeringVisualizationType`.
    pub steering: VisualizationType,
    /// `SetSubchassisVisualizationType`.
    pub subchassis: VisualizationType,
    /// `SetWheelVisualizationType`.
    pub wheel: VisualizationType,
    /// `SetTireVisualizationType`.
    pub tire: VisualizationType,
}

impl Default for RigVisualization {
    fn default() -> Self {
        Self {
            suspension: VisualizationType::Primitives,
            steering: VisualizationType::Primitives,
            subchassis: VisualizationType::Primitives,
            wheel: VisualizationType::None,
            tire: VisualizationType::Primitives,
        }
    }
}

impl SuspensionRigSpec {
    /// `IncludeSteeringMechanism`: show and write steering mechanism `index` too.
    pub fn include_steering(&mut self, index: usize) {
        self.steerings.push(index);
    }

    /// `IncludeSubchassis`: show and write subchassis `index` too.
    pub fn include_subchassis(&mut self, index: usize) {
        self.subchassis.push(index);
    }

    /// The part of `Initialize` that acts on the vehicle parts: hide the vehicle,
    /// then show the tested axles, steering mechanisms and subchassis and enable
    /// their output (`SetOutput` then writes those parts). `None`, with the
    /// record unchanged, for an index that the vehicle does not have or a tested
    /// wheel without a tire, for which C++ throws.
    pub fn configure(&self, vehicle: &mut VehicleRecord, vis: &RigVisualization) -> Option<()> {
        let mut car = vehicle.clone();
        car.set_chassis_visualization(VisualizationType::None, false);
        car.set_subchassis_visualization(VisualizationType::None);
        car.set_steering_visualization(VisualizationType::None);
        car.set_suspension_visualization(VisualizationType::None);
        car.set_wheel_visualization(VisualizationType::None);
        car.set_tire_visualization(VisualizationType::None);
        for &index in &self.axles {
            let axle = car.axles.get_mut(index)?;
            axle.suspension.set_visualization(vis.suspension);
            if let Some(bar) = &mut axle.antiroll {
                bar.set_visualization(vis.suspension);
            }
            for wheel in &mut axle.wheels {
                wheel.part.set_visualization(vis.wheel);
                wheel.tire.as_mut()?.set_visualization(vis.tire);
            }
            car.set_axle_output(index, true)?;
        }
        for &index in &self.subchassis {
            car.subchassis
                .get_mut(index)?
                .set_visualization(vis.subchassis);
            car.set_subchassis_output(index, true)?;
        }
        for &index in &self.steerings {
            car.steerings
                .get_mut(index)?
                .set_visualization(vis.steering);
            car.set_steering_output(index, true)?;
        }
        *vehicle = car;
        Some(())
    }

    /// `LogConstraintViolations`: the left and right joints of each tested
    /// suspension, then those of each included steering mechanism.
    pub fn constraint_violations(&self, vehicle: &VehicleRecord) -> Vec<ViolationGroup> {
        let all = vehicle.constraint_violations();
        let pick = |index: usize, side: Option<Side>| {
            all.iter()
                .find(|g| g.index == index && g.side == side)
                .cloned()
        };
        let sides = [Some(Side::Left), Some(Side::Right)];
        let axles = self
            .axles
            .iter()
            .flat_map(|&a| sides.map(|side| pick(a, side)));
        axles
            .chain(self.steerings.iter().map(|&s| pick(s, None)))
            .flatten()
            .collect()
    }
}

/// The quantities of one row of the plot file of one side of an axle.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RigPlotSample {
    /// Time after the step in s.
    pub time: f64,
    /// The displacement input kept by the rig.
    pub input: f64,
    /// `GetActuatorDisp` in m.
    pub displacement: f64,
    /// `GetActuatorForce` in N.
    pub actuator_force: f64,
    /// `GetSpindlePos` and `GetSpindleLinVel` in m and m/s.
    pub spindle: Vec3,
    pub velocity: Vec3,
    /// `GetWheelTravel` in m.
    pub travel: f64,
    /// `ChTire::GetCamberAngle` in rad.
    pub camber: f64,
    /// The forces in N and torques in N m that the suspension reports.
    pub forces: Vec<f64>,
    pub torques: Vec<f64>,
}

impl RigPlotSample {
    /// The line that `CollectPlotData` appends: six digits, a space after each
    /// value and the camber in degrees, whose sign changes on the left.
    pub fn line(&self, side: Side) -> String {
        let camber = match side {
            Side::Left => -self.camber,
            Side::Right => self.camber,
        };
        let (p, v) = (self.spindle, self.velocity);
        let head = [
            self.time,
            self.input,
            self.displacement,
            self.actuator_force,
            p.x,
            p.y,
            p.z,
            v.x,
            v.y,
            v.z,
            self.travel,
            camber * (180. / std::f64::consts::PI),
        ];
        let values = head.iter().chain(&self.forces).chain(&self.torques);
        let mut text: String = values.map(|&x| stream(x) + " ").collect();
        text.push('\n');
        text
    }
}

/// The output times of `SetPlotOutput` of a suspension or track test rig.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct PlotClock {
    step: f64,
    next: f64,
}

impl PlotClock {
    /// `None` for a step in s that is negative or not finite.
    pub(crate) fn new(step: f64) -> Option<Self> {
        (step >= 0. && step.is_finite()).then_some(Self { step, next: 0. })
    }

    /// The test of `Advance` at the time after the step in s, see [RigPlot::due].
    pub(crate) fn due(&mut self, time: f64, started: bool) -> bool {
        if !started {
            self.next = time + self.step;
            return false;
        }
        let due = time > self.next;
        if due {
            self.next += self.step;
        }
        due
    }
}

/// The rows of `SetPlotOutput` and the texts of `PlotOutput`.
#[derive(Clone, Debug, PartialEq)]
pub struct RigPlot {
    clock: PlotClock,
    rows: usize,
    bytes: usize,
    files: Vec<[String; 2]>,
}

impl RigPlot {
    /// Largest row count of one file; later rows are dropped.
    pub const MAX_ROWS: usize = 1 << 16;
    /// Largest text length of all files together, in bytes: a row that would
    /// pass it is dropped in every file. The C++ rig keeps every row.
    pub const MAX_BYTES: usize = 32 << 20;

    /// `SetPlotOutput(step)` for a rig with `axles` tested axles. `None` for a
    /// step in s that is negative or not finite, or an axle count of 0 or above
    /// 64.
    pub fn new(axles: usize, step: f64) -> Option<Self> {
        let clock = PlotClock::new(step)?;
        (1..=64).contains(&axles).then(|| Self {
            clock,
            rows: 0,
            bytes: 0,
            files: vec![Default::default(); axles],
        })
    }

    /// The test of `Advance` at the time after the step in s: whether a row is due
    /// now. `started` is
    /// [super::SuspensionRigInputs::started]; until then the next
    /// output time follows the clock.
    pub fn due(&mut self, time: f64, started: bool) -> bool {
        self.clock.due(time, started)
    }

    /// Append the left and right samples of every tested axle. `None`, with the
    /// texts unchanged, for another count of axles.
    pub fn collect(&mut self, samples: &[[RigPlotSample; 2]]) -> Option<()> {
        if samples.len() != self.files.len() {
            return None;
        }
        if self.rows >= Self::MAX_ROWS {
            return Some(());
        }
        let lines: Vec<[String; 2]> = samples
            .iter()
            .map(|[left, right]| [left.line(Side::Left), right.line(Side::Right)])
            .collect();
        let added: usize = lines.iter().flatten().map(String::len).sum();
        if self.bytes + added > Self::MAX_BYTES {
            return Some(());
        }
        self.rows += 1;
        self.bytes += added;
        for (file, [left, right]) in self.files.iter_mut().zip(lines) {
            file[0].push_str(&left);
            file[1].push_str(&right);
        }
        Some(())
    }

    /// `PlotOutput`: the name (`name_0_L.txt`) and the text of each file. The
    /// caller writes them.
    pub fn files(&self, name: &str) -> Vec<(String, &str)> {
        let axles = self.files.iter().enumerate();
        axles
            .flat_map(|(i, texts)| {
                let file = |k: usize, side: &str| (format!("{name}_{i}_{side}.txt"), &*texts[k]);
                [file(0, "L"), file(1, "R")]
            })
            .collect()
    }
}

/// A cylinder that the rig draws, in the frame of the body that carries it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigCylinder {
    /// Carried by the chassis (`true`) or by the post or rod body of the side.
    pub on_chassis: bool,
    pub ends: [Vec3; 2],
    /// Radius in m.
    pub radius: f64,
    pub color: Color,
}

impl SuspensionTestRig {
    /// The cylinders of one side of `axle`: the platform, the piston and the post
    /// sleeve (`AddPostVisualization`), or the rod (`AddRodVisualization`). The left
    /// side is green and the right one red. `None` for an axle out of range.
    pub fn shapes(&self, axle: usize, side: Side) -> Option<Vec<RigCylinder>> {
        let start = self.posts(axle)?[side as usize];
        let color = match side {
            Side::Left => Color::new(0.1, 0.8, 0.15),
            Side::Right => Color::new(0.8, 0.1, 0.1),
        };
        let cylinder = |on_chassis, from: f64, to: f64, radius| {
            let origin = if on_chassis { start } else { Vec3::ZERO };
            RigCylinder {
                on_chassis,
                ends: [from, to].map(|z| origin - z * Vec3::Z),
                radius,
                color,
            }
        };
        let (h, r) = (Self::POST_HEIGHT, Self::POST_RADIUS);
        Some(match self.kind() {
            SuspensionRigKind::Platform => vec![
                cylinder(false, 0., h, r),
                cylinder(false, h, 10. * h, r / 6.),
                cylinder(true, 8. * h, 16. * h, r / 4.),
            ],
            SuspensionRigKind::Pushrod => {
                vec![cylinder(false, 0., Self::ROD_LENGTH, Self::ROD_RADIUS)]
            }
        })
    }

    /// `GetProperties` of the terrain of the rig (`TestRigTerrain`) at `loc`, for the
    /// post heights of [Self::terrain_height]: a horizontal surface with friction
    /// 0.8. The point lies on the post. The C++ class inherits `GetPoint` of the
    /// base terrain, which gives the point at Z = 0 whatever the post height;
    /// [Self::compiled_quirks] restores it.
    pub fn terrain_sample(&self, loc: Vec3, posts_z: &[[f64; 2]]) -> Option<Sample> {
        let height = self.terrain_height(loc.x, loc.y, posts_z)?;
        let mut sample = BaseTerrain::default().properties(loc)?;
        sample.height = height;
        if !self.compiled_quirks {
            sample.point.z = height;
        }
        Some(sample)
    }
}

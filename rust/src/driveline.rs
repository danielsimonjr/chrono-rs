//! Shaft drivelines following ChShaftsDriveline2WD, 4WD, 6WD and 8WD.
//!
//! All parts live in the ordinary shaft train and rigid-body coupling list.
//! Advance them with [Couplings::step]. A checkpoint stores the mechanical
//! state, so retain these IDs alongside it to address the restored assembly.
use crate::{
    coupled::{Coupling, Couplings},
    math::Vec3,
    physics::System,
    shaft::{checkpoint::Train, Link, PhasedPlanetary, Shaft},
};

mod json;
mod simple;
pub use json::ShaftSpec;
pub use simple::{SimpleDriveline, SimpleLine};
mod control;
mod speeds;
mod torque;
pub mod track;
pub use torque::{differential_power, spindle_torque, DifferentialPower};

/// Shaft, link and coupling IDs for one four-wheel driveline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Driveline4WD {
    /// Apply the transmission torque to this shaft.
    pub drive: usize,
    /// Front and rear longitudinal shafts.
    pub branches: [usize; 2],
    /// Front and rear differential boxes.
    pub carriers: [usize; 2],
    /// Center, front and rear planetary links.
    pub differentials: [usize; 3],
    /// Center, front and rear locking clutches, initially open.
    pub locks: [usize; 3],
    /// Front and rear angled gearbox couplings to the chassis.
    pub gears: [usize; 2],
}

impl Driveline4WD {
    /// Attach the HMMWV driveline to an existing chassis and four distinct
    /// axle shafts in front-left, front-right, rear-left, rear-right order.
    /// Shaft speeds use the suspension's axle convention (negative for
    /// forward wheel spin). Invalid input leaves both models unchanged.
    pub fn hmmwv(
        world: &System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        axles: [usize; 4],
    ) -> Option<Self> {
        let ids = ShaftDriveline::hmmwv(world, train, couplings, chassis, &axles)?;
        Self::from_ids(&ids)
    }

    // Preserve the fixed-size 4WD API and its original checkpoint order.
    pub(crate) fn from_ids(ids: &ShaftDriveline) -> Option<Self> {
        Some(Self {
            drive: ids.drive,
            branches: ids.branches.as_slice().try_into().ok()?,
            carriers: ids.carriers.as_slice().try_into().ok()?,
            differentials: ids.differentials.as_slice().try_into().ok()?,
            locks: ids.locks.as_slice().try_into().ok()?,
            gears: ids.gears.as_slice().try_into().ok()?,
        })
    }
}

/// IDs for a driveline assembled from existing axle shafts, in axle order
/// from front to back. Each input pair is left then right.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ShaftDriveline {
    /// Transmission output shaft.
    pub drive: usize,
    /// One input shaft per axle. On a single axle this is the drive itself.
    pub branches: Vec<usize>,
    /// Differential box shafts.
    pub carriers: Vec<usize>,
    /// Front and rear group input shafts on the 8WD model only.
    pub groups: Vec<usize>,
    /// Center (if present), groups (8WD), then individual axle planetaries.
    pub differentials: Vec<usize>,
    /// Initially open locking clutches in the same order as the differentials.
    pub locks: Vec<usize>,
    /// Bevel gear couplings to the chassis.
    pub gears: Vec<usize>,
    /// Front engagement clutch on the 6WD model, initially open.
    pub hang_on: Option<usize>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Parameters {
    shaft_inertia: f64,
    branch_inertias: [f64; 4],
    box_inertias: [f64; 4],
    ratios: [f64; 4],
    motor_axis: Vec3,
    axle_axis: Vec3,
    axle_limit: f64,
    center_limit: f64,
    /// 8WD only: GetGroupDiffInputShaftInertia, in kg·m².
    group_inertia: f64,
    /// 8WD only: GetGroupDifferentialLockingLimit, in N·m.
    group_limit: f64,
}

const WHEELED: Parameters = Parameters {
    shaft_inertia: 0.5,
    branch_inertias: [0.5; 4],
    box_inertias: [0.6; 4],
    ratios: [-0.2; 4],
    motor_axis: Vec3::X,
    axle_axis: Vec3::Y,
    axle_limit: 100.,
    center_limit: 100.,
    group_inertia: 0.5,
    group_limit: 100.,
};

impl ShaftDriveline {
    /// Attach the HMMWV 2WD or 4WD driveline to two or four axle shafts.
    pub fn hmmwv(
        world: &System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        axles: &[usize],
    ) -> Option<Self> {
        if !matches!(axles.len(), 2 | 4) {
            return None;
        }
        Self::assemble(world, train, couplings, chassis, axles, WHEELED)
    }

    /// Attach an mrole driveline. Supply two, four, six or eight shafts, left before right. Two axles may be the
    /// same one: ChShaftsDriveline4WD takes the driven axles `[1, 1]` that `G500_Vehicle` and `Duro_Vehicle` pass, so
    /// that both differentials turn that axle. A shaft on both sides is refused. Invalid input leaves the train and
    /// coupling list unchanged.
    pub fn mrole(
        world: &System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        axles: &[usize],
    ) -> Option<Self> {
        use std::sync::OnceLock;
        // Resolve each built-in description once. Only the immutable parameters
        // are shared. Shaft IDs, speeds and lock state belong to each install.
        static SPECS: [OnceLock<Option<ShaftSpec>>; 4] = [const { OnceLock::new() }; 4];
        let wheels = axles.len();
        if !matches!(wheels, 2 | 4 | 6 | 8) {
            return None;
        }
        SPECS[wheels / 2 - 1]
            .get_or_init(|| {
                let text = crate::vehicle_models::json(&format!("mrole_Driveline{wheels}WD"))?;
                ShaftSpec::from_json(&text)
            })
            .as_ref()?
            .install(world, train, couplings, chassis, axles)
    }

    fn assemble(
        world: &System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        axles: &[usize],
        p: Parameters,
    ) -> Option<Self> {
        let body = world.body(chassis)?;
        body.validate().ok()?;
        let omega = if body.fixed {
            Vec3::ZERO
        } else {
            body.frame()
                .rotation
                .conjugate()
                .rotate(body.angular_velocity)
        };
        let mut inputs = Vec::with_capacity(axles.len());
        for (i, &id) in axles.iter().enumerate() {
            let shaft = train.shafts.get(id)?;
            // Two differentials may turn the same axle; a shaft is a left or a right one.
            let other_side = |&(j, &other): &(usize, &usize)| other == id && j % 2 != i % 2;
            if !shaft.valid() || axles.iter().enumerate().any(|a| other_side(&a)) {
                return None;
            }
            inputs.push(if shaft.fixed { 0. } else { shaft.speed });
        }
        let speeds = speeds::initial(&inputs, omega, [p.motor_axis, p.axle_axis], p.ratios)?;
        let n = axles.len() / 2;
        let drive = train.shafts.len();
        let start = drive + usize::from(n > 1);
        let branches: Vec<_> = (start..start + n).collect();
        let carriers: Vec<_> = (start + n..start + 2 * n).collect();
        let groups: Vec<_> = if n == 4 {
            vec![start + 2 * n, start + 2 * n + 1]
        } else {
            vec![]
        };

        // Only the axle bevel gears have separate differential boxes.
        let branch_count = if n == 1 { 0 } else { n };
        let inertias = std::iter::once(p.shaft_inertia)
            .chain(p.branch_inertias[..branch_count].iter().copied())
            .chain(p.box_inertias[..n].iter().copied())
            .chain(groups.iter().map(|_| p.group_inertia));
        for (speed, inertia) in speeds.into_iter().zip(inertias) {
            train.shafts.push(Shaft {
                inertia,
                speed,
                angle: 0.,
                torque: 0.,
                fixed: false,
            });
        }
        let mut differentials = Vec::new();
        let mut locks = Vec::new();
        let mut differential = |carrier: usize, left: usize, right: usize, capacity| {
            differentials.push(train.links.len());
            // ChShaftsPlanetary recovers the drift of its shaft angles.
            let shafts = [carrier, left, right];
            let phases = shafts.map(|id: usize| train.shafts[id].angle);
            let planetary = PhasedPlanetary::from_angles(shafts, phases, [-2., 1., 1.]);
            train.links.push(Link::PhasedPlanetary(planetary));
            locks.push(train.links.len());
            train.links.push(Link::Clutch {
                a: left,
                b: right,
                capacity,
                modulation: 0.,
            });
        };
        // Longitudinal clutch signs follow Chrono's rear-minus-front order.
        // In 6WD the center differential feeds the two rear axles only.
        match n {
            2 | 3 => differential(drive, branches[n - 1], branches[n - 2], p.center_limit),
            4 => {
                differential(drive, groups[1], groups[0], p.center_limit);
                for (&group, pair) in groups.iter().zip(branches.as_chunks::<2>().0) {
                    differential(group, pair[1], pair[0], p.group_limit);
                }
            }
            _ => {}
        }
        let mut gears = Vec::with_capacity(n);
        for (i, ((&a, &b), pair)) in branches
            .iter()
            .zip(&carriers)
            .zip(axles.as_chunks::<2>().0)
            .enumerate()
        {
            differential(b, pair[0], pair[1], p.axle_limit);
            gears.push(couplings.links.len());
            couplings.links.push(Coupling::Gearbox {
                a,
                b,
                body: chassis,
                ratio: p.ratios[i],
                axis: p.motor_axis,
                output_axis: Some(p.axle_axis),
            });
        }
        let hang_on = (n == 3).then(|| {
            let id = train.links.len();
            train.links.push(Link::Clutch {
                a: drive,
                b: branches[0],
                capacity: p.center_limit,
                modulation: 0.,
            });
            id
        });
        Some(Self {
            drive,
            branches,
            carriers,
            groups,
            differentials,
            locks,
            gears,
            hang_on,
        })
    }
    /// Reset the initial speeds to those of the compiled
    /// ChShaftsDriveline*WD::Initialize. The install starts every shaft on
    /// its constraints. Chrono gives each bevel gearbox the ratio -R but
    /// starts its input shaft at box / R (ChShaftsDriveline4WD.cpp:192-197,
    /// ChShaftsDriveline6WD.cpp:251-260, ChShaftsDriveline8WD.cpp:166) and
    /// ignores the chassis rotation; ChShaftsDriveline2WD sets no speed at
    /// all. Away from rest the gear rows then fail and the first step
    /// projects the speeds, which reverses spinning wheels. The 4WD and 6WD
    /// axle boxes also take the rear box inertia, as compiled
    /// (ChShaftsDriveline4WD.cpp:145, ChShaftsDriveline6WD.cpp:119 and 198).
    /// Call this right after the install. Invalid IDs leave the train
    /// unchanged.
    pub fn compiled_quirks(&self, train: &mut Train, couplings: &Couplings) -> Option<()> {
        let n = self.carriers.len();
        let carriers = self
            .carriers
            .iter()
            .map(|&id| Some(train.shafts.get(id)?.speed))
            .collect::<Option<Vec<_>>>()?;
        let ratios = self
            .gears
            .iter()
            .map(|&id| match couplings.links.get(id)? {
                Coupling::Gearbox { ratio, .. } => Some(*ratio),
                _ => None,
            })
            .collect::<Option<Vec<_>>>()?;
        if ratios.len() != n || !(1..=4).contains(&n) || (n == 4 && self.groups.len() != 2) {
            return None;
        }
        // GetConicalGearRatio() is R; the gearbox holds -R.
        let branch: Vec<f64> = carriers.iter().zip(&ratios).map(|(c, t)| -c / t).collect();
        if !branch.iter().all(|v| v.is_finite()) {
            return None;
        }
        let mut speeds: Vec<(usize, f64)> = Vec::new();
        match n {
            1 => speeds.extend([(self.drive, 0.), (self.carriers[0], 0.)]),
            2 => speeds.push((self.drive, branch[0].midpoint(branch[1]))),
            3 => speeds.push((self.drive, branch[1].midpoint(branch[2]))),
            _ => {
                let groups = [branch[0].midpoint(branch[1]), branch[2].midpoint(branch[3])];
                speeds.extend(self.groups.iter().copied().zip(groups));
                speeds.push((self.drive, groups[0].midpoint(groups[1])));
            }
        }
        if n > 1 {
            speeds.extend(self.branches.iter().copied().zip(branch));
        }
        if speeds.iter().any(|&(id, _)| id >= train.shafts.len()) {
            return None;
        }
        // ChShaftsDriveline4WD.cpp:145 and ChShaftsDriveline6WD.cpp:119, 198
        // give every axle box GetRearDifferentialBoxInertia.
        let boxes = if matches!(n, 2 | 3) {
            let rear = train.shafts.get(self.carriers[n - 1])?.inertia;
            self.carriers[..n - 1]
                .iter()
                .map(|&id| (id, rear))
                .collect()
        } else {
            Vec::new()
        };
        for (id, speed) in speeds {
            train.shafts[id].speed = speed;
        }
        for (id, inertia) in boxes {
            train.shafts[id].inertia = inertia;
        }
        Some(())
    }
}

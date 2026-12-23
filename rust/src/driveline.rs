//! Shaft drivelines following ChShaftsDriveline2WD, 4WD, 6WD and 8WD.
//!
//! All parts live in the ordinary shaft train and rigid-body coupling list.
//! Advance them with [Couplings::step]. A checkpoint stores the mechanical
//! state, so retain these IDs alongside it to address the restored assembly.
use crate::{
    coupled::{Coupling, Couplings},
    math::Vec3,
    physics::System,
    shaft::{checkpoint::Train, Link, Shaft},
};

mod json;
mod simple;
pub use json::ShaftSpec;
pub use simple::SimpleDriveline;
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

    /// Attach an mrole driveline. Supply two, four, six or eight distinct
    /// shafts. Invalid input leaves the train and coupling list unchanged.
    pub fn mrole(
        world: &System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        axles: &[usize],
    ) -> Option<Self> {
        // src/chrono_models/vehicle/mrole/driveline/mrole_Driveline*WD.cpp
        let parameters = match axles.len() {
            2 => Parameters {
                axle_limit: 1000.,
                ..WHEELED
            },
            4 | 6 => WHEELED,
            8 => Parameters {
                ratios: [-0.1; 4],
                axle_limit: 3000.,
                center_limit: 5000.,
                group_inertia: 0.5,
                group_limit: 5000.,
                ..WHEELED
            },
            _ => return None,
        };
        Self::assemble(world, train, couplings, chassis, axles, parameters)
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
            if !shaft.valid() || axles[..i].contains(&id) {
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
        let mut differential = |carrier, left, right, capacity| {
            differentials.push(train.links.len());
            train.links.push(Link::Planetary {
                a: carrier,
                b: left,
                c: right,
                ratios: [-2., 1., 1.],
            });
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
}

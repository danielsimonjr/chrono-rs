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

mod speeds;
mod torque;
pub use torque::spindle_torque;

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
        // Preserve the fixed-size 4WD API and its original checkpoint order.
        Some(Self {
            drive: ids.drive,
            branches: [ids.branches[0], ids.branches[1]],
            carriers: [ids.carriers[0], ids.carriers[1]],
            differentials: [
                ids.differentials[0],
                ids.differentials[1],
                ids.differentials[2],
            ],
            locks: [ids.locks[0], ids.locks[1], ids.locks[2]],
            gears: [ids.gears[0], ids.gears[1]],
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

struct Parameters {
    ratio: f64,
    axle_limit: f64,
    center_limit: f64,
}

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
        Self::assemble(
            world,
            train,
            couplings,
            chassis,
            axles,
            Parameters {
                ratio: -0.2,
                axle_limit: 100.,
                center_limit: 100.,
            },
        )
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
                ratio: -0.2,
                axle_limit: 1000.,
                center_limit: 0.,
            },
            4 | 6 => Parameters {
                ratio: -0.2,
                axle_limit: 100.,
                center_limit: 100.,
            },
            8 => Parameters {
                ratio: -0.1,
                axle_limit: 3000.,
                center_limit: 5000.,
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
        let speeds = speeds::initial(&inputs, omega, p.ratio)?;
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

        // All these models use 0.6 kg m² differential boxes and 0.5 kg m²
        // longitudinal shafts. Only the axle bevel gears have separate boxes.
        for speed in speeds {
            let inertia = if carriers.contains(&train.shafts.len()) {
                0.6
            } else {
                0.5
            };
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
                for (&group, pair) in groups.iter().zip(branches.chunks_exact(2)) {
                    differential(group, pair[1], pair[0], p.center_limit);
                }
            }
            _ => {}
        }
        let mut gears = Vec::with_capacity(n);
        for ((&a, &b), pair) in branches.iter().zip(&carriers).zip(axles.chunks_exact(2)) {
            differential(b, pair[0], pair[1], p.axle_limit);
            gears.push(couplings.links.len());
            couplings.links.push(Coupling::Gearbox {
                a,
                b,
                body: chassis,
                ratio: p.ratio,
                axis: Vec3::X,
                output_axis: Some(Vec3::Y),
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

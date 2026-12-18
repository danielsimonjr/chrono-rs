//! Four-wheel shaft driveline following ChShaftsDriveline4WD.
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
        // HMMWV_Driveline4WD.cpp. The center differential uses the drive
        // shaft directly, without a separate center box inertia.
        const RATIO: f64 = -0.2;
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
        let mut inputs = [0.; 4];
        for (i, &id) in axles.iter().enumerate() {
            let shaft = train.shafts.get(id)?;
            if !shaft.valid() || axles[..i].contains(&id) {
                return None;
            }
            if !shaft.fixed {
                inputs[i] = shaft.speed;
            }
        }
        let speeds = speeds::initial(inputs, omega, RATIO)?;
        let drive = train.shafts.len();
        let branches = [drive + 1, drive + 2];
        let carriers = [drive + 3, drive + 4];
        let first = train.links.len();
        let gear = couplings.links.len();

        // The five new shafts are mobile and all endpoints are known now.
        train
            .shafts
            .extend(
                speeds
                    .into_iter()
                    .zip([0.5, 0.5, 0.5, 0.6, 0.6])
                    .map(|(speed, inertia)| Shaft {
                        inertia,
                        speed,
                        angle: 0.,
                        torque: 0.,
                        fixed: false,
                    }),
            );
        let [fl, fr, rl, rr] = axles;
        // Center clutch acts on rear minus front, axle clutches on left minus right.
        for (carrier, left, right) in [
            (drive, branches[1], branches[0]),
            (carriers[0], fl, fr),
            (carriers[1], rl, rr),
        ] {
            train.links.push(Link::Planetary {
                a: carrier,
                b: left,
                c: right,
                ratios: [-2., 1., 1.],
            });
            train.links.push(Link::Clutch {
                a: left,
                b: right,
                capacity: 100.,
                modulation: 0.,
            });
        }
        for (a, b) in branches.into_iter().zip(carriers) {
            couplings.links.push(Coupling::Gearbox {
                a,
                b,
                body: chassis,
                ratio: RATIO,
                axis: Vec3::X,
                output_axis: Some(Vec3::Y),
            });
        }
        Some(Self {
            drive,
            branches,
            carriers,
            differentials: [first, first + 2, first + 4],
            locks: [first + 1, first + 3, first + 5],
            gears: [gear, gear + 1],
        })
    }
}

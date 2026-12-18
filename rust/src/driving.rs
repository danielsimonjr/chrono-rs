//! Closed-loop simulation of a vehicle over a sampled road profile.
//! Controller, height and friction samples are held over each caller-supplied step.
use crate::{
    driver::{DataDriver, DriverInputs, PathFollower},
    terrain::Terrain,
    vehicle::{self, Vehicle},
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    Terrain,
    Driver,
    Vehicle(vehicle::Error),
}

#[derive(Default)]
pub struct Simulation {
    pub vehicle: Vehicle,
    pub terrain: Terrain,
    pub driver: Option<Driver>,
    last: Option<DriverInputs>,
}

pub enum Driver {
    Playback(DataDriver),
    Follower(PathFollower),
}
impl Simulation {
    pub fn last_inputs(&self) -> Option<DriverInputs> {
        self.last
    }

    fn contacts(&self) -> Result<([f64; 4], [f64; 4]), Error> {
        let mut friction = [0.; 4];
        let mut heights = [0.; 4];
        for (i, p) in self.vehicle.wheel_positions().into_iter().enumerate() {
            let sample = self.terrain.sample(p.x, p.y).ok_or(Error::Terrain)?;
            friction[i] = sample.friction;
            heights[i] = sample.height;
        }
        Ok((friction, heights))
    }

    pub fn wheel_friction(&self) -> Result<[f64; 4], Error> {
        Ok(self.contacts()?.0)
    }

    /// Start vertical dynamics in equilibrium at the current road heights.
    pub fn enable_suspension(&mut self) -> Result<(), Error> {
        let (_, heights) = self.contacts()?;
        self.vehicle
            .enable_suspension(heights)
            .map_err(Error::Vehicle)
    }

    /// Supply manual controls or advance the configured driver. A manual
    /// override leaves the path controller's internal state unchanged.
    pub fn step(&mut self, dt: f64, manual: Option<DriverInputs>) -> Result<(), Error> {
        let (friction, heights) = self.contacts()?;
        let mut next = None;
        let car = &mut self.vehicle;
        let input = if let Some(input) = manual {
            input
        } else {
            match self.driver.as_ref().ok_or(Error::Driver)? {
                Driver::Playback(d) => d.sample(car.time).ok_or(Error::Driver)?,
                Driver::Follower(d) => {
                    let mut controller = d.clone();
                    let input = controller
                        .advance(car.position, car.yaw, car.velocity.x, dt)
                        .ok_or(Error::Driver)?;
                    next = Some(Driver::Follower(controller));
                    input
                }
            }
        };
        car.step_on_terrain(
            dt,
            [input.steering, input.throttle, input.brake],
            friction,
            heights,
        )
        .map_err(Error::Vehicle)?;
        if next.is_some() {
            self.driver = next
        }
        self.last = Some(input);
        Ok(())
    }
}

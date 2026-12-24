//! A steered leaf-spring front axle and a driven walking-beam tandem.
use super::{
    Axle, Balancer, BalancerSpec, ChassisSpec, ConnectorSpec, Couplings, Frame, MultiAxleSpec,
    MultiAxleVehicle, SuspensionSpec, System, Train, Vec3,
};
use crate::chassis::ConnectedChassis;

/// The rear chassis rolls relative to the main chassis. Each walking beam
/// carries the two upper spring mounts on its own side of the tandem.
#[derive(Clone, Debug)]
pub struct WalkingBeamSpec {
    /// Common running gear. Axle locations are relative to their own chassis.
    pub vehicle: MultiAxleSpec,
    pub rear: ChassisSpec,
    pub connector: ConnectorSpec,
    pub balancer: BalancerSpec,
    /// Balancer origin in the rear chassis reference frame.
    pub location: Vec3,
}

/// Component IDs for the complete vehicle. Save these with the checkpoint.
#[derive(Clone, Debug, PartialEq)]
pub struct WalkingBeamVehicle {
    pub vehicle: MultiAxleVehicle,
    pub rear: ConnectedChassis,
    /// Roll spring and damper between the two chassis sections.
    pub torsion: usize,
    pub balancer: Balancer,
}

impl WalkingBeamSpec {
    pub(super) fn valid_layout(&self) -> bool {
        let v = &self.vehicle;
        let [front, middle, last] = v.axles.as_slice() else {
            return false;
        };
        let Some(pin) = self.rear.front else {
            return false;
        };
        let offset = v.chassis.rear.x - pin.x;
        v.valid_layout()
            && v.steering_indices == [Some(0), None, None]
            && v.driven == [1, 2]
            && v.line.wheel_count() == 4
            && front.location.x > offset + middle.location.x
            && matches!(&front.suspension, SuspensionSpec::Leaf(s) if s.steering.is_some())
            && [middle, last]
                .iter()
                .all(|p| matches!(&p.suspension, SuspensionSpec::Truck(s) if s.steering.is_none()))
            && v.axles.iter().all(|p| p.bar.is_none())
            && matches!(self.connector, ConnectorSpec::Torsion { .. })
            && self.location.is_finite()
            && self.balancer.valid()
    }

    /// Install all parts atomically. Supply six spindle speeds in rad/s,
    /// left then right, from the front axle to the rear.
    pub fn install(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        frame: Frame,
        speed: f64,
        spin: &[f64],
    ) -> Option<WalkingBeamVehicle> {
        if !self.valid_layout() || spin.len() != 6 || !spin.iter().all(|x| x.is_finite()) {
            return None;
        }
        let v = &self.vehicle;
        let mut scene = world.clone();
        let mut shafts = train.clone();
        let mut links = couplings.clone();
        let chassis = v.chassis.install(&mut scene, frame, speed, false)?;
        let torsion = scene.torsion_count();
        let rear = self.rear.attach(&mut scene, &chassis, self.connector)?;
        let balancer = self
            .balancer
            .install(&mut scene, rear.chassis, self.location)?;
        let (part, mount) = &v.steering[0];
        let steering = part.install_link(&mut scene, chassis, *mount)?;
        let mut axles = Vec::with_capacity(3);
        for (parts, &rates) in v.axles.iter().zip(spin.as_chunks::<2>().0) {
            axles.push(match &parts.suspension {
                SuspensionSpec::Leaf(s) => Axle::Leaf(Box::new(s.install_mounted(
                    &mut scene,
                    &mut shafts,
                    &mut links,
                    chassis,
                    parts.location,
                    rates,
                    Some(steering.link()),
                )?)),
                SuspensionSpec::Truck(s) => Axle::Truck(Box::new(s.install_mounted(
                    &mut scene,
                    &mut shafts,
                    &mut links,
                    rear.chassis,
                    parts.location,
                    rates,
                    balancer.beams,
                )?)),
                _ => return None,
            });
        }
        let vehicle = v.finish(
            (&mut scene, &mut shafts, &mut links),
            &[chassis, rear.chassis, rear.chassis],
            vec![steering],
            axles,
            |scene, shafts, links, main, inputs| {
                v.line
                    .in_chassis_frame(main.reference.rotation)
                    .install(scene, shafts, links, main.body, &inputs)
            },
        )?;
        *world = scene;
        *train = shafts;
        *couplings = links;
        Some(WalkingBeamVehicle {
            vehicle,
            rear,
            torsion,
            balancer,
        })
    }
}

#[cfg(test)]
mod tests;

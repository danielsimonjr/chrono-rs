//! A steered leaf-spring front axle and a driven walking-beam tandem.
use super::{
    Axle, Balancer, BalancerSpec, ChassisSpec, ConnectorSpec, Couplings, Frame, MultiAxleSpec,
    MultiAxleVehicle, SuspensionSpec, System, Train, Vec3,
};
use crate::chassis::ConnectedChassis;

/// The rear chassis rolls relative to the main chassis. Each walking beam
/// carries the two upper spring mounts on its own side of the tandem, whose
/// axles have three links or leaf springs.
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
            && [middle, last].iter().all(|p| match &p.suspension {
                SuspensionSpec::Truck(s) => s.steering.is_none(),
                SuspensionSpec::Leaf(s) => s.steering.is_none(),
                _ => false,
            })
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
        self.install_with((world, train, couplings), frame, speed, spin, false)
    }

    /// [Self::install]; with `compiled_quirks` the balancer is the compiled one ([BalancerSpec::install_with]) and a
    /// three-link axle has both springs on the left beam, as ChSolidThreeLinkAxle.cpp:161-162 builds it.
    pub fn install_with(
        &self,
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        spin: &[f64],
        compiled_quirks: bool,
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
        let balancer =
            self.balancer
                .install_with(&mut scene, rear.chassis, self.location, compiled_quirks)?;
        let (part, mount) = &v.steering[0];
        let steering = part.install_link(&mut scene, chassis, *mount)?;
        let mut axles = Vec::with_capacity(3);
        for (i, (parts, &rates)) in v.axles.iter().zip(spin.as_chunks::<2>().0).enumerate() {
            let front = i == 0;
            axles.push(match &parts.suspension {
                SuspensionSpec::Leaf(s) => Axle::Leaf(Box::new(s.install_mounted(
                    &mut scene,
                    &mut shafts,
                    &mut links,
                    if front { chassis } else { rear.chassis },
                    parts.location,
                    rates,
                    front.then(|| steering.link()),
                    (!front).then_some(balancer.beams),
                )?)),
                SuspensionSpec::Truck(s) => Axle::Truck(Box::new(s.install_mounted(
                    &mut scene,
                    &mut shafts,
                    &mut links,
                    rear.chassis,
                    parts.location,
                    rates,
                    balancer.beams,
                    compiled_quirks,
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

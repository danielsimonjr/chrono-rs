//! A steered leaf-spring axle on the main chassis and a plain leaf-spring axle
//! on a rear chassis that rolls against it on a torsion connector, the layout
//! of `fmtv::LMTV_Vehicle`.
use super::{
    Axle, ChassisSpec, ConnectorSpec, Couplings, Frame, MultiAxleSpec, MultiAxleVehicle,
    SuspensionSpec, System, Train,
};
use crate::chassis::ConnectedChassis;

/// A two-axle truck with a torsionally compliant frame: the walking-beam truck
/// ([super::WalkingBeamSpec]) without tandem and beams.
#[derive(Clone, Debug)]
pub struct TorsionTruckSpec {
    /// Common running gear. Axle locations are relative to their own chassis.
    pub vehicle: MultiAxleSpec,
    pub rear: ChassisSpec,
    pub connector: ConnectorSpec,
}

/// Component IDs for the complete vehicle. Save these with the checkpoint.
#[derive(Clone, Debug, PartialEq)]
pub struct TorsionTruckVehicle {
    pub vehicle: MultiAxleVehicle,
    pub rear: ConnectedChassis,
    /// Roll spring and damper between the two chassis sections.
    pub torsion: usize,
}

impl TorsionTruckSpec {
    pub(super) fn valid_layout(&self) -> bool {
        let v = &self.vehicle;
        let [front, last] = v.axles.as_slice() else {
            return false;
        };
        let Some(pin) = self.rear.front else {
            return false;
        };
        let offset = v.chassis.rear.x - pin.x;
        v.valid_layout()
            && v.steering_indices == [Some(0), None]
            && v.line.wheel_count() == 2 * v.driven.len()
            && front.location.x > offset + last.location.x
            && matches!(&front.suspension, SuspensionSpec::Leaf(s) if s.steering.is_some())
            && matches!(&last.suspension, SuspensionSpec::Leaf(s) if s.steering.is_none())
            && v.axles.iter().all(|p| p.bar.is_none())
            && matches!(self.connector, ConnectorSpec::Torsion { .. })
    }

    /// Install all parts atomically at the vehicle reference frame `frame`
    /// with a forward speed in m/s. Supply four spindle speeds in rad/s, left
    /// then right, from the front axle to the rear. None, with the three
    /// systems unchanged, for an invalid layout, pose or speed.
    pub fn install(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        frame: Frame,
        speed: f64,
        spin: &[f64],
    ) -> Option<TorsionTruckVehicle> {
        if !self.valid_layout() || spin.len() != 4 || !spin.iter().all(|x| x.is_finite()) {
            return None;
        }
        let v = &self.vehicle;
        let mut scene = world.clone();
        let mut shafts = train.clone();
        let mut links = couplings.clone();
        let chassis = v.chassis.install(&mut scene, frame, speed, false)?;
        let torsion = scene.torsion_count();
        let rear = self.rear.attach(&mut scene, &chassis, self.connector)?;
        let (part, mount) = &v.steering[0];
        let steering = part.install_link(&mut scene, chassis, *mount)?;
        let supports = [chassis, rear.chassis];
        let mut axles = Vec::with_capacity(2);
        for (i, (parts, &rates)) in v.axles.iter().zip(spin.as_chunks::<2>().0).enumerate() {
            let SuspensionSpec::Leaf(s) = &parts.suspension else {
                return None;
            };
            axles.push(Axle::Leaf(Box::new(s.install_mounted(
                &mut scene,
                &mut shafts,
                &mut links,
                supports[i],
                parts.location,
                rates,
                (i == 0).then_some(steering.link()),
            )?)));
        }
        let vehicle = v.finish(
            (&mut scene, &mut shafts, &mut links),
            &supports,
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
        Some(TorsionTruckVehicle {
            vehicle,
            rear,
            torsion,
        })
    }
}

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
                None,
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

#[cfg(test)]
mod tests {
    use super::{TorsionTruckSpec, TorsionTruckVehicle};
    use crate::{
        coupled::Couplings,
        math::{Frame, Quat, Vec3},
        physics::System,
        shaft::checkpoint::Train,
        vehicle_models,
        wheeled::SuspensionSpec,
    };
    use std::collections::BTreeMap;

    // LMTV_Vehicle with the text `from` of its description replaced by `to`, and `extra` parts.
    fn read(from: &str, to: &str, extra: &[(&str, &str)]) -> Option<TorsionTruckSpec> {
        let text = vehicle_models::json("LMTV_Vehicle").unwrap();
        assert!(text.contains(from), "{from} is not in {text}");
        let files = vehicle_models::input_files("LMTV_Vehicle").unwrap();
        let mut parts: BTreeMap<&str, &str> = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
        parts.extend(extra.iter().copied());
        TorsionTruckSpec::from_json(&text.replace(from, to), &parts)
    }

    fn spec() -> TorsionTruckSpec {
        read("", "", &[]).unwrap()
    }

    type Scene = (System, Train, Couplings);

    fn install(
        s: &mut Scene,
        spec: &TorsionTruckSpec,
        spin: &[f64],
    ) -> Option<TorsionTruckVehicle> {
        let x = 20. * s.0.torsion_count() as f64;
        let frame = Frame::new(Vec3::new(x, 0., 0.5), Quat::IDENTITY);
        spec.install(&mut s.0, &mut s.1, &mut s.2, frame, 0., spin)
    }

    // A scene that holds one truck, so that the torsion spring of the next one is not the first.
    fn scene() -> Scene {
        let mut s = (
            System::new(Vec3::ZERO),
            Train::default(),
            Couplings::default(),
        );
        assert_eq!(install(&mut s, &spec(), &[0.; 4]).unwrap().torsion, 0);
        s
    }

    #[test]
    fn default_wheelbase_is_the_distance_of_the_axles() {
        assert_eq!(spec().vehicle.wheelbase, 3.9);
        let text = r#""Wheelbase":3.9,"#;
        let bare = read(text, "", &[]).unwrap();
        assert!((bare.vehicle.wheelbase - 3.9).abs() < 1e-15);
    }

    #[test]
    fn torsion_is_the_spring_between_the_two_chassis() {
        let mut s = scene();
        let car = install(&mut s, &spec(), &[0.; 4]).unwrap();
        assert_eq!(car.torsion, 1);
        assert_eq!(s.0.torsion_count(), 2);
    }

    #[test]
    fn a_manifest_of_another_layout_is_refused() {
        let bar = vehicle_models::json("FMTV_AntirollBarRSD").unwrap();
        assert!(crate::antiroll::AntirollBarSpec::from_json(&bar).is_some());
        // The keys of the rear chassis; the steering has a "Chassis Index" of its own.
        let text = vehicle_models::json("LMTV_Vehicle").unwrap();
        let start = text.find("\"Rear Chassis\"").unwrap();
        let back = &text[start..start + text[start..].find('}').unwrap()];
        let index = r#""Chassis Index":-1.0"#;
        assert_eq!(back.matches(index).count(), 1);
        let rear = "\"Input File\":\"LMTV_ChassisRear\"";
        for (from, to) in [
            // The rear chassis on another chassis, a key without meaning and a chassis that is not there.
            (back, back.replace(index, r#""Chassis Index":0"#)),
            (
                back,
                back.replace(index, r#""Chassis Index":-1,"Stiffness":1"#),
            ),
            (rear, "\"Input File\":\"absent\"".to_owned()),
            (
                "\"Connector Input File\":\"LMTV_ChassisConnector\"",
                "\"Connector Input File\":\"FMTV_Wheel\"".to_owned(),
            ),
            // A steered rear axle and one on the main chassis.
            (
                "\"Suspension Input File\":\"LMTV_LeafspringAxle\"",
                "\"Suspension Input File\":\"FMTV_ToebarLeafspringAxle\"".to_owned(),
            ),
            // An anti-roll bar, which this truck does not install.
            (
                "\"Chassis Index\":0.0",
                "\"Chassis Index\":0.0,\"Antirollbar Input File\":\"FMTV_AntirollBarRSD\",\"Antirollbar Location\":[0,0,0]"
                    .to_owned(),
            ),
            // The rear axle before the front one.
            ("[-3.9,0.0,0.0]", "[3.9,0.0,0.0]".to_owned()),
        ] {
            let parts = [("FMTV_AntirollBarRSD", bar.as_str())];
            assert!(read(from, &to, &parts).is_none(), "{from} as {to}");
        }
        // A hitch in place of the torsion connector.
        let hitch =
            r#"{"Name":"hitch","Type":"ChassisConnector","Template":"ChassisConnectorHitch"}"#;
        assert!(crate::chassis::ConnectorSpec::from_json(hitch).is_some());
        assert!(read("", "", &[("LMTV_ChassisConnector", hitch)]).is_none());
    }

    #[test]
    fn install_refuses_an_edited_spec_and_keeps_the_systems() {
        let good = spec();
        let mut bad = Vec::new();
        for edit in [
            (|s| s.rear.front = None) as fn(&mut TorsionTruckSpec),
            |s| s.vehicle.steering_indices = vec![None, Some(0)],
            |s| s.vehicle.driven = vec![1],
            |s| s.vehicle.axles[1].location.x = 0.,
            |s| s.vehicle.axles[1].suspension = s.vehicle.axles[0].suspension.clone(),
            |s| s.vehicle.axles[0].suspension = s.vehicle.axles[1].suspension.clone(),
            |s| s.vehicle.axles.truncate(1),
            // The rear axle is behind the front one in its own chassis only.
            |s| s.rear.front.as_mut().unwrap().x -= 4.,
            // An anti-roll bar, which this truck does not install.
            |s| {
                let bar = vehicle_models::json("FMTV_AntirollBarRSD").unwrap();
                let bar = crate::antiroll::AntirollBarSpec::from_json(&bar).unwrap();
                s.vehicle.axles[0].bar = Some((bar, Vec3::ZERO));
            },
        ] {
            let mut s = good.clone();
            edit(&mut s);
            bad.push((s, vec![0.; 4]));
        }
        assert!(matches!(
            &good.vehicle.axles[1].suspension,
            SuspensionSpec::Leaf(_)
        ));
        bad.push((good.clone(), vec![0.; 3]));
        bad.push((good.clone(), vec![0.; 5]));
        bad.push((good, vec![0., 0., f64::NAN, 0.]));
        let mut s = scene();
        let before = format!("{s:?}");
        for (i, (spec, spin)) in bad.iter().enumerate() {
            assert!(install(&mut s, spec, spin).is_none(), "case {i}");
            assert_eq!(format!("{s:?}"), before, "case {i}");
        }
    }
}

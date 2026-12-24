//! The truck vehicle classes of [crate::vehicle_models::trucks] in the coupled scene.
use super::{coupled::COUPLINGS, geometry::DATA, shafts::TRAIN, world_source, WORLD};
use crate::{
    math::{Frame, Quat, Vec3},
    physics::System,
    vehicle_models::{self, trucks},
    wheeled::{Axle, MultiAxleSpec, ShaftVehicleSpec, TrailerSpec, WalkingBeamSpec},
};
use std::cell::RefCell;

/// Largest number of trucks that [truck_vehicle_add] keeps for one world.
pub const MAX_TRUCKS: usize = 64;

thread_local! {
    // The trucks that truck_vehicle_add installed: the number of their world (super::world_source) and their axles
    // in vehicle order. An add in another world drops the entries of the earlier worlds.
    static TRUCKS: RefCell<Vec<(u64, Vec<Axle>)>> = const { RefCell::new(Vec::new()) };
}

// The descriptions that truck_vehicle_add takes, by model code; Kraz is Kraz_tractor with Kraz_trailer.
const MODELS: [&str; 4] = [
    "Duro_Vehicle",
    "U401_Vehicle",
    "Kraz_tractor",
    "MTV_Vehicle",
];

// Reads the description `name` with the reader `read` and the input files it names.
fn spec<T>(
    name: &str,
    read: fn(&str, &std::collections::BTreeMap<&str, &str>) -> Option<T>,
) -> Option<T> {
    let files = vehicle_models::input_files(name)?;
    let parts = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
    read(&vehicle_models::json(name)?, &parts)
}

// An installed truck: its axles in vehicle order, then the bodies that DATA lists after the body count.
type Installed = (Vec<Axle>, Vec<usize>);

// Kraz_tractor and the Kraz_trailer on its chassis, both or neither: the trailer is installed on copies of the
// three systems that replace them only when it fits.
fn install_kraz(
    world: &mut System,
    train: &mut crate::shaft::checkpoint::Train,
    links: &mut crate::coupled::Couplings,
    frame: Frame,
    speed: f64,
    [fl, fr, rl, rr]: [f64; 4],
) -> Option<Installed> {
    let tractor_spec = spec("Kraz_tractor", MultiAxleSpec::from_json)?;
    let trailer_spec = spec("Kraz_trailer", TrailerSpec::from_json)?;
    let (mut w, mut t, mut l) = (world.clone(), train.clone(), links.clone());
    let tractor = tractor_spec.install(
        &mut w,
        &mut t,
        &mut l,
        frame,
        speed,
        &[fl, fr, rl, rr, rl, rr],
    )?;
    let trailer = trailer_spec.install(&mut w, &mut t, &mut l, &tractor.chassis, [rl, rr])?;
    (*world, *train, *links) = (w, t, l);
    let bodies = vec![tractor.chassis.body, trailer.chassis.body];
    Some((
        tractor.axles.into_iter().chain(trailer.axles).collect(),
        bodies,
    ))
}

/// Install the vehicle class of `model` (0 `Duro_Vehicle` with the roll
/// stabilizer of its Initialize, 1 `U401_Vehicle`, 2 `Kraz_tractor` with
/// `Kraz_trailer` on its chassis, 3 `MTV_Vehicle` with the walking beam) from
/// its description in the scene, the reference frame at the position (m) and
/// unit quaternion, with the forward speed (m/s) and the spindle speeds
/// (rad/s) of the front wheels (fl, fr) and of every rear wheel (rl, rr; the
/// trailer wheels too). DATA holds the body count of the world, the chassis
/// body, then for Duro the six stabilizer bodies and its ten joints, for Kraz
/// the trailer chassis body and for MTV the rear chassis body. The axles of
/// [truck_suspension_query] are those of the vehicle in order, for Kraz the
/// three of the tractor then the three of the trailer. The last DATA value is
/// the index of the truck that [truck_suspension_query] takes. Returns the
/// DATA length, or 0 with the scene unchanged for an unknown model, an
/// invalid pose or a world that holds [MAX_TRUCKS] trucks.
#[no_mangle]
pub extern "C" fn truck_vehicle_add(
    model: u32,
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    fl: f64,
    fr: f64,
    rl: f64,
    rr: f64,
) -> usize {
    if model as usize >= MODELS.len() {
        return 0;
    }
    let source = world_source();
    let full = TRUCKS.with_borrow_mut(|list| {
        list.retain(|(s, _)| *s == source);
        list.len() >= MAX_TRUCKS
    });
    if full {
        return 0;
    }
    let frame = Frame::new(Vec3::new(x, y, z), Quat::new(qw, qx, qy, qz));
    let spin = [fl, fr, rl, rr];
    let installed = WORLD.with_borrow_mut(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow_mut(|links| {
                let (axles, bodies) = match model {
                    0 => {
                        let spec = spec(MODELS[0], ShaftVehicleSpec::from_json)?;
                        let (car, s) =
                            trucks::install_duro(&spec, (world, train, links), frame, speed, spin)?;
                        let mut bodies = vec![car.chassis.body];
                        bodies.extend(s.bodies());
                        bodies.extend(s.joints());
                        (vec![car.front, car.rear], bodies)
                    }
                    1 => {
                        let spec = spec(MODELS[1], ShaftVehicleSpec::from_json)?;
                        let car = spec.install(world, train, links, frame, speed, spin)?;
                        (vec![car.front, car.rear], vec![car.chassis.body])
                    }
                    2 => install_kraz(world, train, links, frame, speed, spin)?,
                    _ => {
                        let spec = spec(MODELS[3], WalkingBeamSpec::from_json)?;
                        let truck = spec.install(
                            world,
                            train,
                            links,
                            frame,
                            speed,
                            &[fl, fr, rl, rr, rl, rr],
                        )?;
                        let bodies = vec![truck.vehicle.chassis.body, truck.rear.chassis.body];
                        (truck.vehicle.axles, bodies)
                    }
                };
                Some((axles, bodies, world.bodies().len()))
            })
        })
    });
    let Some((axles, bodies, count)) = installed else {
        return 0;
    };
    let index = TRUCKS.with_borrow_mut(|list| {
        list.push((source, axles));
        list.len() - 1
    });
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.push(count as f64);
        data.extend(bodies.into_iter().map(|id| id as f64));
        data.push(index as f64);
        data.len()
    })
}

/// [trucks::spring_query] and [trucks::shock_query] of side `side` (0 left, 1
/// right) of axle `axle` of the truck `truck` of [truck_vehicle_add]: DATA
/// holds the spring length (m), deformation (m) and force (N), then the shock
/// length (m), velocity (m/s) and force (N). Returns 6, or 0 for a truck,
/// axle or side out of range, a truck of an earlier world or IDs that no
/// longer match the world.
#[no_mangle]
pub extern "C" fn truck_suspension_query(truck: usize, axle: usize, side: usize) -> usize {
    let values = TRUCKS.with_borrow(|trucks| {
        let (source, axles) = trucks.get(truck)?;
        if *source != world_source() {
            return None;
        }
        let list: Vec<&Axle> = axles.iter().collect();
        WORLD.with_borrow(|world| {
            let spring = trucks::spring_query(&list, world, axle, side)?;
            let shock = trucks::shock_query(&list, world, axle, side)?;
            Some([
                spring.length,
                spring.deformation,
                spring.force,
                shock.length,
                shock.velocity,
                shock.force,
            ])
        })
    });
    let Some(values) = values else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

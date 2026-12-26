//! The truck vehicle classes of [crate::vehicle_models::truck_vehicle] in the coupled scene.
use super::{
    coupled::COUPLINGS,
    geometry::{DATA, INPUT},
    shafts::TRAIN,
    world_source, WORLD,
};
use crate::{
    math::{Frame, Quat, Vec3},
    vehicle_models::{
        truck_vehicle::{self, TruckVehicle, TRUCK_VEHICLES},
        trucks,
    },
    wheeled::Axle,
};
use std::cell::RefCell;

/// Largest number of trucks that [truck_vehicle_add] keeps for one world.
pub const MAX_TRUCKS: usize = 64;

thread_local! {
    // The trucks that truck_vehicle_add installed with the number of their world (super::world_source). An add in
    // another world drops the entries of the earlier worlds.
    static TRUCKS: RefCell<Vec<(u64, TruckVehicle)>> = const { RefCell::new(Vec::new()) };
}

// Runs `read` on the truck `index` of the present world.
fn with_truck<T>(index: usize, read: impl FnOnce(&TruckVehicle) -> Option<T>) -> Option<T> {
    TRUCKS.with_borrow(|trucks| {
        let (source, truck) = trucks.get(index)?;
        (*source == world_source()).then_some(())?;
        read(truck)
    })
}

fn write(values: Option<Vec<f64>>) -> usize {
    let Some(values) = values else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        *data = values;
        data.len()
    })
}

/// Install the vehicle class of `model`, an index of [TRUCK_VEHICLES], from
/// its description in the scene ([truck_vehicle::install]), the reference frame at the position (m) and
/// unit quaternion, with the forward speed (m/s) and the spindle speeds
/// (rad/s) of the front wheels (fl, fr) and of every rear wheel (rl, rr; the
/// trailer wheels too). DATA holds the body count of the world, the chassis
/// body, then for Duro the six stabilizer bodies and its ten joints, for Kraz
/// the trailer chassis body and for MTV and LMTV the rear chassis body. The axles of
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
    let Some(name) = TRUCK_VEHICLES.get(model as usize) else {
        return 0;
    };
    let source = world_source();
    let full = TRUCKS.with_borrow_mut(|list| {
        list.retain(|(s, _)| *s == source);
        list.len() >= MAX_TRUCKS
    });
    if full {
        return 0;
    }
    let frame = Frame::new(Vec3::new(x, y, z), Quat::new(qw, qx, qy, qz));
    let installed = WORLD.with_borrow_mut(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow_mut(|links| {
                let spin = [fl, fr, rl, rr];
                let truck =
                    truck_vehicle::install(name, (world, train, links), frame, speed, spin)?;
                Some((truck, world.bodies().len()))
            })
        })
    });
    let Some((truck, count)) = installed else {
        return 0;
    };
    let mut data = vec![count];
    data.extend(&truck.chassis);
    if let Some(s) = truck.stabilizer {
        data.extend(s.bodies());
        data.extend(s.joints());
    }
    data.push(TRUCKS.with_borrow_mut(|list| {
        list.push((source, truck));
        list.len() - 1
    }));
    write(Some(data.into_iter().map(|id| id as f64).collect()))
}

/// The spindle bodies (left, right) and spindle shafts (left, right) of axle
/// `axle` of the truck `truck` of [truck_vehicle_add] in DATA. Returns 4, or 0
/// for a truck or axle out of range or a truck of an earlier world.
#[no_mangle]
pub extern "C" fn truck_axle(truck: usize, axle: usize) -> usize {
    write(with_truck(truck, |t| {
        let a = t.axles.get(axle)?;
        let ids = a.spindles().into_iter().chain(a.shafts());
        Some(ids.map(|id| id as f64).collect())
    }))
}

/// [trucks::RollStabilizer::visualization_links] of the truck `truck` in DATA:
/// per cylinder its body, both ends in body axes (m), radius (m) and color
/// (3). Returns 88, or 0 for a truck without the stabilizer, out of range or
/// of an earlier world.
#[no_mangle]
pub extern "C" fn truck_stabilizer_links(truck: usize) -> usize {
    write(with_truck(truck, |t| {
        let s = t.stabilizer?;
        let links = WORLD.with_borrow(|w| s.visualization_links(w))?;
        let mut data = Vec::with_capacity(88);
        for (c, color) in links {
            data.push(c.body as f64);
            data.extend(c.ends.iter().flat_map(|p| [p.x, p.y, p.z]));
            data.extend([c.radius, color.r.into(), color.g.into(), color.b.into()]);
        }
        Some(data)
    }))
}

/// [TruckVehicle::debug_log] of the truck `truck` for the mask `what`. DATA
/// holds its own length, the number of axles with springs, the number with
/// shocks and the number of constraint blocks, per spring its length (m),
/// deformation (m) and force (N), left then right by axle, per shock its
/// length (m), velocity (m/s) and force (N), then per block the index of the
/// axle or steering, its side (0, 1, or 2 for a steering), its number of
/// joints and per joint the ID and the position (m) and rotation violation.
/// INPUT holds the joint names, one per line. Returns the length of INPUT in
/// bytes, or -1 with both buffers unchanged for a truck out of range or of an
/// earlier world, or IDs that no longer match the world.
#[no_mangle]
pub extern "C" fn truck_debug_log(truck: usize, what: u32) -> i32 {
    let log = with_truck(truck, |t| WORLD.with_borrow(|w| t.debug_log(w, what)));
    let Some(log) = log else {
        return -1;
    };
    let mut data = vec![
        0.,
        log.springs.len() as f64,
        log.shocks.len() as f64,
        log.constraints.len() as f64,
    ];
    let mut names = Vec::new();
    for q in log.springs.iter().flatten() {
        data.extend([q.length, q.deformation, q.force]);
    }
    for q in log.shocks.iter().flatten() {
        data.extend([q.length, q.velocity, q.force]);
    }
    for b in &log.constraints {
        data.extend([
            b.index as f64,
            b.side.unwrap_or(2) as f64,
            b.joints.len() as f64,
        ]);
        for j in &b.joints {
            data.extend([j.joint as f64, j.violation.position, j.violation.rotation]);
            names.push(&*j.name);
        }
    }
    data[0] = data.len() as f64;
    let text = names.join("\n");
    write(Some(data));
    set_input(text)
}

/// [truck_vehicle::hardpoints] of the vehicle class named in INPUT: DATA holds
/// the number of points, then per point the axle index and its location (3
/// values); INPUT holds the point names, one per line. Returns the length of
/// INPUT in bytes, or -1 with both buffers unchanged for a class without the
/// method.
#[no_mangle]
pub extern "C" fn truck_hardpoints(compiled_quirks: bool) -> i32 {
    let axles = INPUT.with_borrow(|bytes| {
        truck_vehicle::hardpoints(std::str::from_utf8(bytes).ok()?, compiled_quirks)
    });
    let Some(axles) = axles else {
        return -1;
    };
    let mut data = vec![0.];
    let mut names = Vec::new();
    for a in &axles {
        for (name, p) in &a.points {
            names.push(*name);
            data.extend([a.axle as f64, p.x, p.y, p.z]);
        }
    }
    data[0] = names.len() as f64;
    write(Some(data));
    set_input(names.join("\n"))
}

fn set_input(text: String) -> i32 {
    let n = text.len() as i32;
    INPUT.with(|input| input.replace(text.into_bytes()));
    n
}

/// [trucks::spring_query] and [trucks::shock_query] of side `side` (0 left, 1
/// right) of axle `axle` of the truck `truck` of [truck_vehicle_add]: DATA
/// holds the spring length (m), deformation (m) and force (N), then the shock
/// length (m), velocity (m/s) and force (N). Returns 6, or 0 for a truck,
/// axle or side out of range, a truck of an earlier world or IDs that no
/// longer match the world.
#[no_mangle]
pub extern "C" fn truck_suspension_query(truck: usize, axle: usize, side: usize) -> usize {
    write(with_truck(truck, |t| {
        let list: Vec<&Axle> = t.axles.iter().collect();
        WORLD.with_borrow(|world| {
            let spring = trucks::spring_query(&list, world, axle, side)?;
            let shock = trucks::shock_query(&list, world, axle, side)?;
            Some(vec![
                spring.length,
                spring.deformation,
                spring.force,
                shock.length,
                shock.velocity,
                shock.force,
            ])
        })
    }))
}

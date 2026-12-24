use super::{super::geometry::DATA, has_room, TRAIN};
use crate::shaft::{
    ElasticGear, GearChain, GearMesh, GearNetwork, GearPair, GearState, Link, Shaft,
};
use std::cell::RefCell;

thread_local! {
    static NETWORK: RefCell<Option<GearNetwork>> = const { RefCell::new(None) };
    static CHAIN:RefCell<Option<GearChain>> = const { RefCell::new(None) };
    static PAIR: RefCell<Option<GearPair>> = const { RefCell::new(None) };
}

fn fields(state: GearState) -> [f64; 7] {
    [
        state.slip,
        state.rate,
        state.tooth_torque,
        state.torques[0],
        state.torques[1],
        state.energy,
        state.loss_power,
    ]
}

#[no_mangle]
pub extern "C" fn shaft_compliant_state(id: usize) -> usize {
    TRAIN
        .with_borrow(|train| {
            let state = train.links.get(id)?.compliant_gear_state(&train.shafts)?;
            DATA.with_borrow_mut(|values| {
                values.clear();
                values.extend(fields(state));
                Some(values.len())
            })
        })
        .unwrap_or(0)
}

/// ChShaftsElasticGear between shafts `a` and `b` of the train: tooth stiffness in N/m, damping in N·s/m, radius
/// of A in m, signed ratio and rest phase of A in rad, and [ElasticGear::compiled_quirks]. Returns false and adds
/// nothing for invalid values.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn shaft_elastic_gear(
    a: usize,
    b: usize,
    stiffness: f64,
    damping: f64,
    radius_a: f64,
    ratio: f64,
    rest: f64,
    compiled_quirks: bool,
) -> bool {
    if !TRAIN.with_borrow(has_room) {
        return false;
    }
    let gear = ElasticGear {
        stiffness,
        damping,
        radius_a,
        ratio,
        rest,
        compiled_quirks,
    };
    TRAIN.with_borrow_mut(|train| {
        let Some(link) = Link::elastic_gear(a, b, gear, &train.shafts) else {
            return false;
        };
        train.links.push(link);
        true
    })
}

/// ChShaftsTorsionSpringDamper as compiled in a ChSystem (`Link::torsion_damper_compiled`): stiffness in N m/rad,
/// damping in N m s/rad and rest phase in rad. Read it with `shaft_elastic_gear_state` at radius 1.
#[no_mangle]
pub extern "C" fn shaft_torsion_compiled_add(
    a: usize,
    b: usize,
    stiffness: f64,
    damping: f64,
    rest: f64,
) -> bool {
    if !TRAIN.with_borrow(has_room) {
        return false;
    }
    TRAIN.with_borrow_mut(|train| {
        let Some(link) =
            Link::torsion_damper_compiled(a, b, stiffness, damping, rest, &train.shafts)
        else {
            return false;
        };
        train.links.push(link);
        true
    })
}

/// The compliant gear fields of link `id`, then `GetContactForce` in N for the radius of A in m given at creation.
/// Returns 8, or 0 for another link or an invalid radius.
#[no_mangle]
pub extern "C" fn shaft_elastic_gear_state(id: usize, radius_a: f64) -> usize {
    TRAIN
        .with_borrow(|train| {
            let link = train.links.get(id)?;
            let &Link::CompliantGear { ratio, .. } = link else {
                return None;
            };
            let state = link.compliant_gear_state(&train.shafts)?;
            let gear = ElasticGear {
                stiffness: 0.,
                damping: 0.,
                radius_a,
                ratio,
                rest: 0.,
                compiled_quirks: false,
            };
            let force =
                (radius_a.is_finite() && radius_a > 0.).then(|| gear.contact_force(state))??;
            DATA.with_borrow_mut(|values| {
                values.clear();
                values.extend(fields(state));
                values.push(force);
                Some(values.len())
            })
        })
        .unwrap_or(0)
}

fn shaft(data: &[f64]) -> Option<Shaft> {
    let &[inertia, angle, speed, fixed, _] = data else {
        return None;
    };
    Some(Shaft {
        inertia,
        angle,
        speed,
        torque: 0.,
        fixed: match fixed {
            0. => false,
            1. => true,
            _ => return None,
        },
    })
}

/// Each shaft supplies inertia, angle, speed, fixed flag and acceleration.
#[no_mangle]
pub extern "C" fn gear_pair_init(
    ratio: f64,
    stiffness: f64,
    damping: f64,
    alpha: f64,
    multiplier: f64,
) -> bool {
    let Some(pair) = DATA.with_borrow(|v| {
        let data: &[f64; 10] = v.as_slice().try_into().ok()?;
        GearPair::new(
            [shaft(&data[..5])?, shaft(&data[5..])?],
            ratio,
            stiffness,
            damping,
            alpha,
        )?
        .with_history([data[4], data[9]], multiplier)
    }) else {
        return false;
    };
    PAIR.with(|state| state.replace(Some(pair)));
    true
}

#[no_mangle]
pub extern "C" fn gear_pair_step(dt: f64, torque_a: f64, torque_b: f64) -> bool {
    PAIR.with_borrow_mut(|state| {
        state
            .as_mut()
            .is_some_and(|pair| pair.step(dt, [torque_a, torque_b]).is_some())
    })
}

#[no_mangle]
pub extern "C" fn gear_pair_state() -> usize {
    PAIR.with_borrow(|state| {
        let Some(pair) = state else {
            return 0;
        };
        DATA.with_borrow_mut(|values| {
            values.clear();
            values.extend(fields(pair.state()));
            for (s, a) in pair.shafts().iter().zip(pair.acceleration()) {
                values.extend([s.angle, s.speed, a]);
            }
            values.extend(pair.reactions());
            values.push(pair.multiplier());
            values.len()
        })
    })
}

/// Packed shaft rows as in gear_pair_init followed by one ratio, stiffness,
/// damping and initial reaction multiplier per consecutive mesh.
#[no_mangle]
pub extern "C" fn gear_chain_init(count: usize, alpha: f64) -> bool {
    if !(2..=4096).contains(&count) {
        return false;
    }
    let Some(chain) = DATA.with_borrow(|v| {
        if v.len() != 9 * count - 4 {
            return None;
        }
        let (head, tail) = v.split_at(5 * count);
        let mut shafts = Vec::with_capacity(count);
        let mut acceleration = Vec::with_capacity(count);
        for data in head.as_chunks::<5>().0 {
            shafts.push(shaft(data)?);
            acceleration.push(data[4]);
        }
        let mut gears = Vec::with_capacity(count - 1);
        let mut multipliers = Vec::with_capacity(count - 1);
        for &[ratio, stiffness, damping, m] in tail.as_chunks::<4>().0 {
            gears.push(GearMesh {
                ratio,
                stiffness,
                damping,
            });
            multipliers.push(m);
        }
        GearChain::new(shafts, &gears, alpha)?.with_history(&acceleration, &multipliers)
    }) else {
        return false;
    };
    CHAIN.with(|state| state.replace(Some(chain)));
    true
}

#[no_mangle]
pub extern "C" fn gear_chain_step(dt: f64) -> bool {
    CHAIN.with_borrow_mut(|state| {
        state
            .as_mut()
            .is_some_and(|chain| DATA.with_borrow(|t| chain.step(dt, t).is_some()))
    })
}

#[no_mangle]
pub extern "C" fn gear_chain_state() -> usize {
    CHAIN
        .with_borrow(|state| {
            let chain = state.as_ref()?;
            DATA.with_borrow_mut(|values| {
                values.clear();
                for (s, &a) in chain.shafts().iter().zip(chain.acceleration()) {
                    values.extend([s.angle, s.speed, a]);
                }
                for (i, &g) in chain.states().iter().enumerate() {
                    values.extend(fields(g));
                    values.extend(chain.reactions(i)?);
                    values.push(chain.multipliers()[i]);
                }
                Some(values.len())
            })
        })
        .unwrap_or(0)
}

/// Shaft tuples as for gear_chain_init, followed by gear tuples
/// (shaft A, shaft B, ratio, stiffness, damping). Initial acceleration is zero.
#[no_mangle]
pub extern "C" fn gear_network_init(
    n: usize,
    a: usize,
    b: usize,
    capacity: f64,
    alpha: f64,
) -> bool {
    let Some(network) = DATA.with_borrow(|v| {
        if !(2..=256).contains(&n) || v.len() < 5 * n {
            return None;
        }
        let (head, tail) = v.split_at(5 * n);
        let shafts = head
            .as_chunks::<5>()
            .0
            .iter()
            .map(|s| if s[4] == 0. { shaft(s) } else { None })
            .collect::<Option<Vec<_>>>()?;
        let (rows, rest) = tail.as_chunks::<5>();
        if !rest.is_empty() || rows.len() > 4096 {
            return None;
        }
        let mut gears = Vec::with_capacity(rows.len());
        for &[i, j, ratio, stiffness, damping] in rows {
            if i as usize as f64 != i || j as usize as f64 != j {
                return None;
            }
            gears.push((
                i as usize,
                j as usize,
                GearMesh {
                    ratio,
                    stiffness,
                    damping,
                },
            ));
        }
        GearNetwork::new(shafts, &gears, [a, b], capacity, alpha)
    }) else {
        return false;
    };
    NETWORK.with(|state| state.replace(Some(network)));
    true
}

#[no_mangle]
pub extern "C" fn gear_network_step(dt: f64, modulation: f64) -> bool {
    NETWORK.with_borrow_mut(|state| {
        state
            .as_mut()
            .is_some_and(|network| DATA.with_borrow(|v| network.step(dt, v, modulation).is_some()))
    })
}

#[no_mangle]
pub extern "C" fn gear_network_state() -> usize {
    NETWORK.with_borrow(|state| {
        let Some(network) = state else { return 0 };
        DATA.with_borrow_mut(|values| {
            values.clear();
            let r = network.report();
            values.extend([
                f64::from(r.slipping),
                r.angle,
                r.speed,
                r.reactions[0],
                r.reactions[1],
                r.kinetic,
                r.applied_work,
                r.damping_loss,
                r.clutch_work,
            ]);
            for (shaft, &acceleration) in network.shafts().iter().zip(network.acceleration()) {
                values.extend([shaft.angle, shaft.speed, acceleration]);
            }
            let mut i = 0;
            while let Some((mesh, reactions)) = network.gear(i) {
                values.extend(fields(mesh));
                values.extend(reactions);
                i += 1;
            }
            values.len()
        })
    })
}

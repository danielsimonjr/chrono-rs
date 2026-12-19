//! MacPherson strut, single-wishbone and multi-link independent suspension installation.
use super::{
    coupled::COUPLINGS,
    geometry::{DATA, INPUT},
    shafts::TRAIN,
    WORLD,
};
use crate::{
    axle::{MultiLinkAxle, MultiLinkSpec, SingleAxle, SingleSpec, StrutAxle, StrutSpec},
    coupled::Couplings,
    math::Vec3,
    physics::System,
    shaft::checkpoint::Train,
};

pub(super) fn install<S, A>(
    size: usize,
    steering: i32,
    parse: fn(&str) -> Option<S>,
    build: impl FnOnce(S, &mut System, &mut Train, &mut Couplings, Option<usize>) -> Option<A>,
    write: fn(&mut Vec<f64>, A),
) -> usize {
    if steering < -1 {
        return 0;
    }
    let steering = usize::try_from(steering).ok();
    let Some(spec) = INPUT.with_borrow(|bytes| parse(std::str::from_utf8(bytes).ok()?)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(size).is_err() {
            return 0;
        }
        let axle = WORLD.with_borrow_mut(|world| {
            TRAIN.with_borrow_mut(|train| {
                COUPLINGS
                    .with_borrow_mut(|couplings| build(spec, world, train, couplings, steering))
            })
        });
        let Some(axle) = axle else {
            return 0;
        };
        write(data, axle);
        debug_assert_eq!(data.len(), size);
        data.len()
    })
}

/// Install a strut axle from INPUT JSON. Use -1 for chassis-mounted tie rods.
#[no_mangle]
pub extern "C" fn strut_axle_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
) -> usize {
    install(
        30,
        steering,
        StrutSpec::from_json,
        |spec, world, train, couplings, rack| {
            spec.install(
                world,
                train,
                couplings,
                chassis,
                Vec3::new(x, y, z),
                [left, right],
                rack,
            )
        },
        write_strut,
    )
}

/// Install a single-wishbone axle from INPUT JSON. Use -1 for chassis-mounted tie rods.
#[no_mangle]
pub extern "C" fn single_axle_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
) -> usize {
    install(
        21,
        steering,
        SingleSpec::from_json,
        |spec, world, train, couplings, rack| {
            spec.install(
                world,
                train,
                couplings,
                chassis,
                Vec3::new(x, y, z),
                [left, right],
                rack,
            )
        },
        write_single,
    )
}

/// Install a multi-link axle from INPUT JSON. Use -1 for chassis-mounted tie rods.
#[no_mangle]
pub extern "C" fn multi_axle_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
) -> usize {
    install(
        35,
        steering,
        MultiLinkSpec::from_json,
        |spec, world, train, couplings, rack| {
            spec.install(
                world,
                train,
                couplings,
                chassis,
                Vec3::new(x, y, z),
                [left, right],
                rack,
            )
        },
        write_multi,
    )
}

fn write_pairs(data: &mut Vec<f64>, pairs: impl IntoIterator<Item = [usize; 2]>) {
    for pair in pairs {
        data.extend(pair.map(|id| id as f64));
    }
}

/// Left/right pairs, one reserved value and track. The reserved slot
/// distinguishes this record from the 29-value three-link layout.
pub(super) fn write_strut(data: &mut Vec<f64>, axle: StrutAxle) {
    write_pairs(
        data,
        [
            axle.spindles,
            axle.hubs,
            axle.shafts,
            axle.couplings,
            axle.uprights,
            axle.shocks,
            axle.springs,
            axle.hinges,
            axle.tierods,
            axle.lower,
            axle.struts,
            axle.balls,
            axle.cylinders,
            axle.universals,
        ],
    );
    data.extend([0., axle.track]);
}

/// Left/right pairs, followed by left then right ball joint triples and
/// left then right universal joint pairs. Track width is last.
pub(super) fn write_multi(data: &mut Vec<f64>, axle: MultiLinkAxle) {
    write_pairs(
        data,
        [
            axle.spindles,
            axle.hubs,
            axle.shafts,
            axle.couplings,
            axle.uprights,
            axle.shocks,
            axle.springs,
            axle.hinges,
            axle.tierods,
            axle.upper,
            axle.lateral,
            axle.trailing,
        ],
    );
    for row in axle.balls {
        data.extend(row.map(|id| id as f64));
    }
    write_pairs(data, axle.universals);
    data.push(axle.track);
}

/// Left/right component IDs followed by track width in metres.
pub(super) fn write_single(data: &mut Vec<f64>, axle: SingleAxle) {
    write_pairs(
        data,
        [
            axle.spindles,
            axle.hubs,
            axle.shafts,
            axle.couplings,
            axle.uprights,
            axle.shocks,
            axle.arms,
            axle.hinges,
            axle.kingpins,
            axle.tierods,
        ],
    );
    data.push(axle.track);
}

//! MacPherson strut, single-wishbone and multi-link independent suspension installation.
use super::{
    coupled::COUPLINGS,
    geometry::{DATA, INPUT},
    shafts::TRAIN,
    WORLD,
};
use crate::{
    axle::{MultiLinkAxle, MultiLinkSpec, SingleAxle, SingleSpec, StrutAxle, StrutSpec, Tierod},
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
        41,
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
        33,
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
        47,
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

/// Left/right pairs with the arm revolutes and tie rod distance constraints optional (-1), track width, then the arm
/// bushing and tie rod tail of [`write_arm_and_tierods`] (41 values).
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
        ],
    );
    data.extend(axle.hinges.map(optional));
    data.extend(axle.tierods.map(optional));
    write_pairs(
        data,
        [
            axle.lower,
            axle.struts,
            axle.balls,
            axle.cylinders,
            axle.universals,
        ],
    );
    data.push(axle.track);
    write_arm_and_tierods(data, axle.bushings, axle.links);
}

/// An optional ID, -1 for None.
fn optional(id: Option<usize>) -> f64 {
    id.map_or(-1., |id| id as f64)
}

/// The tail of the layouts of the MacPherson strut, multi-link and single wishbone: for the left then the right side,
/// the bushing of the arm pivot, then the tie rod body, its universal and spherical joints and its spherical and
/// universal bushings (12 values, -1 for an absent item).
fn write_arm_and_tierods(data: &mut Vec<f64>, arm: [Option<usize>; 2], links: Option<[Tierod; 2]>) {
    for side in 0..2 {
        data.push(optional(arm[side]));
        let link = links.map(|l| l[side]);
        data.push(optional(link.map(|l| l.body)));
        data.extend([link.and_then(|l| l.universal), link.and_then(|l| l.ball)].map(optional));
        let pair = link.and_then(|l| l.bushings);
        data.extend(pair.map_or([-1.; 2], |ids| ids.map(|id| id as f64)));
    }
}

/// Left/right pairs with the tie rod distance constraints optional (-1), left then right ball joint triples, left then
/// right universal joint pairs, track width, then the tie rod tail of [`write_arm_and_tierods`] with no arm bushing
/// (47 values).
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
        ],
    );
    data.extend(axle.tierods.map(optional));
    write_pairs(data, [axle.upper, axle.lateral, axle.trailing]);
    for row in axle.balls {
        data.extend(row.map(|id| id as f64));
    }
    write_pairs(data, axle.universals);
    data.push(axle.track);
    write_arm_and_tierods(data, [None; 2], axle.links);
}

/// Left/right component IDs with the arm revolutes and tie rod distance constraints optional (-1), track width in
/// metres, then the arm bushing and tie rod tail of [`write_arm_and_tierods`] (33 values).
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
        ],
    );
    data.extend(axle.hinges.map(optional));
    data.extend(axle.kingpins.map(|id| id as f64));
    data.extend(axle.tierods.map(optional));
    data.push(axle.track);
    write_arm_and_tierods(data, axle.bushings, axle.links);
}

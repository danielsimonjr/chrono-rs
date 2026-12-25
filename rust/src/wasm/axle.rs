//! Axle installation in the coupled rigid-body and shaft system.
use super::{
    coupled::COUPLINGS,
    geometry::{DATA, INPUT},
    shafts::TRAIN,
    WORLD,
};
use crate::{
    axle::{
        AxleGuidance, GenericAxle, GenericSpec, GuidedAxle, GuidedSpec, LeafAxle, LeafSpec,
        ReducedAxle, ReducedSpec, RigidAxle, RigidAxleSpec, SaeAxle, SaeSpec, SolidAxle, SolidSpec,
        TruckAxle, TruckSpec,
    },
    joints::{Joint, Mode},
    math::Vec3,
};

/// Read one UTF-8 axle description and return left/right spindle, hub,
/// shaft and coupling IDs, optional tube and pin IDs (-1 if absent), and
/// track width. The return value is the number of doubles, or zero on failure.
#[no_mangle]
pub extern "C" fn rigid_axle_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
) -> usize {
    let location = Vec3::new(x, y, z);
    if !location.is_finite() || !left.is_finite() || !right.is_finite() {
        return 0;
    }
    let spec =
        INPUT.with_borrow(|bytes| RigidAxleSpec::from_json(std::str::from_utf8(bytes).ok()?));
    let Some(spec) = spec else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        // Reserve before installation so allocation failure cannot orphan parts.
        data.clear();
        if data.try_reserve_exact(11).is_err() {
            return 0;
        }
        let axle = WORLD.with_borrow_mut(|world| {
            TRAIN.with_borrow_mut(|train| {
                COUPLINGS.with_borrow_mut(|couplings| {
                    spec.install(world, train, couplings, chassis, location, [left, right])
                })
            })
        });
        let Some(axle) = axle else {
            return 0;
        };
        write_rigid(data, axle);
        data.len()
    })
}

pub(super) fn write_rigid(data: &mut Vec<f64>, axle: RigidAxle) {
    // Every wasm32 index is exactly representable as an f64.
    for pair in [axle.spindles, axle.hubs, axle.shafts, axle.couplings] {
        data.extend(pair.map(|id| id as f64));
    }
    data.extend([
        axle.tube.map_or(-1., |id| id as f64),
        axle.pin.map_or(-1., |id| id as f64),
        axle.track,
    ]);
}

/// Install a leaf-spring or toe-bar leaf-spring axle from INPUT JSON.
/// A steering ID of -1 omits a separate steering link.
#[no_mangle]
pub extern "C" fn leaf_axle_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
) -> usize {
    super::independent::install(
        26,
        steering,
        LeafSpec::from_json,
        |spec, world, train, couplings, link| {
            spec.install(
                world,
                train,
                couplings,
                chassis,
                Vec3::new(x, y, z),
                [left, right],
                link,
            )
        },
        write_leaf,
    )
}

/// Left/right pairs, tube and guide IDs, optional steering and track width.
pub(super) fn write_leaf(data: &mut Vec<f64>, axle: LeafAxle) {
    for pair in [
        axle.spindles,
        axle.hubs,
        axle.shafts,
        axle.couplings,
        axle.springs,
        axle.shocks,
    ] {
        data.extend(pair.map(|id| id as f64));
    }
    data.extend([axle.tube as f64, axle.guide as f64]);
    if let Some(toe) = axle.steering {
        data.extend(toe.knuckles.map(|id| id as f64));
        data.extend(toe.kingpins.map(|id| id as f64));
        data.extend(
            [
                toe.tierod,
                toe.draglink,
                toe.tierod_ball,
                toe.tierod_universal,
                toe.draglink_ball,
                toe.draglink_knuckle,
                toe.actuated,
            ]
            .map(|id| id as f64),
        );
    } else {
        data.extend([-1.; 11]);
    }
    data.push(axle.track);
}

/// Install a push-pipe, rigid Panhard or De Dion suspension from INPUT JSON.
#[no_mangle]
pub extern "C" fn guided_axle_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
) -> usize {
    super::independent::install(
        36,
        steering,
        GuidedSpec::from_json,
        |spec, world, train, couplings, link| {
            spec.install(
                world,
                train,
                couplings,
                chassis,
                Vec3::new(x, y, z),
                [left, right],
                link,
            )
        },
        write_guided,
    )
}

/// The common 26-value axle record followed by a tag and nine linkage slots.
pub(super) fn write_guided(data: &mut Vec<f64>, axle: GuidedAxle) {
    write_leaf(data, axle.base);
    match axle.guidance {
        AxleGuidance::Panhard(link) => {
            data.extend([0., link.rod as f64]);
            data.extend(link.balls.map(|id| id as f64));
            if let Some(bar) = link.bar {
                for pair in [bar.arms, bar.hinges, bar.slides] {
                    data.extend(pair.map(|id| id as f64));
                }
            } else {
                data.extend([-1.; 6]);
            }
        }
        AxleGuidance::DeDion(link) => {
            data.extend([1., link.center as f64]);
            data.extend(link.sides.map(|id| id as f64));
            data.push(link.pivot as f64);
            data.extend(link.center_balls.map(|id| id as f64));
            data.extend(link.chassis_balls.map(|id| id as f64));
            data.push(-1.);
        }
    }
}

/// The leaf axle, two leaf assemblies of 16 values and five bushing IDs per side.
pub(super) const SAE_SIZE: usize = 26 + 2 * 16 + 2 * 5;

/// Install an SAE leaf-spring axle, optionally with toe-bar steering.
#[no_mangle]
pub extern "C" fn sae_axle_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
) -> usize {
    super::independent::install(
        SAE_SIZE,
        steering,
        SaeSpec::from_json,
        |spec, world, train, couplings, link| {
            spec.install(
                world,
                train,
                couplings,
                chassis,
                Vec3::new(x, y, z),
                [left, right],
                link,
            )
        },
        write_sae,
    )
}

/// Common leaf axle followed by left and right assemblies, front ID first.
pub(super) fn write_sae(data: &mut Vec<f64>, axle: SaeAxle) {
    write_leaf(data, axle.base);
    let optional = |id: Option<usize>| id.map_or(-1., |id| id as f64);
    for side in axle.sides {
        data.extend([side.shackle as f64, optional(side.shackle_hinge)]);
        for pair in [side.leaves, side.clamps, side.balls] {
            data.extend(pair.map(|id| id as f64));
        }
        for pair in [side.leaf_hinges, side.clamp_hinges] {
            data.extend(pair.map(optional));
        }
        for pair in [side.vertical, side.lateral] {
            data.extend(pair.map(|id| id as f64));
        }
    }
    // The bushings of each side: shackle, clamp-leaf front and rear, clamp-tube front and rear (-1 for a joint).
    for side in axle.sides {
        data.push(optional(side.shackle_bushing));
        data.extend(side.leaf_bushings.map(optional));
        data.extend(side.clamp_bushings.map(optional));
    }
}

/// Install an explicit suspension graph. A steering reference needs a link.
#[no_mangle]
pub extern "C" fn generic_axle_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
) -> usize {
    super::independent::install(
        24,
        steering,
        GenericSpec::from_json,
        |spec, world, train, couplings, link| {
            spec.install(
                world,
                train,
                couplings,
                chassis,
                Vec3::new(x, y, z),
                [left, right],
                link,
            )
        },
        write_generic,
    )
}

/// The graph installer assigns consecutive IDs to each group in JSON order. A start and length per group (bodies,
/// joints, distance constraints, springs, rotational springs, bushings) keeps the record independent of graph size;
/// the antiroll attachment and track follow (24 values).
pub(super) fn write_generic(data: &mut Vec<f64>, axle: GenericAxle) {
    for pair in [axle.spindles, axle.hubs, axle.shafts, axle.couplings] {
        data.extend(pair.map(|id| id as f64));
    }
    for ids in [
        axle.bodies,
        axle.joints,
        axle.distances,
        axle.springs,
        axle.torsions,
        axle.bushings,
    ] {
        debug_assert!(ids.windows(2).all(|p| p[1] == p[0] + 1));
        data.extend([ids.first().copied().unwrap_or(0) as f64, ids.len() as f64]);
    }
    // Include an attachment count to distinguish this layout from single wishbones.
    data.extend(match axle.antiroll {
        Some([left, right]) => [2., left as f64, right as f64],
        None => [0., -1., -1.],
    });
    data.push(axle.track);
}

/// Install a solid axle with a bell crank and track bar from INPUT JSON.
#[no_mangle]
pub extern "C" fn solid_axle_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
) -> usize {
    super::independent::install(
        SOLID_SIZE,
        steering,
        SolidSpec::from_json,
        |spec, world, train, couplings, link| {
            spec.install(
                world,
                train,
                couplings,
                chassis,
                Vec3::new(x, y, z),
                [left, right],
                link,
            )
        },
        write_solid,
    )
}

const SOLID_SIZE: usize = 42;

/// Both installations use the same left/right pairs and joint ordering.
pub(super) fn write_solid(data: &mut Vec<f64>, axle: SolidAxle) {
    for pair in [
        axle.spindles,
        axle.hubs,
        axle.shafts,
        axle.couplings,
        axle.springs,
        axle.shocks,
    ] {
        data.extend(pair.map(|id| id as f64));
    }
    data.extend(
        [
            axle.tube,
            axle.trackbar,
            axle.tierod,
            axle.draglink,
            axle.bell_crank,
        ]
        .map(|id| id as f64),
    );
    for pair in [
        axle.knuckles,
        axle.kingpins,
        axle.upper,
        axle.lower,
        axle.universals[0],
        axle.universals[1],
        axle.balls[0],
        axle.balls[1],
        axle.trackbar_balls,
    ] {
        data.extend(pair.map(|id| id as f64));
    }
    data.extend(
        [
            axle.tierod_ball,
            axle.tierod_universal,
            axle.draglink_ball,
            axle.draglink_universal,
            axle.bell_hinge,
            axle.bell_plane,
        ]
        .map(|id| id as f64),
    );
    data.push(axle.track);
}

/// Install a solid three-link truck axle, optionally with bell-crank steering.
#[no_mangle]
pub extern "C" fn truck_axle_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
) -> usize {
    super::independent::install(
        38,
        steering,
        TruckSpec::from_json,
        |spec, world, train, couplings, link| {
            spec.install(
                world,
                train,
                couplings,
                chassis,
                Vec3::new(x, y, z),
                [left, right],
                link,
            )
        },
        write_truck,
    )
}

/// Nine left/right pairs, four central IDs, fifteen steering IDs and track.
pub(super) fn write_truck(data: &mut Vec<f64>, axle: TruckAxle) {
    for pair in [
        axle.spindles,
        axle.hubs,
        axle.shafts,
        axle.couplings,
        axle.springs,
        axle.shocks,
        axle.links,
        axle.balls,
        axle.universals,
    ] {
        data.extend(pair.map(|id| id as f64));
    }
    data.extend(
        [
            axle.tube,
            axle.triangle,
            axle.triangle_hinge,
            axle.triangle_ball,
        ]
        .map(|id| id as f64),
    );
    if let Some(steering) = axle.steering {
        for pair in [
            steering.knuckles,
            steering.kingpins,
            steering.tierods,
            steering.knuckle_balls,
            steering.bell_balls,
        ] {
            data.extend(pair.map(|id| id as f64));
        }
        data.extend(
            [
                steering.bell_crank,
                steering.bell_hinge,
                steering.draglink,
                steering.draglink_ball,
                steering.draglink_universal,
            ]
            .map(|id| id as f64),
        );
    } else {
        data.extend([-1.; 15]);
    }
    data.push(axle.track);
}

/// Install a reduced suspension. A steering body of -1 attaches the tie rods
/// to the chassis. Each component pair and the two rod groups are left first.
#[no_mangle]
pub extern "C" fn reduced_axle_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
) -> usize {
    reduced_axle_add_with_hubs(chassis, x, y, z, left, right, steering, false)
}

/// The optional marker-based hub differs from the legacy hinge in
/// body ordering and on brake lock and release.
#[no_mangle]
pub extern "C" fn reduced_axle_add_with_hubs(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
    lock_hubs: bool,
) -> usize {
    let location = Vec3::new(x, y, z);
    if !location.is_finite() || !left.is_finite() || !right.is_finite() || steering < -1 {
        return 0;
    }
    let steering = usize::try_from(steering).ok();
    let spec = INPUT.with_borrow(|bytes| ReducedSpec::from_json(std::str::from_utf8(bytes).ok()?));
    let Some(spec) = spec else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(23).is_err() {
            return 0;
        }
        let axle = WORLD.with_borrow_mut(|world| {
            TRAIN.with_borrow_mut(|train| {
                COUPLINGS.with_borrow_mut(|couplings| {
                    spec.install_with_hubs(
                        world,
                        train,
                        couplings,
                        chassis,
                        location,
                        [left, right],
                        steering,
                        lock_hubs,
                    )
                })
            })
        });
        let Some(axle) = axle else {
            return 0;
        };
        write_reduced(data, axle);
        data.len()
    })
}

/// Append 23 values in the same order for standalone and vehicle installations.
pub(super) fn write_reduced(data: &mut Vec<f64>, axle: ReducedAxle) {
    for pair in [
        axle.spindles,
        axle.hubs,
        axle.shafts,
        axle.couplings,
        axle.uprights,
        axle.shocks,
    ] {
        data.extend(pair.map(|id| id as f64));
    }
    for rods in axle.rods {
        data.extend(rods.map(|id| id as f64));
    }
    data.push(axle.track);
}

#[no_mangle]
pub extern "C" fn spring_count() -> usize {
    WORLD.with_borrow(|world| world.spring_count())
}

#[no_mangle]
pub extern "C" fn spring_state(id: usize) -> usize {
    let Some(state) = WORLD.with_borrow(|world| world.spring_state(id)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(3).is_err() {
            return 0;
        }
        data.extend([state.length, state.velocity, state.force]);
        data.len()
    })
}

/// The world end points of spring `id` (on its first body, then its second) and its rest length: seven values in
/// DATA, or 0 for an unknown ID or an invalid body state.
#[no_mangle]
pub extern "C" fn spring_geometry(id: usize) -> usize {
    let Some(values) = WORLD.with_borrow(|world| {
        let spring = world.spring(id)?;
        let end = |body: usize, local: Vec3| {
            let body = world.body(body)?;
            body.validate().ok()?;
            Some(body.position + body.orientation.normalized().rotate(local))
        };
        let (a, b) = (
            end(spring.a, spring.local_a)?,
            end(spring.b, spring.local_b)?,
        );
        Some([a.x, a.y, a.z, b.x, b.y, b.z, spring.rest_length])
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(7).is_err() {
            return 0;
        }
        data.extend(values);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn torsion_count() -> usize {
    WORLD.with_borrow(|world| world.torsion_count())
}

/// Sample a body-mounted torsion spring without advancing its winding count.
/// DATA receives the angle, two body IDs and their world-frame torques.
#[no_mangle]
pub extern "C" fn torsion_state(id: usize) -> usize {
    let state = WORLD.with_borrow(|world| {
        let link = world.torsion(id)?;
        let bodies = world.bodies();
        let angle = link.angle(bodies)?;
        let [(a, _, ta), (b, _, tb)] = link.loads(bodies)?;
        Some([
            angle, a as f64, b as f64, ta.x, ta.y, ta.z, tb.x, tb.y, tb.z,
        ])
    });
    let Some(values) = state else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(values.len()).is_err() {
            return 0;
        }
        data.extend(values);
        data.len()
    })
}

/// Attach a rod or unilateral distance constraint at world-space anchors.
/// Returns the new joint ID, or -1 on failure.
#[no_mangle]
pub extern "C" fn distance_at(
    a: usize,
    b: usize,
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
    length: f64,
    mode: u32,
) -> i32 {
    let mode = match mode {
        0 => Mode::Rod,
        1 => Mode::MaxDistance,
        2 => Mode::MinDistance,
        _ => return -1,
    };
    WORLD.with_borrow_mut(|world| {
        let Some(joint) = Joint::distance_at(
            a,
            b,
            Vec3::new(ax, ay, az),
            Vec3::new(bx, by, bz),
            length,
            mode,
            world.bodies(),
        ) else {
            return -1;
        };
        let Ok(id) = i32::try_from(world.joints.len()) else {
            return -1;
        };
        if world.joints.try_reserve(1).is_err() {
            return -1;
        }
        world.joints.push(joint);
        id
    })
}

//! Wasm exports of the vehicle co-simulation nodes ([crate::vehicle_cosim]).
//! One instance holds one node, as one MPI rank: a Web Worker owns an
//! instance and moves the node's frames over a [crate::net] link. The node is
//! a replay of a recorded single-wheel rig run (`rig_replay`), or computes the
//! physics of the rig (`cosim_use_rig`), rigid terrain
//! (`cosim_use_rigid_terrain`) or SCM terrain (`cosim_use_scm_terrain`) and
//! compares with the recording. Input goes
//! through the shared INPUT buffer; output comes back in OUT (`cosim_bytes`).
use super::geometry::INPUT;
use crate::math::Vec3;
use crate::vehicle_cosim::replay::{
    rig_replay, traffic_error, Recorder, ReplayTire, RigReplayNode, Trace, Traffic,
};
use crate::vehicle_cosim::{
    spec_size, spec_type, straight_path, BypassTire, ChronoTerrainType, CosimError, DbpRig,
    DbpRigKind, FlexibleTire, GranularDemTerrain, GranularOmpTerrain, ImposedSlipActuation, Input,
    InterfaceType, Message, Op, Participant, RigidMeshTire, RigidTerrain, ScmTerrain, TerrainNode,
    TestRig, WheeledMbsNode,
};
use std::cell::RefCell;

thread_local! {
    static NODE: RefCell<Option<(RigReplayNode, Vec<Traffic>)>> = const { RefCell::new(None) };
    static OUT: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
}

/// Make `node` the node of this instance, compared with the recorded calls
/// `want` of its rank.
pub(super) fn open_node(node: RigReplayNode, want: Vec<Traffic>) {
    NODE.with(|n| n.replace(Some((node, want))));
}

/// Put `bytes` in the output buffer of [cosim_bytes]; returns their number.
pub(super) fn put_bytes(bytes: Vec<u8>) -> usize {
    let n = bytes.len();
    OUT.set(bytes);
    n
}

/// `f` of the node of this instance, None without one.
pub(super) fn with_node<R>(f: impl FnOnce(&RigReplayNode) -> Option<R>) -> Option<R> {
    NODE.with_borrow(|n| f(&n.as_ref()?.0))
}

/// [with_node] on the node itself, to set it up before its initialization.
pub(super) fn with_node_mut<R>(f: impl FnOnce(&mut RigReplayNode) -> Option<R>) -> Option<R> {
    NODE.with_borrow_mut(|n| f(&mut n.as_mut()?.0))
}

fn status(r: Result<(), CosimError>) -> i32 {
    match r {
        Ok(()) => 0,
        Err(CosimError::Mismatch { .. }) => -1,
        Err(CosimError::Census(_)) => -2,
        Err(CosimError::Invalid(_)) => -3,
        Err(CosimError::Phase(_)) => -4,
    }
}

fn with(f: impl FnOnce(&mut RigReplayNode) -> Result<(), CosimError>) -> i32 {
    NODE.with_borrow_mut(|n| match n {
        Some((node, _)) => status(f(node)),
        None => -5,
    })
}

/// Open the node of `rank` replaying the trace in INPUT (rank 3 and above are
/// `ChVehicleCosimOtherNode`s): the trace text, the
/// rigid tire JSON and its Wavefront mesh, separated by NUL bytes. The rig is an
/// imposed-slip DBP rig (`actuation` 0 SET_LIN_VEL, 1 SET_ANG_VEL) with the
/// given base speed, slip, filter windows and ramping intervals; the terrain
/// has initial height `height`, patch `length` x `width` and the straight path
/// of a patch `path_length` long. Returns false for a malformed trace or
/// setting.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn cosim_replay_open(
    rank: u32,
    actuation: u32,
    base_vel: f64,
    slip: f64,
    dbp_window: f64,
    slip_window: f64,
    delay: f64,
    ramp: f64,
    height: f64,
    length: f64,
    width: f64,
    path_length: f64,
    step_size: f64,
) -> bool {
    let Some((trace, tire)) = INPUT.with_borrow(|b| {
        let text = std::str::from_utf8(b).ok()?;
        let mut parts = text.split('\0');
        let trace = Trace::parse(parts.next()?)?;
        let json = parts.next()?;
        let tire = if json.is_empty() {
            // Bypass node: "mass,radius,width" in place of the mesh.
            let v: Vec<f64> = parts
                .next()?
                .split(',')
                .map(|x| x.trim().parse().ok())
                .collect::<Option<_>>()?;
            let [mass, radius, width] = v[..] else {
                return None;
            };
            ReplayTire::Bypass(BypassTire::new(mass, radius, width)?)
        } else {
            let mut tire = RigidMeshTire::from_json(json, parts.next()?)?;
            // The co-simulation reports a rigid tire mass of 0 kg.
            tire.compiled_quirks = true;
            ReplayTire::Rigid(Box::new(tire))
        };
        Some((trace, tire))
    }) else {
        return false;
    };
    let actuation = match actuation {
        0 => ImposedSlipActuation::SetLinVel,
        1 => ImposedSlipActuation::SetAngVel,
        _ => ImposedSlipActuation::Unknown,
    };
    let Some(mut rig) = DbpRig::new(DbpRigKind::ImposedSlip {
        actuation,
        base_vel,
        slip,
    }) else {
        return false;
    };
    rig.dbp_filter_window = dbp_window;
    rig.slip_filter_window = slip_window;
    if !rig.set_ramping_intervals(delay, ramp) {
        return false;
    }
    let path = straight_path(path_length);
    let Ok(replay) = rig_replay(
        &trace,
        Some(rig),
        tire,
        height,
        [length, width],
        path,
        step_size,
    ) else {
        return false;
    };
    // Ranks above the tire rank are the other nodes of the trace.
    if rank as usize >= trace.ranks.len() {
        return false;
    }
    let node =
        RigReplayNode::other(rank).or_else(|| replay.into_nodes().into_iter().nth(rank as usize));
    let Some(node) = node else {
        return false;
    };
    let want = trace.ranks.get(rank as usize).cloned().unwrap_or_default();
    open_node(node, want);
    true
}

/// Give rank 0, before `cosim_initialize`, the physics of
/// `ChVehicleCosimRigNode` in place of the recorded motion: spindle at
/// (x, y, z) m above the terrain, total mass in kg, with the drawbar-pull rig
/// and step size of `cosim_replay_open`. False on another rank, after
/// initialization or for nonfinite values; the node is then unchanged.
#[no_mangle]
pub extern "C" fn cosim_use_rig(x: f64, y: f64, z: f64, total_mass: f64) -> bool {
    NODE.with_borrow_mut(|n| {
        let Some((RigReplayNode::Mbs(old), _)) = n else {
            return false;
        };
        if old.node.census().is_some() || !old.traffic.is_empty() {
            return false;
        }
        let Some(rig) = TestRig::new(Vec3::new(x, y, z), total_mass) else {
            return false;
        };
        let Some(mut node) = WheeledMbsNode::new(rig, old.node.step_size) else {
            return false;
        };
        node.dbp = old.node.dbp.clone();
        if let Some((slot, _)) = n {
            *slot = RigReplayNode::Rig(Recorder::new(node));
        }
        true
    })
}

/// Give the rigid tire of rank 2, before `cosim_initialize`, the MESH
/// interface ([RigidMeshTire::interface]). False, with the node unchanged, on
/// another rank, for a bypass tire or after initialization.
#[no_mangle]
pub extern "C" fn cosim_use_mesh_interface() -> bool {
    NODE.with_borrow_mut(|n| {
        let Some((RigReplayNode::Tire(tire), _)) = n else {
            return false;
        };
        let ReplayTire::Rigid(rigid) = &mut tire.node.physics else {
            return false;
        };
        let fresh = tire.traffic.is_empty();
        if fresh {
            rigid.interface = InterfaceType::Mesh;
        }
        fresh
    })
}

/// Give rank 2, before `cosim_initialize`, the physics of
/// `ChVehicleCosimTireNodeFlexible` from the text of an ANCFTire or
/// ReissnerTire file in INPUT (at most 64 KiB), with steps of at most
/// `step_size` s (`SetStepSize`), with or without its default `pressure`
/// (`EnableTirePressure`). `compiled_quirks` as in [FlexibleTire::from_json].
/// False on another rank, after initialization or for an invalid file; the
/// node is then unchanged.
#[no_mangle]
pub extern "C" fn cosim_use_flexible_tire(
    step_size: f64,
    pressure: bool,
    compiled_quirks: bool,
) -> bool {
    let tire = INPUT.with_borrow(|b| {
        let json = std::str::from_utf8(b).ok().filter(|t| t.len() <= 1 << 16)?;
        let mut tire = FlexibleTire::from_json(json, step_size, compiled_quirks).ok()?;
        tire.enable_pressure(pressure).ok()?;
        Some(tire)
    });
    with_node_mut(|node| {
        let RigReplayNode::Tire(old) = node else {
            return None;
        };
        if !old.traffic.is_empty() {
            return None;
        }
        old.node.physics = ReplayTire::Flexible(Box::new(tire?));
        Some(())
    })
    .is_some()
}

/// Give rank 1, before `cosim_initialize`, the physics of
/// `ChVehicleCosimTerrainNodeRigid` from the specification text in INPUT (at
/// most 64 KiB), with patch `length` x `width` m (`SetDimensions`) and the
/// terrain step size in s; the path stays that of `cosim_replay_open`.
/// `compiled_quirks` reads "PlainCoulomb" as Hertz, as the C++ does. False on
/// another rank, after initialization or for an invalid specification; the
/// node is then unchanged.
#[no_mangle]
pub extern "C" fn cosim_use_rigid_terrain(
    length: f64,
    width: f64,
    step_size: f64,
    compiled_quirks: bool,
) -> bool {
    let Some(mut terrain) = INPUT.with_borrow(|b| {
        let text = std::str::from_utf8(b).ok()?;
        RigidTerrain::from_json(text, compiled_quirks).ok()
    }) else {
        return false;
    };
    let positive = |v: f64| v.is_finite() && v > 0.;
    if !(positive(length) && positive(width) && positive(step_size)) {
        return false;
    }
    terrain.length = length;
    terrain.width = width;
    terrain.step_size = step_size;
    NODE.with_borrow_mut(|n| {
        let Some((RigReplayNode::Terrain(old), _)) = n else {
            return false;
        };
        if !old.traffic.is_empty() {
            return false;
        }
        let Some(mut node) = TerrainNode::new(terrain, length, width) else {
            return false;
        };
        node.path = old.node.path.clone();
        if let Some((slot, _)) = n {
            *slot = RigReplayNode::RigidTerrain(Recorder::new(node));
        }
        true
    })
}

/// Give rank 1, before `cosim_initialize`, the physics of
/// `ChVehicleCosimTerrainNodeSCM` from the specification text in INPUT (at
/// most 64 KiB), with patch `length` x `width` m and the terrain step size in
/// s; the path stays that of `cosim_replay_open`. The grid may hold up to
/// 2^18 nodes. False on another rank, after initialization or for an invalid
/// specification; the node is then unchanged.
#[no_mangle]
pub extern "C" fn cosim_use_scm_terrain(length: f64, width: f64, step_size: f64) -> bool {
    let Some(mut terrain) = INPUT.with_borrow(|b| {
        let text = std::str::from_utf8(b).ok()?;
        ScmTerrain::from_json(text).ok()
    }) else {
        return false;
    };
    let positive = |v: f64| v.is_finite() && v > 0.;
    if !(positive(length) && positive(width) && positive(step_size)) {
        return false;
    }
    terrain.length = length;
    terrain.width = width;
    terrain.step_size = step_size;
    // Refuse a grid above the node limit now rather than at initialization.
    if terrain.grid().is_err() {
        return false;
    }
    NODE.with_borrow_mut(|n| {
        let Some((RigReplayNode::Terrain(old), _)) = n else {
            return false;
        };
        if !old.traffic.is_empty() {
            return false;
        }
        let Some(mut node) = TerrainNode::new(terrain, length, width) else {
            return false;
        };
        node.path = old.node.path.clone();
        if let Some((slot, _)) = n {
            *slot = RigReplayNode::ScmTerrain(Box::new(Recorder::new(node)));
        }
        true
    })
}

/// Give rank 1, before `cosim_initialize`, the physics of
/// `ChVehicleCosimTerrainNodeGranularOMP` (SMC, or NSC with `nsc`) from the
/// specification text in INPUT (at most 64 KiB, at most 3840 particles), with the terrain step
/// size in s, settled for `settling_time` s; the path is the straight path
/// of the patch length, as the C++ node gives it. False on another rank,
/// after initialization or for an invalid specification or failed settling;
/// the node is then unchanged.
#[no_mangle]
pub extern "C" fn cosim_use_granular_omp_terrain(
    step_size: f64,
    settling_time: f64,
    compiled_quirks: bool,
    nsc: bool,
) -> bool {
    let Some(mut terrain) = INPUT.with_borrow(|b| {
        let text = std::str::from_utf8(b).ok()?;
        GranularOmpTerrain::from_json_with(
            text,
            super::vehicle_cosim_granular::contact_method(nsc),
            compiled_quirks,
        )
        .ok()
    }) else {
        return false;
    };
    // The instance also holds the trace.
    terrain.set_limits(3840, if nsc { 6000 } else { 12_000 });
    terrain.step_size = step_size;
    terrain.settling_time = settling_time;
    NODE.with_borrow_mut(|n| {
        let Some((RigReplayNode::Terrain(old), _)) = n else {
            return false;
        };
        if !old.traffic.is_empty() || terrain.settle().is_err() {
            return false;
        }
        let (length, width) = (terrain.length, terrain.width);
        let Some(mut node) = TerrainNode::new(terrain, length, width) else {
            return false;
        };
        node.path = straight_path(length);
        if let Some((slot, _)) = n {
            *slot = RigReplayNode::GranularOmpTerrain(Box::new(Recorder::new(node)));
        }
        true
    })
}

/// Give rank 1, before `cosim_initialize`, the physics of
/// `ChVehicleCosimTerrainNodeGranularDEM` on the CPU DEM from the
/// specification text in INPUT (at most 64 KiB, at most 16,000 particles),
/// with the terrain step size in s, settled for `settling_time` s; the path
/// is the straight path of the patch length. `compiled_quirks` reads the
/// tangential model "FRCTIONLESS" of the compiled reader. False on another
/// rank, after initialization or for an invalid specification or failed
/// settling; the node is then unchanged.
#[no_mangle]
pub extern "C" fn cosim_use_granular_dem_terrain(
    step_size: f64,
    settling_time: f64,
    compiled_quirks: bool,
) -> bool {
    let Some(mut terrain) = INPUT.with_borrow(|b| {
        let text = std::str::from_utf8(b).ok()?;
        GranularDemTerrain::from_json(text, compiled_quirks).ok()
    }) else {
        return false;
    };
    terrain.step_size = step_size;
    terrain.settling_time = settling_time;
    NODE.with_borrow_mut(|n| {
        let Some((RigReplayNode::Terrain(old), _)) = n else {
            return false;
        };
        if !old.traffic.is_empty() || terrain.settle().is_err() {
            return false;
        }
        let (length, width) = (terrain.length, terrain.width);
        let Some(mut node) = TerrainNode::new(terrain, length, width) else {
            return false;
        };
        node.path = straight_path(length);
        if let Some((slot, _)) = n {
            *slot = RigReplayNode::GranularDemTerrain(Box::new(Recorder::new(node)));
        }
        true
    })
}

/// `Initialize` of the open node: 0, or a negative status (-1 mismatch,
/// -2 census, -3 invalid, -4 phase, -5 no node).
#[no_mangle]
pub extern "C" fn cosim_initialize() -> i32 {
    with(|n| n.initialize())
}

#[no_mangle]
pub extern "C" fn cosim_synchronize(step: i32, time: f64) -> i32 {
    with(|n| n.synchronize(step, time))
}

#[no_mangle]
pub extern "C" fn cosim_advance(step_size: f64) -> i32 {
    with(|n| n.advance(step_size))
}

#[no_mangle]
pub extern "C" fn cosim_bytes() -> *const u8 {
    OUT.with_borrow(|b| b.as_ptr())
}

/// Largest INPUT of [cosim_rover_exchange], in bytes.
pub const MAX_ROVER_INPUT: usize = 16 << 20;

/// The rover `kind`: 0 Viper, 1 Curiosity, 2 its scarecrow.
pub(super) fn rover_kind(kind: u32) -> Option<crate::vehicle_cosim::RoverKind> {
    use crate::robot::curiosity::Chassis;
    use crate::vehicle_cosim::RoverKind;
    let kinds = [
        RoverKind::Viper,
        RoverKind::Curiosity(Chassis::FullRover),
        RoverKind::Curiosity(Chassis::Scarecrow),
    ];
    kinds.get(kind as usize).copied()
}

/// INPUT as a trace and `count` more texts, separated by NUL bytes, at most
/// [MAX_ROVER_INPUT] bytes.
pub(super) fn rover_input(count: usize) -> Option<(Trace, Vec<String>)> {
    INPUT.with_borrow(|b| {
        if b.len() > MAX_ROVER_INPUT {
            return None;
        }
        let mut parts = std::str::from_utf8(b).ok()?.split('\0');
        let trace = Trace::parse(parts.next()?)?;
        // At most one text more than the rover reads, so that a flood of
        // separators allocates nothing per part.
        let texts: Vec<String> = parts.take(count + 1).map(String::from).collect();
        (texts.len() == count).then_some((trace, texts))
    })
}

/// One exchange of `ChVehicleCosimViperNode` (`kind` 0) or
/// `ChVehicleCosimCuriosityNode` (1 full rover, 2 scarecrow) at `(x, y, z)`
/// m and `yaw` rad, with `ChVehicleCosimTerrainNodeRigid` (patch `length` x
/// `width` m, straight path of `path_length` m, step `step` s) and one bypass
/// tire node per wheel (`tire_mass` kg, radius and width m), all computed:
/// initialization and the synchronization of step 0. INPUT holds the trace
/// of src/tests/rust/vehicle-cosim-rover.sh, the RIGID specification and the
/// rover's collision meshes, separated by NUL bytes, at most
/// [MAX_ROVER_INPUT]. On success returns the number of messages and writes
/// the largest pose, velocity, force and other differences from the trace to
/// DATA; -6 with the rank and the first differing call in DATA; -3 for
/// invalid input; the status codes of [status] for a node error.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn cosim_rover_exchange(
    kind: u32,
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    tire_mass: f64,
    tire_radius: f64,
    tire_width: f64,
    length: f64,
    width: f64,
    path_length: f64,
    step: f64,
) -> i32 {
    use super::geometry::DATA;
    use crate::vehicle_cosim::{RoverNode, Serial, TireNode};
    if !path_length.is_finite() {
        return -3;
    }
    let Some(kind) = rover_kind(kind) else {
        return -3;
    };
    let Some((trace, mut meshes)) = rover_input(1 + kind.mesh_count()) else {
        return -3;
    };
    let spec = meshes.remove(0);
    let Some(mut rover) = RoverNode::new(kind, meshes) else {
        return -3;
    };
    rover.init_loc = Vec3::new(x, y, z);
    rover.init_yaw = yaw;
    let Ok(mut terrain) = RigidTerrain::from_json(&spec, true) else {
        return -3;
    };
    (terrain.length, terrain.width, terrain.step_size) = (length, width, step);
    let (Some(mbs), Some(mut tnode)) = (
        WheeledMbsNode::new(rover, step),
        TerrainNode::new(terrain, length, width),
    ) else {
        return -3;
    };
    tnode.path = straight_path(path_length);
    let Some(tire) = BypassTire::new(tire_mass, tire_radius, tire_width) else {
        return -3;
    };
    let mut mbs = Recorder::new(mbs);
    let mut tnode = Recorder::new(tnode);
    let mut tires: Vec<_> = (0..kind.wheels() as u32)
        .filter_map(|i| TireNode::new(tire.clone(), i).map(Recorder::new))
        .collect();
    let run = {
        let mut nodes: Vec<&mut dyn Participant> = vec![&mut mbs, &mut tnode];
        nodes.extend(tires.iter_mut().map(|t| t as &mut dyn Participant));
        Serial::new(&nodes).and_then(|mut s| {
            s.initialize(&mut nodes)?;
            s.synchronize(&mut nodes, 0, 0.)
        })
    };
    if let Err(e) = run {
        return status(Err(e));
    }
    let mut traffic = vec![mbs.traffic, tnode.traffic];
    traffic.extend(tires.into_iter().map(|t| t.traffic));
    let mut worst = [0f64; 4];
    let mut messages = 0;
    for (r, got) in traffic.iter().enumerate() {
        let want = trace.ranks.get(r).map_or(&[][..], Vec::as_slice);
        match traffic_error(got, want) {
            Ok(e) => worst = std::array::from_fn(|i| worst[i].max(e[i])),
            Err(k) => {
                DATA.with_borrow_mut(|d| *d = vec![r as f64, k as f64]);
                return -6;
            }
        }
        messages += got.len();
    }
    if trace.ranks.len() != traffic.len() {
        DATA.with_borrow_mut(|d| *d = vec![traffic.len() as f64, 0.]);
        return -6;
    }
    DATA.with_borrow_mut(|d| *d = worst.to_vec());
    i32::try_from(messages).unwrap_or(i32::MAX)
}

/// `ChVehicleCosimTerrainNodeChrono::GetTypeAsString` of a type code (0 RIGID
/// to 5 UNKNOWN), written to OUT; returns its length, 0 for another code.
#[no_mangle]
pub extern "C" fn cosim_terrain_type_name(code: i32) -> usize {
    let Some(t) = ChronoTerrainType::ALL
        .into_iter()
        .find(|t| t.code() == code)
    else {
        return 0;
    };
    let name = t.as_str().as_bytes().to_vec();
    let len = name.len();
    OUT.with(|b| b.replace(name));
    len
}

/// Terrain type of the text in INPUT: `GetTypeFromString` with `spec` false,
/// `GetTypeFromSpecfile` with `spec` true. Returns the type code, or -3 for
/// a text that is not UTF-8, above [crate::vehicle_cosim::MAX_SPEC_BYTES] or
/// with a "Type" that is not a string.
#[no_mangle]
pub extern "C" fn cosim_terrain_type(spec: bool) -> i32 {
    INPUT.with_borrow(|b| {
        let Ok(text) = std::str::from_utf8(b) else {
            return -3;
        };
        if !spec {
            if text.len() > crate::vehicle_cosim::MAX_SPEC_BYTES {
                return -3;
            }
            return ChronoTerrainType::from_name(text).code();
        }
        spec_type(text).map_or(-3, ChronoTerrainType::code)
    })
}

/// `GetSizeFromSpecfile` of the specification in INPUT: patch length (`i` 0)
/// or width (`i` 1) in m, NaN for an invalid text or index.
#[no_mangle]
pub extern "C" fn cosim_terrain_size(i: u32) -> f64 {
    INPUT.with_borrow(|b| {
        let size = std::str::from_utf8(b)
            .ok()
            .and_then(|text| spec_size(text).ok());
        size.and_then(|s| s.get(i as usize).copied())
            .unwrap_or(f64::NAN)
    })
}

/// The next operation, written to OUT; returns its length, 0 when the phase
/// is over. Layout: kind (0 send, 1 receive, 2 all-gather), peer (u32),
/// tag (i32), then for a send the frame of [Message::encode], for a receive
/// the datatype code and the count (-1 for any), for an all-gather the value.
#[no_mangle]
pub extern "C" fn cosim_poll() -> usize {
    let op = NODE.with_borrow_mut(|n| n.as_mut().and_then(|(node, _)| node.poll()));
    let mut out = Vec::new();
    match op {
        None => {}
        Some(Op::Send(m)) => {
            out.push(0);
            out.extend(m.dest.to_le_bytes());
            out.extend(m.tag.to_le_bytes());
            out.extend(m.encode());
        }
        Some(Op::Recv(w)) => {
            out.push(1);
            out.extend(w.source.to_le_bytes());
            out.extend(w.tag.to_le_bytes());
            out.push(w.datatype.code());
            let count = match w.count {
                crate::vehicle_cosim::Count::Exact(n) => i32::try_from(n).unwrap_or(i32::MAX),
                crate::vehicle_cosim::Count::Probe => -1,
            };
            out.extend(count.to_le_bytes());
        }
        Some(Op::AllGather(v)) => {
            out.push(2);
            out.extend(0u32.to_le_bytes());
            out.extend((-1i32).to_le_bytes());
            out.extend(v.to_le_bytes());
        }
    }
    let len = out.len();
    OUT.with(|b| b.replace(out));
    len
}

/// Deliver the frame in INPUT, received from `source`, for the posted receive.
#[no_mangle]
pub extern "C" fn cosim_deliver(source: u32) -> i32 {
    let Some(m) = INPUT.with_borrow(|b| {
        let me = NODE.with_borrow(|n| n.as_ref().map(|(node, _)| node.rank()))?;
        Message::decode(source, me, b)
    }) else {
        return -3;
    };
    with(|n| n.deliver(Input::Message(m)))
}

/// Deliver the gathered node types (i32 per rank) in INPUT.
#[no_mangle]
pub extern "C" fn cosim_deliver_gathered() -> i32 {
    let all: Vec<i32> = INPUT.with_borrow(|b| {
        b.as_chunks::<4>()
            .0
            .iter()
            .map(|c| i32::from_le_bytes(*c))
            .collect()
    });
    with(|n| n.deliver(Input::Gathered(all)))
}

/// Compare the node's traffic with the trace of its rank: the number of
/// calls when every call matches, else -(1 + index of the first difference).
#[no_mangle]
pub extern "C" fn cosim_check() -> i64 {
    NODE.with_borrow(|n| {
        let Some((node, want)) = n else {
            return i64::MIN;
        };
        let got = node.traffic();
        match got.iter().zip(want).position(|(g, w)| g != w) {
            Some(k) => -1 - k as i64,
            None if got.len() == want.len() => got.len() as i64,
            None => -1 - got.len().min(want.len()) as i64,
        }
    })
}

/// Largest difference between the node's traffic and the trace of its rank
/// for `slot` 0 spindle poses, 1 spindle velocities, 2 terrain forces and
/// 3 other doubles (see `traffic_error`), or -(1 + k) when call k differs in
/// kind, peer, tag, type, count or integer data. NaN for an unknown slot or
/// without a node.
#[no_mangle]
pub extern "C" fn cosim_traffic_error(slot: u32) -> f64 {
    NODE.with_borrow(|n| {
        let Some((node, want)) = n else {
            return f64::NAN;
        };
        if slot > 3 {
            return f64::NAN;
        }
        match traffic_error(node.traffic(), want) {
            Ok(e) => e.get(slot as usize).copied().unwrap_or(f64::NAN),
            Err(k) => -1. - k as f64,
        }
    })
}

/// [cosim_traffic_error] over the calls the node has made so far: the
/// recorded calls beyond them are not compared, so that a run that stops
/// early (the tracked vehicle node after step 0) is measured; -(1 + k) when
/// call k differs otherwise or the node made more calls than the trace.
#[no_mangle]
pub extern "C" fn cosim_traffic_error_so_far(slot: u32) -> f64 {
    NODE.with_borrow(|n| {
        let Some((node, want)) = n else {
            return f64::NAN;
        };
        let got = node.traffic();
        if slot > 3 {
            return f64::NAN;
        }
        if got.len() > want.len() {
            return -1. - want.len() as f64;
        }
        match traffic_error(got, &want[..got.len()]) {
            Ok(e) => e[slot as usize],
            Err(k) => -1. - k as f64,
        }
    })
}

/// Filtered slip and drawbar pull of the MBS node's rig, NaN on other ranks.
#[no_mangle]
pub extern "C" fn cosim_dbp_filtered(which: u32) -> f64 {
    let pick = |rig: &DbpRig| {
        if which == 0 {
            rig.filtered_slip()
        } else {
            rig.filtered_dbp()
        }
    };
    NODE.with_borrow(|n| match n {
        Some((RigReplayNode::Mbs(r), _)) => r.node.dbp.as_ref().map_or(f64::NAN, pick),
        Some((RigReplayNode::Rig(r), _)) => r.node.dbp.as_ref().map_or(f64::NAN, pick),
        _ => f64::NAN,
    })
}

/// The `DBP.dat` line of the open node's drawbar-pull rig at simulation time
/// `time` (s), placed in INPUT; returns its length plus one, or 0 when no
/// line is written (no node or rig, uninitialized, before the time delay).
#[no_mangle]
pub extern "C" fn cosim_dbp_output(time: f64) -> usize {
    let line = NODE.with_borrow(|n| match n {
        Some((RigReplayNode::Mbs(r), _)) => r.node.dbp.as_ref()?.output_line(time),
        Some((RigReplayNode::Rig(r), _)) => r.node.dbp.as_ref()?.output_line(time),
        _ => None,
    });
    let Some(line) = line else {
        return 0;
    };
    let n = line.len();
    INPUT.with(|p| p.replace(line.into_bytes()));
    n + 1
}

thread_local! {
    static RIG: RefCell<Option<DbpRig>> = const { RefCell::new(None) };
}

/// A drawbar-pull rig. `kind` 0: imposed slip with `actuation` (0
/// SET_LIN_VEL, 1 SET_ANG_VEL, else UNKNOWN), base speed `a` and slip `b`;
/// kind 1: imposed angular speed `a` and force rate `b`. Returns false for
/// invalid settings; the previous rig is then kept.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn dbp_rig_new(
    kind: u32,
    actuation: u32,
    a: f64,
    b: f64,
    dbp_window: f64,
    slip_window: f64,
    delay: f64,
    ramp: f64,
    compiled_quirks: bool,
) -> bool {
    let kind = if kind == 0 {
        let actuation = match actuation {
            0 => ImposedSlipActuation::SetLinVel,
            1 => ImposedSlipActuation::SetAngVel,
            _ => ImposedSlipActuation::Unknown,
        };
        DbpRigKind::ImposedSlip {
            actuation,
            base_vel: a,
            slip: b,
        }
    } else {
        DbpRigKind::ImposedAngVel {
            ang_vel: a,
            force_rate: b,
        }
    };
    let Some(mut rig) = DbpRig::new(kind) else {
        return false;
    };
    rig.dbp_filter_window = dbp_window;
    rig.slip_filter_window = slip_window;
    rig.compiled_quirks = compiled_quirks;
    if !rig.set_ramping_intervals(delay, ramp) {
        return false;
    }
    RIG.with(|r| r.replace(Some(rig)));
    true
}

fn rig<T>(f: impl FnOnce(&mut DbpRig) -> T, none: T) -> T {
    RIG.with_borrow_mut(|r| r.as_mut().map_or(none, f))
}

#[no_mangle]
pub extern "C" fn dbp_rig_initialize(radius: f64, step_size: f64) -> bool {
    rig(|r| r.initialize(radius, step_size).is_ok(), false)
}

/// 0 nominal wheel speed, 1 initial carrier speed, 2 time delay, 3 filtered
/// slip, 4 filtered drawbar pull.
#[no_mangle]
pub extern "C" fn dbp_rig_value(which: u32) -> f64 {
    rig(
        |r| match which {
            0 => r.ang_vel(),
            1 => r.initial_carrier_speed(),
            2 => r.time_delay(),
            3 => r.filtered_slip(),
            4 => r.filtered_dbp(),
            _ => f64::NAN,
        },
        f64::NAN,
    )
}

/// Motor function at `t`: 0 value, 1 derivative, 2 and 3 the same of the
/// clone (historical argument order only with `compiled_quirks`).
#[no_mangle]
pub extern "C" fn dbp_rig_motor(which: u32, t: f64) -> f64 {
    rig(
        |r| {
            let f = r.motor_function();
            let c = if r.compiled_quirks {
                f.clone_compiled()
            } else {
                f
            };
            match which {
                0 => f.value(t),
                1 => f.derivative(t),
                2 => c.value(t),
                3 => c.derivative(t),
                _ => f64::NAN,
            }
        },
        f64::NAN,
    )
}

#[no_mangle]
pub extern "C" fn dbp_rig_slip(lin_vel: f64) -> f64 {
    rig(|r| r.slip(lin_vel), f64::NAN)
}

#[no_mangle]
pub extern "C" fn dbp_rig_raw_dbp(motor_force: f64, time: f64) -> f64 {
    rig(|r| r.raw_dbp(motor_force, time), f64::NAN)
}

#[no_mangle]
pub extern "C" fn dbp_rig_advance(lin_vel: f64, dbp: f64) -> bool {
    rig(|r| r.advance(lin_vel, dbp), false)
}

/// `OutputData` of the rigid or flexible tire node of this instance into INPUT,
/// at its present state: `kind` 0 the lines of `results.dat`, 1
/// `mesh_info.dat`, 2 the mesh state file, 3 the terrain force file; of a
/// flexible tire also 4 the text of `PrintLowestNode` and 5 that of
/// `PrintContactData` for the last terrain forces, 6 the ASCII component checkpoint. Returns the length plus
/// one, or 0 on another rank, for a bypass tire, a non-finite state or
/// another kind.
#[no_mangle]
pub extern "C" fn cosim_tire_output(kind: u32) -> usize {
    let text = with_node(|node| match node {
        RigReplayNode::Tire(r) => {
            match (&r.node.physics, kind) {
                (ReplayTire::Flexible(tire), 4) => return tire.lowest_node_text(),
                (ReplayTire::Flexible(tire), 5) => return Some(tire.contact_text()),
                (ReplayTire::Flexible(tire), 6) => return tire.write_checkpoint(),
                _ => {}
            }
            let files = match &r.node.physics {
                ReplayTire::Rigid(tire) => tire.output()?,
                ReplayTire::Flexible(tire) => tire.output()?,
                ReplayTire::Bypass(_) => return None,
            };
            match kind {
                0 => Some(files.results),
                1 => Some(files.mesh_info),
                2 => Some(files.mesh_state),
                3 => Some(files.terrain_force),
                _ => None,
            }
        }
        _ => None,
    });
    let Some(text) = text else {
        return 0;
    };
    let n = text.len();
    INPUT.with(|p| p.replace(text.into_bytes()));
    n + 1
}

/// Load a flexible tire component file from INPUT, leaving the spindle to its vehicle.
#[no_mangle]
pub extern "C" fn cosim_tire_read_checkpoint() -> bool {
    INPUT.with_borrow(|bytes| {
        let Ok(text) = std::str::from_utf8(bytes) else {
            return false;
        };
        with_node_mut(|node| {
            let RigReplayNode::Tire(r) = node else {
                return None;
            };
            let ReplayTire::Flexible(tire) = &mut r.node.physics else {
                return None;
            };
            tire.read_checkpoint(text).ok()
        })
        .is_some()
    })
}

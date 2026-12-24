//! ChVehicleCosimViperNode and ChVehicleCosimCuriosityNode against
//! src/tests/rust/vehicle-cosim-rover.sh: the real rover nodes (rank 0) with
//! ChVehicleCosimTerrainNodeRigid (rank 1) and one ChVehicleCosimTireNodeBypass
//! per wheel, recorded through one exchange. Here all ranks compute: RoverNode
//! behind WheeledMbsNode, RigidTerrain and BypassTire, run by vehicle_cosim::Serial
//! through the initialization and the synchronization of step 0 (the rover
//! does not step, and the C++ advance sends nothing). Every message of every
//! rank is compared with the trace.
//!
//! Tolerances, declared before the comparison: spindle poses are frame
//! compositions of the rover pose (1e-14 m and quaternion units; Chrono leaves
//! 5e-17 in quaternion components that are zero here); velocities are zero and
//! forces of step 0 are zero (exact); the spindle loads, the chassis position
//! (its center of mass) and the other values come from mesh mass properties,
//! which robot_viper.rs and robot_curiosity.rs match to 1e-11.
use chrono_rs::math::Vec3;
use chrono_rs::robot::curiosity::Chassis;
use chrono_rs::vehicle_cosim::replay::{traffic_error, Recorder, Trace, TraceTolerance, Traffic};
use chrono_rs::vehicle_cosim::*;

const TOL: TraceTolerance = TraceTolerance {
    pose: 1e-14,
    velocity: 0.,
    force: 0.,
    other: 1e-11,
};

fn viper_meshes() -> Vec<String> {
    [
        include_str!("../../data/robot/viper/col/viper_chassis.obj"),
        include_str!("../../data/robot/viper/col/viper_wheel.obj"),
        include_str!("../../data/robot/viper/col/viper_L_up_sus.obj"),
        include_str!("../../data/robot/viper/col/viper_R_up_sus.obj"),
        include_str!("../../data/robot/viper/col/viper_L_bt_sus.obj"),
        include_str!("../../data/robot/viper/col/viper_R_bt_sus.obj"),
        include_str!("../../data/robot/viper/col/viper_L_steer.obj"),
        include_str!("../../data/robot/viper/col/viper_R_steer.obj"),
    ]
    .map(String::from)
    .to_vec()
}

fn curiosity_meshes() -> Vec<String> {
    [
        include_str!("../../data/robot/curiosity/col/curiosity_F_L_arm.obj"),
        include_str!("../../data/robot/curiosity/col/curiosity_F_R_arm.obj"),
        include_str!("../../data/robot/curiosity/col/curiosity_B_L_arm.obj"),
        include_str!("../../data/robot/curiosity/col/curiosity_B_R_arm.obj"),
        include_str!("../../data/robot/curiosity/col/curiosity_balancer.obj"),
        include_str!("../../data/robot/curiosity/col/curiosity_bar_L.obj"),
        include_str!("../../data/robot/curiosity/col/curiosity_bar_R.obj"),
    ]
    .map(String::from)
    .to_vec()
}

fn rover(kind: RoverKind) -> RoverNode {
    let meshes = match kind {
        RoverKind::Viper => viper_meshes(),
        RoverKind::Curiosity(_) => curiosity_meshes(),
    };
    let mut r = RoverNode::new(kind, meshes).unwrap();
    r.init_loc = Vec3::new(1., 0.5, 0.6);
    r.init_yaw = 0.3;
    r
}

fn terrain() -> TerrainNode<RigidTerrain> {
    let spec = include_str!("../../data/vehicle/cosim/terrain/rigid.json");
    let mut t = RigidTerrain::from_json(spec, true).unwrap();
    (t.length, t.width, t.step_size) = (6., 2., 1e-3);
    let mut node = TerrainNode::new(t, 6., 2.).unwrap();
    node.path = straight_path(4.);
    node
}

// One exchange of all ranks; returns the traffic of each rank and the rover.
fn run(kind: RoverKind) -> (Vec<Vec<Traffic>>, RoverNode) {
    let mut mbs = Recorder::new(WheeledMbsNode::new(rover(kind), 1e-3).unwrap());
    let mut terrain = Recorder::new(terrain());
    let mut tires: Vec<_> = (0..kind.wheels() as u32)
        .map(|i| Recorder::new(TireNode::new(BypassTire::new(10., 0.25, 0.2).unwrap(), i).unwrap()))
        .collect();
    {
        let mut nodes: Vec<&mut dyn Participant> = vec![&mut mbs, &mut terrain];
        nodes.extend(tires.iter_mut().map(|t| t as &mut dyn Participant));
        let mut s = Serial::new(&nodes).unwrap();
        s.initialize(&mut nodes).unwrap();
        s.synchronize(&mut nodes, 0, 0.).unwrap();
        // The rover does not step.
        assert!(matches!(
            s.advance(&mut nodes, 1e-3),
            Err(CosimError::Invalid(_))
        ));
    }
    let mut traffic = vec![mbs.traffic, terrain.traffic];
    traffic.extend(tires.into_iter().map(|t| t.traffic));
    (traffic, mbs.node.physics)
}

#[test]
fn rover_nodes_reproduce_the_compiled_exchange() {
    for (kind, csv, messages) in [
        (
            RoverKind::Viper,
            include_str!("vehicle-cosim-viper.csv"),
            108,
        ),
        (
            RoverKind::Curiosity(Chassis::FullRover),
            include_str!("vehicle-cosim-curiosity.csv"),
            154,
        ),
    ] {
        let trace = Trace::parse(csv).unwrap();
        let (got, rover) = run(kind);
        assert_eq!(trace.ranks.len(), 2 + kind.wheels());
        assert_eq!(trace.ranks.iter().map(Vec::len).sum::<usize>(), messages);
        let mut worst = [0f64; 4];
        for (r, (g, w)) in got.iter().zip(&trace.ranks).enumerate() {
            let e = traffic_error(g, w)
                .unwrap_or_else(|k| panic!("{kind:?} rank {r}: call {k} differs"));
            assert!(TOL.admits(&e), "{kind:?} rank {r}: {e:?}");
            worst = std::array::from_fn(|i| worst[i].max(e[i]));
        }
        eprintln!("{kind:?}: largest errors {worst:?}");
        // Step 0 sends no terrain force; the point is the wheel center of mass.
        let f = rover.spindle_forces();
        assert_eq!(f.len(), kind.wheels());
        assert!(f.iter().all(|f| f.force == Vec3::ZERO));
        let parts = rover.parts();
        assert_eq!(
            f[0].point,
            parts[if kind == RoverKind::Viper { 1 } else { 12 }].com
        );
    }
}

#[test]
fn rover_rejections_leave_the_node_unchanged() {
    assert!(RoverNode::new(RoverKind::Viper, curiosity_meshes()).is_none());
    let mut bad = viper_meshes();
    bad[1] = "not a mesh".into();
    let mut node = RoverNode::new(RoverKind::Viper, bad).unwrap();
    assert!(node.initialize_mbs([6., 2.], 0., &[]).is_err());
    assert!(node.parts().is_empty() && node.spindle_load(0) == 0.);
    let mut node = rover(RoverKind::Viper);
    node.init_yaw = f64::NAN;
    assert!(node.initialize_mbs([6., 2.], 0., &[]).is_err() && node.parts().is_empty());
    node.init_yaw = 0.;
    assert_eq!(node.initialize_mbs([6., 2.], 0., &[]), Ok(4));
    let parts = node.parts().len();
    assert!(matches!(
        node.initialize_mbs([6., 2.], 1., &[]),
        Err(CosimError::Phase(_))
    ));
    assert_eq!(node.parts().len(), parts);
    assert_eq!(node.spindle_state(9), BodyState::default());
    let mut big = curiosity_meshes();
    big[0] = " ".repeat(rover::MAX_ROVER_MESH_BYTES + 1);
    assert!(RoverNode::new(RoverKind::Curiosity(Chassis::Scarecrow), big).is_none());
}

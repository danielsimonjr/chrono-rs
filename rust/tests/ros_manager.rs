//! ChROSManager over the group transport, against ros-manager.sh: the rate
//! clocks of five handlers through Update, then the inbound-first order,
//! the matched-subscription query and the refusals.
use chrono_rs::net::{Config, Event, Node, PeerId};
use chrono_rs::ros::{
    driver_inputs_message, ClockHandler, DriverInputsHandler, ManagerError, RosHandler, RosManager,
    RosSubscription, DRIVER_INPUTS,
};

fn rows() -> Vec<Vec<f64>> {
    include_str!("ros-manager.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn member(rank: PeerId, founders: Vec<PeerId>) -> Node {
    Node::new(Config::new(rank, founders)).unwrap()
}

// Deliver frames until no node has anything left to send.
fn pump(nodes: &mut [&mut Node]) {
    loop {
        let mut batch = Vec::new();
        for node in nodes.iter_mut() {
            let from = node.rank();
            while let Some(t) = node.poll_transmit() {
                batch.push((from, t));
            }
        }
        if batch.is_empty() {
            return;
        }
        for (from, t) in batch {
            let dst = nodes.iter_mut().find(|n| n.rank() == t.to).unwrap();
            dst.handle(from, &t.bytes, 0).unwrap();
        }
    }
}

#[test]
fn rate_clocks_match_chrosmanager_update() {
    let rows = rows();
    assert_eq!(rows.len(), 395);
    let rates = [0., 10., 7., 30., 2.5];
    let mut node = member(0, vec![0]);
    let mut manager = RosManager::new(RosManager::<ClockHandler>::DEFAULT_NAME).unwrap();
    for rate in rates {
        manager
            .register(&mut node, ClockHandler::new(rate, "/clock").unwrap())
            .unwrap();
    }
    manager.initialize(&mut node).unwrap();
    for step in rows.chunks(5) {
        let (time, dt) = (step[0][1], step[0][2]);
        let mut ticked = [false; 5];
        let alive = manager
            .update(&mut node, |i, h, _| {
                let p = h.advance(time, dt)?;
                ticked[i] = p.is_some();
                Ok(p.into_iter().collect())
            })
            .unwrap();
        assert!(alive);
        for (row, (h, t)) in step.iter().zip(manager.handlers().iter().zip(ticked)) {
            let s = row[0];
            assert_eq!(
                f64::from(u8::from(t)),
                row[4],
                "step {s} handler {}",
                row[3]
            );
            assert_eq!(h.tick_count() as f64, row[5], "step {s} handler {}", row[3]);
            assert_eq!(h.update_rate(), row[6]);
        }
    }
}

#[test]
fn inbound_samples_apply_before_the_handlers_and_other_events_stay() {
    let mut sim = member(0, vec![0, 1]);
    let mut driver = member(1, vec![0, 1]);
    let mut manager = RosManager::new("vehicle_bridge").unwrap();
    // A handler registered before Initialize subscribes in Initialize.
    let index = manager
        .register(
            &mut sim,
            Box::new(DriverInputsHandler::new(0., "/driver_inputs").unwrap())
                as Box<dyn RosHandler>,
        )
        .unwrap();
    assert_eq!(index, 0);
    sim.peer_up(1, 0);
    driver.peer_up(0, 0);
    pump(&mut [&mut sim, &mut driver]);
    assert_eq!(driver.subscriber_count("/driver_inputs"), 0);
    manager.initialize(&mut sim).unwrap();
    manager.initialize(&mut sim).unwrap();
    assert!(manager.is_initialized());
    pump(&mut [&mut sim, &mut driver]);
    // ChROSPublisher::GetSubscriptionCount before any publication.
    assert_eq!(driver.subscriber_count("/driver_inputs"), 1);
    let bytes = driver_inputs_message(0.25, 0.5, 0.125).unwrap();
    let qos = chrono_rs::net::Qos::DEFAULT;
    assert_eq!(
        driver
            .publish("/driver_inputs", DRIVER_INPUTS, qos, &bytes)
            .unwrap(),
        1
    );
    pump(&mut [&mut sim, &mut driver]);
    let mut seen = None;
    // A second manager handler registered after Initialize subscribes at once.
    let late = manager
        .register(
            &mut sim,
            Box::new(DriverInputsHandler::new(0., "/late").unwrap()) as Box<dyn RosHandler>,
        )
        .unwrap();
    assert_eq!(late, 1);
    let alive = manager
        .update(&mut sim, |i, h, node| {
            assert_eq!(node.rank(), 0);
            if i == 0 {
                // The subscription reached the handler before its tick.
                assert_eq!(h.tick_count(), 0);
                seen = Some(h.subscription().unwrap().to_owned());
            }
            Ok(Vec::new())
        })
        .unwrap();
    assert!(alive && seen.as_deref() == Some("/driver_inputs"));
    pump(&mut [&mut sim, &mut driver]);
    assert_eq!(driver.subscriber_count("/late"), 1);
    // The peer event of the connection is still queued for the caller.
    let mut events = Vec::new();
    while let Some(e) = sim.poll_event() {
        events.push(e);
    }
    assert!(events.contains(&Event::PeerJoined(1)));
    assert!(!events.iter().any(|e| matches!(e, Event::Topic(_))));
}

#[test]
fn driver_inputs_arrive_through_the_manager() {
    let mut sim = member(0, vec![0, 1]);
    let mut driver = member(1, vec![0, 1]);
    let mut manager = RosManager::new("sim").unwrap();
    manager
        .register(
            &mut sim,
            DriverInputsHandler::new(0., "/driver_inputs").unwrap(),
        )
        .unwrap();
    manager.initialize(&mut sim).unwrap();
    sim.peer_up(1, 0);
    driver.peer_up(0, 0);
    pump(&mut [&mut sim, &mut driver]);
    let bytes = driver_inputs_message(-0.5, 1., 0.).unwrap();
    driver
        .publish(
            "/driver_inputs",
            DRIVER_INPUTS,
            chrono_rs::net::Qos::DEFAULT,
            &bytes,
        )
        .unwrap();
    pump(&mut [&mut sim, &mut driver]);
    let mut inputs = None;
    manager
        .update(&mut sim, |_, h, _| {
            inputs = h.advance(0.01, 0.01)?;
            Ok(Vec::new())
        })
        .unwrap();
    assert_eq!(inputs, Some([-0.5, 1., 0.]));
}

#[test]
fn refusals_leave_the_manager_unchanged() {
    for bad in ["", "1node", "a-b", "a b", "ä", &"n".repeat(256)] {
        assert_eq!(
            RosManager::<ClockHandler>::new(bad).unwrap_err(),
            ManagerError::Config
        );
    }
    assert!(RosManager::<ClockHandler>::new(&"n".repeat(255)).is_ok());
    assert!(RosManager::<ClockHandler>::new("_hidden_9").is_ok());
    let mut node = member(0, vec![0]);
    let mut manager = RosManager::new("m").unwrap();
    manager
        .register(&mut node, ClockHandler::new(1., "/clock").unwrap())
        .unwrap();
    // Update before Initialize throws in C++.
    let mut called = false;
    assert_eq!(
        manager.update(&mut node, |_, _, _| {
            called = true;
            Ok(Vec::new())
        }),
        Err(ManagerError::NotInitialized)
    );
    assert!(!called && !manager.is_initialized());
    // A handler that refuses its step names its index.
    manager.initialize(&mut node).unwrap();
    let error = manager
        .update(&mut node, |_, h, _| {
            Ok(h.advance(-1., 0.1)?.into_iter().collect())
        })
        .unwrap_err();
    assert!(matches!(error, ManagerError::Handler(0, _)));
    assert_eq!(manager.handlers()[0].tick_count(), 0);
    // A node outside the group: the C++ bridge node died, Update returns false.
    let mut outsider = member(3, vec![]);
    let mut m2 = RosManager::new("m2").unwrap();
    m2.register(&mut outsider, ClockHandler::new(0., "/clock").unwrap())
        .unwrap();
    m2.initialize(&mut outsider).unwrap();
    assert_eq!(
        m2.update(&mut outsider, |_, _, _| unreachable!()),
        Ok(false)
    );
    // The most handlers of one manager.
    let mut full = RosManager::new("full").unwrap();
    for _ in 0..RosManager::<ClockHandler>::MAX_HANDLERS {
        full.register(&mut node, ClockHandler::new(0., "/c").unwrap())
            .unwrap();
    }
    assert_eq!(
        full.register(&mut node, ClockHandler::new(0., "/c").unwrap()),
        Err(ManagerError::Config)
    );
    assert_eq!(
        full.handlers().len(),
        RosManager::<ClockHandler>::MAX_HANDLERS
    );
}

/// Two connected founders: the simulation (0) and a ROS peer (1).
fn pair() -> (Node, Node) {
    let mut sim = member(0, vec![0, 1]);
    let mut ros = member(1, vec![0, 1]);
    sim.peer_up(1, 0);
    ros.peer_up(0, 0);
    pump(&mut [&mut sim, &mut ros]);
    (sim, ros)
}

// ChROSBridge::SetChannelCapacity through ChROSManager::SetChannelCapacity:
// the C++ defaults (Channel::Config of ChROSChannel.h), the refusal after
// Initialize, the outbound limit that drops a frame the channel cannot take
// (GetDroppedOutboundCount) and the inbound limit that drops the oldest
// samples. Every refusal leaves the limits as they were.
#[test]
fn channel_capacity_bounds_both_directions() {
    let (mut sim, mut ros) = pair();
    assert_eq!(sim.channel_capacity(), (128 << 20, 32 << 20));
    let manager = RosManager::<ClockHandler>::new("capacity").unwrap();
    manager
        .set_channel_capacity(&mut sim, 20_000, 30_000)
        .unwrap();
    assert_eq!(sim.channel_capacity(), (20_000, 30_000));
    // Below one frame (16 KiB): refused.
    for (out, inbound) in [(16_383, 30_000), (30_000, 16_383)] {
        assert_eq!(
            manager.set_channel_capacity(&mut sim, out, inbound),
            Err(ManagerError::Capacity(chrono_rs::net::NetError::TooLarge))
        );
        assert_eq!(sim.channel_capacity(), (20_000, 30_000));
    }
    let mut late = RosManager::<ClockHandler>::new("late").unwrap();
    late.initialize(&mut sim).unwrap();
    assert_eq!(
        late.set_channel_capacity(&mut sim, 40_000, 40_000),
        Err(ManagerError::Config)
    );
    assert_eq!(sim.channel_capacity(), (20_000, 30_000));

    // Outbound: two frames of 9 000 bytes fit in 20 000 bytes, the third is dropped.
    ros.subscribe("/big", 10).unwrap();
    pump(&mut [&mut sim, &mut ros]);
    let qos = chrono_rs::net::Qos::DEFAULT;
    let payload = vec![7u8; 9_000];
    for _ in 0..3 {
        assert_eq!(sim.publish("/big", "t/msg/T", qos, &payload).unwrap(), 1);
    }
    assert_eq!(sim.dropped(), 1);
    // A limit below the waiting bytes is refused.
    assert!(sim.set_channel_capacity(16_384, 30_000).is_err());
    assert_eq!(sim.channel_capacity(), (20_000, 30_000));
    pump(&mut [&mut sim, &mut ros]);
    // Sent: the channel has room again.
    assert_eq!(sim.publish("/big", "t/msg/T", qos, &payload).unwrap(), 1);
    assert_eq!(sim.dropped(), 1);
    pump(&mut [&mut sim, &mut ros]);

    // Inbound: three samples of 8 000 bytes wait at the ROS peer; with an
    // inbound limit of 20 000 bytes the oldest of them makes room.
    let samples = ros.take_samples(|_| true);
    assert_eq!(samples.len(), 3);
    ros.set_channel_capacity(20_000, 20_000).unwrap();
    for i in 0..3u8 {
        let bytes = vec![i; 8_000];
        sim.publish("/big", "t/msg/T", qos, &bytes).unwrap();
        pump(&mut [&mut sim, &mut ros]);
    }
    assert_eq!(ros.dropped(), 1);
    let kept: Vec<u8> = ros
        .take_samples(|_| true)
        .iter()
        .map(|s| s.bytes[0])
        .collect();
    assert_eq!(kept, [1, 2]);
    // A sample above the whole inbound limit is dropped on arrival.
    sim.set_channel_capacity(40_000, 40_000).unwrap();
    sim.publish("/big", "t/msg/T", qos, &vec![9; 25_000])
        .unwrap();
    pump(&mut [&mut sim, &mut ros]);
    assert_eq!(ros.dropped(), 2);
    assert!(ros.take_samples(|_| true).is_empty());
}

// ChROSSubscription: GetTopic, GetTypeName, GetReceivedCount and
// WaitForMessage (ChROSBridge::WaitForMessageOn) with a pump that drives
// the transport, and the refusals that leave the node unchanged.
#[test]
fn subscription_counts_and_waits_for_messages() {
    let (mut sim, mut ros) = pair();
    let qos = chrono_rs::net::Qos::DEFAULT;
    assert_eq!(
        RosSubscription::new(&mut sim, "/cmd", "", qos),
        Err(chrono_rs::net::NetError::Frame)
    );
    let long = "t".repeat(RosSubscription::MAX_TYPE_NAME + 1);
    assert!(RosSubscription::new(&mut sim, "/cmd", &long, qos).is_err());
    assert!(RosSubscription::new(&mut sim, "", DRIVER_INPUTS, qos).is_err());
    pump(&mut [&mut sim, &mut ros]);
    assert_eq!(ros.subscriber_count("/cmd"), 0);
    let mut sub = RosSubscription::new(&mut sim, "/cmd", DRIVER_INPUTS, qos).unwrap();
    assert_eq!((sub.topic(), sub.type_name()), ("/cmd", DRIVER_INPUTS));
    assert_eq!(sub.received_count(), 0);
    pump(&mut [&mut sim, &mut ros]);
    assert_eq!(ros.subscriber_count("/cmd"), 1);
    // A timeout of zero: one poll, nothing yet.
    let mut pumps = 0;
    assert!(!sub.wait_for_message(
        &mut sim,
        |_| panic!("no message"),
        |_| {
            pumps += 1;
            false
        }
    ));
    assert_eq!(pumps, 1);
    // Two samples wait: one wait delivers both and counts them.
    let bytes = driver_inputs_message(0.25, 0.5, 0.125).unwrap();
    ros.publish("/cmd", DRIVER_INPUTS, qos, &bytes).unwrap();
    ros.publish("/cmd", DRIVER_INPUTS, qos, &bytes).unwrap();
    pump(&mut [&mut sim, &mut ros]);
    let mut seen = Vec::new();
    assert!(sub.wait_for_message(&mut sim, |s| seen.push(s.bytes.clone()), |_| false));
    assert_eq!(seen, [bytes.clone(), bytes.clone()]);
    assert_eq!(sub.received_count(), 2);
    // The pump moves the frames of the next sample: the wait ends with it.
    ros.publish("/cmd", DRIVER_INPUTS, qos, &bytes).unwrap();
    let mut rounds = 0;
    let got = sub.wait_for_message(
        &mut sim,
        |_| {},
        |sim| {
            rounds += 1;
            while let Some(t) = ros.poll_transmit() {
                sim.handle(1, &t.bytes, 0).unwrap();
            }
            rounds < 5
        },
    );
    assert!(got);
    assert_eq!((rounds, sub.received_count()), (1, 3));
    // Samples of another topic stay in the node.
    ros.subscribe("/other", 10).unwrap();
    sim.subscribe("/other", 10).unwrap();
    pump(&mut [&mut sim, &mut ros]);
    ros.publish("/other", DRIVER_INPUTS, qos, &bytes).unwrap();
    pump(&mut [&mut sim, &mut ros]);
    assert_eq!(sub.process_incoming(&mut sim, |_| {}), 0);
    assert_eq!(sim.take_samples(|t| t == "/other").len(), 1);
    // Closing withdraws the topic from the peer.
    sub.unsubscribe(&mut sim);
    pump(&mut [&mut sim, &mut ros]);
    assert_eq!(ros.subscriber_count("/cmd"), 0);
}

// ChROSManager::Initialize and RegisterHandler call ChROSHandler::Initialize:
// a handler that fails (a camera whose sensor lacks the RGBA8 access
// filter) stops Initialize before any subscription ("handler i failed to
// initialize"), and after Initialize it is not kept.
#[test]
fn a_handler_that_fails_to_initialize_changes_nothing() {
    use chrono_rs::ros::{CameraHandler, HandlerError};
    use chrono_rs::sensor::json::FilterSpec;
    let (mut sim, mut ros) = pair();
    let mut manager: RosManager<Box<dyn RosHandler>> = RosManager::new("failing").unwrap();
    manager
        .register(
            &mut sim,
            Box::new(DriverInputsHandler::new(0., "/cmd").unwrap()),
        )
        .unwrap();
    let mut camera = CameraHandler::new(0., "cam", "/cam", 2, 2).unwrap();
    camera
        .set_sensor_filters(vec![FilterSpec::R8Access])
        .unwrap();
    manager
        .register(&mut sim, Box::new(camera.clone()))
        .unwrap();
    assert_eq!(
        manager.initialize(&mut sim),
        Err(ManagerError::Handler(
            1,
            HandlerError::MissingFilter("ChFilterRGBA8Access")
        ))
    );
    assert!(!manager.is_initialized());
    pump(&mut [&mut sim, &mut ros]);
    assert_eq!(ros.subscriber_count("/cmd"), 0);
    let mut good = RosManager::<Box<dyn RosHandler>>::new("good").unwrap();
    good.initialize(&mut sim).unwrap();
    assert_eq!(
        good.register(&mut sim, Box::new(camera)).map_err(|_| ()),
        Err(())
    );
    assert!(good.handlers().is_empty());
    good.register(
        &mut sim,
        Box::new(DriverInputsHandler::new(0., "/cmd").unwrap()),
    )
    .unwrap();
    pump(&mut [&mut sim, &mut ros]);
    assert_eq!(ros.subscriber_count("/cmd"), 1);
}

// Every message of ros-handlers.hex, the CDR bytes that the C++ core codec
// writes for the Tick of each handler (images and point clouds included),
// published by the simulation and taken by a subscribing ROS peer through
// the frames of rust/src/net: the bytes that a WebSocket or a WebRTC data
// channel link carries. Each arrives once, byte for byte.
#[test]
fn every_cpp_message_crosses_the_frame_path_byte_for_byte() {
    let (mut sim, mut ros) = pair();
    // Retain transport replay of the original sensor wire format at b4ef051ab.
    let messages: Vec<(String, Vec<u8>)> = include_str!("ros-handlers.hex")
        .lines()
        .chain(include_str!("ros-handlers-b4ef051ab.hex").lines())
        .map(|l| {
            let (name, hex) = l.split_once(' ').unwrap();
            let bytes = (0..hex.len())
                .step_by(2)
                .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
                .collect();
            (name.to_owned(), bytes)
        })
        .collect();
    assert!(messages.len() >= 10);
    let qos = chrono_rs::net::Qos::new(true, false, 4);
    for (name, _) in &messages {
        RosSubscription::new(&mut ros, &format!("/{name}"), "cdr", qos).unwrap();
    }
    pump(&mut [&mut sim, &mut ros]);
    for (name, bytes) in &messages {
        let topic = format!("/{name}");
        assert_eq!(sim.publish(&topic, "cdr", qos, bytes).unwrap(), 1, "{name}");
        pump(&mut [&mut sim, &mut ros]);
        let got = ros.take_samples(|t| t == topic);
        assert_eq!(got.len(), 1, "{name}");
        assert_eq!(got[0].bytes, *bytes, "{name}");
        assert_eq!(got[0].from, 0);
    }
}

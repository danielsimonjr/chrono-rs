//! ChROSManager over the group transport, against ros-manager.sh: the rate
//! clocks of five handlers through Update, then the inbound-first order,
//! the matched-subscription query and the refusals.
use chrono_rs::net::{Config, Event, Node, PeerId};
use chrono_rs::ros::{
    driver_inputs_message, ClockHandler, DriverInputsHandler, ManagerError, RosHandler, RosManager,
    DRIVER_INPUTS,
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

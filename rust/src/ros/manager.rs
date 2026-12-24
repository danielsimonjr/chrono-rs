//! ChROSManager over the group transport of [crate::net]: one manager per
//! node name drives its registered handlers on a [Node]. The C++ manager
//! launches a ROS node process behind a shared-memory bridge; here the
//! [Node] carries the CDR messages over WebRTC, a WebSocket relay or any
//! other link of [crate::net], so the node is the bridge (GetBridge).
//!
//! [RosManager::update] keeps the order of ChROSManager::Update: inbound
//! samples first, so that commands apply to this step, then every handler
//! in registration order. The handlers take different simulation inputs,
//! so the caller advances each handler in a closure and returns its
//! publications; the manager publishes them.
use super::handlers::{publish, HandlerError, Publication};
use crate::net::{NetError, Node};

/// ChROSHandler: the part of a handler that the manager needs.
pub trait RosHandler {
    /// ChROSHandler::GetUpdateRate: the rate in Hz of simulation time; zero
    /// ticks on every step.
    fn update_rate(&self) -> f64;
    /// ChROSHandler::GetTickCount.
    fn tick_count(&self) -> u64;
    /// The topic of a subscribing handler (the CreateSubscription of its
    /// Initialize).
    fn subscription(&self) -> Option<&str> {
        None
    }
    /// The CDR bytes of a sample of the subscribed topic.
    fn receive(&mut self, _bytes: &[u8]) -> Result<(), HandlerError> {
        Err(HandlerError::Config)
    }
}

impl<T: RosHandler + ?Sized> RosHandler for Box<T> {
    fn update_rate(&self) -> f64 {
        (**self).update_rate()
    }
    fn tick_count(&self) -> u64 {
        (**self).tick_count()
    }
    fn subscription(&self) -> Option<&str> {
        (**self).subscription()
    }
    fn receive(&mut self, bytes: &[u8]) -> Result<(), HandlerError> {
        (**self).receive(bytes)
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ManagerError {
    /// ChROSManager::Update before Initialize (the C++ throws).
    NotInitialized,
    /// A node name that ROS 2 refuses, or a full handler list.
    Config,
    /// A handler refused its step: the index in registration order.
    Handler(usize, HandlerError),
    /// The node refused a publication of the handler with this index.
    Publish(usize, NetError),
    /// The node refused the subscription of the handler with this index.
    Subscribe(usize, NetError),
    /// The node refused a channel capacity.
    Capacity(NetError),
}

/// Depth of the subscriptions, the default QoS of ChROSBridge::CreateSubscription.
const SUBSCRIPTION_DEPTH: u16 = 10;

/// ChROSManager. A rejected `new`, `register` or `initialize` leaves the
/// manager unchanged; an update stopped by a handler error keeps the work of
/// the handlers before it, as the C++ does.
#[derive(Debug, Clone)]
pub struct RosManager<H> {
    name: String,
    handlers: Vec<H>,
    initialized: bool,
}

/// ROS 2 node names: 1 to 255 bytes of ASCII letters, digits and
/// underscores, not starting with a digit (rcl_validate_node_name).
fn valid_node_name(name: &str) -> bool {
    let bytes = name.as_bytes();
    !bytes.is_empty()
        && bytes.len() <= 255
        && !bytes[0].is_ascii_digit()
        && bytes
            .iter()
            .all(|b| b.is_ascii_alphanumeric() || *b == b'_')
}

impl<H: RosHandler> RosManager<H> {
    /// The default node name of the C++ constructor.
    pub const DEFAULT_NAME: &'static str = "chrono_ros_node";
    /// Most handlers of one manager.
    pub const MAX_HANDLERS: usize = 1024;

    /// ChROSManager(node_name).
    pub fn new(name: &str) -> Result<Self, ManagerError> {
        if !valid_node_name(name) {
            return Err(ManagerError::Config);
        }
        Ok(Self {
            name: name.to_owned(),
            handlers: Vec::new(),
            initialized: false,
        })
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    /// ChROSManager::IsInitialized.
    pub fn is_initialized(&self) -> bool {
        self.initialized
    }

    pub fn handlers(&self) -> &[H] {
        &self.handlers
    }

    pub fn handler_mut(&mut self, index: usize) -> Option<&mut H> {
        self.handlers.get_mut(index)
    }

    /// ChROSManager::RegisterHandler. Before initialize the handler waits
    /// for it; after, it subscribes at once. Returns its index.
    pub fn register(&mut self, node: &mut Node, handler: H) -> Result<usize, ManagerError> {
        let index = self.handlers.len();
        if index >= Self::MAX_HANDLERS {
            return Err(ManagerError::Config);
        }
        if self.initialized {
            if let Some(topic) = handler.subscription() {
                node.subscribe(topic, SUBSCRIPTION_DEPTH)
                    .map_err(|e| ManagerError::Subscribe(index, e))?;
            }
        }
        self.handlers.push(handler);
        Ok(index)
    }

    /// ChROSManager::SetChannelCapacity: the outbound and inbound byte
    /// limits of the node ([Node::set_channel_capacity]). As in C++ only
    /// before [Self::initialize]: `Err(ManagerError::Config)` then, and no
    /// change; a limit that the node refuses is `ManagerError::Capacity`.
    pub fn set_channel_capacity(
        &self,
        node: &mut Node,
        sim_to_node: usize,
        node_to_sim: usize,
    ) -> Result<(), ManagerError> {
        if self.initialized {
            return Err(ManagerError::Config);
        }
        node.set_channel_capacity(sim_to_node, node_to_sim)
            .map_err(ManagerError::Capacity)
    }

    /// ChROSManager::Initialize: subscribe the topics of the subscribing
    /// handlers in registration order, and ask the group to admit a node
    /// that is not a member yet. A second call does nothing.
    pub fn initialize(&mut self, node: &mut Node) -> Result<(), ManagerError> {
        if self.initialized {
            return Ok(());
        }
        let topics: Vec<(usize, &str)> = self
            .handlers
            .iter()
            .enumerate()
            .filter_map(|(i, h)| Some((i, h.subscription()?)))
            .collect();
        // Check all topics before the first subscription, so that a refusal
        // leaves the node as it was.
        if let Some(&(i, _)) = topics.iter().find(|(_, t)| t.is_empty() || t.len() > 1024) {
            return Err(ManagerError::Subscribe(i, NetError::Frame));
        }
        for (i, topic) in topics {
            node.subscribe(topic, SUBSCRIPTION_DEPTH)
                .map_err(|e| ManagerError::Subscribe(i, e))?;
        }
        if !node.admitted() {
            node.join();
        }
        self.initialized = true;
        Ok(())
    }

    /// ChROSManager::Update: deliver the received samples of the subscribed
    /// topics, then call `advance(index, handler, node)` for each handler in
    /// registration order and publish what it returns. `Ok(false)` when the
    /// node is not a group member (the C++ bridge node died); the handlers
    /// do not run then. The first handler error stops the step.
    pub fn update<F>(&mut self, node: &mut Node, mut advance: F) -> Result<bool, ManagerError>
    where
        F: FnMut(usize, &mut H, &Node) -> Result<Vec<Publication>, HandlerError>,
    {
        if !self.initialized {
            return Err(ManagerError::NotInitialized);
        }
        if !node.admitted() {
            return Ok(false);
        }
        let handlers = &mut self.handlers;
        let samples =
            node.take_samples(|topic| handlers.iter().any(|h| h.subscription() == Some(topic)));
        for sample in &samples {
            for (i, h) in handlers.iter_mut().enumerate() {
                if h.subscription() == Some(sample.topic.as_str()) {
                    h.receive(&sample.bytes)
                        .map_err(|e| ManagerError::Handler(i, e))?;
                }
            }
        }
        for (i, h) in handlers.iter_mut().enumerate() {
            let publications = advance(i, h, node).map_err(|e| ManagerError::Handler(i, e))?;
            for p in &publications {
                publish(node, p).map_err(|e| ManagerError::Publish(i, e))?;
            }
        }
        Ok(true)
    }
}

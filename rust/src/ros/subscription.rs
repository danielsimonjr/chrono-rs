//! ChROSSubscription over the group transport of [crate::net]: a topic that
//! a [Node] receives, the count of the messages delivered from it, and the
//! wait for the next one.
//!
//! The C++ subscription is made by ChROSBridge::CreateSubscription and gets
//! its messages inside ChROSBridge::ProcessIncoming. Here the caller hands
//! the node to [RosSubscription::process_incoming], which takes the samples
//! of the topic from the node and gives each to a callback.
use crate::net::{NetError, Node, Qos, TopicSample};

/// ChROSSubscription: the topic, the ROS type name and the received count.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RosSubscription {
    topic: String,
    type_name: String,
    received: u64,
}

impl RosSubscription {
    /// Longest type name (the limit of a topic frame of the node).
    pub const MAX_TYPE_NAME: usize = 1024;

    /// ChROSBridge::CreateSubscription and the private constructor of
    /// ChROSSubscription: subscribe `node` to `topic` with the depth of
    /// `qos`. `Err(NetError::Frame)` and no change for an empty or too long
    /// topic or type name.
    pub fn new(node: &mut Node, topic: &str, type_name: &str, qos: Qos) -> Result<Self, NetError> {
        if type_name.is_empty() || type_name.len() > Self::MAX_TYPE_NAME {
            return Err(NetError::Frame);
        }
        node.subscribe(topic, qos.depth)?;
        Ok(Self {
            topic: topic.to_owned(),
            type_name: type_name.to_owned(),
            received: 0,
        })
    }

    /// ChROSSubscription::GetTopic.
    pub fn topic(&self) -> &str {
        &self.topic
    }

    /// ChROSSubscription::GetTypeName.
    pub fn type_name(&self) -> &str {
        &self.type_name
    }

    /// ChROSSubscription::GetReceivedCount: the messages delivered so far.
    pub fn received_count(&self) -> u64 {
        self.received
    }

    /// The part of ChROSBridge::ProcessIncoming for this subscription: hand
    /// every received sample of the topic, in arrival order, to `callback`
    /// and count it. Returns the number delivered.
    pub fn process_incoming(
        &mut self,
        node: &mut Node,
        mut callback: impl FnMut(&TopicSample),
    ) -> usize {
        let samples = node.take_samples(|t| t == self.topic);
        for sample in &samples {
            callback(sample);
            self.received += 1;
        }
        samples.len()
    }

    /// ChROSSubscription::WaitForMessage (ChROSBridge::WaitForMessageOn):
    /// deliver the received samples until at least one arrived. Between the
    /// polls `pump` drives the transport (reads the links, ticks the clock)
    /// and returns false when the wait ends: at its deadline or when the
    /// peer is gone. A pump that returns false at once polls once, as a C++
    /// timeout of zero or less. True when a message was delivered.
    pub fn wait_for_message(
        &mut self,
        node: &mut Node,
        mut callback: impl FnMut(&TopicSample),
        mut pump: impl FnMut(&mut Node) -> bool,
    ) -> bool {
        let initial = self.received;
        loop {
            self.process_incoming(node, &mut callback);
            if self.received > initial {
                return true;
            }
            if !pump(node) {
                return false;
            }
        }
    }

    /// Withdraw the subscription from the node (the Unadvertise of the C++
    /// destructor).
    pub fn unsubscribe(self, node: &mut Node) {
        node.unsubscribe(&self.topic);
    }
}

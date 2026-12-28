//! The chrono_ros handlers as message builders. Each handler follows the
//! `Tick` of its C++ class: the same fields in the same message type, the
//! same quality of service, and the rate clock of `ChROSHandler::Advance`.
//! A publishing handler returns [Publication]s: a topic name, a type name,
//! a [Qos] and CDR bytes. [publish] hands them to a [Node], so the same
//! handlers run over every link of [crate::net]. A subscribing handler reads
//! CDR bytes of a [crate::net::TopicSample].
//!
//! The caller samples the simulation and the sensors and passes plain values.
//! A sensor handler that has no data yet (the C++ "waiting for first sample")
//! is called with `None`. A handler whose C++ class skips work when nobody
//! subscribes (camera, lidar) takes the subscriber count of the topic.

use super::message::{Decoded, FieldError, MessageBuilder, Schema};
use super::{manager::RosHandler, stamp, valid_frame, Clock, Reading};
use crate::math::{Frame, Vec3};
use crate::net::{NetError, Node, Qos};
use crate::sensor::json::FilterSpec;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum HandlerError {
    /// A rate that is negative or not finite, or a name that is not valid.
    Config,
    InvalidTime,
    InvalidSample,
    Overflow,
    Message(FieldError),
    /// ChROSSensorHandlerUtilities::CheckSensorHasFilter failed: the sensor
    /// lacks the access filter with this name, so Initialize fails.
    MissingFilter(&'static str),
}

impl From<FieldError> for HandlerError {
    fn from(e: FieldError) -> Self {
        HandlerError::Message(e)
    }
}

/// One message to send on a topic.
#[derive(Debug, Clone, PartialEq)]
pub struct Publication {
    pub topic: String,
    pub type_name: &'static str,
    pub qos: Qos,
    pub bytes: Vec<u8>,
}

/// A topic that ChROSHandler::Initialize opens: a publisher of the handler,
/// or the subscription of a handler that reads messages.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Endpoint {
    pub topic: String,
    pub type_name: &'static str,
    pub qos: Qos,
    pub subscribe: bool,
}

/// The longest topic name of a node frame.
const MAX_TOPIC: usize = 1024;

/// A publisher endpoint (ChROSBridge::CreatePublisher). An empty or too
/// long topic is refused, as CreatePublisher throws for an invalid topic.
fn publisher(topic: &str, type_name: &'static str, qos: Qos) -> Result<Endpoint, HandlerError> {
    if topic.is_empty() || topic.len() > MAX_TOPIC {
        return Err(HandlerError::Config);
    }
    Ok(Endpoint {
        topic: topic.to_owned(),
        type_name,
        qos,
        subscribe: false,
    })
}

/// A subscription endpoint (ChROSBridge::CreateSubscription, default QoS).
fn subscriber(topic: &str, type_name: &'static str) -> Result<Endpoint, HandlerError> {
    Ok(Endpoint {
        subscribe: true,
        ..publisher(topic, type_name, Qos::DEFAULT)?
    })
}

/// ChROSSensorHandlerUtilities::CheckSensorHasFilter: whether the filter
/// list of a sensor holds a filter of the kind of `wanted` (the access
/// filter that exposes its host buffer). The arguments of a filter do not
/// matter, as the C++ looks for its type only.
pub fn check_sensor_has_filter(filters: &[FilterSpec], wanted: &FilterSpec) -> bool {
    let kind = std::mem::discriminant(wanted);
    filters
        .iter()
        .rev()
        .any(|f| std::mem::discriminant(f) == kind)
}

/// The check of a sensor handler's Initialize. `None` is a handler that is
/// given its readings without a sensor: nothing to check.
fn require_filter(
    filters: &Option<Vec<FilterSpec>>,
    wanted: FilterSpec,
) -> Result<(), HandlerError> {
    match filters {
        Some(list) if !check_sensor_has_filter(list, &wanted) => {
            Err(HandlerError::MissingFilter(wanted.name()))
        }
        _ => Ok(()),
    }
}

/// Most sensor filters of a handler.
pub const MAX_SENSOR_FILTERS: usize = 256;

fn filter_list(filters: Vec<FilterSpec>) -> Result<Option<Vec<FilterSpec>>, HandlerError> {
    if filters.len() > MAX_SENSOR_FILTERS {
        return Err(HandlerError::Config);
    }
    Ok(Some(filters))
}

/// Send a publication through a node. Returns the number of peers that got it.
pub fn publish(node: &mut Node, p: &Publication) -> Result<usize, NetError> {
    node.publish(&p.topic, p.type_name, p.qos, &p.bytes)
}

fn builder(type_name: &str) -> Result<MessageBuilder, HandlerError> {
    Ok(MessageBuilder::new(&Schema::standard(), type_name)?)
}

fn finish(
    m: MessageBuilder,
    topic: &str,
    type_name: &'static str,
    qos: Qos,
) -> Result<Publication, HandlerError> {
    Ok(Publication {
        topic: topic.to_owned(),
        type_name,
        qos,
        bytes: m.encode()?,
    })
}

fn time_error(e: FieldError) -> HandlerError {
    match e {
        FieldError::Range(_) => HandlerError::InvalidTime,
        other => HandlerError::Message(other),
    }
}

// The common part of every handler: validation of the step and the rate clock.
fn tick(clock: &mut Clock, time: f64, dt: f64) -> Result<bool, HandlerError> {
    stamp(time).ok_or(HandlerError::InvalidTime)?;
    if !dt.is_finite() || dt < 0. {
        return Err(HandlerError::InvalidTime);
    }
    let mut next = *clock;
    let due = next.advance(dt).ok_or(HandlerError::Overflow)?;
    *clock = next;
    Ok(due)
}

fn header(
    m: &mut MessageBuilder,
    prefix: &str,
    frame: &str,
    time: f64,
) -> Result<(), HandlerError> {
    m.set_string(&format!("{prefix}header.frame_id"), frame)?;
    m.set_time(&format!("{prefix}header.stamp"), time)
        .map_err(time_error)
}

fn vec3(m: &mut MessageBuilder, path: &str, v: [f64; 3]) -> Result<(), HandlerError> {
    for (axis, value) in ["x", "y", "z"].into_iter().zip(v) {
        m.set_f64(&format!("{path}.{axis}"), value)?;
    }
    Ok(())
}

// Chrono quaternions are (e0, e1, e2, e3) = (w, x, y, z); ROS uses (x, y, z, w).
fn quaternion(m: &mut MessageBuilder, path: &str, q: [f64; 4]) -> Result<(), HandlerError> {
    for (axis, value) in ["x", "y", "z", "w"]
        .into_iter()
        .zip([q[1], q[2], q[3], q[0]])
    {
        m.set_f64(&format!("{path}.{axis}"), value)?;
    }
    Ok(())
}

fn rate_clock(rate: f64) -> Result<Clock, HandlerError> {
    Clock::new(rate).ok_or(HandlerError::Config)
}

fn name(frame: &str) -> Result<String, HandlerError> {
    valid_frame(frame)
        .then(|| frame.to_owned())
        .ok_or(HandlerError::Config)
}

/// ChROSClockHandler: `rosgraph_msgs/msg/Clock` with the clock QoS.
#[derive(Debug, Clone)]
pub struct ClockHandler {
    topic: String,
    clock: Clock,
}

impl ClockHandler {
    /// ChROSClockHandler::Initialize: the clock publisher with the clock QoS.
    pub fn initialize(&self) -> Result<Vec<Endpoint>, HandlerError> {
        Ok(vec![publisher(
            &self.topic,
            "rosgraph_msgs/msg/Clock",
            Qos::CLOCK,
        )?])
    }

    pub fn new(rate: f64, topic: &str) -> Result<Self, HandlerError> {
        Ok(Self {
            topic: topic.to_owned(),
            clock: rate_clock(rate)?,
        })
    }

    pub fn advance(&mut self, time: f64, dt: f64) -> Result<Option<Publication>, HandlerError> {
        if !tick(&mut self.clock, time, dt)? {
            return Ok(None);
        }
        let mut m = builder("rosgraph_msgs/msg/Clock")?;
        m.set_time("clock", time).map_err(time_error)?;
        finish(m, &self.topic, "rosgraph_msgs/msg/Clock", Qos::CLOCK).map(Some)
    }
}

/// The state of a body that ChROSBodyHandler publishes. Quaternions are
/// (e0, e1, e2, e3). Position, orientation and linear derivatives are in
/// world axes. Angular velocity and acceleration are in body axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyState {
    pub position: [f64; 3],
    pub rotation: [f64; 4],
    pub linear_velocity: [f64; 3],
    pub angular_velocity: [f64; 3],
    pub linear_acceleration: [f64; 3],
    pub angular_acceleration: [f64; 3],
}

/// ChROSBodyHandler: pose, twist and accel on `<topic>/pose`, `/twist`, `/accel`.
#[derive(Debug, Clone)]
pub struct BodyHandler {
    body_name: String,
    world_frame: String,
    topic: String,
    clock: Clock,
}

impl BodyHandler {
    /// ChROSBodyHandler::Initialize: the pose, twist and accel publishers.
    pub fn initialize(&self) -> Result<Vec<Endpoint>, HandlerError> {
        let topic = |suffix: &str| format!("{}/{suffix}", self.topic);
        Ok(vec![
            publisher(
                &topic("pose"),
                "geometry_msgs/msg/PoseStamped",
                Qos::DEFAULT,
            )?,
            publisher(
                &topic("twist"),
                "geometry_msgs/msg/TwistStamped",
                Qos::DEFAULT,
            )?,
            publisher(
                &topic("accel"),
                "geometry_msgs/msg/AccelStamped",
                Qos::DEFAULT,
            )?,
        ])
    }

    pub fn new(rate: f64, body_name: &str, topic: &str) -> Result<Self, HandlerError> {
        Self::with_world_frame(rate, body_name, topic, "world")
    }

    /// Use `world_frame` as the frame ID for the absolute COM pose.
    pub fn with_world_frame(
        rate: f64,
        body_name: &str,
        topic: &str,
        world_frame: &str,
    ) -> Result<Self, HandlerError> {
        Ok(Self {
            body_name: name(body_name)?,
            world_frame: name(world_frame)?,
            topic: topic.to_owned(),
            clock: rate_clock(rate)?,
        })
    }

    pub fn advance(
        &mut self,
        time: f64,
        dt: f64,
        body: &BodyState,
    ) -> Result<Vec<Publication>, HandlerError> {
        if !tick(&mut self.clock, time, dt)? {
            return Ok(Vec::new());
        }
        // Project each world vector onto the body's axes, as in ChQuaternion::RotateBack.
        let [w, x, y, z] = body.rotation;
        let q = crate::math::Quat::new(w, x, y, z);
        let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|axis| q.rotate(axis));
        let local = |[x, y, z]: [f64; 3]| axes.map(|axis| axis.dot(Vec3::new(x, y, z)));
        let mut pose = builder("geometry_msgs/msg/PoseStamped")?;
        header(&mut pose, "", &self.world_frame, time)?;
        vec3(&mut pose, "pose.position", body.position)?;
        quaternion(&mut pose, "pose.orientation", body.rotation)?;
        let mut twist = builder("geometry_msgs/msg/TwistStamped")?;
        header(&mut twist, "", &self.body_name, time)?;
        vec3(&mut twist, "twist.linear", local(body.linear_velocity))?;
        vec3(&mut twist, "twist.angular", body.angular_velocity)?;
        let mut accel = builder("geometry_msgs/msg/AccelStamped")?;
        header(&mut accel, "", &self.body_name, time)?;
        vec3(&mut accel, "accel.linear", local(body.linear_acceleration))?;
        vec3(&mut accel, "accel.angular", body.angular_acceleration)?;
        let topic = |suffix: &str| format!("{}/{suffix}", self.topic);
        Ok(vec![
            finish(
                pose,
                &topic("pose"),
                "geometry_msgs/msg/PoseStamped",
                Qos::DEFAULT,
            )?,
            finish(
                twist,
                &topic("twist"),
                "geometry_msgs/msg/TwistStamped",
                Qos::DEFAULT,
            )?,
            finish(
                accel,
                &topic("accel"),
                "geometry_msgs/msg/AccelStamped",
                Qos::DEFAULT,
            )?,
        ])
    }
}

/// One transform of ChROSTFHandler: the child frame in the parent frame.
#[derive(Debug, Clone, PartialEq)]
pub struct Transform {
    pub parent_frame: String,
    pub child_frame: String,
    pub translation: [f64; 3],
    /// (e0, e1, e2, e3)
    pub rotation: [f64; 4],
}

/// ChBodyTransform of ChROSTFHandler: a body, as its index in the body
/// frames of [TfHandler::advance_bodies], and its frame id.
#[derive(Debug, Clone, PartialEq)]
pub struct BodyTransform {
    pub body: usize,
    pub frame_id: String,
}

/// ChFrameTransform of ChROSTFHandler: a fixed frame in the frame of its
/// parent body, and its frame id.
#[derive(Debug, Clone, PartialEq)]
pub struct FrameTransform {
    pub frame: Frame,
    pub frame_id: String,
}

/// ChROSTransform of ChROSTFHandler: the child of a registered transform.
#[derive(Debug, Clone, PartialEq)]
pub enum TfChild {
    Body(BodyTransform),
    Frame(FrameTransform),
}

/// ChROSTFHandler: one `tf2_msgs/msg/TFMessage` on `/tf` with all transforms.
/// Either the caller passes the transforms of each step to [Self::advance],
/// or it registers them (AddTransform, AddSensor, AddURDF) and passes the
/// body frames to [Self::advance_bodies].
#[derive(Debug, Clone)]
pub struct TfHandler {
    topic: String,
    clock: Clock,
    transforms: Vec<(BodyTransform, TfChild)>,
}

impl TfHandler {
    /// ChROSTFHandler::Initialize: the /tf publisher.
    pub fn initialize(&self) -> Result<Vec<Endpoint>, HandlerError> {
        Ok(vec![publisher(
            &self.topic,
            "tf2_msgs/msg/TFMessage",
            Qos::DEFAULT,
        )?])
    }

    pub fn new(rate: f64) -> Result<Self, HandlerError> {
        Ok(Self {
            topic: "/tf".to_owned(),
            clock: rate_clock(rate)?,
            transforms: Vec::new(),
        })
    }

    /// Most registered transforms.
    pub const MAX_TRANSFORMS: usize = 65536;

    /// The registered transforms in order.
    pub fn transforms(&self) -> &[(BodyTransform, TfChild)] {
        &self.transforms
    }

    fn push(&mut self, parent: BodyTransform, child: TfChild) -> Result<(), HandlerError> {
        if self.transforms.len() >= Self::MAX_TRANSFORMS {
            return Err(HandlerError::Config);
        }
        self.transforms.push((parent, child));
        Ok(())
    }

    /// The frame id of a body: the given id, or the body name when it is
    /// empty (as the C++ defaults to GetName).
    fn body_frame(body: (usize, &str), frame_id: &str) -> Result<BodyTransform, HandlerError> {
        let id = if frame_id.is_empty() {
            body.1
        } else {
            frame_id
        };
        Ok(BodyTransform {
            body: body.0,
            frame_id: name(id)?,
        })
    }

    /// AddTransform of two bodies, each `(index, name)`: each step publishes
    /// the frame of the child in the frame of the parent. An empty frame id
    /// takes the body name; an invalid one, or a full list, is refused with
    /// no change.
    pub fn add_body_transform(
        &mut self,
        parent: (usize, &str),
        parent_frame_id: &str,
        child: (usize, &str),
        child_frame_id: &str,
    ) -> Result<(), HandlerError> {
        let parent = Self::body_frame(parent, parent_frame_id)?;
        let child = Self::body_frame(child, child_frame_id)?;
        self.push(parent, TfChild::Body(child))
    }

    /// AddTransform of a body and a fixed frame in the body frame. The child
    /// frame id is kept as given, also when empty, as in C++.
    pub fn add_frame_transform(
        &mut self,
        parent: (usize, &str),
        parent_frame_id: &str,
        child_frame: Frame,
        child_frame_id: &str,
    ) -> Result<(), HandlerError> {
        let parent = Self::body_frame(parent, parent_frame_id)?;
        let finite = child_frame.position.is_finite()
            && [
                child_frame.rotation.w,
                child_frame.rotation.x,
                child_frame.rotation.y,
                child_frame.rotation.z,
            ]
            .iter()
            .all(|v| v.is_finite());
        if !finite || (!child_frame_id.is_empty() && !valid_frame(child_frame_id)) {
            return Err(HandlerError::Config);
        }
        let child = FrameTransform {
            frame: child_frame,
            frame_id: child_frame_id.to_owned(),
        };
        self.push(parent, TfChild::Frame(child))
    }

    /// AddSensor: the offset pose of a sensor in its parent body, named
    /// `parent_name`.
    pub fn add_sensor(
        &mut self,
        sensor: &crate::sensor::dynamic::DynamicSensor,
        parent_name: &str,
        parent_frame_id: &str,
        child_frame_id: &str,
    ) -> Result<(), HandlerError> {
        self.add_frame_transform(
            (sensor.parent(), parent_name),
            parent_frame_id,
            sensor.offset_pose(),
            child_frame_id,
        )
    }

    /// AddURDF: one body transform for each link that has a parent joint,
    /// from the parent link to the child link, with the link names as frame
    /// ids. `bodies[i]` is the body of link `i`. Links go in the order of
    /// their names, as urdfdom's getLinks walks its map. A body list of
    /// another length, or a list that would overflow, is refused with no
    /// change.
    pub fn add_urdf(
        &mut self,
        robot: &crate::urdf::Robot,
        bodies: &[usize],
    ) -> Result<(), HandlerError> {
        if bodies.len() != robot.links.len()
            || self.transforms.len() + robot.joints.len() > Self::MAX_TRANSFORMS
        {
            return Err(HandlerError::Config);
        }
        let mut links: Vec<usize> = (0..robot.links.len()).collect();
        links.sort_by(|a, b| robot.links[*a].name.cmp(&robot.links[*b].name));
        let mut added = Vec::new();
        for link in links {
            let Some(joint) = robot.joints.iter().find(|j| j.child == link) else {
                continue;
            };
            let (parent, child) = (&robot.links[joint.parent], &robot.links[joint.child]);
            added.push((
                Self::body_frame((bodies[joint.parent], ""), &parent.name)?,
                TfChild::Body(Self::body_frame((bodies[joint.child], ""), &child.name)?),
            ));
        }
        self.transforms.extend(added);
        Ok(())
    }

    /// Tick of the registered transforms: `bodies` holds the reference frame
    /// of every body in absolute coordinates. A body child is the frame of
    /// the child in the parent (`parent⁻¹ · child`), a frame child the fixed
    /// frame. A body index outside `bodies` is refused before the clock
    /// moves.
    pub fn advance_bodies(
        &mut self,
        time: f64,
        dt: f64,
        bodies: &[Frame],
    ) -> Result<Option<Publication>, HandlerError> {
        let frame = |b: &BodyTransform| {
            bodies
                .get(b.body)
                .copied()
                .ok_or(HandlerError::InvalidSample)
        };
        let transforms = self
            .transforms
            .iter()
            .map(|(parent, child)| {
                let (pose, id) = match child {
                    TfChild::Body(c) => (frame(parent)?.inverse() * frame(c)?, &c.frame_id),
                    TfChild::Frame(c) => {
                        frame(parent)?;
                        (c.frame, &c.frame_id)
                    }
                };
                let q = pose.rotation;
                Ok(Transform {
                    parent_frame: parent.frame_id.clone(),
                    child_frame: id.clone(),
                    translation: [pose.position.x, pose.position.y, pose.position.z],
                    rotation: [q.w, q.x, q.y, q.z],
                })
            })
            .collect::<Result<Vec<_>, HandlerError>>()?;
        self.advance(time, dt, &transforms)
    }

    pub fn advance(
        &mut self,
        time: f64,
        dt: f64,
        transforms: &[Transform],
    ) -> Result<Option<Publication>, HandlerError> {
        if !tick(&mut self.clock, time, dt)? {
            return Ok(None);
        }
        let mut m = builder("tf2_msgs/msg/TFMessage")?;
        for t in transforms {
            let tf = m.append("transforms")?;
            header(tf, "", &t.parent_frame, time)?;
            tf.set_string("child_frame_id", &t.child_frame)?;
            vec3(tf, "transform.translation", t.translation)?;
            quaternion(tf, "transform.rotation", t.rotation)?;
        }
        finish(m, &self.topic, "tf2_msgs/msg/TFMessage", Qos::DEFAULT).map(Some)
    }
}

/// Which three-axis quantity a [SensorHandler] reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Axis3 {
    /// ChROSAccelerometerHandler: `linear_acceleration` of a `sensor_msgs/msg/Imu`.
    Acceleration,
    /// ChROSGyroscopeHandler: `angular_velocity` of a `sensor_msgs/msg/Imu`.
    AngularVelocity,
    /// ChROSMagnetometerHandler: `magnetic_field` of a `sensor_msgs/msg/MagneticField`.
    MagneticField,
}

/// The accelerometer, gyroscope and magnetometer handlers. Each keeps the
/// running mean of the C++ handlers and reports the outer product about it as
/// the covariance (see [super::ImuHandler]). The latest sample and covariance
/// feed the combined IMU handler.
#[derive(Debug, Clone)]
pub struct SensorHandler {
    axis: Axis3,
    filters: Option<Vec<FilterSpec>>,
    frame_id: String,
    topic: String,
    clock: Clock,
    reading: Reading,
    sample: Vec3,
    covariance: [f64; 9],
}

impl SensorHandler {
    /// The Initialize of ChROSAccelerometerHandler, ChROSGyroscopeHandler and
    /// ChROSMagnetometerHandler: fails without the accel, gyro or magnet
    /// access filter, then opens the Imu or MagneticField publisher.
    pub fn initialize(&self) -> Result<Vec<Endpoint>, HandlerError> {
        let (filter, type_name) = match self.axis {
            Axis3::Acceleration => (FilterSpec::AccelAccess, "sensor_msgs/msg/Imu"),
            Axis3::AngularVelocity => (FilterSpec::GyroAccess, "sensor_msgs/msg/Imu"),
            Axis3::MagneticField => (FilterSpec::MagnetAccess, "sensor_msgs/msg/MagneticField"),
        };
        require_filter(&self.filters, filter)?;
        Ok(vec![publisher(&self.topic, type_name, Qos::DEFAULT)?])
    }

    /// The filter list of the sensor, which [Self::initialize] checks for
    /// the access filter (CheckSensorHasFilter). Without a list the handler
    /// is given its readings directly and the check passes. More than
    /// [MAX_SENSOR_FILTERS] filters are refused with no change.
    pub fn set_sensor_filters(&mut self, filters: Vec<FilterSpec>) -> Result<(), HandlerError> {
        self.filters = filter_list(filters)?;
        Ok(())
    }

    pub fn new(axis: Axis3, rate: f64, frame_id: &str, topic: &str) -> Result<Self, HandlerError> {
        Ok(Self {
            axis,
            filters: None,
            frame_id: name(frame_id)?,
            topic: topic.to_owned(),
            clock: rate_clock(rate)?,
            reading: Reading::default(),
            sample: Vec3::default(),
            covariance: [0.; 9],
        })
    }

    pub fn tick_count(&self) -> u64 {
        self.clock.ticks
    }

    /// Last published vector and covariance in ROS units (T and T² for magnetic fields).
    pub fn latest(&self) -> (Vec3, [f64; 9]) {
        (self.sample, self.covariance)
    }

    /// Magnetic samples are in gauss as delivered by ChMagnetometerSensor.
    /// `sample` is `None` before the first sensor buffer exists: the tick is
    /// counted and nothing is published.
    pub fn advance(
        &mut self,
        time: f64,
        dt: f64,
        sample: Option<Vec3>,
    ) -> Result<Option<Publication>, HandlerError> {
        stamp(time).ok_or(HandlerError::InvalidTime)?;
        if !dt.is_finite() || dt < 0. || sample.is_some_and(|s| !s.is_finite()) {
            return Err(if sample.is_some_and(|s| !s.is_finite()) {
                HandlerError::InvalidSample
            } else {
                HandlerError::InvalidTime
            });
        }
        let mut clock = self.clock;
        if !clock.advance(dt).ok_or(HandlerError::Overflow)? {
            self.clock = clock;
            return Ok(None);
        }
        let Some(value) = sample else {
            self.clock = clock;
            return Ok(None);
        };
        let value = if self.axis == Axis3::MagneticField {
            value * 1e-4 // gauss to tesla before updating statistics
        } else {
            value
        };
        let mut reading = self.reading;
        let covariance = reading
            .update(value, self.clock.ticks)
            .map_err(|_| HandlerError::Overflow)?;
        let (type_name, field): (&'static str, &str) = match self.axis {
            Axis3::Acceleration => ("sensor_msgs/msg/Imu", "linear_acceleration"),
            Axis3::AngularVelocity => ("sensor_msgs/msg/Imu", "angular_velocity"),
            Axis3::MagneticField => ("sensor_msgs/msg/MagneticField", "magnetic_field"),
        };
        let mut m = builder(type_name)?;
        header(&mut m, "", &self.frame_id, time)?;
        if self.axis != Axis3::MagneticField {
            m.set_f64_slice("orientation_covariance", &super::IMU_UNAVAILABLE)?;
            let absent = if self.axis == Axis3::Acceleration {
                "angular_velocity_covariance"
            } else {
                "linear_acceleration_covariance"
            };
            m.set_f64_slice(absent, &super::IMU_UNAVAILABLE)?;
        }
        vec3(&mut m, field, [value.x, value.y, value.z])?;
        m.set_f64_slice(&format!("{field}_covariance"), &covariance)?;
        let publication = finish(m, &self.topic, type_name, Qos::DEFAULT)?;
        self.clock = clock;
        self.reading = reading;
        self.sample = value;
        self.covariance = covariance;
        Ok(Some(publication))
    }
}

/// A GPS fix as ChGPSSensor reports it (degrees and metres) with the sensor time.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GpsFix {
    pub latitude: f64,
    pub longitude: f64,
    pub altitude: f64,
    pub time: f64,
}

/// ChROSGPSHandler: `sensor_msgs/msg/NavSatFix`. The stamp is the sensor time.
/// The covariance comes from the running mean of the local position.
#[derive(Debug, Clone)]
pub struct GpsHandler {
    filters: Option<Vec<FilterSpec>>,
    frame_id: String,
    topic: String,
    reference: Vec3,
    clock: Clock,
    reading: Reading,
}

// sensor_msgs/msg/NavSatFix.COVARIANCE_TYPE_APPROXIMATED
const COVARIANCE_TYPE_APPROXIMATED: u64 = 1;

impl GpsHandler {
    /// ChROSGPSHandler::Initialize: fails without a GPS access filter, then
    /// opens the NavSatFix publisher.
    pub fn initialize(&self) -> Result<Vec<Endpoint>, HandlerError> {
        require_filter(&self.filters, FilterSpec::GpsAccess)?;
        Ok(vec![publisher(
            &self.topic,
            "sensor_msgs/msg/NavSatFix",
            Qos::DEFAULT,
        )?])
    }

    /// The filter list of the sensor, which [Self::initialize] checks for
    /// the access filter (CheckSensorHasFilter). Without a list the handler
    /// is given its readings directly and the check passes. More than
    /// [MAX_SENSOR_FILTERS] filters are refused with no change.
    pub fn set_sensor_filters(&mut self, filters: Vec<FilterSpec>) -> Result<(), HandlerError> {
        self.filters = filter_list(filters)?;
        Ok(())
    }

    /// `reference` is the GPS reference point of the sensor, as ChGPSUtils uses it.
    pub fn new(
        rate: f64,
        frame_id: &str,
        topic: &str,
        reference: Vec3,
    ) -> Result<Self, HandlerError> {
        Ok(Self {
            filters: None,
            frame_id: name(frame_id)?,
            topic: topic.to_owned(),
            reference,
            clock: rate_clock(rate)?,
            reading: Reading::default(),
        })
    }

    pub fn advance(
        &mut self,
        time: f64,
        dt: f64,
        fix: Option<GpsFix>,
    ) -> Result<Option<Publication>, HandlerError> {
        stamp(time).ok_or(HandlerError::InvalidTime)?;
        if !dt.is_finite() || dt < 0. {
            return Err(HandlerError::InvalidTime);
        }
        if fix.is_some_and(|f| {
            ![f.latitude, f.longitude, f.altitude, f.time]
                .iter()
                .all(|v| v.is_finite())
        }) {
            return Err(HandlerError::InvalidSample);
        }
        let mut clock = self.clock;
        if !clock.advance(dt).ok_or(HandlerError::Overflow)? {
            self.clock = clock;
            return Ok(None);
        }
        let Some(fix) = fix else {
            self.clock = clock;
            return Ok(None);
        };
        // The local projection takes longitude first. NavSatFix retains its own field order.
        let local = crate::sensor::gps_to_enu(
            Vec3 {
                x: fix.longitude,
                y: fix.latitude,
                z: fix.altitude,
            },
            self.reference,
        );
        let mut reading = self.reading;
        let covariance = reading
            .update(local, self.clock.ticks)
            .map_err(|_| HandlerError::Overflow)?;
        let mut m = builder("sensor_msgs/msg/NavSatFix")?;
        header(&mut m, "", &self.frame_id, fix.time)?;
        m.set_f64("latitude", fix.latitude)?;
        m.set_f64("longitude", fix.longitude)?;
        m.set_f64("altitude", fix.altitude)?;
        m.set_f64_slice("position_covariance", &covariance)?;
        m.set_u64("position_covariance_type", COVARIANCE_TYPE_APPROXIMATED)?;
        let publication = finish(m, &self.topic, "sensor_msgs/msg/NavSatFix", Qos::DEFAULT)?;
        self.clock = clock;
        self.reading = reading;
        Ok(Some(publication))
    }
}

/// ChROSCameraHandler: `sensor_msgs/msg/Image`, encoding `rgba8`, sensor-data QoS.
#[derive(Debug, Clone)]
pub struct CameraHandler {
    filters: Option<Vec<FilterSpec>>,
    frame_id: String,
    topic: String,
    width: u32,
    height: u32,
    clock: Clock,
}

impl CameraHandler {
    /// ChROSCameraHandler::Initialize: fails without an RGBA8 access filter,
    /// then opens the Image publisher with the sensor-data QoS.
    pub fn initialize(&self) -> Result<Vec<Endpoint>, HandlerError> {
        require_filter(&self.filters, FilterSpec::Rgba8Access)?;
        Ok(vec![publisher(
            &self.topic,
            "sensor_msgs/msg/Image",
            Qos::SENSOR_DATA,
        )?])
    }

    /// The filter list of the sensor, which [Self::initialize] checks for
    /// the access filter (CheckSensorHasFilter). Without a list the handler
    /// is given its readings directly and the check passes. More than
    /// [MAX_SENSOR_FILTERS] filters are refused with no change.
    pub fn set_sensor_filters(&mut self, filters: Vec<FilterSpec>) -> Result<(), HandlerError> {
        self.filters = filter_list(filters)?;
        Ok(())
    }

    /// `width` and `height` are post-filter pixel dimensions. Ray sampling does not divide them.
    pub fn new(
        rate: f64,
        frame_id: &str,
        topic: &str,
        width: u32,
        height: u32,
    ) -> Result<Self, HandlerError> {
        if width == 0 || height == 0 || width.checked_mul(4).is_none() {
            return Err(HandlerError::Config);
        }
        Ok(Self {
            filters: None,
            frame_id: name(frame_id)?,
            topic: topic.to_owned(),
            width,
            height,
            clock: rate_clock(rate)?,
        })
    }

    /// The topic, for ChROSPublisher::GetSubscriptionCount of the caller.
    pub fn topic(&self) -> &str {
        &self.topic
    }

    /// `rgba` is `width * height * 4` bytes, or `None` before the first frame.
    /// Nothing is built when the topic has no subscriber.
    pub fn advance(
        &mut self,
        time: f64,
        dt: f64,
        rgba: Option<&[u8]>,
        subscribers: usize,
    ) -> Result<Option<Publication>, HandlerError> {
        self.advance_frame(time, dt, rgba, subscribers, time, None)
    }

    /// Publish a retained frame stamped at acquisition. Supply the acquired
    /// dimensions when an image filter changes the configured size.
    pub fn advance_frame(
        &mut self,
        time: f64,
        dt: f64,
        rgba: Option<&[u8]>,
        subscribers: usize,
        acquisition_time: f64,
        dimensions: Option<(u32, u32)>,
    ) -> Result<Option<Publication>, HandlerError> {
        stamp(acquisition_time).ok_or(HandlerError::InvalidTime)?;
        let (width, height) = dimensions.unwrap_or((self.width, self.height));
        let step = width.checked_mul(4).ok_or(HandlerError::InvalidSample)?;
        if width == 0
            || height == 0
            || rgba.is_some_and(|d| d.len() as u64 != u64::from(step) * u64::from(height))
        {
            return Err(HandlerError::InvalidSample);
        }
        if !tick(&mut self.clock, time, dt)? || subscribers == 0 {
            return Ok(None);
        }
        let Some(data) = rgba else {
            return Ok(None);
        };
        let mut m = builder("sensor_msgs/msg/Image")?;
        header(&mut m, "", &self.frame_id, acquisition_time)?;
        m.set_u64("height", height.into())?;
        m.set_u64("width", width.into())?;
        m.set_string("encoding", "rgba8")?;
        m.set_u64("step", step.into())?;
        m.set_bytes("data", data)?;
        finish(m, &self.topic, "sensor_msgs/msg/Image", Qos::SENSOR_DATA).map(Some)
    }
}

/// The LaserScan of ChROSLidarHandler. Also used by [super::VehicleBridge].
/// `hfov` is a float32 like in the sensor, so the arithmetic is in float32.
#[allow(clippy::too_many_arguments)]
pub(crate) fn laser_scan(
    frame_id: &str,
    time: f64,
    hfov: f32,
    width: usize,
    max_distance: f64,
    update_rate: f64,
    ranges: &[f32],
    intensities: &[f32],
) -> Result<Vec<u8>, FieldError> {
    let mut m = MessageBuilder::new(&Schema::standard(), "sensor_msgs/msg/LaserScan")?;
    m.set_string("header.frame_id", frame_id)?;
    m.set_time("header.stamp", time)?;
    m.set_f64("angle_min", f64::from(-hfov / 2.))?;
    // Both end rays are sampled. With one beam the kernel uses the index-zero direction.
    m.set_f64(
        "angle_max",
        f64::from(if width > 1 { hfov / 2. } else { -hfov / 2. }),
    )?;
    m.set_f64(
        "angle_increment",
        if width > 1 {
            f64::from(hfov / (width - 1) as f32)
        } else {
            0.
        },
    )?;
    m.set_f64("time_increment", 0.)?;
    m.set_f64("scan_time", f64::from((1. / update_rate) as f32))?;
    m.set_f64("range_min", 0.)?;
    m.set_f64("range_max", max_distance)?;
    m.set_f32_slice("ranges", ranges)?;
    m.set_f32_slice("intensities", intensities)?;
    m.encode()
}

/// Which message ChROSLidarHandler publishes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LidarMessage {
    PointCloud2,
    LaserScan,
}

/// ChROSLidarHandler.
#[derive(Debug, Clone)]
pub struct LidarHandler {
    kind: LidarMessage,
    filters: Option<Vec<FilterSpec>>,
    frame_id: String,
    topic: String,
    width: u32,
    height: u32,
    hfov: f32,
    max_distance: f64,
    sensor_rate: f64,
    clock: Clock,
}

impl LidarHandler {
    /// ChROSLidarHandler::Initialize: the point cloud or the laser scan
    /// publisher, by the message of the handler.
    pub fn initialize(&self) -> Result<Vec<Endpoint>, HandlerError> {
        match self.kind {
            LidarMessage::PointCloud2 => self.init_point_cloud2(),
            LidarMessage::LaserScan => self.init_laser_scan(),
        }
    }

    /// ChROSLidarHandler::InitPointCloud2: fails without an XYZI access
    /// filter, then opens the PointCloud2 publisher (sensor-data QoS).
    pub fn init_point_cloud2(&self) -> Result<Vec<Endpoint>, HandlerError> {
        require_filter(&self.filters, FilterSpec::XyziAccess)?;
        Ok(vec![publisher(
            &self.topic,
            "sensor_msgs/msg/PointCloud2",
            Qos::SENSOR_DATA,
        )?])
    }

    /// ChROSLidarHandler::InitLaserScan: fails without a DI access filter,
    /// then opens the LaserScan publisher (sensor-data QoS).
    pub fn init_laser_scan(&self) -> Result<Vec<Endpoint>, HandlerError> {
        require_filter(&self.filters, FilterSpec::DiAccess)?;
        Ok(vec![publisher(
            &self.topic,
            "sensor_msgs/msg/LaserScan",
            Qos::SENSOR_DATA,
        )?])
    }

    /// The filter list of the sensor, which [Self::initialize] checks for
    /// the access filter (CheckSensorHasFilter). Without a list the handler
    /// is given its readings directly and the check passes. More than
    /// [MAX_SENSOR_FILTERS] filters are refused with no change.
    pub fn set_sensor_filters(&mut self, filters: Vec<FilterSpec>) -> Result<(), HandlerError> {
        self.filters = filter_list(filters)?;
        Ok(())
    }

    /// `rate` is the publication rate. `sensor_rate` is the update rate of
    /// the sensor (the scan duration is its inverse). `hfov` is in radians.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        kind: LidarMessage,
        rate: f64,
        sensor_rate: f64,
        frame_id: &str,
        topic: &str,
        width: u32,
        height: u32,
        hfov: f32,
        max_distance: f64,
    ) -> Result<Self, HandlerError> {
        if width == 0
            || height == 0
            || !sensor_rate.is_finite()
            || sensor_rate <= 0.
            || !max_distance.is_finite()
        {
            return Err(HandlerError::Config);
        }
        Ok(Self {
            kind,
            filters: None,
            frame_id: name(frame_id)?,
            topic: topic.to_owned(),
            width,
            height,
            hfov,
            max_distance,
            sensor_rate,
            clock: rate_clock(rate)?,
        })
    }

    /// The topic, for ChROSPublisher::GetSubscriptionCount of the caller.
    pub fn topic(&self) -> &str {
        &self.topic
    }

    /// Organized point cloud: `xyzi` holds `width * height` points of four float32 values.
    pub fn advance_cloud(
        &mut self,
        time: f64,
        dt: f64,
        xyzi: Option<&[f32]>,
        subscribers: usize,
    ) -> Result<Option<Publication>, HandlerError> {
        self.advance_cloud_frame(time, dt, xyzi, subscribers, time, false)
    }

    /// A compacted ChFilterPCfromDepth frame contains only the returned XYZI
    /// tuples, up to two per beam. Some(&[]) is an all-miss scan, None is warm-up.
    pub fn advance_cloud_frame(
        &mut self,
        time: f64,
        dt: f64,
        xyzi: Option<&[f32]>,
        subscribers: usize,
        acquisition_time: f64,
        compacted: bool,
    ) -> Result<Option<Publication>, HandlerError> {
        if self.kind != LidarMessage::PointCloud2 {
            return Err(HandlerError::Config);
        }
        stamp(acquisition_time).ok_or(HandlerError::InvalidTime)?;
        let beams = u64::from(self.width) * u64::from(self.height);
        let (width, height) = if let Some(data) = xyzi {
            let points = (data.len() / 4) as u64;
            if !data.len().is_multiple_of(4) || points > u64::from(u32::MAX / 16) {
                return Err(HandlerError::InvalidSample);
            }
            if compacted && points <= beams.saturating_mul(2) {
                (points as u32, 1)
            } else if !compacted && points == beams {
                (self.width, self.height)
            } else {
                return Err(HandlerError::InvalidSample);
            }
        } else {
            (self.width, self.height)
        };
        if !tick(&mut self.clock, time, dt)? || subscribers == 0 {
            return Ok(None);
        }
        let Some(data) = xyzi else {
            return Ok(None);
        };
        let point_step: u64 = 16;
        let mut m = builder("sensor_msgs/msg/PointCloud2")?;
        header(&mut m, "", &self.frame_id, acquisition_time)?;
        m.set_u64("height", height.into())?;
        m.set_u64("width", width.into())?;
        m.set_bool("is_bigendian", false)?;
        m.set_bool("is_dense", true)?;
        m.set_u64("point_step", point_step)?;
        m.set_u64("row_step", point_step * u64::from(width))?;
        for (i, field) in ["x", "y", "z", "intensity"].into_iter().enumerate() {
            let f = m.append("fields")?;
            f.set_string("name", field)?;
            f.set_u64("offset", 4 * i as u64)?;
            f.set_u64("datatype", 7)?; // PointField.FLOAT32
            f.set_u64("count", 1)?;
        }
        let bytes: Vec<u8> = data.iter().flat_map(|v| v.to_le_bytes()).collect();
        m.set_bytes("data", &bytes)?;
        finish(
            m,
            &self.topic,
            "sensor_msgs/msg/PointCloud2",
            Qos::SENSOR_DATA,
        )
        .map(Some)
    }

    /// Laser scan: one row of `width` depth and intensity values.
    pub fn advance_scan(
        &mut self,
        time: f64,
        dt: f64,
        row: Option<(&[f32], &[f32])>,
        subscribers: usize,
    ) -> Result<Option<Publication>, HandlerError> {
        self.advance_scan_frame(time, dt, row, subscribers, time, 0.)
    }

    /// Sensor timestamps mark collection end. LaserScan reports the first ray.
    pub fn advance_scan_frame(
        &mut self,
        time: f64,
        dt: f64,
        row: Option<(&[f32], &[f32])>,
        subscribers: usize,
        acquisition_time: f64,
        collection_window: f64,
    ) -> Result<Option<Publication>, HandlerError> {
        stamp(acquisition_time).ok_or(HandlerError::InvalidTime)?;
        if !collection_window.is_finite() || collection_window < 0. {
            return Err(HandlerError::InvalidTime);
        }
        let first_ray = (acquisition_time - collection_window).max(0.);
        if self.kind != LidarMessage::LaserScan {
            return Err(HandlerError::Config);
        }
        let width = self.width as usize;
        if row.is_some_and(|(r, i)| r.len() != width || i.len() != width) {
            return Err(HandlerError::InvalidSample);
        }
        if !tick(&mut self.clock, time, dt)? || subscribers == 0 {
            return Ok(None);
        }
        let Some((ranges, intensities)) = row else {
            return Ok(None);
        };
        let bytes = laser_scan(
            &self.frame_id,
            first_ray,
            self.hfov,
            width,
            self.max_distance,
            self.sensor_rate,
            ranges,
            intensities,
        )?;
        Ok(Some(Publication {
            topic: self.topic.clone(),
            type_name: "sensor_msgs/msg/LaserScan",
            qos: Qos::SENSOR_DATA,
            bytes,
        }))
    }
}

/// ChROSRobotModelHandler: the robot description as a latched
/// `std_msgs/msg/String`, published once.
#[derive(Debug, Clone)]
pub struct RobotModelHandler {
    topic: String,
    model: String,
    published: bool,
    ticks: u64,
}

impl RobotModelHandler {
    /// ChROSRobotModelHandler::Initialize: the latched robot description
    /// publisher.
    pub fn initialize(&self) -> Result<Vec<Endpoint>, HandlerError> {
        Ok(vec![publisher(
            &self.topic,
            "std_msgs/msg/String",
            Qos::LATCHED,
        )?])
    }

    pub fn new(model: &str, topic: &str) -> Self {
        Self {
            topic: topic.to_owned(),
            model: model.to_owned(),
            published: false,
            ticks: 0,
        }
    }

    /// ChROSRobotModelHandler(ChParserURDF&): the robot description from a
    /// URDF text whose mesh and texture file names are rewritten as `file://`
    /// URIs (as RViz requires). A name with "://" stays; a relative name is
    /// joined to `directory`, the folder of the URDF file (give it absolute:
    /// Wasm has no working directory). The tree is written again with
    /// four-space indentation and the attributes of an element in name order.
    ///
    /// The C++ walks `elem.NextSiblingElement("visual")` from the link instead
    /// of from the visual (ChROSRobotModelHandler.cpp:46 and 55), so it
    /// rewrites only the first visual and the first collision of a link, and
    /// it stops at the first geometry without a shape. That is the result
    /// with `compiled_quirks`; without, every visual and collision is
    /// rewritten. A text that does not parse is refused (the C++ publishes
    /// an empty model).
    pub fn from_urdf(
        urdf: &str,
        directory: &str,
        topic: &str,
        compiled_quirks: bool,
    ) -> Result<Self, HandlerError> {
        let mut doc = crate::xml::parse(urdf).map_err(|_| HandlerError::Config)?;
        let resolve = |name: &str| {
            if name.contains("://") {
                return name.to_owned();
            }
            let path = if name.starts_with('/') || directory.is_empty() {
                name.to_owned()
            } else {
                format!("{}/{name}", directory.trim_end_matches('/'))
            };
            format!("file://{path}")
        };
        // A geometry: false when it has no shape (ParseGeometry).
        let geometry = |element: &mut crate::xml::Node| {
            let Some(shape) = element
                .children
                .iter_mut()
                .find(|c| c.name == "geometry")
                .and_then(|g| g.children.first_mut())
            else {
                return false;
            };
            if shape.name == "mesh" {
                if let Some(name) = shape.attrs.get_mut("filename") {
                    *name = resolve(name);
                }
            }
            true
        };
        // Process of the C++ custom processor: the visuals, then the
        // collisions of each link.
        'links: for link in doc.children.iter_mut().filter(|c| c.name == "link") {
            for kind in ["visual", "collision"] {
                let elements = link.children.iter_mut().filter(|c| c.name == kind);
                for child in elements.take(if compiled_quirks { 1 } else { usize::MAX }) {
                    if !geometry(child) {
                        if compiled_quirks {
                            continue 'links;
                        }
                        continue;
                    }
                    let texture = child
                        .children
                        .iter_mut()
                        .filter(|_| kind == "visual")
                        .find(|c| c.name == "material")
                        .and_then(|m| m.children.iter_mut().find(|c| c.name == "texture"))
                        .and_then(|t| t.attrs.get_mut("filename"));
                    if let Some(name) = texture {
                        *name = resolve(name);
                    }
                }
            }
        }
        let mut model = String::new();
        write_xml(&doc, 0, &mut model);
        Ok(Self::new(&model, topic))
    }

    /// The robot description that the handler publishes.
    pub fn model(&self) -> &str {
        &self.model
    }

    /// Each call is a tick, as the rate 0 of the C++ class ticks every step.
    pub fn advance(&mut self) -> Result<Option<Publication>, HandlerError> {
        self.ticks = self.ticks.checked_add(1).ok_or(HandlerError::Overflow)?;
        if self.published {
            return Ok(None);
        }
        let mut m = builder("std_msgs/msg/String")?;
        m.set_string("data", &self.model)?;
        let publication = finish(m, &self.topic, "std_msgs/msg/String", Qos::LATCHED)?;
        self.published = true;
        Ok(Some(publication))
    }
}

/// An XML tree as text: one element per line, four spaces per level.
fn write_xml(node: &crate::xml::Node, depth: usize, out: &mut String) {
    let escape = |text: &str, quote: bool| {
        let mut e = String::with_capacity(text.len());
        for c in text.chars() {
            match c {
                '&' => e.push_str("&amp;"),
                '<' => e.push_str("&lt;"),
                '>' => e.push_str("&gt;"),
                '"' if quote => e.push_str("&quot;"),
                c => e.push(c),
            }
        }
        e
    };
    let indent = "    ".repeat(depth);
    out.push_str(&indent);
    out.push('<');
    out.push_str(&node.name);
    for (key, value) in &node.attrs {
        out.push_str(&format!(" {key}=\"{}\"", escape(value, true)));
    }
    let text = node.text.trim();
    if node.children.is_empty() && text.is_empty() {
        out.push_str("/>\n");
        return;
    }
    out.push('>');
    if node.children.is_empty() {
        out.push_str(&escape(text, false));
    } else {
        out.push('\n');
        if !text.is_empty() {
            out.push_str(&format!("{indent}    {}\n", escape(text, false)));
        }
        for child in &node.children {
            write_xml(child, depth + 1, out);
        }
        out.push_str(&indent);
    }
    out.push_str(&format!("</{}>\n", node.name));
}

/// The type name of the driver input message.
pub const DRIVER_INPUTS: &str = "chrono_ros_interfaces/msg/DriverInputs";

/// The message that a driver publishes (for a test or a remote driver).
pub fn driver_inputs_message(
    steering: f64,
    throttle: f64,
    braking: f64,
) -> Result<Vec<u8>, FieldError> {
    let mut m = MessageBuilder::new(&Schema::standard(), DRIVER_INPUTS)?;
    m.set_f64("steering", steering)?;
    m.set_f64("throttle", throttle)?;
    m.set_f64("braking", braking)?;
    m.encode()
}

/// ChROSDriverInputsHandler: the latest message wins, and each tick applies it.
#[derive(Debug, Clone)]
pub struct DriverInputsHandler {
    topic: String,
    clock: Clock,
    steering: f64,
    throttle: f64,
    braking: f64,
}

impl DriverInputsHandler {
    /// ChROSDriverInputsHandler::Initialize: the subscription of the driver
    /// inputs.
    pub fn initialize(&self) -> Result<Vec<Endpoint>, HandlerError> {
        Ok(vec![subscriber(&self.topic, DRIVER_INPUTS)?])
    }

    pub fn new(rate: f64, topic: &str) -> Result<Self, HandlerError> {
        Ok(Self {
            topic: topic.to_owned(),
            clock: rate_clock(rate)?,
            steering: 0.,
            throttle: 0.,
            braking: 0.,
        })
    }

    pub fn topic(&self) -> &str {
        &self.topic
    }

    /// A sample of the subscribed topic. A message that does not decode is refused.
    pub fn receive(&mut self, bytes: &[u8]) -> Result<(), HandlerError> {
        let m = Schema::standard().decode(DRIVER_INPUTS, bytes)?;
        let get = |p: &str| m.f64(p).ok_or(HandlerError::InvalidSample);
        let (steering, throttle, braking) = (get("steering")?, get("throttle")?, get("braking")?);
        (self.steering, self.throttle, self.braking) = (steering, throttle, braking);
        Ok(())
    }

    /// The inputs to give the driver (steering, throttle, braking) when the tick is due.
    pub fn advance(&mut self, time: f64, dt: f64) -> Result<Option<[f64; 3]>, HandlerError> {
        Ok(
            tick(&mut self.clock, time, dt)?.then_some([
                self.steering,
                self.throttle,
                self.braking,
            ]),
        )
    }
}

pub const VIPER_DC_MOTOR_CONTROL: &str = "chrono_ros_interfaces/msg/ViperDCMotorControl";

/// A wheel id of 4 means all wheels (`VIPER_WHEEL_UNDEFINED`).
pub const VIPER_WHEEL_UNDEFINED: u8 = 4;

/// What ChROSViperDCMotorControlHandler::Tick gives the Viper driver.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ViperActions {
    /// (angle, wheel). `None` steers all wheels.
    pub steering: Vec<(f64, Option<u8>)>,
    pub lifting: f64,
    /// (torque, wheel) for each of the four wheels that the command names.
    pub stall_torque: Vec<(f64, u8)>,
    pub no_load_speed: Vec<(f64, u8)>,
}

/// ChROSViperDCMotorControlHandler.
#[derive(Debug, Clone)]
pub struct ViperHandler {
    topic: String,
    clock: Clock,
    steering: Vec<(f64, u8)>,
    lifting: f64,
    stall: (f64, u8),
    no_load: (f64, u8),
}

impl ViperHandler {
    /// ChROSViperDCMotorControlHandler::Initialize: the subscription of the
    /// motor commands.
    pub fn initialize(&self) -> Result<Vec<Endpoint>, HandlerError> {
        Ok(vec![subscriber(&self.topic, VIPER_DC_MOTOR_CONTROL)?])
    }

    pub fn new(rate: f64, topic: &str) -> Result<Self, HandlerError> {
        Ok(Self {
            topic: topic.to_owned(),
            clock: rate_clock(rate)?,
            steering: Vec::new(),
            lifting: 0.,
            stall: (0., 0),
            no_load: (0., 0),
        })
    }

    pub fn topic(&self) -> &str {
        &self.topic
    }

    pub fn receive(&mut self, bytes: &[u8]) -> Result<(), HandlerError> {
        let m: Decoded = Schema::standard().decode(VIPER_DC_MOTOR_CONTROL, bytes)?;
        let bad = HandlerError::InvalidSample;
        let count = m
            .count("driver_commands.steering_list")
            .ok_or(bad.clone())?;
        let mut steering = Vec::with_capacity(count);
        for i in 0..count {
            let cmd = m
                .message("driver_commands.steering_list", i)
                .ok_or(bad.clone())?;
            let wheel = cmd.u64("wheel_id").ok_or(bad.clone())?;
            steering.push((cmd.f64("angle").ok_or(bad.clone())?, wheel as u8));
        }
        let wheel = |p: &str| m.u64(p).ok_or(HandlerError::InvalidSample).map(|v| v as u8);
        let value = |p: &str| m.f64(p).ok_or(HandlerError::InvalidSample);
        let (lifting, stall, no_load) = (
            value("driver_commands.lifting")?,
            (
                value("stall_torque.torque")?,
                wheel("stall_torque.wheel_id")?,
            ),
            (
                value("no_load_speed.speed")?,
                wheel("no_load_speed.wheel_id")?,
            ),
        );
        self.steering = steering;
        (self.lifting, self.stall, self.no_load) = (lifting, stall, no_load);
        Ok(())
    }

    pub fn advance(&mut self, time: f64, dt: f64) -> Result<Option<ViperActions>, HandlerError> {
        if !tick(&mut self.clock, time, dt)? {
            return Ok(None);
        }
        let mut actions = ViperActions {
            lifting: self.lifting,
            ..ViperActions::default()
        };
        for &(angle, wheel) in &self.steering {
            actions
                .steering
                .push((angle, (wheel != VIPER_WHEEL_UNDEFINED).then_some(wheel)));
        }
        // An id outside 0..=3 that is not "all wheels" matches no wheel.
        for id in 0..4u8 {
            if self.stall.1 == VIPER_WHEEL_UNDEFINED || self.stall.1 == id {
                actions.stall_torque.push((self.stall.0, id));
            }
            if self.no_load.1 == VIPER_WHEEL_UNDEFINED || self.no_load.1 == id {
                actions.no_load_speed.push((self.no_load.0, id));
            }
        }
        Ok(Some(actions))
    }
}

/// The message that a Viper controller publishes (for a test or a remote controller).
pub fn viper_message(
    steering: &[(f64, u8)],
    lifting: f64,
    stall: (f64, u8),
    no_load: (f64, u8),
) -> Result<Vec<u8>, FieldError> {
    let mut m = MessageBuilder::new(&Schema::standard(), VIPER_DC_MOTOR_CONTROL)?;
    for &(angle, wheel) in steering {
        let item = m.append("driver_commands.steering_list")?;
        item.set_f64("angle", angle)?;
        item.set_u64("wheel_id", wheel.into())?;
    }
    m.set_f64("driver_commands.lifting", lifting)?;
    m.set_f64("stall_torque.torque", stall.0)?;
    m.set_u64("stall_torque.wheel_id", stall.1.into())?;
    m.set_f64("no_load_speed.speed", no_load.0)?;
    m.set_u64("no_load_speed.wheel_id", no_load.1.into())?;
    m.encode()
}

// ChROSHandler::GetUpdateRate and GetTickCount of every handler.
macro_rules! rate_clock_handler {
    ($($handler:ty),*) => {$(
        impl RosHandler for $handler {
            fn update_rate(&self) -> f64 {
                self.clock.rate
            }
            fn tick_count(&self) -> u64 {
                self.clock.ticks
            }
            fn initialize(&self) -> Result<Vec<Endpoint>, HandlerError> {
                Self::initialize(self)
            }
        }
    )*};
}
rate_clock_handler!(
    ClockHandler,
    BodyHandler,
    TfHandler,
    SensorHandler,
    GpsHandler,
    CameraHandler,
    LidarHandler
);

impl RosHandler for RobotModelHandler {
    fn initialize(&self) -> Result<Vec<Endpoint>, HandlerError> {
        Self::initialize(self)
    }
    fn update_rate(&self) -> f64 {
        0.
    }
    fn tick_count(&self) -> u64 {
        self.ticks
    }
}

impl RosHandler for DriverInputsHandler {
    fn initialize(&self) -> Result<Vec<Endpoint>, HandlerError> {
        Self::initialize(self)
    }
    fn update_rate(&self) -> f64 {
        self.clock.rate
    }
    fn tick_count(&self) -> u64 {
        self.clock.ticks
    }
    fn subscription(&self) -> Option<&str> {
        Some(self.topic())
    }
    fn receive(&mut self, bytes: &[u8]) -> Result<(), HandlerError> {
        DriverInputsHandler::receive(self, bytes)
    }
}

impl RosHandler for ViperHandler {
    fn initialize(&self) -> Result<Vec<Endpoint>, HandlerError> {
        Self::initialize(self)
    }
    fn update_rate(&self) -> f64 {
        self.clock.rate
    }
    fn tick_count(&self) -> u64 {
        self.clock.ticks
    }
    fn subscription(&self) -> Option<&str> {
        Some(self.topic())
    }
    fn receive(&mut self, bytes: &[u8]) -> Result<(), HandlerError> {
        ViperHandler::receive(self, bytes)
    }
}

//! In-memory import of the Chrono 11 slider-crank YAML profile.
//!
//! Supports a wrapper, a rigid multibody model, and the non-stiff SMC
//! Barzilai-Borwein solver file. No filesystem access, visualization,
//! output scheduling or wall-clock pacing. Bodies use aligned COM frames,
//! principal inertias and optional centered box or sphere collision shapes.
//! The speed command is sampled at the beginning of each fixed step.
//! The Rust time stepper uses its existing explicit spring forces.
pub mod cable;
pub mod description;
mod syntax;
pub mod utils;
pub mod vehicle;
pub use syntax::YamlError;

use crate::drive::Drive;
use crate::function_operator::Operator;
use crate::functions::Interpolator;
use crate::geometry::Cuboid;
use crate::joints::{Joint, Solver};
use crate::math::Vec3;
use crate::physics::{Body, Spring, System};
use crate::vehicle_json::Object;
use std::collections::{BTreeMap, BTreeSet};

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Prismatic,
    Spherical,
    Universal,
    RotationSpeed,
}

/// Initial joint geometry in the world frame.
#[derive(Clone, Debug)]
pub struct Link {
    pub name: String,
    pub kind: Kind,
    pub first: usize,
    pub second: usize,
    pub location: Vec3,
    /// Universal axis 1, joint Z for the other kinds.
    pub axis: Vec3,
    /// Universal axis 2, zero otherwise.
    pub axis2: Vec3,
}

#[derive(Clone, Debug)]
pub struct Model {
    pub name: String,
    pub body_names: Vec<String>,
    pub joints: Vec<Link>,
    motor: Link,
    pub spring_name: String,
    pub spring: Spring,
    timestep: f64,
    end_time: f64,
    iterations: usize,
    data: Interpolator,
    repeat: Operator,
    system: System,
}

fn profile(wrapper: &Object, solver: &Object) -> Option<(f64, f64, usize)> {
    let sim = wrapper.object("simulation")?;
    let integrator = solver.object("integrator")?;
    let bb = solver.object("solver")?;
    let dt = integrator.number("time_step")?;
    let end = sim.number("end_time")?;
    let iterations = bb.number_or("max_iterations", 100.)?;
    if !wrapper.only_keys(&[
        "chrono-version",
        "type",
        "model",
        "solver",
        "simulation",
        "output",
        "visualization",
    ]) || wrapper.string("type")? != "MBS"
        || !sim.only_keys(&["end_time", "enforce_realtime"])
        || (sim.contains("enforce_realtime") && sim.boolean("enforce_realtime").is_none())
        || !solver.only_keys(&["chrono-version", "contact_method", "integrator", "solver"])
        || solver.string("contact_method")? != "SMC"
        || !integrator.only_keys(&["type", "time_step"])
        || integrator.string("type")? != "Euler_implicit_linearized"
        || !bb.only_keys(&[
            "type",
            "max_iterations",
            "overrelaxation_factor",
            "sharpness_factor",
        ])
        || bb.string("type")? != "Barzilai_Borwein"
        || bb.number_or("overrelaxation_factor", 1.)? != 1.
        || bb.number_or("sharpness_factor", 1.)? != 1.
        || !(1.0..=10000.).contains(&iterations)
        || iterations.fract() != 0.
        || dt <= 0.
        || end < dt
    {
        return None;
    }
    Some((dt, end, iterations as usize))
}

fn one<'a>(o: &'a Object, field: &str) -> Option<&'a Object> {
    let [item] = o.objects(field)? else {
        return None;
    };
    Some(item)
}

fn contact(body: &mut Body, c: &Object) -> Option<()> {
    let material = one(c, "materials")?;
    let shape = one(c, "shapes")?;
    if !c.only_keys(&["collision_family", "materials", "shapes"])
        || c.number("collision_family")? != 0.
        || !material.only_keys(&[
            "name",
            "coefficient_of_friction",
            "coefficient_of_restitution",
        ])
        || shape.string("material")? != material.string("name")?
        || shape.vector("location")? != Vec3::ZERO
    {
        return None;
    }
    // ChUtilsYAML reads single-precision ChContactMaterialData, whose
    // elastic modulus and restitution differ from plain SMC defaults.
    let friction = material.number("coefficient_of_friction")?;
    let restitution = material.number_or("coefficient_of_restitution", 0.01)?;
    if !crate::physics::valid_nsc_coefficient(friction)
        || !crate::physics::valid_nsc_coefficient(restitution)
        || restitution > 1.
    {
        return None;
    }
    body.material.friction = Some(friction as f32 as f64);
    body.material.restitution = Some(restitution as f32 as f64);
    body.hertz_material.young = 2e7;
    body.hertz_material.poisson = 0.3_f32 as f64;
    match shape.string("type")? {
        "SPHERE" if shape.only_keys(&["type", "material", "radius", "location"]) => {
            body.radius = shape.number("radius")?;
            if body.radius <= 0. {
                return None;
            }
        }
        "BOX"
            if shape.only_keys(&["type", "material", "dimensions", "location", "orientation"])
                && shape.vector("orientation")? == Vec3::ZERO =>
        {
            body.cuboid = Some(Cuboid::new(shape.vector("dimensions")?)?);
        }
        _ => return None,
    }
    Some(())
}

fn body(o: &Object) -> Option<Body> {
    body_with_com(o, false)
}

// Cable attachments use COM-relative arms, computed after the REF
// location is translated to the center of mass.
fn body_with_com(o: &Object, translate: bool) -> Option<Body> {
    let fixed = o.contains("fixed") && o.boolean("fixed")?;
    let mut p = o.vector("location")?;
    let mut body = if fixed {
        if !o.only_keys(&["name", "location", "fixed", "visualization"]) {
            return None;
        }
        let mut b = Body::new(1., p).ok()?;
        b.fixed = true;
        b
    } else {
        // Missing COM or products use the same centered principal frame.
        if o.contains("com") {
            let com = o.object("com")?;
            if !com.only_keys(&["location", "orientation"])
                || (com.contains("orientation") && com.vector("orientation")? != Vec3::ZERO)
            {
                return None;
            }
            if com.contains("location") {
                let offset = com.vector("location")?;
                if !translate && offset != Vec3::ZERO {
                    return None;
                }
                p += offset;
            }
        }
        let inertia = o.object("inertia")?;
        if !o.only_keys(&[
            "name",
            "location",
            "mass",
            "com",
            "inertia",
            "contact",
            "fixed",
            "visualization",
        ]) || !inertia.only_keys(&["moments", "products"])
            || (inertia.contains("products") && inertia.vector("products")? != Vec3::ZERO)
        {
            return None;
        }
        let mut b = Body::new(o.number("mass")?, p).ok()?;
        b.inertia = inertia.vector("moments")?;
        b
    };
    if o.contains("contact") {
        contact(&mut body, o.object("contact")?)?;
    }
    body.validate().ok()?;
    Some(body)
}

fn endpoints(o: &Object, ids: &BTreeMap<String, usize>) -> Option<(usize, usize)> {
    let a = *ids.get(o.string("body1")?)?;
    let b = *ids.get(o.string("body2")?)?;
    (a != b).then_some((a, b))
}

fn direction(axis: Vec3) -> Option<Vec3> {
    let length = axis.norm();
    length.is_normal().then(|| axis / length)
}

fn link(o: &Object, ids: &BTreeMap<String, usize>, motor: bool) -> Option<Link> {
    let (first, second) = endpoints(o, ids)?;
    let mut keys = vec!["name", "type", "body1", "body2", "location"];
    let (kind, axis, axis2) = match (o.string("type")?, motor) {
        ("PRISMATIC", false) => {
            keys.push("axis");
            (Kind::Prismatic, o.vector("axis")?, Vec3::ZERO)
        }
        ("SPHERICAL", false) => (Kind::Spherical, Vec3::Z, Vec3::ZERO),
        ("UNIVERSAL", false) => {
            keys.extend(["axis1", "axis2"]);
            // ChParserMbsYAML builds a right-handed frame. The second
            // direction supplies a plane, not necessarily a unit joint axis.
            let x = o.vector("axis1")?;
            let z = x.cross(o.vector("axis2")?);
            (Kind::Universal, x, direction(z.cross(x))?)
        }
        ("ROTATION", true)
            if o.string("spindle")? == "REVOLUTE" && o.string("actuation_type")? == "SPEED" =>
        {
            keys.extend(["axis", "spindle", "actuation_type", "actuation_function"]);
            (Kind::RotationSpeed, o.vector("axis")?, Vec3::ZERO)
        }
        _ => return None,
    };
    if !o.only_keys(&keys) {
        return None;
    }
    Some(Link {
        name: o.string("name")?.into(),
        kind,
        first,
        second,
        location: o.vector("location")?,
        axis: direction(axis)?,
        axis2,
    })
}

fn function(o: &Object) -> Option<(Interpolator, Operator)> {
    let r = o.object("repeat")?;
    let width = r.number("width")?;
    let points = o.numbers("data")?;
    if !o.only_keys(&["type", "data", "repeat"])
        || o.string("type")? != "DATA"
        || !r.only_keys(&["start", "width", "shift"])
        || width <= 0.
        || points.len() < 4
    {
        return None;
    }
    let data = Interpolator::new(
        points
            .as_chunks::<2>()
            .0
            .iter()
            .map(|&[x, y]| (x, y))
            .collect(),
        false,
    )?;
    Some((
        data,
        Operator::Repeat {
            start: r.number("start")?,
            width,
            shift: r.number("shift")?,
        },
    ))
}

impl Model {
    /// Resolve the model and solver from exact catalog basenames. The profile
    /// accepts 2–64 bodies, 1–64 joints, one speed motor and one linear TSDA.
    pub fn parse(scene: &str, catalog: &BTreeMap<&str, &str>) -> Option<Self> {
        let wrapper = syntax::parse(scene)?;
        let part = |key| {
            let name = wrapper.string(key)?;
            if name.contains('/') || !name.ends_with(".yaml") {
                return None;
            }
            syntax::parse(catalog.get(name)?)
        };
        let (timestep, end_time, iterations) = profile(&wrapper, &part("solver")?)?;
        let file = part("model")?;
        let model = file.object("model")?;
        if !file.only_keys(&["chrono-version", "model"])
            || !model.only_keys(&[
                "name",
                "angle_degrees",
                "data_path",
                "bodies",
                "joints",
                "motors",
                "tsdas",
            ])
            || !model.boolean("angle_degrees")?
            || !(2..=64).contains(&model.objects("bodies")?.len())
            || !(1..=64).contains(&model.objects("joints")?.len())
        {
            return None;
        }
        if model.contains("data_path") {
            let path = model.object("data_path")?;
            if !path.only_keys(&["type", "root"])
                || !matches!(path.string("type")?, "RELATIVE" | "ABSOLUTE")
                || (path.contains("root") && path.string("root").is_none())
            {
                return None;
            }
        }
        let mut system = System::new(Vec3::new(0., 0., -9.8));
        system.joint_solver = Solver::BarzilaiBorwein;
        if !system.set_smc(Some(Default::default())) {
            return None;
        }
        let mut ids = BTreeMap::new();
        let mut body_names = Vec::new();
        for b in model.objects("bodies")? {
            let name = b.string("name")?;
            if ids
                .insert(name.to_owned(), system.add_body(body(b)?))
                .is_some()
            {
                return None;
            }
            body_names.push(name.into());
        }
        let mut joints = Vec::new();
        let mut names = BTreeSet::new();
        for o in model.objects("joints")? {
            let j = link(o, &ids, false)?;
            if !names.insert(j.name.clone()) {
                return None;
            }
            let (a, b, p, axis, bodies) = (j.first, j.second, j.location, j.axis, system.bodies());
            let joint = match j.kind {
                Kind::Prismatic => Joint::prismatic(a, b, p, axis, bodies),
                Kind::Spherical => Joint::spherical(a, b, p, bodies),
                Kind::Universal => Joint::universal(a, b, p, axis, j.axis2, bodies),
                Kind::RotationSpeed => None,
            }?;
            system.joints.push(joint);
            joints.push(j);
        }
        let m = one(model, "motors")?;
        let motor = link(m, &ids, true)?;
        let (data, repeat) = function(m.object("actuation_function")?)?;
        if !names.insert(motor.name.clone()) {
            return None;
        }
        let (a, b, p, axis) = (motor.second, motor.first, motor.location, motor.axis);
        // Chrono specifies the speed of body 1 relative to body 2.
        let hinge = Joint::revolute(a, b, p, axis, system.bodies())?;
        let drive = Drive::rotation(a, b, axis, 0., None, system.bodies())?;
        system.joints.extend([hinge, Joint::Drive(drive)]);
        let s = one(model, "tsdas")?;
        let spring_name = s.string("name")?.to_owned();
        if !names.insert(spring_name.clone())
            || s.string("type")? != "TSDA"
            || !s.only_keys(&[
                "name",
                "type",
                "body1",
                "body2",
                "point1",
                "point2",
                "spring_coefficient",
                "damping_coefficient",
                "free_length",
                "visualization",
            ])
        {
            return None;
        }
        let (a, b) = endpoints(s, &ids)?;
        let spring = Spring {
            a,
            b,
            local_a: s.vector("point1")? - system.bodies()[a].position,
            local_b: s.vector("point2")? - system.bodies()[b].position,
            stiffness: s.number("spring_coefficient")?,
            damping: s.number("damping_coefficient")?,
            rest_length: s.number("free_length")?,
        };
        system.add_link(spring.clone()).ok()?;
        system.spring_state(0)?;
        Some(Self {
            name: model.string("name")?.into(),
            body_names,
            joints,
            motor,
            spring_name,
            spring,
            timestep,
            end_time,
            iterations,
            data,
            repeat,
            system,
        })
    }

    pub fn system(&self) -> &System {
        &self.system
    }
    pub fn timestep(&self) -> f64 {
        self.timestep
    }
    pub fn end_time(&self) -> f64 {
        self.end_time
    }
    pub fn max_iterations(&self) -> usize {
        self.iterations
    }
    /// Interpolated speed command in radians per second, including repetition.
    pub fn speed(&self, time: f64) -> Option<f64> {
        let value = self.repeat.value(time, &|x| self.data.sample(x)[0], None);
        value.is_finite().then_some(value)
    }
    pub fn motor(&self) -> &Link {
        &self.motor
    }
    /// Actual angular velocity of the first body relative to the second.
    pub fn motor_speed(&self) -> f64 {
        let bodies = self.system.bodies();
        let first = &bodies[self.motor.first];
        let second = &bodies[self.motor.second];
        (first.angular_velocity - second.angular_velocity)
            .dot(second.orientation.rotate(self.motor.axis))
    }
    /// Torque on the first body in N·m, zero before the first step.
    pub fn motor_torque(&self) -> f64 {
        self.system
            .drive_reaction(self.system.joints.len() - 1)
            .unwrap_or_default()
    }

    /// Advance exactly one configured step. A failed command or constraint
    /// solve preserves time, reactions, command and body motion.
    pub fn step(&mut self) -> Option<()> {
        let t = self.system.time();
        if t >= self.end_time {
            return None;
        }
        let target = self.speed(t)?;
        // Validate the outgoing TSDA state before exposing the new time.
        // Finite input values can still overflow the next force evaluation.
        let mut trial = self.system.clone();
        let Joint::Drive(drive) = trial.joints.last_mut()? else {
            return None;
        };
        if !drive.set_speed(target) {
            return None;
        }
        trial.step_bb(self.timestep, self.iterations).ok()?;
        trial.spring_state(0)?;
        self.system = trial;
        Some(())
    }
}

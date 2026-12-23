//! `FMU_ForceElementTire` (`src/chrono_vehicle/fmi/cosim/fmu2_force_element_tire`):
//! a TMeasy handling tire on a spindle whose state is an input, over a locally
//! flat terrain whose height, normal and friction are inputs. Each `doStep`
//! synchronizes the tire once and advances it in steps of `step_size`; the
//! wheel load is the tire force and moment at the wheel center (N, N m, world
//! axes) after the last step.
//!
//! The tire is the TMeasy tire of [`crate::wheel`] on a [`System`] that holds
//! only the spindle. Before each step the spindle is placed at the input state
//! and the system advances once, which updates the bristles. The motion of the
//! spindle is discarded, as the C++ unit never moves it.
use super::{
    driver::RESOURCES,
    units::{fixed_steps, Model},
    vehicle_units,
};
use crate::{
    fmi3::{Exporter, Value},
    math::{Quat, Vec3},
    physics::{Body, System},
    wheel::{TMeasyTire, WheelSpec},
};

/// File name of the default tire, under [RESOURCES].
pub const TIRE_FILE: &str = "TMeasyTire.json";
/// Largest tire file text accepted, in bytes.
pub const MAX_TIRE_TEXT: usize = 1 << 20;
/// `ChTire::m_stepsize`: the interval over which `ChTMeasyTire::Advance`
/// integrates the bristles whatever step it is given (s).
const TIRE_STEP: f64 = 1e-3;

/// Co-simulation `FMU_ForceElementTire`.
///
/// Two behaviours of the compiled unit differ from its documentation, and
/// `compiled_quirks` selects them:
/// - `LocalTerrain` does not override `ChTerrain::GetPoint`, which returns
///   height 0 (ChTerrain.cpp:31), so the contact plane passes through z = 0
///   and `terrain_height` only decides whether the wheel center is below the
///   terrain. By default the plane passes through `terrain_height`.
/// - `ChTMeasyTire::Advance(h)` ignores `h` and integrates the bristles over
///   `ChTire::m_stepsize` (1 ms, never set by the unit). By default each step
///   integrates over its own length.
#[derive(Clone, Debug)]
pub struct ForceElementTire {
    resources: Vec<(String, String)>,
    pub tire_json: String,
    /// Largest step of the `doStep` loop (s).
    pub step_size: f64,
    pub out_path: String,
    /// Wheel center (m), rotation, velocity (m/s) and angular velocity in
    /// world axes (rad/s): `wheel_state`. Every input starts at 0, as in the
    /// variable table, so a step before the rotation and the terrain normal
    /// are set is refused.
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    /// Terrain height (m), unit normal and friction coefficient. The C++
    /// leaves the height and friction uninitialized; both start at 0 here, as
    /// in the variable table (TMeasy clamps the friction to at least 0.1).
    pub terrain_height: f64,
    pub terrain_normal: Vec3,
    pub terrain_mu: f64,
    /// `wheel_load`: application point (m), force (N) and moment (N m).
    pub load: [Vec3; 3],
    pub query_point: Vec3,
    pub compiled_quirks: bool,
    tire: Option<(System, f64)>,
}

impl ForceElementTire {
    /// The constructor defaults. `resources` maps file names under
    /// [RESOURCES] to their text; at most 8 files of [MAX_TIRE_TEXT] bytes.
    pub fn new(resources: Vec<(String, String)>) -> Option<Self> {
        if resources.len() > 8
            || resources
                .iter()
                .any(|(n, t)| n.len() > 256 || t.len() > MAX_TIRE_TEXT)
        {
            return None;
        }
        Some(Self {
            resources,
            tire_json: format!("{RESOURCES}{TIRE_FILE}"),
            step_size: 1e-3,
            out_path: ".".into(),
            position: Vec3::ZERO,
            rotation: Quat::new(0., 0., 0., 0.),
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            terrain_height: 0.,
            terrain_normal: Vec3::ZERO,
            terrain_mu: 0.,
            load: [Vec3::ZERO; 3],
            query_point: Vec3::ZERO,
            compiled_quirks: false,
            tire: None,
        })
    }

    fn vectors(&self) -> [(&'static str, Vec3); 7] {
        [
            ("wheel_state.pos", self.position),
            ("wheel_state.lin_vel", self.velocity),
            ("wheel_state.ang_vel", self.angular_velocity),
            ("wheel_load.point", self.load[0]),
            ("wheel_load.force", self.load[1]),
            ("wheel_load.moment", self.load[2]),
            ("query_point", self.query_point),
        ]
    }

    /// Place the spindle at the input state and the road under it, as
    /// `SynchronizeTire` and `ChTire::DiscTerrainCollision1pt` do; the point
    /// of the road plane, `None` when the spindle state or the terrain is
    /// invalid.
    fn place(&self, world: &mut System, radius: f64) -> Option<Vec3> {
        let body = world.body_mut(0)?;
        body.position = self.position;
        body.orientation = self.rotation;
        body.velocity = self.velocity;
        body.angular_velocity = self.angular_velocity;
        // The terrain is queried below the lowest point of the disc; a wheel
        // center at or below the terrain height has no contact.
        let axle = self.rotation.rotate(Vec3::Y);
        let forward = axle.cross(Vec3::Z).normalized();
        let bottom = self.position + radius * axle.cross(forward);
        let height = if self.compiled_quirks {
            0.
        } else {
            self.terrain_height
        };
        let normal = self.terrain_normal;
        let length = normal.norm();
        if length.is_nan() || length <= 0. {
            return None;
        }
        let point = if self.position.z <= self.terrain_height {
            // A plane four radii away along its normal leaves the disc clear.
            self.position - 4. * radius * normal.normalized()
        } else {
            Vec3::new(bottom.x, bottom.y, height)
        };
        // The road rounds the friction to a float, as the C++ terrain does.
        (point.is_finite() && world.set_wheel_road(0, point, normal, self.terrain_mu))
            .then_some(point)
    }

    /// The contact point of `DiscTerrainCollision1pt`: it projects the wheel
    /// center on the plane, then queries the terrain at that point again. The
    /// road returns the height of the tilted plane there, while `GetPoint` of
    /// the local terrain returns the height of the patch, `terrain_height`
    /// (0 in the compiled unit, which `plane` then passes through); the
    /// vertical shift moves the lever arm of the moment.
    fn point_shift(&self, plane: Vec3) -> Vec3 {
        let dn = self.rotation.rotate(Vec3::Y);
        let n = self.terrain_normal.normalized();
        let np = (n - n.dot(dn) * dn).normalized();
        let c = self.position;
        let p = c - (c - plane).dot(np) * np;
        let height = plane.z - (n.x * (p.x - plane.x) + n.y * (p.y - plane.y)) / n.z;
        Vec3::new(0., 0., plane.z - height)
    }
}

/// `component` of a vector variable `prefix.x|y|z`.
fn axis(name: &str, prefix: &str) -> Option<usize> {
    let rest = name.strip_prefix(prefix)?.strip_prefix('.')?;
    ["x", "y", "z"].iter().position(|c| *c == rest)
}

fn get_axis(v: Vec3, i: usize) -> f64 {
    [v.x, v.y, v.z][i]
}

fn set_axis(v: &mut Vec3, i: usize, x: f64) {
    match i {
        0 => v.x = x,
        1 => v.y = x,
        _ => v.z = x,
    }
}

const QUAT: [&str; 4] = ["e0", "e1", "e2", "e3"];

impl Model for ForceElementTire {
    fn table(&self) -> Result<Exporter, String> {
        vehicle_units::force_element_tire()
    }

    fn get(&self, name: &str) -> Option<Value> {
        let r = |x: f64| Some(Value::Real(x));
        match name {
            "tire_JSON" => Some(Value::Text(self.tire_json.clone())),
            "out_path" => Some(Value::Text(self.out_path.clone())),
            "step_size" => r(self.step_size),
            "terrain_height" => r(self.terrain_height),
            "terrain_mu" => r(self.terrain_mu),
            _ => {
                if let Some(i) = axis(name, "terrain_normal") {
                    return r(get_axis(self.terrain_normal, i));
                }
                if let Some(c) = name.strip_prefix("wheel_state.rot.") {
                    let q = self.rotation;
                    let i = QUAT.iter().position(|k| *k == c)?;
                    return r([q.w, q.x, q.y, q.z][i]);
                }
                self.vectors()
                    .iter()
                    .find_map(|(p, v)| axis(name, p).map(|i| get_axis(*v, i)))
                    .and_then(r)
            }
        }
    }

    fn set(&mut self, name: &str, value: Value) -> Option<()> {
        match (name, value) {
            ("tire_JSON", Value::Text(t)) if t.len() <= 4096 => self.tire_json = t,
            ("out_path", Value::Text(t)) if t.len() <= 4096 => self.out_path = t,
            (name, Value::Real(x)) if x.is_finite() => match name {
                "step_size" if x > 0. => self.step_size = x,
                "terrain_height" => self.terrain_height = x,
                "terrain_mu" => self.terrain_mu = x,
                _ => {
                    if let Some(c) = name.strip_prefix("wheel_state.rot.") {
                        let q = &mut self.rotation;
                        match QUAT.iter().position(|k| *k == c)? {
                            0 => q.w = x,
                            1 => q.x = x,
                            2 => q.y = x,
                            _ => q.z = x,
                        }
                        return Some(());
                    }
                    let slot = if let Some(i) = axis(name, "terrain_normal") {
                        (&mut self.terrain_normal, i)
                    } else if let Some(i) = axis(name, "wheel_state.pos") {
                        (&mut self.position, i)
                    } else if let Some(i) = axis(name, "wheel_state.lin_vel") {
                        (&mut self.velocity, i)
                    } else {
                        (
                            &mut self.angular_velocity,
                            axis(name, "wheel_state.ang_vel")?,
                        )
                    };
                    set_axis(slot.0, slot.1, x);
                }
            },
            _ => return None,
        }
        Some(())
    }

    /// `CreateTire`: read the tire file (a TMeasy tire; the other handling
    /// tires of `ReadTireJSON` are refused) and mount it on a spindle.
    fn initialize(&mut self) -> Option<()> {
        let name = self
            .tire_json
            .strip_prefix(RESOURCES)
            .unwrap_or(&self.tire_json);
        let (_, text) = self.resources.iter().find(|(n, _)| n == name)?;
        let tire = TMeasyTire::from_json(text)?;
        let mut world = System::new(Vec3::ZERO);
        let spindle = world.add_body(Body::new(1., Vec3::ZERO).ok()?);
        // ChWheel of the unit: no mass, radius and width 1 (unused by TMeasy).
        let rim = WheelSpec {
            mass: 1e-12,
            inertia: Vec3::new(1e-12, 1e-12, 1e-12),
            radius: 1.,
            width: 1.,
        };
        world.add_tmeasy_wheel(spindle, rim, 0., tire)?;
        self.tire = Some((world, tire.radius));
        Some(())
    }

    fn synchronize(&mut self, _time: f64) {}

    /// `CalculateTireOutputs`. The load was found by the last step; only the
    /// query point is set here.
    fn outputs(&mut self) {
        self.query_point = self.position;
    }

    fn advance(&mut self, time: &mut f64, current: f64, interval: f64) -> Option<()> {
        let (mut world, radius) = self.tire.clone()?;
        let mut load = self.load;
        let quirks = self.compiled_quirks;
        fixed_steps(time, current, interval, self.step_size, |_, h| {
            let plane = self.place(&mut world, radius)?;
            // ChTMeasyTire::Advance: the force of the bristles before the update.
            let s = world.wheel_state(0)?;
            load = if s.depth > 0. {
                let shift = self.point_shift(plane);
                [s.position, s.force, s.moment + shift.cross(s.force)]
            } else {
                [Vec3::ZERO; 3]
            };
            world
                .step(if quirks { TIRE_STEP } else { h })
                .ok()
                .map(|_| ())
        })?;
        self.load = load;
        self.tire = Some((world, radius));
        Some(())
    }
}

//! Helpers that the replays of reference tables share: the CSV reader, the largest-error table, and summaries of rigid
//! bodies and joints.
use chrono_rs::{
    joints::{Joint, Rotation},
    math::{Quat, Vec3},
    physics::{Body, System},
};

pub fn rotation_error(a: Quat, b: Quat) -> f64 {
    2. * (a * b.conjugate()).vector().norm()
}

pub fn world_point(body: &Body, local: Vec3) -> Vec3 {
    body.position + body.orientation.rotate(local)
}

/// Joint code, anchor, optional axis, second anchor and length of a distance rod.
pub type Summary = (u8, Vec3, Option<Vec3>, Option<(Vec3, f64)>);

pub fn joints(world: &System) -> Vec<Summary> {
    let bodies = world.bodies();
    let mut out = Vec::new();
    for joint in &world.joints {
        let entry = match *joint {
            Joint::Anchored {
                a,
                local_a,
                rotation,
                ..
            } => {
                let body = &bodies[a];
                let dir = |v: Vec3| body.orientation.rotate(v);
                let (code, axis) = match rotation {
                    Rotation::Free => (1, None),
                    Rotation::Hinge { axis_a, .. } => (0, Some(dir(axis_a))),
                    Rotation::LockRevolute { marker_a, .. } => {
                        (0, Some(dir(marker_a.rotate(Vec3::Z))))
                    }
                    Rotation::Universal { .. } => (2, None),
                    Rotation::Locked(_) => (7, None),
                };
                (code, world_point(body, local_a), axis, None)
            }
            Joint::Distance { a, b, length, .. } => (
                3,
                bodies[a].position,
                None,
                Some((bodies[b].position, length)),
            ),
            Joint::DistanceAt {
                a,
                b,
                local_a,
                local_b,
                length,
                ..
            } => (
                3,
                world_point(&bodies[a], local_a),
                None,
                Some((world_point(&bodies[b], local_b), length)),
            ),
            Joint::Prismatic {
                a, local_a, axis_a, ..
            }
            | Joint::LimitedPrismatic {
                a, local_a, axis_a, ..
            } => (
                5,
                world_point(&bodies[a], local_a),
                Some(bodies[a].orientation.rotate(axis_a)),
                None,
            ),
            Joint::Slide {
                a,
                local_a,
                axis_a,
                axis_b,
                plane,
                ..
            } => (
                match (plane, axis_b.is_some()) {
                    (true, true) => 6,
                    (false, true) => 4,
                    (true, false) => 10,
                    (false, false) => 11,
                },
                world_point(&bodies[a], local_a),
                Some(bodies[a].orientation.rotate(axis_a)),
                None,
            ),
            Joint::RevolutePrismatic {
                a,
                local_a,
                hinge_a,
                ..
            } => (
                8,
                world_point(&bodies[a], local_a),
                Some(bodies[a].orientation.rotate(hinge_a)),
                None,
            ),
            Joint::RevoluteSpherical {
                a,
                b,
                local_a,
                local_b,
                axis_a,
                length,
            } => (
                12,
                world_point(&bodies[a], local_a),
                Some(bodies[a].orientation.rotate(axis_a)),
                Some((world_point(&bodies[b], local_b), length)),
            ),
            _ => continue,
        };
        out.push(entry);
    }
    out
}

pub fn rows(csv: &str) -> Vec<Vec<f64>> {
    csv.lines()
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// Largest error per compared quantity. AXLE_REPLAY_REPORT=1 records instead of asserting.
pub struct Worst {
    pub entries: Vec<(&'static str, f64, f64, String)>,
    pub context: String,
    pub strict: bool,
}

impl Default for Worst {
    fn default() -> Self {
        Self {
            entries: Vec::new(),
            context: String::new(),
            strict: std::env::var_os("AXLE_REPLAY_REPORT").is_none(),
        }
    }
}

impl Worst {
    pub fn check(&mut self, name: &'static str, error: f64, tolerance: f64) {
        assert!(
            !self.strict || error <= tolerance,
            "{}: {name}: error {error:e} above {tolerance:e}",
            self.context
        );
        if !self.strict && matches!(name, "spindle position" | "spring force") {
            eprintln!("    {} {name} {error:e}", self.context);
        }
        let context = &self.context;
        match self.entries.iter_mut().find(|e| e.0 == name) {
            Some(e) if error > e.1 => (e.1, e.3) = (error, context.clone()),
            Some(_) => {}
            None => self.entries.push((name, error, tolerance, context.clone())),
        }
    }
}

impl Worst {
    pub fn print(&mut self, family: &str) {
        eprintln!("{family} largest errors:");
        for (name, error, tolerance, context) in self.entries.drain(..) {
            eprintln!("  {name}: {error:e} (tolerance {tolerance:e}) at {context}");
        }
    }
}

/// Pose of the fixed, tilted chassis of the axle and steering references.
pub fn pose() -> (Vec3, Quat) {
    (
        Vec3::new(0.7, -0.4, 0.3),
        Quat::from_axis_angle(Vec3::Z, 0.4)
            * Quat::from_axis_angle(Vec3::Y, -0.05)
            * Quat::from_axis_angle(Vec3::X, 0.05),
    )
}

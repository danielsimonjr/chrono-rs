//! ChForce::UpdateState and GetBodyForceTorque for attached non-contact loads, computed by
//! [crate::physics::ForceSetup], the implementation the forces of a [crate::physics::System] use.
use super::{
    body::save_vector, check_item, fields, functions::Functions, vector, Body, Object, Vec3,
};
use crate::{
    math::Wrench,
    physics::{AlignmentFrame, ForceSetup, ForceType, ReferenceFrame},
};

// C++ ArchiveIn order determines the first occurrence of class versions and
// shared function definitions. Lexical JSON member order is different.
pub(super) const LAWS: [&str; 7] = ["move_x", "move_y", "move_z", "f_x", "f_y", "f_z", "f_time"];
const CACHE: [&str; 4] = ["app_point_rel", "app_point_abs", "vreldir", "vdir"];

#[derive(Clone, Debug)]
struct Force {
    body: usize,
    setup: ForceSetup,
}

#[derive(Clone, Debug, Default)]
pub(super) struct Loads {
    items: Vec<Force>,
    pub(super) linear_springs: Vec<super::tsda::LinearSpring>,
    pub(super) springs: Vec<super::spring::Spring>,
    functions: Vec<u32>,
}

#[derive(Clone, Debug, Default)]
pub(super) struct Applied {
    pub(super) load: Wrench,
    caches: Vec<[Vec3; 4]>,
}

fn agrees(a: Vec3, b: Vec3) -> bool {
    b.norm().is_finite() && (a - b).norm() <= 1e-12 * b.norm().max(1.)
}

impl Applied {
    pub(super) fn validate(&self, record: &Object, time: f64, weight: Vec3) -> Option<()> {
        let forces = record.objects("forces")?;
        if self.caches.len() != forces.len() {
            return None;
        }
        for (o, cache) in forces.iter().zip(&self.caches) {
            for (name, &expected) in CACHE.into_iter().zip(cache) {
                let value = vector(o.object(name)?)?;
                // Initial, unstepped records may predate ChForce::Update.
                if time > 0. && !agrees(value, expected) {
                    return None;
                }
            }
        }
        let force = vector(record.object("Xforce")?)?;
        let torque = vector(record.object("Xtorque")?)?;
        if time == 0. {
            return (force == Vec3::ZERO && torque == Vec3::ZERO).then_some(());
        }
        // Xforce includes weight. Xtorque is about the COM in body axes.
        (agrees(force, weight + self.load.force) && agrees(torque, self.load.torque)).then_some(())
    }

    pub(super) fn save(&self, record: &mut Object, time: f64, weight: Vec3) -> Option<()> {
        let forces = record.objects_mut("forces")?;
        if forces.len() != self.caches.len() {
            return None;
        }
        for (force, cache) in forces.iter_mut().zip(&self.caches) {
            force.set_number("ChTime", time)?;
            for (key, &value) in CACHE.into_iter().zip(cache) {
                save_vector(force.object_mut(key)?, value)?;
            }
        }
        save_vector(record.object_mut("Xforce")?, weight + self.load.force)?;
        save_vector(record.object_mut("Xtorque")?, self.load.torque)
    }
}

impl Loads {
    pub(super) fn read_body(
        &mut self,
        body: usize,
        record: &Object,
        time: f64,
        functions: &mut Functions,
    ) -> Option<()> {
        for force in record.objects("forces")? {
            check_item(force, time)?;
            if force.string("_type")? != "ChForce"
                || !fields(
                    force,
                    &[
                        "_type",
                        "_object_ID",
                        "m_name",
                        "m_tag",
                        "ChTime",
                        "visual_model",
                        "cameras",
                        "force_type",
                        "reference_frame_type",
                        "alignment_frame_type",
                        "app_point_rel",
                        "app_point_abs",
                        "move_x",
                        "move_y",
                        "move_z",
                        "restpos",
                        "f_x",
                        "f_y",
                        "f_z",
                        "force_magnitude",
                        "f_time",
                        "vreldir",
                        "vdir",
                    ],
                )
            {
                return None;
            }
            let torque = match force.string("force_type")? {
                "TORQUE" => true,
                "FORCE" => false,
                _ => return None,
            };
            let world_point = match force.string("reference_frame_type")? {
                "WORLD" => true,
                "BODY" => false,
                _ => return None,
            };
            let world_dir = match force.string("alignment_frame_type")? {
                "WORLD_DIR" => true,
                "BODY_DIR" => false,
                _ => return None,
            };
            let direction = vector(force.object(if world_dir { "vdir" } else { "vreldir" })?)?;
            if (direction.norm() - 1.).abs() > 1e-12 {
                return None;
            }
            for key in LAWS {
                self.functions.push(functions.read(force.object(key)?)?);
            }
            self.items.push(Force {
                body,
                setup: ForceSetup {
                    mode: if torque {
                        ForceType::Torque
                    } else {
                        ForceType::Force
                    },
                    frame: if world_point {
                        ReferenceFrame::World
                    } else {
                        ReferenceFrame::Body
                    },
                    align: if world_dir {
                        AlignmentFrame::WorldDir
                    } else {
                        AlignmentFrame::BodyDir
                    },
                    rest: vector(force.object("restpos")?)?,
                    direction,
                    magnitude: force.number("force_magnitude")?,
                },
            });
        }
        Some(())
    }

    pub(super) fn is_empty(&self) -> bool {
        self.items.is_empty() && self.springs.is_empty() && self.linear_springs.is_empty()
    }

    pub(super) fn evaluate(
        &self,
        bodies: &[Body],
        functions: &Functions,
        time: f64,
    ) -> Option<Vec<Applied>> {
        let mut states = vec![Applied::default(); bodies.len()];
        let samples = functions.commands(&self.functions, time)?;
        for (f, &laws) in self.items.iter().zip(samples.as_chunks::<7>().0) {
            let b = bodies.get(f.body)?;
            let s = f.setup.evaluate(b.position, b.orientation, laws)?;
            let state = &mut states[f.body];
            state.load.force += s.body_force;
            state.load.torque += s.body_torque;
            if !state.load.force.is_finite() || !state.load.torque.is_finite() {
                return None;
            }
            state
                .caches
                .push([s.point_rel, s.point_abs, s.dir_rel, s.dir_abs]);
        }
        Some(states)
    }
}

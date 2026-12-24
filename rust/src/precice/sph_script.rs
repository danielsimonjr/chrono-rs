//! The scripted fluid of `src/tests/rust/precice-sph-mock.hpp`: it records
//! what the adapter hands it and answers with loads that follow from the
//! last loaded states.
use super::partner::record;
use super::sph::{BodyMarkers, BodyMotion, CableMesh, NodeMotion, SphFluid};
use super::{Error, Trace};
use crate::bce::CablePattern;
use crate::math::{Frame, Vec3};
use crate::sph::problem::Shape;

/// An [SphFluid] without a fluid. The rows of its trace are 60 a body
/// (frame, embedded check, then 0 and the numbers of spheres, boxes and
/// cylinders, or 1 and the points), 61 a cable mesh (1 for a star pattern,
/// center removed, embedded check, node count, nodes, segments), 62 the
/// loaded states, 63 a step (start time, step, gravity), 64 the node
/// directions (1 for averaged) and 65 the start.
///
/// After a step, body i has the force 100 (i + 1) (1, 2, 3) + 10 x + 2 v + a
/// and the torque 5 w + 3 alpha + 7 (e1, e2, e3) + i (1, 1, 1), and node j
/// of mesh m the force 3 x + 2 v + a + (m, j, time).
#[derive(Clone, Debug)]
pub struct ScriptedFluid {
    trace: Trace,
    gravity: Vec3,
    time: f64,
    bodies: Vec<BodyMotion>,
    nodes: Vec<NodeMotion>,
    /// The states at the last step.
    stepped: Option<(Vec<BodyMotion>, Vec<NodeMotion>)>,
}

impl ScriptedFluid {
    /// The fluid of the generator, under gravity (0, 0, -9.81) m/s².
    pub fn new(trace: Trace) -> Self {
        Self {
            trace,
            gravity: Vec3::new(0., 0., -9.81),
            time: 0.,
            bodies: Vec::new(),
            nodes: Vec::new(),
            stepped: None,
        }
    }
}

fn push(row: &mut Vec<f64>, v: Vec3) {
    row.extend([v.x, v.y, v.z]);
}

impl SphFluid for ScriptedFluid {
    fn add_body(&mut self, frame: Frame, markers: &BodyMarkers) -> Result<(), Error> {
        let mut row = vec![60.];
        push(&mut row, frame.position);
        let q = frame.rotation;
        row.extend([q.w, q.x, q.y, q.z, 1.]);
        match markers {
            BodyMarkers::Shapes(shapes) => {
                let count = |f: fn(&Shape) -> bool| shapes.iter().filter(|s| f(s)).count() as f64;
                row.extend([
                    0.,
                    count(|s| matches!(s, Shape::Sphere { .. })),
                    count(|s| matches!(s, Shape::Box { .. })),
                    count(|s| matches!(s, Shape::Cylinder { .. })),
                ]);
            }
            BodyMarkers::Points(points) => {
                row.push(1.);
                for p in points {
                    push(&mut row, *p);
                }
            }
        }
        record(&self.trace, row);
        Ok(())
    }

    fn add_mesh(&mut self, mesh: &CableMesh) -> Result<(), Error> {
        let flag = |b: bool| f64::from(u8::from(b));
        let mut row = vec![
            61.,
            flag(mesh.pattern == CablePattern::Star),
            flag(mesh.remove_center),
            flag(mesh.check_embedded),
            mesh.nodes.len() as f64,
        ];
        for p in &mesh.nodes {
            push(&mut row, *p);
        }
        row.extend(mesh.segments.iter().flatten().map(|&i| i as f64));
        record(&self.trace, row);
        Ok(())
    }

    fn use_node_directions(&mut self, average: bool) -> Result<(), Error> {
        record(&self.trace, vec![64., f64::from(u8::from(average))]);
        Ok(())
    }

    fn start(&mut self) -> Result<(), Error> {
        record(&self.trace, vec![65.]);
        Ok(())
    }

    fn time(&self) -> f64 {
        self.time
    }

    fn load_states(&mut self, bodies: &[BodyMotion], meshes: &[NodeMotion]) -> Result<(), Error> {
        let mut row = vec![62.];
        for b in bodies {
            push(&mut row, b.position);
            row.extend([b.rotation.w, b.rotation.x, b.rotation.y, b.rotation.z]);
            for v in [
                b.velocity,
                b.angular_velocity,
                b.acceleration,
                b.angular_acceleration,
            ] {
                push(&mut row, v);
            }
        }
        for m in meshes {
            for ((x, v), a) in m.positions.iter().zip(&m.velocities).zip(&m.accelerations) {
                for vector in [x, v, a] {
                    push(&mut row, *vector);
                }
            }
        }
        record(&self.trace, row);
        self.bodies = bodies.to_vec();
        self.nodes = meshes.to_vec();
        Ok(())
    }

    fn step(&mut self, dt: f64) -> Result<(), Error> {
        let mut row = vec![63., self.time, dt];
        push(&mut row, self.gravity);
        record(&self.trace, row);
        self.time += dt;
        self.stepped = Some((self.bodies.clone(), self.nodes.clone()));
        Ok(())
    }

    fn body_load(&self, body: usize) -> Option<(Vec3, Vec3)> {
        let b = self.stepped.as_ref()?.0.get(body)?;
        let i = body as f64;
        let force = Vec3::new(1., 2., 3.) * (100. * (i + 1.))
            + b.position * 10.
            + b.velocity * 2.
            + b.acceleration;
        let torque = b.angular_velocity * 5.
            + b.angular_acceleration * 3.
            + b.rotation.vector() * 7.
            + Vec3::new(i, i, i);
        Some((force, torque))
    }

    fn node_forces(&self, mesh: usize) -> Option<Vec<Vec3>> {
        let m = self.stepped.as_ref()?.1.get(mesh)?;
        let motion = m.positions.iter().zip(&m.velocities).zip(&m.accelerations);
        let forces = motion.enumerate().map(|(j, ((x, v), a))| {
            *x * 3. + *v * 2. + *a + Vec3::new(mesh as f64, j as f64, self.time)
        });
        Some(forces.collect())
    }

    fn gravity(&self) -> Vec3 {
        self.gravity
    }

    fn set_gravity(&mut self, gravity: Vec3) -> bool {
        self.gravity = gravity;
        true
    }
}

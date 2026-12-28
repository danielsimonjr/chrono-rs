//! Body and link records for the coupled ChLinkFieldFrame implicit step.
use super::field_heat::{budget, publish, settings, thermo_model, values};
use super::field_stress::{
    count, model, within_work, MAX_MODEL_NODES, MAX_MODEL_OUTPUT, MAX_MODEL_VALUES,
};
use crate::constrained_hht::ImplicitSettings;
use crate::field::frame_system::{Coupled, FrameBody, LinkedField};
use crate::field::model::euler_implicit;
use crate::math::{Coordsys, Frame, Quat, Vec3};

fn vector(data: &[f64]) -> Vec3 {
    Vec3::new(data[0], data[1], data[2])
}
fn rotation(data: &[f64]) -> Quat {
    Quat::new(data[0], data[1], data[2], data[3])
}
fn flag(n: f64) -> Option<bool> {
    Some(count(n, 1)? == 1)
}

fn records<'a>(input: &mut &'a [f64], width: usize) -> Option<&'a [f64]> {
    let (&n, rest) = input.split_first()?;
    let (data, tail) = rest.split_at_checked(width * count(n, MAX_MODEL_NODES)?)?;
    *input = tail;
    Some(data)
}

struct Run<'a> {
    bodies: &'a [f64],
    links: &'a [f64],
    steps: usize,
    dt: f64,
    settings: ImplicitSettings,
}

impl Run<'_> {
    fn run<M: Coupled>(&self, model: M, temperatures: impl Fn(&M) -> &[f64]) -> Option<Vec<f64>> {
        let n = model.mechanics().node_count();
        let heat = temperatures(&model).len();
        let bodies = self.bodies.as_chunks::<24>().0;
        let links = self.links.as_chunks::<10>().0;
        let width = 3 + 6 * n + heat + 13 * bodies.len() + 18 * links.len();
        let size = self.steps.checked_add(1)?.checked_mul(width)?;
        let vars = 3 * n + heat + 6 * bodies.len() + 3 * links.len();
        if size > MAX_MODEL_OUTPUT || !within_work(self.steps * self.settings.max_iterations, vars)
        {
            return None;
        }
        let mut system = LinkedField::new(model);
        for b in bodies {
            system
                .add_body(FrameBody {
                    pose: Frame {
                        position: vector(b),
                        rotation: rotation(&b[3..]),
                    },
                    velocity: vector(&b[7..]),
                    spin: vector(&b[10..]),
                    mass: b[13],
                    inertia: vector(&b[14..]),
                    fixed: flag(b[17])?,
                    force: vector(&b[18..]),
                    torque: vector(&b[21..]),
                })
                .ok()?;
        }
        for l in links {
            let local = flag(l[2])?.then(|| Coordsys::new(vector(&l[3..]), rotation(&l[6..])));
            system
                .attach(count(l[0], n)?, count(l[1], bodies.len())?, local)
                .ok()?;
        }
        let mut out = Vec::with_capacity(size);
        let xyz = |v: Vec3| [v.x, v.y, v.z];
        for i in 0..=self.steps {
            let (iterations, converged) = if i == 0 {
                (0, true)
            } else {
                let report = euler_implicit(&mut system, self.dt, self.settings).ok()?;
                (report.iterations, report.converged)
            };
            let m = system.model().mechanics();
            out.extend([m.time(), iterations as f64, f64::from(u8::from(converged))]);
            out.extend(m.positions().iter().copied().flat_map(xyz));
            out.extend(m.velocities().iter().copied().flat_map(xyz));
            out.extend_from_slice(temperatures(system.model()));
            for b in system.bodies() {
                let q = b.pose.rotation;
                out.extend(xyz(b.pose.position));
                out.extend([q.w, q.x, q.y, q.z]);
                out.extend(xyz(b.velocity));
                out.extend(xyz(b.spin));
            }
            let field = system.displacement().ok()?;
            for (id, l) in system.links().iter().enumerate() {
                let pose = system.bodies()[l.constrained_body()].pose;
                out.extend(xyz(l.attach_position()));
                out.extend(xyz(l.frame_node_abs(pose).ok()?.position));
                out.extend(l.constraint_violation(&field, pose).ok()?);
                out.extend(xyz(l.reaction_on_node()));
                out.extend(xyz(l.reaction_on_body()));
                out.extend(xyz(system.reaction_moment(id)?));
            }
        }
        out.iter().all(|x| x.is_finite()).then_some(out)
    }
}

/// Input: body count and 24 values each, then link count and 10 values each.
/// The mechanical model adds an order count and element/order pairs before
/// its usual mesh. The thermal model includes orders within its mesh.
/// Output per state: time, iterations, convergence, positions, velocities,
/// optional temperatures, 13 values per body and 18 per link. Zero on error.
#[no_mangle]
pub extern "C" fn field_linked_model(
    thermal: bool,
    steps: usize,
    dt: f64,
    max_iterations: usize,
    tolerance: f64,
    accept_terminated: bool,
    compiled_quirks: bool,
) -> usize {
    let run = || -> Option<Vec<f64>> {
        if !budget(steps, max_iterations) {
            return None;
        }
        let v = values(MAX_MODEL_VALUES)?;
        let mut data = &v[..];
        let op = Run {
            bodies: records(&mut data, 24)?,
            links: records(&mut data, 10)?,
            steps,
            dt,
            settings: settings(max_iterations, tolerance, accept_terminated),
        };
        if thermal {
            let (_, m) = thermo_model(data, steps * max_iterations, compiled_quirks)?;
            op.run(m, |m| m.heat().temperatures())
        } else {
            let orders = records(&mut data, 2)?;
            let mut m = model(data, compiled_quirks)?;
            for pair in orders.as_chunks::<2>().0 {
                m.set_quadrature_order(
                    count(pair[0], m.element_count())?,
                    Some(count(pair[1], MAX_MODEL_NODES)?),
                )
                .ok()?;
            }
            op.run(m, |_| &[])
        }
    };
    run().map_or(0, publish)
}

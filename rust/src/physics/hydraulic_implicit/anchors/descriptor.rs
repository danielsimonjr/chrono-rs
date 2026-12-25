//! Full velocity/ODE/multiplier descriptor for linearized hydraulic stepping.
//! Preserve structural zeros. Each body has three scalar mass entries and
//! a full rotational inertia block. Each actuator and incident Jacobian is
//! also structurally dense, even at rest or with an axis-aligned marker.
use super::super::{state, Mount};
use super::{direct, Anchors, Body, Joint, Rates, Rotation, Vec3};
use crate::linear::{solve_ordered_qr, ORDERED_QR_LIMIT};

type Entry = (usize, usize, f64);

pub(in crate::physics::hydraulic_implicit) struct Descriptor {
    active: Vec<Option<usize>>,
    body_dofs: usize,
    entries: Vec<Entry>,
    rhs: Vec<f64>,
    widths: Vec<usize>,
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn values(rate: Rates) -> [f64; 6] {
    let [a, b, c] = xyz(rate.linear);
    let [d, e, f] = xyz(rate.spin);
    [a, b, c, d, e, f]
}

impl Descriptor {
    pub(in crate::physics::hydraulic_implicit) fn new(
        bodies: &[Body],
        mounts: &[Mount],
        anchors: &Anchors,
    ) -> Option<Self> {
        let body_dofs = bodies.iter().filter(|b| !b.fixed).count() * 6;
        let size = body_dofs
            + anchors.rows.len()
            + mounts
                .iter()
                .map(|m| if m.actuator.throttle.is_some() { 4 } else { 3 })
                .sum::<usize>();
        if size > ORDERED_QR_LIMIT {
            return None;
        }
        let mut entries = Vec::new();
        let mut cursor = 0;
        let active = bodies
            .iter()
            .map(|b| {
                if b.fixed {
                    return None;
                }
                let base = cursor;
                for (i, value) in xyz(b.inertia).into_iter().enumerate() {
                    entries.push((base + i, base + i, b.mass));
                    for j in 0..3 {
                        entries.push((base + 3 + i, base + 3 + j, if i == j { value } else { 0. }));
                    }
                }
                cursor += 6;
                Some(base)
            })
            .collect();
        Some(Self {
            active,
            body_dofs,
            entries,
            rhs: vec![0.; body_dofs],
            widths: Vec::new(),
        })
    }

    pub(in crate::physics::hydraulic_implicit) fn circuit(
        &mut self,
        matrix: &[[f64; 5]; 4],
        width: usize,
    ) {
        let start = self.rhs.len();
        self.widths.push(width);
        for (i, row) in matrix[..width].iter().enumerate() {
            for (j, &value) in row[..width].iter().enumerate() {
                self.entries.push((start + i, start + j, value));
            }
            self.rhs.push(row[4]);
        }
    }

    pub(in crate::physics::hydraulic_implicit) fn solve(
        mut self,
        loads: &mut [Rates],
        mounts: &mut [Mount],
        joints: &[Joint],
        anchors: &mut Anchors,
        dt: f64,
        recovery: f64,
    ) -> Option<()> {
        for (&start, &load) in self.active.iter().zip(loads.iter()) {
            if let Some(start) = start {
                self.rhs[start..start + 6].copy_from_slice(&values(load));
            }
        }
        let base = self.rhs.len();
        let mut labels = Vec::new();
        // ChLinkRevolute measures marker B minus A and projects the
        // reference X (or Y) direction onto the tangent plane first.
        // Convert signs and tangent order from the shared anchor rows.
        for joint in joints {
            let at = labels.len();
            let hinge = matches!(
                direct(*joint),
                Joint::Anchored {
                    rotation: Rotation::Hinge { .. },
                    ..
                }
            );
            if anchors.marker_order {
                let n = if hinge || matches!(joint, Joint::Prismatic { .. }) {
                    5
                } else {
                    3
                };
                labels.extend((at..at + n).map(|i| (i, 1.)));
            } else if hinge {
                labels.extend([
                    (at, -1.),
                    (at + 1, -1.),
                    (at + 2, -1.),
                    (at + 4, -1.),
                    (at + 3, 1.),
                ]);
            } else {
                labels.extend([(at, 1.), (at + 1, 1.), (at + 2, 1.)]);
            }
        }
        for &(i, sign) in &labels {
            let row = &anchors.rows[i];
            let index = self.rhs.len();
            self.entries.push((index, index, 0.));
            for (body, jac) in row.bodies.into_iter().zip(row.jac) {
                if let Some(offset) = self.active[body] {
                    for (k, v) in values(jac).into_iter().enumerate() {
                        self.entries.push((offset + k, index, sign * v));
                        self.entries.push((index, offset + k, sign * v));
                    }
                }
            }
            let rhs = if anchors.marker_order {
                -row.gap * dt.recip()
            } else {
                -sign * row.gap / dt
            };
            self.rhs.push(rhs.clamp(-recovery, recovery));
        }
        let x = solve_ordered_qr(self.entries, &self.rhs).ok()?.x;
        for (&start, load) in self.active.iter().zip(loads) {
            *load = start.map_or_else(Rates::default, |k| Rates {
                linear: Vec3::new(x[k], x[k + 1], x[k + 2]),
                spin: Vec3::new(x[k + 3], x[k + 4], x[k + 5]),
            });
        }
        let mut cursor = self.body_dofs;
        for (mount, width) in mounts.iter_mut().zip(self.widths) {
            let mut y = [0.; 4];
            y[..width].copy_from_slice(&x[cursor..cursor + width]);
            mount.state = state(y);
            cursor += width;
        }
        for ((i, sign), &lambda) in labels.into_iter().zip(&x[base..]) {
            anchors.forces[i] = -sign * lambda / dt;
        }
        Some(())
    }
}

//! Center-of-mass events from ChParticleEventTrigger and ChParticleProcessEvent.
//! Supplying both positions lets the rectangle test use the entire segment
//! without a proximity cache or a speed-dependent search margin.

use crate::math::{Frame, Vec3};
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Trigger {
    /// Check the current center on every call. The box has full local side
    /// lengths and an open interior. Its faces count as outside.
    Box {
        frame: Frame,
        lengths: Vec3,
        outside: bool,
    },
    /// Count passages through a centered rectangle from local +Z to Z <= 0.
    /// Width follows local X and height follows local Y. Edges are excluded.
    Rectangle {
        frame: Frame,
        width: f64,
        height: f64,
    },
}

pub(super) fn local(frame: Frame, point: Vec3) -> Option<Vec3> {
    if !frame.rotation.is_finite() || frame.rotation.norm() < f64::MIN_POSITIVE {
        return None;
    }
    let p = Frame::new(frame.position, frame.rotation).inverse_transform_point(point);
    p.is_finite().then_some(p)
}

impl Trigger {
    /// Return None for invalid poses, dimensions or particle coordinates.
    pub fn matches(self, previous: Vec3, current: Vec3) -> Option<bool> {
        if !previous.is_finite() || !current.is_finite() {
            return None;
        }
        match self {
            Self::Box {
                frame,
                lengths,
                outside,
            } => {
                if !lengths.is_finite() || lengths.x <= 0. || lengths.y <= 0. || lengths.z <= 0. {
                    return None;
                }
                let p = local(frame, current)?;
                let half = lengths * 0.5;
                let inside = p.x.abs() < half.x && p.y.abs() < half.y && p.z.abs() < half.z;
                Some(inside != outside)
            }
            Self::Rectangle { .. } => Some(self.crossing(previous, current, None)?.is_some()),
        }
    }

    // The inner option distinguishes a valid miss from an invalid query.
    pub(super) fn crossing(
        self,
        previous: Vec3,
        current: Vec3,
        margin: Option<f64>,
    ) -> Option<Option<[f64; 2]>> {
        let Self::Rectangle {
            frame,
            width,
            height,
        } = self
        else {
            return None;
        };
        if !width.is_finite() || !height.is_finite() || width <= 0. || height <= 0. {
            return None;
        }
        let a = local(frame, previous)?;
        let b = local(frame, current)?;
        if margin.is_some_and(|m| !within_margin(a, [width, height], m)) {
            return Some(None);
        }
        Some(crossing_local(a, b, [width, height], margin))
    }
}

pub(super) fn within_margin(p: Vec3, [width, height]: [f64; 2], margin: f64) -> bool {
    p.z.abs() < margin && p.x.abs() < width * 0.5 + margin && p.y.abs() < height * 0.5 + margin
}

/// The processor already checked the upper end with the previous scan's margin.
pub(super) fn crossing_from_cached(
    a: Vec3,
    b: Vec3,
    size: [f64; 2],
    margin: f64,
) -> Option<[f64; 2]> {
    crossing_local(a, b, size, Some(margin))
}

fn crossing_local(a: Vec3, b: Vec3, size: [f64; 2], margin: Option<f64>) -> Option<[f64; 2]> {
    let [width, height] = size;
    if a.z <= 0. || b.z > 0. {
        return None;
    }
    if margin.is_some_and(|m| !within_margin(b, size, m)) {
        return None;
    }
    // Match Chrono's division order at the strict footprint edges.
    // Keep the scaled full-segment calculation for uncached detectors
    // and as a fallback if opposite heights overflow the denominator.
    let distance = a.z - b.z;
    let (ta, tb) = if margin.is_some() && distance.is_finite() {
        (-b.z / distance, a.z / distance)
    } else {
        let scale = a.z.max(-b.z);
        let za = a.z / scale;
        let zb = -b.z / scale;
        let sum = za + zb;
        (zb / sum, za / sum)
    };
    let x = a.x * ta + b.x * tb;
    let y = a.y * ta + b.y * tb;
    if x.abs() >= width * 0.5 || y.abs() >= height * 0.5 {
        return None;
    }
    Some([0.5 + x / width, 0.5 + y / height])
}

/// A running count and total mass of matched particles.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stats {
    pub count: u32,
    pub mass: f64,
}

impl Stats {
    /// Add one particle of positive mass in kg. Invalid mass or overflow
    /// leaves both counters unchanged.
    pub fn record(&mut self, mass: f64) -> Option<()> {
        let total = self.mass + mass;
        if !mass.is_finite() || mass <= 0. || self.mass < 0. || !total.is_finite() {
            return None;
        }
        self.count = self.count.checked_add(1)?;
        self.mass = total;
        Some(())
    }
}

/// Sparse histogram of flow through a rectangle. Local X selects the row
/// and local Y the column, increasing from the negative edges.
#[derive(Clone, Debug)]
pub struct MassDistribution {
    rows: usize,
    columns: usize,
    bins: BTreeMap<(usize, usize), Stats>,
}

impl Default for MassDistribution {
    /// Ten rows and ten columns, as in C++.
    fn default() -> Self {
        Self {
            rows: 10,
            columns: 10,
            bins: BTreeMap::new(),
        }
    }
}

impl MassDistribution {
    pub fn new(rows: usize, columns: usize) -> Option<Self> {
        (rows > 0 && columns > 0).then(|| Self {
            rows,
            columns,
            bins: BTreeMap::new(),
        })
    }

    /// Return the count and mass of a cell, or None for an invalid index.
    pub fn cell(&self, row: usize, column: usize) -> Option<Stats> {
        (row < self.rows && column < self.columns)
            .then(|| self.bins.get(&(row, column)).copied().unwrap_or_default())
    }

    /// Accumulate one crossing and return true, or false for a valid miss.
    /// A box trigger, invalid input or counter overflow returns None.
    pub fn record(
        &mut self,
        trigger: Trigger,
        previous: Vec3,
        current: Vec3,
        mass: f64,
    ) -> Option<bool> {
        if !mass.is_finite() || mass <= 0. {
            return None;
        }
        let Some(uv) = trigger.crossing(previous, current, None)? else {
            return Some(false);
        };
        self.add(uv, mass)?;
        Some(true)
    }

    /// Add a mass at the fractions `uv` of the rectangle.
    pub(super) fn add(&mut self, [u, v]: [f64; 2], mass: f64) -> Option<()> {
        let bin = |fraction: f64, size: usize| ((fraction * size as f64) as usize).min(size - 1);
        let key = (bin(u, self.rows), bin(v, self.columns));
        self.bins.entry(key).or_default().record(mass)
    }

    /// Rows and columns.
    pub fn shape(&self) -> [usize; 2] {
        [self.rows, self.columns]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    fn gate(frame: Frame) -> Trigger {
        Trigger::Rectangle {
            frame,
            width: 2.,
            height: 4.,
        }
    }

    #[test]
    fn box_repeats_while_inside_and_inverts_on_the_surface() {
        let frame = Frame::new(
            Vec3::Y,
            Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2),
        );
        for outside in [false, true] {
            let trigger = Trigger::Box {
                frame,
                lengths: Vec3::new(4., 2., 2.),
                outside,
            };
            let p = Vec3::Y * 2.5;
            assert_eq!(trigger.matches(p, p), Some(!outside));
            assert_eq!(trigger.matches(p, Vec3::X * 1.5), Some(outside));
            assert_eq!(trigger.matches(p, Vec3::Y + Vec3::Z), Some(outside));
        }
    }

    #[test]
    fn rectangle_counts_once_and_skips_edges_and_reverse_passages() {
        let r = gate(Frame::IDENTITY);
        assert_eq!(r.matches(Vec3::Z, Vec3::ZERO), Some(true));
        assert_eq!(r.matches(Vec3::ZERO, -Vec3::Z), Some(false));
        assert_eq!(r.matches(-Vec3::Z, Vec3::Z), Some(false));
        assert_eq!(r.matches(Vec3::X + Vec3::Z, Vec3::X - Vec3::Z), Some(false));
        assert_eq!(
            r.matches(Vec3::Z * f64::MAX, -Vec3::Z * f64::MAX),
            Some(true)
        );
    }

    #[test]
    fn cached_crossings_exclude_exact_edges_with_unequal_heights() {
        // Direct weights are 0.9 and 0.1. Scaling by max(|z|) first
        // would round their sum to the predecessor of one.
        let r = gate(Frame::IDENTITY);
        for edge in [Vec3::X, -Vec3::X, Vec3::Y * 2., Vec3::Y * -2.] {
            let cross = |p| r.crossing(p + Vec3::Z / 128., p - Vec3::Z * (9. / 128.), Some(0.1));
            assert_eq!(cross(edge), Some(None));
            assert!(cross(edge * 0.999).unwrap().is_some());
        }
    }

    #[test]
    fn histogram_uses_interpolated_hit_in_rotated_frame() {
        let frame = Frame::new(Vec3::X, Quat::from_axis_angle(Vec3::Y, 0.5));
        let r = gate(frame);
        // Hit at (-0.5, 1, 0) even though both endpoints miss the footprint.
        let a = frame.transform_point(Vec3::new(-2., 1., 3.));
        let b = frame.transform_point(Vec3::new(4., 1., -9.));
        let mut distribution = MassDistribution::new(2, 3).unwrap();
        assert_eq!(distribution.record(r, a, b, 1.25), Some(true));
        assert_eq!(distribution.record(r, b, a, 3.), Some(false));
        assert_eq!(distribution.record(r, a, b, 2.), Some(true));
        assert_eq!(
            distribution.cell(0, 2),
            Some(Stats {
                count: 2,
                mass: 3.25
            })
        );
        assert_eq!(distribution.cell(1, 2), Some(Stats::default()));
        assert_eq!(distribution.cell(2, 0), None);
        assert!(MassDistribution::new(0, 1).is_none());
    }

    #[test]
    fn invalid_queries_and_counter_overflow_are_rejected() {
        let r = Trigger::Rectangle {
            frame: Frame::IDENTITY,
            width: 0.,
            height: 1.,
        };
        assert_eq!(r.matches(Vec3::Z, -Vec3::Z), None);
        assert_eq!(
            gate(Frame::IDENTITY).matches(Vec3::Z * f64::NAN, Vec3::ZERO),
            None
        );
        let mut s = Stats::default();
        assert!(s.record(-1.).is_none());
        s.record(f64::MAX).unwrap();
        assert!(s.record(f64::MAX).is_none());
        assert_eq!(s.count, 1);
        s = Stats {
            count: u32::MAX,
            mass: 1.,
        };
        assert!(s.record(2.).is_none());
        assert_eq!(s.mass, 1.);
    }
}

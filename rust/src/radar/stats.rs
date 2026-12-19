use super::{Cluster, Point, Return};
use crate::math::Vec3;

#[derive(Default)]
struct Sum {
    value: f64,
    correction: f64,
}

impl Sum {
    // Neumaier summation preserves a small contribution between large
    // opposing coordinates or velocities.
    fn add(&mut self, x: f64) {
        let next = self.value + x;
        self.correction += if self.value.abs() >= x.abs() {
            (self.value - next) + x
        } else {
            (x - next) + self.value
        };
        self.value = next;
    }

    fn total(&self) -> f64 {
        self.value + self.correction
    }
}

fn mean(values: impl Iterator<Item = f64> + Clone, count: usize) -> f64 {
    let mut sum = Sum::default();
    for x in values.clone() {
        sum.add(x);
    }
    if sum.total().is_finite() {
        return sum.total() / count as f64;
    }
    // A finite mean can have an unrepresentable sum. Retry in units of
    // a power of two to leave headroom without rounding normal inputs.
    let scale = 2. * count.next_power_of_two() as f64;
    let mut scaled = Sum::default();
    for x in values {
        scaled.add(x / scale);
    }
    (scaled.total() / (count as f64 / scale)).clamp(f64::MIN, f64::MAX)
}

pub(super) fn summarize(returns: &[Return], points: &[Point]) -> Option<Vec<Cluster>> {
    let n = points.iter().map(|p| p.cluster).max().unwrap_or(0);
    if n == 0 {
        return Some(Vec::new());
    }
    if n > points.len() {
        return None;
    }
    // Temporary linked lists keep the return order within each cluster
    // without allocating seven compensated accumulators per cluster.
    let mut heads = Vec::new();
    heads.try_reserve_exact(n).ok()?;
    heads.resize(n, points.len());
    let mut next = Vec::new();
    next.try_reserve_exact(points.len()).ok()?;
    next.resize(points.len(), points.len());
    for (i, p) in points.iter().enumerate().rev() {
        if p.cluster != 0 {
            next[i] = std::mem::replace(&mut heads[p.cluster - 1], i);
        }
    }
    let mut clusters = Vec::new();
    clusters.try_reserve_exact(n).ok()?;
    for head in heads {
        let members = std::iter::successors(Some(head), |&i| next.get(i).copied())
            .map_while(|i| points.get(i));
        let mut count = 0;
        let mut amplitude = Sum::default();
        for p in members.clone() {
            count += 1;
            amplitude.add(returns.get(p.ray)?.rcs);
        }
        let amplitude = amplitude.total();
        if count == 0 || !amplitude.is_finite() {
            return None;
        }
        let average = |vectors: fn(&Point, &Return) -> Vec3| {
            let values = members.clone().map(|p| vectors(p, &returns[p.ray]));
            Vec3::new(
                mean(values.clone().map(|v| v.x), count),
                mean(values.clone().map(|v| v.y), count),
                mean(values.map(|v| v.z), count),
            )
        };
        let centroid = average(|p, _| p.position);
        let velocity = average(|_, r| r.velocity);
        if !centroid.is_finite() || !velocity.is_finite() {
            return None;
        }
        clusters.push(Cluster {
            count,
            centroid,
            velocity,
            amplitude,
        });
    }
    Some(clusters)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn point(ray: usize, cluster: usize, x: f64) -> Point {
        Point {
            ray,
            cluster,
            position: Vec3::X * x,
        }
    }

    fn hit(rcs: f64, speed: f64) -> Return {
        Return {
            rcs,
            velocity: Vec3::Y * speed,
            ..Return::default()
        }
    }

    #[test]
    fn interleaved_points_exclude_noise_and_reference_original_rays() {
        let returns = [hit(4., -1.), hit(100., 100.), hit(6., 8.), hit(2., 3.)];
        let points = [
            point(3, 1, 2.),
            point(1, 0, 50.),
            point(2, 2, -4.),
            point(0, 1, 8.),
        ];
        let stats = summarize(&returns, &points).unwrap();
        assert_eq!(stats.len(), 2);
        assert_eq!(stats[0].count, 2);
        assert_eq!(stats[0].centroid, 5. * Vec3::X);
        assert_eq!(stats[0].velocity, Vec3::Y);
        assert_eq!(stats[0].amplitude, 6.);
        assert_eq!(stats[1].count, 1);
        assert_eq!(stats[1].velocity, 8. * Vec3::Y);
        assert!(summarize(&returns, &points[1..2]).unwrap().is_empty());
    }

    #[test]
    fn large_means_and_cancellation_survive_but_amplitude_overflow_fails() {
        let m = f64::MAX;
        let points = [point(0, 1, m), point(1, 1, 3.), point(2, 1, -m)];
        let mut returns = [hit(1e16, m), hit(1., m), hit(1., m)];
        let stats = summarize(&returns, &points).unwrap();
        assert_eq!(stats[0].centroid, Vec3::X);
        assert_eq!(stats[0].velocity, Vec3::Y * m);
        assert_eq!(stats[0].amplitude, 1e16 + 2.);
        returns[0].rcs = m;
        returns[1].rcs = m;
        assert!(summarize(&returns, &points).is_none());
    }
}

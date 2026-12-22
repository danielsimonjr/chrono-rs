//! Beam reduction following the CPU path of ChFilterLidarReduce.
use super::{Return, ReturnMode, Vec3};

const WIDTH: f64 = 0.05;

pub(crate) fn reduce(samples: &[Return], mode: ReturnMode, axis: Vec3) -> Option<[Return; 2]> {
    let miss = Return::default();
    let mut out = [miss; 2];
    let hits = || samples.iter().filter(|s| s.intensity > 0.);
    let first = || {
        hits()
            .min_by(|a, b| a.range.total_cmp(&b.range))
            .map(|s| weighted(samples, *s))
            .unwrap_or_default()
    };
    match mode {
        ReturnMode::Mean => {
            let mut count = 0;
            let mut intensity = 0.;
            for sample in samples {
                intensity += sample.intensity;
                if sample.intensity > 1e-6 {
                    if count == 0 {
                        out[0].body = sample.body;
                    } else if out[0].body != sample.body {
                        out[0].body = None;
                    }
                    count += 1;
                    out[0].range += (sample.range - out[0].range) / count as f64;
                }
            }
            if count > 0 {
                out[0].intensity = intensity / samples.len() as f64;
            }
        }
        ReturnMode::First => out[0] = first(),
        ReturnMode::Last => {
            for s in hits() {
                if s.range > out[0].range {
                    out[0] = *s;
                }
            }
        }
        ReturnMode::Strongest | ReturnMode::Dual => {
            out[0] = strongest(samples)?;
            if matches!(mode, ReturnMode::Dual) {
                out[1] = first();
            }
        }
    }
    for sample in &mut out {
        sample.point = axis * sample.range;
    }
    Some(out)
}

fn weighted(samples: &[Return], mut hit: Return) -> Return {
    hit.intensity = samples
        .iter()
        .map(|s| {
            let distance = (s.range - hit.range).abs();
            ((WIDTH - distance).max(0.) / WIDTH) * s.intensity
        })
        .sum::<f64>()
        / samples.len() as f64;
    hit
}

// Every sample is a candidate, also one without intensity of its own, as in
// ReduceStrongest of ChFilterLidarReduce.cpp:66-98 and strong_reduce_kernel of
// lidar_reduce.cu:80-108. Such a sample can only tie the strongest return, on a
// flat top of the weighted intensities, and wins when it comes first.
fn strongest(samples: &[Return]) -> Option<Return> {
    if samples.len() <= 32 {
        let mut best = Return::default();
        for &hit in samples {
            let candidate = weighted(samples, hit);
            if candidate.intensity > best.intensity {
                best = candidate;
            }
        }
        return Some(best);
    }

    let mut order = Vec::new();
    order.try_reserve_exact(samples.len()).ok()?;
    order.extend(0..samples.len());
    order.sort_unstable_by(|&i, &j| {
        samples[i]
            .range
            .total_cmp(&samples[j].range)
            .then(i.cmp(&j))
    });
    let mut scores = Vec::new();
    scores.try_reserve_exact(samples.len()).ok()?;
    scores.extend(samples.iter().map(|s| s.intensity));
    accumulate(samples, &order, &mut scores);
    let mut best = None;
    let mut previous = None;
    for i in order {
        // Identical ranges have identical kernels. Keep their earliest ray.
        if previous == Some(samples[i].range) {
            continue;
        }
        previous = Some(samples[i].range);
        if best.is_none_or(|j| scores[i] > scores[j] || (scores[i] == scores[j] && i < j)) {
            best = Some(i);
        }
    }
    let best = best.map_or_else(Return::default, |i| weighted(samples, samples[i]));
    Some(if best.intensity > 0. {
        best
    } else {
        Return::default()
    })
}

// Each pair contributes once, where its endpoints first fall on opposite
// sides of a split. Both cross-sweeps are linear, even if every range lies
// within one kernel width. Total work is O(n log n), scratch space O(n).
fn accumulate(samples: &[Return], order: &[usize], scores: &mut [f64]) {
    if order.len() < 2 {
        return;
    }
    let (left, right) = order.split_at(order.len() / 2);
    accumulate(samples, left, scores);
    accumulate(samples, right, scores);
    sweep(samples, left.iter().copied(), right.iter().copied(), scores);
    sweep(
        samples,
        right.iter().rev().copied(),
        left.iter().rev().copied(),
        scores,
    );
}

// Approach the split from one side. Previously included neighbors on the
// other side all get closer by the same increment, so their combined
// triangular weight grows linearly. No large absolute ranges are summed.
fn sweep(
    samples: &[Return],
    centers: impl Iterator<Item = usize>,
    neighbors: impl Iterator<Item = usize>,
    scores: &mut [f64],
) {
    let mut neighbors = neighbors.peekable();
    let mut previous: f64 = 0.;
    let mut intensity = 0.;
    let mut score = 0.;
    for i in centers {
        let range = samples[i].range;
        if intensity > 0. {
            score += ((range - previous).abs() / WIDTH) * intensity;
        }
        previous = range;
        while let Some(&j) = neighbors.peek() {
            let diff = (samples[j].range - range).abs();
            if diff >= WIDTH {
                break;
            }
            neighbors.next();
            intensity += samples[j].intensity;
            score += ((WIDTH - diff) / WIDTH) * samples[j].intensity;
        }
        scores[i] += score;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hit(range: f64, intensity: f64, id: usize) -> Return {
        Return {
            range,
            intensity,
            body: Some(id),
            point: Vec3::Y * range,
        }
    }

    #[test]
    fn mean_filters_weak_ranges_but_counts_every_intensity() {
        let mut samples = [
            hit(1., 1., 5),
            hit(3., 0.5, 5),
            hit(50., 1e-6, 2),
            Return::default(),
        ];
        let mean = reduce(&samples, ReturnMode::Mean, Vec3::X).unwrap()[0];
        assert_eq!(mean.body, Some(5));
        assert_eq!(mean.point, 2. * Vec3::X);
        assert_eq!(mean.intensity, 1.500001 / 4.);
        samples[1].body = Some(2);
        assert_eq!(
            reduce(&samples, ReturnMode::Mean, Vec3::X).unwrap()[0].body,
            None
        );
        assert_eq!(
            reduce(&samples[2..], ReturnMode::Mean, Vec3::X).unwrap(),
            [Return::default(); 2]
        );
    }

    #[test]
    fn dual_preserves_first_and_last_uses_unfiltered_intensity() {
        let samples = [
            hit(2., 0.2, 0),
            hit(2.025, 0.4, 1),
            hit(4., 1., 2),
            Return::default(),
        ];
        let [strongest, first] = reduce(&samples, ReturnMode::Dual, Vec3::Z).unwrap();
        assert_eq!(strongest.point, 4. * Vec3::Z);
        assert_eq!(strongest.intensity, 0.25);
        assert_eq!(first.point, 2. * Vec3::Z);
        assert!((first.intensity - 0.1).abs() < 1e-14);
        assert_eq!(
            first,
            reduce(&samples, ReturnMode::First, Vec3::Z).unwrap()[0]
        );
        assert_eq!(
            reduce(&samples, ReturnMode::Last, Vec3::Z).unwrap()[0].intensity,
            1.
        );
        let same = reduce(&samples[2..], ReturnMode::Dual, Vec3::X).unwrap();
        assert_eq!(same[0], same[1]);
    }

    #[test]
    fn strongest_matches_exhaustive_kernel_and_ordered_ties() {
        for n in [9, 33, 129, 513] {
            let samples: Vec<_> = (0..n)
                .map(|i| {
                    let distance = 1. + ((37 * i) % 211) as f64 * 0.001;
                    hit(distance, ((i * 17) % 43) as f64 / 43., i)
                })
                .collect();
            let mut best = Return::default();
            for s in &samples {
                if s.intensity == 0. {
                    continue;
                }
                let total: f64 = samples
                    .iter()
                    .map(|other| {
                        other.intensity * (1. - 20. * (other.range - s.range).abs()).max(0.)
                    })
                    .sum();
                let intensity = total / n as f64;
                if intensity > best.intensity {
                    best = Return { intensity, ..*s };
                }
            }
            let actual = reduce(&samples, ReturnMode::Strongest, Vec3::X).unwrap()[0];
            assert_eq!(actual.body, best.body);
            assert!((actual.intensity - best.intensity).abs() < 1e-13);

            let mut ties = vec![Return::default(); n];
            for (i, r) in [9., 1., 1., 9.].into_iter().enumerate() {
                ties[i] = hit(r, 1., i);
            }
            let [strong, first] = reduce(&ties, ReturnMode::Dual, Vec3::X).unwrap();
            assert_eq!(strong.body, Some(0));
            assert_eq!(first.body, Some(1));
            assert_eq!(
                reduce(&ties, ReturnMode::Last, Vec3::X).unwrap()[0].body,
                Some(0)
            );
        }
    }

    // ChFilterLidarReduce.cpp:66-98 compiled with the beam below reports the
    // range 5.01999998 and the intensity 0.0666667074: the sample without
    // intensity ties the two returns and comes first.
    #[test]
    fn a_sample_without_intensity_wins_a_tie_when_it_comes_first() {
        let mut samples = [Return::default(); 9];
        samples[0] = hit(5.02, 0., 1);
        samples[1] = hit(5.0, 0.5, 1);
        samples[2] = hit(5.04, 0.5, 1);
        let out = reduce(&samples, ReturnMode::Strongest, Vec3::X).unwrap()[0];
        assert!((out.range - 5.02).abs() < 1e-12, "{out:?}");
        assert!((out.intensity - 0.6 / 9.).abs() < 1e-12);
        // The same tie in the sweep of large beams.
        let mut large = [Return::default(); 49];
        large[..3].copy_from_slice(&samples[..3]);
        let out = reduce(&large, ReturnMode::Strongest, Vec3::X).unwrap()[0];
        assert!((out.range - 5.02).abs() < 1e-12, "{out:?}");
        // Without returns the beam stays empty.
        let out = reduce(&[Return::default(); 9], ReturnMode::Strongest, Vec3::X).unwrap()[0];
        assert_eq!(out, Return::default());
        // Also with ranges but no intensity, in both paths: no weighted
        // intensity exceeds the zero of ReduceStrongest.
        for n in [9, 49] {
            let dark = vec![hit(5., 0., 1); n];
            let out = reduce(&dark, ReturnMode::Strongest, Vec3::X).unwrap()[0];
            assert_eq!(out, Return::default(), "{n} samples");
        }
    }
}

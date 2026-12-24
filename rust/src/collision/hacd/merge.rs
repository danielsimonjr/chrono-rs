//! `MergeHullsInterface` of HACDv2 (MergeHulls.cpp): merge pairs of hulls,
//! the smallest result first, in single precision. The points of a merged
//! hull come from the color quantizer of X. Wu (WuQuantizer.cpp) and lie on a
//! grid of 256 steps per side, so a merged hull can miss parts of the two.
use super::super::vhacd::hull::{newton_hull, Hull};
use crate::math::Vec3;
use std::{collections::HashMap, rc::Rc};

pub(super) type Point = [f32; 3];

#[derive(Clone, Default)]
pub(super) struct SingleHull {
    pub points: Vec<Point>,
    pub triangles: Vec<[u32; 3]>,
}

impl From<&Hull> for SingleHull {
    fn from(hull: &Hull) -> Self {
        let single = |p: &Vec3| [p.x as f32, p.y as f32, p.z as f32];
        Self {
            points: hull.points.iter().map(single).collect(),
            triangles: hull.triangles.clone(),
        }
    }
}

/// `ChUll`.
struct Entry {
    id: u32,
    hull: SingleHull,
    lower: Point,
    upper: Point,
    volume: f32,
}

/// `fm_computeMeshVolume`.
fn volume(hull: &SingleHull) -> f32 {
    let mut sum = 0f32;
    for t in &hull.triangles {
        let [a, b, c] = t.map(|i| hull.points[i as usize]);
        sum += a[0] * b[1] * c[2] + b[0] * c[1] * a[2] + c[0] * a[1] * b[2]
            - a[0] * c[1] * b[2]
            - b[0] * a[1] * c[2]
            - c[0] * b[1] * a[2];
    }
    (sum * (1. / 6.)).abs()
}

fn bounds(points: &[Point]) -> (Point, Point) {
    let first = points.first().copied().unwrap_or_default();
    points
        .iter()
        .fold((first, first), |(mut lower, mut upper), p| {
            for i in 0..3 {
                if p[i] < lower[i] {
                    lower[i] = p[i];
                }
                if p[i] > upper[i] {
                    upper[i] = p[i];
                }
            }
            (lower, upper)
        })
}

impl Entry {
    fn new(id: u32, hull: SingleHull) -> Self {
        let (mut lower, mut upper) = bounds(&hull.points);
        for i in 0..3 {
            let slack = (upper[i] - lower[i]) * 0.1;
            lower[i] -= slack;
            upper[i] += slack;
        }
        Self {
            id,
            volume: volume(&hull),
            hull,
            lower,
            upper,
        }
    }

    fn overlaps(&self, other: &Self) -> bool {
        (0..3).all(|i| self.lower[i] <= other.upper[i] && other.lower[i] <= self.upper[i])
    }
}

/// `HullLibrary::CreateConvexHull` of the points of two hulls: quantize them
/// to at most twice `max_vertices` points and take the hull of those.
fn combine(a: &Entry, b: &Entry, max_vertices: usize, quirks: bool) -> Option<SingleHull> {
    let points = [&a.hull.points[..], &b.hull.points[..]].concat();
    let (lower, upper) = bounds(&points);
    let center: Point = std::array::from_fn(|i| (lower[i] + upper[i]) * 0.5);
    let scale: Point = std::array::from_fn(|i| {
        let size = upper[i] - lower[i];
        if size == 0. {
            1.
        } else {
            size * 1.001 * 0.5
        }
    });
    let inverse = scale.map(|s| 1. / s);
    let steps = points.iter().map(|p| {
        std::array::from_fn(|i| {
            ((p[i] - center[i]) * inverse[i] * 128. + 128.).clamp(0., 255.) as i32
        })
    });
    let cloud: Vec<Vec3> = quantize(steps, max_vertices.saturating_mul(2))
        .into_iter()
        .map(|p| {
            let [x, y, z] = p.map(f64::from);
            Vec3::new(x, y, z)
        })
        .collect();
    let hull = SingleHull::from(&newton_hull(
        &cloud,
        f64::from(0.0001_f32),
        max_vertices,
        quirks,
    )?);
    // Number the points by their first use (`BringOutYourDead`).
    let mut index = vec![None; hull.points.len()];
    let mut out = SingleHull::default();
    for t in &hull.triangles {
        out.triangles.push(t.map(|v| {
            *index[v as usize].get_or_insert_with(|| {
                let p = hull.points[v as usize];
                out.points
                    .push(std::array::from_fn(|i| p[i] * scale[i] + center[i]));
                out.points.len() as u32 - 1
            })
        }));
    }
    Some(out)
}

/// `mergeHulls`: merge until at most `target` hulls are left, and beyond that
/// while the smallest merged volume is below `threshold` percent of the total.
/// Hulls whose enlarged boxes do not meet are never merged.
pub(super) fn merge(
    hulls: Vec<SingleHull>,
    target: usize,
    threshold: f32,
    max_vertices: usize,
    quirks: bool,
) -> Vec<SingleHull> {
    let mut entries: Vec<Rc<Entry>> = hulls
        .into_iter()
        .zip(0..)
        .map(|(hull, id)| Rc::new(Entry::new(id, hull)))
        .collect();
    let mut id = entries.len() as u32;
    let mut total = entries.iter().fold(0f32, |sum, e| sum + e.volume);
    let mut tested: HashMap<(u32, u32), f32> = HashMap::new();
    loop {
        let (mut best, mut pair) = (total, None);
        for (i, a) in entries.iter().enumerate() {
            for b in &entries[i + 1..] {
                let merged = *tested
                    .entry((a.id.min(b.id), a.id.max(b.id)))
                    .or_insert_with(|| {
                        if a.overlaps(b) {
                            combine(a, b, 256, quirks).map_or(0., |h| volume(&h))
                        } else {
                            0.
                        }
                    });
                if merged != 0. && merged < best {
                    best = merged;
                    pair = Some((a.clone(), b.clone()));
                }
            }
        }
        let below = best / total * 100. < threshold;
        let Some((a, b)) = pair.filter(|_| below || entries.len() > target) else {
            break;
        };
        let Some(hull) = combine(&a, &b, max_vertices, quirks) else {
            // C++ would lose every hull here. No input is known to get here:
            // the pair has a hull with 256 vertices.
            break;
        };
        let merged = Entry::new(id, hull);
        id += 1;
        tested.retain(|k, _| ![k.0, k.1].iter().any(|&k| k == a.id || k == b.id));
        entries.retain(|e| e.id != a.id && e.id != b.id);
        total -= a.volume + b.volume;
        total += merged.volume;
        entries.insert(0, Rc::new(merged));
    }
    entries.iter().map(|e| e.hull.clone()).collect()
}

/// Cells per axis of the histogram, with an empty first layer.
const SIDE: usize = 33;
/// `MAXCOLOR`.
const MOST_BOXES: usize = 1024;

/// Sums over a box from the first cell.
#[derive(Clone, Copy, Default)]
struct Moments {
    weight: i32,
    sum: [i32; 3],
    squares: f32,
}

impl Moments {
    fn add(&mut self, other: &Self) {
        self.weight += other.weight;
        for i in 0..3 {
            self.sum[i] += other.sum[i];
        }
        self.squares += other.squares;
    }

    /// Squared sums over the weight, or none without weight.
    fn score(&self) -> Option<f32> {
        let [x, y, z] = self.sum.map(|x| x as f32);
        (self.weight != 0).then(|| (x * x + y * y + z * z) / self.weight as f32)
    }
}

/// Cells above `lower` up to `upper` on each axis.
#[derive(Clone, Copy, Default)]
struct Cells {
    lower: [usize; 3],
    upper: [usize; 3],
}

struct Histogram(Vec<Moments>);

fn cell([x, y, z]: [usize; 3]) -> usize {
    (x * SIDE + y) * SIDE + z
}

/// `WuColorQuantizer`: at most `most` points for `points` with coordinates in
/// 0..256, returned from -1 to 1.
fn quantize(points: impl Iterator<Item = [i32; 3]>, most: usize) -> Vec<Point> {
    let mut histogram = Histogram(vec![Moments::default(); SIDE * SIDE * SIDE]);
    for p in points {
        histogram.0[cell(p.map(|x| (x >> 3) as usize + 1))].add(&Moments {
            weight: 1,
            sum: p,
            squares: p.iter().map(|x| x * x).sum::<i32>() as f32,
        });
    }
    histogram.accumulate();
    let boxes = histogram.boxes(most.min(MOST_BOXES));
    boxes
        .iter()
        .filter_map(|b| {
            let m = histogram.moments(b);
            let weight = m.weight as f32;
            (m.weight != 0).then(|| {
                m.sum
                    .map(|s| (((s as f32 / weight + 0.5) as i32) as f32 - 128.) / 128.)
            })
        })
        .collect()
}

impl Histogram {
    /// `M3D`.
    fn accumulate(&mut self) {
        for x in 1..SIDE {
            let mut area = [Moments::default(); SIDE];
            for y in 1..SIDE {
                let mut line = Moments::default();
                for (z, area) in area.iter_mut().enumerate().skip(1) {
                    let i = cell([x, y, z]);
                    line.add(&self.0[i]);
                    area.add(&line);
                    let mut value = self.0[i - SIDE * SIDE];
                    value.add(area);
                    self.0[i] = value;
                }
            }
        }
    }

    /// The moments of a box; the squares in the order of `Var`.
    fn moments(&self, b: &Cells) -> Moments {
        let mut out = Moments::default();
        for corner in 0..8 {
            let low = [corner >> 2 & 1, corner >> 1 & 1, corner & 1];
            let at = std::array::from_fn(|i| if low[i] == 1 { b.lower[i] } else { b.upper[i] });
            let m = &self.0[cell(at)];
            let sign = if low.iter().sum::<i32>() % 2 == 0 {
                1
            } else {
                -1
            };
            out.weight += sign * m.weight;
            for i in 0..3 {
                out.sum[i] += sign * m.sum[i];
            }
            out.squares += sign as f32 * m.squares;
        }
        out
    }

    /// `Var`: the spread within a box of more than one cell.
    fn spread(&self, b: &Cells) -> f32 {
        let cells: usize = (0..3).map(|i| b.upper[i] - b.lower[i]).product();
        if cells <= 1 {
            return 0.;
        }
        let m = self.moments(b);
        m.score().map_or(0., |s| m.squares - s)
    }

    /// `Cut`: split a box where the spreads of the halves are smallest.
    fn cut(&self, b: &Cells) -> Option<[Cells; 2]> {
        let whole = self.moments(b);
        let best = [0, 1, 2].map(|axis| {
            let (mut most, mut place) = (0f32, None);
            for at in b.lower[axis] + 1..b.upper[axis] {
                let mut half = *b;
                half.upper[axis] = at;
                let half = self.moments(&half);
                let rest = Moments {
                    weight: whole.weight - half.weight,
                    sum: std::array::from_fn(|i| whole.sum[i] - half.sum[i]),
                    squares: 0.,
                };
                if let (Some(a), Some(b)) = (half.score(), rest.score()) {
                    if a + b > most {
                        (most, place) = (a + b, Some(at));
                    }
                }
            }
            (most, place)
        });
        let [x, y, z] = best.map(|b| b.0);
        let axis = if x >= y && x >= z {
            0
        } else if y >= x && y >= z {
            1
        } else {
            2
        };
        let at = best[axis].1?;
        let (mut left, mut right) = (*b, *b);
        left.upper[axis] = at;
        right.lower[axis] = at;
        Some([left, right])
    }

    /// Split the box with the largest spread until `most` boxes are made or
    /// none has a spread.
    fn boxes(&self, most: usize) -> Vec<Cells> {
        let mut boxes = vec![Cells {
            lower: [0; 3],
            upper: [SIDE - 1; 3],
        }];
        let mut spreads = vec![0f32];
        let mut next = 0;
        while boxes.len() < most {
            if let Some([left, right]) = self.cut(&boxes[next]) {
                spreads[next] = self.spread(&left);
                spreads.push(self.spread(&right));
                boxes[next] = left;
                boxes.push(right);
            } else {
                spreads[next] = 0.;
            }
            let mut largest = spreads[0];
            next = 0;
            for (i, &s) in spreads.iter().enumerate() {
                if s > largest {
                    (largest, next) = (s, i);
                }
            }
            if largest <= 0. {
                break;
            }
        }
        boxes
    }
}

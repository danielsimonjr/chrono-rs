use super::Scene;

type Point = [f64; 2];

fn project(m: &[f32; 16], [x, y, z]: [f32; 3], size: [usize; 2]) -> Option<Point> {
    let mut p = [0.; 2];
    for i in 0..2 {
        let a = m[i] * x + m[i + 4] * y + m[i + 8] * z + m[i + 12];
        if !a.is_finite() {
            return None;
        }
        p[i] = (f64::from(a) + 1.) * 0.5 * size[i] as f64;
    }
    Some(p)
}

fn edge(a: Point, b: Point, p: Point) -> f64 {
    (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
}

fn covers(a: Point, b: Point, w: f64) -> bool {
    // Top-left convention in a positive-height Vulkan viewport.
    w > 0. || (w == 0. && (b[1] < a[1] || (b[1] == a[1] && b[0] > a[0])))
}

impl Scene {
    /// Unlit RGBA8 preview of the bound frame. World X/Y in
    /// `[-half_extent,half_extent]` maps to
    /// the viewport, with negative Y at the top. Both sides draw, no depth
    /// test or blending. Static shapes draw first, then dynamic, in insertion
    /// order within each group. Returns None above 4M pixels, 4M triangles
    /// or 64M candidate pixel visits. No window or graphics driver needed.
    pub fn render(&self, width: usize, height: usize, half_extent: f32) -> Option<Vec<u8>> {
        let scale = half_extent.recip();
        if !scale.is_finite() || scale <= 0. {
            return None;
        }
        let len = width.checked_mul(height)?;
        if !(1..=4_000_000).contains(&len) {
            return None;
        }
        let mut out = vec![0; len * 4];
        let mut triangles = 4_000_000usize;
        let mut visits = 64_000_000usize;
        for mutable in [false, true] {
            for draw in self.draws.iter().filter(|d| d.visible) {
                let b = &self.buffers[draw.buffer];
                if b.dynamic != mutable {
                    continue;
                }
                let mut matrix = draw.matrix;
                for col in matrix.as_chunks_mut::<4>().0 {
                    col[0] *= scale;
                    col[1] *= scale;
                }
                let data = &b.attributes;
                triangles = triangles.checked_sub(b.indices.len() / 3)?;
                for face in b.indices.as_chunks::<3>().0 {
                    let mut ids = face.map(|k| k as usize);
                    let [a, b, c] =
                        ids.map(|i| project(&matrix, data.positions[i], [width, height]));
                    let (a, mut b, mut c) = (a?, b?, c?);
                    let area = edge(a, b, c);
                    if area == 0. {
                        continue;
                    }
                    if area < 0. {
                        std::mem::swap(&mut b, &mut c);
                        ids.swap(1, 2);
                    }
                    let bounds = |k: usize, limit: usize| {
                        let lo = a[k].min(b[k]).min(c[k]).floor() as usize;
                        let hi = a[k].max(b[k]).max(c[k]).ceil() as usize;
                        lo.min(limit)..hi.min(limit)
                    };
                    let xs = bounds(0, width);
                    let ys = bounds(1, height);
                    if xs.is_empty() || ys.is_empty() {
                        continue;
                    }
                    visits = visits.checked_sub(xs.len() * ys.len())?;
                    let [ca, cb, cc] = ids.map(|i| data.colors[i].map(f64::from));
                    for y in ys {
                        for x in xs.clone() {
                            let p = [x as f64 + 0.5, y as f64 + 0.5];
                            let (u, v, w) = (edge(b, c, p), edge(c, a, p), edge(a, b, p));
                            if covers(b, c, u) && covers(c, a, v) && covers(a, b, w) {
                                let offset = (y * width + x) * 4;
                                for j in 0..4 {
                                    let color = (ca[j] * u + cb[j] * v + cc[j] * w) / area.abs();
                                    out[offset + j] = (255. * color).round_ties_even() as u8;
                                }
                            }
                        }
                    }
                }
            }
        }
        Some(out)
    }
}

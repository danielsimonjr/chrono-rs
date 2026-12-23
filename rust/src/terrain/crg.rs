//! OpenCRG road files and CRGTerrain (CRGTerrain.h). OpenCRG is an external
//! library absent from the tree, so the reader and the evaluation below are
//! written from the public file format, not from its code, and the compiled
//! class cannot be built for comparison.
//!
//! A file has a text header of `$`-sections and a data block after the line
//! of `$` characters. `$ROAD_CRG` gives the reference line (start and end u,
//! increment, start x, y, heading and z) and the lateral grid (right and left
//! v, increment). `$KD_DEFINITION` names the format (`#:KRBI` big-endian f32,
//! `#:KDBI` f64, `#:LRFI` text in 10-column fields, `#:LDFI` in 20) and the
//! channels: `reference line phi` (heading of the segment that ends at each
//! u, radians), `reference line slope` (dz/du of that segment),
//! `reference line banking` (dz/dv at each u) and the long sections, either
//! `long section at v = ...` or numbered from the right edge. Records hold
//! one value per channel and u, so the first heading and slope (of no
//! segment) are ignored. Keys are case-insensitive; `!` starts a comment and
//! `*` in column 1 a comment line. In text formats a field starting with `*`
//! is a missing value; a missing long-section value takes the nearest valid
//! value of its cross section (nearer the line on a tie), the Rust choice. Modifier and option sections
//! (`$ROAD_CRG_MODS`, `$ROAD_CRG_OPTS`) are ignored, and files referenced by
//! x (`U:reference line x`) are refused.
//!
//! Evaluation (the Rust definition, in the ISO frame: X forward, Z up). The
//! reference line runs through P0 = (start x, start y) and
//! P(i) = P(i-1) + du (cos φ(i), sin φ(i)), the integration that reproduces
//! the `reference_line_end_x/y` the files record. Between nodes the point
//! moves linearly and the heading interpolates linearly between node
//! headings (the mean of the two adjacent segment headings; the end nodes
//! take their segment's), so (u, v) maps continuously to
//! P(u) + v (−sin θ(u), cos θ(u)). The height is
//! z(u, v) = zref(u) + v b(u) + s(u, v): the reference elevation integrated
//! from the slopes like the line, the banking, and the long sections
//! interpolated bilinearly with v clamped to the outermost section.
use crate::{
    curve::BezierCurve,
    math::{Quat, Vec3},
    surface::{ConnectedAsset, TriangleMesh},
};

/// Largest number of values (u nodes times channels) a file may hold; the
/// largest road of the data set has 1,780,980.
pub const MAX_CRG_VALUES: usize = 1 << 21;
/// Largest number of u nodes; the longest road of the data set
/// (Nuerburgring.crg) has 211,078.
pub const MAX_CRG_NODES: usize = 1 << 18;
/// Largest file, bytes: a text road (LRFI, 10 bytes a value) at
/// [MAX_CRG_VALUES] fits; the largest file of the data set has 7.1 MB.
pub const MAX_CRG_BYTES: usize = 24 << 20;
/// Largest header, bytes; the headers of the data set are under 5 KB.
pub const MAX_CRG_HEADER: usize = 64 << 10;
/// Largest visual mesh, in vertices.
pub const MAX_CRG_MESH_VERTICES: usize = 1 << 18;

/// A decoded OpenCRG road.
#[derive(Clone, Debug, PartialEq)]
pub struct CrgRoad {
    u_start: f64,
    du: f64,
    nu: usize,
    // Long-section offsets, ascending.
    v: Vec<f64>,
    // Long-section heights, nu rows of v.len().
    z: Vec<f64>,
    // Reference line nodes and node headings.
    x: Vec<f64>,
    y: Vec<f64>,
    heading: Vec<f64>,
    z_ref: Vec<f64>,
    banking: Option<Vec<f64>>,
    v_increment: f64,
}

#[derive(Default)]
struct Header {
    keys: Vec<(String, f64)>,
    format: Option<String>,
    channels: Vec<String>,
    u_channel: Option<String>,
}

fn key(h: &Header, name: &str) -> Option<f64> {
    h.keys
        .iter()
        .rev()
        .find(|(k, _)| k == name)
        .map(|&(_, v)| v)
}

fn parse_header(text: &str) -> Option<Header> {
    let mut h = Header::default();
    let mut section = String::new();
    for raw in text.lines() {
        if raw.starts_with('*') {
            continue;
        }
        let line = raw.split('!').next().unwrap_or("").trim_end();
        if let Some(name) = line.strip_prefix('$') {
            section = name.trim().to_ascii_uppercase();
            continue;
        }
        match section.as_str() {
            "ROAD_CRG" => {
                if let Some((k, v)) = line.split_once('=') {
                    let value: f64 = v.trim().parse().ok()?;
                    h.keys.push((k.trim().to_ascii_lowercase(), value));
                }
            }
            "KD_DEFINITION" => {
                if let Some(f) = line.strip_prefix("#:") {
                    h.format = Some(f.trim().to_ascii_uppercase());
                } else if let Some(c) = line.strip_prefix("D:") {
                    h.channels
                        .push(c.split(',').next()?.trim().to_ascii_lowercase());
                } else if let Some(c) = line.strip_prefix("U:") {
                    h.u_channel = Some(c.split(',').next()?.trim().to_ascii_lowercase());
                }
            }
            _ => {}
        }
    }
    Some(h)
}

// Values of the data block in the declared format.
fn read_values(format: &str, data: &[u8], needed: usize) -> Option<Vec<f64>> {
    let mut out = Vec::new();
    if needed != usize::MAX {
        out.try_reserve_exact(needed).ok()?;
    }
    match format {
        "KRBI" | "KDBI" => {
            let size = if format == "KRBI" { 4 } else { 8 };
            if data.len() / size < needed {
                return None;
            }
            for chunk in data.chunks_exact(size).take(needed) {
                out.push(if size == 4 {
                    f64::from(f32::from_be_bytes(chunk.try_into().ok()?))
                } else {
                    f64::from_be_bytes(chunk.try_into().ok()?)
                });
            }
        }
        "LRFI" | "LDFI" => {
            let width = if format == "LRFI" { 10 } else { 20 };
            for line in data.split(|&b| b == b'\n') {
                let line = line.strip_suffix(b"\r").unwrap_or(line);
                for field in line.chunks(width) {
                    let text = std::str::from_utf8(field).ok()?.trim();
                    if text.is_empty() {
                        continue;
                    }
                    if out.len() == needed || out.len() > MAX_CRG_VALUES {
                        break;
                    }
                    // A placeholder starting with '*' marks a missing value.
                    let value: f64 = if text.starts_with('*') {
                        f64::NAN
                    } else {
                        text.parse().ok().filter(|v: &f64| v.is_finite())?
                    };
                    out.push(if format == "LRFI" {
                        f64::from(value as f32)
                    } else {
                        value
                    });
                }
            }
            if needed != usize::MAX && out.len() < needed {
                return None;
            }
        }
        _ => return None,
    }
    Some(out)
}

// Smallest equivalent of a - b modulo 2π.
fn angle_difference(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(std::f64::consts::TAU);
    if d > std::f64::consts::PI {
        d - std::f64::consts::TAU
    } else {
        d
    }
}

impl CrgRoad {
    /// Decode a road file. None for a header without the required keys
    /// (end u, increment, v range), an unknown format, x-referenced data,
    /// missing values, more than [MAX_CRG_VALUES] values or
    /// [MAX_CRG_NODES] u nodes, a long section
    /// that is not finite, unordered offsets, fewer than two u nodes, a
    /// file over [MAX_CRG_BYTES] or a header over [MAX_CRG_HEADER].
    pub fn parse(bytes: &[u8]) -> Option<Self> {
        if bytes.len() > MAX_CRG_BYTES {
            return None;
        }
        let mut start = None;
        let mut offset = 0;
        // Only the first MAX_CRG_HEADER bytes may hold the header.
        let head = &bytes[..bytes.len().min(MAX_CRG_HEADER + 4)];
        for line in head.split_inclusive(|&b| b == b'\n') {
            if line.starts_with(b"$$$$") {
                let rest = &bytes[offset..];
                start = Some(
                    offset
                        + rest
                            .iter()
                            .position(|&b| b == b'\n')
                            .map_or(rest.len(), |n| n + 1),
                );
                break;
            }
            offset += line.len();
        }
        let start = start.filter(|_| offset <= MAX_CRG_HEADER)?;
        // Comments may hold Latin-1 bytes: read the header byte by byte.
        let text: String = bytes[..offset].iter().map(|&b| char::from(b)).collect();
        let header = parse_header(&text)?;
        if header
            .u_channel
            .as_deref()
            .is_some_and(|u| u != "reference line u")
        {
            return None;
        }
        let u_start = key(&header, "reference_line_start_u").unwrap_or(0.);
        let du = key(&header, "reference_line_increment")?;
        let format = header
            .format
            .as_deref()?
            .split_whitespace()
            .next()?
            .to_string();
        let width = header.channels.len();
        // A text file may leave the end to the data: whole records of values.
        let u_end = match key(&header, "reference_line_end_u") {
            Some(end) => end,
            None if format.starts_with('L') && width > 0 => {
                let all = read_values(&format, &bytes[start..], usize::MAX)?;
                u_start + (all.len() / width) as f64 * du - du
            }
            None => return None,
        };
        if !(du.is_finite()
            && u_start.is_finite()
            && u_end.is_finite()
            && du > 0.
            && u_end > u_start)
        {
            return None;
        }
        let steps = ((u_end - u_start) / du).round();
        if !(1. ..=MAX_CRG_VALUES as f64).contains(&steps) {
            return None;
        }
        let nu = steps as usize + 1;
        if nu > MAX_CRG_NODES {
            return None;
        }
        let channels = &header.channels;
        let index = |name: &str| channels.iter().position(|c| c == name);
        let (phi, slope, banking) = (
            index("reference line phi"),
            index("reference line slope"),
            index("reference line banking"),
        );
        let sections: Vec<usize> = (0..channels.len())
            .filter(|&i| channels[i].starts_with("long section"))
            .collect();
        if sections.is_empty()
            || sections.len() + [phi, slope, banking].iter().flatten().count() != channels.len()
        {
            return None;
        }
        // Without edges the sections centre on the line.
        let half = key(&header, "long_section_v_increment")
            .map(|dv| 0.5 * dv * (sections.len() - 1) as f64);
        // Sections named "at v = X" need neither edge.
        let right = key(&header, "long_section_v_right").or(half.map(|h| -h));
        let left = key(&header, "long_section_v_left").or(half);
        let mut v = Vec::with_capacity(sections.len());
        let count = sections.len();
        for (k, &c) in sections.iter().enumerate() {
            let name = &channels[c];
            let offset = if let Some(at) = name.strip_prefix("long section at v =") {
                at.trim().parse().ok()?
            } else if count == 1 {
                right?
            } else {
                let increment = match key(&header, "long_section_v_increment") {
                    Some(dv) => dv,
                    None => (left? - right?) / (count - 1) as f64,
                };
                right? + k as f64 * increment
            };
            v.push(offset);
        }
        if !v.iter().all(|x: &f64| x.is_finite()) || v.windows(2).any(|w| w[1] <= w[0]) {
            return None;
        }
        let needed = nu.checked_mul(channels.len())?;
        if needed > MAX_CRG_VALUES {
            return None;
        }
        let values = read_values(&format, &bytes[start..], needed)?;
        let n = channels.len();
        let column = |c: usize| -> Vec<f64> { (0..nu).map(|i| values[i * n + c]).collect() };
        let mut z = Vec::with_capacity(nu * count);
        for i in 0..nu {
            for &c in &sections {
                z.push(values[i * n + c]);
            }
        }
        // A missing long-section value takes the nearest valid value of
        // its cross section (the one nearer the line on a tie).
        for row in z.chunks_mut(count) {
            let known: Vec<usize> = (0..count).filter(|&j| row[j].is_finite()).collect();
            if known.is_empty() || row.iter().any(|x| x.is_infinite()) {
                return None;
            }
            for j in 0..count {
                if row[j].is_nan() {
                    let key = |k: usize| (k.abs_diff(j), v[k].abs());
                    let &k = known.iter().min_by(|&&a, &&b| {
                        key(a)
                            .partial_cmp(&key(b))
                            .unwrap_or(std::cmp::Ordering::Equal)
                    })?;
                    row[j] = row[k];
                }
            }
        }
        let start_phi = key(&header, "reference_line_start_phi").unwrap_or(0.);
        let segment = phi.map_or_else(|| vec![start_phi; nu], column);
        let rise = slope.map_or_else(|| vec![0.; nu], column);
        let bank = banking.map(column);
        if !segment[1..].iter().chain(&rise[1..]).all(|x| x.is_finite())
            || bank
                .as_ref()
                .is_some_and(|b| !b.iter().all(|x| x.is_finite()))
        {
            return None;
        }
        let (mut x, mut y, mut z_ref) = (vec![0.; nu], vec![0.; nu], vec![0.; nu]);
        x[0] = key(&header, "reference_line_start_x").unwrap_or(0.);
        y[0] = key(&header, "reference_line_start_y").unwrap_or(0.);
        z_ref[0] = key(&header, "reference_line_start_z").unwrap_or(0.);
        for i in 1..nu {
            x[i] = x[i - 1] + du * segment[i].cos();
            y[i] = y[i - 1] + du * segment[i].sin();
            z_ref[i] = z_ref[i - 1] + du * rise[i];
        }
        let mut heading = vec![0.; nu];
        heading[0] = segment[1];
        heading[nu - 1] = segment[nu - 1];
        for i in 1..nu - 1 {
            heading[i] = segment[i] + 0.5 * angle_difference(segment[i + 1], segment[i]);
        }
        let v_increment = key(&header, "long_section_v_increment").unwrap_or(if count > 1 {
            (v[count - 1] - v[0]) / (count - 1) as f64
        } else {
            0.
        });
        Some(Self {
            u_start,
            du,
            nu,
            v,
            z,
            x,
            y,
            heading,
            z_ref,
            banking: bank,
            v_increment,
        })
    }

    /// u range (CRGTerrain m_ubeg, m_uend), metres.
    pub fn u_range(&self) -> [f64; 2] {
        [self.u_start, self.u_start + (self.nu - 1) as f64 * self.du]
    }

    /// v range of the long sections (m_vbeg, m_vend), metres.
    pub fn v_range(&self) -> [f64; 2] {
        [self.v[0], self.v[self.v.len() - 1]]
    }

    /// u and v increments (crgDataSetGetIncrements).
    pub fn increments(&self) -> [f64; 2] {
        [self.du, self.v_increment]
    }

    // Segment index and fraction of u, clamped to the line.
    fn locate(&self, u: f64) -> (usize, f64) {
        let s = ((u - self.u_start) / self.du).clamp(0., (self.nu - 1) as f64);
        let i = (s.floor() as usize).min(self.nu - 2);
        (i, s - i as f64)
    }

    /// Heading of the reference line at u (crgEvaluv2pk), radians.
    pub fn heading(&self, u: f64) -> f64 {
        let (i, t) = self.locate(u);
        self.heading[i] + t * angle_difference(self.heading[i + 1], self.heading[i])
    }

    /// Plane position of (u, v) (crgEvaluv2xy), with u clamped to the line.
    pub fn uv_to_xy(&self, u: f64, v: f64) -> [f64; 2] {
        let (i, t) = self.locate(u);
        let theta = self.heading(u);
        let cx = self.x[i] + t * (self.x[i + 1] - self.x[i]);
        let cy = self.y[i] + t * (self.y[i + 1] - self.y[i]);
        [cx - v * theta.sin(), cy + v * theta.cos()]
    }

    /// Height of (u, v) (crgEvaluv2z), with u clamped to the line and v to
    /// the outermost long sections.
    pub fn uv_to_z(&self, u: f64, v: f64) -> f64 {
        let (i, t) = self.locate(u);
        let zr = self.z_ref[i] + t * (self.z_ref[i + 1] - self.z_ref[i]);
        let bank = self
            .banking
            .as_ref()
            .map_or(0., |b| b[i] + t * (b[i + 1] - b[i]));
        let n = self.v.len();
        let vc = v.clamp(self.v[0], self.v[n - 1]);
        let j = if n == 1 {
            0
        } else {
            self.v.partition_point(|&s| s <= vc).clamp(1, n - 1) - 1
        };
        let (s0, s1) = if n == 1 {
            (self.z[i], self.z[i + 1])
        } else {
            let w = (vc - self.v[j]) / (self.v[j + 1] - self.v[j]);
            let row =
                |k: usize| self.z[k * n + j] + w * (self.z[k * n + j + 1] - self.z[k * n + j]);
            (row(i), row(i + 1))
        };
        zr + v * bank + s0 + t * (s1 - s0)
    }

    /// The (u, v) of a plane position (crgEvalxy2uv): the closest point of
    /// the reference line whose lateral direction passes through it. Beyond
    /// the ends u extends along the end tangent.
    pub fn xy_to_uv(&self, x: f64, y: f64) -> [f64; 2] {
        let mut best: Option<(f64, f64, f64)> = None;
        let along = |i: usize, t: f64| {
            let theta =
                self.heading[i] + t * angle_difference(self.heading[i + 1], self.heading[i]);
            let cx = self.x[i] + t * (self.x[i + 1] - self.x[i]);
            let cy = self.y[i] + t * (self.y[i + 1] - self.y[i]);
            let (dx, dy) = (x - cx, y - cy);
            (
                dx * theta.cos() + dy * theta.sin(),
                -dx * theta.sin() + dy * theta.cos(),
            )
        };
        for i in 0..self.nu - 1 {
            let (f0, _) = along(i, 0.);
            let (f1, _) = along(i, 1.);
            let first = i == 0 && f0 < 0.;
            let last = i == self.nu - 2 && f1 > 0.;
            if !(f0 >= 0. && f1 <= 0.) && !first && !last {
                continue;
            }
            let t = if first {
                f0 / self.du
            } else if last {
                1. + f1 / self.du
            } else {
                let (mut lo, mut hi) = (0., 1.);
                for _ in 0..60 {
                    let mid = 0.5 * (lo + hi);
                    if along(i, mid).0 >= 0. {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                0.5 * (lo + hi)
            };
            let v = along(i, t.clamp(0., 1.)).1;
            let u = self.u_start + (i as f64 + t) * self.du;
            // Points beside the line win over extensions beyond its ends.
            let rank = if first || last { 1. } else { 0. };
            if best.is_none_or(|(_, bv, br)| (rank, v.abs()) < (br, bv.abs())) {
                best = Some((u, v, rank));
            }
        }
        best.map_or([self.u_start, 0.], |(u, v, _)| [u, v])
    }

    /// True when the line returns to its start within 1.5 increments with
    /// a heading within 0.1 rad (OpenCRG's closed-track utility data).
    pub fn is_closed(&self) -> bool {
        let n = self.nu - 1;
        crate::math::hypot(self.x[n] - self.x[0], self.y[n] - self.y[0]) < 1.5 * self.du
            && angle_difference(self.heading[n], self.heading[0]).abs() < 0.1
    }
}

/// CRGTerrain: a road from an OpenCRG file, with the height, normal and
/// friction queries of ChTerrain and the visual mesh and curves.
#[derive(Clone)]
pub struct CrgTerrain {
    road: CrgRoad,
    functor: Option<super::FrictionFunctor>,
    name: String,
    friction: f32,
    simplified: bool,
    simplify_requested: bool,
    mesh_visualization: bool,
    compiled_quirks: bool,
    post_distance: f64,
    textures: [Option<String>; 3],
}

impl std::fmt::Debug for CrgTerrain {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CrgTerrain")
            .field("name", &self.name)
            .field("friction", &self.friction)
            .field("functor", &self.functor.is_some())
            .field("simplified", &self.simplified)
            .field("post_distance", &self.post_distance)
            .finish_non_exhaustive()
    }
}

/// Distance of the C++ GetNormal finite differences, metres.
pub const CRG_NORMAL_DELTA: f64 = 0.05;
/// Spacing of the curve points, metres.
pub const CRG_CURVE_SPACING: f64 = 3.0;

impl CrgTerrain {
    /// CRGTerrain::Initialize from the bytes of a file and its name (used
    /// for the mesh and curve names, as the file stem). `simplified` and
    /// `mesh_visualization` are SimplifyMesh and UseMeshVisualization; the
    /// simplified mesh keeps five long sections (the edges, ±5 cm and the
    /// line) only when both are set. The compiled class fills those sections
    /// only with mesh visualization (CRGTerrain.cpp:160) but uses them
    /// whenever the mesh is simplified (CRGTerrain.cpp:459), so SimplifyMesh
    /// alone gives it a mesh without vertices; here it gives the full mesh
    /// unless [Self::set_compiled_quirks] is on. None for a file
    /// [CrgRoad::parse] refuses.
    pub fn new(
        bytes: &[u8],
        name: &str,
        simplified: bool,
        mesh_visualization: bool,
    ) -> Option<Self> {
        Some(Self {
            road: CrgRoad::parse(bytes)?,
            functor: None,
            name: name.to_string(),
            friction: 0.8,
            simplified: simplified && mesh_visualization,
            simplify_requested: simplified,
            mesh_visualization,
            compiled_quirks: false,
            post_distance: 0.,
            textures: [None, None, None],
        })
    }

    /// With `on`, SimplifyMesh without mesh visualization gives no mesh, as
    /// the compiled class (CRGTerrain.cpp:160 and 459) does, and the left
    /// and right boundary curves are swapped (CRGTerrain.cpp:390, 394).
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// The setting of [Self::set_compiled_quirks].
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// The decoded road.
    pub fn road(&self) -> &CrgRoad {
        &self.road
    }

    /// SetContactFrictionCoefficient; false (unchanged) unless finite.
    pub fn set_friction(&mut self, friction: f32) -> bool {
        let ok = friction.is_finite();
        if ok {
            self.friction = friction;
        }
        ok
    }

    /// The friction set by [Self::set_friction] (0.8 by default).
    pub fn friction(&self) -> f32 {
        self.friction
    }

    /// ChTerrain::RegisterFrictionFunctor, or None to remove it.
    pub fn register_friction_functor(&mut self, functor: Option<super::FrictionFunctor>) {
        self.functor = functor;
    }

    /// GetCoefficientFriction: the functor's value, else [Self::friction].
    pub fn coefficient_friction(&self, loc: Vec3) -> f32 {
        self.functor.as_ref().map_or(self.friction, |f| f(loc))
    }

    // (u, v) of a world location, clamped to the road.
    fn uv(&self, loc: Vec3) -> [f64; 2] {
        let [u, v] = self.road.xy_to_uv(loc.x, loc.y);
        let [u0, u1] = self.road.u_range();
        let [v0, v1] = self.road.v_range();
        [u.clamp(u0, u1), v.clamp(v0, v1)]
    }

    /// GetHeight: the road height below a location, its (u, v) clamped to the road.
    pub fn height(&self, loc: Vec3) -> f64 {
        let [u, v] = self.uv(loc);
        self.road.uv_to_z(u, v)
    }

    /// GetPoint: the road point of the clamped (u, v).
    pub fn point(&self, loc: Vec3) -> Vec3 {
        let [u, v] = self.uv(loc);
        let [x, y] = self.road.uv_to_xy(u, v);
        Vec3::new(x, y, self.road.uv_to_z(u, v))
    }

    /// GetNormal: the normal of the plane through the heights at the
    /// location and [CRG_NORMAL_DELTA] ahead along X and Y; None where it
    /// points down (the C++ throws).
    pub fn normal(&self, loc: Vec3) -> Option<Vec3> {
        let d = CRG_NORMAL_DELTA;
        let z0 = self.height(loc);
        let zf = self.height(loc + Vec3::new(d, 0., 0.));
        let zl = self.height(loc + Vec3::new(0., d, 0.));
        let n = Vec3::new(d, 0., zf - z0).cross(Vec3::new(0., d, zl - z0));
        (n.z > 0.).then(|| n.normalized())
    }

    /// GetLength.
    pub fn length(&self) -> f64 {
        let [u0, u1] = self.road.u_range();
        u1 - u0
    }

    /// GetWidth.
    pub fn width(&self) -> f64 {
        let [v0, v1] = self.road.v_range();
        v1 - v0
    }

    /// IsPathClosed.
    pub fn is_closed(&self) -> bool {
        self.road.is_closed()
    }

    /// GetStartHeading: the heading at u = 0, radians.
    pub fn start_heading(&self) -> f64 {
        self.road.heading(0.)
    }

    /// GetStartPosition: the road point at (0, 0) and the start heading
    /// about Z.
    pub fn start_position(&self) -> (Vec3, Quat) {
        let [x, y] = self.road.uv_to_xy(0., 0.);
        (
            Vec3::new(x, y, self.road.uv_to_z(0., 0.)),
            Quat::from_axis_angle(Vec3::Z, self.start_heading()),
        )
    }

    // Curve points at u steps of about 3 m along v (GenerateCurves).
    fn curve_points(&self, v: f64, lift: f64) -> Vec<Vec3> {
        let [u0, u1] = self.road.u_range();
        let np = ((u1 / CRG_CURVE_SPACING) as usize).max(2);
        let du = (u1 - u0) / (np - 1) as f64;
        let mut points: Vec<Vec3> = (0..np)
            .map(|i| {
                let u = u0 + i as f64 * du;
                let [x, y] = self.road.uv_to_xy(u, v);
                Vec3::new(x, y, self.road.uv_to_z(u, v) + lift)
            })
            .collect();
        if self.is_closed() {
            points[np - 1] = points[0];
        }
        points
    }

    /// GetRoadCenterLine: points every ~3 m along the middle of the road,
    /// 0.2 m above it.
    pub fn center_line(&self) -> Option<BezierCurve> {
        let [v0, v1] = self.road.v_range();
        BezierCurve::new(self.curve_points(0.5 * (v0 + v1), 0.2), self.is_closed())
    }

    // v of the left (positive v) or right edge; swapped with the compiled
    // quirk.
    fn edge(&self, left: bool) -> f64 {
        let [right_edge, left_edge] = self.road.v_range();
        if left != self.compiled_quirks {
            left_edge
        } else {
            right_edge
        }
    }

    /// GetRoadBoundaryLeft: the left edge (largest v; OpenCRG counts v to
    /// the left). The compiled class takes the start of the v range, the
    /// right edge (CRGTerrain.cpp:390 with m_vbeg the smallest v, :147), so
    /// its left and right curves are swapped; [Self::set_compiled_quirks]
    /// gives that result.
    pub fn boundary_left(&self) -> Option<BezierCurve> {
        BezierCurve::new(self.curve_points(self.edge(true), 0.), false)
    }

    /// GetRoadBoundaryRight: the right edge (smallest v), or the left edge
    /// with the compiled quirk (CRGTerrain.cpp:394).
    pub fn boundary_right(&self) -> Option<BezierCurve> {
        BezierCurve::new(self.curve_points(self.edge(false), 0.), false)
    }

    /// GetMesh (GenerateMesh): a vertex at every u node and long section
    /// (or the five sections of the simplified mesh), two triangles per
    /// cell and UV over [0, 1]²; a closed road repeats its first row last.
    /// None past [MAX_CRG_MESH_VERTICES] vertices, and for the compiled
    /// quirk of [Self::new].
    pub fn mesh(&self) -> Option<ConnectedAsset> {
        if self.compiled_quirks && self.simplify_requested && !self.mesh_visualization {
            return None;
        }
        let [u0, u1] = self.road.u_range();
        let [v0, v1] = self.road.v_range();
        let [du, dv] = self.road.increments();
        let nu = ((u1 - u0) / du) as usize + 1;
        let vs: Vec<f64> = if self.simplified {
            vec![v0, -0.05, 0., 0.05, v1]
        } else {
            let nv = if dv > 0. {
                ((v1 - v0) / dv) as usize + 1
            } else {
                1
            };
            (0..nv).map(|j| v0 + dv * j as f64).collect()
        };
        let nv = vs.len();
        if nu < 2 || nv < 2 || nu.checked_mul(nv)? > MAX_CRG_MESH_VERTICES {
            return None;
        }
        let mut vertices = Vec::with_capacity(nu * nv);
        let mut uv = Vec::with_capacity(nu * nv);
        for i in 0..nu {
            let row = if i == nu - 1 && self.is_closed() {
                0
            } else {
                i
            };
            let u = u0 + du * row as f64;
            for &v in &vs {
                let [x, y] = self.road.uv_to_xy(u, v);
                vertices.push(Vec3::new(x, y, self.road.uv_to_z(u, v)));
                uv.push([(u - u0) / (u1 - u0), (v - v0) / (v1 - v0)]);
            }
        }
        let mut faces = Vec::with_capacity(2 * (nu - 1) * (nv - 1));
        for i in 0..nu - 1 {
            for j in 0..nv - 1 {
                let a = i * nv + j;
                faces.push([a, a + nv, a + 1]);
                faces.push([a + 1, a + nv, a + 1 + nv]);
            }
        }
        let mut asset = ConnectedAsset::new(TriangleMesh::new(vertices, faces).ok()?);
        asset.filename = format!("{}_mesh", self.name);
        asset.uv = uv;
        Some(asset)
    }

    /// SetRoadsidePostDistance, clamped to [0, 100] m as the C++ does.
    pub fn set_post_distance(&mut self, distance: f64) -> bool {
        if distance.is_nan() {
            return false;
        }
        self.post_distance = distance.clamp(0., 100.);
        true
    }

    /// Roadside post positions (SetRoadsidePosts): with a distance of at
    /// least 10 m, a left and right post 0.1 m outside the road every
    /// distance from u = 0, their centres 0.5 m above the road.
    pub fn posts(&self) -> Vec<[Vec3; 2]> {
        if self.post_distance < 10. {
            return Vec::new();
        }
        let n = (self.length() / self.post_distance) as usize;
        let (vl, vr) = (self.width() / 2. + 0.1, -self.width() / 2. - 0.1);
        (0..n)
            .map(|i| {
                let u = self.post_distance * i as f64;
                [vl, vr].map(|v| {
                    let [x, y] = self.road.uv_to_xy(u, v);
                    Vec3::new(x, y, self.road.uv_to_z(u, v) + 0.5)
                })
            })
            .collect()
    }

    /// SetRoadDiffuseTextureFile, SetRoadNormalTextureFile and
    /// SetRoadRoughnessTextureFile (kind 0, 1, 2); false for an empty name
    /// or another kind.
    pub fn set_texture(&mut self, kind: usize, file: &str) -> bool {
        match self.textures.get_mut(kind) {
            Some(slot) if !file.is_empty() => {
                *slot = Some(file.to_string());
                true
            }
            _ => false,
        }
    }

    /// The three texture files.
    pub fn textures(&self) -> &[Option<String>; 3] {
        &self.textures
    }

    /// UseMeshVisualization and SimplifyMesh as given to [Self::new].
    pub fn visualization(&self) -> [bool; 2] {
        [self.mesh_visualization, self.simplified]
    }

    /// ExportMeshPovray: `<name>_mesh.inc` in white.
    pub fn export_mesh_povray(&self) -> Option<(String, String)> {
        let mesh = self.mesh()?;
        let pov = crate::chrono_io::utils::PovMesh {
            vertices: mesh.mesh.vertices(),
            normals: &[],
            faces: mesh.mesh.faces(),
        };
        let text = crate::chrono_io::utils::write_mesh_povray(
            &pov,
            &mesh.filename,
            crate::color::Color::WHITE,
            Vec3::ZERO,
            Quat::IDENTITY,
            false,
        )?;
        Some((format!("{}.inc", mesh.filename), text))
    }

    /// ExportCurvesPovray: the two boundary curves, radius 0.04 m, as
    /// `<name>_left.inc` and `<name>_right.inc`; nothing with mesh
    /// visualization, as the C++ does.
    pub fn export_curves_povray(&self) -> Option<Vec<(String, String)>> {
        if self.mesh_visualization {
            return Some(Vec::new());
        }
        let color = crate::color::Color::new(0.5, 0.8, 0.);
        let mut files = Vec::new();
        for (curve, side) in [
            (self.boundary_left()?, "left"),
            (self.boundary_right()?, "right"),
        ] {
            let name = format!("{}_{side}", self.name);
            files.push((
                format!("{name}.inc"),
                crate::chrono_io::utils::write_curve_povray(&curve, &name, 0.04, color)?,
            ));
        }
        Some(files)
    }

    /// ExportMeshWavefront: the mesh as `<name>_mesh.obj` text.
    pub fn export_mesh_wavefront(&self) -> Option<(String, String)> {
        let mesh = self.mesh()?;
        let name = format!("{}.obj", mesh.filename);
        Some((name, ConnectedAsset::write_wavefront(&[mesh])?))
    }
}

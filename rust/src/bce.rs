//! Boundary condition enforcing (BCE) markers of ChFsiFluidSystemSPH
//! (`src/chrono_fsi/sph/ChFsiFluidSystemSPH.cpp`): the CreatePoints methods
//! for plates, box containers, boxes, spheres, cylinders, cones, annuli and
//! closed meshes in the shape's local frame, and CreateFeaMesh1DBce and
//! CreateFeaMesh2DBce for cables and shells in absolute coordinates.
//!
//! Every generator reproduces the upstream loops: the marker order, the
//! adjusted spacings, the repeats at shared box edges and the accept/reject
//! tests on Cartesian grids. Lengths are full lengths in m; `spacing` is the
//! initial marker spacing `d0` and `layers` the number of BCE layers.
//!
//! Invalid input returns `None`: a length or spacing that is not finite and
//! positive, no layers, a cloud above the marker limit or a scan above
//! [`MAX_CANDIDATES`] grid points. A length shorter than half the spacing in a
//! direction that the upstream code divides by its division count is also
//! rejected. The C++ divides by zero there and returns NaN markers (plate,
//! exterior box, cylinder, cone or annulus height), an empty cloud (annulus
//! wall, exterior Cartesian cylinder radius, Cartesian cone radius, truncated
//! cone height) or only the tip (polar cone height).
//!
//! Where the upstream loops reach a NaN through rounding (a sphere level just
//! above the pole, a cone level with zero radial divisions), the compiled code
//! casts NaN to `int`, which yields the most negative integer on x86-64, and
//! emits nothing for that level. The generators skip such a level too.

use crate::math::Vec3;
use std::{
    cell::Cell,
    f64::consts::{PI, TAU},
};

/// Bound one generated point cloud to 96 MiB.
pub const MAX_CLOUD: usize = 1 << 22;

/// Most markers of a coupling, and of a cloud that a generator makes without
/// [`with_marker_limit`]. A wasm32 instance also holds about 440 bytes of step
/// storage per marker, so there the bound is 2^16 markers.
pub const MAX_MARKERS: usize = if cfg!(target_arch = "wasm32") {
    1 << 16
} else {
    MAX_CLOUD
};

/// Bound on the grid points that an accept/reject generator tests, and on
/// the ray-triangle tests of [`mesh_interior`] (grid points times faces / 4).
pub const MAX_CANDIDATES: u64 = 1 << 28;

/// Most BCE layers of one generator.
pub const MAX_LAYERS: usize = 64;

thread_local! {
    static LIMIT: Cell<usize> = const { Cell::new(MAX_MARKERS) };
}

/// Run `f` with `limit` as the marker limit of every generator (at most
/// [`MAX_CLOUD`]). A caller with a smaller memory budget fails before the cloud
/// grows past it, and a caller that only returns the cloud can go above
/// [`MAX_MARKERS`]. The limit is restored afterwards.
pub fn with_marker_limit<T>(limit: usize, f: impl FnOnce() -> T) -> T {
    let old = LIMIT.replace(limit.min(MAX_CLOUD));
    let out = f();
    LIMIT.set(old);
    out
}

fn full(len: usize) -> bool {
    len >= LIMIT.get()
}

/// `(int)std::round(x)`, or `None` above the marker range or for NaN.
fn iround(x: f64) -> Option<i64> {
    count(x.round())
}

/// An integral `x` as a count, or `None` above the marker range or for NaN.
fn count(x: f64) -> Option<i64> {
    (x.abs() <= MAX_CLOUD as f64).then_some(x as i64)
}

/// `std::max(a, b)` of C++: returns `a` when the comparison fails (NaN).
fn cmax(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

fn valid(lengths: &[f64], layers: usize) -> bool {
    (1..=MAX_LAYERS).contains(&layers) && lengths.iter().all(|x| x.is_finite() && *x > 0.0)
}

/// Checks that a scan of `counts` grid points fits [`MAX_CANDIDATES`].
fn scan(counts: &[i64]) -> Option<()> {
    let total = counts.iter().try_fold(1u64, |acc, &n| {
        acc.checked_mul(u64::try_from(n.max(0)).ok()?)
    })?;
    (total <= MAX_CANDIDATES).then_some(())
}

#[derive(Default)]
struct Cloud(Vec<Vec3>);

impl Cloud {
    fn push(&mut self, x: f64, y: f64, z: f64) -> Option<()> {
        if full(self.0.len()) {
            return None;
        }
        self.0.push(Vec3::new(x, y, z));
        Some(())
    }
}

/// CreatePointsPlate: an XY plate centered at the origin, with later layers
/// along negative Z.
pub fn plate(x: f64, y: f64, spacing: f64, layers: usize) -> Option<Vec<Vec3>> {
    if !valid(&[x, y, spacing], layers) {
        return None;
    }
    let (hx, hy) = (x / 2.0, y / 2.0);
    let (nx, ny) = (iround(hx / spacing)?, iround(hy / spacing)?);
    if nx == 0 || ny == 0 {
        return None;
    }
    scan(&[layers as i64, 2 * nx + 1, 2 * ny + 1])?;
    let (dx, dy) = (hx / nx as f64, hy / ny as f64);
    let mut cloud = Cloud::default();
    for il in 0..layers as i64 {
        for ix in -nx..=nx {
            for iy in -ny..=ny {
                cloud.push(ix as f64 * dx, iy as f64 * dy, (-il) as f64 * spacing)?;
            }
        }
    }
    Some(cloud.0)
}

/// CreatePointsBoxContainer: the selected walls of a box, each a
/// [`plate`] turned outward. For each of X, Y and Z use -1 for the negative
/// face, +1 for the positive face, 2 for both or 0 for neither. Walls come in
/// the upstream order Z-, Z+, X-, X+, Y-, Y+; the X and Y walls are extended
/// over the layers of the walls before them. The quarter turns are exact,
/// where the upstream quaternions leave residuals of about 1e-16 relative.
pub fn box_container(
    size: Vec3,
    faces: [i32; 3],
    spacing: f64,
    layers: usize,
) -> Option<Vec<Vec3>> {
    if !valid(&[size.x, size.y, size.z, spacing], layers)
        || !faces.iter().all(|f| (-1..=2).contains(f))
    {
        return None;
    }
    let mut points = Vec::new();
    let half = size / 2.0;
    let buffer = (2 * (layers - 1)) as f64 * spacing;
    for (axis, x, y) in [
        (2, size.x, size.y),
        (0, size.z + buffer, size.y),
        (1, size.x + buffer, size.z + buffer),
    ] {
        if faces[axis] == 0 {
            continue;
        }
        let wall = plate(x, y, spacing, layers)?;
        for side in [-1, 1] {
            if faces[axis] != 2 && faces[axis] != side {
                continue;
            }
            if full(points.len() + wall.len() - 1) {
                return None;
            }
            let sign = side as f64;
            points.extend(wall.iter().map(|p| match axis {
                0 => Vec3::new(sign * (half.x - p.z), p.y, sign * p.x),
                1 => Vec3::new(p.x, sign * (half.y - p.z), sign * p.y),
                _ => Vec3::new(p.x, -sign * p.y, sign * (half.z - p.z)),
            }));
        }
    }
    Some(points)
}

/// CreatePointsBoxInterior (`exterior` false) or CreatePointsBoxExterior
/// (`exterior` true): a centered box with layers inward from its faces, or
/// outward from them on a box inflated by the layers. An interior box with
/// at most `2 layers` grid points in some direction is filled.
pub fn box_shell(size: Vec3, spacing: f64, layers: usize, exterior: bool) -> Option<Vec<Vec3>> {
    if !valid(&[size.x, size.y, size.z, spacing], layers) {
        return None;
    }
    let s = [size.x, size.y, size.z];
    let mut np = [0i64; 3];
    for i in 0..3 {
        np[i] = 1 + iround(s[i] / spacing)?;
    }
    if exterior && np.contains(&1) {
        return None;
    }
    let delta: [f64; 3] = std::array::from_fn(|i| {
        if np[i] > 1 {
            s[i] / (np[i] - 1) as f64
        } else {
            0.0
        }
    });
    let l = layers as i64;
    let mut cloud = Cloud::default();
    if !exterior && np.iter().any(|&n| n <= 2 * l) {
        scan(&np)?;
        for ix in 0..np[0] {
            let x = -s[0] / 2.0 + ix as f64 * delta[0];
            for iy in 0..np[1] {
                let y = -s[1] / 2.0 + iy as f64 * delta[1];
                for iz in 0..np[2] {
                    cloud.push(x, y, -s[2] / 2.0 + iz as f64 * delta[2])?;
                }
            }
        }
        return Some(cloud.0);
    }
    // The exterior box inflates the grid; the inner faces keep the original
    // spans in the directions of the faces before them.
    let pad = if exterior { l - 1 } else { 0 };
    let big_n = np.map(|n| n + 2 * pad);
    let big_s: [f64; 3] = std::array::from_fn(|i| {
        if exterior {
            s[i] + 2.0 * (layers as f64 - 1.0) * delta[i]
        } else {
            s[i]
        }
    });
    scan(&[
        l,
        2,
        big_n[0] * big_n[1] + big_n[1] * big_n[2] + big_n[2] * big_n[0],
    ])?;
    let at = |len: f64, d: f64, i: i64| -len / 2.0 + i as f64 * d;
    for il in 0..l {
        let ilf = il as f64;
        let (xm, xp) = (
            -big_s[0] / 2.0 + ilf * delta[0],
            big_s[0] / 2.0 - ilf * delta[0],
        );
        for iy in 0..big_n[1] {
            let y = at(big_s[1], delta[1], iy);
            for iz in 0..big_n[2] {
                let z = at(big_s[2], delta[2], iz);
                cloud.push(xm, y, z)?;
                cloud.push(xp, y, z)?;
            }
        }
        let (ym, yp) = (
            -big_s[1] / 2.0 + ilf * delta[1],
            big_s[1] / 2.0 - ilf * delta[1],
        );
        for iz in 0..big_n[2] {
            let z = at(big_s[2], delta[2], iz);
            for ix in 0..np[0] {
                let x = at(s[0], delta[0], ix);
                cloud.push(x, ym, z)?;
                cloud.push(x, yp, z)?;
            }
        }
        let (zm, zp) = (
            -big_s[2] / 2.0 + ilf * delta[2],
            big_s[2] / 2.0 - ilf * delta[2],
        );
        for ix in 0..np[0] {
            let x = at(s[0], delta[0], ix);
            for iy in 0..np[1] {
                let y = at(s[1], delta[1], iy);
                cloud.push(x, y, zm)?;
                cloud.push(x, y, zp)?;
            }
        }
    }
    Some(cloud.0)
}

/// Rings of `count` markers at radius `width` (x and y scale), height `z`.
fn ring(cloud: &mut Cloud, width: f64, z: f64, count: i64, step: f64) -> Option<()> {
    for it in 0..count {
        let theta = it as f64 * step;
        cloud.push(width * theta.cos(), width * theta.sin(), z)?;
    }
    Some(())
}

/// CreatePointsSphereInterior and CreatePointsSphereExterior: spherical
/// layers on polar rings (`polar`) or on a Cartesian grid mirrored in Z. A
/// sphere with fewer radial divisions than layers is filled, and a radius
/// below half the spacing gives no grid markers, as compiled.
///
/// On the grid, the C++ code takes the square root of radius^2 - z^2 at the
/// pole level z = n (radius / n), which rounds above the radius for some
/// radii (0.457 with spacing 0.1): the root is NaN, the interior loop bound
/// casts it to `int` and the pole pair is lost. The exterior sphere loses it
/// the same way where its inflated pole level rounds above the inflated
/// radius (0.48 with spacing 0.1 and one layer). By default the radicand is
/// clamped at zero and the pole pair stays; `compiled_quirks` drops it as
/// compiled.
pub fn sphere(
    radius: f64,
    spacing: f64,
    layers: usize,
    exterior: bool,
    polar: bool,
    compiled_quirks: bool,
) -> Option<Vec<Vec3>> {
    if !valid(&[radius, spacing], layers) {
        return None;
    }
    let l = layers as i64;
    let lf = layers as f64;
    let mut cloud = Cloud::default();
    if polar {
        let (start, count, step) = if exterior {
            (radius, l - 1, spacing)
        } else {
            let fill = iround(radius / spacing)? < l;
            let rad_in = if fill {
                0.0
            } else {
                cmax(radius - (lf - 1.0) * spacing, 0.0)
            };
            let np_r = iround((radius - rad_in) / spacing)?;
            let dr = if np_r == 0 {
                0.0
            } else {
                (radius - rad_in) / np_r as f64
            };
            (rad_in, np_r, dr)
        };
        // Interior rings drop one sample and keep at least one.
        let samples = |x: f64| -> Option<i64> {
            let n = iround(x / spacing)?;
            Some(if exterior { n } else { (n - 1).max(1) })
        };
        for ir in 0..=count {
            let r = start + ir as f64 * step;
            let np_phi = samples(PI * r)?;
            scan(&[np_phi, samples(TAU * r)?.max(1)])?;
            let delta_phi = PI / np_phi as f64;
            for ip in 0..np_phi {
                let phi = ip as f64 * delta_phi;
                let (sphi, cphi) = phi.sin_cos();
                let np_th = samples(TAU * r * sphi)?;
                let delta_th = if np_th > 0 { TAU / np_th as f64 } else { 1.0 };
                ring(&mut cloud, r * sphi, r * cphi, np_th, delta_th)?;
            }
        }
        return Some(cloud.0);
    }

    let mut np = iround(radius / spacing)?;
    if np == 0 {
        return Some(Vec::new());
    }
    let delta = radius / np as f64;
    let mut radius = radius;
    if exterior {
        np += l;
        radius += lf * delta;
    }
    scan(&[np + 1, 2 * np + 1, 2 * np + 1])?;
    for iz in 0..=np {
        let z = iz as f64 * delta;
        let radicand = radius * radius - z * z;
        let radicand = if compiled_quirks {
            radicand
        } else {
            cmax(radicand, 0.0)
        };
        let rz_max = radicand.sqrt();
        if rz_max.is_nan() && !exterior {
            continue;
        }
        let rz_min = if iz >= np - l {
            0.0
        } else {
            cmax(rz_max - lf * delta, 0.0)
        };
        let rz_min2 = rz_min * rz_min;
        let (rz_max2, nq) = if exterior {
            (radicand, np)
        } else {
            (rz_max * rz_max, iround(rz_max / spacing)?)
        };
        for ix in -nq..=nq {
            let x = ix as f64 * delta;
            for iy in -nq..=nq {
                let y = iy as f64 * delta;
                let r2 = x * x + y * y;
                if r2 >= rz_min2 && r2 <= rz_max2 {
                    cloud.push(x, y, z)?;
                    cloud.push(x, y, -z)?;
                }
            }
        }
    }
    Some(cloud.0)
}

/// CreatePointsCylinderInterior and CreatePointsCylinderExterior: a
/// cylinder along Z, centered at the origin, with side layers on polar rings
/// (`polar`) or on a Cartesian grid, and `layers` cap layers at each end. An
/// interior cylinder with fewer radial divisions than layers, or fewer than
/// `2 layers` axial divisions, is filled. The exterior side wall extends over
/// the cap layers.
pub fn cylinder(
    radius: f64,
    height: f64,
    spacing: f64,
    layers: usize,
    exterior: bool,
    polar: bool,
) -> Option<Vec<Vec3>> {
    if !valid(&[radius, height, spacing], layers) {
        return None;
    }
    let l = layers as i64;
    let lf = layers as f64;
    let mut np_h = iround(height / spacing)?;
    if np_h == 0 {
        return None;
    }
    let delta_h = height / np_h as f64;
    let mut cloud = Cloud::default();
    let column = |cloud: &mut Cloud, x: f64, y: f64, height: f64, np_h: i64| -> Option<()> {
        for iz in 0..=np_h {
            cloud.push(x, y, -height / 2.0 + iz as f64 * delta_h)?;
        }
        Some(())
    };
    // Cap layers: z runs from the end inward (interior) or outward (exterior).
    let caps = |cloud: &mut Cloud, x: f64, y: f64, height: f64| -> Option<()> {
        for iz in 0..l {
            let z = if exterior {
                -height / 2.0 + iz as f64 * delta_h
            } else {
                height / 2.0 - iz as f64 * delta_h
            };
            cloud.push(x, y, -z)?;
            cloud.push(x, y, z)?;
        }
        Some(())
    };
    let np_r0 = iround(radius / spacing)?;
    if exterior {
        np_h += 2 * (l - 1);
        let height = height + (2 * (l - 1)) as f64 * delta_h;
        if polar {
            for ir in 0..l {
                let r = radius + ir as f64 * spacing;
                let np_th = iround(TAU * r / spacing)?;
                scan(&[np_th, np_h + 1])?;
                let delta_th = if np_th > 0 { TAU / np_th as f64 } else { 1.0 };
                for it in 0..np_th {
                    let theta = it as f64 * delta_th;
                    column(&mut cloud, r * theta.cos(), r * theta.sin(), height, np_h)?;
                }
            }
            let delta_r = radius / np_r0 as f64;
            for ir in 0..np_r0 {
                let r = ir as f64 * delta_r;
                let np_th = iround(TAU * r / spacing)?.max(1);
                let delta_th = TAU / np_th as f64;
                for it in 0..np_th {
                    let theta = it as f64 * delta_th;
                    caps(&mut cloud, r * theta.cos(), r * theta.sin(), height)?;
                }
            }
            return Some(cloud.0);
        }
        if np_r0 == 0 {
            return None;
        }
        let delta_r = radius / np_r0 as f64;
        let np_r = np_r0 + l;
        let tol = 1e-6 * delta_r;
        let rad_min = radius - tol;
        let rad_max = radius + lf * delta_r - tol;
        let (r_min2, r_max2) = (rad_min * rad_min, rad_max * rad_max);
        scan(&[2 * np_r + 1, 2 * np_r + 1])?;
        for ix in -np_r..=np_r {
            let x = ix as f64 * delta_r;
            for iy in -np_r..=np_r {
                let y = iy as f64 * delta_r;
                let r2 = x * x + y * y;
                if r2 >= r_min2 && r2 <= r_max2 {
                    column(&mut cloud, x, y, height, np_h)?;
                }
                if r2 < r_min2 {
                    caps(&mut cloud, x, y, height)?;
                }
            }
        }
        return Some(cloud.0);
    }

    let fill = np_r0 < l || np_h < 2 * l;
    if polar {
        let rad_min = if fill {
            0.0
        } else {
            cmax(radius - (lf - 1.0) * spacing, 0.0)
        };
        let np_r = iround((radius - rad_min) / spacing)?;
        let delta_r = if np_r == 0 {
            0.0
        } else {
            (radius - rad_min) / np_r as f64
        };
        for ir in 0..=np_r {
            let r = rad_min + ir as f64 * delta_r;
            let np_th = (iround(TAU * r / spacing)? - 1).max(1);
            scan(&[np_th, np_h + 1])?;
            let delta_th = TAU / np_th as f64;
            for it in 0..np_th {
                let theta = it as f64 * delta_th;
                // A one-ulp change at π/4 can alter the implicit wheel pressure solve.
                let (sin, cos) = crate::math::turn_sin_cos(theta);
                column(&mut cloud, r * cos, r * sin, height, np_h)?;
            }
        }
        if !fill {
            let np_r = iround(rad_min / spacing)?;
            let delta_r = if np_r == 0 {
                0.0
            } else {
                rad_min / np_r as f64
            };
            for ir in 0..np_r {
                let r = ir as f64 * delta_r;
                let np_th = (iround(TAU * r / spacing)? - 1).max(1);
                let delta_th = TAU / np_th as f64;
                for it in 0..np_th {
                    let theta = it as f64 * delta_th;
                    let (sin, cos) = crate::math::turn_sin_cos(theta);
                    caps(&mut cloud, r * cos, r * sin, height)?;
                }
            }
        }
        return Some(cloud.0);
    }
    let delta_r = if np_r0 == 0 {
        0.0
    } else {
        radius / np_r0 as f64
    };
    let r_min = if fill {
        0.0
    } else {
        cmax(radius - lf * delta_r, 0.0)
    };
    let (r_min2, r_max2) = (r_min * r_min, radius * radius);
    scan(&[2 * np_r0 + 1, 2 * np_r0 + 1])?;
    for ix in -np_r0..=np_r0 {
        let x = ix as f64 * delta_r;
        for iy in -np_r0..=np_r0 {
            let y = iy as f64 * delta_r;
            let r2 = x * x + y * y;
            if r2 >= r_min2 && r2 <= r_max2 {
                column(&mut cloud, x, y, height, np_h)?;
            }
            if !fill && r2 < r_min2 {
                caps(&mut cloud, x, y, height)?;
            }
        }
    }
    Some(cloud.0)
}

/// CreatePointsTruncatedConeInterior and CreatePointsTruncatedConeExterior
/// (CreatePointsConeInterior and CreatePointsConeExterior for `tip_radius`
/// 0): a cone along Z with its base of radius `radius` at z = 0 and its tip
/// of radius `tip_radius` at z = `height`.
///
/// Interior: on polar rings, `layers` layers inward from the side up to one
/// spacing below the tip, filled over the top `layers` levels, plus the tip
/// point of a true cone (a level with no radial division is skipped, as
/// compiled); on the grid, the side layers of every level. Neither closes the
/// base (the upstream code leaves the cap as a TODO).
///
/// Exterior: side layers offset along the normal of the side surface, and
/// cap layers below the base and, for a truncated cone, above the tip.
///
/// The tip radius must lie in [0, `radius`).
pub fn cone(
    radius: f64,
    tip_radius: f64,
    height: f64,
    spacing: f64,
    layers: usize,
    exterior: bool,
    polar: bool,
) -> Option<Vec<Vec3>> {
    if !valid(&[radius, height, spacing], layers)
        || !(tip_radius.is_finite() && tip_radius >= 0.0)
        || tip_radius >= radius
    {
        return None;
    }
    let l = layers as i64;
    let lf = layers as f64;
    let np_h = iround(height / spacing)?;
    if np_h == 0 {
        return None;
    }
    let delta_h = height / np_h as f64;
    let mut cloud = Cloud::default();
    let rings = |cloud: &mut Cloud, r: f64, z: f64, np_th: i64| -> Option<()> {
        ring(cloud, r, z, np_th, TAU / np_th as f64)
    };
    if !exterior {
        let level = |z: f64| tip_radius + (radius - tip_radius) * (height - z) / height;
        if polar {
            for iz in 0..np_h {
                let z = iz as f64 * delta_h;
                let rad_out = level(z);
                let rad_in = if iz >= np_h - l {
                    0.0
                } else {
                    cmax(rad_out - lf * spacing, 0.0)
                };
                let np_r = iround((rad_out - rad_in) / spacing)?;
                if np_r == 0 {
                    continue;
                }
                let delta_r = (rad_out - rad_in) / np_r as f64;
                for ir in 0..=np_r {
                    let r = rad_in + ir as f64 * delta_r;
                    let np_th = iround(TAU * r / spacing)?;
                    rings(&mut cloud, r, z, np_th)?;
                }
            }
            if tip_radius < f64::EPSILON {
                cloud.push(0.0, 0.0, height)?;
            }
            return Some(cloud.0);
        }
        let np_r = iround(radius / spacing)?;
        if np_r == 0 {
            return None;
        }
        let delta_r = radius / np_r as f64;
        scan(&[np_h + 1, 2 * np_r + 1, 2 * np_r + 1])?;
        for iz in 0..=np_h {
            let z = iz as f64 * delta_h;
            let rad_out = level(z);
            let rad_in = cmax(rad_out - lf * spacing, 0.0);
            let (r_out2, r_in2) = (rad_out * rad_out, rad_in * rad_in);
            for ix in -np_r..=np_r {
                let x = ix as f64 * delta_r;
                for iy in -np_r..=np_r {
                    let y = iy as f64 * delta_r;
                    let r2 = x * x + y * y;
                    if r2 >= r_in2 && r2 <= r_out2 {
                        cloud.push(x, y, z)?;
                    }
                }
            }
        }
        return Some(cloud.0);
    }

    let k = (radius - tip_radius) / height;
    let sk = (1.0 + k * k).sqrt();
    let dr = spacing * sk;
    let tip_cap = tip_radius > 0.0;
    let z_ext = (l - 1) as f64 * delta_h;
    let z_top = |il: i64| {
        if tip_cap {
            height + z_ext
        } else {
            height + il as f64 * dr / k
        }
    };
    if polar {
        for il in 0..l {
            let z_bot = -z_ext;
            let z_max = z_top(il);
            let np_g = iround((z_max - z_bot) * sk / spacing)?.max(1);
            let delta_z = (z_max - z_bot) / np_g as f64;
            for iz in 0..=np_g {
                let z = z_bot + iz as f64 * delta_z;
                let r = cmax(radius - k * z + il as f64 * dr, 0.0);
                let np_th = iround(TAU * r / spacing)?.max(1);
                rings(&mut cloud, r, z, np_th)?;
            }
        }
        let cap = |cloud: &mut Cloud, z: f64| -> Option<()> {
            let r_cap = radius - k * z;
            if r_cap <= 0.0 {
                return Some(());
            }
            let np_r = iround(r_cap / spacing)?.max(1);
            let delta_r = r_cap / np_r as f64;
            for ir in 0..np_r {
                let r = ir as f64 * delta_r;
                let np_th = iround(TAU * r / spacing)?.max(1);
                rings(cloud, r, z, np_th)?;
            }
            Some(())
        };
        for il in 0..l {
            cap(&mut cloud, (-il) as f64 * delta_h)?;
            if tip_cap {
                cap(&mut cloud, height + il as f64 * delta_h)?;
            }
        }
        return Some(cloud.0);
    }
    let np_r = iround(radius / spacing)?;
    if np_r == 0 {
        return None;
    }
    let delta_r = radius / np_r as f64;
    let r_ext = cmax(radius + k * z_ext, tip_radius - k * z_ext) + lf * dr;
    let np_r = count((r_ext / delta_r).ceil())? + 1;
    let tol = 1e-6 * spacing;
    let d_max = lf * spacing - tol;
    let iz_min = -(l - 1);
    let iz_max = count((z_top(l - 1) / delta_h + 1e-6).floor())?;
    scan(&[iz_max - iz_min + 1, 2 * np_r + 1, 2 * np_r + 1])?;
    for iz in iz_min..=iz_max {
        let z = iz as f64 * delta_h;
        for ix in -np_r..=np_r {
            let x = ix as f64 * delta_r;
            for iy in -np_r..=np_r {
                let y = iy as f64 * delta_r;
                let r = (x * x + y * y).sqrt();
                let d_side = (r - (radius - k * z)) / sk;
                let d_base = -z;
                let d_tip = if tip_cap { z - height } else { -1.0 };
                let largest = cmax(cmax(d_side, d_base), d_tip);
                if largest >= -tol
                    && d_side < d_max
                    && d_base <= z_ext + tol
                    && d_tip <= z_ext + tol
                {
                    cloud.push(x, y, z)?;
                }
            }
        }
    }
    Some(cloud.0)
}

/// CreatePointsCylinderAnnulus: the solid between two coaxial cylinders
/// along Z, centered at the origin, on polar rings or a Cartesian grid. The
/// inner radius may be zero.
pub fn annulus(
    inner: f64,
    outer: f64,
    height: f64,
    spacing: f64,
    polar: bool,
) -> Option<Vec<Vec3>> {
    if !valid(&[outer, height, spacing], 1) || !(inner.is_finite() && (0.0..outer).contains(&inner))
    {
        return None;
    }
    let hheight = height / 2.0;
    let np_h = iround(hheight / spacing)?;
    let np_r = iround(if polar { outer - inner } else { outer } / spacing)?;
    if np_h == 0 || np_r == 0 {
        return None;
    }
    let delta_h = hheight / np_h as f64;
    let mut cloud = Cloud::default();
    let column = |cloud: &mut Cloud, x: f64, y: f64| -> Option<()> {
        for iz in -np_h..=np_h {
            cloud.push(x, y, iz as f64 * delta_h)?;
        }
        Some(())
    };
    if polar {
        let delta_r = (outer - inner) / np_r as f64;
        for ir in 0..=np_r {
            let r = inner + ir as f64 * delta_r;
            let np_th = iround(TAU * r / spacing)?;
            scan(&[np_th, 2 * np_h + 1])?;
            let delta_th = TAU / np_th as f64;
            for it in 0..np_th {
                let theta = it as f64 * delta_th;
                column(&mut cloud, r * theta.cos(), r * theta.sin())?;
            }
        }
        return Some(cloud.0);
    }
    let delta_r = outer / np_r as f64;
    let (r_in2, r_out2) = (inner * inner, outer * outer);
    scan(&[2 * np_r + 1, 2 * np_r + 1])?;
    for ix in -np_r..=np_r {
        let x = ix as f64 * delta_r;
        for iy in -np_r..=np_r {
            let y = iy as f64 * delta_r;
            let r2 = x * x + y * y;
            if r2 >= r_in2 && r2 <= r_out2 {
                column(&mut cloud, x, y)?;
            }
        }
    }
    Some(cloud.0)
}

/// Vcross of ChVector3.h, term by term.
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    )
}

/// Vdot of ChVector3.h.
fn dot(a: Vec3, b: Vec3) -> f64 {
    a.x * b.x + a.y * b.y + a.z * b.z
}

/// ChVector3::GetNormalized: scaled by the reciprocal length, positive X
/// below the smallest normal length.
fn unit(v: Vec3) -> Vec3 {
    let length = dot(v, v).sqrt();
    if length < f64::MIN_POSITIVE {
        Vec3::X
    } else {
        v * (1.0 / length)
    }
}

/// Merge distance of RepairDuplicateVertices in CreatePointsMesh (m).
const MERGE_DISTANCE: f64 = 1e-9;

/// ChTriangleMeshConnected::RepairDuplicateVertices(1e-9): each vertex closer
/// than 1e-9 m to a vertex already kept is replaced by the first such kept
/// vertex. Returns the kept vertices and the kept index of every vertex. A
/// hash grid of cells twice the merge distance replaces the upstream scan of
/// all kept vertices; the first match in that scan is the smallest kept
/// index, so the result is the same. `None` for a coordinate above 2e9 m,
/// whose cell index would not fit.
fn merge_vertices(vertices: &[Vec3]) -> Option<(Vec<Vec3>, Vec<usize>)> {
    let cell = |v: Vec3| -> Option<[i64; 3]> {
        let c = [v.x, v.y, v.z].map(|x| (x / (2.0 * MERGE_DISTANCE)).floor());
        c.iter()
            .all(|x| x.abs() < 1e18)
            .then(|| c.map(|x| x as i64))
    };
    let mut cells: std::collections::HashMap<[i64; 3], Vec<usize>> = Default::default();
    let mut kept: Vec<Vec3> = Vec::new();
    let mut map = Vec::with_capacity(vertices.len());
    for &v in vertices {
        let c = cell(v)?;
        let mut first = None::<usize>;
        for d in 0..27 {
            let key = [c[0] + d % 3 - 1, c[1] + d / 3 % 3 - 1, c[2] + d / 9 - 1];
            for &j in cells.get(&key).into_iter().flatten() {
                let e = v - kept[j];
                if dot(e, e) < MERGE_DISTANCE * MERGE_DISTANCE && first.is_none_or(|f| j < f) {
                    first = Some(j);
                }
            }
        }
        map.push(first.unwrap_or_else(|| {
            kept.push(v);
            cells.entry(c).or_default().push(kept.len() - 1);
            kept.len() - 1
        }));
    }
    Some((kept, map))
}

/// CreatePointsMesh: the points of a grid of the given spacing, from the
/// minimum corner of the bounding box, that lie inside a closed triangle
/// mesh. A point is inside when two rays from it (nudged by 1e-9 m) both
/// cross the mesh an odd number of times (Moller-Trumbore, no culling).
/// The grid coordinates accumulate `spacing` as the upstream loops do.
/// Faces index `vertices`. As upstream, vertices within 1e-9 m of an earlier
/// vertex are first merged into it (RepairDuplicateVertices), which can move
/// the bounding box and the faces by up to 1e-9 m.
pub fn mesh_interior(vertices: &[Vec3], faces: &[[usize; 3]], spacing: f64) -> Option<Vec<Vec3>> {
    if !(spacing.is_finite() && spacing > 0.0)
        || vertices.is_empty()
        || !vertices.iter().all(|v| v.is_finite())
        || faces.iter().flatten().any(|&i| i >= vertices.len())
    {
        return None;
    }
    let (vertices, map) = merge_vertices(vertices)?;
    let faces: Vec<[usize; 3]> = faces.iter().map(|f| f.map(|i| map[i])).collect();
    let (lo, hi) = vertices.iter().fold(
        (Vec3::splat(f64::MAX), Vec3::splat(-f64::MAX)),
        |(lo, hi), &v| (lo.min(v), hi.max(v)),
    );
    // The loops accumulate `spacing`: it must advance the largest coordinate
    // (the C++ loops never end otherwise).
    let big = lo.norm_inf().max(hi.norm_inf());
    if big + spacing == big {
        return None;
    }
    let count = |a: f64, b: f64| ((b - a) / spacing).ceil() + 1.0;
    let cells = count(lo.x, hi.x) * count(lo.y, hi.y) * count(lo.z, hi.z);
    let work = cells * faces.len().max(1) as f64;
    if work.is_nan() || work > 4.0 * MAX_CANDIDATES as f64 {
        return None;
    }
    const EPSI: f64 = 1e-6;
    let rays = [Vec3::new(5.0, 0.5, 0.25), Vec3::new(-3.0, 0.7, 10.0)];
    let hits = |origin: Vec3, dir: Vec3, v1: Vec3, e1: Vec3, e2: Vec3| -> bool {
        let pvec = cross(dir, e2);
        let det = dot(e1, pvec);
        if det > -EPSI && det < EPSI {
            return false;
        }
        let inv_det = 1.0 / det;
        let tvec = origin - v1;
        let uu = dot(tvec, pvec) * inv_det;
        if uu < 0.0 || uu > 1.0 {
            return false;
        }
        let qvec = cross(tvec, e1);
        let vv = dot(dir, qvec) * inv_det;
        if vv < 0.0 || uu + vv > 1.0 {
            return false;
        }
        dot(e2, qvec) * inv_det > EPSI
    };
    let mut cloud = Cloud::default();
    let mut x = lo.x;
    while x < hi.x {
        let mut y = lo.y;
        while y < hi.y {
            let mut z = lo.z;
            while z < hi.z {
                let origin = Vec3::new(x + 1e-9, y + 1e-9, z + 1e-9);
                let mut counter = [0u32; 2];
                for f in &faces {
                    let v1 = vertices[f[0]];
                    let e1 = vertices[f[1]] - v1;
                    let e2 = vertices[f[2]] - v1;
                    for (c, &dir) in counter.iter_mut().zip(&rays) {
                        *c += u32::from(hits(origin, dir, v1, e1, e2));
                    }
                }
                if counter.iter().all(|c| c % 2 == 1) {
                    cloud.push(x, y, z)?;
                }
                z += spacing;
            }
            y += spacing;
        }
        x += spacing;
    }
    Some(cloud.0)
}

/// A BCE marker of a cable or shell: absolute position, the coordinates of
/// the marker on its element and the element index.
///
/// On a cable segment the coordinates are the segment parameter t in [0, 1]
/// and the offsets along the cross-section axes (m); on a triangle, the first
/// two barycentric coordinates and the offset along the normal (m).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlexMarker {
    pub position: Vec3,
    pub coords: Vec3,
    pub element: usize,
}

/// One contact segment of a cable: its two node indices and whether it owns
/// each node, so that a node shared by two segments gets markers once.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CableSegment {
    pub nodes: [usize; 2],
    pub owns: [bool; 2],
}

/// One contact triangle of a shell: its node indices, whether it owns each
/// node, and whether it owns each edge (edge i joins nodes i and i + 1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ShellTriangle {
    pub nodes: [usize; 3],
    pub owns_node: [bool; 3],
    pub owns_edge: [bool; 3],
}

/// BcePatternMesh1D: the cross section of a cable, a full square of
/// `layers` x `layers` markers or a star without the corners.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CablePattern {
    Full,
    Star,
}

/// BcePatternMesh2D: the layers along the normal of a shell, centered on the
/// mid-surface or on one side of it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShellPattern {
    Centered,
    Outward,
    Inward,
}

/// GetOrthogonalAxes of ChFsiFluidSystemSPH.cpp: the Y and Z axes of a frame
/// with X along the unit vector `x`, from the world Y axis (world X when `x`
/// is within 0.9 of Y).
pub fn orthogonal_axes(x: Vec3) -> (Vec3, Vec3) {
    let tmp = if x.y > 0.9 || x.y < -0.9 {
        Vec3::X
    } else {
        Vec3::Y
    };
    let z = unit(cross(x, tmp));
    (cross(z, x), z)
}

/// GetProjectedAxes: Y along the part of `n` normal to the unit vector `x`,
/// or [`orthogonal_axes`] when that part is shorter than 1e-3.
pub fn projected_axes(x: Vec3, n: Vec3) -> (Vec3, Vec3) {
    let n_perp = n - dot(n, x) * x;
    let len = dot(n_perp, n_perp).sqrt();
    if len < 1e-3 {
        return orthogonal_axes(x);
    }
    let y = n_perp * (1.0 / len);
    (y, cross(x, y))
}

fn hermite_or_line(p0: Vec3, p1: Vec3, tangents: Option<(Vec3, Vec3)>, t: f64) -> (Vec3, Vec3) {
    let Some((t0, t1)) = tangents else {
        return (p0 * (1.0 - t) + p1 * t, p1 - p0);
    };
    let t2 = t * t;
    let t3 = t2 * t;
    let a0 = 2.0 * t3 - 3.0 * t2 + 1.0;
    let a1 = -2.0 * t3 + 3.0 * t2;
    let b0 = t3 - 2.0 * t2 + t;
    let b1 = t3 - t2;
    let a0d = 6.0 * t2 - 6.0 * t;
    let a1d = -6.0 * t2 + 6.0 * t;
    let b0d = 3.0 * t2 - 4.0 * t + 1.0;
    let b1d = 3.0 * t2 - 2.0 * t;
    (
        p0 * a0 + p1 * a1 + t0 * b0 + t1 * b1,
        p0 * a0d + p1 * a1d + t0 * b0d + t1 * b1d,
    )
}

/// CreateFeaMesh1DBce: markers along each cable segment at a spacing no
/// coarser than `spacing` (ceil(length / spacing) divisions), each with a
/// `layers` x `layers` cross section (or a star) at half-spacing offsets.
/// The cross-section axes follow the segment reference normal
/// ([`orthogonal_axes`] of the initial segment). With `average_directions`
/// (NodeDirectionsMode::AVERAGE) the segment is a cubic Hermite curve whose
/// node tangents are the averaged unit segment directions times the segment
/// length; otherwise it is straight. `remove_center` drops the central marker
/// of an odd cross section. Segments of zero length are rejected.
pub fn cable(
    nodes: &[Vec3],
    segments: &[CableSegment],
    average_directions: bool,
    pattern: CablePattern,
    remove_center: bool,
    spacing: f64,
    layers: usize,
) -> Option<Vec<FlexMarker>> {
    if !valid(&[spacing], layers)
        || !nodes.iter().all(|p| p.is_finite())
        || segments.iter().any(|s| {
            s.nodes.iter().any(|&i| i >= nodes.len()) || nodes[s.nodes[0]] == nodes[s.nodes[1]]
        })
    {
        return None;
    }
    let mut dir = Vec::new();
    if average_directions {
        dir.try_reserve_exact(nodes.len()).ok()?;
        dir.resize(nodes.len(), Vec3::ZERO);
        for s in segments {
            let d = unit(nodes[s.nodes[1]] - nodes[s.nodes[0]]);
            dir[s.nodes[0]] += d;
            dir[s.nodes[1]] += d;
        }
        for d in &mut dir {
            *d = unit(*d);
        }
    }
    let l = layers as i64;
    let mut out = Vec::new();
    // A cross section without markers (one layer without its center) gives none.
    if remove_center && layers == 1 {
        return Some(out);
    }
    for (id, s) in segments.iter().enumerate() {
        let (p0, p1) = (nodes[s.nodes[0]], nodes[s.nodes[1]]);
        let len = dot(p1 - p0, p1 - p0).sqrt();
        let normal = orthogonal_axes(unit(p1 - p0)).0;
        let n = count((len / spacing).ceil())?;
        scan(&[n + 1, l * l])?;
        let tangents = average_directions.then(|| (dir[s.nodes[0]] * len, dir[s.nodes[1]] * len));
        for i in 0..=n {
            if (i == 0 && !s.owns[0]) || (i == n && !s.owns[1]) {
                continue;
            }
            let t = i as f64 / n as f64;
            let (p, d) = hermite_or_line(p0, p1, tangents, t);
            let (y_dir, z_dir) = projected_axes(unit(d), normal);
            for j in (-l + 1..=l - 1).step_by(2) {
                for k in (-l + 1..=l - 1).step_by(2) {
                    if (remove_center && j == 0 && k == 0)
                        || (pattern == CablePattern::Star && j.abs() + k.abs() > l)
                    {
                        continue;
                    }
                    let y_val = j as f64 * spacing / 2.0;
                    let z_val = k as f64 * spacing / 2.0;
                    if full(out.len()) {
                        return None;
                    }
                    out.push(FlexMarker {
                        position: p + y_val * y_dir + z_val * z_dir,
                        coords: Vec3::new(t, y_val, z_val),
                        element: id,
                    });
                }
            }
        }
    }
    Some(out)
}

/// CreateFeaMesh2DBce: markers on a uniform barycentric grid of each
/// triangle, with the median of ceil(edge / spacing) divisions on every edge,
/// in layers at half-spacing offsets along the normal (P1 - P0) x (P2 - P1).
/// `Centered` puts `layers` layers around the mid-surface (`remove_center`
/// drops the mid-surface layer), `Outward` and `Inward` put `2 layers - 1`
/// half-spacing levels on one side, the mid-surface included. Ownership flags
/// keep shared nodes and edges once. Degenerate triangles are rejected.
/// The node directions of the upstream code do not enter this function.
pub fn shell(
    nodes: &[Vec3],
    triangles: &[ShellTriangle],
    pattern: ShellPattern,
    remove_center: bool,
    spacing: f64,
    layers: usize,
) -> Option<Vec<FlexMarker>> {
    if !valid(&[spacing], layers) || !nodes.iter().all(|p| p.is_finite()) {
        return None;
    }
    let l = layers as i64;
    let (m_start, m_end, remove_center) = match pattern {
        ShellPattern::Inward => (-2 * (l - 1), 0, false),
        ShellPattern::Centered => (-(l - 1), l - 1, remove_center),
        ShellPattern::Outward => (0, 2 * (l - 1), false),
    };
    let mut out = Vec::new();
    // Centered with one layer and without its center has no levels.
    if remove_center && m_start == 0 && m_end == 0 {
        return Some(out);
    }
    for (id, tri) in triangles.iter().enumerate() {
        if tri.nodes.iter().any(|&i| i >= nodes.len()) {
            return None;
        }
        let [p0, p1, p2] = tri.nodes.map(|i| nodes[i]);
        let normal = cross(p1 - p0, p2 - p1);
        let length = dot(normal, normal).sqrt();
        if length.is_nan() || length < f64::MIN_POSITIVE {
            return None;
        }
        let normal = normal * (1.0 / length);
        let edge = |a: Vec3, b: Vec3| {
            let e = a - b;
            (dot(e, e).sqrt() / spacing).ceil()
        };
        let (n0, n1, n2) = (edge(p2, p1), edge(p0, p2), edge(p1, p0));
        let n = count(n0.min(n1).max(n0.max(n1).min(n2)))?;
        scan(&[n + 1, n + 1, m_end - m_start + 1])?;
        let inv = 1.0 / n as f64;
        for i in 0..=n {
            if (i == n && !tri.owns_node[0]) || (i == 0 && !tri.owns_edge[1]) {
                continue;
            }
            for j in 0..=n - i {
                let k = n - i - j;
                if (j == n && !tri.owns_node[1])
                    || (j == 0 && !tri.owns_edge[2])
                    || (k == n && !tri.owns_node[2])
                    || (k == 0 && !tri.owns_edge[0])
                {
                    continue;
                }
                let lambda = Vec3::new(i as f64, j as f64, k as f64) * inv;
                let p = lambda.x * p0 + lambda.y * p1 + lambda.z * p2;
                for m in (m_start..=m_end).step_by(2) {
                    if remove_center && m == 0 {
                        continue;
                    }
                    let z_val = m as f64 * spacing / 2.0;
                    if full(out.len()) {
                        return None;
                    }
                    out.push(FlexMarker {
                        position: p + z_val * normal,
                        coords: Vec3::new(lambda.x, lambda.y, z_val),
                        element: id,
                    });
                }
            }
        }
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIZE: Vec3 = Vec3::new(2.0, 2.0, 2.0);

    #[test]
    fn plate_and_selected_walls() {
        let plate = plate(2.0, 4.0, 1.0, 2).unwrap();
        assert_eq!(plate.len(), 30);
        assert_eq!(plate[0], Vec3::new(-1.0, -2.0, 0.0));
        assert_eq!(plate[29], Vec3::new(1.0, 2.0, -1.0));
        let walls = box_container(SIZE, [1, 0, -1], 1.0, 2).unwrap();
        assert_eq!(walls.len(), 18 + 30);
        assert!(walls[..18].iter().all(|p| p.z <= -1.0));
        assert!(walls[18..].iter().all(|p| p.x >= 1.0));
        assert_eq!(walls[18], Vec3::new(1.0, -1.0, -2.0));
        let both = box_container(SIZE, [0, 2, 0], 1.0, 2).unwrap();
        assert_eq!(both.len(), 100);
        assert!(both.iter().all(|p| p.y.abs() >= 1.0));
    }

    #[test]
    fn filled_box_and_shared_face_samples() {
        let thin = box_shell(SIZE, 1.0, 2, false).unwrap();
        assert_eq!(thin.len(), 27);
        assert!(thin.contains(&Vec3::ZERO));
        let shell = box_shell(SIZE, 1.0, 1, false).unwrap();
        assert_eq!(shell.len(), 54);
        assert!(!shell.contains(&Vec3::ZERO));
        let outside = box_shell(SIZE, 1.0, 2, true).unwrap();
        assert!(outside.contains(&SIZE));
        assert!(outside
            .iter()
            .all(|p| p.x.abs().max(p.y.abs()).max(p.z.abs()) >= 1.0));
    }

    #[test]
    fn polar_shells_lie_on_their_radii() {
        let polar = sphere(1.0, 1.0, 1, false, true, false).unwrap();
        assert!(polar.iter().all(|p| (p.norm() - 1.0).abs() < 1e-12));
        let rings = sphere(1.0, 1.0, 2, true, true, false).unwrap();
        assert!(rings.iter().all(|p| {
            let r = p.norm();
            (r - 1.0).abs() < 1e-12 || (r - 2.0).abs() < 1e-12
        }));
        let side = cylinder(0.5, 1.0, 0.1, 1, true, true).unwrap();
        assert!(side
            .iter()
            .all(|p| (crate::math::hypot(p.x, p.y) - 0.5).abs() < 1e-12 || p.z.abs() == 0.5));
    }

    #[test]
    fn mesh_interior_of_a_cube() {
        let v: Vec<Vec3> = (0..8)
            .map(|i| Vec3::new((i & 1) as f64, ((i >> 1) & 1) as f64, ((i >> 2) & 1) as f64))
            .collect();
        let f = [
            [0, 2, 1],
            [1, 2, 3],
            [4, 5, 6],
            [5, 7, 6],
            [0, 1, 4],
            [1, 5, 4],
            [2, 6, 3],
            [3, 6, 7],
            [0, 4, 2],
            [2, 4, 6],
            [1, 3, 5],
            [3, 7, 5],
        ];
        let p = mesh_interior(&v, &f, 0.25).unwrap();
        // Grid points on the faces may fall either way; the center is inside.
        assert!(p.len() <= 64 && p.contains(&Vec3::splat(0.5)));
        assert!(p.iter().all(|p| p.all_lt(Vec3::splat(1.0))));
    }

    #[test]
    fn flex_markers_cover_owned_nodes_once() {
        let nodes = [Vec3::ZERO, Vec3::X, Vec3::new(2.0, 0.0, 0.0)];
        let segments = [
            CableSegment {
                nodes: [0, 1],
                owns: [true, true],
            },
            CableSegment {
                nodes: [1, 2],
                owns: [false, true],
            },
        ];
        let m = cable(&nodes, &segments, false, CablePattern::Full, false, 0.5, 1).unwrap();
        assert_eq!(m.len(), 5);
        assert_eq!(m[3].element, 1);
        assert_eq!(m[4].position, Vec3::new(2.0, 0.0, 0.0));
        let tri = ShellTriangle {
            nodes: [0, 1, 2],
            owns_node: [true; 3],
            owns_edge: [true; 3],
        };
        let nodes = [Vec3::ZERO, Vec3::X, Vec3::Y];
        let m = shell(&nodes, &[tri], ShellPattern::Outward, true, 0.5, 2).unwrap();
        // Six grid points (n = 2) at the levels 0 and 1 spacing; Outward
        // keeps the mid-surface.
        assert_eq!(m.len(), 12);
        assert!(m.iter().all(|m| m.position.z >= 0.0));
    }

    #[test]
    fn invalid_and_oversize_requests_fail() {
        assert!(plate(1e15, 2.0, 1.0, 1).is_none());
        assert!(plate(10000.0, 10000.0, 1.0, 1).is_none());
        assert!(plate(0.4, 2.0, 1.0, 1).is_none());
        assert!(sphere(1.0, f64::NAN, 2, false, true, false).is_none());
        assert!(box_shell(SIZE, 1.0, 0, false).is_none());
        assert!(box_shell(Vec3::new(0.4, 1.0, 1.0), 1.0, 1, true).is_none());
        assert!(box_container(SIZE, [0, -2, 0], 1.0, 1).is_none());
        assert!(cylinder(1.0, 0.4, 1.0, 1, false, true).is_none());
        assert!(cylinder(1e4, 1.0, 1e-3, 1, false, false).is_none());
        assert!(cone(1.0, 1.0, 1.0, 0.1, 1, true, true).is_none());
        assert!(annulus(0.5, 0.5, 1.0, 0.1, true).is_none());
        assert!(mesh_interior(&[Vec3::ZERO], &[[0, 0, 1]], 0.1).is_none());
        let line = [Vec3::ZERO, Vec3::ZERO];
        let seg = CableSegment {
            nodes: [0, 1],
            owns: [true; 2],
        };
        assert!(cable(&line, &[seg], false, CablePattern::Full, false, 0.1, 1).is_none());
        assert!(sphere(1.0, 0.1, MAX_LAYERS + 1, false, true, false).is_none());
        // Coordinates that one spacing cannot advance would never end the scan.
        let far = [
            Vec3::splat(1e17),
            Vec3::new(1e17, 1e17, 1e17 + 64.0),
            Vec3::new(1e17 + 64.0, 1e17, 1e17),
        ];
        assert!(mesh_interior(&far, &[[0, 1, 2]], 1.0).is_none());
    }
}

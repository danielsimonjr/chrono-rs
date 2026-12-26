//! Marker types, reference arrays and the small marker functions of `sph::markers`. The caller
//! writes the input block with `mesh_values` and reads the result with `output_buffer`; a function
//! returns the number of result values, or zero for a rejected input.
use super::{
    geometry::{index, DATA},
    mesh_io::text,
    sph::{publish, vec3},
};
use crate::math::Vec3;
use crate::sph::{
    markers::{self, MarkerCounts, MarkerType},
    types,
};

/// The most marker codes, nodes or triangles of a call.
const MAX_ITEMS: usize = 1 << 17;

/// `GetMarkerType`: the code of the marker type of a code, -4 for a code that is not finite.
#[no_mangle]
pub extern "C" fn sph_marker_type(code: f64) -> i32 {
    if code.is_finite() {
        MarkerType::of_code(code) as i32
    } else {
        -4
    }
}

/// `ConstructReferenceArray` and `SetCounters` for the marker codes of the input block: the
/// helper, ghost, fluid, wall, rigid, 1-D and 2-D mesh markers, then start, end, code and phase
/// of each run.
#[no_mangle]
pub extern "C" fn sph_marker_runs() -> usize {
    let out = DATA.with_borrow(|v| {
        if v.is_empty() || v.len() > MAX_ITEMS {
            return None;
        }
        let runs = markers::reference_array(v)?;
        let c = MarkerCounts::of(&runs)?;
        let counts = [
            c.helper, c.ghost, c.fluid, c.wall, c.rigid, c.mesh_1d, c.mesh_2d,
        ];
        let mut out = Vec::with_capacity(7 + 4 * runs.len());
        out.extend(counts.map(|n| n as f64));
        for r in &runs {
            out.extend([r.start as f64, r.end as f64, r.code.into(), r.phase.into()]);
        }
        Some(out)
    });
    out.map_or(0, publish)
}

/// `calculateDirectionsMesh2D`: a direction for each of `count` nodes, from their positions (m) and
/// the three node indices of each triangle.
#[no_mangle]
pub extern "C" fn sph_unit_node_directions(count: usize) -> usize {
    let out = DATA.with_borrow(|v| {
        if count == 0 || count > MAX_ITEMS || v.len() > 6 * MAX_ITEMS {
            return None;
        }
        let (nodes, elements) = v.split_at_checked(3 * count)?;
        let (triangles, []) = elements.as_chunks::<3>() else {
            return None;
        };
        let triangle = |t: &[f64; 3]| Some([index(t[0])?, index(t[1])?, index(t[2])?]);
        let nodes: Vec<Vec3> = nodes.as_chunks::<3>().0.iter().map(|p| vec3(p)).collect();
        let triangles: Vec<_> = triangles.iter().map(triangle).collect::<Option<_>>()?;
        let directions = markers::unit_node_directions_2d(&nodes, &triangles)?;
        Some(directions.iter().flat_map(|d| [d.x, d.y, d.z]).collect())
    });
    out.map_or(0, publish)
}

/// `printDirectionsMesh1D`: the text for rows of a position (3) and a direction (3). Returns its
/// length, or -1.
#[no_mangle]
pub extern "C" fn sph_direction_text() -> i32 {
    let out = DATA.with_borrow(|v| {
        let (rows, rest) = v.as_chunks::<6>();
        if !rest.is_empty() || rows.len() > MAX_ITEMS / 8 || !v.iter().all(|x| x.is_finite()) {
            return None;
        }
        let (at, along): (Vec<_>, Vec<_>) = rows.iter().map(|r| (vec3(r), vec3(&r[3..]))).unzip();
        markers::direction_text(&at, &along)
    });
    out.map_or(-1, text)
}

/// A function of `sph::markers` or a conversion of `sph::types` on the values of the input block:
///
/// | `op` | values | result |
/// |---|---|---|
/// | 0 | a (4), b (4) | `component_below` of each component |
/// | 1 | the invalid number, a number | `is_invalid` |
/// | 2 | a, x, y | `saxpy`, `square` of x |
/// | 3 | density, pressure, viscosity, code | `fluid_pressure`, `fluid_viscosity`, `is_rigid` |
/// | 4 | start, end, right-hand side (3), matrix | the right-hand side and the matrix after `clear_row` |
/// | 5 | a (3) | `sgn3` |
/// | 6 | position (3) | `lid_velocity` |
/// | 7 | x, y of a `Real2` | the vector |
/// | 8 | vector (3), number | `real4` |
/// | 9 | three `i32` | `to_uint3` |
#[no_mangle]
pub extern "C" fn sph_marker_function(op: u32) -> usize {
    let out = DATA.with_borrow(|v| {
        if v.len() > MAX_ITEMS || !v.iter().all(|x| x.is_finite()) {
            return None;
        }
        marker_function(op, v)
    });
    out.filter(|r| r.iter().all(|x| x.is_finite()))
        .map_or(0, publish)
}

fn marker_function(op: u32, v: &[f64]) -> Option<Vec<f64>> {
    let xyz = |v: Vec3| vec![v.x, v.y, v.z];
    let whole = |x: f64| (x == x.trunc()).then_some(x);
    Some(match (op, v) {
        (0, &[a, b, c, d, e, f, g, h]) => {
            let below = |k| markers::component_below(k, [a, b, c, d], [e, f, g, h]);
            (0..4).filter_map(below).map(f64::from).collect()
        }
        (1, &[invalid, x]) => {
            let [invalid, x] = [index(invalid)?, index(x)?];
            let (invalid, x) = (u32::try_from(invalid).ok()?, u32::try_from(x).ok()?);
            vec![markers::is_invalid(invalid, x).into()]
        }
        (2, &[a, x, y]) => vec![markers::saxpy(a, x, y), markers::square(x)],
        (3, &[rho, p, mu, code]) => {
            let row = [rho, p, mu, code];
            vec![
                markers::fluid_pressure(row),
                markers::fluid_viscosity(row),
                markers::is_rigid(row).into(),
            ]
        }
        (4, [start, end, x, y, z, matrix @ ..]) => {
            let (mut matrix, mut rhs) = (matrix.to_vec(), Vec3::new(*x, *y, *z));
            if !markers::clear_row(index(*start)?, index(*end)?, &mut matrix, &mut rhs) {
                return None;
            }
            let mut out = xyz(rhs);
            out.append(&mut matrix);
            out
        }
        (5, &[x, y, z]) => xyz(markers::sgn3(Vec3::new(x, y, z))),
        (6, &[x, y, z]) => xyz(markers::lid_velocity(Vec3::new(x, y, z))),
        (7, &[x, y]) => xyz(types::Real2 { x, y }.into()),
        (8, &[x, y, z, m]) => types::real4(Vec3::new(x, y, z), m).to_vec(),
        (9, &[x, y, z]) => {
            let range = f64::from(i32::MIN)..=f64::from(i32::MAX);
            let int = |x: f64| Some(whole(x).filter(|x| range.contains(x))? as i32);
            types::to_uint3([int(x)?, int(y)?, int(z)?])
                .map(f64::from)
                .to_vec()
        }
        _ => return None,
    })
}

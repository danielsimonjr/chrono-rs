//! The output files, group getters, text forms and definitions of the SPH module (`sph::output` and
//! `sph::types`).
use super::{geometry::DATA, mesh_io::text, sph::publish};
use crate::{
    math::{Frame, Quat, Vec3},
    mbs_yaml::sph::BcType,
    sph::{
        boundary::Problem,
        output::{
            accelerations, body_row, find_in_box, forces, marker_files, node_row,
            particle_file_csv, Counts, Markers, BODY_HEADER, MAX_MARKERS, NODE_HEADER,
        },
        run::{Arrays, BodyState},
        types::{
            boundary_conditions, periodic_side, print_struct, stream_fields, MarkerGroup,
            OutputLevel, Real, Rheology, SolverType, Uint, REAL_MAX,
        },
    },
};

/// Values of a marker of [sph_marker_files]: position, velocity, derivative, density, pressure, viscosity
/// and code, diagonal and off-diagonal stress, pcEvSv, strain rate, shear stress, inertia number and
/// friction coefficient.
const MARKER: usize = 26;
/// Values of a marker of [sph_particle_file]: position, velocity, density, pressure, viscosity, code.
const PARTICLE: usize = 10;

fn v3(a: &[f64]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

/// The files as one text of names and contents with NUL bytes between them.
pub(super) fn files_text(files: Vec<(String, String)>) -> Option<String> {
    let size = files.iter().map(|(n, t)| n.len() + t.len() + 2).sum();
    let mut out = String::new();
    out.try_reserve_exact(size).ok()?;
    for (i, (name, content)) in files.into_iter().enumerate() {
        if i > 0 {
            out.push('\0');
        }
        out += &name;
        out.push('\0');
        out += &content;
    }
    Some(out)
}

/// The definitions of ChFsiDataTypesSPH.h and ChFsiDefinitionsSPH.h as JSON in the byte buffer
/// (`mesh_text`): the enumerators with their values, the size and the limits of `Real` and `uint`.
/// Returns its length.
#[no_mangle]
pub extern "C" fn sph_definitions() -> i32 {
    fn list(names: impl Iterator<Item = (&'static str, u32)>) -> String {
        let all: Vec<String> = names.map(|(n, v)| format!("\"{n}\":{v}")).collect();
        format!("{{{}}}", all.join(","))
    }
    use periodic_side as side;
    let rheology = list(Rheology::ALL.iter().map(|&x| (x.name(), x as u32)));
    let solver = list(SolverType::ALL.iter().map(|&x| (x.name(), x as u32)));
    let level = list(OutputLevel::ALL.iter().map(|&x| (x.name(), x as u32)));
    let group = list(MarkerGroup::ALL.iter().map(|&x| (x.name(), x as u32)));
    let sides = [
        ("NONE", side::NONE),
        ("X", side::X),
        ("Y", side::Y),
        ("Z", side::Z),
        ("ALL", side::ALL),
    ];
    let bc = [
        ("NONE", BcType::None as u32),
        ("PERIODIC", BcType::Periodic as u32),
        ("INLET_OUTLET", BcType::InletOutlet as u32),
    ];
    let (sides, bc) = (list(sides.into_iter()), list(bc.into_iter()));
    let bytes = size_of::<Real>();
    text(format!(
        "{{\"Rheology\":{rheology},\"SolverType\":{solver},\"PeriodicSide\":{sides},\
         \"OutputLevel\":{level},\"MarkerGroup\":{group},\"BCType\":{bc},\
         \"Real\":{{\"bytes\":{bytes},\"Real_max\":{REAL_MAX:?}}},\"uint\":{{\"max\":{}}}}}",
        Uint::MAX
    ))
}

/// The `BCType` along x, y and z of a set of `PeriodicSide` flags, two bits per axis from the lowest,
/// or -1 for an unknown flag.
#[no_mangle]
pub extern "C" fn sph_boundary_conditions(sides: u32) -> i32 {
    boundary_conditions(sides).map_or(-1, |b| {
        b[0] as i32 | (b[1] as i32) << 2 | (b[2] as i32) << 4
    })
}

/// The text of the two to four components of the input block (`mesh_values`): `kind` 0 for
/// `operator<<` of reals, 1 for `printStruct` of reals and 2 of integers. Returns its length, or -1 for
/// another kind or count, or a value that is no 32-bit integer.
#[no_mangle]
pub extern "C" fn sph_field_text(kind: u32) -> i32 {
    let input = DATA.with_borrow_mut(std::mem::take);
    if input.len() > 4 {
        return -1;
    }
    let out = match kind {
        0 => stream_fields(&input),
        1 => print_struct(&input),
        2 => input
            .iter()
            .map(|&x| (f64::from(x as i32) == x).then_some(x as i32))
            .collect::<Option<Vec<i32>>>()
            .and_then(|v| print_struct(&v)),
        _ => None,
    };
    out.map_or(-1, text)
}

fn arrays(input: &[f64], width: usize) -> Arrays {
    let mut a = Arrays::default();
    for r in input.chunks_exact(width) {
        a.position.push(v3(r));
        a.velocity.push(v3(&r[3..]));
        let rpm = if width == MARKER { &r[9..] } else { &r[6..] };
        a.rho_pres_mu.push([rpm[0], rpm[1], rpm[2], rpm[3]]);
        if width == MARKER {
            a.tau_diag.push(v3(&r[13..]));
            a.tau_off.push(v3(&r[16..]));
            a.pc_ev_sv.push(v3(&r[19..]));
        }
    }
    a
}

/// The marker files of `SaveAllCFD` (`problem` 0) or `SaveAllCRM` (1) at `OutputLevel` `level` and output
/// frame `frame` for the markers of the input block (26 values each, see [MARKER]): `fluid`
/// particles, `walls`, `bodies` and `meshes` boundary markers, kernel length `h` (m). `implicit`
/// adds the strain-rate columns. The byte buffer receives name and text of each file, NUL bytes between
/// them. Returns its length, or -1 for an unknown code, more than `sph::output::MAX_MARKERS` markers or
/// counts that do not add up to the block.
#[no_mangle]
pub extern "C" fn sph_marker_files(
    problem: usize,
    level: usize,
    implicit: bool,
    frame: u32,
    fluid: usize,
    walls: usize,
    bodies: usize,
    meshes: usize,
    h: f64,
    quirks: bool,
) -> i32 {
    let input = DATA.with_borrow_mut(std::mem::take);
    let counts = Counts {
        fluid,
        walls,
        bodies,
        meshes,
    };
    let out = (|| {
        let problem = *[Problem::Cfd, Problem::Crm].get(problem)?;
        let level = *OutputLevel::ALL.get(level)?;
        let n = counts.total().filter(|&n| n <= MAX_MARKERS)?;
        if input.len() != n * MARKER {
            return None;
        }
        let state = arrays(&input, MARKER);
        let rows = || input.as_chunks::<MARKER>().0.iter();
        let acceleration: Vec<Vec3> = rows().map(|r| v3(&r[6..])).collect();
        let strain: Option<Vec<[f64; 4]>> =
            implicit.then(|| rows().map(|r| [r[22], r[23], r[24], r[25]]).collect());
        let m = Markers {
            state: &state,
            acceleration: &acceleration,
            h,
            strain: strain.as_deref(),
        };
        files_text(marker_files(problem, level, &m, counts, frame, quirks)?)
    })();
    out.map_or(-1, text)
}

/// `writeParticleFileCSV` for the markers of the input block (10 values each, see [PARTICLE]): the text in
/// the byte buffer. Returns its length, or -1 for a block of another size or more than
/// `sph::output::MAX_MARKERS` markers.
#[no_mangle]
pub extern "C" fn sph_particle_file() -> i32 {
    let input = DATA.with_borrow_mut(std::mem::take);
    let n = input.len() / PARTICLE;
    if !input.len().is_multiple_of(PARTICLE) || n > MAX_MARKERS {
        return -1;
    }
    particle_file_csv(&arrays(&input, PARTICLE), 0..n).map_or(-1, text)
}

/// `GetSphAccelerations` (`force` false) or `GetForces` of `MarkerGroup` `group`: the input block holds the
/// derivative of each marker (3 values), then the block receives 3 values per marker of the group.
/// Returns the number of values, or -1 for an unknown group, counts that do not add up to the block or a
/// marker mass that is not positive.
#[no_mangle]
pub extern "C" fn sph_group_derivatives(
    force: bool,
    group: usize,
    fluid: usize,
    walls: usize,
    marker_mass: f64,
    implicit: bool,
) -> i32 {
    let input = DATA.with_borrow_mut(std::mem::take);
    let n = input.len() / 3;
    let out = (|| {
        let group = *MarkerGroup::ALL.get(group)?;
        if !input.len().is_multiple_of(3) || n > MAX_MARKERS {
            return None;
        }
        let counts = Counts {
            fluid,
            walls,
            bodies: n.checked_sub(fluid)?.checked_sub(walls)?,
            meshes: 0,
        };
        let d: Vec<Vec3> = input.as_chunks::<3>().0.iter().map(|r| v3(r)).collect();
        let get = if force { forces } else { accelerations };
        get(&d, group, counts, marker_mass, implicit)
    })();
    out.map_or(-1, |v| {
        publish(v.iter().flat_map(|p| [p.x, p.y, p.z]).collect()) as i32
    })
}

/// `FsiDataManager::FindParticlesInBox`: the input block holds the position of each marker, the origin and the
/// quaternion of the box frame and the edge lengths of the box (m); then the block receives the indices of the
/// markers of `MarkerGroup` `group` in the box. Returns their number, or -1 for rejected input.
#[no_mangle]
pub extern "C" fn sph_find_in_box(group: usize, fluid: usize, walls: usize) -> i32 {
    let input = DATA.with_borrow_mut(std::mem::take);
    let out = (|| {
        let (points, b) = input.split_at_checked(input.len().checked_sub(10)?)?;
        let n = points.len() / 3;
        if !points.len().is_multiple_of(3) || n > MAX_MARKERS {
            return None;
        }
        let counts = Counts {
            fluid,
            walls,
            bodies: n.checked_sub(fluid)?.checked_sub(walls)?,
            meshes: 0,
        };
        let points: Vec<Vec3> = points.as_chunks::<3>().0.iter().map(|r| v3(r)).collect();
        let frame = Frame::new(v3(b), Quat::new(b[3], b[4], b[5], b[6]));
        let range = counts.range(*MarkerGroup::ALL.get(group)?)?;
        find_in_box(&points, range, frame, v3(&b[7..]))
    })();
    out.map_or(-1, |v| {
        publish(v.iter().map(|&i| i as f64).collect()) as i32
    })
}

/// A line of the solid files of `SaveAllSolid`: `kind` 0 for a rigid body, whose block holds the time, position,
/// orientation, velocity, force and torque (17 values), 1 for a node of a flexible mesh with the time,
/// position, velocity and force (10 values), 2 and 3 for the headers of the two files. Returns the length of
/// the text, or -1 for another kind or block size.
#[no_mangle]
pub extern "C" fn sph_solid_row(kind: u32) -> i32 {
    let d = DATA.with_borrow_mut(std::mem::take);
    match (kind, d.len()) {
        (0, 17) => {
            let body = BodyState {
                position: v3(&d[1..]),
                orientation: Quat::new(d[4], d[5], d[6], d[7]),
                velocity: v3(&d[8..]),
                ..BodyState::default()
            };
            text(body_row(d[0], &body, v3(&d[11..]), v3(&d[14..])))
        }
        (1, 10) => text(node_row(d[0], v3(&d[1..]), v3(&d[4..]), v3(&d[7..]))),
        (2, _) => text(BODY_HEADER.to_owned()),
        (3, _) => text(NODE_HEADER.to_owned()),
        _ => -1,
    }
}

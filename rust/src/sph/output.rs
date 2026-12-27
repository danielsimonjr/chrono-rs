//! The output files of `src/chrono_fsi/sph/utils/SphUtilsPrint.cu` as texts: the marker files of a
//! fluid (`SaveFileCFD`) and of a granular problem (`SaveFileCRM`), the particle file
//! `writeParticleFileCSV` and the rows of the solid files (`SaveAllSolid`). Numbers have the six
//! significant digits of `std::ostream`. The caller stores the texts: a Wasm module has no files.
//!
//! Three defects of the C++ writers (`compiled_quirks`):
//! - `SaveFileCFD` has no case for `CFD_FULL` (SphUtilsPrint.cu:47 and :73). The level that
//!   ChFsiDefinitionsSPH.h documents for a fluid gives a file of empty lines, and the full rows
//!   appear under `CRM_FULL`. By default both levels write the full rows of a fluid.
//! - Those full rows (SphUtilsPrint.cu:55) stand under the header of the granular file, which names
//!   16 columns, and end with a separator without a value. By default the header names the columns
//!   that follow it: `rho,pressure,mu`, and for the implicit scheme
//!   `strain_rate,tau,I,mu_I,code`.
//! - `SaveFileCRM` writes an empty file for `CFD_FULL` (SphUtilsPrint.cu:258). By default a granular
//!   problem, which has none of the fluid parameters of that level, writes the columns of
//!   `STATE_PRESSURE` that the level includes.

use super::boundary::Problem;
use super::length;
use super::run::{Arrays, BodyState};
use super::types::{MarkerGroup, OutputLevel};
use crate::cxx_text::stream;
use crate::math::{Frame, Vec3};
use std::ops::Range;

/// Most markers of one file, as many as a system holds.
pub use super::run::MAX_MARKERS;

/// The marker data of [marker_file], in original marker order.
#[derive(Clone, Copy, Debug)]
pub struct Markers<'a> {
    pub state: &'a Arrays,
    /// `derivVelRho`: the acceleration (m/s²) of the last force evaluation.
    pub acceleration: &'a [Vec3],
    /// The kernel length h (m), the fourth value of `posRad`.
    pub h: f64,
    /// `sr_tau_I_mu_i` of the implicit scheme: strain rate, shear stress, inertia number and
    /// friction coefficient. None for an explicit scheme.
    pub strain: Option<&'a [[f64; 4]]>,
}

fn row(out: &mut String, values: impl IntoIterator<Item = f64>) {
    for (i, x) in values.into_iter().enumerate() {
        if i > 0 {
            out.push_str(", ");
        }
        out.push_str(&stream(x));
    }
}

const STATE: &str = "x,y,z,|U|,acc\n";
const STATE_PRESSURE: &str = "x,y,z,v_x,v_y,v_z,|U|,acc,rho,pressure\n";
const TAU: &str = "x,y,z,h,v_x,v_y,v_z,|U|,acc,rho(rpx),p11(tauXxYyZz_11),p22(tauXxYyZz_22),p33(tauXxYyZz_33),shear12(tauXyXzYz_12),shear13(tauXyXzYz_13),shear23(tauXyXzYz_23)";

/// `SaveFileCFD` or `SaveFileCRM`: the text of the file of the markers in `range`. None for a range
/// outside the markers, arrays of different lengths or more than [MAX_MARKERS] rows.
pub fn marker_file(
    problem: Problem,
    level: OutputLevel,
    m: &Markers,
    range: Range<usize>,
    compiled_quirks: bool,
) -> Option<String> {
    let s = m.state;
    let n = s.position.len();
    if [
        s.velocity.len(),
        s.rho_pres_mu.len(),
        s.tau_diag.len(),
        s.tau_off.len(),
        s.pc_ev_sv.len(),
        m.acceleration.len(),
        m.strain.map_or(n, <[_]>::len),
    ]
    .iter()
    .any(|&l| l != n)
        || range.start > range.end
        || range.end > n
        || range.len() > MAX_MARKERS
    {
        return None;
    }
    let cfd = problem == Problem::Cfd;
    // The level whose rows are written; None for the missing case of the C++ switch.
    let level = match (level, cfd, compiled_quirks) {
        (OutputLevel::CfdFull, _, true) => None,
        (OutputLevel::CfdFull, true, false) => Some(OutputLevel::CrmFull),
        (OutputLevel::CfdFull, false, false) => Some(OutputLevel::StatePressure),
        (l, ..) => Some(l),
    };
    let mut out = String::new();
    match level {
        Some(OutputLevel::State) => out += STATE,
        Some(OutputLevel::StatePressure) => out += STATE_PRESSURE,
        Some(_) if !cfd => out += &format!("{TAU},pc,Ev,Sv\n"),
        Some(_) if compiled_quirks => out += &format!("{TAU}\n"),
        Some(_) => {
            out += "x,y,z,h,v_x,v_y,v_z,|U|,acc,rho,pressure,mu";
            out += if m.strain.is_some() {
                ",strain_rate,tau,I,mu_I,code\n"
            } else {
                "\n"
            };
        }
        None => {}
    }
    for i in range {
        let (p, v, a, r) = (
            s.position[i],
            s.velocity[i],
            m.acceleration[i],
            s.rho_pres_mu[i],
        );
        let (speed, acc) = (length(v), length(a));
        match level {
            Some(OutputLevel::State) => row(&mut out, [p.x, p.y, p.z, speed, acc]),
            Some(OutputLevel::StatePressure) => row(
                &mut out,
                [p.x, p.y, p.z, v.x, v.y, v.z, speed, acc, r[0], r[1]],
            ),
            Some(_) => {
                row(
                    &mut out,
                    [p.x, p.y, p.z, m.h, v.x, v.y, v.z, speed, acc, r[0]],
                );
                out += ", ";
                if cfd {
                    row(&mut out, [r[1], r[2]]);
                    if compiled_quirks || m.strain.is_some() {
                        out += ", ";
                    }
                    if let Some(strain) = m.strain {
                        let t = strain[i];
                        row(&mut out, [t[0], t[1], t[2], t[3], r[3]]);
                    }
                } else {
                    let (n, o, c) = (s.tau_diag[i], s.tau_off[i], s.pc_ev_sv[i]);
                    row(&mut out, [n.x, n.y, n.z, o.x, o.y, o.z, c.x, c.y, c.z]);
                }
            }
            // SaveFileCFD ends each line outside its switch, SaveFileCRM inside.
            None if cfd => {}
            None => continue,
        }
        out.push('\n');
    }
    Some(out)
}

/// The markers of each kind, which stand one after the other in this order.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    /// SPH particles.
    pub fluid: usize,
    /// Markers of the fixed walls.
    pub walls: usize,
    /// Markers of the rigid bodies.
    pub bodies: usize,
    /// Markers of the flexible meshes.
    pub meshes: usize,
}

impl Counts {
    /// Every marker; None for a sum that does not fit.
    pub fn total(&self) -> Option<usize> {
        self.fluid
            .checked_add(self.walls)?
            .checked_add(self.bodies)?
            .checked_add(self.meshes)
    }

    /// `FsiDataManager::GetMarkerRange`; None as [Counts::total].
    pub fn range(&self, group: MarkerGroup) -> Option<Range<usize>> {
        Some(group.range(self.fluid, self.walls, self.total()?))
    }
}

/// `SaveAllCFD` or `SaveAllCRM`: the files of output frame `frame` as (name, text). `fluid<n>.csv`
/// always, `boundary0.csv` with the walls at frame 0 only, `rigidBCE<n>.csv` with the markers of
/// rigid bodies (with `compiled_quirks` also those of the flexible meshes behind them), and with
/// flexible meshes `feaBCE<n>.csv` (fluid) or `flexBCE<n>.csv` (granular). A system of the port
/// has no helper and no ghost markers, so `others<n>.csv` does not appear. The C++ counts the
/// frames in a static variable that all systems share; here the caller counts them. None as
/// [marker_file], or for counts that do not add up to the markers.
pub fn marker_files(
    problem: Problem,
    level: OutputLevel,
    m: &Markers,
    counts: Counts,
    frame: u32,
    compiled_quirks: bool,
) -> Option<Vec<(String, String)>> {
    if counts.total()? != m.state.position.len() || m.state.position.len() > MAX_MARKERS {
        return None;
    }
    let (walls, bodies) = (
        counts.fluid + counts.walls,
        counts.fluid + counts.walls + counts.bodies,
    );
    let rigid_end = if compiled_quirks {
        bodies + counts.meshes
    } else {
        bodies
    };
    let mesh = match problem {
        Problem::Cfd => "feaBCE",
        Problem::Crm => "flexBCE",
    };
    [
        ("fluid", 0..counts.fluid, true),
        ("boundary", counts.fluid..walls, frame == 0),
        ("rigidBCE", walls..rigid_end, counts.bodies > 0),
        (mesh, bodies..bodies + counts.meshes, counts.meshes > 0),
    ]
    .into_iter()
    .filter(|(_, _, on)| *on)
    .map(|(name, range, _)| {
        let text = marker_file(problem, level, m, range, compiled_quirks)?;
        Some((format!("{name}{frame}.csv"), text))
    })
    .collect()
}

/// `FsiDataManager::GetSphAccelerations`: the accelerations (m/s²) of the markers of `group` from
/// the derivatives of the last force evaluation, zero for every boundary marker. The derivatives of
/// the implicit scheme are forces (N), which `implicit` divides by the marker mass (kg). None for
/// counts that do not add up to the derivatives or a marker mass that is not positive.
pub fn accelerations(
    derivatives: &[Vec3],
    group: MarkerGroup,
    counts: Counts,
    marker_mass: f64,
    implicit: bool,
) -> Option<Vec<Vec3>> {
    let range = getter_range(derivatives, group, counts, marker_mass)?;
    let scale = if implicit { 1. / marker_mass } else { 1. };
    Some(
        range
            .map(|i| {
                if i < counts.fluid {
                    derivatives[i] * scale
                } else {
                    Vec3::ZERO
                }
            })
            .collect(),
    )
}

/// `FsiDataManager::GetForces`: the forces (N) on the markers of `group`, zero on the fixed walls,
/// where the fluid force is not computed. Arguments and None as [accelerations].
pub fn forces(
    derivatives: &[Vec3],
    group: MarkerGroup,
    counts: Counts,
    marker_mass: f64,
    implicit: bool,
) -> Option<Vec<Vec3>> {
    let range = getter_range(derivatives, group, counts, marker_mass)?;
    let scale = if implicit { 1. } else { marker_mass };
    let walls = counts.fluid..counts.fluid + counts.walls;
    Some(
        range
            .map(|i| {
                if walls.contains(&i) {
                    Vec3::ZERO
                } else {
                    derivatives[i] * scale
                }
            })
            .collect(),
    )
}

fn getter_range(
    derivatives: &[Vec3],
    group: MarkerGroup,
    counts: Counts,
    marker_mass: f64,
) -> Option<Range<usize>> {
    (counts.total()? == derivatives.len() && marker_mass.is_finite() && marker_mass > 0.)
        .then(|| counts.range(group))?
}

/// `FsiDataManager::FindParticlesInBox`: the indices of the markers of `range` inside the box of edge
/// lengths `size` (m) around the origin of `frame`, along its axes; a marker on a face is inside.
/// The indices count every marker, as [MarkerGroup::All]. None for a range outside of the
/// markers, a frame that is not finite, or a size that is negative or not finite.
pub fn find_in_box(
    position: &[Vec3],
    range: Range<usize>,
    frame: Frame,
    size: Vec3,
) -> Option<Vec<usize>> {
    let sizes = [size.x, size.y, size.z];
    if !(frame.position.is_finite() && frame.rotation.is_finite())
        || !sizes.iter().all(|s| s.is_finite() && *s >= 0.)
    {
        return None;
    }
    let q = frame.rotation.normalized();
    let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|a| q.rotate(a));
    let start = range.start;
    let inside = |p: Vec3| {
        let d = p - frame.position;
        (axes.iter().zip(sizes)).all(|(axis, s)| axis.dot(d).abs() <= 0.5 * s)
    };
    let markers = position.get(range)?.iter().enumerate();
    Some(
        markers
            .filter(|(_, p)| inside(**p))
            .map(|(i, _)| start + i)
            .collect(),
    )
}

/// `writeParticleFileCSV`: position, velocity, speed, density and pressure of the fluid particles
/// (marker code -1) of `range`. The C++ adds 1e-20 to each velocity component, and 1e-20 again to
/// the velocity, the speed and the pressure that it writes, so a zero reads 2e-20 or 1e-20. None
/// as [marker_file].
pub fn particle_file_csv(state: &Arrays, range: Range<usize>) -> Option<String> {
    const EPS: f64 = 1e-20;
    let n = state.position.len();
    if state.velocity.len() != n
        || state.rho_pres_mu.len() != n
        || range.start > range.end
        || range.end > n
        || range.len() > MAX_MARKERS
    {
        return None;
    }
    let mut out = String::from("x,y,z,v_x,v_y,v_z,|U|,rho,pressure\n");
    for i in range {
        let (p, r) = (state.position[i], state.rho_pres_mu[i]);
        if r[3] != -1. {
            continue;
        }
        let v = state.velocity[i] + Vec3::new(EPS, EPS, EPS);
        row(
            &mut out,
            [
                p.x,
                p.y,
                p.z,
                v.x + EPS,
                v.y + EPS,
                v.z + EPS,
                length(v) + EPS,
                r[0],
                r[1] + EPS,
            ],
        );
        out.push('\n');
    }
    Some(out)
}

/// The header of the file `FSI_body<i>.csv` of [body_row].
pub const BODY_HEADER: &str = "Time,x,y,z,q0,q1,q2,q3,Vx,Vy,Vz,Fx,Fy,Fz,Tx,Ty,Tz\n";
/// The header of the files `FSI_1Dnode<i>.csv` and `FSI_2Dnode<i>.csv` of [node_row].
pub const NODE_HEADER: &str = "Time,x,y,z,Vx,Vy,Vz,Fx,Fy,Fz\n";

fn solid_row(time: f64, values: impl IntoIterator<Item = f64>) -> String {
    let mut out = stream(time);
    for x in values {
        out.push(',');
        out += &stream(x);
    }
    out + "\n"
}

/// `SaveAllSolid`: the line of a rigid body at `time` (s), its pose, linear velocity, and the fluid
/// force (N) and torque (N m) on it.
pub fn body_row(time: f64, body: &BodyState, force: Vec3, torque: Vec3) -> String {
    let (p, q, v) = (body.position, body.orientation, body.velocity);
    solid_row(
        time,
        [
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, force.x, force.y, force.z, torque.x,
            torque.y, torque.z,
        ],
    )
}

/// `SaveAllSolid`: the line of a node of a flexible mesh at `time` (s), its position, velocity and
/// the fluid force (N) on it.
pub fn node_row(time: f64, position: Vec3, velocity: Vec3, force: Vec3) -> String {
    let (p, v, f) = (position, velocity, force);
    solid_row(time, [p.x, p.y, p.z, v.x, v.y, v.z, f.x, f.y, f.z])
}

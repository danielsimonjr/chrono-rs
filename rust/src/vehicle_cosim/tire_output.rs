//! The output files of the tire nodes: the lines that
//! `ChVehicleCosimTireNode::OutputData` appends to `results.dat` and the
//! files that `ChVehicleCosimTireNodeRigid::OnOutputData` writes. Each
//! function returns the text of the compiled node; the caller stores it.

use super::rigid_tire::RigidMeshTire;
use super::wheeled_vehicle::{axes, heading_deg};
use super::{BodyState, TerrainForce};
use crate::chrono_io::csv::CsvWriter;
use crate::cxx_text::scientific_point;
use crate::math::{Frame, Quat, Vec3};
use crate::squad::product;

/// The files of `ChVehicleCosimTireNodeRigid` for one frame.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TireFiles {
    /// The lines appended to `results.dat`.
    pub results: String,
    /// `mesh_info.dat`, written with frame 0 only: the triangles.
    pub mesh_info: String,
    /// `simulation/mesh_state_N.dat`: vertex positions, then velocities.
    pub mesh_state: String,
    /// `simulation/terrain_force_N.dat`.
    pub terrain_force: String,
}

/// The slip line of `OutputData`: the speed `v` (m/s) in the wheel plane
/// (at least 1e-4, negative when the spindle moves against its rotation over
/// horizontal terrain), the angular speed about the spindle axis (rad/s) and
/// the longitudinal slip `(omega radius - v) / v`, which the compiled node
/// sets to zero for every `v` of at most 1e-4, so for every negative one.
fn slip(state: &BodyState, radius: f64) -> [f64; 3] {
    let local = |v: Vec3| state.rot.conjugate().rotate(v);
    let (lin, ang) = (local(state.lin_vel), local(state.ang_vel));
    let forward = state.lin_vel.cross(state.ang_vel).z > 0.;
    let speed = (lin.x * lin.x + lin.z * lin.z).sqrt().max(1e-4);
    let v = if forward { speed } else { -speed };
    let slip = if v > 1e-4 {
        (ang.y * radius - v) / v
    } else {
        0.
    };
    [v, ang.y, slip]
}

/// The lines of `results.dat` for one frame, in `std::scientific` with
/// precision 7 and two spaces between values: the time (s); the spindle
/// position (m) and heading (degrees, the angle of its Y axis turned by -90
/// degrees); its speed, angular speed and longitudinal slip for a tire of
/// `radius` m. None for a non-finite value.
pub fn tire_results(state: &BodyState, time: f64, radius: f64) -> Option<String> {
    // f64::max of the slip line drops a NaN.
    if !(state.lin_vel.is_finite() && state.ang_vel.is_finite()) {
        return None;
    }
    let [_, y] = axes(state.rot)?;
    let p = state.pos;
    let lines = [
        vec![time],
        vec![p.x, p.y, p.z, heading_deg(y.y, -y.x)],
        slip(state, radius).to_vec(),
    ];
    if !lines.iter().flatten().all(|v| v.is_finite()) {
        return None;
    }
    let text = lines.map(|line| {
        let values: Vec<String> = line.iter().map(|&v| scientific_point(v, 7)).collect();
        values.join("  ") + "\n"
    });
    Some(text.concat())
}

impl RigidMeshTire {
    /// `OutputData` at the present spindle state, terrain force and time.
    /// None for a state, force or time that is not finite.
    pub fn output(&self) -> Option<TireFiles> {
        Some(TireFiles {
            results: tire_results(&self.spindle, self.time, self.tire.radius)?,
            mesh_info: self.mesh_info()?,
            mesh_state: self.mesh_state()?,
            terrain_force: force_file(&self.force, self.time)?,
        })
    }

    /// `WriteTireMeshInformation`: the number of triangles, then the vertex
    /// indices of each.
    fn mesh_info(&self) -> Option<String> {
        let mut csv = CsvWriter::new(" ")?;
        let faces = &self.mesh().face_vertices;
        csv.int(i64::try_from(faces.len()).ok()?)?.endl()?;
        for f in faces {
            for &i in f {
                csv.int(i64::from(i))?;
            }
            csv.endl()?;
        }
        Some(csv.file_text(""))
    }

    /// The time and `WriteTireStateInformation`: the number of vertices, the
    /// position (m) of each, then the velocity (m/s) of each
    /// (`ChRigidTire::GetMeshVertexStates`).
    fn mesh_state(&self) -> Option<String> {
        let s = &self.spindle;
        let frame = Frame::new(s.pos, s.rot);
        let vertices = &self.mesh().vertices;
        let mut csv = CsvWriter::new(" ")?;
        csv.real(self.time)?.endl()?;
        csv.int(i64::try_from(vertices.len()).ok()?)?.endl()?;
        for &v in vertices {
            csv.vec3(frame.transform_point(v))?.endl()?;
        }
        for &v in vertices {
            csv.vec3(point_speed(s, v))?.endl()?;
        }
        Some(csv.file_text(""))
    }
}

/// `ChFrameMoving::PointSpeedLocalToParent` of the spindle at the local point
/// `p`, by quaternion products as in Chrono: the lateral speeds of a rolling
/// tire nearly cancel (1e-10 m/s), so that another order of operations shows
/// in the six printed digits.
pub(super) fn point_speed(s: &BodyState, p: Vec3) -> Vec3 {
    let pure = |v: Vec3| Quat::new(0., v.x, v.y, v.z);
    let q = product(pure(s.ang_vel), s.rot);
    let rot_dt = Quat::new(q.w * 0.5, q.x * 0.5, q.y * 0.5, q.z * 0.5);
    let r = product(product(rot_dt, pure(p)), s.rot.conjugate());
    s.lin_vel + Vec3::new(r.x, r.y, r.z) * 2.
}

/// The time and `WriteTireTerrainForces`: the point (m), force (N) and moment
/// (N m) reduced to the spindle, one per line.
fn force_file(force: &TerrainForce, time: f64) -> Option<String> {
    let mut csv = CsvWriter::new(" ")?;
    csv.real(time)?.endl()?;
    for v in [force.point, force.force, force.moment] {
        csv.vec3(v)?.endl()?;
    }
    Some(csv.file_text(""))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    fn state(lin_vel: Vec3, ang_vel: Vec3) -> BodyState {
        BodyState {
            lin_vel,
            ang_vel,
            ..BodyState::default()
        }
    }

    #[test]
    fn slip_line_covers_its_branches() {
        // Rolling forward at 2 m/s: 5 rad/s on 0.5 m slips by a quarter.
        let y = |w| Vec3::new(0., w, 0.);
        let x = |v| Vec3::new(v, 0., 0.);
        assert_eq!(slip(&state(x(2.), y(5.)), 0.5), [2., 5., 0.25]);
        // Lateral speed is left out, vertical speed is not.
        let v = Vec3::new(3., 7., 4.);
        assert_eq!(slip(&state(v, y(20.)), 0.5), [5., 20., 1.]);
        // Against the rotation: a negative speed without slip.
        assert_eq!(slip(&state(x(-2.), y(5.)), 0.5), [-2., 5., 0.]);
        // At rest and at the lower limit of the speed.
        assert_eq!(slip(&state(x(0.), y(5.)), 0.5), [-1e-4, 5., 0.]);
        assert_eq!(slip(&state(x(5e-5), y(5.)), 0.5), [1e-4, 5., 0.]);
        // Turned by 90 degrees about Z, along the world Y axis.
        let h = std::f64::consts::FRAC_1_SQRT_2;
        let turned = BodyState {
            rot: Quat::new(h, 0., 0., h),
            ..state(Vec3::new(0., 2., 0.), Vec3::new(-5., 0., 0.))
        };
        let [v, w, s] = slip(&turned, 0.5);
        assert!((v - 2.).abs() < 1e-15 && (w - 5.).abs() < 1e-14 && (s - 0.25).abs() < 1e-14);
        let line = tire_results(&turned, 0.5, 0.5).unwrap();
        let heading = line.lines().nth(1).unwrap().rsplit("  ").next().unwrap();
        assert_eq!(heading, "9.0000000e+01");
    }

    #[test]
    fn non_finite_values_give_no_text() {
        let nan = state(Vec3::new(f64::NAN, 0., 0.), Vec3::ZERO);
        assert_eq!(tire_results(&nan, 0., 0.5), None);
        let rest = BodyState::default();
        assert_eq!(tire_results(&rest, f64::INFINITY, 0.5), None);
        assert_eq!(force_file(&TerrainForce::default(), f64::NAN), None);
        let force = TerrainForce {
            moment: Vec3::new(0., f64::INFINITY, 0.),
            ..TerrainForce::default()
        };
        assert_eq!(force_file(&force, 0.), None);
    }
}

//! The upright and the control arms of ChDoubleWishbone with products of
//! inertia. ChDoubleWishbone gives each body the tensor of "Moments of
//! Inertia" and "Products of Inertia" in its own frame (the chassis frame for
//! the upright, the frame of the hardpoint plane for an arm), or with
//! "Vehicle-Frame Inertia" the same tensor in chassis axes
//! (ChPart::TransformInertiaMatrix). Here a body holds principal moments, so
//! the installed tensor and its torque-free motion are compared with the
//! C++ tensor and with an integration of Euler's equations.
use super::{json::tensor, mirror, DoubleSpec};
use crate::{
    coupled::Couplings,
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
};

type Tensor = [[f64; 3]; 3];

const FRONT: &str =
    include_str!("../../../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneFront.json");
const PRODUCTS: Vec3 = Vec3::new(0.005, -0.004, 0.003);

/// `R J Rᵀ` for the rotation `q` and a tensor `j` in its axes.
fn rotate(q: Quat, j: Tensor) -> Tensor {
    let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|e| q.rotate(e));
    let mut out = [[0.; 3]; 3];
    for (a, row) in j.iter().enumerate() {
        for (b, &value) in row.iter().enumerate() {
            let (u, v) = (
                [axes[a].x, axes[a].y, axes[a].z],
                [axes[b].x, axes[b].y, axes[b].z],
            );
            for (i, out_row) in out.iter_mut().enumerate() {
                for (k, cell) in out_row.iter_mut().enumerate() {
                    *cell += value * u[i] * v[k];
                }
            }
        }
    }
    out
}

/// World tensor of a body that holds principal moments.
fn world_tensor(body: &Body) -> Tensor {
    let i = body.inertia;
    rotate(
        body.orientation,
        [[i.x, 0., 0.], [0., i.y, 0.], [0., 0., i.z]],
    )
}

fn times(j: &Tensor, w: Vec3) -> Vec3 {
    let r = j.map(|row| row[0] * w.x + row[1] * w.y + row[2] * w.z);
    Vec3::new(r[0], r[1], r[2])
}

/// Solve `j x = b` for a symmetric positive definite 3×3 tensor (Cramer).
fn solve(j: &Tensor, b: Vec3) -> Vec3 {
    let c = |r: usize| Vec3::new(j[0][r], j[1][r], j[2][r]);
    let (c0, c1, c2) = (c(0), c(1), c(2));
    let det = c0.dot(c1.cross(c2));
    Vec3::new(
        b.dot(c1.cross(c2)),
        c0.dot(b.cross(c2)),
        c0.dot(c1.cross(b)),
    ) / det
}

/// Torque-free motion by classical RK4 on Euler's equations `J ω̇ = −ω × Jω`
/// in body axes, with `j` the tensor in those axes. Returns ω in body axes and
/// the rotation of the body after `steps` steps of `dt` seconds.
fn euler(j: &Tensor, q0: Quat, w0: Vec3, dt: f64, steps: usize) -> (Vec3, Quat) {
    let rate = |w: Vec3| solve(j, -w.cross(times(j, w)));
    let spin = |q: Quat, w: Vec3| q * Quat::new(0., w.x, w.y, w.z) * 0.5;
    let (mut w, mut q) = (w0, q0);
    for _ in 0..steps {
        let (k1, l1) = (rate(w), spin(q, w));
        let (k2, l2) = (
            rate(w + k1 * (dt / 2.)),
            spin(q + l1 * (dt / 2.), w + k1 * (dt / 2.)),
        );
        let (k3, l3) = (
            rate(w + k2 * (dt / 2.)),
            spin(q + l2 * (dt / 2.), w + k2 * (dt / 2.)),
        );
        let (k4, l4) = (rate(w + k3 * dt), spin(q + l3 * dt, w + k3 * dt));
        w += (k1 + k2 * 2. + k3 * 2. + k4) * (dt / 6.);
        q = (q + (l1 + l2 * 2. + l3 * 2. + l4) * (dt / 6.)).normalized();
    }
    (w, q)
}

/// The arm frame of ChDoubleWishbone::InitializeSide: X from the back to the
/// front hardpoint, Z normal to the plane through the upright hardpoint.
fn arm_frame(points: [Vec3; 3]) -> Quat {
    let [front, back, tip] = points;
    let x = (front - back).normalized();
    let z = (back - tip).cross(front - tip).normalized();
    Quat::from_axes(x, z.cross(x), z)
}

struct Installed {
    world: System,
    chassis: Quat,
    spec: DoubleSpec,
    car: super::DoubleAxle,
}

fn install(vehicle_frame: bool) -> Installed {
    let text = FRONT.replace("[ 0, 0, 0 ]", "[ 0.005, -0.004, 0.003 ]");
    let mut spec = DoubleSpec::from_json(&text).unwrap();
    spec.vehicle_frame_inertia = vehicle_frame;
    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(2000., Vec3::new(1., -2., 0.8)).unwrap();
    let rotation = Quat::from_axis_angle(Vec3::new(0.3, -0.2, 1.).normalized(), 0.6);
    chassis.orientation = rotation;
    chassis.inertia = Vec3::new(1000., 2500., 3000.);
    let base = world.add_body(chassis);
    let car = spec
        .install(
            &mut world,
            &mut Train::default(),
            &mut Couplings::default(),
            base,
            Vec3::new(1.6, 0., -0.1),
            [0.; 2],
            None,
        )
        .unwrap();
    Installed {
        world,
        chassis: rotation,
        spec,
        car,
    }
}

/// Each body with the tensor that ChDoubleWishbone gives it, in world axes.
fn expected(s: &Installed) -> Vec<(usize, Tensor)> {
    let base = s.world.body(0).unwrap();
    let point =
        |p: Vec3, side: f64| base.point_to_world(Vec3::new(1.6, 0., -0.1) + mirror(p, side));
    let mut out = Vec::new();
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let upright = tensor(s.spec.upright.inertia, s.spec.upright_products);
        out.push((s.car.uprights[i], rotate(s.chassis, upright)));
        for (arm, id) in [
            (&s.spec.upper, s.car.upper[i]),
            (&s.spec.lower, s.car.lower[i]),
        ] {
            let p = arm.points;
            let frame = arm_frame([
                point(p.front, side),
                point(p.back, side),
                point(p.upright, side),
            ]);
            let local = tensor(arm.inertia, arm.products);
            // Vehicle-frame inertia: the same tensor in chassis axes.
            let world = rotate(
                if s.spec.vehicle_frame_inertia {
                    s.chassis
                } else {
                    frame
                },
                local,
            );
            out.push((id, world));
        }
    }
    out
}

#[test]
fn installed_tensors_are_those_of_the_compiled_suspension() {
    for vehicle_frame in [false, true] {
        let s = install(vehicle_frame);
        assert_eq!(s.spec.upper.products, PRODUCTS);
        for (id, want) in expected(&s) {
            let got = world_tensor(s.world.body(id).unwrap());
            for (a, b) in got.as_flattened().iter().zip(want.as_flattened()) {
                assert!(
                    (a - b).abs() <= 1e-14,
                    "body {id} frame {vehicle_frame}: {got:?} against {want:?}"
                );
            }
        }
    }
}

#[test]
fn torque_free_spin_follows_euler_equations_with_the_full_tensor() {
    // Tolerance: the Chrono step is first order in dt; with dt = 1e-5 s over
    // 0.02 s and |ω| ≈ 6 rad/s its error stays near 1e-5 rad/s. A product of
    // inertia with the wrong sign or a frame turned the wrong way moves ω by
    // more than 1e-2 rad/s here.
    const TOLERANCE: f64 = 1e-4;
    let (dt, steps) = (1e-5, 2000);
    for vehicle_frame in [false, true] {
        let s = install(vehicle_frame);
        for (id, want) in expected(&s) {
            let mut alone = System::new(Vec3::ZERO);
            let mut body = s.world.body(id).unwrap().clone();
            body.velocity = Vec3::ZERO;
            let w0 = Vec3::new(3., -2., 5.);
            body.angular_velocity = w0;
            let one = alone.add_body(body);
            for _ in 0..steps {
                alone.step(dt).unwrap();
            }
            let moved = alone.body(one).unwrap();
            // The reference integrates in world axes at t = 0: tensor `want`, identity rotation.
            let (w, q) = euler(&want, Quat::IDENTITY, w0, dt, steps);
            let reference = q.rotate(w);
            let error = (moved.angular_velocity - reference).norm();
            assert!(
                error <= TOLERANCE,
                "body {id} frame {vehicle_frame}: {:?} against {reference:?} ({error})",
                moved.angular_velocity
            );
            // The spin changes by far more than the tolerance, so the comparison can fail.
            assert!((reference - w0).norm() > 100. * TOLERANCE);
        }
    }
}

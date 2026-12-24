//! Capsule geometry from ChCapsule.cpp and the capsule_sphere query from
//! ChNarrowphasePRIMS.cpp.

use super::{sphere_sphere, splat, Aabb, Contact, Sphere};
use crate::math::{Frame, Vec3};
use std::f64::consts::PI;

/// A sphere swept along a line segment centered on the local Z axis.
/// The height is the cylindrical length, excluding the hemispherical caps.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Capsule {
    radius: f64,
    height: f64,
}

impl Capsule {
    /// A capsule that may have radius zero, as a collision shape stores it.
    pub(crate) fn sized(radius: f64, height: f64) -> Option<Self> {
        Sphere::sized(radius)?;
        (height.is_finite() && height >= 0.0).then_some(Self { radius, height })
    }

    pub fn new(radius: f64, height: f64) -> Option<Self> {
        Sphere::new(radius)?;
        (height.is_finite() && height >= 0.0).then_some(Self { radius, height })
    }

    pub fn radius(self) -> f64 {
        self.radius
    }

    pub fn height(self) -> f64 {
        self.height
    }

    pub fn volume(self) -> f64 {
        let r = self.radius;
        PI * r * r * self.height + Sphere { radius: r }.volume()
    }

    /// Principal moments per unit mass of a homogeneous capsule. Chrono
    /// rounds the hemisphere's transverse coefficient to 0.259. Use the
    /// exact isotropic inertia when the segment collapses to a point.
    pub fn gyration(self) -> Vec3 {
        let (r, h) = (self.radius, self.height);
        if h == 0.0 {
            return Sphere { radius: r }.gyration();
        }
        let cap_fraction = 1.0 / (1.0 + 0.75 * h / r);
        let cylinder_fraction = 1.0 - cap_fraction;
        let offset = h * 0.5 + r * (3.0 / 8.0);
        let transverse = cylinder_fraction * ((3.0 * r * r + h * h) / 12.0)
            + cap_fraction * (0.259 * r * r + offset * offset);
        let axial = (0.5 * cylinder_fraction + 0.4 * cap_fraction) * r * r;
        Vec3::new(transverse, transverse, axial)
    }

    /// ChCapsule::GetLength: the total length `h + 2 r` along Z.
    pub fn length(self) -> f64 {
        self.height + 2. * self.radius
    }

    /// ChCapsule::GetBoundingSphereRadius: `r + h / 2`.
    pub fn bounding_radius(self) -> f64 {
        self.radius + self.height / 2.
    }

    /// World-space centers of the hemispheres in local -Z, +Z order.
    pub fn endpoints(self, frame: Frame) -> [Vec3; 2] {
        let arm = frame.rotation.rotate(Vec3::Z) * (0.5 * self.height);
        [frame.position - arm, frame.position + arm]
    }

    /// Tight world-space bounds of the swept sphere in the supplied pose.
    pub fn bounds(self, frame: Frame) -> Aabb {
        let [a, b] = self.endpoints(frame);
        let mut segment = Aabb { min: a, max: a };
        segment.include(b);
        segment.inflate(splat(self.radius))
    }

    /// Project the sphere center onto the finite axis and test the sphere
    /// there. The normal points from the capsule to the supplied sphere.
    /// A center on the segment has no unique normal and yields no contact.
    pub fn contact_sphere(
        self,
        frame: Frame,
        center: Vec3,
        radius: f64,
        separation: f64,
    ) -> Option<Contact> {
        let axis = frame.rotation.rotate(Vec3::Z);
        let half = self.height * 0.5;
        let distance = (center - frame.position).dot(axis).clamp(-half, half);
        let closest = frame.position + axis * distance;
        sphere_sphere(closest, self.radius, center, radius, separation)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    #[test]
    fn shape_properties_and_invalid_dimensions() {
        let capsule = Capsule::new(1., 4.).unwrap();
        assert_eq!(capsule.radius(), 1.);
        assert_eq!(capsule.height(), 4.);
        assert!((capsule.volume() - 16. * PI / 3.).abs() < 1e-12);
        assert!((capsule.gyration() - Vec3::new(2.66240625, 2.66240625, 0.475)).norm() < 1e-12);
        assert!(Capsule::new(0., 1.).is_none());
        assert!(Capsule::new(f64::NAN, 1.).is_none());
        assert!(Capsule::new(1., -1.).is_none());
        assert!(Capsule::new(1., f64::INFINITY).is_none());
    }

    #[test]
    fn rotated_bounds_are_tight() {
        let shape = Capsule::new(0.5, 4.).unwrap();
        let frame = Frame::new(Vec3::Y, Quat::from_axis_angle(Vec3::Y, PI / 4.));
        let arm = (Vec3::X + Vec3::Z) * 2_f64.sqrt();
        let [a, b] = shape.endpoints(frame);
        assert!((a - (Vec3::Y - arm)).norm() < 1e-12);
        assert!((b - (Vec3::Y + arm)).norm() < 1e-12);
        let bounds = shape.bounds(frame);
        assert!((bounds.min - (a - splat(0.5))).norm() < 1e-12);
        assert!((bounds.max - (b + splat(0.5))).norm() < 1e-12);
    }

    #[test]
    fn side_cap_and_margin_witnesses() {
        let capsule = Capsule::new(1., 4.).unwrap();
        let query = |point, margin| capsule.contact_sphere(Frame::IDENTITY, point, 0.5, margin);
        let side = query(Vec3::new(1.25, 0., 1.), 0.).unwrap();
        assert_eq!(side.normal, Vec3::X);
        assert_eq!(side.point_a, Vec3::new(1., 0., 1.));
        assert_eq!(side.point_b, Vec3::new(0.75, 0., 1.));
        assert_eq!(side.depth, -0.25);
        assert_eq!(side.effective_radius, 1. / 3.);
        let cap = query(-Vec3::Z * 3.25, 0.).unwrap();
        assert_eq!(cap.normal, -Vec3::Z);
        assert_eq!(cap.point_a, -Vec3::Z * 3.);
        assert_eq!(cap.point_b, -Vec3::Z * 2.75);
        assert!(query(Vec3::Z, 0.).is_none());
        assert!(query(Vec3::Z * 3.5, 0.).is_none());
        assert_eq!(query(Vec3::Z * 3.75, 0.5).unwrap().depth, 0.25);
    }

    #[test]
    fn zero_height_is_a_sphere() {
        let capsule = Capsule::new(0.7, 0.).unwrap();
        let sphere = Sphere::new(0.7).unwrap();
        assert_eq!(capsule.volume(), sphere.volume());
        assert_eq!(capsule.gyration(), sphere.gyration());
        assert_eq!(capsule.bounds(Frame::IDENTITY), sphere.bounds());
        assert_eq!(
            capsule.contact_sphere(Frame::IDENTITY, Vec3::Z, 0.5, 0.),
            sphere_sphere(Vec3::ZERO, 0.7, Vec3::Z, 0.5, 0.)
        );
    }
}

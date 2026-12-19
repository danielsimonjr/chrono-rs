//! Common narrow phase for rigid bodies and URDF self-contact.
use super::{sphere_sphere, Aabb, Capsule, Contact, Cuboid, Cylinder, Sphere};
use crate::math::Frame;

#[derive(Clone, Copy)]
pub(crate) enum Primitive {
    Sphere(Sphere),
    Cuboid(Cuboid),
    Capsule(Capsule),
    Cylinder(Cylinder),
}

impl Primitive {
    /// Bullet enlarges the radius of round shapes and each half-extent
    /// of boxes and cylinders. The capsule's axis segment stays fixed.
    pub(crate) fn expanded(self, margin: f64) -> Option<Self> {
        if margin == 0. {
            return Some(self);
        }
        if !margin.is_finite() || margin < 0. {
            return None;
        }
        Some(match self {
            Self::Sphere(s) => Self::Sphere(Sphere::new(s.radius() + margin)?),
            Self::Cuboid(s) => Self::Cuboid(Cuboid::new(s.lengths() + super::splat(2. * margin))?),
            Self::Cylinder(s) => Self::Cylinder(Cylinder::new(
                s.radius() + margin,
                s.height() + 2. * margin,
            )?),
            Self::Capsule(s) => Self::Capsule(Capsule::new(s.radius() + margin, s.height())?),
        })
    }

    /// Physical witnesses for sphere pairs within a separation band.
    pub(crate) fn sphere_with_margin(
        self,
        fa: Frame,
        b: Sphere,
        fb: Frame,
        margin: f64,
        bullet: bool,
    ) -> Option<Contact> {
        // The geometry helpers use a strict cutoff. For sphere pairs
        // Bullet includes the outer boundary on sphere/box
        // and sphere/sphere. Widen only the preliminary distance check
        // and enforce the exact signed gap on the returned witnesses.
        let inclusive =
            (bullet || margin > 0.) && matches!(self, Self::Cuboid(_) | Self::Sphere(_));
        let limit = if inclusive {
            margin + b.radius()
        } else {
            margin
        };
        let contact = match self {
            Self::Cylinder(a) => a.contact_sphere(fa, fb.position, b.radius(), limit),
            Self::Capsule(a) => a.contact_sphere(fa, fb.position, b.radius(), limit),
            Self::Cuboid(a) => a.contact_sphere(fa, fb.position, b, limit),
            Self::Sphere(a) => {
                sphere_sphere(fa.position, a.radius(), fb.position, b.radius(), limit)
            }
        }?;
        (!inclusive || contact.depth <= margin).then_some(contact)
    }

    pub(crate) fn bounds(self, frame: Frame) -> Aabb {
        match self {
            Self::Sphere(s) => {
                let half = super::splat(s.radius());
                Aabb {
                    min: frame.position - half,
                    max: frame.position + half,
                }
            }
            Self::Cuboid(s) => s.bounds().transform(frame),
            Self::Capsule(s) => s.bounds(frame),
            Self::Cylinder(s) => s.bounds(frame),
        }
    }

    /// Emit surface points and normal in the supplied order. Single-contact
    /// pairs (including sphere clouds) need no temporary heap allocation.
    pub(crate) fn contacts(self, fa: Frame, other: Self, fb: Frame, emit: &mut dyn FnMut(Contact)) {
        use Primitive::*;
        let manifold = match (self, other) {
            (Cylinder(a), Cylinder(b)) => a.contact_cylinder(fa, b, fb),
            (Cylinder(a), Cuboid(b)) => a.contact_cuboid(fa, b, fb),
            (Cylinder(a), Capsule(b)) => a.contact_capsule(fa, b, fb),
            (Cuboid(a), Cuboid(b)) => a.contact_cuboid(fa, b, fb),
            (Cuboid(a), Capsule(b)) => a.contact_capsule(fa, b, fb),
            (Capsule(a), Capsule(b)) => a.contact_capsule(fa, b, fb),
            (a, Sphere(b)) => {
                let contact = a.sphere_with_margin(fa, b, fb, 0., false);
                if let Some(hit) = contact {
                    emit(hit);
                }
                return;
            }
            (Sphere(_), _) | (Capsule(_), Cuboid(_) | Cylinder(_)) | (Cuboid(_), Cylinder(_)) => {
                return other.contacts(fb, self, fa, &mut |mut hit| {
                    hit.normal = -hit.normal;
                    std::mem::swap(&mut hit.point_a, &mut hit.point_b);
                    emit(hit);
                });
            }
        };
        manifold.into_iter().for_each(emit);
    }
}

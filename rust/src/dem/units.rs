//! Simulation units and the subdomain partition of the granular solver.
//!
//! The C++ class `ChSystemDem_impl` runs in scaled simulation units (SU) and
//! stores each sphere as an owner subdomain (SD) plus an integer position
//! inside it. [SimulationUnits] reproduces `get_max_K`, `switchToSimUnits`,
//! `combineMaterialSurface`, `partitionBD` and `copyConstSphereDataToDevice`
//! of `ChSystemDem_impl.cpp`, the mesh override of `get_max_K` in
//! `ChSystemDemMesh_impl.cpp`, and the position conversions
//! `SetParticlePosition` and `GetParticlePosition`. The casts follow the
//! compiled code: inputs that C++ stores as `float` round to f32 first.
//!
//! User units (UU) are any consistent set of length, mass and time units.
//! Every conversion factor below gives the size of one SU in UU.
use super::Material;
use crate::math::Vec3;

/// Average number of sphere diameters along one subdomain edge
/// (`AVERAGE_SPHERES_PER_SD_X_DIR` in `ChDemDefines.h`).
pub const SPHERES_PER_SUBDOMAIN: f64 = 3.5;

/// The inputs of `ChSystemDem` that the simulation units depend on, in UU.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UnitSettings {
    pub radius: f64,
    pub density: f64,
    /// Edge lengths of the big domain.
    pub size: Vec3,
    /// Centre of the big domain.
    pub origin: Vec3,
    pub gravity: Vec3,
    /// Fixed step size (`SetFixedStepSize`).
    pub step: f64,
    /// `SetPsiFactors`: time, length and radius factors. The defaults are
    /// 32, 16 and 1.
    pub psi: (u32, u32, f64),
    /// `EnableMinLength`: refine the length unit until the largest box edge
    /// spans `i32::MAX` units. On by default in C++.
    pub min_length: bool,
    /// Sphere-to-sphere and sphere-to-wall normal stiffness in force per
    /// length (`SetKn_SPH2SPH`, `SetKn_SPH2WALL`).
    pub normal_stiffness: [f64; 2],
    /// Sphere and wall materials. A zero Young modulus gives zero effective
    /// moduli, as in C++.
    pub materials: [Material; 2],
    /// `UseMaterialBasedModel`: the materials, not the normal stiffnesses,
    /// set the time and length units.
    pub material_law: bool,
    /// The sphere-to-mesh normal stiffness and the mesh material of a
    /// `ChSystemDemMesh`, which overrides `get_max_K`.
    pub mesh: Option<(f64, Material)>,
    /// Sphere-to-sphere and sphere-to-wall tangential stiffness, normal
    /// damping and tangential damping, converted for the coefficient law.
    pub tangential: [f64; 2],
    pub normal_damping: [f64; 2],
    pub tangential_damping: [f64; 2],
    /// Cohesion and wall adhesion as ratios to the gravity magnitude.
    pub cohesion: f64,
    pub adhesion: f64,
    /// Rolling resistance coefficients, sphere-to-sphere and sphere-to-wall.
    pub rolling: [f64; 2],
    /// With the material law, `ChSystemDem_impl::get_max_K` takes the wall
    /// compliance from the Poisson ratio of the spheres
    /// (`ChSystemDem_impl.cpp:848`), while the mesh override uses the wall
    /// ratio. By default both use the wall ratio. Set this to reproduce the
    /// compiled base class.
    pub compiled_quirks: bool,
}

impl Default for UnitSettings {
    fn default() -> Self {
        Self {
            radius: 1.,
            density: 1.,
            size: Vec3::new(1., 1., 1.),
            origin: Vec3::ZERO,
            gravity: Vec3::new(0., 0., -9.81),
            step: 1e-4,
            psi: (32, 16, 1.),
            min_length: true,
            normal_stiffness: [1., 1.],
            materials: [Material {
                young: 0.,
                poisson: 0.,
                restitution: 0.,
            }; 2],
            material_law: false,
            mesh: None,
            tangential: [0.; 2],
            normal_damping: [0.; 2],
            tangential_damping: [0.; 2],
            cohesion: 0.,
            adhesion: 0.,
            rolling: [0.; 2],
            compiled_quirks: false,
        }
    }
}

/// Conversion factors, SU parameters and the subdomain partition.
///
/// A position in SU is an integer. Pairs of values are sphere-to-sphere
/// first, then sphere-to-wall.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimulationUnits {
    /// One SU of mass (the sphere mass), time, length, velocity, force and
    /// torque, in UU.
    pub mass: f64,
    pub time: f64,
    pub length: f64,
    pub velocity: f64,
    pub force: f64,
    pub torque: f64,
    /// The fixed step and the sphere radius in SU.
    pub step: f32,
    pub radius: u32,
    pub gravity: [f32; 3],
    /// Cohesion and adhesion accelerations in SU.
    pub cohesion: f32,
    pub adhesion: f32,
    pub normal_stiffness: [f32; 2],
    pub tangential_stiffness: [f32; 2],
    pub normal_damping: [f32; 2],
    pub tangential_damping: [f32; 2],
    /// Effective Young and shear moduli of the material law.
    pub young: [f32; 2],
    pub shear: [f32; 2],
    pub restitution: [f32; 2],
    pub rolling: [f32; 2],
    /// Subdomains along X, Y and Z. Each count is even.
    pub subdomains: [u32; 3],
    /// Subdomain edges in SU.
    pub subdomain_size: [u32; 3],
    /// Lower corner of the big domain in SU.
    pub frame: [i64; 3],
    /// Moment of inertia over radius in SU, for a unit SU mass.
    pub inertia_by_radius: f32,
}

/// The integer form of a position: the owner subdomain and the offset in SU
/// from its lower corner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LocalPosition {
    pub subdomain: u32,
    pub offset: [i32; 3],
}

impl SimulationUnits {
    /// Derive the units as `ChSystemDem::Initialize` does. Returns `None` when
    /// an input is not positive and finite where C++ divides by it, when
    /// gravity vanishes (the length unit is zero), or when a count or a size
    /// in SU exceeds its C++ integer type.
    pub fn new(settings: &UnitSettings) -> Option<Self> {
        let s = settings;
        let f = |v: f64| v as f32;
        let positive = |v: f32| v.is_finite() && v > 0.;
        let radius = f(s.radius);
        let size = [f(s.size.x), f(s.size.y), f(s.size.z)];
        let origin = [f(s.origin.x), f(s.origin.y), f(s.origin.z)];
        let gravity = [f(s.gravity.x), f(s.gravity.y), f(s.gravity.z)];
        let (psi_t, psi_l, psi_r) = (s.psi.0, s.psi.1, f(s.psi.2));
        let step = f(s.step);
        let ok = [radius, f(s.density), step, psi_r]
            .into_iter()
            .chain(size)
            .all(positive)
            && origin.iter().chain(&gravity).all(|v| v.is_finite())
            && psi_t > 0
            && psi_l > 0
            && s.finite_coefficients();
        if !ok {
            return None;
        }
        // CH_4_3 * CH_PI * r * r * r * density, with float inputs.
        let mass = 4.0 / 3.0
            * std::f64::consts::PI
            * radius as f64
            * radius as f64
            * radius as f64
            * f(s.density) as f64;
        let k_star = s.max_stiffness(radius)?;
        // The squares are float products, as in the C++ expression.
        let [gx, gy, gz] = gravity;
        let gravity_magnitude = ((gx * gx + gy * gy + gz * gz) as f64).sqrt();
        let time = (mass / k_star).sqrt() / psi_t as f64;
        let hertz = glibc_cbrt(
            mass * mass * gravity_magnitude * gravity_magnitude * radius as f64 / (k_star * k_star),
        ) / psi_l as f64;
        let mut length = ((radius * psi_r) as f64).min(hertz);
        if s.min_length {
            let largest = size[0].max(size[1].max(size[2])) as f64;
            length = (largest / i32::MAX as f64).min(length);
        }
        if !(length.is_finite() && length > 0. && time.is_finite() && time > 0.) {
            return None;
        }
        let acceleration = length / (time * time);
        let stiffness = mass / (time * time);
        let rate = 1. / time;
        let force = mass * acceleration;
        let radius_su = radius as f64 / length;
        let elastic = mass / (length * time * time);
        let pair = |values: [f64; 2], unit: f64| values.map(|v| (v / unit) as f32);
        let [sphere, wall] = s.materials;
        // materialPropertyCombine, then (float)E_eff / E_SU2UU stored as float.
        let combine = |a: Material, b: Material| {
            let inv_e =
                (1. - a.poisson * a.poisson) / a.young + (1. - b.poisson * b.poisson) / b.young;
            let inv_g = 2. * (2. - a.poisson) * (1. + a.poisson) / a.young
                + 2. * (2. - b.poisson) * (1. + b.poisson) / b.young;
            [1. / inv_e, 1. / inv_g].map(|v| (f(v) as f64 / elastic) as f32)
        };
        let [es, gs] = combine(sphere, sphere);
        let [ew, gw] = combine(sphere, wall);
        let mut units = Self {
            mass,
            time,
            length,
            velocity: length / time,
            force,
            torque: force * length,
            step: (step as f64 / time) as f32,
            radius: integer(radius_su)?,
            gravity: gravity.map(|g| (g as f64 / acceleration) as f32),
            cohesion: (gravity_magnitude * f(s.cohesion) as f64 / acceleration) as f32,
            adhesion: (gravity_magnitude * f(s.adhesion) as f64 / acceleration) as f32,
            normal_stiffness: pair(s.normal_stiffness, stiffness),
            tangential_stiffness: pair(s.tangential, stiffness),
            normal_damping: pair(s.normal_damping, rate),
            tangential_damping: pair(s.tangential_damping, rate),
            young: [es, ew],
            shear: [gs, gw],
            restitution: [
                sphere.restitution as f32,
                sphere.restitution.min(wall.restitution) as f32,
            ],
            rolling: s.rolling.map(|r| r as f32),
            subdomains: [0; 3],
            subdomain_size: [0; 3],
            frame: [0; 3],
            inertia_by_radius: 0.,
        };
        // partitionBD: an even count of subdomains of about 3.5 diameters.
        let scale = 2.0 * radius as f64 * SPHERES_PER_SUBDOMAIN;
        for axis in 0..3 {
            let mut count = integer((size[axis] as f64 / scale).ceil())?;
            count += count & 1;
            let edge = integer((size[axis] as f64 / (count as f64 * length)).ceil())?;
            if edge > i32::MAX as u32 {
                return None;
            }
            let extent = count as i64 * edge as i64;
            let corner = -0.5 * extent as f64 + origin[axis] as f64 / length;
            if corner.is_nan() || corner.abs() >= i64::MAX as f64 {
                return None;
            }
            units.subdomains[axis] = count;
            units.subdomain_size[axis] = edge;
            units.frame[axis] = corner as i64;
        }
        units.subdomain_count()?;
        units.inertia_by_radius = (2.0 / 5.0 * units.radius as f64) as f32;
        Some(units)
    }

    /// `GetNumSDs`: the number of subdomains, if it fits in a `u32`.
    pub fn subdomain_count(&self) -> Option<u32> {
        let [x, y, z] = self.subdomains;
        x.checked_mul(y)?.checked_mul(z)
    }

    /// Upper corner of the big domain relative to [SimulationUnits::frame],
    /// in SU (`max_x_pos` and its siblings).
    pub fn extent(&self) -> [i64; 3] {
        std::array::from_fn(|k| self.subdomain_size[k] as i64 * self.subdomains[k] as i64)
    }

    /// `SDIDTriplet`: the subdomain indices along X, Y and Z.
    pub fn triplet(&self, subdomain: u32) -> Option<[u32; 3]> {
        if subdomain >= self.subdomain_count()? {
            return None;
        }
        let [_, ny, nz] = self.subdomains;
        Some([subdomain / (ny * nz), subdomain / nz % ny, subdomain % nz])
    }

    /// `SetParticlePosition`: truncate a user position to SU and find its
    /// owner. Returns `None` outside the big domain, where the C++ integer
    /// division would assign a wrong subdomain or an index past the end.
    pub fn local(&self, position: Vec3) -> Option<LocalPosition> {
        let mut subdomain = 0u32;
        let mut offset = [0; 3];
        for (axis, value) in [position.x, position.y, position.z].into_iter().enumerate() {
            let global = value / self.length;
            if global.is_nan() || global.abs() >= i64::MAX as f64 {
                return None;
            }
            let shifted = (global as i64).checked_sub(self.frame[axis])?;
            let edge = self.subdomain_size[axis] as i64;
            if !(0..self.extent()[axis]).contains(&shifted) {
                return None;
            }
            let owner = shifted / edge;
            offset[axis] = (shifted - owner * edge) as i32;
            subdomain = subdomain * self.subdomains[axis] + owner as u32;
        }
        Some(LocalPosition { subdomain, offset })
    }

    /// `GetParticlePosition`: the user position of an integer position, with
    /// the float sums of C++.
    pub fn position(&self, local: LocalPosition) -> Option<[f32; 3]> {
        let owner = self.triplet(local.subdomain)?;
        Some(std::array::from_fn(|k| {
            let l = self.length;
            let mut x = (local.offset[k] as f64 * l) as f32;
            x += (self.frame[k] as f64 * l) as f32;
            x += ((owner[k] as i64 * self.subdomain_size[k] as i64) as f64 * l) as f32;
            x
        }))
    }
}

impl SimulationUnits {
    /// One coordinate of an integer position as the query kernels of
    /// `ChDemSMC.cuh` compute it (`elementalZLocalToGlobal`,
    /// `elementalZAboveValue`, `elementalXAboveValue`): each term is added in
    /// double precision to a float sum. This differs in the last bits from
    /// [SimulationUnits::position], which rounds each term first. Axis 0 is X.
    pub fn coordinate(&self, local: LocalPosition, axis: usize) -> Option<f32> {
        let owner = *self.triplet(local.subdomain)?.get(axis)?;
        let l = self.length;
        let mut x = (local.offset[axis] as f64 * l) as f32;
        x = (x as f64 + self.frame[axis] as f64 * l) as f32;
        x = (x as f64 + (owner as i64 * self.subdomain_size[axis] as i64) as f64 * l) as f32;
        Some(x)
    }

    /// `GetNumParticleAboveZ` (axis 2) and `GetNumParticleAboveX` (axis 0):
    /// the grains whose coordinate is at or above `value`. Returns `None`
    /// without grains, where C++ stops with an error, or for an invalid
    /// position or axis.
    pub fn count_at_or_above(
        &self,
        grains: &[LocalPosition],
        axis: usize,
        value: f32,
    ) -> Option<usize> {
        let mut count = 0;
        for &grain in grains {
            count += usize::from(self.coordinate(grain, axis)? >= value);
        }
        (!grains.is_empty()).then_some(count)
    }

    /// `GetMaxParticleZ(false)` and `GetMaxParticleZ(true)` along any axis:
    /// the smallest and largest coordinate of the grains.
    pub fn range(&self, grains: &[LocalPosition], axis: usize) -> Option<[f32; 2]> {
        let mut range: Option<[f32; 2]> = None;
        for &grain in grains {
            let x = self.coordinate(grain, axis)?;
            let [low, high] = range.unwrap_or([x, x]);
            range = Some([low.min(x), high.max(x)]);
        }
        range
    }
}

impl UnitSettings {
    // Stiffness, damping, attraction, rolling and material inputs that C++
    // only scales must still be finite.
    fn finite_coefficients(&self) -> bool {
        let materials = self
            .materials
            .iter()
            .chain(self.mesh.as_ref().map(|(_, m)| m));
        let mut values = [
            self.normal_stiffness,
            self.tangential,
            self.normal_damping,
            self.tangential_damping,
            self.rolling,
            [self.cohesion, self.adhesion],
        ]
        .into_iter()
        .flatten()
        .chain(self.mesh.map(|(k, _)| k))
        .chain(materials.flat_map(|m| [m.young, m.poisson, m.restitution]));
        values.all(f64::is_finite)
    }

    // get_max_K of ChSystemDem_impl, or of ChSystemDemMesh_impl with a mesh.
    fn max_stiffness(&self, radius: f32) -> Option<f64> {
        let [sphere, wall] = self.materials;
        let k = if self.material_law {
            let valid = |m: &Material| m.young.is_finite() && m.young > 0. && m.poisson.is_finite();
            if !(valid(&sphere) && valid(&wall) && self.mesh.as_ref().is_none_or(|(_, m)| valid(m)))
            {
                return None;
            }
            let sigma = |young: f64, poisson: f64| (1. - poisson.powi(2)) / young;
            let s = sigma(sphere.young, sphere.poisson);
            let wall_poisson = if self.compiled_quirks && self.mesh.is_none() {
                sphere.poisson
            } else {
                wall.poisson
            };
            let mut softest = s.min(sigma(wall.young, wall_poisson));
            if let Some((_, m)) = self.mesh {
                softest = softest.min(sigma(m.young, m.poisson));
            }
            // std::sqrt of the float radius is a float square root.
            4.0 / (3.0 * (s + softest)) * radius.sqrt() as f64
        } else {
            let k = self.normal_stiffness[0].max(self.normal_stiffness[1]);
            self.mesh.map_or(k, |(m, _)| k.max(m))
        };
        (k.is_finite() && k > 0.).then_some(k)
    }
}

// The cube root of glibc (sysdeps/ieee754/dbl-64/s_cbrt.c), with its
// constants in shortest form, which the
// compiled C++ calls through std::cbrt on Linux. It is not correctly rounded,
// and f64::cbrt differs from it in the last bit for some inputs. That bit
// reaches the f32 results of SimulationUnits::coordinate where the frame and
// the subdomain offset cancel.
fn glibc_cbrt(x: f64) -> f64 {
    if x == 0. || !x.is_finite() {
        return x + x;
    }
    let (xm, xe) = frexp(x.abs());
    let u = 0.35489576504391984
        + (1.508191937815849
            + (-2.114994941673713
                + (2.4469312256353444
                    + (-1.8346927748361308
                        + (0.7849323449766392 - 0.14526389938548637 * xm) * xm)
                        * xm)
                    * xm)
                * xm)
            * xm;
    let t2 = u * u * u;
    const CBRT2: f64 = 1.2599210498948732;
    const SQR_CBRT2: f64 = 1.5874010519681996;
    let factor = [1.0 / SQR_CBRT2, 1.0 / CBRT2, 1.0, CBRT2, SQR_CBRT2];
    // C division and remainder truncate toward zero, as in Rust.
    let ym = u * (t2 + 2.0 * xm) / (2.0 * t2 + xm) * factor[(2 + xe % 3) as usize];
    ldexp(if x > 0. { ym } else { -ym }, xe / 3)
}

// The fraction in [0.5, 1) and the exponent of a finite nonzero value.
fn frexp(x: f64) -> (f64, i32) {
    let mut bits = x.to_bits();
    let mut shift = 0;
    if (bits >> 52) & 0x7ff == 0 {
        // Normalize a subnormal value first.
        bits = (x * 2f64.powi(64)).to_bits();
        shift = -64;
    }
    let exponent = ((bits >> 52) & 0x7ff) as i32 - 1022 + shift;
    (
        f64::from_bits((bits & !(0x7ff << 52)) | (1022 << 52)),
        exponent,
    )
}

// x times 2^e, with one rounding for a subnormal result.
fn ldexp(x: f64, e: i32) -> f64 {
    // The cube root keeps the exponent within [-358, 342], so two exact
    // power-of-two factors suffice.
    let half = e / 2;
    x * 2f64.powi(half) * 2f64.powi(e - half)
}

// A nonnegative value that C++ converts to `unsigned int`.
fn integer(value: f64) -> Option<u32> {
    (value >= 0. && value < u32::MAX as f64 + 1.).then_some(value as u32)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn settings() -> UnitSettings {
        UnitSettings {
            radius: 0.5,
            density: 2500.,
            size: Vec3::new(40., 30., 50.),
            gravity: Vec3::new(0., 0., -980.),
            normal_stiffness: [1e7, 2e7],
            ..UnitSettings::default()
        }
    }

    #[test]
    fn the_cube_root_follows_glibc() {
        // Results of glibc 2.39 cbrt. The first two are not correctly rounded.
        for (x, root) in [
            (-27., -3.0000000000000004),
            (2., 1.2599210498948734),
            (8e-300, 2e-100),
            (1e-20, 2.1544346900318838e-07),
            (1. / 3., 0.6933612743506347),
            (1e300, 1e100),
            (5e-324, 1.7031839360032601e-108),
            (2.5e-310, 6.299605249474379e-104),
        ] {
            assert_eq!(glibc_cbrt(x), root, "{x:e}");
        }
        assert_ne!(glibc_cbrt(2.), 2f64.cbrt());
        assert!(glibc_cbrt(f64::NAN).is_nan());
        assert_eq!(glibc_cbrt(0.), 0.);
    }

    #[test]
    fn counts_are_even_and_cover_the_box() {
        let units = SimulationUnits::new(&settings()).unwrap();
        assert_eq!(units.subdomains, [12, 10, 16]);
        for k in 0..3 {
            assert!(units.extent()[k] as f64 * units.length >= [40., 30., 50.][k]);
        }
        assert_eq!(units.subdomain_count(), Some(1920));
    }

    #[test]
    fn local_positions_round_trip_and_reject_the_outside() {
        let units = SimulationUnits::new(&settings()).unwrap();
        let local = units.local(Vec3::new(6.2, -9.3, 19.25)).unwrap();
        let back = units.position(local).unwrap();
        assert!((back[0] - 6.2).abs() < 1e-5 && (back[2] - 19.25).abs() < 1e-5);
        assert_eq!(units.local(Vec3::new(0., 0., 26.)), None);
        assert_eq!(units.local(Vec3::new(f64::NAN, 0., 0.)), None);
        assert_eq!(units.triplet(1920), None);
    }

    #[test]
    fn invalid_settings_are_rejected() {
        let zero_gravity = UnitSettings {
            gravity: Vec3::ZERO,
            ..settings()
        };
        assert_eq!(SimulationUnits::new(&zero_gravity), None);
        for bad in [
            UnitSettings {
                radius: 0.,
                ..settings()
            },
            UnitSettings {
                psi: (0, 16, 1.),
                ..settings()
            },
            UnitSettings {
                step: f64::NAN,
                ..settings()
            },
            UnitSettings {
                size: Vec3::new(1., -1., 1.),
                ..settings()
            },
            UnitSettings {
                cohesion: f64::NAN,
                ..settings()
            },
            UnitSettings {
                normal_damping: [0., f64::INFINITY],
                ..settings()
            },
            UnitSettings {
                rolling: [f64::NAN, 0.],
                ..settings()
            },
        ] {
            assert_eq!(SimulationUnits::new(&bad), None);
        }
    }

    #[test]
    fn wall_compliance_uses_the_wall_ratio_unless_compiled_quirks() {
        let sphere = Material {
            young: 7e10,
            poisson: 0.22,
            restitution: 0.6,
        };
        let wall = Material {
            young: 2e11,
            poisson: 0.45,
            restitution: 0.8,
        };
        let law = |compiled_quirks| UnitSettings {
            materials: [sphere, wall],
            material_law: true,
            compiled_quirks,
            ..settings()
        };
        let sigma = |e: f64, nu: f64| (1. - nu * nu) / e;
        let s = sigma(7e10, 0.22);
        let expected = |nu| 4. / (3. * (s + sigma(2e11, nu))) * 0.5f32.sqrt() as f64;
        assert_eq!(law(false).max_stiffness(0.5), Some(expected(0.45)));
        assert_eq!(law(true).max_stiffness(0.5), Some(expected(0.22)));
        // The mesh override always uses the wall ratio.
        let mesh = UnitSettings {
            mesh: Some((0., wall)),
            ..law(true)
        };
        assert_eq!(mesh.max_stiffness(0.5), Some(expected(0.45)));
        assert_ne!(
            SimulationUnits::new(&law(true)),
            SimulationUnits::new(&law(false))
        );
    }
}

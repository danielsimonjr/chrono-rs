//! Soil Contact Model (SCM) at one terrain grid node, following
//! `SCMTerrain::SetSoilParameters` and `SCMLoader::ComputeInternalForces`
//! in src/chrono_vehicle/terrain/SCMTerrain.cpp. The caller supplies the
//! contact patch geometry and kinematics. See [crate::scm] for rigid body contact on a grid.
//! [device] packs many nodes for the WebGPU contact kernel.

pub mod device;

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct Soil {
    /// Bekker frictional modulus.
    pub k_phi: f64,
    /// Bekker cohesive modulus.
    pub k_c: f64,
    /// Bekker sinkage exponent.
    pub n: f64,
    /// Mohr-Coulomb cohesion (Pa).
    pub cohesion: f64,
    /// Mohr-Coulomb friction angle (degrees).
    pub friction_deg: f64,
    /// Janosi-Hanamoto shear displacement scale (m).
    pub janosi: f64,
    /// Elastic stiffness per area (Pa/m), floored at k_phi as in Chrono.
    pub elastic: f64,
    /// Normal damping per area (Pa·s/m).
    pub damping: f64,
}

impl Default for Soil {
    fn default() -> Self {
        Self {
            k_phi: 2e6,
            k_c: 0.0,
            n: 1.1,
            cohesion: 50.0,
            friction_deg: 20.0,
            janosi: 0.01,
            elastic: 5e7,
            damping: 0.0,
        }
    }
}

impl Soil {
    pub(crate) fn valid(&self) -> bool {
        [
            self.k_phi,
            self.k_c,
            self.n,
            self.cohesion,
            self.janosi,
            self.elastic,
            self.damping,
        ]
        .iter()
        .all(|v| v.is_finite() && *v >= 0.)
            && self.n > 0.
            && self.janosi > 0.
            && self.elastic.max(self.k_phi) > 0.
            && (0.0..90.0).contains(&self.friction_deg)
    }
}

/// History retained at one terrain node, initially zero.
#[derive(Debug, Default, Copy, Clone, PartialEq)]
pub struct Node {
    /// Residual sinkage after elastic unloading (m).
    pub plastic_sinkage: f64,
    /// Pressure at the last plastic correction (Pa).
    pub yield_pressure: f64,
    /// Accumulated tangential travel (m).
    pub shear_displacement: f64,
}

#[derive(Debug, Copy, Clone, Default)]
pub struct Contact {
    /// Normal displacement below the initial terrain surface (m).
    pub sinkage: f64,
    /// Outward velocity, negative during compression (m/s).
    pub normal_speed: f64,
    /// Magnitude of tangential velocity (m/s).
    pub slip_speed: f64,
    /// Area of the entire contact patch convex hull (m²).
    pub patch_area: f64,
    /// Perimeter of that hull (m).
    pub patch_perimeter: f64,
}

/// Multiply stresses by the area represented by this node to get forces.
#[derive(Debug, Default, Copy, Clone, PartialEq)]
pub struct Stress {
    /// Stress along the outward normal (Pa). Chrono applies signed damping
    /// after the yield correction, so rapid unloading can give negative values.
    pub pressure: f64,
    /// Stress opposing tangential motion (Pa).
    pub shear: f64,
    pub elastic_sinkage: f64,
    /// Rate of plastic sinkage (m/s).
    pub plastic_flow: f64,
}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Error {
    InvalidSoil,
    InvalidContact,
    InvalidHistory,
    Overflow,
}

impl Node {
    /// Advance the local constitutive law by dt seconds. Separation preserves
    /// history and returns zero stresses. Errors leave the node unchanged.
    pub fn step(&mut self, soil: &Soil, contact: Contact, dt: f64) -> Result<Stress, Error> {
        if !soil.valid() {
            return Err(Error::InvalidSoil);
        }
        if !dt.is_finite()
            || dt <= 0.0
            || !contact.sinkage.is_finite()
            || !contact.normal_speed.is_finite()
            || [
                contact.slip_speed,
                contact.patch_area,
                contact.patch_perimeter,
            ]
            .iter()
            .any(|v| !v.is_finite() || *v < 0.0)
        {
            return Err(Error::InvalidContact);
        }
        if !self.plastic_sinkage.is_finite()
            || !self.yield_pressure.is_finite()
            || self.yield_pressure < 0.0
            || !self.shear_displacement.is_finite()
            || self.shear_displacement < 0.0
        {
            return Err(Error::InvalidHistory);
        }

        let stiffness = soil.elastic.max(soil.k_phi);
        let mut pressure = stiffness * (contact.sinkage - self.plastic_sinkage);
        if pressure < 0.0 || contact.sinkage < 0.0 {
            return Ok(Stress::default());
        }
        let mut next = *self;
        next.shear_displacement += contact.slip_speed * dt;
        if pressure > self.yield_pressure {
            // Chrono estimates inverse patch width from perimeter and area.
            let inverse_width = if contact.patch_area < 1e-6 {
                0.0
            } else {
                contact.patch_perimeter / (2.0 * contact.patch_area)
            };
            pressure = (soil.k_phi + inverse_width * soil.k_c) * contact.sinkage.powf(soil.n);
            next.yield_pressure = pressure;
            next.plastic_sinkage = contact.sinkage - pressure / stiffness;
        }

        pressure -= contact.normal_speed * soil.damping;
        let shear_limit = soil.cohesion + pressure * soil.friction_deg.to_radians().tan();
        let shear = shear_limit * -(-next.shear_displacement / soil.janosi).exp_m1();
        let elastic_sinkage = contact.sinkage - next.plastic_sinkage;
        let plastic_flow = (next.plastic_sinkage - self.plastic_sinkage) / dt;
        if ![
            next.shear_displacement,
            pressure,
            shear,
            elastic_sinkage,
            plastic_flow,
        ]
        .iter()
        .all(|v| v.is_finite())
        {
            return Err(Error::Overflow);
        }
        *self = next;
        Ok(Stress {
            pressure,
            shear,
            elastic_sinkage,
            plastic_flow,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bekker_yield_elastic_unloading_and_separation() {
        let soil = Soil {
            k_phi: 1000.0,
            k_c: 200.0,
            n: 1.0,
            elastic: 10000.0,
            ..Soil::default()
        };
        let mut node = Node::default();
        let mut contact = Contact {
            sinkage: 0.1,
            patch_area: 2.0,
            patch_perimeter: 6.0,
            ..Contact::default()
        };
        let stress = node.step(&soil, contact, 0.1).unwrap();
        // (1000 + 200 * 6 / 4) * 0.1 = 130 Pa
        assert_eq!(stress.pressure, 130.0);
        assert!((stress.elastic_sinkage - 0.013).abs() < 1e-12);
        assert!((stress.plastic_flow - 0.87).abs() < 1e-12);
        let yielded = node;
        contact.sinkage = 0.09;
        let unloading = node.step(&soil, contact, 0.1).unwrap();
        assert!((unloading.pressure - 30.0).abs() < 1e-12);
        assert_eq!(node, yielded);
        contact.sinkage = 0.08;
        contact.slip_speed = 2.0;
        assert_eq!(node.step(&soil, contact, 0.1).unwrap(), Stress::default());
        assert_eq!(node, yielded);
    }

    #[test]
    fn janosi_shear_uses_accumulated_slip_and_damped_pressure() {
        let soil = Soil {
            k_phi: 1000.0,
            k_c: 1e6,
            n: 1.0,
            cohesion: 10.0,
            friction_deg: 45.0,
            damping: 100.0,
            ..Soil::default()
        };
        // A degenerate patch omits Kc. Damping raises stress above yield.
        let contact = Contact {
            sinkage: 0.1,
            normal_speed: -0.5,
            slip_speed: 0.05,
            ..Contact::default()
        };
        let mut node = Node::default();
        for i in 1..=2 {
            let stress = node.step(&soil, contact, 0.1).unwrap();
            assert_eq!(node.yield_pressure, 100.0);
            assert!((stress.pressure - 150.0).abs() < 1e-9);
            let expected = 160.0 * (1.0 - (-0.5 * i as f64).exp());
            assert!((stress.shear - expected).abs() < 1e-9);
        }
    }

    #[test]
    fn invalid_input_and_overflow_leave_history_unchanged() {
        let mut node = Node::default();
        let invalid = Soil {
            janosi: 0.0,
            ..Soil::default()
        };
        assert_eq!(
            node.step(&invalid, Contact::default(), 0.1),
            Err(Error::InvalidSoil)
        );
        let contact = Contact {
            sinkage: 0.1,
            slip_speed: f64::MAX,
            ..Contact::default()
        };
        assert_eq!(
            node.step(&Soil::default(), contact, 2.0),
            Err(Error::Overflow)
        );
        assert_eq!(node, Node::default());
    }
}

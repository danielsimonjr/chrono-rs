//! Double-acting cylinder from ChHydraulicCircuit.cpp (ChHydraulicCylinder).
use std::f64::consts::PI;

/// SI units. Chamber arrays are ordered piston side, then rod side.
/// Positive stroke and speed correspond to rod extension.
#[derive(Clone, Copy, Debug)]
pub struct Cylinder {
    pub piston_diameter: f64,
    pub rod_diameter: f64,
    /// Chamber lengths at zero stroke, in metres.
    pub lengths: [f64; 2],
}

impl Default for Cylinder {
    fn default() -> Self {
        Self {
            piston_diameter: 0.08,
            rod_diameter: 0.035,
            lengths: [0.15; 2],
        }
    }
}

fn positive(values: [f64; 2]) -> bool {
    values.into_iter().all(|v| v.is_finite() && v > 0.)
}

impl Cylinder {
    /// Effective pressure areas in square metres. A zero rod diameter
    /// represents an ideal cylinder with equal areas on both sides.
    pub fn areas(&self) -> Result<[f64; 2], String> {
        let piston = self.piston_diameter;
        let rod = self.rod_diameter;
        let full = PI * piston * piston / 4.;
        let areas = [full, full - PI * rod * rod / 4.];
        if piston <= 0. || rod < 0. || rod >= piston || !positive(areas) {
            return Err("invalid hydraulic cylinder diameters".into());
        }
        Ok(areas)
    }

    /// Current chamber lengths in metres. Neither chamber may close completely.
    pub fn chamber_lengths(&self, stroke: f64) -> Result<[f64; 2], String> {
        let current = [self.lengths[0] + stroke, self.lengths[1] - stroke];
        if !positive(self.lengths) || !positive(current) {
            return Err("hydraulic chamber lengths must be finite and positive".into());
        }
        Ok(current)
    }

    /// Current fluid volumes inside the cylinder in cubic metres.
    pub fn volumes(&self, stroke: f64) -> Result<[f64; 2], String> {
        let [a, b] = self.areas()?;
        let [l, r] = self.chamber_lengths(stroke)?;
        let volumes = [a * l, b * r];
        if !positive(volumes) {
            return Err("invalid hydraulic chamber volume".into());
        }
        Ok(volumes)
    }

    /// Rod force in newtons from chamber pressures in pascals, viscous
    /// drag and Chrono's spring-damper stops in the final 8 mm of travel.
    pub fn force(&self, pressure: [f64; 2], stroke: f64, speed: f64) -> Result<f64, String> {
        const STOP: f64 = 0.008;
        const STIFFNESS: f64 = 1e7;
        const DAMPING: f64 = 5e3;
        const DRAG: f64 = 1e5;
        let [a, b] = self.areas()?;
        let [l, r] = self.chamber_lengths(stroke)?;
        let stop_force = if l <= STOP {
            STIFFNESS * (STOP - l) - DAMPING * speed
        } else if r <= STOP {
            -STIFFNESS * (STOP - r) - DAMPING * speed
        } else {
            0.
        };
        let force = pressure[0] * a - pressure[1] * b - DRAG * speed + stop_force;
        if !force.is_finite() {
            return Err("nonfinite hydraulic cylinder force".into());
        }
        Ok(force)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_geometry_volumes_and_pressure_force() {
        let c = Cylinder::default();
        let [a, b] = c.areas().unwrap();
        assert!((a - 0.00502654824574367).abs() < 1e-17);
        assert!((b - 0.004064435495581795).abs() < 1e-17);
        let [piston, rod] = c.volumes(0.05).unwrap();
        assert!((piston - 0.2 * a).abs() < 1e-17);
        assert!((rod - 0.1 * b).abs() < 1e-17);
        let force = c.force([3.3e6, 4.4e6], 0., 0.01).unwrap();
        assert!((force + 2295.9069696057886).abs() < 1e-9);
    }

    #[test]
    fn stops_restore_in_opposite_directions_and_damp_motion() {
        let c = Cylinder::default();
        for sign in [-1., 1.] {
            let f = c.force([0.; 2], sign * 0.145, sign * 0.1).unwrap();
            assert!((f + sign * 40500.).abs() < 1e-8);
            assert_eq!(
                c.force([0.; 2], sign * 0.14, sign * 0.1).unwrap(),
                -sign * 10000.
            );
        }
        let edge = Cylinder {
            lengths: [0.008, 0.1],
            ..c
        };
        assert_eq!(edge.force([0.; 2], 0., 1.).unwrap(), -105000.);
    }

    #[test]
    fn rejects_closed_chambers_bad_dimensions_and_overflow() {
        let c = Cylinder::default();
        for stroke in [-0.15, 0.15, 0.16, f64::NAN] {
            assert!(c.volumes(stroke).is_err());
            assert!(c.force([0.; 2], stroke, 0.).is_err());
        }
        for rod in [-0.1, 0.08, f64::NAN] {
            assert!(Cylinder {
                rod_diameter: rod,
                ..c
            }
            .areas()
            .is_err());
        }
        assert!(Cylinder {
            lengths: [0., 0.1],
            ..c
        }
        .chamber_lengths(0.01)
        .is_err());
        assert!(Cylinder {
            piston_diameter: f64::MAX,
            ..c
        }
        .areas()
        .is_err());
        assert!(Cylinder {
            piston_diameter: 2.,
            lengths: [f64::MAX, 1.],
            ..c
        }
        .volumes(0.)
        .is_err());
        assert!(c.force([0., f64::INFINITY], 0., 0.).is_err());
        assert!(c.force([0.; 2], 0., f64::MAX).is_err());
    }
}

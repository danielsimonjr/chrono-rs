//! Translational spring and damper force laws from Chrono's ChForceFunctors.
//! A positive force pushes the endpoints apart. Length and extension speed
//! are measured in metres and metres per second.

use crate::{shaft::lookup, vehicle_json::Object};

/// Force as a function of spring extension or extension speed.
#[derive(Clone, Debug, PartialEq)]
pub enum Response {
    Linear(f64),
    /// `[argument, force]` rows with strictly increasing arguments.
    /// ChFunctionInterp holds the nearest endpoint outside the table.
    Curve(Vec<[f64; 2]>),
}

impl Response {
    fn valid(&self) -> bool {
        match self {
            Self::Linear(c) => c.is_finite() && *c >= 0.,
            Self::Curve(rows) => {
                !rows.is_empty()
                    && rows.iter().flatten().all(|v| v.is_finite())
                    && rows.windows(2).all(|w| w[0][0] < w[1][0])
            }
        }
    }

    fn evaluate(&self, x: f64) -> f64 {
        match self {
            Self::Linear(c) => c * x,
            Self::Curve(rows) if rows.is_empty() => f64::NAN,
            Self::Curve(rows) => lookup(rows, x),
        }
    }

    fn read(part: &Object, coefficient: &str, curve: &str) -> Option<Self> {
        if part.contains(curve) {
            let mut rows = part.pairs(curve)?.to_vec();
            // Chrono inserts into an ordered map. Duplicate keys fail validation.
            rows.sort_unstable_by(|a, b| a[0].total_cmp(&b[0]));
            Some(Self::Curve(rows))
        } else {
            Some(Self::Linear(part.number_or(coefficient, 0.)?))
        }
    }
}

/// Force law for one TSDA. A missing spring or damper is represented by
/// a zero linear coefficient.
#[derive(Clone, Debug, PartialEq)]
pub struct ForceLaw {
    pub rest_length: f64,
    pub spring: Response,
    pub damper: Response,
    /// Minimum and maximum absolute lengths at which the stops engage.
    pub stops: Option<[f64; 2]>,
    /// Constant additive force in newtons.
    pub preload: f64,
}

// SpringForce::enable_stops uses the same curve in bump and rebound.
const STOP: [[f64; 2]; 11] = [
    [0., 0.],
    [0.002, 200.],
    [0.004, 400.],
    [0.006, 600.],
    [0.008, 800.],
    [0.010, 1000.],
    [0.020, 2500.],
    [0.030, 4500.],
    [0.040, 7500.],
    [0.050, 12500.],
    [0.060, 125000.],
];

impl ForceLaw {
    pub fn valid(&self) -> bool {
        self.rest_length.is_finite()
            && self.rest_length >= 0.
            && self.preload.is_finite()
            && self.spring.valid()
            && self.damper.valid()
            && self
                .stops
                .is_none_or(|[min, max]| min >= 0. && min < max && max.is_finite())
    }

    /// Evaluate a validated law. Positive velocity extends the element.
    pub fn force(&self, length: f64, velocity: f64) -> f64 {
        if !length.is_finite() || !velocity.is_finite() {
            return f64::NAN;
        }
        let stop = match self.stops {
            Some([min, _]) if length < min => lookup(&STOP, min - length),
            Some([_, max]) if length > max => -lookup(&STOP, length - max),
            _ => 0.,
        };
        self.preload
            - self.spring.evaluate(length - self.rest_length)
            - self.damper.evaluate(velocity)
            + stop
    }

    /// Parse a single Chrono spring, shock or combined TSDA object.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_object(&Object::parse_tabulated(text)?)
    }

    pub(crate) fn from_object(part: &Object) -> Option<Self> {
        const K: &str = "Spring Coefficient";
        const C: &str = "Damping Coefficient";
        const SPRING: &str = "Spring Curve Data";
        const DAMPER: &str = "Damping Curve Data";
        const MIN: &str = "Minimum Length";
        const MAX: &str = "Maximum Length";

        // ReadTSDAFunctorJSON gives curves priority over *all* linear terms.
        // Reject ambiguous descriptions instead of losing one of the terms.
        let linear = part.contains(K) || part.contains(C);
        let tabulated = part.contains(SPRING) || part.contains(DAMPER);
        if linear == tabulated
            || [
                "Degressivity Compression",
                "Degressivity Expansion",
                "Map Data",
                "Deformation",
            ]
            .iter()
            .any(|k| part.contains(k))
        {
            return None;
        }
        let rest_length = if part.contains(K) || part.contains(SPRING) {
            part.number("Free Length")?
        } else {
            // Damper-only functors have no preload, reference length or stops.
            if ["Preload", "Free Length", MIN, MAX]
                .iter()
                .any(|k| part.contains(k))
            {
                return None;
            }
            0.
        };
        let stops = if part.contains(MIN) || part.contains(MAX) {
            Some([part.number(MIN)?, part.number(MAX)?])
        } else {
            None
        };
        let law = Self {
            rest_length,
            spring: Response::read(part, K, SPRING)?,
            damper: Response::read(part, C, DAMPER)?,
            stops,
            preload: part.number_or("Preload", 0.)?,
        };
        law.valid().then_some(law)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(x: f64, expected: f64) {
        assert!((x - expected).abs() < 1e-8, "{x} vs {expected}");
    }

    #[test]
    fn reduced_hmmwv_linear_shock() {
        let part = Object::parse_tabulated(include_str!(
            "../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json"
        ))
        .unwrap();
        let shock = ForceLaw::from_object(part.object("Shock").unwrap()).unwrap();
        close(shock.force(0.329, 0.1), 1670.62 - 6006.8);
        close(shock.force(0.339, -0.1), 6006.8);
    }

    #[test]
    fn polaris_tables_preserve_zero_extension_load_and_asymmetric_damping() {
        let part = Object::parse_tabulated(include_str!(
            "../../data/vehicle/Polaris/Polaris_Front_DoubleWishbone.json"
        ))
        .unwrap();
        let spring = ForceLaw::from_object(part.object("Spring").unwrap()).unwrap();
        let shock = ForceLaw::from_object(part.object("Shock").unwrap()).unwrap();
        close(spring.force(0.475653, 2.), 3848.384815);
        close(spring.force(0.2, 0.), 14801.48006);
        close(spring.force(0.7, 0.), -3700.370014);
        close(shock.force(0.5, -0.23), 943.5);
        close(shock.force(0.4, 0.23), -2437.5);
        close(shock.force(0.3, 5.), -15000.);
    }

    #[test]
    fn combined_curves_preload_and_absolute_travel_stops() {
        let law = ForceLaw::from_json(
            r#"{
            "Free Length": 1, "Preload": 7,
            "Minimum Length": 0.9, "Maximum Length": 1.1,
            "Spring Curve Data": [[1,100],[-1,-100]],
            "Damping Curve Data": [[-2,-20],[2,20]]
        }"#,
        )
        .unwrap();
        close(law.force(1., 0.), 7.);
        close(law.force(0.9, 1.), 7.);
        close(law.force(1.1, -1.), 7.);
        close(law.force(0.885, -1.), 7. + 11.5 + 10. + 1750.);
        close(law.force(1.155, 1.), 7. - 15.5 - 10. - 68750.);
        close(law.force(0.7, 0.), 7. + 30. + 125000.);
        close(law.force(1.3, 0.), 7. - 30. - 125000.);
    }

    #[test]
    fn rejects_ambiguous_unsupported_and_incomplete_laws() {
        for text in [
            r#"{}"#,
            r#"{"Spring Coefficient":10}"#,
            r#"{"Spring Coefficient":-1,"Free Length":1}"#,
            r#"{"Free Length":1,"Spring Coefficient":2,"Maximum Length":3}"#,
            r#"{"Free Length":1,"Spring Coefficient":2,"Minimum Length":3,"Maximum Length":2}"#,
            r#"{"Free Length":1,"Spring Coefficient":2,"Preload":"bad"}"#,
            r#"{"Damping Coefficient":2,"Degressivity Expansion":1}"#,
            r#"{"Damping Coefficient":2,"Map Data":[[0,1]]}"#,
            r#"{"Damping Coefficient":2,"Deformation":[0,1]}"#,
            r#"{"Damping Coefficient":2,"Preload":1}"#,
            r#"{"Free Length":1,"Spring Coefficient":2,"Damping Curve Data":[[0,0],[1,1]]}"#,
            r#"{"Damping Curve Data":[[0,0],[0,1]]}"#,
            r#"{"Damping Curve Data":[0,1]}"#,
        ] {
            assert!(ForceLaw::from_json(text).is_none(), "{text}");
        }
    }
}

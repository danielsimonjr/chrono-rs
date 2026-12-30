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
    /// Combined force map. Each row starts with velocity, then one force
    /// per deformation. The edge cells extrapolate in both directions.
    Map {
        deformation: Vec<f64>,
        rows: Vec<Vec<f64>>,
    },
    /// DegressiveDamperForce: velocity-dependent damping with a coefficient at zero speed (N·s/m, `[compression,
    /// expansion]`) and a degressivity (s/m) for each stroke.
    Degressive {
        coefficients: [f64; 2],
        compression: f64,
        expansion: f64,
    },
    /// FEDA_ShockODE. A standalone sample gives the initial zero force. System::add_tsda installs the two states.
    FedaShock,
    /// HMMWV_ShockForce in HMMWV_DoubleWishbone.cpp: linear damping whose
    /// rate depends on the stroke direction and on the length. Between the
    /// two `window` lengths (both included, metres) the `midstroke` rates act,
    /// elsewhere the hydraulic `bump` rates. Each pair is `[compression,
    /// rebound]` in N·s/m; rebound applies at zero speed as in the class.
    Banded {
        window: [f64; 2],
        midstroke: [f64; 2],
        bump: [f64; 2],
    },
    /// The springs of the MAN axles (MAN_5t_SpringForceFront and its
    /// siblings in chrono_models): `linear x + quadratic x |x|` with the
    /// coefficients in N/m and N/m². An element accepts it as its spring only.
    Quadratic {
        linear: f64,
        quadratic: f64,
    },
    /// AirCoilSpringBistopForce in FEDA_DoubleWishbone.cpp: a coil spring of `rate` N/m beside an air spring. The
    /// piston of `radius` m closes a column of gas that is `height` m high at the rest length, with `pressure` Pa there,
    /// and the gas follows `p h^exponent = constant`. The gas pushes without limit as the column closes: the force is
    /// infinite from there on, where the class divides by zero or takes a power of a negative height. An element accepts
    /// it as its spring only.
    AirCoil {
        rate: f64,
        pressure: f64,
        radius: f64,
        height: f64,
        exponent: f64,
    },
}

// MapSpringDamperForce uses the nearest cell even outside the grid.
// Interpolate each column over velocity first, then over deformation.
fn map_force(deformation: &[f64], rows: &[Vec<f64>], d: f64, v: f64) -> Option<f64> {
    if deformation.len() < 2 || rows.len() < 2 {
        return None;
    }
    let j = deformation
        .partition_point(|&x| x < d)
        .clamp(1, deformation.len() - 1);
    let i = rows
        .partition_point(|row| row.first().is_some_and(|&x| x < v))
        .clamp(1, rows.len() - 1);
    let (a, b) = (&rows[i - 1], &rows[i]);
    if a.len() != deformation.len() + 1 || b.len() != a.len() {
        return None;
    }
    let dv = b[0] - a[0];
    let dd = deformation[j] - deformation[j - 1];
    let low = (b[0] - v) / dv;
    let high = (v - a[0]) / dv;
    let column = |k: usize| low * a[k] + high * b[k];
    // Column 0 is the velocity, so deformation[j-1] maps to column j.
    Some(((deformation[j] - d) / dd) * column(j) + ((d - deformation[j - 1]) / dd) * column(j + 1))
}

impl Response {
    fn valid(&self) -> bool {
        match self {
            Self::FedaShock => true,
            Self::Map { deformation, rows } => {
                deformation.len() >= 2
                    && rows.len() >= 2
                    && deformation.iter().all(|v| v.is_finite())
                    && deformation.windows(2).all(|p| p[0] < p[1])
                    && rows.iter().all(|row| {
                        row.len() == deformation.len() + 1 && row.iter().all(|x| x.is_finite())
                    })
                    && rows.windows(2).all(|p| p[0][0] < p[1][0])
            }
            Self::Degressive {
                coefficients,
                compression,
                expansion,
            } => coefficients
                .iter()
                .chain([compression, expansion])
                .all(|v| v.is_finite() && *v >= 0.),
            Self::Banded {
                window: [min, max],
                midstroke,
                bump,
            } => {
                min.is_finite()
                    && max.is_finite()
                    && min <= max
                    && midstroke
                        .iter()
                        .chain(bump)
                        .all(|c| c.is_finite() && *c >= 0.)
            }
            Self::Linear(c) => c.is_finite() && *c >= 0.,
            Self::Quadratic { linear, quadratic } => [linear, quadratic]
                .iter()
                .all(|c| c.is_finite() && **c >= 0.),
            Self::AirCoil {
                rate,
                pressure,
                radius,
                height,
                exponent,
            } => {
                let positive = |v: &f64| v.is_finite() && *v > 0.;
                rate.is_finite()
                    && *rate >= 0.
                    && [pressure, radius, height, exponent]
                        .into_iter()
                        .all(positive)
                    && self.evaluate(0., 0., 0.).is_finite()
            }
            Self::Curve(rows) => {
                !rows.is_empty()
                    && rows.iter().flatten().all(|v| v.is_finite())
                    && rows.windows(2).all(|w| w[0][0] < w[1][0])
            }
        }
    }

    /// Response at `x` (extension or extension speed). `extension` and
    /// `length` are those of the element in metres.
    fn evaluate(&self, x: f64, extension: f64, length: f64) -> f64 {
        match self {
            Self::Banded {
                window: [min, max],
                midstroke,
                bump,
            } => {
                let [compression, rebound] = if *min <= length && length <= *max {
                    midstroke
                } else {
                    bump
                };
                if x >= 0. {
                    rebound * x
                } else {
                    compression * x
                }
            }
            Self::FedaShock => 0.,
            Self::Map { deformation, rows } => {
                map_force(deformation, rows, extension, x).unwrap_or(f64::NAN)
            }
            Self::Degressive {
                coefficients,
                compression,
                expansion,
            } => {
                let (coefficient, factor) = if x < 0. {
                    (coefficients[0], *compression)
                } else {
                    (coefficients[1], *expansion)
                };
                if x.abs() > 1. {
                    // Divide through by speed to avoid overflow at high rates.
                    coefficient.copysign(x) / (1. / x.abs() + factor)
                } else {
                    coefficient * x / (1. + factor * x.abs())
                }
            }
            Self::Linear(c) => c * x,
            Self::Quadratic { linear, quadratic } => linear * x + quadratic * x * x.abs(),
            Self::AirCoil {
                rate,
                pressure,
                radius,
                height,
                exponent,
            } => {
                let column = height + x;
                if column <= 0. {
                    return f64::NEG_INFINITY;
                }
                let force = pressure * (std::f64::consts::PI * radius * radius);
                rate * x - force * (height / column).powf(*exponent)
            }
            Self::Curve(rows) => curve(rows, x),
        }
    }

    fn read(part: &Object, coefficient: &str, curve: &str) -> Option<Self> {
        if part.contains(curve) {
            Some(Self::Curve(sorted_pairs(part, curve)?))
        } else {
            Some(Self::Linear(part.number_or(coefficient, 0.)?))
        }
    }
}

// Chrono inserts into an ordered map. Duplicate keys fail validation.
fn sorted_pairs(part: &Object, key: &str) -> Option<Vec<[f64; 2]>> {
    let mut rows = part.pairs(key)?.to_vec();
    rows.sort_unstable_by(|a, b| a[0].total_cmp(&b[0]));
    Some(rows)
}

/// Force law for one TSDA. A missing spring or damper is represented by
/// a zero linear coefficient.
#[derive(Clone, Debug, PartialEq)]
pub struct ForceLaw {
    pub rest_length: f64,
    pub spring: Response,
    pub damper: Response,
    /// Absolute bump and rebound thresholds in metres. Bump adds force below
    /// the first length and rebound subtracts force above the second. Chrono
    /// leaf axles can specify overlapping stops (first > second), in which
    /// case both forces act between the thresholds.
    pub stops: Option<[f64; 2]>,
    /// Constant additive force in newtons.
    pub preload: f64,
    /// Bump and rebound stop curves, `[travel past the stop length (m),
    /// force (N)]` rows with strictly increasing travel, as set by
    /// `SpringForce::set_stops` or held by a class functor such as
    /// CityBus_SpringForceRear. Outside a curve the nearest end holds.
    /// `None` takes the curve of `SpringForce::enable_stops` for both.
    pub stop_curves: Option<[Vec<[f64; 2]>; 2]>,
}

// SpringForce::enable_stops uses the same curve in bump and rebound.
pub(crate) const STOP: [[f64; 2]; 11] = [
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

/// `ChFunctionInterp::GetVal`: zero without a point.
fn curve(rows: &[[f64; 2]], x: f64) -> f64 {
    if rows.is_empty() {
        0.
    } else {
        lookup(rows, x)
    }
}

/// `SpringForce::evaluate_stops`, which tests both thresholds independently.
pub(crate) fn stop_force(
    [min, max]: [f64; 2],
    bump: &[[f64; 2]],
    rebound: &[[f64; 2]],
    length: f64,
) -> f64 {
    let mut stop = 0.;
    if length < min {
        stop += curve(bump, min - length);
    }
    if length > max {
        stop -= curve(rebound, length - max);
    }
    stop
}

impl ForceLaw {
    /// Ordinary spring-damper connections require ordered stop lengths.
    pub fn valid(&self) -> bool {
        !self.stops_overlap() && self.valid_with_overlap()
    }

    pub(crate) fn stops_overlap(&self) -> bool {
        self.stops.is_some_and(|[min, max]| min > max)
    }

    /// Axle assemblies can opt into independent, overlapping stops.
    pub(crate) fn valid_with_overlap(&self) -> bool {
        self.rest_length.is_finite()
            && self.rest_length >= 0.
            && self.preload.is_finite()
            && matches!(
                self.spring,
                Response::Linear(_)
                    | Response::Curve(_)
                    | Response::Quadratic { .. }
                    | Response::AirCoil { .. }
            )
            && !matches!(
                self.damper,
                Response::Quadratic { .. } | Response::AirCoil { .. }
            )
            && (!matches!(self.damper, Response::Map { .. }) || self.spring == Response::Linear(0.))
            && !matches!(self.damper, Response::Banded { .. } if self.spring != Response::Linear(0.) || self.stops.is_some())
            && (!matches!(self.damper, Response::FedaShock)
                || (self.spring == Response::Linear(0.)
                    && self.stops.is_none()
                    && self.rest_length == 0.
                    && self.preload == 0.))
            && self.spring.valid()
            && self.damper.valid()
            && self.stop_curves.as_ref().is_none_or(|curves| {
                self.stops.is_some() && curves.iter().all(|c| Response::Curve(c.clone()).valid())
            })
            && self.stops.is_none_or(|[min, max]| {
                min.is_finite() && min >= 0. && max.is_finite() && max >= 0. && min != max
            })
    }

    /// Evaluate a validated law. Positive velocity extends the element.
    pub fn force(&self, length: f64, velocity: f64) -> f64 {
        self.force_from(self.rest_length, length, velocity)
    }

    /// The force with another rest length than that of the law.
    pub(crate) fn force_from(&self, rest_length: f64, length: f64, velocity: f64) -> f64 {
        if !length.is_finite() || !velocity.is_finite() {
            return f64::NAN;
        }
        // The interpolation of the default curve clamps above 60 mm.
        let stop = self.stops.map_or(0., |stops| {
            let [bump, rebound] = match &self.stop_curves {
                Some([bump, rebound]) => [bump.as_slice(), rebound.as_slice()],
                None => [&STOP[..], &STOP[..]],
            };
            stop_force(stops, bump, rebound, length)
        });
        let extension = length - rest_length;
        self.preload
            - self.spring.evaluate(extension, extension, length)
            - self.damper.evaluate(velocity, extension, length)
            + stop
    }

    /// Parse a single Chrono spring, shock or combined TSDA object.
    /// If given, the minimum length must be below the maximum length.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_object(&Object::parse_suspension(text)?)
    }

    pub(crate) fn from_object(part: &Object) -> Option<Self> {
        let law = Self::from_object_allowing_overlap(part)?;
        (!law.stops_overlap()).then_some(law)
    }

    /// Preserve the original overlapping stops in Chrono's UAZ, Ultra-Tow
    /// and CityBus leaf spring definitions. Do not sort the two lengths.
    pub(crate) fn from_object_allowing_overlap(part: &Object) -> Option<Self> {
        const K: &str = "Spring Coefficient";
        // Port key of the springs of the MAN axles, in N/m². It adds to K.
        const QUADRATIC: &str = "Quadratic Spring Coefficient";
        const C: &str = "Damping Coefficient";
        const SPRING: &str = "Spring Curve Data";
        const DAMPER: &str = "Damping Curve Data";
        // Port keys of the DegressiveDamperForce constructors with a
        // coefficient per stroke; the degressivities default to zero.
        const SPLIT: [&str; 2] = [
            "Damping Coefficient Compression",
            "Damping Coefficient Expansion",
        ];
        const MIN: &str = "Minimum Length";
        const MAX: &str = "Maximum Length";

        // ReadTSDAFunctorJSON gives curves priority over *all* linear terms.
        // Reject ambiguous descriptions instead of losing one of the terms.
        const BUMP_CURVE: &str = "Bump Stop Curve Data";
        const REBOUND_CURVE: &str = "Rebound Stop Curve Data";
        // Port keys of HMMWV_ShockForce, named as its constructor arguments.
        const BANDED: [&str; 6] = [
            "Midstroke Compression Coefficient",
            "Midstroke Rebound Coefficient",
            "Bumpstop Compression Coefficient",
            "Bumpstop Rebound Coefficient",
            "Bumpstop Minimum Length",
            "Bumpstop Maximum Length",
        ];
        // Port keys of AirCoilSpringBistopForce, which complete "Spring Coefficient" (Pa, m, m, -).
        const AIR: [&str; 4] = [
            "Air Spring Pressure",
            "Air Spring Piston Radius",
            "Air Spring Column Height",
            "Air Spring Exponent",
        ];
        let air = AIR.iter().any(|k| part.contains(k));
        let banded = BANDED.iter().any(|k| part.contains(k));
        const FEDA: &str = "FEDA Shock ODE";
        if banded || part.contains(FEDA) {
            // A damper-only functor: no other force, length or stop keys.
            let other = [
                AIR[0],
                AIR[1],
                AIR[2],
                AIR[3],
                K,
                QUADRATIC,
                C,
                SPRING,
                DAMPER,
                "Degressivity Compression",
                "Degressivity Expansion",
                SPLIT[0],
                SPLIT[1],
                "Map Data",
                "Deformation",
                "Preload",
                "Free Length",
                MIN,
                MAX,
                BUMP_CURVE,
                REBOUND_CURVE,
            ];
            if other.iter().any(|k| part.contains(k)) {
                return None;
            }
            if part.contains(FEDA) {
                return (!banded && part.boolean(FEDA)?).then_some(Self {
                    rest_length: 0.,
                    spring: Response::Linear(0.),
                    damper: Response::FedaShock,
                    stops: None,
                    preload: 0.,
                    stop_curves: None,
                });
            }
            let mut v = [0.; 6];
            for (x, k) in v.iter_mut().zip(BANDED) {
                *x = part.number(k)?;
            }
            let law = Self {
                rest_length: 0.,
                spring: Response::Linear(0.),
                damper: Response::Banded {
                    window: [v[4], v[5]],
                    midstroke: [v[0], v[1]],
                    bump: [v[2], v[3]],
                },
                stops: None,
                preload: 0.,
                stop_curves: None,
            };
            return law.valid().then_some(law);
        }
        let split = SPLIT.iter().any(|k| part.contains(k));
        if (split && part.contains(C)) || (air && !part.contains(K)) {
            return None;
        }
        // The quadratic term completes a linear one, so it cannot stand alone,
        // and no class adds it to an air spring.
        if part.contains(QUADRATIC) && (air || !part.contains(K)) {
            return None;
        }
        let linear = part.contains(K) || part.contains(C) || split;
        let tabulated = part.contains(SPRING) || part.contains(DAMPER);
        const COMPRESSION: &str = "Degressivity Compression";
        const EXPANSION: &str = "Degressivity Expansion";
        let degressive = split || part.contains(COMPRESSION) || part.contains(EXPANSION);
        let stops = if part.contains(MIN) || part.contains(MAX) {
            Some([part.number(MIN)?, part.number(MAX)?])
        } else {
            None
        };
        if part.contains("Map Data") || part.contains("Deformation") {
            // ReadTSDAFunctorJSON leaves free_length at zero for maps.
            // Its paired length fields activate the default bump and rebound curves.
            if linear
                || tabulated
                || degressive
                || part.contains("Free Length")
                || part.contains(BUMP_CURVE)
                || part.contains(REBOUND_CURVE)
            {
                return None;
            }
            let law = Self {
                rest_length: 0.,
                spring: Response::Linear(0.),
                damper: Response::Map {
                    deformation: part.numbers("Deformation")?.to_vec(),
                    rows: part.table("Map Data")?.to_vec(),
                },
                stops,
                preload: part.number_or("Preload", 0.)?,
                stop_curves: None,
            };
            return law.valid().then_some(law);
        }
        if linear == tabulated || (degressive && (part.contains(K) || tabulated)) {
            return None;
        }
        let rest_length = if part.contains(K) || part.contains(SPRING) {
            part.number("Free Length")?
        } else {
            // Damper-only functors have no preload, reference length or stops.
            if [
                "Preload",
                "Free Length",
                MIN,
                MAX,
                BUMP_CURVE,
                REBOUND_CURVE,
            ]
            .iter()
            .any(|k| part.contains(k))
            {
                return None;
            }
            0.
        };
        // SpringForce::set_stops replaces both curves; a port description
        // gives both or neither, and only with the stop lengths.
        let stop_curves = match (part.contains(BUMP_CURVE), part.contains(REBOUND_CURVE)) {
            (false, false) => None,
            (true, true) if stops.is_some() => Some([
                sorted_pairs(part, BUMP_CURVE)?,
                sorted_pairs(part, REBOUND_CURVE)?,
            ]),
            _ => return None,
        };
        let law = Self {
            rest_length,
            spring: if part.contains(QUADRATIC) {
                Response::Quadratic {
                    linear: part.number(K)?,
                    quadratic: part.number(QUADRATIC)?,
                }
            } else if air {
                Response::AirCoil {
                    rate: part.number(K)?,
                    pressure: part.number(AIR[0])?,
                    radius: part.number(AIR[1])?,
                    height: part.number(AIR[2])?,
                    exponent: part.number(AIR[3])?,
                }
            } else {
                Response::read(part, K, SPRING)?
            },
            damper: if degressive {
                if split {
                    Response::Degressive {
                        coefficients: [part.number(SPLIT[0])?, part.number(SPLIT[1])?],
                        compression: part.number_or(COMPRESSION, 0.)?,
                        expansion: part.number_or(EXPANSION, 0.)?,
                    }
                } else {
                    Response::Degressive {
                        coefficients: [part.number(C)?; 2],
                        compression: part.number(COMPRESSION)?,
                        expansion: part.number(EXPANSION)?,
                    }
                }
            } else {
                Response::read(part, C, DAMPER)?
            },
            stops,
            preload: part.number_or("Preload", 0.)?,
            stop_curves,
        };
        law.valid_with_overlap().then_some(law)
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
            r#"{"Free Length":1,"Spring Coefficient":2,"Minimum Length":2,"Maximum Length":2}"#,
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

    #[test]
    fn hmmwv_shocks_interpolate_across_the_damping_transition() {
        for (text, compression, inner, outer) in [
            (
                include_str!(
                    "../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneFront_mapShock.json"
                ),
                8347.71,
                7486.67,
                20022.8,
            ),
            (
                include_str!(
                    "../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneRear_mapShock.json"
                ),
                9690.35,
                11675.1,
                21307.1,
            ),
        ] {
            let part = Object::parse_suspension(text).unwrap();
            let law = ForceLaw::from_object(part.object("Shock").unwrap()).unwrap();
            close(law.rest_length, 0.);
            close(law.force(0.361899, -0.666667), compression);
            close(law.force(0.293624, 0.333333), -outer);
            // Half speed, halfway between the outer and inner regions.
            close(law.force(0.308864, 0.333333 / 2.), -(inner + outer) / 4.);
        }
    }

    #[test]
    fn force_map_extrapolates_both_axes_and_preserves_preload() {
        // F = 7 - (d + 2v + 3dv), including all four exterior corners.
        let law = ForceLaw::from_json(
            r#"{
            "Preload":7, "Deformation":[1,2],
            "Map Data":[[-1,-4,-6],[1,6,10]]
        }"#,
        )
        .unwrap();
        for d in [0.5, 1., 1.5, 2., 3.] {
            for v in [-2., -1., 0., 1., 2.] {
                close(law.force(d, v), 7. - (d + 2. * v + 3. * d * v));
            }
        }
        let mut offset = law.clone();
        offset.rest_length = 0.5;
        close(offset.force(2., 0.), 5.5);
        offset.stops = Some([1., 2.]);
        assert!(offset.valid());
        close(offset.force(2., 0.), 5.5);
        close(offset.force(0.99, 0.), 1006.51);
        close(offset.force(2.01, 0.), -994.51);
        offset.stops = None;
        offset.spring = Response::Linear(1.);
        assert!(!offset.valid());
        offset.spring = law.damper;
        offset.damper = Response::Linear(0.);
        assert!(!offset.valid());
    }

    #[test]
    fn degressive_damping_opposes_motion_with_direction_specific_limits() {
        let mut law = ForceLaw::from_json(
            r#"{
            "Damping Coefficient":12,
            "Degressivity Compression":3,
            "Degressivity Expansion":1
        }"#,
        )
        .unwrap();
        close(law.force(1., 0.), 0.);
        close(law.force(1., -0.5), 2.4);
        close(law.force(1., 2.), -8.);
        close(law.force(1., f64::MAX), -12.);
        close(law.force(1., -f64::MAX), 4.);
        std::mem::swap(&mut law.spring, &mut law.damper);
        assert!(!law.valid());
        for text in [
            r#"{"Degressivity Compression":1,"Degressivity Expansion":2}"#,
            r#"{"Damping Coefficient":2,"Degressivity Compression":1}"#,
            r#"{"Damping Coefficient":2,"Degressivity Compression":-1,"Degressivity Expansion":2}"#,
            r#"{"Damping Coefficient":2,"Degressivity Compression":1,"Degressivity Expansion":2,"Free Length":1,"Spring Coefficient":1}"#,
            r#"{"Damping Coefficient Compression":2}"#,
            r#"{"Damping Coefficient Compression":2,"Damping Coefficient Expansion":-1}"#,
            r#"{"Damping Coefficient Compression":2,"Damping Coefficient Expansion":1,"Damping Coefficient":1}"#,
            r#"{"Damping Coefficient Compression":2,"Damping Coefficient Expansion":1,"Free Length":1,"Spring Coefficient":1}"#,
        ] {
            assert!(ForceLaw::from_json(text).is_none(), "{text}");
        }
    }

    #[test]
    fn rejects_bad_grid_shapes_axes_and_mixed_functors() {
        for text in [
            r#"{"Map Data":[[0,1,2],[1,3,4]]}"#,
            r#"{"Deformation":[0,1]}"#,
            r#"{"Deformation":[0],"Map Data":[[0,1],[1,2]]}"#,
            r#"{"Deformation":[0,1],"Map Data":[[0,1,2]]}"#,
            r#"{"Deformation":[0,1],"Map Data":[[0,1,2],[1,3]]}"#,
            r#"{"Deformation":[0,0],"Map Data":[[0,1,2],[1,3,4]]}"#,
            r#"{"Deformation":[1,0],"Map Data":[[0,1,2],[1,3,4]]}"#,
            r#"{"Deformation":[0,1],"Map Data":[[0,1,2],[0,3,4]]}"#,
            r#"{"Deformation":[0,1],"Map Data":[[1,1,2],[0,3,4]]}"#,
            r#"{"Deformation":[0,1],"Map Data":[[0,1,2],[1,3,4]],"Damping Coefficient":1}"#,
            r#"{"Deformation":[0,1],"Map Data":[[0,1,2],[1,3,4]],"Minimum Length":1}"#,
            r#"{"Deformation":[0,1],"Map Data":[[0,1,2],[1,3,4]],"Maximum Length":2}"#,
            r#"{"Deformation":[0,1],"Map Data":[[0,1,2],[1,3,4]],"Minimum Length":2,"Maximum Length":1}"#,
        ] {
            assert!(ForceLaw::from_json(text).is_none(), "{text}");
        }
        for row in [vec![], vec![1., 0., f64::NAN], vec![f64::INFINITY, 0., 0.]] {
            assert!(!Response::Map {
                deformation: vec![0., 1.],
                rows: vec![vec![0., 1., 2.], row],
            }
            .valid());
        }
    }

    #[test]
    fn banded_damper_switches_rates_at_the_inclusive_window() {
        // HMMWV_ShockForce: midstroke rates on [0.3, 0.4] m, bump rates outside.
        let law = ForceLaw::from_json(
            r#"{
            "Midstroke Compression Coefficient": 10,
            "Midstroke Rebound Coefficient": 20,
            "Bumpstop Compression Coefficient": 3,
            "Bumpstop Rebound Coefficient": 50,
            "Bumpstop Minimum Length": 0.3,
            "Bumpstop Maximum Length": 0.4
        }"#,
        )
        .unwrap();
        assert_eq!(law.force(0.35, -2.), 20.);
        assert_eq!(law.force(0.35, 2.), -40.);
        assert_eq!(law.force(0.3, -2.), 20.);
        assert_eq!(law.force(0.4, 2.), -40.);
        assert_eq!(law.force(0.3_f64.next_down(), -2.), 6.);
        assert_eq!(law.force(0.4_f64.next_up(), 2.), -100.);
        assert_eq!(law.force(0.1, 30.), -1500.);
        assert_eq!(law.force(0.35, 0.), 0.);
        for text in [
            r#"{"Midstroke Compression Coefficient":1}"#,
            r#"{"Midstroke Compression Coefficient":1,"Midstroke Rebound Coefficient":1,"Bumpstop Compression Coefficient":1,"Bumpstop Rebound Coefficient":1,"Bumpstop Minimum Length":0.5,"Bumpstop Maximum Length":0.4}"#,
            r#"{"Midstroke Compression Coefficient":-1,"Midstroke Rebound Coefficient":1,"Bumpstop Compression Coefficient":1,"Bumpstop Rebound Coefficient":1,"Bumpstop Minimum Length":0.3,"Bumpstop Maximum Length":0.4}"#,
            r#"{"Midstroke Compression Coefficient":1,"Midstroke Rebound Coefficient":1,"Bumpstop Compression Coefficient":1,"Bumpstop Rebound Coefficient":1,"Bumpstop Minimum Length":0.3,"Bumpstop Maximum Length":0.4,"Damping Coefficient":1}"#,
            r#"{"Midstroke Compression Coefficient":1,"Midstroke Rebound Coefficient":1,"Bumpstop Compression Coefficient":1,"Bumpstop Rebound Coefficient":1,"Bumpstop Minimum Length":0.3,"Bumpstop Maximum Length":0.4,"Free Length":1}"#,
        ] {
            assert!(ForceLaw::from_json(text).is_none(), "{text}");
        }
        let mut spring = law.clone();
        spring.spring = Response::Linear(1.);
        assert!(!spring.valid());
    }

    #[test]
    fn quadratic_spring_is_odd_and_adds_to_the_linear_term() {
        // MAN_5t_SpringForceRear: k1 d + k2 d |d| with d = rest - length.
        let law = ForceLaw::from_json(
            r#"{
            "Free Length": 1, "Spring Coefficient": 100, "Quadratic Spring Coefficient": 16,
            "Minimum Length": 0.25, "Maximum Length": 1.75,
            "Bump Stop Curve Data": [[0, 0], [0.125, 40]],
            "Rebound Stop Curve Data": [[0, 0], [0.125, 40]]
        }"#,
        )
        .unwrap();
        // Binary fractions: each value is exact.
        assert_eq!(law.force(1., 3.), 0.);
        assert_eq!(law.force(0.5, 0.), 54.);
        assert_eq!(law.force(1.5, 0.), -54.);
        assert_eq!(law.force(0.25, 0.), 84.);
        assert_eq!(law.force(0., 0.), 156.);
        assert_eq!(law.force(2., 0.), -156.);
        for text in [
            r#"{"Free Length":1,"Quadratic Spring Coefficient":2}"#,
            r#"{"Damping Coefficient":1,"Quadratic Spring Coefficient":2}"#,
            r#"{"Free Length":1,"Spring Coefficient":1,"Quadratic Spring Coefficient":-2}"#,
            r#"{"Free Length":1,"Spring Coefficient":1,"Quadratic Spring Coefficient":"2"}"#,
            r#"{"Free Length":1,"Spring Curve Data":[[0,0],[1,1]],"Quadratic Spring Coefficient":2}"#,
            r#"{"Deformation":[0,1],"Map Data":[[0,1,2],[1,3,4]],"Quadratic Spring Coefficient":2}"#,
        ] {
            assert!(ForceLaw::from_json(text).is_none(), "{text}");
        }
        let mut damper = law.clone();
        damper.damper = law.spring.clone();
        assert!(!damper.valid());
        for bad in [f64::NAN, f64::INFINITY, -1.] {
            for pair in [[bad, 1.], [1., bad]] {
                let mut law = law.clone();
                law.spring = Response::Quadratic {
                    linear: pair[0],
                    quadratic: pair[1],
                };
                assert!(!law.valid());
            }
        }
    }

    #[test]
    fn stop_curves_replace_the_default_curve_and_hold_their_last_force() {
        // SpringForce::set_stops(2k, 2k) and CityBus_SpringForceRear.
        let law = ForceLaw::from_json(
            r#"{
            "Free Length": 1, "Spring Coefficient": 0,
            "Minimum Length": 0.5, "Maximum Length": 1.5,
            "Bump Stop Curve Data": [[0.25, 500], [0, 0]],
            "Rebound Stop Curve Data": [[0, 0], [0.125, 40]]
        }"#,
        )
        .unwrap();
        // Binary fractions: each interpolation is exact.
        assert_eq!(law.force(0.5, 0.), 0.);
        assert_eq!(law.force(0.375, 0.), 250.);
        assert_eq!(law.force(0.125, 0.), 500.);
        assert_eq!(law.force(1.5625, 0.), -20.);
        assert_eq!(law.force(2., 0.), -40.);
        for text in [
            r#"{"Free Length":1,"Spring Coefficient":0,"Minimum Length":0.9,"Maximum Length":1.1,"Bump Stop Curve Data":[[0,0]]}"#,
            r#"{"Free Length":1,"Spring Coefficient":0,"Bump Stop Curve Data":[[0,0]],"Rebound Stop Curve Data":[[0,0]]}"#,
            r#"{"Free Length":1,"Spring Coefficient":0,"Minimum Length":0.9,"Maximum Length":1.1,"Bump Stop Curve Data":[[0,0],[0,1]],"Rebound Stop Curve Data":[[0,0]]}"#,
            r#"{"Free Length":1,"Spring Coefficient":0,"Minimum Length":0.9,"Maximum Length":1.1,"Bump Stop Curve Data":[],"Rebound Stop Curve Data":[[0,0]]}"#,
            r#"{"Damping Coefficient":1,"Bump Stop Curve Data":[[0,0]],"Rebound Stop Curve Data":[[0,0]]}"#,
        ] {
            assert!(ForceLaw::from_json(text).is_none(), "{text}");
        }
    }

    const AIR: &str = r#"{"Free Length": 0.5, "Spring Coefficient": 100, "Preload": 7, "Air Spring Pressure": 1000,
        "Air Spring Piston Radius": 0.5, "Air Spring Column Height": 0.25, "Air Spring Exponent": 2}"#;

    #[test]
    fn air_spring_follows_its_gas_law() {
        let law = ForceLaw::from_json(AIR).unwrap();
        let area = std::f64::consts::PI / 4.;
        close(law.force(0.5, 3.), 7. + 1000. * area);
        // Half the column: four times the pressure.
        close(law.force(0.375, 0.), 7. + 12.5 + 4000. * area);
        close(law.force(0.75, 0.), 7. - 25. + 250. * area);
        // The column is closed: FEDA_DoubleWishbone.cpp divides by zero at 0.25 m and gives NaN below.
        for length in [0.25, 0.2, 0.] {
            assert_eq!(law.force(length, 0.), f64::INFINITY);
        }
        for (old, new) in [
            ("1000", "0"),
            ("1000", "-1"),
            ("1000", "1e999"),
            ("Radius\": 0.5", "Radius\": 1e200"),
            ("Height\": 0.25", "Height\": 0"),
            ("Exponent\": 2", "Exponent\": -2"),
            ("\"Air Spring Exponent\": 2", "\"Damping Coefficient\": 2"),
            (
                "\"Spring Coefficient\": 100",
                "\"Damping Coefficient\": 100",
            ),
            (
                "\"Spring Coefficient\": 100",
                "\"Spring Curve Data\": [[0,0],[1,1]]",
            ),
        ] {
            assert!(AIR.contains(old), "{old}");
            assert!(
                ForceLaw::from_json(&AIR.replace(old, new)).is_none(),
                "{new}"
            );
        }
        let mut damper = law.clone();
        damper.damper = law.spring.clone();
        assert!(!damper.valid());
    }
}

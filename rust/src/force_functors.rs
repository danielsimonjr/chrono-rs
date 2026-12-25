//! The translational spring and damper functors of
//! `chrono/utils/ChForceFunctors.h` that drive a ChLinkTSDA, with the
//! constructors, setters, bump stops, `exportJSON` and `print_data` of the C++
//! classes. [ForceLaw] evaluates them. Lengths are in metres, speeds in m/s
//! and forces in N; a positive force pushes the end points apart. A call that
//! returns None changes nothing.

use crate::{
    cxx_text::stream,
    functions::MAX_TABLE_POINTS,
    json::Value,
    torque_functors::write_json,
    tsda::{ForceLaw, Response, STOP},
};

/// The class of a [ForceFunctor].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ForceFunctorKind {
    /// `P - k (length - rest) + stops`.
    LinearSpring,
    /// `P - K(length - rest) + stops` from a table.
    NonlinearSpring,
    /// `-c vel`.
    LinearDamper,
    /// `-C(vel)` from a table.
    NonlinearDamper,
    /// `-c vel / (1 + d |vel|)` with own coefficients for each stroke.
    DegressiveDamper,
    /// `P - k (length - rest) - c vel + stops`.
    LinearSpringDamper,
    /// `P - K(length - rest) - C(vel) + stops`.
    NonlinearSpringDamper,
    /// `P - map(length - rest, vel)`. As in C++ the stops of this class appear
    /// in the JSON text but do not act.
    MapSpringDamper,
}

/// One ChLinkTSDA::ForceFunctor of ChForceFunctors.h.
///
/// Tables hold the nearest end outside their range, and give zero without a
/// point. The abscissas of a table are different: C++ throws on a repeated
/// one.
#[derive(Clone, Debug, PartialEq)]
pub struct ForceFunctor {
    kind: ForceFunctorKind,
    /// The spring, the damper and the preload; the stops are in the fields
    /// below, since the curves can be set before the stops act.
    law: ForceLaw,
    stops: Option<[f64; 2]>,
    /// Bump and rebound.
    curves: [Vec<[f64; 2]>; 2],
}

fn finite(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite())
}

/// `ChFunctionInterp::AddPoint` without overwrite.
fn add_point(table: &mut Vec<[f64; 2]>, point: [f64; 2]) -> Option<()> {
    let i = table.partition_point(|p| p[0] < point[0]);
    let repeated = table.get(i).is_some_and(|p| p[0] == point[0]);
    if !finite(&point) || repeated || table.len() >= MAX_TABLE_POINTS {
        return None;
    }
    table.insert(i, point);
    Some(())
}

fn table(points: &[[f64; 2]]) -> Option<Vec<[f64; 2]>> {
    let mut t = points.to_vec();
    t.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let ok = t.len() <= MAX_TABLE_POINTS
        && t.iter().all(|p| finite(p))
        && t.windows(2).all(|w| w[0][0] < w[1][0]);
    ok.then_some(t)
}

fn increasing(values: &[f64]) -> bool {
    finite(values) && values.windows(2).all(|w| w[0] < w[1])
}

fn table_json(t: &[[f64; 2]]) -> Value {
    let point = |p: &[f64; 2]| Value::Array(p.iter().map(|&x| Value::Float(x)).collect());
    Value::Array(t.iter().map(point).collect())
}

impl ForceFunctor {
    fn new(
        kind: ForceFunctorKind,
        spring: Response,
        damper: Response,
        preload: f64,
    ) -> Option<Self> {
        finite(&[preload]).then_some(Self {
            kind,
            law: ForceLaw {
                rest_length: 0.,
                spring,
                damper,
                stops: None,
                preload,
                stop_curves: None,
            },
            stops: None,
            curves: [Vec::new(), Vec::new()],
        })
    }

    /// `LinearSpringForce(k, preload)`.
    pub fn linear_spring(k: f64, preload: f64) -> Option<Self> {
        Self::linear_spring_damper(k, 0., preload).map(|f| Self {
            kind: ForceFunctorKind::LinearSpring,
            ..f
        })
    }

    /// `NonlinearSpringForce(dataK, preload)`, also without points.
    pub fn nonlinear_spring(k: &[[f64; 2]], preload: f64) -> Option<Self> {
        let (spring, damper) = (Response::Curve(table(k)?), Response::Linear(0.));
        Self::new(ForceFunctorKind::NonlinearSpring, spring, damper, preload)
    }

    /// `LinearDamperForce(c)`. The preload argument of the C++ constructor has
    /// no effect: the class has no such member.
    pub fn linear_damper(c: f64) -> Option<Self> {
        Self::linear_spring_damper(0., c, 0.).map(|f| Self {
            kind: ForceFunctorKind::LinearDamper,
            ..f
        })
    }

    /// `NonlinearDamperForce(dataC)`, also without points.
    pub fn nonlinear_damper(c: &[[f64; 2]]) -> Option<Self> {
        let (spring, damper) = (Response::Linear(0.), Response::Curve(table(c)?));
        Self::new(ForceFunctorKind::NonlinearDamper, spring, damper, 0.)
    }

    /// `DegressiveDamperForce`: the coefficient at zero speed in N s/m and the
    /// degressivity in s/m of the compression stroke, then of the expansion
    /// stroke. The shorter constructors of C++ use the compression coefficient
    /// for both strokes and a degressivity of zero. None for a negative
    /// degressivity, for which the force is infinite at some speed.
    pub fn degressive_damper(
        c_compression: f64,
        degr_compression: f64,
        c_expansion: f64,
        degr_expansion: f64,
    ) -> Option<Self> {
        let degressivity = [degr_compression, degr_expansion];
        let ok = finite(&[c_compression, c_expansion])
            && finite(&degressivity)
            && degressivity.iter().all(|&d| d >= 0.);
        let damper = Response::Degressive {
            coefficients: [c_compression, c_expansion],
            compression: degr_compression,
            expansion: degr_expansion,
        };
        let kind = ForceFunctorKind::DegressiveDamper;
        Self::new(kind, Response::Linear(0.), damper, 0.).filter(|_| ok)
    }

    /// `LinearSpringDamperForce(k, c, preload)`.
    pub fn linear_spring_damper(k: f64, c: f64, preload: f64) -> Option<Self> {
        let (spring, damper) = (Response::Linear(k), Response::Linear(c));
        let kind = ForceFunctorKind::LinearSpringDamper;
        Self::new(kind, spring, damper, preload).filter(|_| finite(&[k, c]))
    }

    /// `NonlinearSpringDamperForce(dataK, dataC, preload)`, also without
    /// points.
    pub fn nonlinear_spring_damper(k: &[[f64; 2]], c: &[[f64; 2]], preload: f64) -> Option<Self> {
        let (spring, damper) = (Response::Curve(table(k)?), Response::Curve(table(c)?));
        let kind = ForceFunctorKind::NonlinearSpringDamper;
        Self::new(kind, spring, damper, preload)
    }

    /// `MapSpringDamperForce(defs, vels, data, preload)`: `data` has a row for
    /// each speed with a force for each deformation. All three can be empty.
    /// Deformations and speeds must increase, as the search of C++ needs.
    pub fn map_spring_damper(
        defs: &[f64],
        vels: &[f64],
        data: &[Vec<f64>],
        preload: f64,
    ) -> Option<Self> {
        let sizes = data.len() == vels.len() && data.iter().all(|r| r.len() == defs.len());
        let few = vels.len() * (defs.len() + 1) <= MAX_TABLE_POINTS;
        let ok = sizes && few && increasing(defs) && increasing(vels);
        if !ok || !data.iter().all(|r| finite(r)) {
            return None;
        }
        let row = |(&v, r): (&f64, &Vec<f64>)| [&[v], r.as_slice()].concat();
        let damper = Response::Map {
            deformation: defs.to_vec(),
            rows: vels.iter().zip(data).map(row).collect(),
        };
        let kind = ForceFunctorKind::MapSpringDamper;
        Self::new(kind, Response::Linear(0.), damper, preload)
    }

    pub fn kind(&self) -> ForceFunctorKind {
        self.kind
    }

    /// How many numbers the tables of the functor hold.
    pub fn numbers(&self) -> usize {
        let of = |response: &Response| match response {
            Response::Curve(rows) => 2 * rows.len(),
            Response::Map { deformation, rows } => {
                deformation.len() + rows.iter().map(Vec::len).sum::<usize>()
            }
            _ => 0,
        };
        let curves: usize = self.curves.iter().map(|c| 2 * c.len()).sum();
        of(&self.law.spring) + of(&self.law.damper) + curves
    }

    /// The C++ class name, as `exportJSON` writes it under "type".
    pub fn type_name(&self) -> &'static str {
        match self.kind {
            ForceFunctorKind::LinearSpring => "LinearSpringForce",
            ForceFunctorKind::NonlinearSpring => "NonlinearSpringForce",
            ForceFunctorKind::LinearDamper => "LinearDamperForce",
            ForceFunctorKind::NonlinearDamper => "NonlinearDamperForce",
            ForceFunctorKind::DegressiveDamper => "DegressiveDamperForce",
            ForceFunctorKind::LinearSpringDamper => "LinearSpringDamperForce",
            ForceFunctorKind::NonlinearSpringDamper => "NonlinearSpringDamperForce",
            ForceFunctorKind::MapSpringDamper => "MapSpringDamperForce",
        }
    }

    /// Whether the class derives from SpringForce, which has the preload and
    /// the stops.
    fn is_spring(&self) -> bool {
        !matches!(
            self.kind,
            ForceFunctorKind::LinearDamper
                | ForceFunctorKind::NonlinearDamper
                | ForceFunctorKind::DegressiveDamper
        )
    }

    /// `evaluate(time, rest_length, length, vel, link)`; the time and the link
    /// do not enter. None for a force that is not finite, and for a map with
    /// less than two deformations or speeds, where C++ reads outside its
    /// arrays.
    pub fn evaluate(&self, _time: f64, rest_length: f64, length: f64, vel: f64) -> Option<f64> {
        let force = self.law.force_from(rest_length, length, vel);
        let stops = match self.kind {
            ForceFunctorKind::MapSpringDamper => 0.,
            _ => self.evaluate_stops(length),
        };
        let total = force + stops;
        (rest_length.is_finite() && total.is_finite()).then_some(total)
    }

    /// `evaluate_stops`: the force of the bump stop below the first length and
    /// of the rebound stop above the second one, zero before `enable_stops`.
    pub fn evaluate_stops(&self, length: f64) -> f64 {
        self.stops.map_or(0., |stops| {
            let [bump, rebound] = &self.curves;
            crate::tsda::stop_force(stops, bump, rebound, length)
        })
    }

    /// `enable_stops`: the absolute lengths of the bump and the rebound stop,
    /// and the points of the default curve added to both curves. None for a
    /// damper, and where a curve already has one of these points, so also on a
    /// second call: C++ throws there, with the new lengths set.
    pub fn enable_stops(&mut self, min_length: f64, max_length: f64) -> Option<()> {
        if !self.is_spring() || !finite(&[min_length, max_length]) {
            return None;
        }
        let mut curves = self.curves.clone();
        for curve in &mut curves {
            for point in STOP {
                add_point(curve, point)?;
            }
        }
        self.curves = curves;
        self.stops = Some([min_length, max_length]);
        Some(())
    }

    /// `set_stops(data_bump, data_rebound)`: other curves, `[travel past the
    /// stop length, force]`. They act after `enable_stops`, which adds its own
    /// points to them, so call that function first.
    pub fn set_stops(&mut self, bump: &[[f64; 2]], rebound: &[[f64; 2]]) -> Option<()> {
        let curves = [table(bump)?, table(rebound)?];
        self.is_spring().then(|| self.curves = curves)
    }

    /// `set_stops(bump_coefficient, rebound_coefficient)`: the force at each
    /// point of the curves becomes the coefficient times the travel.
    pub fn set_stop_coefficients(&mut self, bump: f64, rebound: f64) -> Option<()> {
        let mut curves = self.curves.clone();
        for (curve, k) in curves.iter_mut().zip([bump, rebound]) {
            for p in curve.iter_mut() {
                p[1] = k * p[0];
            }
        }
        let ok = self.is_spring()
            && finite(&[bump, rebound])
            && curves.iter().flatten().all(|p| finite(p));
        ok.then(|| self.curves = curves)
    }

    /// `SetSpringCoefficient` of the linear spring and spring-damper.
    pub fn set_spring_coefficient(&mut self, value: f64) -> Option<()> {
        let ok = matches!(
            self.kind,
            ForceFunctorKind::LinearSpring | ForceFunctorKind::LinearSpringDamper
        );
        (ok && value.is_finite()).then(|| self.law.spring = Response::Linear(value))
    }

    /// `SetDampingCoefficient` of the linear damper and spring-damper.
    pub fn set_damping_coefficient(&mut self, value: f64) -> Option<()> {
        let ok = matches!(
            self.kind,
            ForceFunctorKind::LinearDamper | ForceFunctorKind::LinearSpringDamper
        );
        (ok && value.is_finite()).then(|| self.law.damper = Response::Linear(value))
    }

    /// `SetPreload` of every class with a spring.
    pub fn set_preload(&mut self, value: f64) -> Option<()> {
        (self.is_spring() && value.is_finite()).then(|| self.law.preload = value)
    }

    /// `add_pointK` of the tabulated springs. None for a repeated deformation.
    pub fn add_point_k(&mut self, x: f64, y: f64) -> Option<()> {
        match &mut self.law.spring {
            Response::Curve(k) => add_point(k, [x, y]),
            _ => None,
        }
    }

    /// `add_pointC` of the tabulated dampers. None for a repeated speed.
    pub fn add_point_c(&mut self, x: f64, y: f64) -> Option<()> {
        match &mut self.law.damper {
            Response::Curve(c) => add_point(c, [x, y]),
            _ => None,
        }
    }

    /// `add_pointC` of the map: the forces `y` for each deformation at the
    /// speed `x`, which must be above those before.
    pub fn add_map_row(&mut self, x: f64, y: &[f64]) -> Option<()> {
        let Response::Map { deformation, rows } = &mut self.law.damper else {
            return None;
        };
        let columns = rows.first().map_or(deformation.len(), |r| r.len() - 1);
        let fits = !y.is_empty() && (columns == 0 || columns == y.len());
        let above = rows.last().is_none_or(|r| r[0] < x);
        let few = (rows.len() + 1) * (y.len() + 1) <= MAX_TABLE_POINTS;
        if !(fits && above && few && x.is_finite() && finite(y)) {
            return None;
        }
        rows.push([&[x], y].concat());
        Some(())
    }

    /// `set_deformations` of the map: increasing, one for each column of the
    /// data if there are any.
    pub fn set_deformations(&mut self, defs: &[f64]) -> Option<()> {
        let Response::Map { deformation, rows } = &mut self.law.damper else {
            return None;
        };
        let fits = rows.first().is_none_or(|r| r.len() == defs.len() + 1);
        let ok = fits && increasing(defs) && defs.len() < MAX_TABLE_POINTS;
        ok.then(|| *deformation = defs.to_vec())
    }

    /// The law for `System::add_tsda` with a rest length in metres. A curve
    /// without points becomes a zero coefficient. None for a map without data
    /// and for the values that a system refuses: negative coefficients,
    /// lengths or degressivities, stops in the wrong order and stops without a
    /// curve.
    pub fn law(&self, rest_length: f64) -> Option<ForceLaw> {
        let mut law = self.law.clone();
        law.rest_length = rest_length;
        for part in [&mut law.spring, &mut law.damper] {
            if matches!(part, Response::Curve(rows) if rows.is_empty()) {
                *part = Response::Linear(0.);
            }
        }
        if self.kind != ForceFunctorKind::MapSpringDamper && self.stops.is_some() {
            law.stops = self.stops;
            law.stop_curves = Some(self.curves.clone());
        }
        law.valid().then_some(law)
    }

    /// `SpringForce::exportJSON`: the lengths and the curves of the stops,
    /// which the derived classes write under "Stops" after `enable_stops`.
    pub fn stops_json(&self) -> Value {
        let [min, max] = self.stops.unwrap_or_default();
        Value::object(vec![
            ("min length", Value::Float(min)),
            ("max length", Value::Float(max)),
            ("bump curve data", table_json(&self.curves[0])),
            ("rebound curve data", table_json(&self.curves[1])),
        ])
    }

    /// `exportJSON`: the members in the order of the C++ class, which leaves
    /// out the data of a map.
    pub fn to_json(&self) -> Value {
        let mut fields = vec![("type", Value::Str(self.type_name().to_owned()))];
        let mut add = |key, value| fields.push((key, value));
        match &self.law.spring {
            Response::Linear(k)
                if matches!(
                    self.kind,
                    ForceFunctorKind::LinearSpring | ForceFunctorKind::LinearSpringDamper
                ) =>
            {
                add("spring coefficient", Value::Float(*k))
            }
            Response::Curve(k) => add("spring curve data", table_json(k)),
            _ => (),
        }
        match &self.law.damper {
            Response::Linear(c)
                if matches!(
                    self.kind,
                    ForceFunctorKind::LinearDamper | ForceFunctorKind::LinearSpringDamper
                ) =>
            {
                add("damping coefficient", Value::Float(*c))
            }
            Response::Curve(c) => add("damping curve data", table_json(c)),
            Response::Degressive {
                coefficients: [compression, expansion],
                compression: degr_compression,
                expansion: degr_expansion,
            } => {
                for (key, value) in [
                    ("damping coefficient compression", compression),
                    ("damping coefficient expansion", expansion),
                    ("degression coefficient compression", degr_compression),
                    ("degression coefficient expansion", degr_expansion),
                ] {
                    add(key, Value::Float(*value));
                }
            }
            _ => (),
        }
        if self.is_spring() {
            add("preload", Value::Float(self.law.preload));
        }
        if self.stops.is_some() {
            add("Stops", self.stops_json());
        }
        Value::object(fields)
    }

    /// [Self::to_json] as the compact rapidjson Writer writes it.
    pub fn export_json(&self) -> String {
        write_json(&self.to_json())
    }

    /// `print_data` of the map: the text that C++ sends to the console, with
    /// the deformations, the speeds and the rows of the forces. None for the
    /// other classes.
    pub fn print_data(&self) -> Option<String> {
        const RULE: &str = "------\n";
        let Response::Map { deformation, rows } = &self.law.damper else {
            return None;
        };
        let list = |values: &mut dyn Iterator<Item = f64>| {
            let line: String = values.map(|x| stream(x) + " ").collect();
            line + "\n" + RULE
        };
        let mut text = list(&mut deformation.iter().copied());
        text += &list(&mut rows.iter().map(|r| r[0]));
        for row in rows {
            // Eigen pads the numbers of a row to the longest one.
            let cells: Vec<_> = row[1..].iter().map(|&x| stream(x)).collect();
            let width = cells.iter().map(String::len).max().unwrap_or(0);
            let cells: Vec<_> = cells.iter().map(|c| format!("{c:>width$}")).collect();
            text += &cells.join(" ");
            text.push('\n');
        }
        Some(text + RULE)
    }
}

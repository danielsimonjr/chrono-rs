//! Scalar ChFunction nodes in Chrono's polymorphic JSON object graph.
use crate::{
    function_operator::Operator,
    functions::{self, Sample},
    motion_profile,
    vehicle_json::Object,
};
use std::{cell::RefCell, collections::BTreeMap};

mod class_table;
mod law;
mod law_archive;
mod library;
pub use class_table::{function_class, Family, FunctionClass, FUNCTION_CLASSES};
pub use law::{
    FunctionLaw, PositionLaw, RotationLaw, ScalarLaw, SegmentLine, SharedLaw, MAX_LAW_DEPTH,
    MAX_SAMPLES, MAX_SAMPLE_WORK, MAX_TABLE_WORK, MAX_WORK,
};
pub use law_archive::{FunctionArchiveOptions, MAX_TABLE_VALUES};
pub use library::FunctionLibrary;

// References can extend a path beyond the JSON parser's own depth limit.
// FUNCT can visit one operand with many distinct arguments, even in a DAG.
const MAX_DEPTH: usize = 32;
const MAX_VALUES: usize = 65_536;

// A single shared polynomial may be evaluated at MAX_VALUES distinct
// arguments in a composition. Keep the work per evaluation bounded too.
pub(super) const MAX_COEFFICIENTS: usize = 64;

#[derive(Clone, Debug)]
enum Law {
    Constant(f64),
    Ramp {
        intercept: f64,
        slope: f64,
    },
    Sine {
        amplitude: f64,
        rate: f64,
        phase: f64,
        shift: f64,
    },
    Polynomial(Box<[f64]>),
    Poly23 {
        amplitude: f64,
        start: f64,
        end: f64,
    },
    Poly345 {
        height: f64,
        width: f64,
    },
    Cycloidal {
        height: f64,
        width: f64,
    },
    ConstAcc {
        displacement: f64,
        duration: f64,
        accel_end: f64,
        decel_start: f64,
    },
    Operation(Operator, u32, u32),
}

impl Law {
    fn class(&self) -> &'static str {
        match self {
            Self::Constant(_) => "ChFunctionConst",
            Self::Ramp { .. } => "ChFunctionRamp",
            Self::Sine { .. } => "ChFunctionSine",
            Self::Polynomial(_) => "ChFunctionPoly",
            Self::Poly23 { .. } => "ChFunctionPoly23",
            Self::Poly345 { .. } => "ChFunctionPoly345",
            Self::Cycloidal { .. } => "ChFunctionCycloidal",
            Self::ConstAcc { .. } => "ChFunctionConstAcc",
            Self::Operation(..) => "ChFunctionOperator",
        }
    }

    fn analytic(&self, t: f64) -> Option<Sample> {
        match *self {
            Self::Constant(c) => Some(functions::constant(c)),
            Self::Ramp { intercept, slope } => Some(functions::ramp(t, intercept, slope)),
            Self::Sine {
                amplitude,
                rate,
                phase,
                shift,
            } => {
                // The archive stores angular rate directly. A round trip
                // through Hz can affect finite differences of a parent node.
                let (s, c) = (rate * t + phase).sin_cos();
                Some([
                    amplitude * s + shift,
                    rate * amplitude * c,
                    -rate * rate * amplitude * s,
                    -rate * rate * rate * amplitude * c,
                ])
            }
            Self::Polynomial(ref coefficients) => {
                Some(functions::chrono_polynomial(t, coefficients))
            }
            Self::Poly23 {
                amplitude,
                start,
                end,
            } => Some(functions::poly23(t, amplitude, start, end)),
            Self::Poly345 { height, width } => Some(functions::poly345(t, height, width)),
            Self::Cycloidal { height, width } => Some(functions::cycloidal(t, height, width)),
            Self::ConstAcc {
                displacement,
                duration,
                accel_end,
                decel_start,
            } => Some(motion_profile::const_acc(
                t,
                displacement,
                accel_end,
                decel_start,
                duration,
            )),
            Self::Operation(..) => None,
        }
    }
}

const OPERATORS: &[(&str, Operator)] = &[
    ("ADD", Operator::Add),
    ("SUB", Operator::Sub),
    ("MUL", Operator::Mul),
    ("DIV", Operator::Div),
    ("POW", Operator::Pow),
    ("MAX", Operator::Max),
    ("MIN", Operator::Min),
    ("MODULO", Operator::Modulo),
    ("FABS", Operator::Abs),
    ("FUNCT", Operator::Compose),
];

fn operator(name: &str) -> Option<Operator> {
    OPERATORS
        .iter()
        .find(|(tag, _)| *tag == name)
        .map(|&(_, op)| op)
}

#[derive(Clone, Debug, Default)]
pub(super) struct Functions {
    nodes: BTreeMap<u32, (Law, usize)>,
}

impl Functions {
    /// Definitions can reference only previously completed objects. A
    /// malformed operand leaves no partially registered subgraph behind.
    pub(super) fn read(&mut self, node: &Object) -> Option<u32> {
        let mut added = Vec::new();
        let result = self.read_node(node, 1, &mut added);
        if result.is_none() {
            for id in added {
                self.nodes.remove(&id);
            }
        }
        result
    }

    fn read_node(&mut self, node: &Object, level: usize, added: &mut Vec<u32>) -> Option<u32> {
        if level > MAX_DEPTH {
            return None;
        }
        let class = node.string("_type")?;
        if node.contains("_reference_ID") {
            let id = node.id("_reference_ID")?;
            return (node.only_keys(&["_type", "_reference_ID"])
                && self.nodes.get(&id)?.0.class() == class)
                .then_some(id);
        }
        let id = node.id("_object_ID")?;
        if id == 0 || self.nodes.contains_key(&id) {
            return None;
        }
        let keys = |allowed: &[&str]| {
            node.keys().all(|key| {
                if let Some(version) = key.strip_prefix("_version_") {
                    (version == class || version == "N6chrono10ChFunctionE")
                        && node.id(key) == Some(0)
                } else {
                    matches!(key, "_type" | "_object_ID") || allowed.contains(&key)
                }
            })
        };
        let mut depth = 1;
        let law = match class {
            "ChFunctionConst" if keys(&["m_constant"]) => Law::Constant(node.number("m_constant")?),
            "ChFunctionRamp" if keys(&["m_y0", "m_ang_coeff"]) => Law::Ramp {
                intercept: node.number("m_y0")?,
                slope: node.number("m_ang_coeff")?,
            },
            "ChFunctionSine" if keys(&["m_ampl", "m_phase", "m_shift", "m_angular_rate"]) => {
                Law::Sine {
                    amplitude: node.number("m_ampl")?,
                    rate: node.number("m_angular_rate")?,
                    phase: node.number("m_phase")?,
                    shift: node.number("m_shift")?,
                }
            }
            "ChFunctionPoly" if keys(&["m_coeffs"]) => {
                let values = node.numbers("m_coeffs")?;
                if !(1..=MAX_COEFFICIENTS).contains(&values.len()) {
                    return None;
                }
                Law::Polynomial(values.into())
            }
            "ChFunctionPoly23" if keys(&["m_ampl", "m_x_start", "m_x_end"]) => {
                let start = node.number("m_x_start")?;
                let end = node.number("m_x_end")?;
                if start >= end || !(end - start).is_finite() {
                    return None;
                }
                Law::Poly23 {
                    amplitude: node.number("m_ampl")?,
                    start,
                    end,
                }
            }
            "ChFunctionPoly345" | "ChFunctionCycloidal" if keys(&["m_height", "m_width"]) => {
                let height = node.number("m_height")?;
                let width = node.number("m_width").filter(|x| *x > 0.)?;
                if class == "ChFunctionPoly345" {
                    Law::Poly345 { height, width }
                } else {
                    Law::Cycloidal { height, width }
                }
            }
            "ChFunctionConstAcc"
                if keys(&[
                    "m_displacement",
                    "m_duration",
                    "m_accel1_end",
                    "m_accel2_start",
                ]) =>
            {
                let duration = node.number("m_duration")?;
                let accel_end = node.number("m_accel1_end")?;
                let decel_start = node.number("m_accel2_start")?;
                if duration <= 0.
                    || accel_end * duration <= 0.
                    || accel_end > decel_start
                    || decel_start > 1.
                {
                    return None;
                }
                Law::ConstAcc {
                    displacement: node.number("m_displacement")?,
                    duration,
                    accel_end,
                    decel_start,
                }
            }
            "ChFunctionOperator" if keys(&["m_first_fun", "m_second_fun", "operation_type"]) => {
                let op = operator(node.string("operation_type")?)?;
                let a = self.read_node(node.object("m_first_fun")?, level + 1, added)?;
                let b = self.read_node(node.object("m_second_fun")?, level + 1, added)?;
                depth += self.nodes.get(&a)?.1.max(self.nodes.get(&b)?.1);
                if depth > MAX_DEPTH || self.nodes.contains_key(&id) {
                    return None;
                }
                Law::Operation(op, a, b)
            }
            _ => return None,
        };
        self.nodes.insert(id, (law, depth));
        added.push(id);
        Some(id)
    }

    pub(super) fn constant(&self, id: u32) -> Option<f64> {
        match self.nodes.get(&id)?.0 {
            Law::Constant(c) => Some(c),
            _ => None,
        }
    }

    /// GetVal at a single simulation time, in motor order. Share the work
    /// limit and memoized subexpressions across all roots in this step.
    pub(super) fn commands(&self, ids: &[u32], t: f64) -> Option<Vec<f64>> {
        if !t.is_finite() || ids.len() > MAX_VALUES {
            return None;
        }
        let mut cache = BTreeMap::new();
        ids.iter()
            .map(|&id| self.value(id, t, &mut cache))
            .collect()
    }

    /// Angular motors use GetDer(t) in Ct and GetVal(end) when scattering
    /// reactions. GetDer on an operator uses only the first stencil, even
    /// if the higher derivatives of the same graph would be undefined.
    pub(super) fn angle_commands(
        &self,
        ids: impl Iterator<Item = u32>,
        t: f64,
        end: f64,
    ) -> Option<Vec<(f64, f64)>> {
        let cache = RefCell::new(BTreeMap::new());
        ids.map(|id| {
            let slope = match self.nodes.get(&id)?.0.analytic(t) {
                Some(sample) => sample[1],
                None => functions::forward_derivative(
                    |x| {
                        self.value(id, x, &mut cache.borrow_mut())
                            .unwrap_or(f64::NAN)
                    },
                    t,
                ),
            };
            let target = self.value(id, end, &mut cache.borrow_mut())?;
            slope.is_finite().then_some((slope, target))
        })
        .collect()
    }

    pub(super) fn sample(&self, id: u32, t: f64) -> Option<Sample> {
        if !t.is_finite() {
            return None;
        }
        let sample = if let Some(s) = self.nodes.get(&id)?.0.analytic(t) {
            s
        } else {
            // Differentiate the whole expression once, as ChFunctionBase
            // does. Child derivative stencils would multiply the work.
            let cache = RefCell::new(BTreeMap::new());
            functions::sample(
                |x| {
                    self.value(id, x, &mut cache.borrow_mut())
                        .unwrap_or(f64::NAN)
                },
                t,
            )
        };
        sample.into_iter().all(f64::is_finite).then_some(sample)
    }

    pub(super) fn ramp_ids(&self) -> impl Iterator<Item = u32> + '_ {
        self.nodes
            .iter()
            .filter_map(|(&id, (law, _))| matches!(law, Law::Ramp { .. }).then_some(id))
    }

    /// One operator cache and evaluation budget for the entire sequence
    /// setup or query, including repeated segments and shared operands.
    /// GetDer3 differences the sequence's acceleration across joins, so
    /// child laws only supply their first two derivatives.
    pub(super) fn sequence_sampler<'a>(
        &'a self,
        ids: &'a [u32],
    ) -> impl Fn(usize, f64) -> Sample + 'a {
        let cache = RefCell::new(BTreeMap::new());
        move |index, t| {
            let id = ids[index];
            let law = &self.nodes[&id].0;
            if let Some([y, d, a, _]) = law.analytic(t) {
                return [y, d, a, 0.];
            }
            let value = |x| {
                self.value(id, x, &mut cache.borrow_mut())
                    .unwrap_or(f64::NAN)
            };
            [
                value(t),
                functions::difference(&value, t, 1),
                functions::difference(&value, t, 2),
                0.,
            ]
        }
    }

    fn value(&self, id: u32, t: f64, cache: &mut BTreeMap<(u32, u64), f64>) -> Option<f64> {
        let key = (id, t.to_bits());
        if let Some(&v) = cache.get(&key) {
            return Some(v);
        }
        if !t.is_finite() || cache.len() >= MAX_VALUES {
            return None;
        }
        let v = match self.nodes.get(&id)?.0 {
            Law::Operation(op, a, b) => {
                let second = if op == Operator::Abs {
                    0.
                } else {
                    self.value(b, t, cache)?
                };
                let first = self.value(a, op.argument(t, second), cache)?;
                op.combine(first, second)
            }
            ref law => law.analytic(t)?[0],
        };
        if !v.is_finite() || cache.len() >= MAX_VALUES {
            return None;
        }
        cache.insert(key, v);
        Some(v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // ChArchiveOutJSON: (ramp * constant) + the very same product.
    const PRODUCT_SUM: &str = r#"{
        "_type":"ChFunctionOperator","_object_ID":1000000001,
        "_version_ChFunctionOperator":0,"_version_N6chrono10ChFunctionE":0,
        "m_first_fun":{
            "_type":"ChFunctionOperator","_object_ID":1000000002,
            "m_first_fun":{"_type":"ChFunctionRamp","_object_ID":1000000003,
                "_version_ChFunctionRamp":0,"m_y0":-1,"m_ang_coeff":2},
            "m_second_fun":{"_type":"ChFunctionConst","_object_ID":1000000004,
                "_version_ChFunctionConst":0,"m_constant":3.25},
            "operation_type":"MUL"
        },
        "m_second_fun":{"_type":"ChFunctionOperator","_reference_ID":1000000002},
        "operation_type":"ADD"
    }"#;

    fn read(graph: &mut Functions, text: &str) -> Option<u32> {
        graph.read(&Object::parse_archive(text).unwrap())
    }

    #[test]
    fn shared_operands_and_angular_rate() {
        let mut graph = Functions::default();
        let sum = read(&mut graph, PRODUCT_SUM).unwrap();
        assert_eq!(graph.nodes.len(), 4);
        assert_eq!(graph.constant(sum), None);
        assert_eq!(graph.constant(1_000_000_004), Some(3.25));
        assert_eq!(
            read(
                &mut graph,
                r#"{"_type":"ChFunctionOperator","_reference_ID":1000000001}"#
            ),
            Some(sum)
        );
        let value = graph.sample(sum, 0.125).unwrap();
        assert_eq!(value[0], -4.875);
        assert!((value[1] - 13.).abs() < 1e-9);
        assert_eq!(
            graph.sample(1_000_000_003, 0.125),
            Some([-0.75, 2., 0., 0.])
        );
        let sine = read(
            &mut graph,
            r#"{"_type":"ChFunctionSine","_object_ID":1000000005,
            "_version_ChFunctionSine":0,"m_ampl":1.5,"m_phase":-0.25,"m_shift":0.5,
            "m_angular_rate":4.71238898038469}"#,
        )
        .unwrap();
        let expected = [
            0.9988850387328456,
            6.666179693716905,
            -11.07854544130949,
            -148.03325199801196,
        ];
        for (a, b) in graph.sample(sine, 0.125).unwrap().into_iter().zip(expected) {
            assert!((a - b).abs() < 1e-12);
        }
    }

    #[test]
    fn commands_follow_motor_order_and_shared_arguments() {
        let mut graph = Functions::default();
        let sum = read(&mut graph, PRODUCT_SUM).unwrap();
        let ramp = 1_000_000_003;
        let sine = read(
            &mut graph,
            r#"{"_type":"ChFunctionSine","_object_ID":5,
            "m_ampl":2,"m_phase":0.25,"m_shift":1,"m_angular_rate":-3}"#,
        )
        .unwrap();
        let nested = read(
            &mut graph,
            r#"{"_type":"ChFunctionOperator","_object_ID":6,
            "m_first_fun":{"_type":"ChFunctionSine","_reference_ID":5},
            "m_second_fun":{"_type":"ChFunctionRamp","_reference_ID":1000000003},
            "operation_type":"FUNCT"}"#,
        )
        .unwrap();
        for t in [0.125, 0.5, 1.] {
            let x = -1. + 2. * t;
            let f = |v: f64| 2. * (-3. * v + 0.25).sin() + 1.;
            let ids = [sum, ramp, sine, sum, nested, 1_000_000_004];
            assert_eq!(
                graph.commands(&ids, t),
                Some(vec![6.5 * x, x, f(t), 6.5 * x, f(x), 3.25])
            );
        }
        assert_eq!(graph.commands(&[], 0.), Some(vec![]));
        assert!(graph.commands(&[sum, 0], 0.).is_none());
        assert!(graph.commands(&[sum], f64::NAN).is_none());
        assert!(graph.commands(&vec![sum; MAX_VALUES + 1], 0.).is_none());
    }

    #[test]
    fn commands_require_only_the_current_value() {
        let mut graph = Functions::default();
        // The derivative stencil would evaluate the pole one step ahead.
        let id = read(&mut graph, r#"{"_type":"ChFunctionOperator","_object_ID":1,
            "m_first_fun":{"_type":"ChFunctionConst","_object_ID":2,"m_constant":1},
            "m_second_fun":{"_type":"ChFunctionRamp","_object_ID":3,"m_y0":-0.000004,"m_ang_coeff":1},
            "operation_type":"DIV"}"#).unwrap();
        assert!(graph.sample(id, 0.).is_none());
        assert_eq!(graph.commands(&[id], 0.), Some(vec![-250000.]));
        assert!(graph.commands(&[2, id], 4e-6).is_none());
        assert_eq!(graph.commands(&[id], 8e-6), Some(vec![250000.]));
    }

    #[test]
    fn bad_graphs_leave_no_operand_definitions() {
        let mut graph = Functions::default();
        for bad in [
            PRODUCT_SUM.replace("ADD", "UNKNOWN"),
            PRODUCT_SUM.replace("1000000004", "1000000001"),
            PRODUCT_SUM.replace("1000000004", "1000000003"),
            PRODUCT_SUM.replace("1000000002}", "1000000001}"),
            PRODUCT_SUM.replace("1000000002}", "1000000003}"),
            PRODUCT_SUM.replace("m_y0", "other"),
            PRODUCT_SUM.replace("Ramp\":0", "Ramp\":1"),
        ] {
            assert!(read(&mut graph, &bad).is_none());
            assert!(graph.nodes.is_empty());
        }
        let id = read(&mut graph, PRODUCT_SUM).unwrap();
        assert!(graph.sample(id, f64::NAN).is_none());
        assert!(graph.sample(0, 0.).is_none());
    }

    #[test]
    fn shared_dag_depth_is_bounded_across_roots() {
        let mut graph = Functions::default();
        let mut id = read(&mut graph, PRODUCT_SUM).unwrap();
        // Each additional definition doubles the expanded tree.
        for depth in 4..=MAX_DEPTH + 1 {
            let next = read(
                &mut graph,
                &format!(
                    r#"{{"_type":"ChFunctionOperator","_object_ID":{depth},
                "operation_type":"ADD",
                "m_first_fun":{{"_type":"ChFunctionOperator","_reference_ID":{id}}},
                "m_second_fun":{{"_type":"ChFunctionOperator","_reference_ID":{id}}}}}"#
                ),
            );
            if depth > MAX_DEPTH {
                assert!(next.is_none());
            } else {
                id = next.unwrap();
            }
        }
        assert_eq!(
            graph.sample(id, 0.125).unwrap()[0],
            -4.875 * 2_f64.powi((MAX_DEPTH - 3) as i32)
        );
    }
}

//! Scalar ChFunction nodes in Chrono's polymorphic JSON object graph.
use crate::{
    function_operator::Operator,
    functions::{self, Sample},
    vehicle_json::Object,
};
use std::{cell::RefCell, collections::BTreeMap};

// References can extend a path beyond the JSON parser's own depth limit.
// FUNCT can visit one operand with many distinct arguments, even in a DAG.
const MAX_DEPTH: usize = 32;
const MAX_VALUES: usize = 65_536;

#[derive(Clone, Copy, Debug)]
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
    Operation(Operator, u32, u32),
}

impl Law {
    fn class(self) -> &'static str {
        match self {
            Self::Constant(_) => "ChFunctionConst",
            Self::Ramp { .. } => "ChFunctionRamp",
            Self::Sine { .. } => "ChFunctionSine",
            Self::Operation(..) => "ChFunctionOperator",
        }
    }

    fn analytic(self, t: f64) -> Option<Sample> {
        match self {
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
            Self::Operation(..) => None,
        }
    }
}

fn operator(name: &str) -> Option<Operator> {
    Some(match name {
        "ADD" => Operator::Add,
        "SUB" => Operator::Sub,
        "MUL" => Operator::Mul,
        "DIV" => Operator::Div,
        "POW" => Operator::Pow,
        "MAX" => Operator::Max,
        "MIN" => Operator::Min,
        "MODULO" => Operator::Modulo,
        "FABS" => Operator::Abs,
        "FUNCT" => Operator::Compose,
        _ => return None,
    })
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
            leaf => leaf.analytic(t)?[0],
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

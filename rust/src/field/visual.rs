//! Visual data extractors of ChVisualDataExtractor.h: objects that look
//! into the data of a node or of a material point and give a scalar, a
//! vector or a 3×3 tensor when the data type allows it (None otherwise),
//! and the wrappers that turn a vector into a component or a tensor into
//! a scalar for painting meshes.
//!
//! The node quantities read [FieldData]; the material-point tensors are
//! the [PointTensor] extractors of the field models. The eigenvalues are
//! those of [symmetric_eigen] on the lower triangle, which is what the
//! Eigen SelfAdjointEigenSolver of the class reads.
use super::deformation::{PointTensor, PointTensors};
use super::node_field::{FieldData, FieldKind};
use super::stress::determinant;
use crate::eigen3::symmetric_eigen;
use crate::hexa::Matrix3;
use crate::math::{Quat, Vec3};

/// DataAtNode and DataAtMaterialpoint: where the data of an extractor
/// lives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DataLocation {
    /// DataAtNode.
    Node,
    /// DataAtMaterialpoint.
    MaterialPoint,
}

/// The value of an extractor: the Extract results of
/// ChVisualDataExtractorScalarBase, ChVisualDataExtractorVectorBase,
/// ChVisualDataExtractorMatrix33Base and
/// ChVisualDataExtractorQuaternionBase.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum VisualValue {
    /// A scalar, in the unit of its quantity.
    Scalar(f64),
    /// A vector, in the unit of its quantity.
    Vector(Vec3),
    /// A 3×3 tensor, row-major.
    Tensor(Matrix3),
    /// A quaternion, as the data hold it (no normalization).
    Quaternion(Quat),
}

/// The ready-to-use node extractors: ExtractPos, ExtractPosDt and
/// ExtractPosDt2 (vectors of ChFieldDataPos3D, in m, m/s, m/s²),
/// ExtractTemperature (T() of ChFieldDataTemperature, in K) and
/// ExtractElectricPotential (V() of ChFieldDataElectricPotential, in V).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeQuantity {
    /// ExtractPos.
    Pos,
    /// ExtractPosDt.
    PosDt,
    /// ExtractPosDt2.
    PosDt2,
    /// ExtractTemperature.
    Temperature,
    /// ExtractElectricPotential.
    ElectricPotential,
}

impl NodeQuantity {
    /// Every node extractor, in the order of the header.
    pub const ALL: [Self; 5] = [
        Self::Pos,
        Self::PosDt,
        Self::PosDt2,
        Self::Temperature,
        Self::ElectricPotential,
    ];

    /// ExtractImpl through Extract: the quantity of data of its type, None
    /// for data of another type.
    pub fn extract(self, data: &FieldData) -> Option<VisualValue> {
        match self {
            Self::Pos => data.pos().map(VisualValue::Vector),
            Self::PosDt => data.pos_dt().map(VisualValue::Vector),
            Self::PosDt2 => data.pos_dt2().map(VisualValue::Vector),
            Self::Temperature => data.temperature().map(VisualValue::Scalar),
            Self::ElectricPotential => data.potential().map(VisualValue::Scalar),
        }
    }
}

/// eVectorConversion of ChVisualDataExtractorVectorToScalar.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VectorComponent {
    /// X: the x component.
    X,
    /// Y: the y component.
    Y,
    /// Z: the z component.
    Z,
    /// LENGTH: the Euclidean length.
    Length,
}

impl VectorComponent {
    /// Every component, in the order of the enum of the class.
    pub const ALL: [Self; 4] = [Self::X, Self::Y, Self::Z, Self::Length];

    /// The component of a vector.
    pub fn apply(self, v: Vec3) -> f64 {
        match self {
            Self::X => v.x,
            Self::Y => v.y,
            Self::Z => v.z,
            Self::Length => v.norm(),
        }
    }
}

/// eTensorConversion of ChVisualDataExtractorTensorToScalar.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TensorScalar {
    /// VON_MISES: √(½((λ1−λ2)² + (λ2−λ3)² + (λ3−λ1)²)) of the eigenvalues.
    VonMises,
    /// PRINCIPAL_1: √λ1 of the smallest eigenvalue, as the class computes
    /// it (NaN for a negative eigenvalue).
    Principal1,
    /// PRINCIPAL_2: √λ2 of the middle eigenvalue.
    Principal2,
    /// PRINCIPAL_3: √λ3 of the largest eigenvalue.
    Principal3,
    /// INVARIANT_1: the trace.
    Invariant1,
    /// INVARIANT_2: ½(tr(A)² − tr(A A)).
    Invariant2,
    /// INVARIANT_3: the determinant.
    Invariant3,
}

impl TensorScalar {
    /// Every conversion, in the order of the header.
    pub const ALL: [Self; 7] = [
        Self::VonMises,
        Self::Principal1,
        Self::Principal2,
        Self::Principal3,
        Self::Invariant1,
        Self::Invariant2,
        Self::Invariant3,
    ];

    /// The scalar of a tensor. The eigenvalues are those of the lower
    /// triangle, ascending; the invariants use the whole tensor. None for a
    /// tensor with a non-finite entry.
    pub fn apply(self, a: &Matrix3) -> Option<f64> {
        if a.iter().flatten().any(|x| !x.is_finite()) {
            return None;
        }
        let eigen = || {
            let lower = std::array::from_fn(|i| std::array::from_fn(|j| a[i.max(j)][i.min(j)]));
            symmetric_eigen(lower).map(|(e, _)| e)
        };
        let trace = a[0][0] + a[1][1] + a[2][2];
        Some(match self {
            Self::VonMises => {
                let e = eigen()?;
                let (p, q, r) = (e[0] - e[1], e[1] - e[2], e[2] - e[0]);
                (0.5 * (p * p + q * q + r * r)).sqrt()
            }
            Self::Principal1 => eigen()?[0].sqrt(),
            Self::Principal2 => eigen()?[1].sqrt(),
            Self::Principal3 => eigen()?[2].sqrt(),
            Self::Invariant1 => trace,
            Self::Invariant2 => {
                let aa: f64 = (0..3)
                    .flat_map(|i| (0..3).map(move |j| (i, j)))
                    .map(|(i, j)| a[i][j] * a[j][i])
                    .sum();
                0.5 * (trace * trace - aa)
            }
            Self::Invariant3 => determinant(a),
        })
    }
}

// The first datum that gives a value, or as compiled the last one.
fn in_walk(
    all: &[FieldData],
    compiled_quirks: bool,
    f: impl Fn(&FieldData) -> Option<VisualValue>,
) -> Option<VisualValue> {
    if compiled_quirks {
        all.iter().rev().find_map(f)
    } else {
        all.iter().find_map(f)
    }
}

// ExtractImpl of the quaternion extractor.
fn quaternion(data: &FieldData) -> Option<VisualValue> {
    if data.kind() != FieldKind::Generic(4) {
        return None;
    }
    let &[e0, e1, e2, e3] = data.state().as_array()?;
    Some(VisualValue::Quaternion(Quat::new(e0, e1, e2, e3)))
}

/// get_data_per_matpoint_aux: the auxiliary data that a model computes at a
/// material point. ChFieldDataAuxiliaryDeformation holds the tensors,
/// ChFieldDataAuxiliaryThermal the heat flux and
/// ChFieldDataAuxiliaryThermoDeformation both.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AuxiliaryData {
    pub tensors: Option<PointTensors>,
    /// The heat flux q in W/m².
    pub heat_flux: Option<Vec3>,
}

/// Where an extractor looks: the data of a node, or the data of a material
/// point.
#[derive(Clone, Copy, Debug)]
pub enum VisualSource<'a> {
    /// The data of a node.
    Node(&'a FieldData),
    /// The tensors of a material point, and whether the model is a
    /// thermo-deformation model.
    Point(&'a PointTensors, bool),
    /// The states that a material keeps at a point, in the order of the
    /// VisitTree walk; the first datum of the type of the extractor counts.
    /// The walk of the class is meant to stop there, but a match only ends
    /// its own branch and the walk goes on to the siblings
    /// (ChFieldData.h:80), so with `compiled_quirks` the last datum counts.
    States(&'a [FieldData]),
    /// The auxiliary data of a material point.
    Auxiliary(&'a AuxiliaryData),
}

/// ChVisualDataExtractor: a node or material-point extractor, or one of
/// the scalar wrappers ChVisualDataExtractorVectorToScalar and
/// ChVisualDataExtractorTensorToScalar. The virtual clone of the class is
/// the derived `clone`.
#[derive(Clone, Debug, PartialEq)]
pub enum VisualExtractor {
    /// A node extractor (ChVisualDataExtractorScalar or
    /// ChVisualDataExtractorVector at DataAtNode).
    Node(NodeQuantity),
    /// A material-point tensor (ChVisualDataExtractorMatrix33 at
    /// DataAtMaterialpoint).
    Point(PointTensor),
    /// ChVisualDataExtractorScalar or ChVisualDataExtractorVector of the
    /// data type of a quantity at DataAtMaterialpoint: the quantity of the
    /// states that a material keeps at its points.
    PointState(NodeQuantity),
    /// ExtractHeatFlux of ChFEModelThermal and ChFEModelThermoDeformation:
    /// the heat flux q at a material point, in W/m².
    HeatFlux,
    /// ChVisualDataExtractorQuaternion at the given location for data that
    /// hold a quaternion: the four states of a `ChFieldDataGeneric<4>` as
    /// (e0, e1, e2, e3). The framework has no ready-to-use extractor of
    /// this kind.
    Quaternion(DataLocation),
    /// ChVisualDataExtractorVectorToScalar of a vector extractor.
    VectorToScalar(Box<VisualExtractor>, VectorComponent),
    /// ChVisualDataExtractorTensorToScalar of a tensor extractor.
    TensorToScalar(Box<VisualExtractor>, TensorScalar),
}

impl VisualExtractor {
    /// Whether the extractor gives vectors.
    pub fn is_vector(&self) -> bool {
        matches!(
            self,
            Self::HeatFlux
                | Self::Node(NodeQuantity::Pos | NodeQuantity::PosDt | NodeQuantity::PosDt2)
                | Self::PointState(NodeQuantity::Pos | NodeQuantity::PosDt | NodeQuantity::PosDt2)
        )
    }

    /// Whether the extractor gives scalars.
    pub fn is_scalar(&self) -> bool {
        !(self.is_vector() || self.is_tensor() || self.is_quaternion())
    }

    /// Whether the extractor gives quaternions.
    pub fn is_quaternion(&self) -> bool {
        matches!(self, Self::Quaternion(_))
    }

    /// Whether the extractor gives tensors.
    pub fn is_tensor(&self) -> bool {
        matches!(self, Self::Point(_))
    }

    /// The ChVisualDataExtractorVectorToScalar constructor: a component of
    /// a vector extractor; None for another extractor.
    pub fn vector_to_scalar(vector: Self, component: VectorComponent) -> Option<Self> {
        vector
            .is_vector()
            .then(|| Self::VectorToScalar(Box::new(vector), component))
    }

    /// The ChVisualDataExtractorTensorToScalar constructor: a scalar of a
    /// tensor extractor; None for another extractor.
    pub fn tensor_to_scalar(tensor: Self, what: TensorScalar) -> Option<Self> {
        tensor
            .is_tensor()
            .then(|| Self::TensorToScalar(Box::new(tensor), what))
    }

    /// X() of ChVisualDataExtractorVector.
    pub fn x(&self) -> Option<Self> {
        Self::vector_to_scalar(self.clone(), VectorComponent::X)
    }

    /// Y() of ChVisualDataExtractorVector.
    pub fn y(&self) -> Option<Self> {
        Self::vector_to_scalar(self.clone(), VectorComponent::Y)
    }

    /// Z() of ChVisualDataExtractorVector.
    pub fn z(&self) -> Option<Self> {
        Self::vector_to_scalar(self.clone(), VectorComponent::Z)
    }

    /// Length() of ChVisualDataExtractorVector.
    pub fn length(&self) -> Option<Self> {
        Self::vector_to_scalar(self.clone(), VectorComponent::Length)
    }

    /// VonMises() of ChVisualDataExtractorMatrix33.
    pub fn von_mises(&self) -> Option<Self> {
        Self::tensor_to_scalar(self.clone(), TensorScalar::VonMises)
    }

    /// I1() of ChVisualDataExtractorMatrix33.
    pub fn i1(&self) -> Option<Self> {
        Self::tensor_to_scalar(self.clone(), TensorScalar::Invariant1)
    }

    /// I2() of ChVisualDataExtractorMatrix33.
    pub fn i2(&self) -> Option<Self> {
        Self::tensor_to_scalar(self.clone(), TensorScalar::Invariant2)
    }

    /// I3() of ChVisualDataExtractorMatrix33.
    pub fn i3(&self) -> Option<Self> {
        Self::tensor_to_scalar(self.clone(), TensorScalar::Invariant3)
    }

    /// Principal1() of ChVisualDataExtractorMatrix33.
    pub fn principal1(&self) -> Option<Self> {
        Self::tensor_to_scalar(self.clone(), TensorScalar::Principal1)
    }

    /// Principal2() of ChVisualDataExtractorMatrix33.
    pub fn principal2(&self) -> Option<Self> {
        Self::tensor_to_scalar(self.clone(), TensorScalar::Principal2)
    }

    /// Principal3() of ChVisualDataExtractorMatrix33.
    pub fn principal3(&self) -> Option<Self> {
        Self::tensor_to_scalar(self.clone(), TensorScalar::Principal3)
    }

    /// Where the data of the extractor lives: the location of the wrapped
    /// extractor for a wrapper.
    pub fn location(&self) -> DataLocation {
        match self {
            Self::Node(_) => DataLocation::Node,
            Self::Point(_) | Self::PointState(_) | Self::HeatFlux => DataLocation::MaterialPoint,
            Self::Quaternion(location) => *location,
            Self::VectorToScalar(inner, _) | Self::TensorToScalar(inner, _) => inner.location(),
        }
    }

    /// IsDataAtMaterialpoint.
    pub fn is_data_at_materialpoint(&self) -> bool {
        self.location() == DataLocation::MaterialPoint
    }

    /// IsDataAtNode. With `compiled_quirks` a wrapper answers the
    /// IsDataAtMaterialpoint of the wrapped extractor, as the compiled
    /// classes do (ChVisualDataExtractor.h:149 and :269).
    pub fn is_data_at_node(&self, compiled_quirks: bool) -> bool {
        match self {
            Self::VectorToScalar(inner, _) | Self::TensorToScalar(inner, _) if compiled_quirks => {
                inner.is_data_at_materialpoint()
            }
            _ => self.location() == DataLocation::Node,
        }
    }

    /// Extract: the value for the source, None where its data type does
    /// not hold the quantity. `compiled_quirks` reaches the stress
    /// extractors of the thermo-deformation model ([PointTensor::extract])
    /// and the walk of [VisualSource::States].
    pub fn extract(&self, source: VisualSource, compiled_quirks: bool) -> Option<VisualValue> {
        match (self, source) {
            (Self::Node(q) | Self::PointState(q), VisualSource::Node(data)) => q.extract(data),
            (Self::Node(q) | Self::PointState(q), VisualSource::States(all)) => {
                in_walk(all, compiled_quirks, |d| q.extract(d))
            }
            (Self::Quaternion(_), VisualSource::Node(data)) => quaternion(data),
            (Self::Quaternion(_), VisualSource::States(all)) => {
                in_walk(all, compiled_quirks, quaternion)
            }
            (Self::Point(t), VisualSource::Point(tensors, thermo)) => t
                .extract(tensors, thermo, compiled_quirks)
                .map(VisualValue::Tensor),
            (Self::Point(t), VisualSource::Auxiliary(d)) => t
                .extract(d.tensors.as_ref()?, d.heat_flux.is_some(), compiled_quirks)
                .map(VisualValue::Tensor),
            (Self::HeatFlux, VisualSource::Auxiliary(d)) => d.heat_flux.map(VisualValue::Vector),
            (Self::VectorToScalar(inner, c), _) => match inner.extract(source, compiled_quirks)? {
                VisualValue::Vector(v) => Some(VisualValue::Scalar(c.apply(v))),
                _ => None,
            },
            (Self::TensorToScalar(inner, w), _) => match inner.extract(source, compiled_quirks)? {
                VisualValue::Tensor(a) => w.apply(&a).map(VisualValue::Scalar),
                _ => None,
            },
            _ => None,
        }
    }
}

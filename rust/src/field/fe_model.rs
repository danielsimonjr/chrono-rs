//! The bookkeeping of ChFEModel and ChFEModelImpl of
//! src/chrono/fea/multiphysics, shared by the three field models.
//!
//! [FieldModel] is the interface of the abstract ChFEModel: the elements of
//! a model by id, their removal, the fields with their per-node data and the
//! counts of the class. Element ids stay valid after a removal (the removed
//! slot stays empty), so element loads and handles keep their elements. The
//! fields are snapshots: [FieldModel::field] builds the ChField of one field
//! from the node state of the model, and [FieldModel::element_node_data] the
//! ChFieldData of one node of one element, as get_data_per_node of the
//! element iterator.
//!
//! Two counts of the compiled class differ from its documentation:
//! GetNumNodes sums the node counts of the elements, so a node shared by
//! two elements counts twice (ChFEModel.h:326), and GetNumNodes and
//! GetNumPerNodeCoordsPosLevel read 0 until InitialDataSetup has run
//! (ChFEModel.h:331–333). [FieldModel::num_nodes] counts each node once,
//! or sums with `compiled_quirks`; the per-node counts are those of the
//! fields at all times.
use super::deformation::FieldElement;
use super::model::Error;
use super::node_field::{FieldData, FieldKind, NodeField};
use super::visual::AuxiliaryData;
use crate::math::Vec3;

/// ChFEModel: the elements and fields of a field model.
pub trait FieldModel {
    /// The kinds of the fields, in the order of GetField.
    fn field_kinds(&self) -> &[FieldKind];

    /// The number of element ids issued, removed ones included.
    fn element_slots(&self) -> usize;

    /// The shape and node indices of element `id`; None when the element
    /// was removed or never added.
    fn element_at(&self, id: usize) -> Option<(&FieldElement, &[usize])>;

    /// RemoveElement: the element leaves the model and its id stays empty.
    /// False, with the model unchanged, for an unknown or removed element.
    /// Element loads on it keep loading it, as a ChLoad on a removed
    /// element of the class does.
    fn remove_element(&mut self, id: usize) -> bool;

    /// The number of nodes of the model.
    fn model_nodes(&self) -> usize;

    /// The ChFieldData of node `node` in field `field`, built from the
    /// state of the model; None for an unknown node or field.
    fn node_data(&self, node: usize, field: usize) -> Option<FieldData>;

    /// The reference position of a node (ChNodeFEAfieldXYZ), in m.
    fn node_reference(&self, node: usize) -> Option<Vec3>;

    /// GetQuadratureOrder of element `id`.
    fn quadrature_order(&self, id: usize) -> Option<usize> {
        self.element_at(id).map(|(e, _)| e.default_order())
    }

    /// get_data_per_matpoint of the element iterator: the states that the
    /// material keeps at point `point` of element `id`, in the order of the
    /// VisitTree walk; empty for a material without states.
    fn point_states_at(&self, _id: usize, _point: usize) -> &[FieldData] {
        &[]
    }

    /// get_data_per_matpoint_aux of the element iterator: the auxiliary
    /// data of each point of element `id` at the current state; empty for a
    /// model without auxiliary data or an unknown element.
    fn auxiliary_data(&self, _id: usize) -> Result<Vec<AuxiliaryData>, Error> {
        Ok(Vec::new())
    }

    /// IsElementAdded.
    fn is_element_added(&self, id: usize) -> bool {
        self.element_at(id).is_some()
    }

    /// CreateIteratorOnElements: the elements in id order, with get_element
    /// as the shape and node indices.
    fn elements(&self) -> impl Iterator<Item = (usize, &FieldElement, &[usize])> + '_ {
        (0..self.element_slots()).filter_map(|id| self.element_at(id).map(|(e, n)| (id, e, n)))
    }

    /// GetNumFields.
    fn num_fields(&self) -> usize {
        self.field_kinds().len()
    }

    /// GetNumPerNodeCoordsPosLevel: the position-level coordinates of one
    /// node summed over the fields.
    fn num_per_node_coords_pos_level(&self) -> usize {
        self.field_kinds()
            .iter()
            .map(|k| k.num_coords_pos_level())
            .sum()
    }

    /// GetNumPerNodeCoordsVelLevel.
    fn num_per_node_coords_vel_level(&self) -> usize {
        self.field_kinds()
            .iter()
            .map(|k| k.num_coords_vel_level())
            .sum()
    }

    /// GetNumNodes: the nodes of the elements of the model, each counted
    /// once; with `compiled_quirks` the sum of the node counts of the
    /// elements, as compiled after InitialDataSetup.
    fn num_nodes(&self, compiled_quirks: bool) -> usize {
        if compiled_quirks {
            return self.elements().map(|(_, _, n)| n.len()).sum();
        }
        let mut seen = vec![false; self.model_nodes()];
        for (_, _, nodes) in self.elements() {
            for &n in nodes {
                if let Some(s) = seen.get_mut(n) {
                    *s = true;
                }
            }
        }
        seen.iter().filter(|&&s| s).count()
    }

    /// GetField: the ChField of field `field` with every node of the model
    /// in node order; None for an unknown field.
    fn field(&self, field: usize) -> Option<NodeField> {
        let mut out = NodeField::new(*self.field_kinds().get(field)?)?;
        for node in 0..self.model_nodes() {
            out.add_node(node).ok()?;
            *out.node_data_mut(node)? = self.node_data(node, field)?;
        }
        Some(out)
    }

    /// get_data_per_node of the element iterator: the data of node `i_node`
    /// of element `id` in field `field`.
    fn element_node_data(&self, id: usize, i_node: usize, field: usize) -> Option<FieldData> {
        let (_, nodes) = self.element_at(id)?;
        self.node_data(*nodes.get(i_node)?, field)
    }
}

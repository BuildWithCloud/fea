use nalgebra::SVector;

use crate::model::NodeId;
pub struct BoundaryCondition<const D: usize> {
    pub node_id: NodeId,
    pub fixed_directions: SVector<bool, D>,
}

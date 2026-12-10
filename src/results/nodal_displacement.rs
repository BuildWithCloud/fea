use crate::{model::NodeId, results::displacement::Displacement};

#[derive(Debug)]
pub struct NodalDisplacement<const D: usize> {
    pub node_id: NodeId,
    pub displacement: Displacement<D>,
}

use crate::model::{Force, NodeId};

#[derive(Debug)]
pub struct Reaction<const D: usize> {
    #[allow(dead_code)]
    pub node_id: NodeId,
    #[allow(dead_code)]
    pub force: Force<D>,
}

use crate::model::{NodeId, force::Force};

pub struct Load<const D: usize> {
    pub node_id: NodeId,
    pub force: Force<D>,
}

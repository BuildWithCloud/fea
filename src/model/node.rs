use crate::model::{NodeId, position::Position};

#[derive(Debug)]
pub struct Node<const D: usize> {
    pub id: NodeId,
    /// The label the user gave this node in the input.
    pub label: usize,
    pub position: Position<D>,
}

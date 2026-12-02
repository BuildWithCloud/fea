#[derive(Debug)]
#[allow(dead_code)]
pub enum TrussError {
    DuplicateNodeId { node_id: usize },
    NonExistentNodeId { node_id: usize },
    ElementConnectsToSelf { node_id: usize },
    NodeHasMultipleBoundaryConditions { node_id: usize },
    MultipleNodesInOneLocation { node_ids: Vec<usize> },
}

use crate::model::{NodeId, Truss};

use nalgebra::SVector;

pub struct ElementResult<const D: usize> {
    pub node_1_id: NodeId,
    pub node_2_id: NodeId,
    pub axial_force: f64,
    pub stress: f64,
    #[allow(dead_code)]
    pub strain: f64,
}

impl<const D: usize> ElementResult<D> {
    pub(crate) fn direction_vector(&self, truss: &Truss<D>) -> SVector<f64, D> {
        let node_1_position = truss.node(self.node_1_id).position;
        let node_2_position = truss.node(self.node_2_id).position;
        (node_2_position - node_1_position).normalize()
    }
}

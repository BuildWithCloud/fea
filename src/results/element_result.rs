use crate::model::truss::Truss;

use nalgebra::SVector;

pub struct ElementResult<const D: usize>{
    pub node_1_id: usize,
    pub node_2_id: usize,
    pub axial_force: f64,
    pub stress: f64,
    pub strain: f64,
}

impl<const D: usize> ElementResult<D>{
    pub fn direction_vector(&self, truss: &Truss<D>) -> SVector<f64, D>{
        let mut node_1_position = truss.node(self.node_1_id).position;
        let mut node_2_position = truss.node(self.node_2_id).position;
        (node_2_position - node_1_position).normalize()
    }
}
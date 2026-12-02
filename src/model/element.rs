use nalgebra::{DMatrix, SMatrix, SVector};
use std::ops::Neg;

use crate::{model::node::Node, results::element_result::ElementResult};

pub struct Element {
    pub node_1_id: usize,
    pub node_2_id: usize,
    pub youngs_modulus: f64,
    pub area: f64,
}

/// An element together with the two nodes it connects, so geometry-dependent
/// calculations have the positions they need. Create one with `Truss::element_views`.
pub struct ElementView<'a, const D: usize> {
    pub element: &'a Element,
    pub node_1: &'a Node<D>,
    pub node_2: &'a Node<D>,
}

impl<const D: usize> ElementView<'_, D> {
    fn length(&self) -> f64 {
        (self.node_2.position - self.node_1.position).norm()
    }

    fn axial_stiffness(&self) -> f64 {
        self.element.youngs_modulus * self.element.area / self.length()
    }

    fn direction_vector(&self) -> SVector<f64, D> {
        let differences: SVector<f64, D> = self.node_2.position - self.node_1.position;
        differences.normalize()
    }

    pub fn stiffness_matrix(&self) -> DMatrix<f64> {
        let direction_vector = self.direction_vector();
        let b: SMatrix<f64, D, D> = direction_vector * direction_vector.transpose();
        let mut stiffness_matrix = DMatrix::zeros(2 * D, 2 * D);
        stiffness_matrix.view_mut((0, 0), (D, D)).copy_from(&b);
        stiffness_matrix.view_mut((D, D), (D, D)).copy_from(&b);
        stiffness_matrix
            .view_mut((0, D), (D, D))
            .copy_from(&b.neg());
        stiffness_matrix
            .view_mut((D, 0), (D, D))
            .copy_from(&b.neg());
        stiffness_matrix = stiffness_matrix * self.axial_stiffness();
        return stiffness_matrix;
    }

    pub fn result(&self, u1: &SVector<f64, D>, u2: &SVector<f64, D>) -> ElementResult<D> {
        let direction_vector = self.direction_vector();
        let extension = direction_vector.dot(&(u2 - u1));
        let strain = extension / self.length();
        let stress = strain * self.element.youngs_modulus;
        let axial_force = stress * self.element.area;
        ElementResult {
            node_1_id: self.node_1.id,
            node_2_id: self.node_2.id,
            axial_force: axial_force,
            stress: stress,
            strain: strain,
        }
    }
}

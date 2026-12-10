//! Unvalidated input to `Truss::new`.
//!
//! Nodes are referred to by user-chosen `usize` labels, which may be duplicated or
//! point at nodes that don't exist. `Truss::new` checks them and converts every
//! label into a `NodeId`, so nothing past construction ever sees a raw label.

use nalgebra::SVector;

use crate::model::{Force, Position};

pub struct TrussSpec<const D: usize> {
    pub nodes: Vec<NodeSpec<D>>,
    pub elements: Vec<ElementSpec>,
    pub loads: Vec<LoadSpec<D>>,
    pub boundary_conditions: Vec<BoundaryConditionSpec<D>>,
}

pub struct NodeSpec<const D: usize> {
    pub label: usize,
    pub position: Position<D>,
}

pub struct ElementSpec {
    pub node_1: usize,
    pub node_2: usize,
    pub youngs_modulus: f64,
    pub area: f64,
}

pub struct LoadSpec<const D: usize> {
    pub node: usize,
    pub force: Force<D>,
}

pub struct BoundaryConditionSpec<const D: usize> {
    pub node: usize,
    pub fixed_directions: SVector<bool, D>,
}

use std::collections::{HashMap, HashSet};

use nalgebra::{DVector, SVector};
use nalgebra_sparse::factorization::CscCholesky;
use nalgebra_sparse::{CooMatrix, CscMatrix};

use crate::model::boundary_condition::BoundaryCondition;
use crate::model::element::{Element, ElementView};
use crate::model::force::Force;
use crate::model::load::Load;
use crate::model::node::Node;
use crate::model::spec::TrussSpec;
use crate::model::truss_error::TrussError;
use crate::results::Displacement;
use crate::results::ElementResult;
use crate::results::NodalDisplacement;
use crate::results::Reaction;
use crate::results::TrussResult;

pub struct Truss<const D: usize> {
    nodes: Vec<Node<D>>,
    elements: Vec<Element>,
    loads: Vec<Load<D>>,
    boundary_conditions: Vec<BoundaryCondition<D>>,
}
impl<const D: usize> Truss<D> {
    /// Checks a spec and converts its user labels into `NodeId`s.
    pub fn new(spec: TrussSpec<D>) -> Result<Self, TrussError> {
        // Each node's NodeId is its index in `nodes`.
        let mut label_to_id: HashMap<usize, NodeId> = HashMap::with_capacity(spec.nodes.len());
        let mut nodes = Vec::with_capacity(spec.nodes.len());
        for (index, node) in spec.nodes.into_iter().enumerate() {
            let id = NodeId(index);
            if label_to_id.insert(node.label, id).is_some() {
                return Err(TrussError::DuplicateNodeId {
                    node_id: node.label,
                });
            }
            nodes.push(Node {
                id,
                label: node.label,
                position: node.position,
            });
        }

        let lookup = |label: usize| {
            label_to_id
                .get(&label)
                .copied()
                .ok_or(TrussError::NonExistentNodeId { node_id: label })
        };

        let mut elements = Vec::with_capacity(spec.elements.len());
        for element in spec.elements {
            let node_1_id = lookup(element.node_1)?;
            let node_2_id = lookup(element.node_2)?;
            if node_1_id == node_2_id {
                return Err(TrussError::ElementConnectsToSelf {
                    node_id: element.node_1,
                });
            }
            elements.push(Element {
                node_1_id,
                node_2_id,
                youngs_modulus: element.youngs_modulus,
                area: element.area,
            });
        }

        let loads = spec
            .loads
            .into_iter()
            .map(|load| {
                Ok(Load {
                    node_id: lookup(load.node)?,
                    force: load.force,
                })
            })
            .collect::<Result<Vec<_>, TrussError>>()?;

        let mut supported = HashSet::new();
        let mut boundary_conditions = Vec::with_capacity(spec.boundary_conditions.len());
        for boundary_condition in spec.boundary_conditions {
            let node_id = lookup(boundary_condition.node)?;
            if !supported.insert(node_id) {
                return Err(TrussError::NodeHasMultipleBoundaryConditions {
                    node_id: boundary_condition.node,
                });
            }
            boundary_conditions.push(BoundaryCondition {
                node_id,
                fixed_directions: boundary_condition.fixed_directions,
            });
        }

        // Spacial Hash to find if two nodes are in the same space
        // Cells are node_tolerance wide, so any node within tolerance of another
        // must be in the same cell or one of its 3^D neighbours.
        let node_tolerance = 1e-9;
        let mut grid: HashMap<[i64; D], Vec<usize>> = HashMap::new();
        for (i, node) in nodes.iter().enumerate() {
            let cell: [i64; D] =
                std::array::from_fn(|axis| (node.position[axis] / node_tolerance).floor() as i64);

            // Visit all 3^D neighbouring cells by reading k as a base-3 number,
            // one digit per axis, each digit mapping to an offset of -1, 0 or +1.
            for k in 0..3usize.pow(D as u32) {
                let mut neighbour = cell;
                let mut digits = k;
                for axis_cell in neighbour.iter_mut() {
                    *axis_cell = axis_cell.saturating_add((digits % 3) as i64 - 1);
                    digits /= 3;
                }

                if let Some(candidates) = grid.get(&neighbour) {
                    for &j in candidates {
                        if (node.position - nodes[j].position).norm() < node_tolerance {
                            return Err(TrussError::MultipleNodesInOneLocation {
                                node_ids: vec![nodes[j].label, node.label],
                            });
                        }
                    }
                }
            }

            grid.entry(cell).or_default().push(i);
        }

        Ok(Truss {
            nodes,
            elements,
            loads,
            boundary_conditions,
        })
    }

    pub fn nodes(&self) -> &[Node<D>] {
        &self.nodes
    }

    pub fn elements(&self) -> &[Element] {
        &self.elements
    }

    pub fn loads(&self) -> &[Load<D>] {
        &self.loads
    }

    pub fn boundary_conditions(&self) -> &[BoundaryCondition<D>] {
        &self.boundary_conditions
    }

    pub fn node(&self, node_id: NodeId) -> &Node<D> {
        &self.nodes[node_id.0]
    }

    fn node_index(&self, node_id: NodeId) -> usize {
        node_id.0
    }

    fn calculate_global_load_vector(&self) -> DVector<f64> {
        let number_of_dof = self.nodes.len() * D;
        let mut global_loads_vector = DVector::zeros(number_of_dof);
        for load in self.loads.iter() {
            let node_dof = self.node_index(load.node_id) * D;
            for i in 0..load.force.len() {
                global_loads_vector[node_dof + i] += load.force[i];
            }
        }
        global_loads_vector
    }

    fn calculate_dofs_to_cut(&self) -> Vec<bool> {
        let number_of_dof = self.nodes.len() * D;
        let mut remove_dof = vec![false; number_of_dof];

        for boundary_condition in self.boundary_conditions.iter() {
            let dof = self.node_index(boundary_condition.node_id) * D;
            for i in 0..boundary_condition.fixed_directions.len() {
                if boundary_condition.fixed_directions[i] {
                    remove_dof[dof + i] = true;
                }
            }
        }
        remove_dof
    }

    fn calculate_cut_global_load_vector(&self, global_load_vector: DVector<f64>) -> DVector<f64> {
        let remove_dof = self.calculate_dofs_to_cut();
        let retained_dofs: Vec<usize> = remove_dof
            .iter()
            .enumerate()
            .filter_map(|(index, removed)| (!removed).then_some(index))
            .collect();

        DVector::from_iterator(
            retained_dofs.len(),
            retained_dofs.iter().map(|&index| global_load_vector[index]),
        )
    }

    fn calculate_cut_global_stiffness_matrix(&self) -> CscMatrix<f64> {
        let is_removed = self.calculate_dofs_to_cut();

        let mut map: Vec<Option<usize>> = Vec::new();
        let mut next_index = 0;
        for removed in &is_removed {
            if *removed {
                map.push(None);
            } else {
                map.push(Some(next_index));
                next_index += 1;
            }
        }

        let mut coo = CooMatrix::new(next_index, next_index);

        for element in self.element_views() {
            let global_elemental_stiffness_matrix = element.stiffness_matrix();

            let node_1_index = self.node_index(element.element.node_1_id);
            let node_2_index = self.node_index(element.element.node_2_id);

            let mut dofs = vec![0; D * 2];

            for (i, dof) in dofs.iter_mut().enumerate().take(D) {
                *dof = node_1_index * D + i;
            }

            for i in 0..D {
                dofs[D + i] = node_2_index * D + i;
            }

            for i in 0..D * 2 {
                for j in 0..D * 2 {
                    if map[dofs[i]].is_some() && map[dofs[j]].is_some() {
                        coo.push(
                            map[dofs[i]].unwrap(),
                            map[dofs[j]].unwrap(),
                            global_elemental_stiffness_matrix[(i, j)],
                        )
                    }
                }
            }
        }
        CscMatrix::from(&coo)
    }

    pub(crate) fn element_views(&self) -> impl Iterator<Item = ElementView<'_, D>> {
        self.elements.iter().map(|element| ElementView {
            element,
            node_1: self.node(element.node_1_id),
            node_2: self.node(element.node_2_id),
        })
    }
    fn calculate_displacements(&self, global_load_vector: DVector<f64>) -> DVector<f64> {
        let cut_load_vector = self.calculate_cut_global_load_vector(global_load_vector);

        let chol = CscCholesky::factor(&self.calculate_cut_global_stiffness_matrix())
            .expect("The reduced stiffness matrix is singular");
        let reduced_displacement_solution = chol.solve(&cut_load_vector);

        let mut displacements_used = 0;
        let removed_dofs = self.calculate_dofs_to_cut();
        let num_dofs = removed_dofs.len();
        let mut displacements = DVector::from_element(num_dofs, 0.0);
        for i in 0..num_dofs {
            if removed_dofs[i] {
                continue;
            }
            displacements[i] = reduced_displacement_solution[displacements_used];
            displacements_used += 1;
        }
        displacements
    }

    pub fn solve_truss(&self) -> TrussResult<D> {
        let global_load_vector = self.calculate_global_load_vector();

        let displacements = self.calculate_displacements(global_load_vector);

        let mut element_results: Vec<ElementResult<D>> = vec![];

        for element in self.element_views() {
            let node_1_index = self.node_index(element.element.node_1_id);
            let node_2_index = self.node_index(element.element.node_2_id);
            let mut u1 = SVector::<f64, D>::zeros();
            for i in 0..D {
                u1[i] = displacements[node_1_index * D + i];
            }
            let mut u2 = SVector::<f64, D>::zeros();
            for i in 0..D {
                u2[i] = displacements[node_2_index * D + i];
            }

            let element_result = element.result(&u1, &u2);
            element_results.push(element_result);
        }

        let mut reactions: Vec<Reaction<D>> = vec![];
        for boundary_condition in &self.boundary_conditions {
            let mut force: Force<D> = Force(SVector::<f64, D>::zeros());
            for element_result in &element_results {
                if element_result.node_1_id == boundary_condition.node_id {
                    for i in 0..D {
                        force[i] -=
                            element_result.axial_force * element_result.direction_vector(self)[i]
                    }
                } else if element_result.node_2_id == boundary_condition.node_id {
                    for i in 0..D {
                        force[i] +=
                            element_result.axial_force * element_result.direction_vector(self)[i]
                    }
                }
            }
            let reaction = Reaction {
                node_id: boundary_condition.node_id,
                force,
            };
            reactions.push(reaction);
        }

        let mut nodal_displacements: Vec<NodalDisplacement<D>> = vec![];
        for node in &self.nodes {
            let dof = self.node_index(node.id) * D;
            let mut displacement = Displacement(SVector::<f64, D>::zeros());
            for i in 0..D {
                displacement[i] = displacements[dof + i];
            }
            let nodal_displacement = NodalDisplacement {
                node_id: node.id,
                displacement,
            };
            nodal_displacements.push(nodal_displacement);
        }

        TrussResult {
            displacements: nodal_displacements,
            reactions,
            element_results,
        }
    }
}

/// A handle to a node of a `Truss`, issued by `Truss::new`. It is the node's index
/// in the truss, so it can only be created in this module.
///
/// ```compile_fail
/// let id = fea::model::NodeId(0);
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct NodeId(usize);

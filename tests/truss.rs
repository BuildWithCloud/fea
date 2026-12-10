use std::path::{Path, PathBuf};

use fea::io::{detect_dimension, read_truss, write_truss};
use fea::model::{BoundaryCondition, Element, Force, Load, Node, Position, Truss, TrussError};
use fea::results::TrussResult;
use nalgebra::{SVector, Vector2, vector};

const RELATIVE_TOLERANCE: f64 = 1e-9;
const ABSOLUTE_TOLERANCE: f64 = 1e-12;

fn assert_close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= RELATIVE_TOLERANCE * expected.abs() + ABSOLUTE_TOLERANCE,
        "expected {expected}, got {actual}"
    );
}

fn node(id: usize, x: f64, y: f64) -> Node<2> {
    Node {
        id,
        position: Position(vector![x, y]),
    }
}

fn displacement_of<const D: usize>(result: &TrussResult<D>, node_id: usize) -> SVector<f64, D> {
    result
        .displacements
        .iter()
        .find(|d| d.node_id == node_id)
        .expect("no displacement for node")
        .displacement
        .0
}

fn reaction_of<const D: usize>(result: &TrussResult<D>, node_id: usize) -> SVector<f64, D> {
    result
        .reactions
        .iter()
        .find(|r| r.node_id == node_id)
        .expect("no reaction for node")
        .force
        .0
}

fn example_path() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("truss_json/truss.json")
}

// Test of reading from file
#[test]
fn reads_truss_from_file() {
    let path = example_path();
    assert_eq!(detect_dimension(&path).unwrap(), 2);

    let truss: Truss<2> = read_truss(&path).unwrap();

    let ids: Vec<usize> = truss.nodes().iter().map(|n| n.id).collect();
    assert_eq!(ids, vec![1, 2, 3]);
    assert_eq!(*truss.nodes()[1].position, vector![1.0, 0.0]);

    assert_eq!(truss.elements().len(), 2);
    let element = &truss.elements()[1];
    assert_eq!((element.node_1_id, element.node_2_id), (2, 3));
    assert_close(element.youngs_modulus, 200e9);
    assert_close(element.area, 0.001963);

    assert_eq!(truss.loads().len(), 1);
    assert_eq!(truss.loads()[0].node_id, 2);
    assert_eq!(*truss.loads()[0].force, vector![0.0, -100.0]);

    assert_eq!(truss.boundary_conditions().len(), 2);
    assert_eq!(truss.boundary_conditions()[1].node_id, 3);
    assert_eq!(
        truss.boundary_conditions()[1].fixed_directions,
        vector![true, true]
    );
}

#[test]
fn reading_with_wrong_dimension_fails() {
    assert!(read_truss::<3>(&example_path()).is_err());
}

// Test of writing to file
#[test]
fn written_truss_reads_back_identically() {
    let original: Truss<2> = read_truss(&example_path()).unwrap();
    let out_path = Path::new(env!("CARGO_TARGET_TMPDIR")).join("written_truss.json");

    write_truss(&original, &out_path).unwrap();
    let reread: Truss<2> = read_truss(&out_path).unwrap();

    assert_eq!(original.nodes().len(), reread.nodes().len());
    for (a, b) in original.nodes().iter().zip(reread.nodes()) {
        assert_eq!(a.id, b.id);
        assert_eq!(*a.position, *b.position);
    }

    assert_eq!(original.elements().len(), reread.elements().len());
    for (a, b) in original.elements().iter().zip(reread.elements()) {
        assert_eq!((a.node_1_id, a.node_2_id), (b.node_1_id, b.node_2_id));
        assert_eq!(a.youngs_modulus, b.youngs_modulus);
        assert_eq!(a.area, b.area);
    }

    assert_eq!(original.loads().len(), reread.loads().len());
    for (a, b) in original.loads().iter().zip(reread.loads()) {
        assert_eq!(a.node_id, b.node_id);
        assert_eq!(*a.force, *b.force);
    }

    assert_eq!(
        original.boundary_conditions().len(),
        reread.boundary_conditions().len()
    );
    for (a, b) in original
        .boundary_conditions()
        .iter()
        .zip(reread.boundary_conditions())
    {
        assert_eq!(a.node_id, b.node_id);
        assert_eq!(a.fixed_directions, b.fixed_directions);
    }
}

// Test of single element truss (one end fixed in x and y, one end fixed in x, force in y)
//
// The element lies along y so the free y direction at node 2 is resisted axially:
// N = F, u = F L / (E A), reaction at node 1 = -F.
#[test]
fn single_element_axial_load() {
    let length = 2.0;
    let youngs_modulus = 200e9;
    let area = 0.01;
    let force = 1000.0;

    let truss = Truss::new(
        vec![node(1, 0.0, 0.0), node(2, 0.0, length)],
        vec![Element {
            node_1_id: 1,
            node_2_id: 2,
            youngs_modulus,
            area,
        }],
        vec![Load {
            node_id: 2,
            force: Force(vector![0.0, force]),
        }],
        vec![
            BoundaryCondition {
                node_id: 1,
                fixed_directions: vector![true, true],
            },
            BoundaryCondition {
                node_id: 2,
                fixed_directions: vector![true, false],
            },
        ],
    )
    .unwrap();

    let result = truss.solve_truss();

    let expected_extension = force * length / (youngs_modulus * area);
    let u1 = displacement_of(&result, 1);
    let u2 = displacement_of(&result, 2);
    assert_close(u1.x, 0.0);
    assert_close(u1.y, 0.0);
    assert_close(u2.x, 0.0);
    assert_close(u2.y, expected_extension);

    let element = &result.element_results[0];
    assert_close(element.axial_force, force);
    assert_close(element.stress, force / area);
    assert_close(element.strain, force / (youngs_modulus * area));

    let r1 = reaction_of(&result, 1);
    assert_close(r1.x, 0.0);
    assert_close(r1.y, -force);
    let r2 = reaction_of(&result, 2);
    assert_close(r2.x, 0.0);
}

// Test of 2 element triangle truss
//
// Nodes 1 (0,0) and 3 (0,1) pinned, node 2 (1,0) loaded with (0, -P).
// Equilibrium at node 2 gives N_12 = -P (compression), N_23 = +P*sqrt(2) (tension).
// Element extensions then give u2x = -P/EA, u2y = -(1 + 2*sqrt(2)) P/EA.
#[test]
fn two_element_triangle() {
    let truss: Truss<2> = read_truss(&example_path()).unwrap();
    let result = truss.solve_truss();

    let p = 100.0;
    let youngs_modulus = 200e9;
    let area = 0.001963;
    let ea = youngs_modulus * area;
    let sqrt2 = 2f64.sqrt();

    let n_12 = &result.element_results[0];
    let n_23 = &result.element_results[1];
    assert_close(n_12.axial_force, -p);
    assert_close(n_23.axial_force, p * sqrt2);
    assert_close(n_12.stress, -p / area);
    assert_close(n_23.stress, p * sqrt2 / area);

    let u2 = displacement_of(&result, 2);
    assert_close(u2.x, -p / ea);
    assert_close(u2.y, -(1.0 + 2.0 * sqrt2) * p / ea);
    for fixed in [1, 3] {
        let u = displacement_of(&result, fixed);
        assert_close(u.x, 0.0);
        assert_close(u.y, 0.0);
    }

    let r1 = reaction_of(&result, 1);
    let r3 = reaction_of(&result, 3);
    assert_close(r1.x, p);
    assert_close(r1.y, 0.0);
    assert_close(r3.x, -p);
    assert_close(r3.y, p);

    // Reactions balance the applied load.
    let total: Vector2<f64> = r1 + r3 + *truss.loads()[0].force;
    assert_close(total.x, 0.0);
    assert_close(total.y, 0.0);
}

// Tests of Truss::new validation

fn bar(node_1_id: usize, node_2_id: usize) -> Element {
    Element {
        node_1_id,
        node_2_id,
        youngs_modulus: 200e9,
        area: 0.01,
    }
}

fn pin(node_id: usize) -> BoundaryCondition<2> {
    BoundaryCondition {
        node_id,
        fixed_directions: vector![true, true],
    }
}

#[test]
fn rejects_duplicate_node_id() {
    let result = Truss::new(
        vec![node(1, 0.0, 0.0), node(1, 1.0, 0.0)],
        vec![],
        vec![],
        vec![],
    );
    assert!(matches!(
        result,
        Err(TrussError::DuplicateNodeId { node_id: 1 })
    ));
}

#[test]
fn rejects_element_with_missing_first_node() {
    let result = Truss::new(
        vec![node(1, 0.0, 0.0), node(2, 1.0, 0.0)],
        vec![bar(7, 2)],
        vec![],
        vec![],
    );
    assert!(matches!(
        result,
        Err(TrussError::NonExistentNodeId { node_id: 7 })
    ));
}

#[test]
fn rejects_element_with_missing_second_node() {
    let result = Truss::new(
        vec![node(1, 0.0, 0.0), node(2, 1.0, 0.0)],
        vec![bar(1, 7)],
        vec![],
        vec![],
    );
    assert!(matches!(
        result,
        Err(TrussError::NonExistentNodeId { node_id: 7 })
    ));
}

#[test]
fn rejects_element_connected_to_itself() {
    let result = Truss::new(
        vec![node(1, 0.0, 0.0), node(2, 1.0, 0.0)],
        vec![bar(2, 2)],
        vec![],
        vec![],
    );
    assert!(matches!(
        result,
        Err(TrussError::ElementConnectsToSelf { node_id: 2 })
    ));
}

#[test]
fn rejects_multiple_boundary_conditions_on_one_node() {
    let result = Truss::new(
        vec![node(1, 0.0, 0.0), node(2, 1.0, 0.0)],
        vec![bar(1, 2)],
        vec![],
        vec![pin(1), pin(1)],
    );
    assert!(matches!(
        result,
        Err(TrussError::NodeHasMultipleBoundaryConditions { node_id: 1 })
    ));
}

#[test]
fn rejects_nodes_in_same_location() {
    let result = Truss::new(
        vec![node(1, 3.0, 4.0), node(2, 0.0, 0.0), node(3, 3.0, 4.0)],
        vec![],
        vec![],
        vec![],
    );
    match result {
        Err(TrussError::MultipleNodesInOneLocation { mut node_ids }) => {
            node_ids.sort();
            assert_eq!(node_ids, vec![1, 3]);
        }
        _ => panic!("expected MultipleNodesInOneLocation"),
    }
}

// The two nodes are within tolerance but fall in neighbouring hash cells,
// so this only passes if the neighbour search works (including across zero).
#[test]
fn rejects_nearly_coincident_nodes_in_neighbouring_cells() {
    let result = Truss::new(
        vec![node(1, 0.0, 0.0), node(2, -5e-10, -5e-10)],
        vec![],
        vec![],
        vec![],
    );
    assert!(matches!(
        result,
        Err(TrussError::MultipleNodesInOneLocation { .. })
    ));
}

#[test]
fn accepts_close_but_distinct_nodes() {
    let result = Truss::new(
        vec![node(1, 0.0, 0.0), node(2, 1e-6, 0.0)],
        vec![bar(1, 2)],
        vec![],
        vec![],
    );
    assert!(result.is_ok());
}

// Tests of file parsing edge cases

fn write_json(name: &str, text: &str) -> PathBuf {
    let path = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::write(&path, text).unwrap();
    path
}

#[test]
fn empty_force_and_fixed_directions_default_to_zero_and_free() {
    let path = write_json(
        "empty_lists.json",
        r#"{
            "nodes": [
                {"id": 1, "position": [0.0, 0.0]},
                {"id": 2, "position": [1.0, 0.0]}
            ],
            "elements": [{"node_1": 1, "node_2": 2, "youngs_modulus": 1.0, "area": 1.0}],
            "loads": [{"node": 2}],
            "boundary_conditions": [{"node": 2, "fixed_directions": []}]
        }"#,
    );
    let truss: Truss<2> = read_truss(&path).unwrap();
    assert_eq!(*truss.loads()[0].force, vector![0.0, 0.0]);
    assert_eq!(
        truss.boundary_conditions()[0].fixed_directions,
        vector![false, false]
    );
}

#[test]
fn missing_loads_and_boundary_conditions_default_to_empty() {
    let path = write_json(
        "no_loads_or_bcs.json",
        r#"{
            "nodes": [
                {"id": 1, "position": [0.0, 0.0]},
                {"id": 2, "position": [1.0, 0.0]}
            ],
            "elements": [{"node_1": 1, "node_2": 2, "youngs_modulus": 1.0, "area": 1.0}]
        }"#,
    );
    let truss: Truss<2> = read_truss(&path).unwrap();
    assert!(truss.loads().is_empty());
    assert!(truss.boundary_conditions().is_empty());
}

#[test]
fn rejects_force_with_wrong_length() {
    let path = write_json(
        "bad_force.json",
        r#"{
            "nodes": [{"id": 1, "position": [0.0, 0.0]}],
            "elements": [],
            "loads": [{"node": 1, "force": [1.0, 2.0, 3.0]}]
        }"#,
    );
    assert!(read_truss::<2>(&path).is_err());
}

#[test]
fn rejects_fixed_directions_with_wrong_length() {
    let path = write_json(
        "bad_fixed_directions.json",
        r#"{
            "nodes": [{"id": 1, "position": [0.0, 0.0]}],
            "elements": [],
            "boundary_conditions": [{"node": 1, "fixed_directions": [true]}]
        }"#,
    );
    assert!(read_truss::<2>(&path).is_err());
}

#[test]
fn rejects_node_with_wrong_number_of_coordinates() {
    let path = write_json(
        "bad_position.json",
        r#"{
            "nodes": [
                {"id": 1, "position": [0.0, 0.0]},
                {"id": 2, "position": [1.0, 0.0, 0.0]}
            ],
            "elements": []
        }"#,
    );
    assert!(read_truss::<2>(&path).is_err());
}

#[test]
fn rejects_unknown_fields() {
    let path = write_json(
        "unknown_field.json",
        r#"{
            "nodes": [{"id": 1, "position": [0.0, 0.0], "colour": "red"}],
            "elements": []
        }"#,
    );
    assert!(read_truss::<2>(&path).is_err());
}

#[test]
fn rejects_invalid_truss_in_file() {
    let path = write_json(
        "invalid_truss.json",
        r#"{
            "nodes": [
                {"id": 1, "position": [0.0, 0.0]},
                {"id": 1, "position": [1.0, 0.0]}
            ],
            "elements": []
        }"#,
    );
    assert!(read_truss::<2>(&path).is_err());
}

// Test of an under-constrained truss
//
// Node 2 is free to rotate about the pin at node 1, so the stiffness matrix is singular.
// TODO: change to expect an error once solve_truss returns a Result.
#[test]
#[should_panic(expected = "singular")]
fn under_constrained_truss_panics() {
    let truss = Truss::new(
        vec![node(1, 0.0, 0.0), node(2, 1.0, 0.0)],
        vec![bar(1, 2)],
        vec![Load {
            node_id: 2,
            force: Force(vector![0.0, -100.0]),
        }],
        vec![pin(1)],
    )
    .unwrap();
    truss.solve_truss();
}

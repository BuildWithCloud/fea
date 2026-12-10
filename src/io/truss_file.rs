use serde::{Deserialize, Serialize};

use nalgebra::{SVector, Scalar};
use std::error::Error;
use std::fs;
use std::path::Path;

use crate::model::{
    BoundaryConditionSpec, ElementSpec, Force, LoadSpec, NodeSpec, Position, Truss, TrussSpec,
};

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct NodeFile {
    id: usize,
    position: Vec<f64>,
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct ElementFile {
    node_1: usize,
    node_2: usize,
    youngs_modulus: f64,
    area: f64,
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct LoadFile {
    node: usize,
    #[serde(default)]
    force: Vec<f64>,
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct BoundaryConditionFile {
    node: usize,
    #[serde(default)]
    fixed_directions: Vec<bool>,
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct TrussFile {
    nodes: Vec<NodeFile>,
    elements: Vec<ElementFile>,
    #[serde(default)]
    loads: Vec<LoadFile>,
    #[serde(default)]
    boundary_conditions: Vec<BoundaryConditionFile>,
}

/// Works out the dimension (number of coordinates per node) of a truss file.
pub fn detect_dimension(path: &Path) -> Result<usize, Box<dyn Error>> {
    let value: serde_json::Value = serde_json::from_str(&fs::read_to_string(path)?)?;
    let dimension = value["nodes"][0]["position"]
        .as_array()
        .ok_or("could not find nodes[0].position to detect the dimension")?
        .len();
    Ok(dimension)
}

pub fn read_truss<const D: usize>(path: &Path) -> Result<Truss<D>, Box<dyn Error>> {
    truss_from_json(&fs::read_to_string(path)?)
}

#[allow(dead_code)]
pub fn write_truss<const D: usize>(truss: &Truss<D>, path: &Path) -> Result<(), Box<dyn Error>> {
    fs::write(path, truss_to_json(truss)?)?;
    Ok(())
}

fn truss_from_json<const D: usize>(text: &str) -> Result<Truss<D>, Box<dyn Error>> {
    let file: TrussFile = serde_json::from_str(text)?;
    file.into_truss()
}

fn truss_to_json<const D: usize>(truss: &Truss<D>) -> Result<String, Box<dyn Error>> {
    Ok(serde_json::to_string_pretty(&TrussFile::from_truss(truss))?)
}

/// Converts a JSON list into a fixed-size vector. An empty list means "all default" (zero force / not fixed).
fn to_svector<T: Scalar + Default, const D: usize>(
    values: &[T],
    what: &str,
    node: usize,
) -> Result<SVector<T, D>, Box<dyn Error>> {
    match values.len() {
        0 => Ok(SVector::from_element(T::default())),
        n if n == D => Ok(SVector::from_column_slice(values)),
        n => Err(format!("{what} for node {node} has {n} entries, expected {D}").into()),
    }
}

impl TrussFile {
    fn from_truss<const D: usize>(truss: &Truss<D>) -> TrussFile {
        TrussFile {
            nodes: truss
                .nodes()
                .iter()
                .map(|n| NodeFile {
                    id: n.label,
                    position: n.position.iter().copied().collect(),
                })
                .collect(),
            elements: truss
                .elements()
                .iter()
                .map(|e| ElementFile {
                    node_1: truss.node(e.node_1_id).label,
                    node_2: truss.node(e.node_2_id).label,
                    youngs_modulus: e.youngs_modulus,
                    area: e.area,
                })
                .collect(),
            loads: truss
                .loads()
                .iter()
                .map(|l| LoadFile {
                    node: truss.node(l.node_id).label,
                    force: l.force.iter().copied().collect(),
                })
                .collect(),
            boundary_conditions: truss
                .boundary_conditions()
                .iter()
                .map(|b| BoundaryConditionFile {
                    node: truss.node(b.node_id).label,
                    fixed_directions: b.fixed_directions.iter().copied().collect(),
                })
                .collect(),
        }
    }

    fn into_truss<const D: usize>(self) -> Result<Truss<D>, Box<dyn Error>> {
        let nodes = self
            .nodes
            .into_iter()
            .map(|n| {
                if n.position.len() != D {
                    return Err(format!(
                        "node {} has {} coordinates, expected {D}",
                        n.id,
                        n.position.len()
                    )
                    .into());
                }
                Ok(NodeSpec {
                    label: n.id,
                    position: Position(SVector::from_column_slice(&n.position)),
                })
            })
            .collect::<Result<Vec<NodeSpec<D>>, Box<dyn Error>>>()?;

        let elements: Vec<ElementSpec> = self
            .elements
            .into_iter()
            .map(|e| ElementSpec {
                node_1: e.node_1,
                node_2: e.node_2,
                youngs_modulus: e.youngs_modulus,
                area: e.area,
            })
            .collect();

        let loads = self
            .loads
            .into_iter()
            .map(|l| {
                Ok(LoadSpec {
                    node: l.node,
                    force: Force(to_svector(&l.force, "force", l.node)?),
                })
            })
            .collect::<Result<Vec<LoadSpec<D>>, Box<dyn Error>>>()?;

        let boundary_conditions = self
            .boundary_conditions
            .into_iter()
            .map(|b| {
                Ok(BoundaryConditionSpec {
                    node: b.node,
                    fixed_directions: to_svector(&b.fixed_directions, "fixed_directions", b.node)?,
                })
            })
            .collect::<Result<Vec<BoundaryConditionSpec<D>>, Box<dyn Error>>>()?;

        // TrussError doesn't implement std::error::Error, so convert it to a message.
        Truss::new(TrussSpec {
            nodes,
            elements,
            loads,
            boundary_conditions,
        })
        .map_err(|e| format!("invalid truss: {e:?}").into())
    }
}

use re_sdk::{RecordingStream, RecordingStreamBuilder};
use ::rerun::{LineStrip3D, LineStrips3D, Vec3D};

use crate::{model::{position::Position, truss::Truss}, results::truss_result::TrussResult};

pub enum Deformed {
    Undeformed,
    Deformed { deformation_scale: f64 },
}

pub struct ReRun{
    recording_stream: RecordingStream,
}

impl ReRun{
    pub fn new() -> Self {
        let recording_stream = RecordingStreamBuilder::new("fea_viewer").spawn().unwrap();
        ReRun { recording_stream }
    }

    pub fn add_3d(&self, truss: &Truss<3>, result: &TrussResult<3>, deformed: Deformed){
        let mut line_strips  = Vec::new();
        let all_positions = self.get_positions(truss, result, deformed);

        for position in all_positions{
            line_strips.push( LineStrip3D(
                position.iter()
                .map(|&position| -> Vec3D{
                    let array: [f32; 3] = [position.x as f32, position.y as f32, position.z as f32];
                    array.into()
                } )
                .collect()
            ));
            
        }

        let line_strips_3d = LineStrips3D::new(line_strips);

        self.recording_stream.log("/truss", &line_strips_3d).unwrap();
    }


    fn get_positions(&self, truss: &Truss<3>, result: &TrussResult<3>, deformed: Deformed) -> Vec<[Position<3>; 2]>{
        let mut positions: Vec<[Position<3>; 2]> = Vec::new();
        for element_view in truss.element_views(){
            let mut node_1_position = element_view.node_1.position;
            let mut node_2_position = element_view.node_2.position;

            match deformed{
                Deformed::Undeformed => {
                }
                
                Deformed::Deformed { deformation_scale } => {
                    for node_displacement in &result.displacements{
                    if node_displacement.node_id == element_view.node_1.id{
                        node_1_position += node_displacement.displacement * deformation_scale;
                    }
                    if node_displacement.node_id == element_view.node_2.id{
                        node_2_position += node_displacement.displacement * deformation_scale;
                    }
                }
                }
            }
            positions.push([node_1_position, node_2_position]);
        } 
        positions 
    }
}




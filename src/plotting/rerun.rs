use re_sdk::{RecordingStream, RecordingStreamBuilder};
use ::rerun::{LineStrip3D, LineStrips3D, Vec3D};

use crate::{model::truss::Truss};


pub struct ReRun{
    recording_stream: RecordingStream,
}

impl ReRun{
    pub fn new() -> Self {
        let recording_stream = RecordingStreamBuilder::new("fea_viewer").spawn().unwrap();
        ReRun { recording_stream }
    }

    pub fn add_3d_undeformed(&self, truss: Truss<3>){
        let mut line_strips  = Vec::new();
        for element_view in truss.element_views(){
            let positions: Vec<Vec3D> = ([*element_view.node_1.position, *element_view.node_2.position])
            .iter()
            .map(|&position| -> Vec3D{
                let array: [f32; 3] = [position.x as f32, position.y as f32, position.z as f32];
                array.into()
            } )
            .collect();


            let line_strip = LineStrip3D(positions);
            line_strips.push(line_strip)
        }

        let line_strips_3d = LineStrips3D::new(line_strips);

        self.recording_stream.log("truss/undeformed", &line_strips_3d).unwrap();
    }
}




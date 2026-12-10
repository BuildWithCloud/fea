use ::rerun::{LineStrip3D, LineStrips3D, Vec3D};
use nalgebra::SVector;
use re_sdk::{RecordingStream, RecordingStreamBuilder};
use rerun::{Arrows3D, Color};

use crate::{
    model::{Position, Truss},
    results::TrussResult,
};

pub enum Deformed {
    Undeformed,
    Deformed { deformation_scale: f64 },
}

pub struct ReRun {
    recording_stream: RecordingStream,
}

impl ReRun {
    pub fn new() -> Self {
        let recording_stream = RecordingStreamBuilder::new("fea_viewer").spawn().unwrap();
        ReRun { recording_stream }
    }

    pub fn add<const D: usize>(
        &self,
        truss: &Truss<D>,
        result: &TrussResult<D>,
        deformed: &Deformed,
    ) {
        self.add_elements(truss, result, deformed);
        self.add_loads(truss, result, deformed, 0.01);
    }

    fn add_elements<const D: usize>(
        &self,
        truss: &Truss<D>,
        result: &TrussResult<D>,
        deformed: &Deformed,
    ) {
        let mut line_strips = Vec::new();
        let all_positions = self.get_positions(truss, result, deformed);
        let all_colours = self.get_element_colours(result);

        for position in all_positions {
            let line_strip_3d = LineStrip3D(
                position
                    .iter()
                    .map(|position| svector3_to_vec3(position.0))
                    .collect(),
            );

            line_strips.push(line_strip_3d);
        }

        // Note that this relies on the order being the same in truss.elements and result.element_results
        let line_strips_3d = LineStrips3D::new(line_strips).with_colors(all_colours);

        match deformed {
            Deformed::Undeformed => {
                self.recording_stream
                    .log("/truss/Undeformed/Elements", &line_strips_3d)
                    .unwrap();
            }
            Deformed::Deformed { deformation_scale } => {
                self.recording_stream
                    .log(
                        format!("/truss/DeformedScale:{deformation_scale}/Elements"),
                        &line_strips_3d,
                    )
                    .unwrap();
            }
        }
    }

    fn get_positions<const D: usize>(
        &self,
        truss: &Truss<D>,
        result: &TrussResult<D>,
        deformed: &Deformed,
    ) -> Vec<[Position<3>; 2]> {
        let mut positions: Vec<[Position<3>; 2]> = Vec::new();
        for element_view in truss.element_views() {
            let mut node_1_position = element_view.node_1.position;
            let mut node_2_position = element_view.node_2.position;

            match deformed {
                Deformed::Undeformed => {}

                Deformed::Deformed { deformation_scale } => {
                    for node_displacement in &result.displacements {
                        if node_displacement.node_id == element_view.node_1.id {
                            node_1_position += node_displacement.displacement * *deformation_scale;
                        }
                        if node_displacement.node_id == element_view.node_2.id {
                            node_2_position += node_displacement.displacement * *deformation_scale;
                        }
                    }
                }
            }
            positions.push([
                Position(to_3d(node_1_position.0)),
                Position(to_3d(node_2_position.0)),
            ]);
        }
        positions
    }

    fn get_element_colours<const D: usize>(&self, result: &TrussResult<D>) -> Vec<Color> {
        let max_stress = result
            .element_results
            .iter()
            .map(|e| e.stress)
            .fold(f64::NEG_INFINITY, f64::max);
        let min_stress = result
            .element_results
            .iter()
            .map(|e| e.stress)
            .fold(f64::INFINITY, f64::min);
        let stress_range = max_stress - min_stress;

        result
            .element_results
            .iter()
            .map(|element_result| {
                // Guard against divide-by-zero when all stresses are equal.
                let t = if stress_range.abs() < f64::EPSILON {
                    0.0
                } else {
                    ((element_result.stress - min_stress) / stress_range).clamp(0.0, 1.0)
                };
                // Hue 120° = green (min stress), 0° = red (max stress), same as plot.rs.
                let (r, g, b) = hsl_to_rgb(120.0 * (1.0 - t), 1.0, 0.45);
                Color::from_rgb(r, g, b)
            })
            .collect()
    }

    fn add_loads<const D: usize>(
        &self,
        truss: &Truss<D>,
        result: &TrussResult<D>,
        deformed: &Deformed,
        length_scale: f64,
    ) {
        let vectors: Vec<Vec3D> = truss
            .loads()
            .iter()
            .map(|l| svector3_to_vec3(l.force.0 * length_scale))
            .collect();

        let mut origins: Vec<Vec3D> = Vec::new();
        for load in truss.loads().iter() {
            let mut position = truss.node(load.node_id).position;
            match deformed {
                Deformed::Undeformed => {}
                Deformed::Deformed { deformation_scale } => {
                    for node_result in &result.displacements {
                        if node_result.node_id == load.node_id {
                            position += node_result.displacement * *deformation_scale;
                        }
                    }
                }
            }

            origins.push(svector3_to_vec3(position.0));
        }

        let arrows = Arrows3D::from_vectors(vectors).with_origins(origins);

        match deformed {
            Deformed::Undeformed => {
                self.recording_stream
                    .log("/truss/Undeformed/Loads", &arrows)
                    .unwrap();
            }
            Deformed::Deformed { deformation_scale } => {
                self.recording_stream
                    .log(
                        format!("/truss/DeformedScale:{deformation_scale}/Loads"),
                        &arrows,
                    )
                    .unwrap();
            }
        }
    }
}

impl Default for ReRun {
    fn default() -> Self {
        Self::new()
    }
}

fn svector3_to_vec3<const D: usize>(svector: SVector<f64, D>) -> Vec3D {
    let vector = to_3d(svector);
    Vec3D([vector[0] as f32, vector[1] as f32, vector[2] as f32])
}

/// Convert HSL (hue in degrees, saturation and lightness in [0, 1]) to 8-bit RGB.
fn hsl_to_rgb(hue: f64, saturation: f64, lightness: f64) -> (u8, u8, u8) {
    let chroma = (1.0 - (2.0 * lightness - 1.0).abs()) * saturation;
    let h = hue.rem_euclid(360.0) / 60.0;
    let x = chroma * (1.0 - (h % 2.0 - 1.0).abs());
    let (r, g, b) = match h as u32 {
        0 => (chroma, x, 0.0),
        1 => (x, chroma, 0.0),
        2 => (0.0, chroma, x),
        3 => (0.0, x, chroma),
        4 => (x, 0.0, chroma),
        _ => (chroma, 0.0, x),
    };
    let m = lightness - chroma / 2.0;
    let to_u8 = |v: f64| ((v + m) * 255.0).round() as u8;
    (to_u8(r), to_u8(g), to_u8(b))
}

/// Embeds a D-dimensional position in 3D. For a 2D truss (D == 2) the z value is 0.
fn to_3d<const D: usize>(vector: SVector<f64, D>) -> SVector<f64, 3> {
    let mut v = SVector::<f64, 3>::zeros();
    for i in 0..D.min(3) {
        v[i] = vector[i];
    }
    v
}

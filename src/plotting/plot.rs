use nalgebra::SVector;
use plotters::coord::Shift;
use plotters::prelude::*;
use std::ops::Range;

use crate::{
    model::{NodeId, Truss},
    results::TrussResult,
};

type PlotResult = Result<(), Box<dyn std::error::Error>>;
type Root<'a> = DrawingArea<BitMapBackend<'a>, Shift>;

const PIXEL_WIDTH: u32 = 1280;
const PIXEL_HEIGHT: u32 = 720;

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

pub fn undeformed_truss(truss: &Truss<2>, path: &str) -> PlotResult {
    draw_2d(&Scene::undeformed(truss), "Undeformed", true, None, path)
}

pub fn deformed_truss(
    truss: &Truss<2>,
    truss_result: &TrussResult<2>,
    deformation_scale: f64,
    path: &str,
) -> PlotResult {
    let scene = Scene::deformed(truss, truss_result, deformation_scale);
    draw_2d(&scene, "Deformed", false, Some(deformation_scale), path)
}

/// `view` is the camera angle for the 3D projection.
pub fn undeformed_truss_3d(truss: &Truss<3>, view: View, path: &str) -> PlotResult {
    draw_3d(&Scene::undeformed(truss), "Undeformed", view, None, path)
}

pub fn deformed_truss_3d(
    truss: &Truss<3>,
    truss_result: &TrussResult<3>,
    deformation_scale: f64,
    view: View,
    path: &str,
) -> PlotResult {
    let scene = Scene::deformed(truss, truss_result, deformation_scale);
    draw_3d(&scene, "Deformed", view, Some(deformation_scale), path)
}

/// Camera angle for 3D plots, in radians.
#[derive(Debug, Clone, Copy)]
pub struct View {
    pub yaw: f64,
    pub pitch: f64,
}

// ---------------------------------------------------------------------------
// Shared: everything that is the same for 2D / 3D and deformed / undeformed
// ---------------------------------------------------------------------------

struct Segment<const D: usize> {
    start: SVector<f64, D>,
    end: SVector<f64, D>,
    colour: RGBAColor,
}

/// Dimension-independent description of what to draw: element segments (already
/// coloured and, for deformed plots, already displaced) plus the node positions.
struct Scene<const D: usize> {
    segments: Vec<Segment<D>>,
    supports: Vec<SVector<f64, D>>,
    free_nodes: Vec<SVector<f64, D>>,
}

impl<const D: usize> Scene<D> {
    fn undeformed(truss: &Truss<D>) -> Self {
        Self::build(truss, None)
    }

    fn deformed(truss: &Truss<D>, result: &TrussResult<D>, scale: f64) -> Self {
        Self::build(truss, Some((result, scale)))
    }

    fn build(truss: &Truss<D>, deformation: Option<(&TrussResult<D>, f64)>) -> Self {
        // Original position, plus scaled displacement when plotting a result.
        let position = |node_id: NodeId| -> SVector<f64, D> {
            let original = truss.node(node_id).position.0;
            match deformation {
                Some((result, scale)) => result
                    .displacements
                    .iter()
                    .find(|d| d.node_id == node_id)
                    .map_or(original, |d| original + d.displacement.0 * scale),
                None => original,
            }
        };

        let segments = match deformation {
            None => truss
                .elements()
                .iter()
                .map(|e| Segment {
                    start: position(e.node_1_id),
                    end: position(e.node_2_id),
                    colour: RED.to_rgba(),
                })
                .collect(),
            Some((result, _)) => {
                let (min_stress, max_stress) = result
                    .element_results
                    .iter()
                    .map(|e| e.stress)
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), s| {
                        (lo.min(s), hi.max(s))
                    });
                result
                    .element_results
                    .iter()
                    .map(|e| Segment {
                        start: position(e.node_1_id),
                        end: position(e.node_2_id),
                        colour: stress_colour(e.stress, min_stress, max_stress).to_rgba(),
                    })
                    .collect()
            }
        };

        let is_supported = |id: NodeId| {
            truss
                .boundary_conditions()
                .iter()
                .any(|bc| bc.node_id == id)
        };
        let (supported, free): (Vec<_>, Vec<_>) =
            truss.nodes().iter().partition(|n| is_supported(n.id));

        Scene {
            segments,
            supports: supported.iter().map(|n| position(n.id)).collect(),
            free_nodes: free.iter().map(|n| position(n.id)).collect(),
        }
    }

    /// Component-wise (min, max) over every node.
    fn bounds(&self) -> (SVector<f64, D>, SVector<f64, D>) {
        self.supports.iter().chain(&self.free_nodes).fold(
            (
                SVector::<f64, D>::repeat(f64::INFINITY),
                SVector::<f64, D>::repeat(f64::NEG_INFINITY),
            ),
            |(lo, hi), p| (lo.inf(p), hi.sup(p)),
        )
    }
}

/// White 1280x720 canvas with a small margin.
fn new_root(path: &str) -> Result<Root<'_>, Box<dyn std::error::Error>> {
    let root = BitMapBackend::new(path, (PIXEL_WIDTH, PIXEL_HEIGHT)).into_drawing_area();
    root.fill(&WHITE)?;
    Ok(root.margin(10, 10, 10, 10))
}

/// Scale note: a small text box in the top-right corner, drawn in pixel
/// coordinates on the root area so it isn't tied to any data series.
fn draw_scale_note(root: &Root, deformation_scale: f64) -> PlotResult {
    let (w, _) = root.dim_in_pixel();
    let (box_w, box_h) = (230i32, 30i32);
    let (x0, y0) = (w as i32 - box_w - 10, 10);
    root.draw(&Rectangle::new(
        [(x0, y0), (x0 + box_w, y0 + box_h)],
        ShapeStyle::from(&WHITE.mix(0.8)).filled(),
    ))?;
    root.draw(&Rectangle::new(
        [(x0, y0), (x0 + box_w, y0 + box_h)],
        BLACK.stroke_width(1),
    ))?;
    root.draw(&Text::new(
        format!("Deformation scale: x{:e}", deformation_scale),
        (x0 + 8, y0 + 6),
        ("sans-serif", 18).into_font(),
    ))?;
    Ok(())
}

/// Map `value` in [min, max] to a colour from green (min) to red (max) by sweeping hue.
fn stress_colour(value: f64, min: f64, max: f64) -> HSLColor {
    let range = max - min;
    // Guard against divide-by-zero when all stresses are equal.
    let t = if range.abs() < f64::EPSILON {
        0.0
    } else {
        ((value - min) / range).clamp(0.0, 1.0)
    };
    // Hue 1/3 = green, 0 = red.
    HSLColor(1.0 / 3.0 * (1.0 - t), 1.0, 0.45)
}

// ---------------------------------------------------------------------------
// 2D drawing
// ---------------------------------------------------------------------------

fn draw_2d(
    scene: &Scene<2>,
    caption: &str,
    label_nodes: bool,
    deformation_scale: Option<f64>,
    path: &str,
) -> PlotResult {
    let (min, max) = scene.bounds();
    let root = new_root(path)?;

    let plot_px = plot_area_px(&root, caption)?;
    let (x_range, y_range) = equal_scale_ranges(min.x, max.x, min.y, max.y, plot_px);

    let mut chart = ChartBuilder::on(&root)
        .caption(caption, ("sans-serif", 40).into_font())
        .x_label_area_size(20)
        .y_label_area_size(40)
        .build_cartesian_2d(x_range, y_range)?;

    chart
        .configure_mesh()
        .x_labels(5)
        .y_labels(5)
        .y_label_formatter(&|x| format!("{:.3}", x))
        .draw()?;

    // One LineSeries per element, so each line can get its own colour.
    for s in &scene.segments {
        chart.draw_series(LineSeries::new(
            vec![(s.start.x, s.start.y), (s.end.x, s.end.y)],
            s.colour.stroke_width(3),
        ))?;
    }

    // Supports in black, free nodes in blue.
    for (nodes, colour) in [(&scene.supports, BLACK), (&scene.free_nodes, BLUE)] {
        chart.draw_series(PointSeries::of_element(
            nodes.iter().map(|p| (p.x, p.y)),
            5,
            colour,
            &|c, size, style| {
                let label = if label_nodes {
                    format!("{:?}", c)
                } else {
                    String::new()
                };
                EmptyElement::at(c)
                    + Circle::new((0, 0), size, style.filled())
                    + Text::new(label, (10, 0), ("sans-serif", 14).into_font())
            },
        ))?;
    }

    if let Some(scale) = deformation_scale {
        draw_scale_note(&root, scale)?;
    }
    root.present()?;
    Ok(())
}

/// Pixel size of the plotting area a chart with this layout will get (same
/// caption / label sizes as the real charts), found by building a throwaway chart.
fn plot_area_px(root: &Root, caption: &str) -> Result<(u32, u32), Box<dyn std::error::Error>> {
    let chart = ChartBuilder::on(root)
        .caption(caption, ("sans-serif", 40).into_font())
        .x_label_area_size(20)
        .y_label_area_size(40)
        .build_cartesian_2d(0.0..1.0, 0.0..1.0)?;
    Ok(chart.plotting_area().dim_in_pixel())
}

/// Axis ranges around the given bounds (with 10% padding) such that one data
/// unit spans the same number of pixels in x and y.
fn equal_scale_ranges(
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    (px_w, px_h): (u32, u32),
) -> (Range<f64>, Range<f64>) {
    let pad = |lo: f64, hi: f64| ((hi - lo) * 1.1).max(1e-12);
    let span_x = pad(min_x, max_x);
    let span_y = pad(min_y, max_y);
    let cx = (min_x + max_x) / 2.0;
    let cy = (min_y + max_y) / 2.0;

    // Data units per pixel: the larger requirement wins so everything fits.
    let units_per_px = (span_x / px_w as f64).max(span_y / px_h as f64);
    let half_x = units_per_px * px_w as f64 / 2.0;
    let half_y = units_per_px * px_h as f64 / 2.0;

    ((cx - half_x)..(cx + half_x), (cy - half_y)..(cy + half_y))
}

// ---------------------------------------------------------------------------
// 3D drawing
// ---------------------------------------------------------------------------

fn draw_3d(
    scene: &Scene<3>,
    caption: &str,
    view: View,
    deformation_scale: Option<f64>,
    path: &str,
) -> PlotResult {
    let (min, max) = scene.bounds();
    let root = new_root(path)?;

    let [x_range, y_range, z_range] = equal_cube_ranges(min, max);

    let mut chart = ChartBuilder::on(&root)
        .caption(caption, ("sans-serif", 40).into_font())
        .build_cartesian_3d(x_range, y_range, z_range)?;

    chart.with_projection(|mut projection| {
        projection.yaw = view.yaw;
        projection.pitch = view.pitch;
        projection.scale = 0.9;
        projection.into_matrix()
    });

    chart.configure_axes().draw()?;

    for s in &scene.segments {
        chart.draw_series(LineSeries::new(
            vec![
                (s.start.x, s.start.y, s.start.z),
                (s.end.x, s.end.y, s.end.z),
            ],
            s.colour.stroke_width(3),
        ))?;
    }

    // Supports in black, free nodes in blue.
    for (nodes, colour) in [(&scene.supports, BLACK), (&scene.free_nodes, BLUE)] {
        chart.draw_series(
            nodes
                .iter()
                .map(|p| Circle::new((p.x, p.y, p.z), 5, colour.filled())),
        )?;
    }

    if let Some(scale) = deformation_scale {
        draw_scale_note(&root, scale)?;
    }
    root.present()?;
    Ok(())
}

/// Axis ranges around the given bounds (with 10% padding) that all span the same
/// length, so a unit looks the same along x, y and z (plotters has no aspect lock).
fn equal_cube_ranges(min: SVector<f64, 3>, max: SVector<f64, 3>) -> [Range<f64>; 3] {
    let span = ((max - min).max() * 1.1).max(1e-12);
    std::array::from_fn(|i| {
        let centre = (min[i] + max[i]) / 2.0;
        (centre - span / 2.0)..(centre + span / 2.0)
    })
}

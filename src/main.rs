use fea::io::{detect_dimension, read_truss};
use fea::model::Truss;
use fea::plotting::plot;
use fea::results::TrussResult;
use std::path::Path;

use fea::plotting::rerun::{Deformed, ReRun};

fn main() {
    let input_path = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "truss_json/truss.json".to_string());
    let path = Path::new(&input_path);

    let dimension = detect_dimension(path).unwrap_or_else(|error| {
        eprintln!("failed to read truss: {error}");
        std::process::exit(1);
    });

    let rerun = ReRun::new();

    match dimension {
        2 => {
            let truss = load::<2>(path);
            let result = solve_and_print(&truss);

            plot::undeformed_truss(&truss, "./plots/version1.png").unwrap();
            plot::deformed_truss(&truss, &result, 1000.0, "./plots/deformed.png").unwrap();
            rerun.add(
                &truss,
                &result,
                &Deformed::Deformed {
                    deformation_scale: (1.0),
                },
            );
        }
        3 => {
            let truss = load::<3>(path);
            let result = solve_and_print(&truss);

            let view = plot::View {
                yaw: 0.5,
                pitch: 0.3,
            };
            plot::undeformed_truss_3d(&truss, view, "./plots/undeformed_3d.png").unwrap();
            plot::deformed_truss_3d(&truss, &result, 10.0, view, "./plots/deformed_3d.png")
                .unwrap();
            rerun.add(
                &truss,
                &result,
                &Deformed::Deformed {
                    deformation_scale: (1.0),
                },
            );
        }
        n => {
            eprintln!("unsupported dimension {n}: nodes must have 2 or 3 coordinates");
            std::process::exit(1);
        }
    }
}

fn load<const D: usize>(path: &Path) -> Truss<D> {
    read_truss(path).unwrap_or_else(|error| {
        eprintln!("failed to read truss: {error}");
        std::process::exit(1);
    })
}

fn solve_and_print<const D: usize>(truss: &Truss<D>) -> TrussResult<D> {
    let result = truss.solve_truss();
    let displacements = &result.displacements;
    let reactions = &result.reactions;
    let mut stresses = vec![0.0; result.element_results.len()];
    for (i, element_result) in result.element_results.iter().enumerate() {
        stresses[i] = element_result.stress;
    }
    println!("displacements: {displacements:#?}");
    println!("reactions: {reactions:#?}");
    println!("stresses: {stresses:#?}");
    result
}

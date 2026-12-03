mod io;
mod model;
mod plotting;
mod results;

use io::truss_file::{detect_dimension, read_truss};
use model::truss::Truss;
use plotting::plot;
use results::truss_result::TrussResult;
use std::path::Path;

fn main() {
    let input_path = std::env::args().nth(1).unwrap_or_else(|| {
        eprintln!("usage: cargo run <path-to-truss.json>");
        std::process::exit(1);
    });
    let path = Path::new(&input_path);

    let dimension = detect_dimension(path).unwrap_or_else(|error| {
        eprintln!("failed to read truss: {error}");
        std::process::exit(1);
    });

    match dimension {
        2 => {
            let truss = load::<2>(path);
            let result = solve_and_print(&truss);

            plot::undeformed_truss(&truss, "./plots/version1.png").unwrap();
            plot::deformed_truss(&truss, &result, 1.0, "./plots/deformed.png").unwrap();
        }
        3 => {
            // Plotting is 2D only, so 3D trusses are solved and printed.
            solve_and_print(&load::<3>(path));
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
    println!("displacements: {displacements:#?}");
    println!("reactions: {reactions:#?}");
    result
}

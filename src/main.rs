mod algorithms;
mod app;
mod data_generation;
mod objects;
mod ruin_and_recreate;
mod utils;

#[cfg(test)]
mod tests;

use crate::algorithms::greedy_node::greedy_node;
use crate::algorithms::greedy_vehicle::greedy_vehicle;
use crate::algorithms::greedy_vehicle_advanced::greedy_vehicle_advanced;
use crate::algorithms::node_corrections::node_corrections;
use crate::algorithms::node_corrections_advanced::node_corrections_advanced;
use crate::data_generation::benchmark_problem_generation::generate_benchmark_problems;
use crate::data_generation::data_generation::{
    generate_random_problem, BalanceMode, GeneratorConfig, SpatialMode,
};
use crate::data_generation::run_benchmarks::run_benchmarks;
use crate::objects::problem::Problem;
use crate::ruin_and_recreate::ruin_and_recreate::ruin_and_recreate;
use crate::utils::plotting::draw_problem;
use rand::rngs::StdRng;
use rand::SeedableRng;

fn main() {
    generate_benchmark_problems("Benchmarks").unwrap();
    //run_benchmarks().unwrap();
}
/*fn main() {
    //generate_benchmark_problems("Benchmarks").unwrap();

    let mut rng = StdRng::seed_from_u64(42);

    let cfg = GeneratorConfig {
        spatial_mode: SpatialMode::Linear,
        //spatial_mode: SpatialMode::Clustered {
        //    num_clusters: 10,
        //    spread: 20.0,
        //    sign_by_cluster: true, // even clusters = sources, odd = sinks
        //},
        area_size: 200.0,
        num_locations: 1000,
        positive_fraction: 0.5,
        quantity_range: (2, 20),
        balance_mode: BalanceMode::Balanced, // demand 2x supply
        num_vehicles: 10,
        capacity_range: (10, 30),
        vehicle_range: Some((600.0, 1000.0)),
        random_starts: true,
    };
    let problem = generate_random_problem(&cfg, &mut rng).unwrap();
    problem.save_to_files("Tests/Test200").unwrap();
    println!("{problem}");

    /*/
    let problem = Problem::from_files(
        "Tests/Test42/locations.txt",
        "Tests/Test42/locations.txt",
        "Tests/Test42/matrix.txt",
    )
    .expect("Failed to load problem");
    println!("{}", problem);
    */
    draw_problem(&problem, "Tests/problem.png").unwrap();

    let algorithms: &[(&str, fn(&Problem) -> _)] = &[
        ("greedy_vehicle", |p| greedy_vehicle(p)),
        ("greedy_vehicle_advanced", |p| greedy_vehicle_advanced(p)),
        ("greedy_node", |p| greedy_node(p)),
        ("node_corrections", |p| node_corrections(p)),
        ("node_corrections_advanced", |p| {
            node_corrections_advanced(p, 1)
        }),
        ("node_corrections_advanced", |p| {
            node_corrections_advanced(p, 2)
        }),
        ("node_corrections_advanced", |p| {
            node_corrections_advanced(p, 3)
        }),
    ];

    for (name, algo) in algorithms {
        let start = std::time::Instant::now();
        let solution = algo(&problem);
        let elapsed = start.elapsed();
        println!("{name:30} {solution}  [{elapsed:.2?}]");
        solution.sanity_check(&problem).unwrap();
    }

    let start = std::time::Instant::now();
    let solution = ruin_and_recreate(&problem, 10);
    let elapsed = start.elapsed();
    println!("{solution}  [{elapsed:.2?}]");
    solution.sanity_check(&problem).unwrap();
}
*/
/*
fn main() -> Result<(), eframe::Error> {
    app::run()
}*/

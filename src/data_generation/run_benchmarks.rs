use std::{
    error::Error,
    fs,
    fs::File,
    io::{self, BufWriter, Write},
    path::Path,
};

use crate::algorithms::greedy_node::greedy_node;
use crate::algorithms::greedy_vehicle::greedy_vehicle;
use crate::algorithms::greedy_vehicle_advanced::greedy_vehicle_advanced;
use crate::algorithms::node_corrections::node_corrections;
use crate::algorithms::node_corrections_advanced::node_corrections_advanced;
use crate::objects::problem::Problem;
use crate::ruin_and_recreate::ruin_and_recreate::ruin_and_recreate;

pub fn run_benchmarks() -> Result<(), Box<dyn Error>> {
    let upper_dir: &Path = "Benchmarks".as_ref();
    let benchmarks = get_dir_names(upper_dir).unwrap();

    let algorithms: &[(&str, fn(&Problem) -> _)] = &[
        ("greedy_vehicle", |p| greedy_vehicle(p)),
        ("greedy_vehicle_advanced", |p| greedy_vehicle_advanced(p)),
        ("greedy_node", |p| greedy_node(p)),
        ("node_corrections", |p| node_corrections(p)),
        ("node_corrections_advanced", |p| {
            node_corrections_advanced(p)
        }),
        ("ruin_and_recreate", |p| ruin_and_recreate(p, 1000)),
    ];

    println!("{:?}", benchmarks);

    for benchmark in benchmarks {
        println!("Benchmark: {}", benchmark);
        let dir = upper_dir.join(format!("{}", benchmark));
        let mut w = BufWriter::new(File::create(dir.join("all_stats.txt"))?);

        let problem = Problem::from_files(
            dir.join("locations.txt"),
            dir.join("vehicles.txt"),
            dir.join("matrix.txt"),
        )
        .expect("Failed to load problem");

        for (name, algo) in algorithms {
            let start = std::time::Instant::now();
            let solution = algo(&problem);
            let elapsed = start.elapsed();
            println!("{name:30} {solution}  [{elapsed:.2?}]");
            solution.sanity_check(&problem).unwrap();
            solution
                .export_with_problem_to_txt(&problem, dir.join(format!("{name}_solution.txt")))?;
            writeln!(
                w,
                "{name} {} {} {elapsed:.2?}",
                solution.cargo_moved, solution.distance,
            )?;
        }
    }

    Ok(())
}

fn get_dir_names(path: impl AsRef<Path>) -> io::Result<Vec<String>> {
    let mut dirs = Vec::new();

    for entry in fs::read_dir(path)? {
        let entry = entry?;
        let file_type = entry.file_type()?;

        if file_type.is_dir() {
            if let Some(name) = entry.file_name().to_str() {
                dirs.push(name.to_string());
            }
        }
    }

    Ok(dirs)
}

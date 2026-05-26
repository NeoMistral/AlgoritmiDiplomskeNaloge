use rand::{rngs::StdRng, SeedableRng};
use std::{error::Error, fs, path::Path};

use crate::data_generation::data_generation::generate_random_problem;
use crate::data_generation::data_generation::{BalanceMode, GeneratorConfig, SpatialMode};
use crate::utils::plotting::draw_problem;
/// Here we have a function for generating a set of
/// benchmark problems

pub fn generate_benchmark_problems(dir: impl AsRef<Path>) -> Result<(), Box<dyn Error>> {
    let dir = dir.as_ref();
    fs::create_dir_all(dir)?;

    // (num_locations, num_vehicles)
    let locs_veh = [
        (1024usize, 42usize),
        (2048usize, 128usize),
        (4096usize, 128usize),
    ];

    // 10 cases per configuration
    let num_cases = 1usize;

    // Shared parameters
    let quantity_range = (5, 25);
    let capacity_range = (10, 30);
    let vehicle_range = Some((1200.0, 1800.0));
    let area_size = 500.0;

    // Benchmark scenario list:
    // (folder_name, spatial_mode, positive_fraction)
    let scenarios: Vec<(&str, SpatialMode, f32)> = vec![
        ("uni", SpatialMode::Linear, 0.5),
        (
            "clm",
            SpatialMode::Clustered {
                num_clusters: 42,
                spread: 30.0,
                sign_by_cluster: false,
            },
            0.5,
        ),
        (
            "clc",
            SpatialMode::Clustered {
                num_clusters: 42,
                spread: 30.0,
                sign_by_cluster: true,
            },
            0.5,
        ),
    ];

    for (num_locations, num_vehicles) in locs_veh {
        for (scenario_name, spatial_mode, positive_fraction) in &scenarios {
            for case_idx in 1..=num_cases {
                println!("generating {num_locations}/{scenario_name}/case_{case_idx:02}");
                let cfg = GeneratorConfig {
                    spatial_mode: spatial_mode.clone(),
                    area_size,
                    num_locations,
                    positive_fraction: *positive_fraction,
                    quantity_range,
                    balance_mode: BalanceMode::Balanced,
                    num_vehicles,
                    capacity_range,
                    vehicle_range,
                    random_starts: true,
                };

                // deterministic seed per case/config
                let seed = make_seed(num_locations, num_vehicles, scenario_name, case_idx);
                let mut rng = StdRng::seed_from_u64(seed);

                let problem = generate_random_problem(&cfg, &mut rng).map_err(|e| {
                    format!(
                        "failed generating {num_locations}/{scenario_name}/case_{case_idx:02}: {e}"
                    )
                })?;

                let case_dir = dir.join(format!(
                    "{}_{}_{}",
                    num_locations, num_vehicles, scenario_name
                ));

                problem.save_to_files(&case_dir)?;

                let image_path = case_dir.join("image.png");
                draw_problem(&problem, image_path.to_str().unwrap())?;
            }
        }
    }

    Ok(())
}

/// Build a reproducible seed from config info.
fn make_seed(
    num_locations: usize,
    num_vehicles: usize,
    scenario_name: &str,
    case_idx: usize,
) -> u64 {
    let mut h = 1469598103934665603u64; // FNV offset basis

    for b in scenario_name.as_bytes() {
        h ^= *b as u64;
        h = h.wrapping_mul(1099511628211);
    }

    h ^= num_locations as u64;
    h = h.wrapping_mul(1099511628211);

    h ^= num_vehicles as u64;
    h = h.wrapping_mul(1099511628211);

    h ^= case_idx as u64;
    h = h.wrapping_mul(1099511628211);

    h
}

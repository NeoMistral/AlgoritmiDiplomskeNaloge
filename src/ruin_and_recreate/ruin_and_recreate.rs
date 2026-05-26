use crate::objects::{problem::Problem, solution::Solution};
use crate::ruin_and_recreate::recreate::recreate;
use crate::ruin_and_recreate::ruin::ruin;

pub fn ruin_and_recreate(problem: &Problem, num_iter: i32) -> Solution {
    let mut best_solution = Solution::new(
        problem.vehicle_capacities(),
        problem.vehicle_ranges(),
        problem.vehicle_starts(),
        problem.locations_quantities(),
    );

    // initial solution
    recreate(problem, &mut best_solution);
    best_solution.calculate_stats();
    println!(
        "Iter {}: New best solution! Load: {} Distance: {}",
        0, best_solution.cargo_moved, best_solution.distance
    );

    for i in 1..=num_iter {
        let mut current_solution = best_solution.clone();

        ruin(problem, &mut current_solution);
        recreate(problem, &mut current_solution);

        current_solution.calculate_stats();
        //println!(
        //    "New solution: Load: {} Distance: {}",
        //    current_solution.cargo_moved, current_solution.distance
        //);
        if current_solution.cargo_moved > best_solution.cargo_moved
            || current_solution.cargo_moved == best_solution.cargo_moved
                && current_solution.distance < best_solution.distance
        {
            best_solution = current_solution;
            println!(
                "Iter {}: New best solution! Load: {} Distance: {}",
                i, best_solution.cargo_moved, best_solution.distance
            );
        }
    }

    best_solution
}

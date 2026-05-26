use crate::algorithms::greedy_node::greedy_node;
use crate::algorithms::greedy_vehicle::greedy_vehicle;
use crate::algorithms::greedy_vehicle_advanced::greedy_vehicle_advanced;
use crate::algorithms::node_corrections::node_corrections;
use crate::algorithms::node_corrections_advanced::node_corrections_advanced;
use crate::objects::problem::Problem;
use crate::ruin_and_recreate::ruin_and_recreate::ruin_and_recreate;

fn load_problems() -> Vec<Problem> {
    let problem1 = Problem::from_files(
        "Tests/Test10/locations.txt",
        "Tests/Test10/vehicles.txt",
        "Tests/Test10/matrix.txt",
    )
    .expect("Failed to load problem");

    let problem2 = Problem::from_files(
        "Tests/Test42/locations.txt",
        "Tests/Test42/vehicles.txt",
        "Tests/Test42/matrix.txt",
    )
    .expect("Failed to load problem");

    return vec![problem1, problem2];
}

#[test]
fn greedy_vehicle_runs() {
    let problems = load_problems();
    for problem in problems {
        let solution = greedy_vehicle(&problem);

        println!("{}", solution);

        solution.sanity_check(&problem).unwrap();
    }
}

#[test]
fn greedy_node_runs() {
    let problems = load_problems();
    for problem in problems {
        let solution = greedy_node(&problem);

        println!("{}", solution);

        solution.sanity_check(&problem).unwrap();
    }
}

#[test]
fn greedy_vehicle_advanced_runs() {
    let problems = load_problems();
    for problem in problems {
        let solution = greedy_vehicle_advanced(&problem);

        println!("{}", solution);

        solution.sanity_check(&problem).unwrap();
    }
}

#[test]
fn node_corrections_runs() {
    let problems = load_problems();
    for problem in problems {
        let solution = node_corrections(&problem);

        println!("{}", solution);

        solution.sanity_check(&problem).unwrap();
    }
}

#[test]
fn node_corrections_advanced_runs() {
    let problems = load_problems();
    for problem in problems {
        let solution = node_corrections_advanced(&problem);

        println!("{}", solution);

        solution.sanity_check(&problem).unwrap();
    }
}

#[test]
fn ruin_and_recreate_runs() {
    let problems = load_problems();
    for problem in problems {
        let solution = ruin_and_recreate(&problem, 3);

        println!("{}", solution);

        solution.sanity_check(&problem).unwrap();
    }
}

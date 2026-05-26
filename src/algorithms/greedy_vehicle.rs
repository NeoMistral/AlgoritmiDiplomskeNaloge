use crate::objects::{problem::Problem, solution::Solution};

pub fn greedy_vehicle(problem: &Problem) -> Solution {
    let mut solution = Solution::new(
        problem.vehicle_capacities(),
        problem.vehicle_ranges(),
        problem.vehicle_starts(),
        problem.locations_quantities(),
    );

    let vehicles = problem.sorted_vehicles();

    for v in vehicles {
        'outer: loop {
            // construct route for each vehicle
            let route = solution.route(v);
            let neighbours = problem.neighbours(route.last_stop(), route.range());

            for i in neighbours {
                let i_value = solution.location_quantity(i);
                if i_value > 0 {
                    let new_range = route.range() - problem.dist(route.last_stop(), i);
                    let i_neighbours = problem.neighbours(i, new_range);
                    for j in i_neighbours {
                        let j_value = solution.location_quantity(j);
                        if j_value < 0 {
                            // found, update route and break loops
                            let quantity = route.capacity().min(i_value).min(-j_value);
                            // pickup
                            solution.add_to_path(v, i, quantity);
                            solution.remove_quantity(i, quantity);
                            // delivery
                            solution.add_to_path(v, j, -quantity);
                            solution.add_quantity(j, quantity);

                            // set new range
                            solution.set_range(v, new_range - problem.dist(i, j));
                            continue 'outer;
                        }
                    }
                }
            }

            break 'outer;
        }
    }

    solution.calculate_stats();
    solution
}

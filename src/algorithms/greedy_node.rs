use crate::objects::{problem::Problem, solution::Solution};

pub fn greedy_node(problem: &Problem) -> Solution {
    let mut solution = Solution::new(
        problem.vehicle_capacities(),
        problem.vehicle_ranges(),
        problem.vehicle_starts(),
        problem.locations_quantities(),
    );

    // runs until no corrections can be found
    'main_loop: loop {
        let locations = solution.sorted_locations();
        let longest_range = solution.longest_range();
        // move through all locations by their absolute values descending
        for i in locations {
            let mut i_value = solution.location_quantity(i);
            if i_value == 0 {
                continue;
            } else if i_value > 0 {
                // najdi soseda in vozilo: vozilo -> i -> sosed

                // find nodes for drop off
                let mut drop_off_nodes = Vec::new();
                let mut j = i;
                'drop_off_search: loop {
                    for k in problem.neighbours(j, longest_range) {
                        if solution.location_quantity(k) >= 0 || drop_off_nodes.contains(&k) {
                            continue;
                        }

                        let k_value = solution.location_quantity(k);
                        i_value += k_value; // k_value is negative
                        drop_off_nodes.push(k);
                        j = k;
                        if i_value <= 0 {
                            break 'drop_off_search;
                        } else {
                            continue 'drop_off_search;
                        }
                    }

                    break 'drop_off_search;
                }

                if drop_off_nodes.is_empty() {
                    continue;
                }

                // go through closest vehicles and find the way
                i_value = solution.location_quantity(i);
                for v in problem.closest_vehicles(i, &solution.vehicle_locations()) {
                    // vehicle must reach at least to the first drop_off node
                    let route = solution.route(v);
                    let capacity = route.capacity();
                    let current_range = route.range();
                    let mut used_range = problem.dist(route.last_stop(), i);
                    if current_range < (used_range + problem.dist(i, drop_off_nodes[0])) {
                        continue;
                    }

                    // complete as many drop offs as possible
                    let mut pickup_left = i_value;
                    let mut capacity_left = capacity; // vehicle is empty
                    let mut drop_off_quantities: Vec<i32> = Vec::new();
                    let mut prev = i;
                    for j in &drop_off_nodes {
                        // can we reach j
                        if current_range < used_range + problem.dist(prev, *j)
                            || capacity_left == 0
                            || pickup_left == 0
                        {
                            break;
                        }
                        used_range += problem.dist(prev, *j);
                        prev = *j;

                        // how much will we drop off
                        let j_value = solution.location_quantity(*j);
                        let quantity = capacity_left.min(pickup_left).min(-j_value);

                        // store data about drop offs
                        drop_off_quantities.push(quantity);
                        capacity_left -= quantity;
                        pickup_left -= quantity;
                    }

                    // store route info and break
                    solution.add_to_path(v, i, capacity - capacity_left);
                    solution.remove_quantity(i, capacity - capacity_left);

                    for (idx, q) in drop_off_quantities.iter().enumerate() {
                        solution.add_to_path(v, drop_off_nodes[idx], -q);
                        solution.add_quantity(drop_off_nodes[idx], *q);
                    }

                    solution.set_range(v, current_range - used_range);
                    // after correction of one node reset main loop to search by new node value
                    continue 'main_loop;
                }
            } else {
                // i_value < 0
                // find neighbour and neighbours vehicle: vehicle -> neighbour -> i

                // find nodes for pick up
                let mut pick_up_nodes = Vec::new();

                for (idx, k) in problem.neighbours(i, longest_range).into_iter().enumerate() {
                    if solution.location_quantity(k) <= 0 {
                        continue;
                    }

                    let k_value = solution.location_quantity(k);
                    pick_up_nodes.push((k, k_value, idx));

                    if pick_up_nodes.len() >= 3 {
                        pick_up_nodes.sort_by(|a, b| {
                            b.1.cmp(&a.1) // higher value first
                                .then(a.2.cmp(&b.2)) // earlier index first
                        });
                        break;
                    }
                }

                if pick_up_nodes.is_empty() {
                    continue;
                }

                // go through the list of possible pickups and try to find a vehicle
                for (j, j_value, _) in pick_up_nodes {
                    for v in problem.closest_vehicles(j, &solution.vehicle_locations()) {
                        // check if vehicle can reach
                        let route = solution.route(v);
                        let range = route.range();
                        let dist = problem.dist(route.last_stop(), j) + problem.dist(j, i);
                        if range < dist {
                            continue;
                        }

                        let quantity = route.capacity().min(-i_value).min(j_value);

                        // store route info and break
                        solution.add_to_path(v, j, quantity);
                        solution.remove_quantity(j, quantity);

                        solution.add_to_path(v, i, -quantity);
                        solution.add_quantity(i, quantity);

                        solution.set_range(v, range - dist);
                        // after correction of one node reset main loop to search by new node value
                        continue 'main_loop;
                    }
                }
            }
        }

        break;
    }

    solution.calculate_stats();
    solution
}

use crate::objects::{
    problem::Problem,
    solution::{Route, Solution},
};

/// Difference from basic algorithm is that it keeps track of quantity that wasn't
/// picked up to be dropped off but could have been. This means it can change picked up
/// capacity from already visited stops.
/// It also checks, when delivering items, whether additional pickup could have been
/// made on the way. If going from a to b, c is on the way if d(a, c) and d(c, b) are
/// both less than d(a, b).
pub struct GVAData {
    // Greedy Vehicle Advanced Data, helpful when writing algorithm
    current_vehicle: usize,
    current_location: usize,
    next_dropoff: usize,                // next dropoff
    next_dropoff_remaining_demand: i32, // after planned delivery
    load: i32,
    reserve: i32, // quantity that could have been picked up
    /// Reserve pickup amount attributable to each visited route step.
    /// Same length as the route path.
    reserve_locations: Vec<i32>,
    found: bool,
}

impl GVAData {
    fn new(current_vehicle: usize, current_location: usize) -> Self {
        Self {
            current_vehicle: current_vehicle,
            reserve: 0,
            reserve_locations: vec![0],
            next_dropoff: 0,
            next_dropoff_remaining_demand: 0,
            current_location: current_location,
            load: 0,
            found: false,
        }
    }
}
pub fn greedy_vehicle_advanced(problem: &Problem) -> Solution {
    let mut solution = Solution::new(
        problem.vehicle_capacities(),
        problem.vehicle_ranges(),
        problem.vehicle_starts(),
        problem.locations_quantities(),
    );

    let vehicles = problem.sorted_vehicles();
    let mut data: GVAData;
    for v in vehicles {
        data = GVAData::new(v, problem.vehicle_start(v));

        loop {
            data.found = false;
            match (data.load, data.reserve) {
                (0, 0) => empty_no_reserve(problem, &mut solution, &mut data),
                (0, _) => empty_reserve(problem, &mut solution, &mut data), // reserve > 0
                _ => {
                    // load  > 0
                    if data.load == -solution.location_quantity(data.next_dropoff) {
                        node_fulfilled(problem, &mut solution, &mut data)
                    } else if data.reserve + data.load
                        > -solution.location_quantity(data.next_dropoff)
                    {
                        fulfill_with_reserve(problem, &mut solution, &mut data)
                    } else {
                        fulfill_with_reserve_and_on_the_way(problem, &mut solution, &mut data)
                    }
                }
            }

            if !data.found {
                break;
            }
        }
    }

    solution.calculate_stats();
    solution
}

/// find pickup location. Move to it.
fn empty_no_reserve(problem: &Problem, solution: &mut Solution, data: &mut GVAData) {
    data.found = false;
    let route = solution.route(data.current_vehicle);
    'search: for i in problem.neighbours(data.current_location, route.range()) {
        let i_value = solution.location_quantity(i);
        if i_value > 0 {
            let new_range = route.range() - problem.dist(data.current_location, i);
            let i_neighbours = problem.neighbours(i, new_range);
            for j in i_neighbours {
                let j_value = solution.location_quantity(j);
                if j_value < 0 {
                    // found, update route and break loops
                    let quantity = route.capacity().min(i_value).min(-j_value);

                    // set new data
                    data.current_location = i;
                    data.next_dropoff = j;
                    data.next_dropoff_remaining_demand = solution.location_quantity(j) + quantity;
                    data.load = quantity; // before it was 0

                    if quantity < i_value && quantity < route.capacity() {
                        let new_reserve = i_value.min(route.capacity()) - quantity; // added reserve
                        data.reserve = new_reserve;
                        data.reserve_locations.push(new_reserve);
                    } else {
                        // no new reserve
                        data.reserve_locations.push(0);
                    }
                    data.found = true;

                    // pickup
                    solution.add_to_path(data.current_vehicle, i, quantity);
                    solution.remove_quantity(i, quantity);
                    // set new range
                    solution.set_range(data.current_vehicle, new_range);

                    check_reserve(data, solution, solution.route(data.current_vehicle));
                    break 'search;
                }
            }
        }
    }
}

/// look for closest neighbour, if its pickup also find the drop and move there,
/// if its delivery load reserve. Move to pickup or dont move
fn empty_reserve(problem: &Problem, solution: &mut Solution, data: &mut GVAData) {
    data.found = false;
    let route = solution.route(data.current_vehicle);
    'search: for i in problem.neighbours(data.current_location, route.range()) {
        let i_value = solution.location_quantity(i);
        // as if there was no reserve
        if i_value > 0 {
            let new_range = route.range() - problem.dist(data.current_location, i);
            let i_neighbours = problem.neighbours(i, new_range);
            for j in i_neighbours {
                let j_value = solution.location_quantity(j);
                if j_value < 0 {
                    // found, update route and break loops
                    let quantity = route.capacity().min(i_value).min(-j_value);

                    // set new data
                    data.current_location = i;
                    data.next_dropoff = j;
                    data.next_dropoff_remaining_demand = solution.location_quantity(j) + quantity;
                    data.load = quantity; // before it was 0

                    // reserve needs special attention
                    if quantity < i_value && quantity < route.capacity() {
                        let new_reserve = i_value.min(route.capacity()) - quantity; // added reserve
                        data.reserve = new_reserve + data.reserve.min(route.capacity() - quantity); // new reserve + possible reserve from previous 
                        data.reserve_locations.push(new_reserve);
                    } else {
                        // use previous reserve
                        data.reserve = data.reserve.min(route.capacity() - quantity);
                        data.reserve_locations.push(0);
                    }
                    data.found = true;

                    // pickup
                    solution.add_to_path(data.current_vehicle, i, quantity);
                    solution.remove_quantity(i, quantity);
                    // set new range
                    solution.set_range(data.current_vehicle, new_range);

                    check_reserve(data, solution, solution.route(data.current_vehicle));
                    break 'search;
                }
            }
        } else if i_value < 0 {
            // use reserve, dont move just load it
            let mut quantity = data.reserve.min(-i_value);
            data.next_dropoff = i;
            data.next_dropoff_remaining_demand = i_value + quantity;
            data.load = quantity; // before it was 0

            let new_reserve = data.reserve - quantity;
            data.reserve = new_reserve;

            // update past locations
            for loc_idx in (0..data.reserve_locations.len()).rev() {
                if data.reserve_locations[loc_idx] == 0 {
                    continue;
                }

                let additional_pick_up = data.reserve_locations[loc_idx].min(quantity);
                quantity -= additional_pick_up;
                data.reserve_locations[loc_idx] -= additional_pick_up;
                solution.add_stop_value(data.current_vehicle, loc_idx, additional_pick_up);
                if quantity == 0 {
                    break;
                }
            }

            data.found = true;

            // no move
            break 'search;
        }
    }
}

/// Only move to next delivery location.
fn node_fulfilled(problem: &Problem, solution: &mut Solution, data: &mut GVAData) {
    data.found = false;

    let new_range = solution.route(data.current_vehicle).range()
        - problem.dist(data.current_location, data.next_dropoff);
    // set new data
    data.current_location = data.next_dropoff;
    // we do not change next stop as its not known
    // reserve also stays unchanged

    data.reserve_locations.push(0); // cant pick up anything here

    // pickup
    solution.add_to_path(data.current_vehicle, data.current_location, -data.load);
    solution.add_quantity(data.current_location, data.load);
    // set new range
    solution.set_range(data.current_vehicle, new_range);

    data.load = 0;
    data.found = true;
}

/// Move to next delivery location by fulfilling it from reserve,
/// vehicle is not empty, we have enough reserve
fn fulfill_with_reserve(problem: &Problem, solution: &mut Solution, data: &mut GVAData) {
    data.found = false;
    let new_range = solution.route(data.current_vehicle).range()
        - problem.dist(data.current_location, data.next_dropoff);

    let mut used_reserve = -data.next_dropoff_remaining_demand;
    let quantity = data.load + used_reserve;
    // set new data
    data.current_location = data.next_dropoff;
    // no next stop data

    let new_reserve = data.reserve - used_reserve;
    data.reserve = new_reserve;
    data.reserve_locations.push(0); // its a dropoff

    // update past locations
    for loc_idx in (0..data.reserve_locations.len()).rev() {
        if data.reserve_locations[loc_idx] == 0 {
            continue;
        }

        let additional_pick_up = data.reserve_locations[loc_idx].min(used_reserve);
        used_reserve -= additional_pick_up;
        data.reserve_locations[loc_idx] -= additional_pick_up;
        solution.add_stop_value(data.current_vehicle, loc_idx, additional_pick_up);
        if used_reserve == 0 {
            break;
        }
    }
    data.load = 0;
    data.found = true;

    // pickup
    solution.add_to_path(data.current_vehicle, data.current_location, -quantity);
    solution.add_quantity(data.current_location, quantity);
    // set new range
    solution.set_range(data.current_vehicle, new_range);
}

/// move to next delivery, maybe find some nodes on the way for pickup
/// current load and reserve are not enough to satisfy dropoff
fn fulfill_with_reserve_and_on_the_way(
    problem: &Problem,
    solution: &mut Solution,
    data: &mut GVAData,
) {
    data.found = false;
    // load all reserve
    data.load += data.reserve;
    data.next_dropoff_remaining_demand += data.reserve;

    // update past locations
    for loc_idx in (0..data.reserve_locations.len()).rev() {
        if data.reserve_locations[loc_idx] == 0 {
            continue;
        }

        let additional_pick_up = data.reserve_locations[loc_idx].min(data.reserve);
        data.reserve -= additional_pick_up;
        data.reserve_locations[loc_idx] -= additional_pick_up;
        solution.add_stop_value(data.current_vehicle, loc_idx, additional_pick_up);
        if data.reserve == 0 {
            // must eventually be 0
            break;
        }
    }

    let route = solution.route(data.current_vehicle);
    // look on the way, reserve is empty
    for (loc, dist) in problem.on_the_way(data.current_location, data.next_dropoff) {
        let loc_quantity = solution.location_quantity(loc);
        if loc_quantity <= 0 || route.range() < dist {
            continue;
        }

        let new_range = route.range() - problem.dist(data.current_location, loc);

        // add to path -> move here, load, update reserve, keep next location
        data.current_location = loc;
        let quantity = (route.capacity() - data.load)
            .min(loc_quantity.min(-data.next_dropoff_remaining_demand));
        data.next_dropoff_remaining_demand += quantity;
        // update reserve
        if quantity < loc_quantity && data.load + quantity < route.capacity() {
            let new_reserve = (loc_quantity - quantity).min(route.capacity() - data.load);
            data.reserve = new_reserve; // before it was 0
            data.reserve_locations.push(new_reserve);
        } else {
            // use previous reserve
            data.reserve = data.reserve.min(route.capacity() - quantity - data.load);
            data.reserve_locations.push(0);
        }

        data.load += quantity;

        // pickup
        solution.add_to_path(data.current_vehicle, loc, quantity);
        solution.remove_quantity(loc, quantity);
        // set new range
        solution.set_range(data.current_vehicle, new_range);

        check_reserve(data, solution, solution.route(data.current_vehicle));
        data.found = true;
        break;
    }

    if !data.found {
        let new_range = solution.route(data.current_vehicle).range()
            - problem.dist(data.current_location, data.next_dropoff);
        // set new data
        data.current_location = data.next_dropoff;
        // we do not change next stop as its not known
        // reserve also stays unchanged

        data.reserve_locations.push(0); // cant pick up anything here

        // pickup
        solution.add_to_path(data.current_vehicle, data.current_location, -data.load);
        solution.add_quantity(data.current_location, data.load);
        // set new range
        solution.set_range(data.current_vehicle, new_range);

        data.load = 0;
        data.found = true;
    }
}

/// check if reserve is not used multiple times for the same node or if
/// quantity on node was already used
fn check_reserve(data: &mut GVAData, solution: &Solution, route: &Route) {
    let mut min_free_space: i32 = route.capacity();
    let mut location_quantities_left = solution.location_quantities();
    data.reserve = 0;
    for loc_idx in (0..data.reserve_locations.len()).rev() {
        let location = route.stop_at_idx(loc_idx);
        min_free_space = min_free_space.min(route.available_cap_at_stop(loc_idx));
        if data.reserve_locations[loc_idx] == 0 {
            continue;
        }

        if data.reserve_locations[loc_idx] > location_quantities_left[location] {
            data.reserve_locations[loc_idx] = location_quantities_left[location];
        }

        if data.reserve_locations[loc_idx] > solution.location_quantity(location) {
            data.reserve_locations[loc_idx] = solution.location_quantity(location)
        }

        location_quantities_left[location] -= data.reserve_locations[loc_idx];
        data.reserve = min_free_space.min(data.reserve + data.reserve_locations[loc_idx]);
    }
}

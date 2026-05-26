use rand::Rng;

use crate::objects::{problem::Problem, solution::Solution};

pub fn ruin(problem: &Problem, solution: &mut Solution) {
    let total_stops: usize = (0..problem.num_vehicles())
        .map(|v| solution.route(v).num_stops().saturating_sub(1)) // ignore start depot
        .sum();

    if total_stops == 0 {
        return;
    }

    let mut rng = rand::thread_rng();

    // between 1/40 and 1/5 of all stops, clamped to at least 1
    let min_remove = usize::max(1, total_stops / 40);
    let max_remove = usize::max(1, total_stops / 5);
    let num_to_ruin = rng.gen_range(min_remove..=max_remove);

    match rng.gen_range(0..3) {
        0 => random_ruin(problem, solution, num_to_ruin),
        1 => string_ruin(problem, solution, num_to_ruin),
        2 => cluster_ruin(problem, solution, num_to_ruin),
        _ => unreachable!(),
    }
}

fn random_ruin(problem: &Problem, solution: &mut Solution, num_to_ruin: usize) {
    let mut rng = rand::thread_rng();

    for _ in 0..num_to_ruin {
        let candidates: Vec<usize> = (0..solution.routes_len())
            .filter(|&v| solution.route(v).num_stops() > 1)
            .collect();

        if candidates.is_empty() {
            break;
        }

        let veh = candidates[rng.gen_range(0..candidates.len())];
        let pos = rng.gen_range(1..solution.route(veh).num_stops()); // skip start

        remove_stop(problem, solution, veh, pos);
    }
}

fn string_ruin(problem: &Problem, solution: &mut Solution, num_to_ruin: usize) {
    let mut rng = rand::thread_rng();

    let candidate_routes: Vec<usize> = (0..solution.routes_len())
        .filter(|&v| solution.route(v).num_stops() > 1)
        .collect();

    if candidate_routes.is_empty() {
        return;
    }

    let veh = candidate_routes[rng.gen_range(0..candidate_routes.len())];
    let removable = solution.route(veh).num_stops() - 1; // exclude depot

    let take = num_to_ruin.min(removable);
    if take == 0 {
        return;
    }

    // start position among removable stops: [1 ..= last removable]
    let start = rng.gen_range(1..=(solution.route(veh).num_stops() - take));

    // remove from the same index repeatedly, because elements shift left
    for _ in 0..take {
        if !remove_stop(problem, solution, veh, start) {
            break;
        };
    }
}

fn cluster_ruin(problem: &Problem, solution: &mut Solution, num_to_ruin: usize) {
    let mut rng = rand::thread_rng();

    // collect all removable stops as (vehicle, pos, loc)
    let mut all_stops: Vec<(usize, usize, usize)> = Vec::new();
    for veh in 0..solution.routes_len() {
        let len = solution.route(veh).num_stops();
        for pos in 1..len {
            let loc = solution.route(veh).stop_at_idx(pos);
            all_stops.push((veh, pos, loc));
        }
    }

    if all_stops.is_empty() {
        return;
    }

    // choose a random seed stop
    let (_, _, seed_loc) = all_stops[rng.gen_range(0..all_stops.len())];

    // score every removable stop by distance to seed
    let mut candidates: Vec<(usize, usize, f32)> = all_stops
        .into_iter()
        .map(|(veh, pos, loc)| (veh, pos, problem.dist(seed_loc, loc)))
        .collect();

    candidates.sort_by(|a, b| a.2.total_cmp(&b.2));

    let take = num_to_ruin.min(candidates.len());

    // keep only (veh, pos), then sort so removals are safe:
    // remove higher positions first within each vehicle
    let mut to_remove: Vec<(usize, usize)> = candidates
        .into_iter()
        .take(take)
        .map(|(veh, pos, _)| (veh, pos))
        .collect();

    to_remove.sort_by(|a, b| {
        a.0.cmp(&b.0) // by vehicle
            .then_with(|| b.1.cmp(&a.1)) // descending pos
    });

    for (veh, pos) in to_remove {
        remove_stop(problem, solution, veh, pos);
    }
}

fn remove_stop(problem: &Problem, solution: &mut Solution, veh: usize, pos: usize) -> bool {
    let route_len = solution.route(veh).num_stops();
    if pos >= route_len || pos == 0 {
        return false; // don't remove depot
    }

    let mut remaining = solution.route(veh).change(pos);
    solution.remove_stop(veh, pos);

    if remaining > 0 {
        // Removed a pickup: remove matching deliveries after this position.
        let mut i = pos;
        while remaining != 0 {
            let len = solution.route(veh).num_stops();
            if i >= len {
                return false;
            }

            let change = solution.route(veh).change(i);
            if change >= 0 {
                i += 1;
                continue;
            }

            let removed_delivery = change.max(-remaining); // negative
            if removed_delivery == change {
                solution.remove_stop(veh, i);
            } else {
                solution.modify_stop(veh, i, change - removed_delivery);
                i += 1;
            }

            remaining += removed_delivery;
        }
    } else if remaining < 0 {
        // Removed a delivery: remove matching pickups before this position.
        let mut i = pos.saturating_sub(1);
        while remaining != 0 {
            let len = solution.route(veh).num_stops();
            if len == 0 || i >= len {
                return false;
            }

            let change = solution.route(veh).change(i);
            if change <= 0 {
                if i == 0 {
                    return false;
                }
                i -= 1;
                continue;
            }

            let removed_pickup = change.min(-remaining);
            if removed_pickup == change {
                solution.remove_stop(veh, i);
                if i == 0 {
                    break;
                }
                i -= 1;
            } else {
                solution.modify_stop(veh, i, change - removed_pickup);
            }

            remaining += removed_pickup;
        }
    }

    let route = solution.route(veh);
    let mut new_dist = 0.0;
    for i in 0..route.num_stops().saturating_sub(1) {
        new_dist += problem.dist(route.stop_at_idx(i), route.stop_at_idx(i + 1));
    }
    solution.set_range(veh, route.vehicle_range() - new_dist);

    true
}

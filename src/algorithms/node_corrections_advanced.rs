use core::f32;
use std::collections::HashSet;

use crate::objects::{
    problem::Problem,
    solution::{Route, Solution},
};

pub fn node_corrections_advanced(problem: &Problem) -> Solution {
    let mut _solution = Solution::new(
        problem.vehicle_capacities(),
        problem.vehicle_ranges(),
        problem.vehicle_starts(),
        problem.locations_quantities(),
    );
    let solution = &mut _solution;

    let max_quantity = problem.lowest_capacity();
    let mut failed_starts: HashSet<usize>;
    let mut sort_buf: Vec<usize> = (0..problem.num_locations()).collect();
    for i in (1..=3).rev() {
        failed_starts = HashSet::new();
        loop {
            let current_location_quantities = solution.location_quantities();
            let correction_search = get_correction(
                problem,
                &current_location_quantities,
                max_quantity,
                i,
                &failed_starts,
                &mut sort_buf,
            );

            let Some(correction) = correction_search else {
                break;
            };

            // try insertion in all routes and pick best
            let best = (0..problem.num_vehicles())
                .filter_map(|v| best_insertion(problem, solution, solution.route(v), &correction))
                .max_by(|a, b| {
                    a.quant_dist_factor
                        .partial_cmp(&b.quant_dist_factor)
                        .unwrap()
                });

            match best {
                Some(info) => apply_insertion(solution, &info),
                None => {
                    failed_starts.insert(correction.start());
                }
            }
        }
    }

    solution.calculate_stats();
    _solution
}

struct InsertionInfo {
    quant_dist_factor: f32,
    dist_increase: f32,
    vehicle: usize,
    insert_at: usize,
    correction: Correction,
}

#[derive(Clone, Copy)]
struct Stop {
    node: usize,
    quantity: i32, // positive = pickup, negative = delivery (delta at that node)
}

#[derive(Clone)]
struct Correction {
    stops: Vec<Stop>,
    start: usize,
    quantity: i32, // net vehicle load carried (sum of pickup quantities)
}

impl Correction {
    fn first(&self) -> &Stop {
        &self.stops[0]
    }

    fn last(&self) -> &Stop {
        &self.stops[self.stops.len() - 1]
    }

    fn start(&self) -> usize {
        self.start
    }

    /// Total travel distance through all stops in this correction (internal legs only).
    fn internal_dist(&self, problem: &Problem) -> f32 {
        self.stops
            .windows(2)
            .map(|w| problem.dist(w[0].node, w[1].node))
            .sum()
    }
}

/// one correction, there can be segment_len
/// number of pickups and segment len number of deliveries,
/// all pickups must be before deliveries
fn get_correction(
    problem: &Problem,
    current_location_quantities: &[i32],
    max_quantity: i32,
    segment_len: i32,
    failed_starts: &HashSet<usize>,
    sort_buf: &mut Vec<usize>,
) -> Option<Correction> {
    let mut lq: Vec<i32> = current_location_quantities.to_vec();
    let max_dist = f32::INFINITY;
    sorted_locations(&current_location_quantities, sort_buf);
    for start in sort_buf.iter().copied() {
        if failed_starts.contains(&start) {
            continue;
        }

        if current_location_quantities[start] == 0 {
            break;
        }

        let mut pickups: Vec<Stop> = Vec::new();
        let mut deliveries: Vec<Stop> = Vec::new();

        if lq[start] > 0 {
            // start is a pickup — find first delivery neighbour
            let qty = lq[start].min(max_quantity);
            pickups.push(Stop {
                node: start,
                quantity: qty,
            });
            lq[start] -= qty;

            let delivery = problem
                .neighbours(start, max_dist)
                .into_iter()
                .find(|&j| lq[j] < 0);
            match delivery {
                None => {
                    // no delivery reachable — roll back and stop
                    lq[start] += qty;
                    continue;
                }
                Some(d) => {
                    let dqty = (-lq[d]).min(qty);
                    deliveries.push(Stop {
                        node: d,
                        quantity: -dqty,
                    });
                    lq[d] += dqty;
                }
            }
        } else {
            // start is a delivery — find first pickup neighbour
            let qty = (-lq[start]).min(max_quantity);
            deliveries.push(Stop {
                node: start,
                quantity: -(qty as i32),
            });
            lq[start] += qty;

            let pickup = problem
                .neighbours(start, max_dist)
                .into_iter()
                .find(|&j| lq[j] > 0);
            match pickup {
                None => {
                    lq[start] -= qty;
                    continue;
                }
                Some(p) => {
                    let pqty = lq[p].min(qty);
                    pickups.push(Stop {
                        node: p,
                        quantity: pqty,
                    });
                    lq[p] -= pqty;
                }
            }
        }

        // Step 3+: balance by appending deliveries or prepending pickups
        loop {
            let pickup_total: i32 = pickups.iter().map(|s| s.quantity).sum();
            let delivery_total: i32 = deliveries.iter().map(|s| s.quantity.abs()).sum();

            if pickup_total == delivery_total {
                break; // balanced
            }

            if pickup_total > delivery_total {
                // surplus on pickup side — need another delivery (append after last delivery)
                if deliveries.len() as i32 >= segment_len {
                    // cap reached: trim pickups down to what deliveries can absorb
                    trim_excess(&mut pickups, delivery_total);
                    break;
                }
                let surplus = pickup_total - delivery_total;
                let last_d = deliveries.last().unwrap().node;
                let next_d = problem
                    .neighbours(last_d, max_dist)
                    .into_iter()
                    .find(|&j| lq[j] < 0 && !deliveries.iter().any(|s| s.node == j));
                match next_d {
                    None => {
                        // no more deliveries reachable — trim pickups
                        trim_excess(&mut pickups, delivery_total);
                        break;
                    }
                    Some(d) => {
                        let dqty = (-lq[d]).min(surplus);
                        deliveries.push(Stop {
                            node: d,
                            quantity: -dqty,
                        });
                        lq[d] += dqty;
                    }
                }
            } else {
                // surplus on delivery side — need another pickup (prepend before first pickup)
                if pickups.len() as i32 >= segment_len {
                    trim_excess(&mut deliveries, pickup_total);
                    break;
                }
                let surplus = delivery_total - pickup_total;
                let first_p = pickups.first().unwrap().node;
                let next_p = problem
                    .neighbours(first_p, max_dist)
                    .into_iter()
                    .find(|&j| lq[j] > 0 && !pickups.iter().any(|s| s.node == j));
                match next_p {
                    None => {
                        trim_excess(&mut deliveries, pickup_total);
                        break;
                    }
                    Some(p) => {
                        let pqty = lq[p].min(surplus);
                        pickups.insert(
                            0,
                            Stop {
                                node: p,
                                quantity: pqty,
                            },
                        );
                        lq[p] -= pqty;
                    }
                }
            }
        }

        // Commit: pickups first, then deliveries
        let total_quantity: i32 = pickups.iter().map(|s| s.quantity).sum();
        let mut stops = pickups;
        stops.extend(deliveries);

        return Some(Correction {
            stops,
            start,
            quantity: total_quantity,
        });
    }

    return None;
}

/// Trim stops from the end of `stops` until their absolute quantity sum <= target.
fn trim_excess(stops: &mut Vec<Stop>, target: i32) {
    let mut total: i32 = stops.iter().map(|s| s.quantity.abs()).sum();
    while total > target {
        if let Some(last) = stops.last_mut() {
            let excess = total - target;
            if last.quantity.abs() <= excess {
                total -= last.quantity.abs();
                stops.pop();
            } else {
                // partially trim the last stop
                if last.quantity > 0 {
                    last.quantity -= excess;
                } else {
                    last.quantity += excess;
                }
                total = target;
            }
        } else {
            break;
        }
    }
}

fn sorted_locations(location_quantities: &[i32], buf: &mut Vec<usize>) {
    buf.iter_mut().enumerate().for_each(|(i, v)| *v = i);
    buf.sort_by(|&a, &b| {
        location_quantities[b]
            .abs()
            .cmp(&location_quantities[a].abs())
            .then_with(|| a.cmp(&b))
    });
}

/// inserts where quantity / insertion_dist is highest
/// quantity does not need to be equal to quantity from
/// correction, in that case the returned correction must be changed
/// quantity is lower if ther is not enough free space,
/// it can be higher if there is enough space on the route
/// there are still objects on locations
fn best_insertion(
    problem: &Problem,
    solution: &Solution,
    route: &Route,
    correction: &Correction,
) -> Option<InsertionInfo> {
    let internal = correction.internal_dist(problem);
    let first_node = correction.first().node;
    let last_node = correction.last().node;

    let mut highest_quant_dist_factor = 0.0;
    let mut best_position: usize = 0;
    let mut best_dist_increase = 0.0;
    let mut best_correction: Correction = correction.clone();
    let mut insertion_found = false;

    let n = route.num_stops();

    for insert_at in 1..=n {
        if route.available_cap_at_stop(insert_at - 1) == 0 {
            continue;
        }

        let prev_node = route.stop_at_idx(insert_at - 1);

        let dist_increase = if insert_at == n {
            problem.dist(prev_node, first_node) + internal
        } else {
            let next_node = route.stop_at_idx(insert_at);
            problem.dist(prev_node, first_node) + internal + problem.dist(last_node, next_node)
                - problem.dist(prev_node, next_node)
        };

        if dist_increase > route.range() {
            continue;
        }

        // how much space the vehicle has + check states on correction nodes

        // split pickups and deliveries
        let mut pickups = 0;
        let mut deliveries = 0;
        for stop in &correction.stops {
            let loc_quant = solution.location_quantity(stop.node);
            if loc_quant > 0 {
                pickups += loc_quant;
            } else {
                deliveries -= loc_quant;
            }
        }
        let mut quantity = route
            .available_cap_at_stop(insert_at - 1)
            .min(pickups)
            .min(deliveries);

        let quant_dist_factor;
        if dist_increase == 0.0 {
            quant_dist_factor = f32::INFINITY;
        } else {
            quant_dist_factor = quantity as f32 / dist_increase;
        }

        if quant_dist_factor > highest_quant_dist_factor {
            highest_quant_dist_factor = quant_dist_factor;
            best_position = insert_at;

            // modify correction
            let mut new_correction = correction.clone();
            new_correction.quantity = quantity;
            // split when there is one pickup or one delivery
            let m = new_correction.stops.len();
            if solution.location_quantity(new_correction.start) > 0 {
                // we have 1 pickup and 1 or more deliveries
                new_correction.stops[0].quantity = quantity;
                for idx in 1..m {
                    new_correction.stops[idx].quantity = -(quantity
                        .min(-solution.location_quantity(new_correction.stops[idx].node)));
                    quantity += new_correction.stops[idx].quantity;
                }
            } else {
                // we have 1 delivery and 1 or more pickups
                new_correction.stops[m - 1].quantity = -quantity;
                for idx in (0..m - 1).rev() {
                    new_correction.stops[idx].quantity =
                        quantity.min(solution.location_quantity(new_correction.stops[idx].node));
                    quantity -= new_correction.stops[idx].quantity;
                }
            }
            best_correction = new_correction;
            best_dist_increase = dist_increase;
            insertion_found = true;
        }
    }

    if insertion_found {
        return Some(InsertionInfo {
            quant_dist_factor: highest_quant_dist_factor,
            dist_increase: best_dist_increase,
            vehicle: route.vehicle(),
            insert_at: best_position,
            correction: best_correction,
        });
    }

    None
}

fn apply_insertion(solution: &mut Solution, info: &InsertionInfo) {
    solution.set_range(
        info.vehicle,
        solution.route(info.vehicle).range() - info.dist_increase,
    );
    let correction = &info.correction;
    for (offset, stop) in correction.stops.iter().enumerate() {
        let idx = info.insert_at + offset;
        solution.insert_in_path(info.vehicle, idx, stop.node, stop.quantity);
        if stop.quantity > 0 {
            solution.remove_quantity(stop.node, stop.quantity);
        } else {
            solution.add_quantity(stop.node, -stop.quantity);
        }
    }

    post_process(solution, info.vehicle);
}

struct Reserve {
    reserve_locs: Vec<i32>, // how much pick up reserve we have
    changes: Vec<i32>, // what needs to be changed on route and by how much (consequntly in solution)
    reserve: i32,
}
/// goes through route of given vehicle and tries to move additional
/// cargo
fn post_process(solution: &mut Solution, veh: usize) {
    let mut route = solution.route(veh);
    let veh_cap = route.capacity();
    let n = route.num_stops();
    let mut reserve = Reserve {
        reserve_locs: vec![0; n],
        changes: vec![0; n],
        reserve: 0,
    };
    let changes = route.changes();
    let mut location_quantities = solution.location_quantities();
    for idx in 1..n {
        let loc = route.stop_at_idx(idx);
        assert!(
            route.change(idx) * solution.location_quantity(loc) >= 0,
            "route change {} at idx {} has wrong sign for location quantity {}",
            route.change(idx),
            idx,
            solution.location_quantity(loc)
        );
    }
    for idx in 1..n {
        route = solution.route(veh);
        let loc = route.stop_at_idx(idx);
        // as usually split based on quantity
        if route.change(idx) > 0 {
            let potential_pickup = route
                .available_cap_at_stop(idx)
                .min(location_quantities[loc]);
            reserve.reserve =
                (potential_pickup + reserve.reserve).min(route.available_cap_at_stop(idx));
            reserve.reserve_locs[idx] = potential_pickup;
            location_quantities[loc] -= potential_pickup;
            debug_assert!(
                reserve.reserve >= 0,
                "{} {} {} {}",
                reserve.reserve,
                potential_pickup,
                route.available_cap_at_stop(idx),
                solution.location_quantity(loc)
            );
            debug_assert!(potential_pickup <= solution.location_quantity(loc));
            debug_assert!(reserve.reserve <= veh_cap);
            debug_assert!(reserve.reserve >= reserve.reserve_locs[idx]);
        } else if route.change(idx) < 0 {
            if reserve.reserve == 0 {
                continue;
            }
            let mut potential_delivery = (-solution.location_quantity(loc)).min(reserve.reserve);
            // fill changes
            if potential_delivery == 0 {
                continue;
            }
            reserve.changes[idx] = -potential_delivery; // will be changed once 
            for rev_idx in (1..idx).rev() {
                let change = potential_delivery.min(reserve.reserve_locs[rev_idx]);
                reserve.changes[rev_idx] += change; // could be changed multiple times
                reserve.reserve -= change;
                reserve.reserve_locs[rev_idx] -= change;
                potential_delivery -= change;
                if potential_delivery == 0 {
                    break;
                }
            }

            debug_assert!(potential_delivery == 0, "potential delivery is not 0");

            // apply changes
            for (idx, change) in reserve.changes.iter().enumerate() {
                if *change != 0 {
                    solution.add_stop_value(veh, idx, *change);
                }
            }

            debug_assert!(
                solution.location_quantity(loc) <= 0,
                "delivery location should stay non-positive after post_process"
            );

            reserve.changes.fill(0);
        }
    }
    let route = solution.route(veh);
    for idx in 1..n {
        let loc = route.stop_at_idx(idx);
        assert!(
            route.change(idx) * solution.location_quantity(loc) >= 0,
            "1 route change {} at idx {} has wrong sign for location quantity {},\n{:?}, \n{:?}, \n{:?}",
            route.change(idx),
            idx,
            solution.location_quantity(loc),
            changes,
            route.changes(),
            route.stops(),
        );
    }
}

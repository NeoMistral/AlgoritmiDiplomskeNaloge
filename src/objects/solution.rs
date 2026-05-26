use std::{
    fmt,
    fs::File,
    io::{self, Write},
    path::Path,
};

use crate::objects::problem::Problem;

#[derive(Clone)]
pub struct Solution {
    routes: Vec<Route>,
    location_quantities: Vec<i32>, // helper vector that tracks states
    pub distance: f32,
    pub cargo_moved: u32,
}

impl Solution {
    pub fn new(caps: &[i32], ranges: &[f32], starts: &[usize], quants: &[i32]) -> Self {
        assert_eq!(caps.len(), ranges.len(), "caps and ranges must match");
        assert_eq!(caps.len(), starts.len(), "caps and starts must match");

        let num_vehicles = caps.len();

        // Create routes
        let mut routes = Vec::with_capacity(num_vehicles);
        for v in 0..num_vehicles {
            routes.push(Route::new(v, caps[v], ranges[v], starts[v]));
        }

        Self {
            routes,
            location_quantities: quants.to_vec(),
            distance: 0.0,
            cargo_moved: 0,
        }
    }

    pub fn route(&self, vehicle: usize) -> &Route {
        &self.routes[vehicle]
    }

    pub fn routes_len(&self) -> usize {
        self.routes.len()
    }

    pub fn location_quantity(&self, loc: usize) -> i32 {
        return self.location_quantities[loc];
    }

    pub fn location_quantities(&self) -> Vec<i32> {
        return self.location_quantities.clone();
    }

    pub fn add_quantity(&mut self, loc: usize, quant: i32) {
        self.location_quantities[loc] += quant;
    }

    pub fn remove_quantity(&mut self, loc: usize, quant: i32) {
        self.location_quantities[loc] -= quant;
    }

    pub fn add_to_path(&mut self, veh: usize, loc: usize, change: i32) {
        self.routes[veh].add_stop_at_end(loc, change);
    }

    pub fn insert_in_path(&mut self, veh: usize, pos: usize, loc: usize, change: i32) {
        self.routes[veh].insert_stop(pos, loc, change);
    }

    // modify stop value
    pub fn modify_stop(&mut self, veh: usize, loc_in_route: usize, new_change: i32) {
        self.location_quantities[self.routes[veh].stops[loc_in_route]] +=
            self.routes[veh].changes[loc_in_route] - new_change;

        self.routes[veh].modify_stop(loc_in_route, new_change);
    }

    // add to existing stop value
    pub fn add_stop_value(&mut self, veh: usize, loc_in_route: usize, add: i32) {
        self.routes[veh].add_stop_value(loc_in_route, add);
        // update location quantity
        self.location_quantities[self.routes[veh].stops[loc_in_route]] -= add;
    }

    pub fn remove_stop(&mut self, veh: usize, loc_in_route: usize) {
        // update location quantity
        self.location_quantities[self.routes[veh].stops[loc_in_route]] +=
            self.routes[veh].changes[loc_in_route];
        self.routes[veh].remove_stop(loc_in_route);
    }

    pub fn set_range(&mut self, veh: usize, new_range: f32) {
        self.routes[veh].vehicle_range_left = new_range;
    }

    pub fn vehicle_locations(&self) -> Vec<usize> {
        let mut veh_locs = Vec::new();
        for route in &self.routes {
            veh_locs.push(route.last_stop());
        }
        return veh_locs;
    }

    pub fn longest_range(&self) -> f32 {
        self.routes
            .iter()
            .map(|r| r.vehicle_range_left)
            .fold(0.0_f32, f32::max)
    }

    pub fn num_of_used_routes(&self) -> i32 {
        let mut i = 0;
        for route in &self.routes {
            if route.num_stops() == 1 {
                i += 1;
            }
        }

        i
    }

    pub fn sorted_locations(&self) -> Vec<usize> {
        let mut ids: Vec<usize> = (0..self.location_quantities.len()).collect();

        // largest capacity first; tie-break by id for determinism
        ids.sort_by(|&a, &b| {
            self.location_quantities[b]
                .abs()
                .cmp(&self.location_quantities[a].abs())
                .then_with(|| a.cmp(&b))
        });

        ids
    }

    pub fn calculate_stats(&mut self) {
        self.distance = 0.0;
        self.cargo_moved = 0;

        for route in &self.routes {
            self.distance += route.vehicle_range - route.vehicle_range_left;

            self.cargo_moved += route
                .changes
                .iter()
                .filter(|&&c| c > 0)
                .map(|&c| c as u32)
                .sum::<u32>();
        }
    }

    pub fn export_with_problem_to_txt(
        &self,
        problem: &Problem,
        path: impl AsRef<Path>,
    ) -> io::Result<()> {
        let mut file = File::create(path)?;

        writeln!(file, "=== Solution ===")?;
        writeln!(file, "Total distance: {:.2}", self.distance)?;
        writeln!(file, "Cargo moved: {}", self.cargo_moved)?;
        writeln!(file, "Routes count: {}", self.routes.len())?;
        writeln!(
            file,
            "Location quantities left: {:?}",
            self.location_quantities
        )?;
        writeln!(file, "----------------")?;

        for (i, route) in self.routes.iter().enumerate() {
            writeln!(file, "Route {}:", i)?;
            writeln!(file, "Vehicle ID: {}", route.vehicle())?;
            writeln!(file, "Capacity: {}", route.capacity())?;
            writeln!(file, "Vehicle range: {}", route.vehicle_range())?;
            writeln!(file, "Range left: {}", route.range())?;

            for j in 0..route.num_stops() {
                let stop = route.stop_at_idx(j);
                let change = route.change(j);
                let avail = route.available_cap_at_stop(j);

                writeln!(
                    file,
                    "  stop {:>3}: loc={:<5} change={:<5} avail_cap={:<5}",
                    j, stop, change, avail
                )?;

                if j > 0 {
                    let prev = route.stop_at_idx(j - 1);
                    writeln!(
                        file,
                        "           dist from previous: {:.2}",
                        problem.dist(prev, stop)
                    )?;
                }
            }

            writeln!(file, "----------------")?;
        }

        Ok(())
    }

    pub fn sanity_check(&self, problem: &Problem) -> Result<(), String> {
        let eps_dist: f32 = 1e-1;
        let eps_range: f32 = 1e-1;

        // Basic sizes
        if self.routes.len() != problem.num_vehicles() {
            return Err(format!(
                "routes.len() ({}) != problem.num_vehicles() ({})",
                self.routes.len(),
                problem.num_vehicles()
            ));
        }
        if self.location_quantities.len() != problem.num_locations() {
            return Err(format!(
                "location_quantities.len() ({}) != problem.num_locations() ({})",
                self.location_quantities.len(),
                problem.num_locations()
            ));
        }

        // Recompute quantities from scratch:
        // start with original quantities from problem
        let mut recomputed_quants: Vec<i32> = problem.locations_quantities().to_vec();

        let mut recomputed_total_distance: f32 = 0.0;
        let mut recomputed_cargo_moved: u32 = 0;
        let mut pick_and_drop: i32 = 0;

        for (v, route) in self.routes.iter().enumerate() {
            // Check vehicle fields match the problem (optional but very useful)
            if route.vehicle != v {
                return Err(format!(
                    "route index {} has route.vehicle = {}",
                    v, route.vehicle
                ));
            }
            if route.vehicle_capacity != problem.vehicle_capacity(v) {
                return Err(format!(
                    "route {} capacity ({}) != problem capacity ({})",
                    v,
                    route.vehicle_capacity,
                    problem.vehicle_capacity(v)
                ));
            }

            // Vector length consistency
            let nstops = route.stops.len();
            if route.changes.len() != nstops || route.available_cap_at_stop.len() != nstops {
                return Err(format!(
                    "route {} inconsistent lengths: stops={}, changes={}, available_cap_at_stop={}",
                    v,
                    nstops,
                    route.changes.len(),
                    route.available_cap_at_stop.len()
                ));
            }
            if nstops == 0 {
                return Err(format!(
                    "route {} has 0 stops (should at least contain start)",
                    v
                ));
            }

            // Starts at correct depot/start
            let expected_start = problem.vehicle_start(v);
            if route.stops[0] != expected_start {
                return Err(format!(
                    "route {} starts at {}, expected {}",
                    v, route.stops[0], expected_start
                ));
            }

            // changes[0] is usually 0 for start (optional rule)
            if route.changes[0] != 0 {
                return Err(format!(
                    "route {} changes[0] is {}, expected 0 at start",
                    v, route.changes[0]
                ));
            }

            // Recompute available capacity from changes and compare
            let cap = route.vehicle_capacity;

            // available_cap_at_stop[0] should be cap
            if route.available_cap_at_stop[0] != cap {
                return Err(format!(
                    "route {} available_cap_at_stop[0] = {}, expected {}",
                    v, route.available_cap_at_stop[0], cap
                ));
            }

            // Validate stops indices + apply changes to recomputed_quants
            for i in 0..nstops {
                let loc = route.stops[i];
                if loc >= problem.num_locations() {
                    return Err(format!(
                        "route {} stop index out of bounds at position {}: loc={} (num_locations={})",
                        v,
                        i,
                        loc,
                        problem.num_locations()
                    ));
                }

                // Apply change to recomputed quantities.
                // If vehicle picks up (+), location quantity should decrease (goods removed from location)
                // If vehicle delivers (-), location quantity should increase (goods added to location)
                // That means: new_loc_quant = old_loc_quant - change
                let change = route.changes[i];
                pick_and_drop += change;
                recomputed_quants[loc] -= change;

                let original = problem.locations_quantities()[loc];
                let new = recomputed_quants[loc];

                if original >= 0 && new < 0 {
                    return Err(format!(
                        "location {} flipped from positive to negative: {} -> {}",
                        loc, original, new
                    ));
                }

                if original <= 0 && new > 0 {
                    return Err(format!(
                        "location {} flipped from negative to positive: {} -> {}",
                        loc, original, new
                    ));
                }

                // Cargo moved accounting (pick a definition):
                // Here: count pickups only (positive changes)
                if change > 0 {
                    recomputed_cargo_moved = recomputed_cargo_moved.saturating_add(change as u32);
                }

                // Check available capacity recomputation
                if i > 0 {
                    let expected_avail = route.available_cap_at_stop[i - 1] - route.changes[i];
                    if route.available_cap_at_stop[i] != expected_avail {
                        return Err(format!(
                            "route {} available_cap_at_stop[{}] = {}, expected {}",
                            v, i, route.available_cap_at_stop[i], expected_avail
                        ));
                    }
                }

                // available capacity must be within [0, cap]
                let avail = route.available_cap_at_stop[i];
                if avail < 0 {
                    return Err(format!(
                        "route {} negative available capacity at stop {}: {}",
                        v, i, avail
                    ));
                }
                if avail > cap {
                    return Err(format!(
                        "route {} available capacity exceeds cap at stop {}: {} > {}",
                        v, i, avail, cap
                    ));
                }
            }

            // Recompute route distance and range usage
            let mut route_distance: f32 = 0.0;
            for i in 1..nstops {
                let a = route.stops[i - 1];
                let b = route.stops[i];
                let d = problem.dist(a, b);
                route_distance += d;
            }
            recomputed_total_distance += route_distance;

            // Check range left matches expected (if you treat route.vehicle_range as "range left")
            let initial_range = problem.vehicle_range(v);
            let expected_range_left = initial_range - route_distance;

            if !route.vehicle_range_left.is_finite() {
                return Err(format!(
                    "route {} has non-finite range left {}",
                    v, route.vehicle_range
                ));
            }
            if route.vehicle_range_left < -eps_range {
                return Err(format!(
                    "route {} range left is negative: {}",
                    v, route.vehicle_range_left
                ));
            }
            if (route.vehicle_range_left - expected_range_left).abs() > 1e-2 {
                return Err(format!(
                    "route {} range left mismatch: stored={}, expected≈{} (initial={} - dist={})",
                    v, route.vehicle_range_left, expected_range_left, initial_range, route_distance
                ));
            }
            if pick_and_drop != 0 {
                return Err(format!(
                    "route pickups and droppofs do not match. End value: {}",
                    pick_and_drop
                ));
            }
        }

        // Check location quantities vector matches recomputed
        for loc in 0..problem.num_locations() {
            if self.location_quantities[loc] != recomputed_quants[loc] {
                return Err(format!(
                    "location_quantities[{}] = {}, expected {}",
                    loc, self.location_quantities[loc], recomputed_quants[loc]
                ));
            }
        }

        if (self.distance - recomputed_total_distance).abs() > eps_dist {
            return Err(format!(
                "solution distance mismatch: stored={}, expected≈{}",
                self.distance, recomputed_total_distance
            ));
        }

        // Check cargo moved matches (based on definition used above)
        if self.cargo_moved != recomputed_cargo_moved {
            return Err(format!(
                "cargo_moved mismatch: stored={}, expected={}",
                self.cargo_moved, recomputed_cargo_moved
            ));
        }

        Ok(())
    }

    pub fn display_verbose(&self) -> impl fmt::Display + '_ {
        struct Verbose<'a>(&'a Solution);

        impl fmt::Display for Verbose<'_> {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                let s = self.0;
                writeln!(f, "=== Solution ===")?;
                writeln!(f, "Total distance: {:.2}", s.distance)?;
                writeln!(f, "Cargo moved: {}", s.cargo_moved)?;
                writeln!(f, "Routes count: {}", s.routes.len())?;
                writeln!(f, "----------------")?;
                for (i, route) in s.routes.iter().enumerate() {
                    writeln!(f, "Route {}:", i)?;
                    writeln!(f, "{route}")?;
                }
                Ok(())
            }
        }

        Verbose(self)
    }
}

impl fmt::Display for Solution {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "[Solution] distance: {:.2}  cargo: {}  routes: {}",
            self.distance,
            self.cargo_moved,
            self.routes.len()
        )
    }
}

#[derive(Clone)]
pub struct Route {
    vehicle: usize,
    vehicle_capacity: i32,
    vehicle_range: f32,
    vehicle_range_left: f32,
    stops: Vec<usize>,               // stop ids with start location
    changes: Vec<i32>,               // change of load at stop (- delivery, + pickup)
    available_cap_at_stop: Vec<i32>, // how much cargo can it pick up
}

impl Route {
    pub fn new(vehicle: usize, cap: i32, range: f32, start: usize) -> Self {
        Self {
            vehicle,
            vehicle_capacity: cap,
            vehicle_range: range,
            vehicle_range_left: range,
            stops: vec![start],
            changes: vec![0],
            available_cap_at_stop: vec![cap as i32],
        }
    }

    pub fn change(&self, pos: usize) -> i32 {
        self.changes[pos]
    }

    pub fn changes(&self) -> Vec<i32> {
        self.changes.clone()
    }

    pub fn stops(&self) -> Vec<usize> {
        self.stops.clone()
    }

    pub fn vehicle(&self) -> usize {
        self.vehicle
    }

    pub fn available_cap_at_stop(&self, loc: usize) -> i32 {
        self.available_cap_at_stop[loc]
    }

    pub fn add_stop_at_end(&mut self, stop: usize, change: i32) {
        self.stops.push(stop);
        self.changes.push(change);

        let prev = *self.available_cap_at_stop.last().unwrap();
        self.available_cap_at_stop.push(prev - change);
    }

    pub fn insert_stop(&mut self, pos: usize, stop: usize, change: i32) {
        self.stops.insert(pos, stop);
        self.changes.insert(pos, change);

        // recompute available cap from pos onward
        let start_cap = if pos == 0 {
            self.vehicle_capacity
        } else {
            self.available_cap_at_stop[pos - 1]
        };

        self.available_cap_at_stop.insert(pos, start_cap - change);

        for i in (pos + 1)..self.stops.len() {
            self.available_cap_at_stop[i] = self.available_cap_at_stop[i - 1] - self.changes[i];
        }
    }

    pub fn modify_stop(&mut self, pos: usize, new_change: i32) {
        self.changes[pos] = new_change;
        // update available capacities
        for i in pos..self.stops.len() {
            self.available_cap_at_stop[i] = self.available_cap_at_stop[i - 1] - self.changes[i];
        }
    }

    pub fn add_stop_value(&mut self, loc_in_route: usize, add: i32) {
        self.changes[loc_in_route] += add;
        // update available capacities
        for i in loc_in_route..self.stops.len() {
            self.available_cap_at_stop[i] = self.available_cap_at_stop[i - 1] - self.changes[i];
        }
    }

    pub fn remove_stop(&mut self, loc_in_route: usize) {
        self.stops.remove(loc_in_route);
        self.changes.remove(loc_in_route);
        self.available_cap_at_stop.remove(loc_in_route);
        for i in loc_in_route..self.stops.len() {
            self.available_cap_at_stop[i] = self.available_cap_at_stop[i - 1] - self.changes[i];
        }
    }

    pub fn stop_at_idx(&self, idx: usize) -> usize {
        self.stops[idx]
    }

    pub fn last_stop(&self) -> usize {
        *self.stops.last().unwrap()
    }

    pub fn vehicle_range(&self) -> f32 {
        self.vehicle_range
    }

    pub fn range(&self) -> f32 {
        self.vehicle_range_left
    }

    pub fn capacity(&self) -> i32 {
        self.vehicle_capacity
    }

    pub fn num_stops(&self) -> usize {
        self.stops.len()
    }
}

impl fmt::Display for Route {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(f, "Vehicle ID: {}", self.vehicle)?;
        writeln!(f, "Capacity: {}", self.vehicle_capacity)?;
        writeln!(f, "Vehicle range: {}", self.vehicle_range)?;
        writeln!(f, "Range left: {}", self.vehicle_range_left)?;
        writeln!(f, "Stops: {:?}", self.stops)?;
        writeln!(f, "Load changes: {:?}", self.changes)?;
        writeln!(
            f,
            "Available capacity at stops: {:?}",
            self.available_cap_at_stop
        )
    }
}

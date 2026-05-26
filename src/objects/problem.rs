use std::{cmp::Ordering, error::Error, fmt, fs, path::Path};

use crate::utils::process_data::{
    read_locations, read_matrix, read_vehicles, write_coords, write_locations, write_matrix,
    write_vehicles,
};

pub struct Problem {
    num_locations: usize, // number of stops, stops are accessed in vectors by index 0 to num_stops
    locations_quantities: Vec<i32>, // quantity on location
    num_vehicles: usize, // number of vehicles, vehicles are accessed in vectors by index 0 to num_vehicles
    vehicle_start: Vec<usize>, // start locations of vehicles
    vehicle_capacities: Vec<i32>, // vehicle capacities
    vehicle_range: Vec<f32>, // vehicle ranges
    distance_matrix: DistMat,
    precomputed_sorted_neighbours: Vec<Vec<(usize, f32)>>,
    pub location_coordinates: Vec<(f32, f32)>,
}

impl Problem {
    fn new(
        quants: Vec<i32>,
        starts: Vec<usize>,
        caps: Vec<i32>,
        ranges: Vec<f32>,
        dist_mat: DistMat,
        coords: Vec<(f32, f32)>,
    ) -> Result<Self, String> {
        let mut problem = Self {
            num_locations: quants.len(),
            locations_quantities: quants,
            num_vehicles: caps.len(),
            vehicle_start: starts,
            vehicle_capacities: caps,
            vehicle_range: ranges,
            distance_matrix: dist_mat,
            precomputed_sorted_neighbours: Vec::new(),
            location_coordinates: coords,
        };
        problem.precompute_sorted_neighbours();
        problem.sanity_check()?;
        Ok(problem)
    }

    fn sanity_check(&self) -> Result<(), String> {
        // Basic sizes
        if self.num_locations == 0 {
            return Err("num_locations must be > 0".to_string());
        }
        if self.locations_quantities.len() != self.num_locations {
            return Err(format!(
                "locations_quantities length ({}) != num_locations ({})",
                self.locations_quantities.len(),
                self.num_locations
            ));
        }

        if self.num_vehicles == 0 {
            return Err("num_vehicles must be > 0".to_string());
        }
        if self.vehicle_start.len() != self.num_vehicles {
            return Err(format!(
                "vehicle_start length ({}) != num_vehicles ({})",
                self.vehicle_start.len(),
                self.num_vehicles
            ));
        }
        if self.vehicle_capacities.len() != self.num_vehicles {
            return Err(format!(
                "vehicle_capacities length ({}) != num_vehicles ({})",
                self.vehicle_capacities.len(),
                self.num_vehicles
            ));
        }
        if self.vehicle_range.len() != self.num_vehicles {
            return Err(format!(
                "vehicle_range length ({}) != num_vehicles ({})",
                self.vehicle_range.len(),
                self.num_vehicles
            ));
        }

        // Vehicle starts in bounds + capacities/ranges ok
        for (i, &start) in self.vehicle_start.iter().enumerate() {
            if start >= self.num_locations {
                return Err(format!(
                    "vehicle_start[{}] = {} out of bounds (num_locations = {})",
                    i, start, self.num_locations
                ));
            }
        }
        for (i, &cap) in self.vehicle_capacities.iter().enumerate() {
            if cap <= 0 {
                return Err(format!(
                    "vehicle_capacities[{}] must be > 0, got {}",
                    i, cap
                ));
            }
        }
        for (i, &range) in self.vehicle_range.iter().enumerate() {
            if !range.is_finite() || range <= 0.0 {
                return Err(format!(
                    "vehicle_range[{}] must be finite and > 0, got {}",
                    i, range
                ));
            }
        }

        // Distance matrix shape + values
        // Adjust these two lines depending on what DistMat actually is.
        let n = self.num_locations;

        // If DistMat is Vec<Vec<f32>>:
        // if self.distance_matrix.len() != n { ... }
        // for r in 0..n { if self.distance_matrix[r].len() != n { ... } }

        // I'll write it as if DistMat behaves like Vec<Vec<f32>>:
        if self.distance_matrix.n != n {
            return Err(format!(
                "distance_matrix row count ({}) != num_locations ({})",
                self.distance_matrix.n, n
            ));
        }
        for r in 0..n {
            for c in 0..n {
                let d = self.distance_matrix.get(r, c);
                if !d.is_finite() {
                    return Err(format!(
                        "distance_matrix[{}][{}] is not finite: {}",
                        r, c, d
                    ));
                }
                if d < 0.0 {
                    return Err(format!("distance_matrix[{}][{}] is negative: {}", r, c, d));
                }
            }
        }

        // Optional: diagonal should be 0 (tolerant)
        let eps = 1e-6_f32;
        for i in 0..n {
            let d = self.distance_matrix.get(i, i);
            if (d - 0.0).abs() > eps {
                return Err(format!(
                    "distance_matrix[{}][{}] expected ~0, got {}",
                    i, i, d
                ));
            }
        }

        // Optional: neighbours precompute shape (if you rely on it)
        if !self.precomputed_sorted_neighbours.is_empty()
            && self.precomputed_sorted_neighbours.len() != n
        {
            return Err(format!(
                "precomputed_sorted_neighbours len ({}) != num_locations ({})",
                self.precomputed_sorted_neighbours.len(),
                n
            ));
        }

        Ok(())
    }

    pub fn num_locations(&self) -> usize {
        self.num_locations
    }

    pub fn num_vehicles(&self) -> usize {
        self.num_vehicles
    }

    pub fn dist(&self, from: usize, to: usize) -> f32 {
        return self.distance_matrix.get(from, to);
    }

    pub fn locations_quantities(&self) -> &[i32] {
        &self.locations_quantities
    }

    pub fn vehicle_starts(&self) -> &[usize] {
        &self.vehicle_start
    }

    pub fn vehicle_start(&self, v: usize) -> usize {
        self.vehicle_start[v]
    }

    pub fn vehicle_capacities(&self) -> &[i32] {
        &self.vehicle_capacities
    }

    pub fn vehicle_capacity(&self, v: usize) -> i32 {
        self.vehicle_capacities[v]
    }

    pub fn lowest_capacity(&self) -> i32 {
        self.vehicle_capacities.iter().copied().min().unwrap_or(0)
    }

    pub fn vehicle_ranges(&self) -> &[f32] {
        &self.vehicle_range
    }

    pub fn vehicle_range(&self, v: usize) -> f32 {
        self.vehicle_range[v]
    }

    pub fn on_the_way(&self, from: usize, to: usize) -> Vec<(usize, f32)> {
        let dist = self.dist(from, to);

        let mut out: Vec<(usize, f32)> = self
            .neighbours(from, dist)
            .into_iter()
            .filter_map(|i| {
                let r = self.dist(i, to);
                if r < dist {
                    Some((i, r + self.dist(from, i)))
                } else {
                    None
                }
            })
            .collect();

        out.sort_unstable_by(|a, b| a.1.total_cmp(&b.1));
        out
    }

    pub fn sorted_vehicles(&self) -> Vec<usize> {
        let mut ids: Vec<usize> = (0..self.num_vehicles).collect();

        // largest capacity first; tie-break by id for determinism
        ids.sort_by(|&a, &b| {
            self.vehicle_capacities[b]
                .cmp(&self.vehicle_capacities[a])
                .then_with(|| a.cmp(&b))
        });

        ids
    }

    pub fn sorted_locations(&self) -> Vec<usize> {
        let mut ids: Vec<usize> = (0..self.num_locations).collect();

        // largest capacity first; tie-break by id for determinism
        ids.sort_by(|&a, &b| {
            self.locations_quantities[b]
                .abs()
                .cmp(&self.locations_quantities[a].abs())
                .then_with(|| a.cmp(&b))
        });

        ids
    }

    /// For each i: a vector of (j, dist(i,j)) sorted by dist asc.
    pub fn precompute_sorted_neighbours(&mut self) {
        let n = self.num_locations;
        let mut all: Vec<Vec<(usize, f32)>> = Vec::with_capacity(n);

        for i in 0..n {
            let mut row: Vec<(usize, f32)> = (0..n)
                .map(|j| (j, self.distance_matrix.get(i, j)))
                .collect();

            row.sort_by(|(a_idx, a_d), (b_idx, b_d)| {
                a_d.partial_cmp(b_d)
                    .unwrap_or(Ordering::Equal)
                    .then_with(|| a_idx.cmp(b_idx))
            });

            all.push(row);
        }

        self.precomputed_sorted_neighbours = all;
    }

    /// Query using a precomputed sorted list for `location`.
    pub fn neighbours(&self, loc: usize, max_dist: f32) -> Vec<usize> {
        let sorted = self.precomputed_sorted_neighbours[loc].clone();
        // upper_bound: first index with dist > max_dist
        let cutoff = sorted.partition_point(|&(_, d)| d <= max_dist);
        sorted[..cutoff].iter().map(|&(j, _)| j).collect()
    }

    // sorted vector of vehicle ids (0..num_vehicles) by distance to `location`
    // vehicles_locs[v] is the current location (node index) of vehicle v
    pub fn closest_vehicles(&self, location: usize, vehicles_locs: &[usize]) -> Vec<usize> {
        assert_eq!(
            vehicles_locs.len(),
            self.num_vehicles,
            "vehicles_locs must have length num_vehicles"
        );

        let mut veh: Vec<(usize, f32)> = (0..self.num_vehicles)
            .map(|v| {
                let from = vehicles_locs[v];
                let d = self.distance_matrix.get(from, location);
                (v, d)
            })
            .collect();

        veh.sort_by(|(a_id, a_d), (b_id, b_d)| {
            a_d.partial_cmp(b_d)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a_id.cmp(b_id))
        });

        veh.into_iter().map(|(v, _)| v).collect()
    }

    /// Write the problem to the three text files expected by
    /// `read_locations`, `read_vehicles`, and `read_matrix`.
    ///
    /// `dir` is created if it does not exist.
    /// File names are fixed: `locations.txt`, `vehicles.txt`, `matrix.txt`.
    pub fn save_to_files(&self, dir: impl AsRef<Path>) -> Result<(), Box<dyn Error>> {
        let dir = dir.as_ref();
        fs::create_dir_all(dir)?;

        write_locations(self, dir)?;
        write_vehicles(self, dir)?;
        write_matrix(self, dir)?;
        write_coords(self, dir)?;

        Ok(())
    }

    /// Load from three txt files:
    /// - locations: 1 column of i32 quantities
    /// - vehicles: 2 columns: start(u32), capacity(i32)
    /// - matrix: n x n of f32
    pub fn from_files<P: AsRef<Path>>(
        locations_path: P,
        vehicles_path: P,
        matrix_path: P,
    ) -> Result<Self, Box<dyn Error>> {
        let quants = read_locations(locations_path)?;
        if quants.is_empty() {
            return Err("locations file is empty".into());
        }

        let n = quants.len();

        let (starts, caps, ranges) = read_vehicles(vehicles_path, n)?;
        let dist_mat = read_matrix(matrix_path, n)?;

        Ok(Self::new(
            quants,
            starts,
            caps,
            ranges,
            dist_mat,
            Vec::new(),
        )?)
    }

    pub fn from_raw(
        quants: Vec<i32>,
        starts: Vec<usize>,
        caps: Vec<i32>,
        ranges: Vec<f32>,
        dist_mat: DistMat,
        coords: Vec<(f32, f32)>,
    ) -> Result<Self, String> {
        Self::new(quants, starts, caps, ranges, dist_mat, coords)
    }
}

impl fmt::Display for Problem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(f, "Problem:")?;
        writeln!(f, "  Locations: {}", self.num_locations)?;
        writeln!(f, "  Quantities: {:?}", self.locations_quantities)?;
        writeln!(f, "  Vehicles: {}", self.num_vehicles)?;
        writeln!(f, "  Vehicle starts: {:?}", self.vehicle_start)?;
        writeln!(f, "  Vehicle capacities: {:?}", self.vehicle_capacities)?;
        writeln!(f, "  Vehicle ranges: {:?}", self.vehicle_range)?;
        writeln!(f, "  Distance matrix size: {}", self.distance_matrix.n)?;
        Ok(())
    }
}

#[derive(Clone, Debug)]
pub struct DistMat {
    n: usize,
    data: Vec<f32>, // or i32, u32, etc.
}

impl DistMat {
    pub fn new(n: usize, init: f32) -> Self {
        Self {
            n,
            data: vec![init; n * n],
        }
    }

    #[inline]
    fn idx(&self, i: usize, j: usize) -> usize {
        i * self.n + j
    }

    pub fn get(&self, i: usize, j: usize) -> f32 {
        self.data[self.idx(i, j)]
    }

    pub fn set(&mut self, i: usize, j: usize, v: f32) {
        let k = self.idx(i, j);
        self.data[k] = v;
    }
}

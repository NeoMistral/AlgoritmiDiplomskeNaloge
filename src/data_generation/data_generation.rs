use rand::Rng;
use rand::seq::SliceRandom;

use crate::objects::problem::{DistMat, Problem};

// ─────────────────────────────────────────────
//  Public config structs
// ─────────────────────────────────────────────

/// How locations are spatially distributed.
#[derive(Debug, Clone)]
pub enum SpatialMode {
    /// Uniformly random within [0, area_size] x [0, area_size].
    Linear,

    /// Locations are drawn from a fixed number of Gaussian clusters.
    Clustered {
        num_clusters: usize,
        /// Std-dev of each cluster (in the same units as area_size).
        spread: f32,
        /// If true, all locations in a cluster share the same sign of quantity.
        /// Positive clusters alternate with negative ones.
        sign_by_cluster: bool,
    },
}

/// Controls the total supply / demand balance.
#[derive(Debug, Clone)]
pub enum BalanceMode {
    /// Try to match positive sum ≈ negative sum (balanced problem).
    Balanced,
    /// Total supply exceeds total demand by roughly `excess_ratio` (>1.0 means more supply).
    ExcessSupply { excess_ratio: f32 },
    /// Total demand exceeds total supply by roughly `excess_ratio` (>1.0 means more demand).
    ExcessDemand { excess_ratio: f32 },
}

#[derive(Debug, Clone)]
pub struct GeneratorConfig {
    // ── Spatial ──────────────────────────────
    pub spatial_mode: SpatialMode,
    /// Side length of the square arena.
    pub area_size: f32,

    // ── Locations ────────────────────────────
    pub num_locations: usize,
    /// Fraction of locations that are sources (positive quantity).
    /// The rest are sinks (negative).  0.5 = equal split.
    pub positive_fraction: f32,
    /// Range for absolute quantity values drawn uniformly from
    /// [quantity_range.0, quantity_range.1].
    pub quantity_range: (i32, i32),
    /// Scale applied to the positive side to hit the desired balance.
    pub balance_mode: BalanceMode,

    // ── Vehicles ─────────────────────────────
    pub num_vehicles: usize,
    pub capacity_range: (i32, i32),
    /// Vehicle range (max distance).  If None, set to 2 * diagonal of arena.
    pub vehicle_range: Option<(f32, f32)>,
    /// If true vehicles start at random locations, otherwise all at location 0.
    pub random_starts: bool,
}

impl Default for GeneratorConfig {
    fn default() -> Self {
        Self {
            spatial_mode: SpatialMode::Linear,
            area_size: 100.0,
            num_locations: 20,
            positive_fraction: 0.5,
            quantity_range: (1, 20),
            balance_mode: BalanceMode::Balanced,
            num_vehicles: 3,
            capacity_range: (10, 30),
            vehicle_range: None,
            random_starts: true,
        }
    }
}

// ─────────────────────────────────────────────
//  Entry point
// ─────────────────────────────────────────────

/// Generate a random `Problem` according to `config`.
/// Returns the Problem together with the raw 2-D coordinates so the caller
/// can visualise / debug the layout.
pub fn generate_random_problem<R: Rng>(
    cfg: &GeneratorConfig,
    rng: &mut R,
) -> Result<Problem, String> {
    if cfg.num_locations == 0 {
        return Err("num_locations must be > 0".into());
    }
    if cfg.num_vehicles == 0 {
        return Err("num_vehicles must be > 0".into());
    }
    if cfg.positive_fraction <= 0.0 || cfg.positive_fraction >= 1.0 {
        return Err("positive_fraction must be in (0, 1)".into());
    }
    if cfg.quantity_range.0 <= 0 || cfg.quantity_range.0 > cfg.quantity_range.1 {
        return Err("quantity_range must satisfy 0 < lo <= hi".into());
    }
    if cfg.capacity_range.0 <= 0 || cfg.capacity_range.0 > cfg.capacity_range.1 {
        return Err("capacity_range must satisfy 0 < lo <= hi".into());
    }

    // 1. Generate 2-D coordinates
    let (coords, cluster) = generate_coords(cfg, rng);

    // 2. Build Euclidean distance matrix
    let n = cfg.num_locations;
    let dist_mat = build_dist_matrix(&coords, n);

    // 3. Generate quantities
    let quantities = generate_quantities(cfg, rng, &cluster);

    // 4. Generate vehicles
    let (starts, caps, ranges) = generate_vehicles(cfg, rng, n);

    // 5. Assemble Problem
    let problem = Problem::from_raw(quantities, starts, caps, ranges, dist_mat, coords)
        .map_err(|e| format!("Problem::from_raw failed: {e}"))?;

    Ok(problem)
}

// ─────────────────────────────────────────────
//  Coordinate generation  (returns coords + cluster index per point)
// ─────────────────────────────────────────────

fn generate_coords<R: Rng>(cfg: &GeneratorConfig, rng: &mut R) -> (Vec<(f32, f32)>, Vec<usize>) {
    let n = cfg.num_locations;
    match &cfg.spatial_mode {
        SpatialMode::Linear => {
            let coords = (0..n)
                .map(|_| {
                    (
                        rng.gen_range(0.0..cfg.area_size),
                        rng.gen_range(0.0..cfg.area_size),
                    )
                })
                .collect();
            // Cluster index is meaningless for Linear mode; use 0 for everyone.
            let cluster_ids = vec![0usize; n];
            (coords, cluster_ids)
        }

        SpatialMode::Clustered {
            num_clusters,
            spread,
            ..
        } => {
            let k = (*num_clusters).max(1);
            // Use spread as the margin so centres are always reachable.
            let margin = spread.min(cfg.area_size / 4.0);

            let centres: Vec<(f32, f32)> = (0..k)
                .map(|_| {
                    (
                        rng.gen_range(margin..(cfg.area_size - margin)),
                        rng.gen_range(margin..(cfg.area_size - margin)),
                    )
                })
                .collect();

            let mut coords = Vec::with_capacity(n);
            let mut cluster_ids = Vec::with_capacity(n);

            for _ in 0..n {
                // Pick a cluster and remember which one.
                let c_idx = rng.gen_range(0..k);
                let c = centres[c_idx];

                // Uniform-disk sampling (Box–Muller would give Gaussian;
                // sqrt of uniform U gives uniform area density in a disk).
                let angle = rng.gen_range(0.0..std::f32::consts::TAU);
                let radius = rng.gen_range(0.0f32..1.0).sqrt() * *spread;

                // Clamp to arena so the distance matrix stays meaningful.
                let x = (c.0 + radius * angle.cos()).clamp(0.0, cfg.area_size);
                let y = (c.1 + radius * angle.sin()).clamp(0.0, cfg.area_size);

                coords.push((x, y));
                cluster_ids.push(c_idx); // ← store actual cluster, not loop index
            }

            (coords, cluster_ids)
        }
    }
}

// ─────────────────────────────────────────────
//  Distance matrix
// ─────────────────────────────────────────────

fn build_dist_matrix(coords: &[(f32, f32)], n: usize) -> DistMat {
    let mut mat = DistMat::new(n, 0.0);
    for i in 0..n {
        for j in 0..n {
            if i != j {
                let dx = coords[i].0 - coords[j].0;
                let dy = coords[i].1 - coords[j].1;
                mat.set(i, j, ((dx * dx + dy * dy).sqrt() * 100.0).round() / 100.0);
            }
        }
    }
    mat
}

// ─────────────────────────────────────────────
//  Quantity generation
// ─────────────────────────────────────────────

fn generate_quantities<R: Rng>(
    cfg: &GeneratorConfig,
    rng: &mut R,
    cluster_ids: &[usize], // ← new parameter
) -> Vec<i32> {
    let n = cfg.num_locations;
    let num_positive = ((n as f32 * cfg.positive_fraction).round() as usize)
        .max(1)
        .min(n - 1);

    // Assign signs -------------------------------------------------------
    let signs: Vec<i32> = match &cfg.spatial_mode {
        SpatialMode::Clustered {
            sign_by_cluster: true,
            ..
        } => {
            // Use the *actual* cluster index that was recorded per point.
            cluster_ids
                .iter()
                .map(|&c_idx| if c_idx % 2 == 0 { 1 } else { -1 })
                .collect()
        }
        _ => {
            let mut signs: Vec<i32> = (0..n)
                .map(|i| if i < num_positive { 1 } else { -1 })
                .collect();
            signs.shuffle(rng);
            signs
        }
    };

    // Raw absolute quantities --------------------------------------------
    let mut raw: Vec<i32> = (0..n)
        .map(|_| rng.gen_range(cfg.quantity_range.0..=cfg.quantity_range.1))
        .collect();

    // Balance scaling on the positive side -------------------------------
    let scale = balance_scale(cfg);
    for i in 0..n {
        if signs[i] > 0 {
            raw[i] = ((raw[i] as f32 * scale).round() as i32).max(1);
        }
    }

    raw.iter().zip(signs.iter()).map(|(q, s)| q * s).collect()
}

/// Returns the multiplier applied to positive quantities to achieve the
/// requested balance.
fn balance_scale(cfg: &GeneratorConfig) -> f32 {
    match cfg.balance_mode {
        BalanceMode::Balanced => 1.0,
        BalanceMode::ExcessSupply { excess_ratio } => excess_ratio.max(1.0),
        BalanceMode::ExcessDemand { excess_ratio } => 1.0 / excess_ratio.max(1.0),
    }
}

// ─────────────────────────────────────────────
//  Vehicle generation
// ─────────────────────────────────────────────

fn generate_vehicles<R: Rng>(
    cfg: &GeneratorConfig,
    rng: &mut R,
    n: usize,
) -> (Vec<usize>, Vec<i32>, Vec<f32>) {
    let m = cfg.num_vehicles;

    let starts: Vec<usize> = if cfg.random_starts {
        (0..m).map(|_| rng.gen_range(0..n)).collect()
    } else {
        vec![0; m]
    };

    let caps: Vec<i32> = (0..m)
        .map(|_| rng.gen_range(cfg.capacity_range.0..=cfg.capacity_range.1))
        .collect();

    let default_range = cfg.area_size * 2.0_f32.sqrt() * 2.0; // 2 * diagonal
    let ranges: Vec<f32> = (0..m)
        .map(|_| match cfg.vehicle_range {
            Some((lo, hi)) => rng.gen_range(lo..=hi),
            None => default_range,
        })
        .collect();

    (starts, caps, ranges)
}

// ─────────────────────────────────────────────
//  Tests
// ─────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;
    use rand::SeedableRng;
    use rand::rngs::StdRng;

    fn seeded() -> StdRng {
        StdRng::seed_from_u64(42)
    }

    #[test]
    fn test_linear_balanced() {
        let cfg = GeneratorConfig::default();
        let p = generate_random_problem(&cfg, &mut seeded()).unwrap();
        assert_eq!(p.num_locations(), 20);
        assert_eq!(p.num_vehicles(), 3);
        assert_eq!(p.location_coordinates.len(), 20);
    }

    #[test]
    fn test_excess_supply() {
        let cfg = GeneratorConfig {
            balance_mode: BalanceMode::ExcessSupply { excess_ratio: 2.0 },
            num_locations: 100,
            ..Default::default()
        };
        let p = generate_random_problem(&cfg, &mut seeded()).unwrap();
        let qs = p.locations_quantities();
        let pos: i32 = qs.iter().filter(|&&q| q > 0).sum();
        let neg: i32 = qs.iter().filter(|&&q| q < 0).sum::<i32>().abs();
        // Supply should be roughly 2x demand
        let ratio = pos as f32 / neg as f32;
        assert!(ratio > 1.5 && ratio < 2.5, "ratio was {ratio}");
    }

    #[test]
    fn test_excess_demand() {
        let cfg = GeneratorConfig {
            balance_mode: BalanceMode::ExcessDemand { excess_ratio: 3.0 },
            num_locations: 100,
            ..Default::default()
        };
        let p = generate_random_problem(&cfg, &mut seeded()).unwrap();
        let qs = p.locations_quantities();
        let pos: i32 = qs.iter().filter(|&&q| q > 0).sum();
        let neg: i32 = qs.iter().filter(|&&q| q < 0).sum::<i32>().abs();
        let ratio = neg as f32 / pos as f32;
        assert!(ratio > 2.0 && ratio < 4.0, "ratio was {ratio}");
    }

    #[test]
    fn test_vehicle_range_respected() {
        let cfg = GeneratorConfig {
            vehicle_range: Some((50.0, 80.0)),
            num_vehicles: 10,
            ..Default::default()
        };
        let p = generate_random_problem(&cfg, &mut seeded()).unwrap();
        for v in 0..p.num_vehicles() {
            let r = p.vehicle_range(v);
            assert!(r >= 50.0 && r <= 80.0, "range {r} out of bounds");
        }
    }
}

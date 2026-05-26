use crate::objects::problem::{DistMat, Problem};
use std::{
    error::Error,
    fs::File,
    io::{self, BufRead, BufReader, BufWriter, Write},
    path::Path,
};

/// Reads non-empty, non-comment lines. Treats lines starting with '#' as comments.
fn useful_lines(reader: impl BufRead) -> impl Iterator<Item = Result<String, io::Error>> {
    reader.lines().filter_map(|res| match res {
        Ok(line) => {
            let trimmed = line.trim();
            if trimmed.is_empty() || trimmed.starts_with('#') {
                None
            } else {
                Some(Ok(trimmed.to_string()))
            }
        }
        Err(e) => Some(Err(e)),
    })
}

pub fn read_locations<P: AsRef<Path>>(path: P) -> Result<Vec<i32>, Box<dyn Error>> {
    let path_ref = path.as_ref();
    let f = File::open(path_ref)
        .map_err(|e| format!("vehicles: failed to open {}: {}", path_ref.display(), e))?;
    let r = BufReader::new(f);

    let mut quants = Vec::new();
    for (lineno, line) in useful_lines(r).enumerate() {
        let line = line?;
        let mut it = line.split_whitespace();
        let tok = it
            .next()
            .ok_or_else(|| format!("locations: line {} is empty", lineno + 1))?;
        if it.next().is_some() {
            return Err(format!("locations: line {} has more than 1 column", lineno + 1).into());
        }
        let q: i32 = tok
            .parse()
            .map_err(|_| format!("locations: invalid i32 on line {}", lineno + 1))?;
        quants.push(q);
    }
    Ok(quants)
}

pub fn read_vehicles<P: AsRef<Path>>(
    path: P,
    n_locations: usize,
) -> Result<(Vec<usize>, Vec<i32>, Vec<f32>), Box<dyn Error>> {
    let path_ref = path.as_ref();
    let f = File::open(path_ref)
        .map_err(|e| format!("vehicles: failed to open {}: {}", path_ref.display(), e))?;
    let r = BufReader::new(f);

    let mut starts: Vec<usize> = Vec::new();
    let mut caps: Vec<i32> = Vec::new();
    let mut ranges: Vec<f32> = Vec::new();

    for (lineno, line) in useful_lines(r).enumerate() {
        let line = line?;
        let cols: Vec<&str> = line.split_whitespace().collect();
        if cols.len() != 3 {
            return Err(
                format!("vehicles: line {} must have exactly 3 columns", lineno + 1).into(),
            );
        }

        let start: usize = cols[0]
            .parse()
            .map_err(|_| format!("vehicles: invalid start (u32) on line {}", lineno + 1))?;

        if (start as usize) >= n_locations {
            return Err(format!(
                "vehicles: start {} on line {} is out of range (0..{})",
                start,
                lineno + 1,
                n_locations
            )
            .into());
        }

        let cap: i32 = cols[1]
            .parse()
            .map_err(|_| format!("vehicles: invalid capacity (i32) on line {}", lineno + 1))?;

        if cap <= 0 {
            return Err(
                format!("vehicles: capacity must be positive on line {}", lineno + 1).into(),
            );
        }

        let range: f32 = cols[2]
            .parse()
            .map_err(|_| format!("vehicles: invalid range (f32) on line {}", lineno + 1))?;

        if range <= 0.0 {
            return Err(format!("vehicles: range must be positive on line {}", lineno + 1).into());
        }

        starts.push(start);
        caps.push(cap);
        ranges.push(range)
    }

    if starts.len() != caps.len() {
        return Err("vehicles: internal parse error (starts/caps mismatch)".into());
    }
    if starts.is_empty() {
        return Err("vehicles file is empty".into());
    }

    Ok((starts, caps, ranges))
}

pub fn read_matrix<P: AsRef<Path>>(path: P, n: usize) -> Result<DistMat, Box<dyn Error>> {
    let path_ref = path.as_ref();
    let f = File::open(path_ref)
        .map_err(|e| format!("vehicles: failed to open {}: {}", path_ref.display(), e))?;
    let r = BufReader::new(f);

    let mut mat = DistMat::new(n, 0.0);

    let mut row = 0usize;
    for (lineno, line) in useful_lines(r).enumerate() {
        if row >= n {
            return Err(format!("matrix: too many rows (expected {})", n).into());
        }

        let line = line?;
        let cols: Vec<&str> = line.split_whitespace().collect();
        if cols.len() != n {
            return Err(format!(
                "matrix: row {} (file line {}) has {} columns, expected {}",
                row,
                lineno + 1,
                cols.len(),
                n
            )
            .into());
        }

        for (col, tok) in cols.iter().enumerate() {
            let v: f32 = tok.parse().map_err(|_| {
                format!(
                    "matrix: invalid i32 at row {}, col {} (file line {})",
                    row,
                    col,
                    lineno + 1
                )
            })?;
            mat.set(row, col, v);
        }

        row += 1;
    }

    if row != n {
        return Err(format!("matrix: too few rows (got {}, expected {})", row, n).into());
    }

    Ok(mat)
}

/// `locations.txt` — one i32 quantity per line.
pub fn write_locations(problem: &Problem, dir: &Path) -> Result<(), Box<dyn Error>> {
    let mut w = BufWriter::new(File::create(dir.join("locations.txt"))?);

    for q in problem.locations_quantities() {
        writeln!(w, "{q}")?;
    }
    Ok(())
}

/// `vehicles.txt` — three columns: start(usize)  capacity(i32)  range(f32).
pub fn write_vehicles(problem: &Problem, dir: &Path) -> Result<(), Box<dyn Error>> {
    let mut w = BufWriter::new(File::create(dir.join("vehicles.txt"))?);

    for v in 0..problem.num_vehicles() {
        writeln!(
            w,
            "{} {} {}",
            problem.vehicle_start(v),
            problem.vehicle_capacity(v),
            problem.vehicle_range(v),
        )?;
    }
    Ok(())
}

/// `matrix.txt` — n×n distance matrix, space-separated, one row per line.
pub fn write_matrix(problem: &Problem, dir: &Path) -> Result<(), Box<dyn Error>> {
    let mut w = BufWriter::new(File::create(dir.join("matrix.txt"))?);

    let n = problem.num_locations();
    for i in 0..n {
        let row: Vec<String> = (0..n)
            .map(|j| format!("{:.3}", problem.dist(i, j)))
            .collect();
        writeln!(w, "{}", row.join(" "))?;
    }
    Ok(())
}

/// `coords.txt` — optional x y coordinates, one location per line.
/// Not required by `Problem::from_files` but useful for visualisation.
pub fn write_coords(problem: &Problem, dir: &Path) -> Result<(), Box<dyn std::error::Error>> {
    let path = dir.join("coords.txt");
    let mut w = BufWriter::new(File::create(&path)?);

    writeln!(w, "# x  y")?;
    for (x, y) in &problem.location_coordinates {
        writeln!(w, "{x:.6} {y:.6}")?;
    }
    Ok(())
}

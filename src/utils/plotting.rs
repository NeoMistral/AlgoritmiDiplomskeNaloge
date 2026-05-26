use crate::objects::problem::Problem;
use plotters::prelude::*;

pub fn draw_problem(problem: &Problem, path: &str) -> Result<(), Box<dyn std::error::Error>> {
    let coords = &problem.location_coordinates;
    let quantities = problem.locations_quantities();

    let max_abs = quantities.iter().map(|q| q.abs()).max().unwrap_or(1) as f32;

    // ── Canvas ────────────────────────────────────────────────────────────
    let root = BitMapBackend::new(path, (1024, 1024)).into_drawing_area();
    root.fill(&WHITE)?;

    let pad = 10.0_f32;
    let x_min = coords.iter().map(|c| c.0).fold(f32::INFINITY, f32::min) - pad;
    let x_max = coords.iter().map(|c| c.0).fold(f32::NEG_INFINITY, f32::max) + pad;
    let y_min = coords.iter().map(|c| c.1).fold(f32::INFINITY, f32::min) - pad;
    let y_max = coords.iter().map(|c| c.1).fold(f32::NEG_INFINITY, f32::max) + pad;

    let mut chart = ChartBuilder::on(&root)
        .caption("Lokacije 1042_enak", ("sans-serif", 24))
        .margin(20)
        .x_label_area_size(30)
        .y_label_area_size(30)
        .build_cartesian_2d(x_min..x_max, y_min..y_max)?;

    chart.configure_mesh().draw()?;

    // ── Locations ─────────────────────────────────────────────────────────
    for (i, (&(x, y), &q)) in coords.iter().zip(quantities.iter()).enumerate() {
        let t = (q as f32) / max_abs; // -1.0 .. 1.0
        let color = diverging_color(t);
        let radius = 4 + (q.abs() as f32 / max_abs * 8.0) as i32; // 4..12 px

        root.draw(&Circle::new(
            chart.backend_coord(&(x, y)),
            radius,
            ShapeStyle {
                color: color.to_rgba(),
                filled: true,
                stroke_width: 0,
            },
        ))?;

        // label the index
        //root.draw(&Text::new(
        //    format!("{i}"),
        //    chart.backend_coord(&(x, y + pad * 0.6)),
        //    ("sans-serif", 11).into_font().color(&BLACK.mix(0.6)),
        //))?;
    }

    // ── Legend (color bar, manual) ────────────────────────────────────────
    let (w, h) = root.dim_in_pixel();
    let bar_x = w as i32 - 40;
    let bar_top = 60_i32;
    let bar_bot = h as i32 - 60;
    let bar_h = bar_bot - bar_top;

    for py in bar_top..bar_bot {
        let t = 1.0 - (py - bar_top) as f32 / bar_h as f32; // 1=top=red, -1=bot=blue
        let t_scaled = t * 2.0 - 1.0;
        let color = diverging_color(t_scaled);
        root.draw(&Rectangle::new(
            [(bar_x, py), (bar_x + 16, py + 1)],
            ShapeStyle {
                color: color.to_rgba(),
                filled: true,
                stroke_width: 0,
            },
        ))?;
    }
    root.draw(&Text::new(
        format!("+{}", max_abs as i32),
        (bar_x - 6, bar_top - 14),
        ("sans-serif", 11).into_font(),
    ))?;
    root.draw(&Text::new(
        format!("-{}", max_abs as i32),
        (bar_x - 6, bar_bot + 2),
        ("sans-serif", 11).into_font(),
    ))?;

    root.present()?;
    Ok(())
}

/// t in [-1, 1]: -1 = pure blue, 0 = white, +1 = pure red.
fn diverging_color(t: f32) -> RGBColor {
    let t = t.clamp(-1.0, 1.0);
    if t >= 0.0 {
        // white → red
        let r = 255;
        let gb = (255.0 * (1.0 - t)) as u8;
        RGBColor(r, gb, gb)
    } else {
        // white → blue
        let b = 255;
        let rg = (255.0 * (1.0 + t)) as u8;
        RGBColor(rg, rg, b)
    }
}

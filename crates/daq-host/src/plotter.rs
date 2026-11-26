use std::{
    fs,
    ops::Range,
    path::{Path, PathBuf},
    time::SystemTime,
};

use csv::StringRecord;
use plotters::{
    prelude::*,
    style::text_anchor::{HPos, Pos, VPos},
};

use crate::HostError;

const STEP_PNG_SIZE: (u32, u32) = (1920, 640);
const CONTINUOUS_PNG_SIZE: (u32, u32) = (1400, 800);

const BLUE_THRUST: RGBColor = RGBColor(31, 119, 180);
const LIGHT_BLUE_RAW: RGBColor = RGBColor(174, 199, 232);
const RED_POWER: RGBColor = RGBColor(214, 39, 40);
const ORANGE_CURRENT: RGBColor = RGBColor(255, 127, 14);
const GREEN_EFF: RGBColor = RGBColor(44, 160, 44);
const GRAY_ERRORBAR: RGBColor = RGBColor(110, 110, 110);

/// Detected CSV log schema rendered to PNG.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlotKind {
    StepSnapshot,
    Continuous,
}

#[derive(Debug, Clone)]
struct StepPlotPoint {
    throttle_pct: f64,
    current_a: f64,
    power_w: f64,
    thrust_kgf: f64,
    thrust_stddev_gf: f64,
    efficiency_gf_per_w: f64,
}

#[derive(Debug, Clone)]
struct ContinuousPlotPoint {
    time_x: f64,
    raw_kgf: f64,
    filtered_kgf: f64,
    filtered_gf: f64,
}

/// Returns `<csv_path_stem>.png` in the same directory as `csv_path`.
pub fn default_output_png_path(csv_path: &Path) -> PathBuf {
    csv_path.with_extension("png")
}

/// Finds the most recently modified `.csv` file inside `logs_dir`, if any.
pub fn find_latest_csv(logs_dir: &Path) -> Option<PathBuf> {
    let entries = fs::read_dir(logs_dir).ok()?;
    let mut best: Option<(SystemTime, PathBuf)> = None;

    for entry in entries.flatten() {
        let Ok(file_type) = entry.file_type() else {
            continue;
        };
        if !file_type.is_file() {
            continue;
        }
        let path = entry.path();
        let is_csv = path
            .extension()
            .and_then(|ext| ext.to_str())
            .is_some_and(|ext| ext.eq_ignore_ascii_case("csv"));
        if !is_csv {
            continue;
        }
        let modified = entry
            .metadata()
            .and_then(|meta| meta.modified())
            .unwrap_or(SystemTime::UNIX_EPOCH);

        let replace = match &best {
            None => true,
            Some((best_time, best_path)) => {
                modified > *best_time || (modified == *best_time && path > *best_path)
            }
        };
        if replace {
            best = Some((modified, path));
        }
    }

    best.map(|(_, path)| path)
}

/// Auto-detects the CSV schema (Step-Snapshot vs Continuous) and renders an offline PNG chart.
pub fn plot_csv_to_png(csv_path: &Path, output_png: &Path) -> Result<PlotKind, HostError> {
    let mut reader = csv::ReaderBuilder::new()
        .has_headers(true)
        .from_path(csv_path)?;
    let headers = reader.headers()?.clone();

    if let Some(parent) = output_png.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)?;
        }
    }

    let source_name = csv_path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("log.csv");

    if has_all_columns(
        &headers,
        &[
            "Throttle_DShot_%",
            "Thrust_kgf",
            "Power_W",
            "Current_A",
            "Efficiency_gf_per_W",
        ],
    ) {
        let points = parse_step_points(&mut reader, &headers)?;
        render_step_png(&points, source_name, output_png)?;
        return Ok(PlotKind::StepSnapshot);
    }

    if has_all_columns(
        &headers,
        &[
            "Thrust_Raw_kgf",
            "Thrust_Filtered_kgf",
            "Thrust_Filtered_gf",
        ],
    ) {
        let (x_label, points) = parse_continuous_points(&mut reader, &headers)?;
        render_continuous_png(&points, x_label, source_name, output_png)?;
        return Ok(PlotKind::Continuous);
    }

    Err(HostError::InvalidInput(format!(
        "unrecognized CSV header columns in '{}'",
        csv_path.display()
    )))
}

fn find_col(headers: &StringRecord, name: &str) -> Option<usize> {
    headers.iter().position(|col| col == name)
}

fn has_all_columns(headers: &StringRecord, required: &[&str]) -> bool {
    required
        .iter()
        .all(|name| find_col(headers, name).is_some())
}

fn parse_f64_field(record: &StringRecord, idx: usize, col_name: &str) -> Result<f64, HostError> {
    let raw = record.get(idx).ok_or_else(|| {
        HostError::InvalidInput(format!("missing column '{col_name}' in CSV row"))
    })?;
    let val: f64 = raw.trim().parse().map_err(|_| {
        HostError::InvalidInput(format!("invalid float '{raw}' in column '{col_name}'"))
    })?;
    if !val.is_finite() {
        return Err(HostError::InvalidInput(format!(
            "non-finite value in column '{col_name}'"
        )));
    }
    Ok(val)
}

fn parse_step_points(
    reader: &mut csv::Reader<fs::File>,
    headers: &StringRecord,
) -> Result<Vec<StepPlotPoint>, HostError> {
    let idx_throttle = find_col(headers, "Throttle_DShot_%")
        .ok_or_else(|| HostError::InvalidInput("missing Throttle_DShot_% column".to_string()))?;
    let idx_thrust = find_col(headers, "Thrust_kgf")
        .ok_or_else(|| HostError::InvalidInput("missing Thrust_kgf column".to_string()))?;
    let idx_power = find_col(headers, "Power_W")
        .ok_or_else(|| HostError::InvalidInput("missing Power_W column".to_string()))?;
    let idx_current = find_col(headers, "Current_A")
        .ok_or_else(|| HostError::InvalidInput("missing Current_A column".to_string()))?;
    let idx_eff = find_col(headers, "Efficiency_gf_per_W")
        .ok_or_else(|| HostError::InvalidInput("missing Efficiency_gf_per_W column".to_string()))?;
    let idx_stddev = find_col(headers, "Thrust_StdDev_gf");

    let mut points = Vec::new();
    for result in reader.records() {
        let record = result?;
        let thrust_stddev_gf = match idx_stddev {
            Some(idx) => parse_f64_field(&record, idx, "Thrust_StdDev_gf")?,
            None => 0.0,
        };
        points.push(StepPlotPoint {
            throttle_pct: parse_f64_field(&record, idx_throttle, "Throttle_DShot_%")?,
            current_a: parse_f64_field(&record, idx_current, "Current_A")?,
            power_w: parse_f64_field(&record, idx_power, "Power_W")?,
            thrust_kgf: parse_f64_field(&record, idx_thrust, "Thrust_kgf")?,
            thrust_stddev_gf,
            efficiency_gf_per_w: parse_f64_field(&record, idx_eff, "Efficiency_gf_per_W")?,
        });
    }

    if points.is_empty() {
        return Err(HostError::InvalidInput(
            "CSV file contains no data rows".to_string(),
        ));
    }

    points.sort_by(|a, b| a.throttle_pct.total_cmp(&b.throttle_pct));
    Ok(points)
}

fn parse_continuous_points(
    reader: &mut csv::Reader<fs::File>,
    headers: &StringRecord,
) -> Result<(&'static str, Vec<ContinuousPlotPoint>), HostError> {
    let idx_raw = find_col(headers, "Thrust_Raw_kgf")
        .ok_or_else(|| HostError::InvalidInput("missing Thrust_Raw_kgf column".to_string()))?;
    let idx_filt_kgf = find_col(headers, "Thrust_Filtered_kgf")
        .ok_or_else(|| HostError::InvalidInput("missing Thrust_Filtered_kgf column".to_string()))?;
    let idx_filt_gf = find_col(headers, "Thrust_Filtered_gf")
        .ok_or_else(|| HostError::InvalidInput("missing Thrust_Filtered_gf column".to_string()))?;

    let idx_elapsed = find_col(headers, "Elapsed_s");
    let idx_esp_ms = find_col(headers, "ESP32_Time_ms");
    let idx_time_ms = find_col(headers, "Time_ms");

    let x_label = if idx_elapsed.is_some() {
        "Elapsed Time (s)"
    } else if idx_esp_ms.is_some() || idx_time_ms.is_some() {
        "Time (s)"
    } else {
        "Sample Index"
    };

    let mut first_ms: Option<f64> = None;
    let mut points = Vec::new();
    for (row_idx, result) in reader.records().enumerate() {
        let record = result?;
        let time_x = if let Some(idx) = idx_elapsed {
            parse_f64_field(&record, idx, "Elapsed_s")?
        } else if let Some(idx) = idx_esp_ms.or(idx_time_ms) {
            let col = if idx_esp_ms.is_some() {
                "ESP32_Time_ms"
            } else {
                "Time_ms"
            };
            let ms = parse_f64_field(&record, idx, col)?;
            let base = *first_ms.get_or_insert(ms);
            (ms - base) / 1000.0
        } else {
            row_idx as f64
        };

        points.push(ContinuousPlotPoint {
            time_x,
            raw_kgf: parse_f64_field(&record, idx_raw, "Thrust_Raw_kgf")?,
            filtered_kgf: parse_f64_field(&record, idx_filt_kgf, "Thrust_Filtered_kgf")?,
            filtered_gf: parse_f64_field(&record, idx_filt_gf, "Thrust_Filtered_gf")?,
        });
    }

    if points.is_empty() {
        return Err(HostError::InvalidInput(
            "CSV file contains no data rows".to_string(),
        ));
    }

    Ok((x_label, points))
}

fn padded_range(values: impl Iterator<Item = f64>, min_half_span: f64) -> Range<f64> {
    let mut min_v = f64::INFINITY;
    let mut max_v = f64::NEG_INFINITY;

    for v in values {
        if v.is_finite() {
            if v < min_v {
                min_v = v;
            }
            if v > max_v {
                max_v = v;
            }
        }
    }

    if !min_v.is_finite() || !max_v.is_finite() {
        return -1.0..1.0;
    }

    let span = max_v - min_v;
    if span <= 1e-9 {
        let half = min_half_span.max(min_v.abs() * 0.1).max(0.5);
        (min_v - half)..(max_v + half)
    } else {
        let pad = (span * 0.08).max(1e-6);
        (min_v - pad)..(max_v + pad)
    }
}

fn map_plot_err<E: std::fmt::Display>(err: E) -> HostError {
    HostError::Plot(err.to_string())
}

fn draw_banner<DB: DrawingBackend>(
    area: &DrawingArea<DB, plotters::coord::Shift>,
    width: u32,
    title: &str,
) -> Result<(), HostError>
where
    DB::ErrorType: std::fmt::Display,
{
    let style = ("sans-serif", 22)
        .into_font()
        .style(FontStyle::Bold)
        .color(&BLACK)
        .pos(Pos::new(HPos::Center, VPos::Center));
    area.draw(&Text::new(title, ((width as i32) / 2, 24), style))
        .map_err(map_plot_err)?;
    Ok(())
}

fn render_step_png(
    points: &[StepPlotPoint],
    source_name: &str,
    output_png: &Path,
) -> Result<(), HostError> {
    let root = BitMapBackend::new(output_png, STEP_PNG_SIZE).into_drawing_area();
    root.fill(&WHITE).map_err(map_plot_err)?;

    let (header_area, panels_area) = root.split_vertically(52);
    draw_banner(
        &header_area,
        STEP_PNG_SIZE.0,
        &format!("Underwater Thruster Characterization Curves - {source_name}"),
    )?;

    let panels = panels_area.split_evenly((1, 3));
    let x_throttle = padded_range(points.iter().map(|p| p.throttle_pct), 5.0);

    render_step_thrust_panel(&panels[0], points, &x_throttle)?;
    render_step_power_current_panel(&panels[1], points, &x_throttle)?;
    render_step_efficiency_panel(&panels[2], points)?;

    root.present().map_err(map_plot_err)?;
    Ok(())
}

fn render_step_thrust_panel<DB: DrawingBackend>(
    panel: &DrawingArea<DB, plotters::coord::Shift>,
    points: &[StepPlotPoint],
    x_throttle: &Range<f64>,
) -> Result<(), HostError>
where
    DB::ErrorType: std::fmt::Display,
{
    let y_thrust = padded_range(
        points.iter().flat_map(|p| {
            let err_kgf = p.thrust_stddev_gf.abs() / 1000.0;
            [p.thrust_kgf - err_kgf, p.thrust_kgf + err_kgf]
        }),
        0.5,
    );

    let mut chart = ChartBuilder::on(panel)
        .caption("1. Thrust vs DShot Throttle", ("sans-serif", 18))
        .margin(14)
        .x_label_area_size(46)
        .y_label_area_size(68)
        .build_cartesian_2d(x_throttle.clone(), y_thrust.clone())
        .map_err(map_plot_err)?;

    chart
        .configure_mesh()
        .x_desc("Throttle DShot (%)")
        .y_desc("Thrust (kgf)")
        .x_labels(7)
        .y_labels(7)
        .light_line_style(BLACK.mix(0.08))
        .draw()
        .map_err(map_plot_err)?;

    if y_thrust.contains(&0.0) {
        chart
            .draw_series(LineSeries::new(
                [(x_throttle.start, 0.0), (x_throttle.end, 0.0)],
                BLACK.mix(0.35).stroke_width(1),
            ))
            .map_err(map_plot_err)?;
    }
    if x_throttle.contains(&0.0) {
        chart
            .draw_series(LineSeries::new(
                [(0.0, y_thrust.start), (0.0, y_thrust.end)],
                BLACK.mix(0.35).stroke_width(1),
            ))
            .map_err(map_plot_err)?;
    }

    chart
        .draw_series(points.iter().filter_map(|p| {
            let err_kgf = p.thrust_stddev_gf.abs() / 1000.0;
            (err_kgf > 0.0).then(|| {
                ErrorBar::new_vertical(
                    p.throttle_pct,
                    p.thrust_kgf - err_kgf,
                    p.thrust_kgf,
                    p.thrust_kgf + err_kgf,
                    GRAY_ERRORBAR.stroke_width(1),
                    6,
                )
            })
        }))
        .map_err(map_plot_err)?;

    chart
        .draw_series(LineSeries::new(
            points.iter().map(|p| (p.throttle_pct, p.thrust_kgf)),
            BLUE_THRUST.stroke_width(2),
        ))
        .map_err(map_plot_err)?
        .label("Thrust (kgf)")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 18, y)], BLUE_THRUST.stroke_width(2)));

    chart
        .draw_series(
            points
                .iter()
                .map(|p| Circle::new((p.throttle_pct, p.thrust_kgf), 4, BLUE_THRUST.filled())),
        )
        .map_err(map_plot_err)?;

    chart
        .configure_series_labels()
        .position(SeriesLabelPosition::UpperLeft)
        .background_style(WHITE.mix(0.85))
        .border_style(BLACK.mix(0.4))
        .draw()
        .map_err(map_plot_err)?;

    Ok(())
}

fn render_step_power_current_panel<DB: DrawingBackend>(
    panel: &DrawingArea<DB, plotters::coord::Shift>,
    points: &[StepPlotPoint],
    x_throttle: &Range<f64>,
) -> Result<(), HostError>
where
    DB::ErrorType: std::fmt::Display,
{
    let y_power = padded_range(points.iter().map(|p| p.power_w), 5.0);
    let y_current = padded_range(points.iter().map(|p| p.current_a), 1.0);

    let mut chart = ChartBuilder::on(panel)
        .caption("2. Power & Current vs Throttle", ("sans-serif", 18))
        .margin(14)
        .x_label_area_size(46)
        .y_label_area_size(68)
        .right_y_label_area_size(68)
        .build_cartesian_2d(x_throttle.clone(), y_power)
        .map_err(map_plot_err)?
        .set_secondary_coord(x_throttle.clone(), y_current);

    chart
        .configure_mesh()
        .x_desc("Throttle DShot (%)")
        .y_desc("Electrical Power (W)")
        .x_labels(7)
        .y_labels(7)
        .light_line_style(BLACK.mix(0.08))
        .draw()
        .map_err(map_plot_err)?;

    chart
        .configure_secondary_axes()
        .y_desc("Current (A)")
        .y_labels(7)
        .draw()
        .map_err(map_plot_err)?;

    chart
        .draw_series(LineSeries::new(
            points.iter().map(|p| (p.throttle_pct, p.power_w)),
            RED_POWER.stroke_width(2),
        ))
        .map_err(map_plot_err)?
        .label("Power (W)")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 18, y)], RED_POWER.stroke_width(2)));

    chart
        .draw_series(
            points
                .iter()
                .map(|p| Circle::new((p.throttle_pct, p.power_w), 4, RED_POWER.filled())),
        )
        .map_err(map_plot_err)?;

    chart
        .draw_secondary_series(LineSeries::new(
            points.iter().map(|p| (p.throttle_pct, p.current_a)),
            ORANGE_CURRENT.stroke_width(2),
        ))
        .map_err(map_plot_err)?
        .label("Current (A)")
        .legend(|(x, y)| {
            PathElement::new(vec![(x, y), (x + 18, y)], ORANGE_CURRENT.stroke_width(2))
        });

    chart
        .draw_secondary_series(
            points
                .iter()
                .map(|p| Circle::new((p.throttle_pct, p.current_a), 4, ORANGE_CURRENT.filled())),
        )
        .map_err(map_plot_err)?;

    chart
        .configure_series_labels()
        .position(SeriesLabelPosition::UpperLeft)
        .background_style(WHITE.mix(0.85))
        .border_style(BLACK.mix(0.4))
        .draw()
        .map_err(map_plot_err)?;

    Ok(())
}

fn render_step_efficiency_panel<DB: DrawingBackend>(
    panel: &DrawingArea<DB, plotters::coord::Shift>,
    points: &[StepPlotPoint],
) -> Result<(), HostError>
where
    DB::ErrorType: std::fmt::Display,
{
    let mut eff_points: Vec<&StepPlotPoint> = points.iter().filter(|p| p.power_w > 0.1).collect();
    if eff_points.is_empty() {
        eff_points = points.iter().collect();
    }
    eff_points.sort_by(|a, b| a.thrust_kgf.total_cmp(&b.thrust_kgf));

    let x_eff_thrust = padded_range(eff_points.iter().map(|p| p.thrust_kgf), 0.5);
    let y_eff = padded_range(eff_points.iter().map(|p| p.efficiency_gf_per_w), 1.0);

    let mut chart = ChartBuilder::on(panel)
        .caption("3. Propulsive Efficiency vs Thrust", ("sans-serif", 18))
        .margin(14)
        .x_label_area_size(46)
        .y_label_area_size(68)
        .build_cartesian_2d(x_eff_thrust, y_eff)
        .map_err(map_plot_err)?;

    chart
        .configure_mesh()
        .x_desc("Thrust (kgf)")
        .y_desc("Efficiency (gf / W)")
        .x_labels(7)
        .y_labels(7)
        .light_line_style(BLACK.mix(0.08))
        .draw()
        .map_err(map_plot_err)?;

    chart
        .draw_series(LineSeries::new(
            eff_points
                .iter()
                .map(|p| (p.thrust_kgf, p.efficiency_gf_per_w)),
            GREEN_EFF.stroke_width(2),
        ))
        .map_err(map_plot_err)?
        .label("Efficiency (gf/W)")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 18, y)], GREEN_EFF.stroke_width(2)));

    chart
        .draw_series(
            eff_points
                .iter()
                .map(|p| Circle::new((p.thrust_kgf, p.efficiency_gf_per_w), 4, GREEN_EFF.filled())),
        )
        .map_err(map_plot_err)?;

    chart
        .configure_series_labels()
        .position(SeriesLabelPosition::UpperRight)
        .background_style(WHITE.mix(0.85))
        .border_style(BLACK.mix(0.4))
        .draw()
        .map_err(map_plot_err)?;

    Ok(())
}

fn render_continuous_png(
    points: &[ContinuousPlotPoint],
    x_label: &str,
    source_name: &str,
    output_png: &Path,
) -> Result<(), HostError> {
    let root = BitMapBackend::new(output_png, CONTINUOUS_PNG_SIZE).into_drawing_area();
    root.fill(&WHITE).map_err(map_plot_err)?;

    let (header_area, panels_area) = root.split_vertically(52);
    draw_banner(
        &header_area,
        CONTINUOUS_PNG_SIZE.0,
        &format!("Underwater Thruster Continuous Time-Series Log - {source_name}"),
    )?;

    let panels = panels_area.split_evenly((2, 1));

    let x_range = padded_range(points.iter().map(|p| p.time_x), 1.0);
    let y_kgf = padded_range(points.iter().flat_map(|p| [p.raw_kgf, p.filtered_kgf]), 0.5);
    let y_gf = padded_range(points.iter().map(|p| p.filtered_gf), 50.0);

    // Top panel: Raw vs Filtered Thrust (kgf)
    let mut chart1 = ChartBuilder::on(&panels[0])
        .caption("Thrust in Kilogram-Force (kgf)", ("sans-serif", 18))
        .margin(14)
        .x_label_area_size(42)
        .y_label_area_size(74)
        .build_cartesian_2d(x_range.clone(), y_kgf.clone())
        .map_err(map_plot_err)?;

    chart1
        .configure_mesh()
        .x_desc(x_label)
        .y_desc("Thrust (kgf)")
        .x_labels(10)
        .y_labels(7)
        .light_line_style(BLACK.mix(0.08))
        .draw()
        .map_err(map_plot_err)?;

    if y_kgf.contains(&0.0) {
        chart1
            .draw_series(LineSeries::new(
                [(x_range.start, 0.0), (x_range.end, 0.0)],
                BLACK.mix(0.35).stroke_width(1),
            ))
            .map_err(map_plot_err)?;
    }

    chart1
        .draw_series(LineSeries::new(
            points.iter().map(|p| (p.time_x, p.raw_kgf)),
            LIGHT_BLUE_RAW.stroke_width(1),
        ))
        .map_err(map_plot_err)?
        .label("Raw Thrust (kgf)")
        .legend(|(x, y)| {
            PathElement::new(vec![(x, y), (x + 18, y)], LIGHT_BLUE_RAW.stroke_width(2))
        });

    chart1
        .draw_series(LineSeries::new(
            points.iter().map(|p| (p.time_x, p.filtered_kgf)),
            BLUE_THRUST.stroke_width(2),
        ))
        .map_err(map_plot_err)?
        .label("Filtered Thrust - Median+EMA (kgf)")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 18, y)], BLUE_THRUST.stroke_width(2)));

    chart1
        .configure_series_labels()
        .position(SeriesLabelPosition::UpperRight)
        .background_style(WHITE.mix(0.85))
        .border_style(BLACK.mix(0.4))
        .draw()
        .map_err(map_plot_err)?;

    // Bottom panel: Filtered Thrust (gf)
    let mut chart2 = ChartBuilder::on(&panels[1])
        .caption("Filtered Thrust in Gram-Force (gf)", ("sans-serif", 18))
        .margin(14)
        .x_label_area_size(44)
        .y_label_area_size(74)
        .build_cartesian_2d(x_range.clone(), y_gf.clone())
        .map_err(map_plot_err)?;

    chart2
        .configure_mesh()
        .x_desc(x_label)
        .y_desc("Thrust (gf)")
        .x_labels(10)
        .y_labels(7)
        .light_line_style(BLACK.mix(0.08))
        .draw()
        .map_err(map_plot_err)?;

    if y_gf.contains(&0.0) {
        chart2
            .draw_series(LineSeries::new(
                [(x_range.start, 0.0), (x_range.end, 0.0)],
                BLACK.mix(0.35).stroke_width(1),
            ))
            .map_err(map_plot_err)?;
    }

    chart2
        .draw_series(LineSeries::new(
            points.iter().map(|p| (p.time_x, p.filtered_gf)),
            GREEN_EFF.stroke_width(2),
        ))
        .map_err(map_plot_err)?
        .label("Filtered Thrust (gf)")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 18, y)], GREEN_EFF.stroke_width(2)));

    chart2
        .configure_series_labels()
        .position(SeriesLabelPosition::UpperRight)
        .background_style(WHITE.mix(0.85))
        .border_style(BLACK.mix(0.4))
        .draw()
        .map_err(map_plot_err)?;

    root.present().map_err(map_plot_err)?;
    Ok(())
}

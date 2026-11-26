use std::{
    fs::{self, File},
    path::{Path, PathBuf},
    time::Instant,
};

use chrono::Local;

use crate::HostError;

/// Exact column header for `logs/continuous_<YYYYMMDD_HHMMSS>.csv`.
pub const CONTINUOUS_CSV_HEADER: [&str; 6] = [
    "Host_Timestamp_ISO",
    "Elapsed_s",
    "ESP32_Time_ms",
    "Thrust_Raw_kgf",
    "Thrust_Filtered_kgf",
    "Thrust_Filtered_gf",
];

/// Exact column header for `logs/step_test_<YYYYMMDD_HHMMSS>.csv`.
pub const STEP_CSV_HEADER: [&str; 10] = [
    "Step_Index",
    "Timestamp_ISO",
    "Throttle_DShot_%",
    "Voltage_V",
    "Current_A",
    "Power_W",
    "Thrust_kgf",
    "Thrust_gf",
    "Thrust_StdDev_gf",
    "Efficiency_gf_per_W",
];

/// One row of a Continuous time-series CSV log.
#[derive(Debug, Clone, PartialEq)]
pub struct ContinuousRow {
    pub host_timestamp_iso: String,
    pub elapsed_s: f64,
    pub esp32_time_ms: u64,
    pub thrust_raw_kgf: f64,
    pub thrust_filtered_kgf: f64,
    pub thrust_filtered_gf: f64,
}

/// One row of an interactive Step-Snapshot CSV log.
#[derive(Debug, Clone, PartialEq)]
pub struct StepRow {
    pub step_index: u32,
    pub timestamp_iso: String,
    pub throttle_dshot_pct: f64,
    pub voltage_v: f64,
    pub current_a: f64,
    pub power_w: f64,
    pub thrust_kgf: f64,
    pub thrust_gf: f64,
    pub thrust_stddev_gf: f64,
    pub efficiency_gf_per_w: f64,
}

/// Computes `Power_W = Voltage_V * Current_A` and `Efficiency_gf_per_W`.
///
/// Uses `thrust_gf.abs() / power_w` when `power_w > 1e-3`, and `0.0` otherwise
/// to support reverse-thrust testing without division-by-zero or negative efficiency.
pub fn compute_power_and_efficiency(voltage_v: f64, current_a: f64, thrust_gf: f64) -> (f64, f64) {
    let power_w = voltage_v * current_a;
    if !power_w.is_finite() {
        return (0.0, 0.0);
    }

    let efficiency_gf_per_w = if power_w > 1e-3 && thrust_gf.is_finite() {
        thrust_gf.abs() / power_w
    } else {
        0.0
    };

    (power_w, efficiency_gf_per_w)
}

/// Builds a timestamped path `logs_dir/continuous_<YYYYMMDD_HHMMSS>.csv`.
pub fn default_continuous_csv_path(logs_dir: &Path) -> PathBuf {
    let stamp = Local::now().format("%Y%m%d_%H%M%S");
    logs_dir.join(format!("continuous_{stamp}.csv"))
}

/// Builds a timestamped path `logs_dir/step_test_<YYYYMMDD_HHMMSS>.csv`.
pub fn default_step_csv_path(logs_dir: &Path) -> PathBuf {
    let stamp = Local::now().format("%Y%m%d_%H%M%S");
    logs_dir.join(format!("step_test_{stamp}.csv"))
}

fn create_csv_writer(path: &Path, header: &[&str]) -> Result<csv::Writer<File>, HostError> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)?;
        }
    }
    let mut writer = csv::Writer::from_path(path)?;
    writer.write_record(header)?;
    writer.flush()?;
    Ok(writer)
}

fn require_finite(name: &str, value: f64) -> Result<(), HostError> {
    if !value.is_finite() {
        return Err(HostError::InvalidInput(format!(
            "{name} must be a finite number"
        )));
    }
    Ok(())
}

/// Streaming CSV writer for 10 Hz continuous thrust logs with immediate per-row `flush()`.
pub struct ContinuousCsvWriter {
    path: PathBuf,
    writer: csv::Writer<File>,
    started_at: Instant,
    row_count: u64,
}

impl ContinuousCsvWriter {
    /// Creates a continuous CSV log file, writes the exact header, and flushes immediately.
    pub fn create(path: impl AsRef<Path>) -> Result<Self, HostError> {
        let path_buf = path.as_ref().to_path_buf();
        let writer = create_csv_writer(&path_buf, &CONTINUOUS_CSV_HEADER)?;
        Ok(Self {
            path: path_buf,
            writer,
            started_at: Instant::now(),
            row_count: 0,
        })
    }

    /// Records one incoming `StreamSample` using local host ISO timestamp and elapsed seconds.
    pub fn write_sample(
        &mut self,
        esp32_time_ms: u64,
        thrust_raw_kgf: f64,
        thrust_filtered_kgf: f64,
        thrust_filtered_gf: f64,
    ) -> Result<ContinuousRow, HostError> {
        let row = ContinuousRow {
            host_timestamp_iso: Local::now().format("%Y-%m-%dT%H:%M:%S%.3f").to_string(),
            elapsed_s: self.started_at.elapsed().as_secs_f64(),
            esp32_time_ms,
            thrust_raw_kgf,
            thrust_filtered_kgf,
            thrust_filtered_gf,
        };
        self.write_row(&row)?;
        Ok(row)
    }

    /// Writes an explicit `ContinuousRow` and immediately flushes the underlying file.
    pub fn write_row(&mut self, row: &ContinuousRow) -> Result<(), HostError> {
        require_finite("Elapsed_s", row.elapsed_s)?;
        require_finite("Thrust_Raw_kgf", row.thrust_raw_kgf)?;
        require_finite("Thrust_Filtered_kgf", row.thrust_filtered_kgf)?;
        require_finite("Thrust_Filtered_gf", row.thrust_filtered_gf)?;

        self.writer.write_record([
            row.host_timestamp_iso.as_str(),
            &format!("{:.3}", row.elapsed_s),
            &row.esp32_time_ms.to_string(),
            &format!("{:.4}", row.thrust_raw_kgf),
            &format!("{:.4}", row.thrust_filtered_kgf),
            &format!("{:.2}", row.thrust_filtered_gf),
        ])?;
        self.writer.flush()?;
        self.row_count += 1;
        Ok(())
    }

    /// Returns the path of the CSV file being written.
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Returns the number of data rows successfully flushed so far.
    pub fn row_count(&self) -> u64 {
        self.row_count
    }
}

/// CSV writer for interactive Step-Snapshot tests with immediate per-row `flush()`.
pub struct StepCsvWriter {
    path: PathBuf,
    writer: csv::Writer<File>,
    step_count: u32,
}

impl StepCsvWriter {
    /// Creates a step-test CSV log file, writes the exact header, and flushes immediately.
    pub fn create(path: impl AsRef<Path>) -> Result<Self, HostError> {
        let path_buf = path.as_ref().to_path_buf();
        let writer = create_csv_writer(&path_buf, &STEP_CSV_HEADER)?;
        Ok(Self {
            path: path_buf,
            writer,
            step_count: 0,
        })
    }

    /// Computes electrical power & propulsive efficiency, writes the next step row, and flushes.
    pub fn record_snapshot(
        &mut self,
        throttle_dshot_pct: f64,
        voltage_v: f64,
        current_a: f64,
        thrust_kgf: f64,
        thrust_gf: f64,
        thrust_stddev_gf: f64,
    ) -> Result<StepRow, HostError> {
        require_finite("Throttle_DShot_%", throttle_dshot_pct)?;
        require_finite("Voltage_V", voltage_v)?;
        require_finite("Current_A", current_a)?;
        require_finite("Thrust_kgf", thrust_kgf)?;
        require_finite("Thrust_gf", thrust_gf)?;
        require_finite("Thrust_StdDev_gf", thrust_stddev_gf)?;

        let (power_w, efficiency_gf_per_w) =
            compute_power_and_efficiency(voltage_v, current_a, thrust_gf);
        let row = StepRow {
            step_index: self.step_count + 1,
            timestamp_iso: Local::now().format("%Y-%m-%dT%H:%M:%S").to_string(),
            throttle_dshot_pct,
            voltage_v,
            current_a,
            power_w,
            thrust_kgf,
            thrust_gf,
            thrust_stddev_gf,
            efficiency_gf_per_w,
        };
        self.write_row(&row)?;
        Ok(row)
    }

    /// Writes an explicit `StepRow` and immediately flushes the underlying file.
    pub fn write_row(&mut self, row: &StepRow) -> Result<(), HostError> {
        require_finite("Throttle_DShot_%", row.throttle_dshot_pct)?;
        require_finite("Voltage_V", row.voltage_v)?;
        require_finite("Current_A", row.current_a)?;
        require_finite("Power_W", row.power_w)?;
        require_finite("Thrust_kgf", row.thrust_kgf)?;
        require_finite("Thrust_gf", row.thrust_gf)?;
        require_finite("Thrust_StdDev_gf", row.thrust_stddev_gf)?;
        require_finite("Efficiency_gf_per_W", row.efficiency_gf_per_w)?;

        self.writer.write_record([
            &row.step_index.to_string(),
            row.timestamp_iso.as_str(),
            &format!("{:.1}", row.throttle_dshot_pct),
            &format!("{:.2}", row.voltage_v),
            &format!("{:.2}", row.current_a),
            &format!("{:.2}", row.power_w),
            &format!("{:.4}", row.thrust_kgf),
            &format!("{:.2}", row.thrust_gf),
            &format!("{:.2}", row.thrust_stddev_gf),
            &format!("{:.3}", row.efficiency_gf_per_w),
        ])?;
        self.writer.flush()?;
        self.step_count = self.step_count.max(row.step_index);
        Ok(())
    }

    /// Returns the path of the CSV file being written.
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Returns the highest step index recorded so far.
    pub fn step_count(&self) -> u32 {
        self.step_count
    }
}

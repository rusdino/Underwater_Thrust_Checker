#![no_std]

use daq_proto::{DaqError, SensorStatus};

/// Number of recent raw thrust samples kept in the median filter window.
pub const MEDIAN_WINDOW: usize = 5;

/// Smoothing factor `alpha` used by the Exponential Moving Average stage.
pub const EMA_ALPHA: f32 = 0.35;

/// Fallback calibration factor (ADC counts per gram-force) when flash has no valid entry.
pub const DEFAULT_CAL_FACTOR: f32 = 100.0;

/// Minimum absolute ADC count delta required to accept a dry calibration load step.
pub const MIN_CAL_ADC_DELTA: i32 = 100;

/// Number of HX711 samples averaged for each dry calibration baseline/load step.
pub const CALIBRATION_SAMPLES: usize = 30;

/// Number of HX711 samples averaged for an in-water tare operation.
pub const TARE_SAMPLES: usize = 25;

/// Number of filtered thrust samples collected per step-test snapshot.
pub const SNAPSHOT_SAMPLES: usize = 20;

/// Number of filtered thrust samples averaged for post-calibration verification.
pub const VERIFY_SAMPLES: usize = 10;

/// Number of consecutive HX711 rail readings before reporting `SensorStatus::RailStuck`.
pub const RAIL_FAULT_THRESHOLD: u8 = 3;

const MIN_VALID_CAL_FACTOR_ABS: f32 = 1e-5;
const HX711_RAIL_MAX: i32 = 0x7F_FFFF;
const HX711_RAIL_MIN: i32 = -0x80_0000;

/// Sign-extends a 24-bit two's-complement HX711 reading into a signed 32-bit integer.
pub const fn sign_extend_24bit(raw24: u32) -> i32 {
    ((raw24 << 8) as i32) >> 8
}

/// Two-stage `no_std` thrust signal filter: 5-sample median followed by an EMA.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThrustFilter {
    buf: [f32; MEDIAN_WINDOW],
    count: usize,
    write_idx: usize,
    latest_raw_gf: f32,
    latest_filtered_gf: f32,
    ema_initialized: bool,
}

impl ThrustFilter {
    /// Creates an empty filter with zeroed history.
    pub const fn new() -> Self {
        Self {
            buf: [0.0; MEDIAN_WINDOW],
            count: 0,
            write_idx: 0,
            latest_raw_gf: 0.0,
            latest_filtered_gf: 0.0,
            ema_initialized: false,
        }
    }

    /// Clears all buffered history so prior readings cannot bleed across tare/calibration.
    pub fn reset(&mut self) {
        self.buf = [0.0; MEDIAN_WINDOW];
        self.count = 0;
        self.write_idx = 0;
        self.latest_raw_gf = 0.0;
        self.latest_filtered_gf = 0.0;
        self.ema_initialized = false;
    }

    /// Pushes one raw thrust sample (in gram-force) and returns the filtered output.
    ///
    /// Non-finite inputs are ignored to prevent poisoning the filter state.
    pub fn update(&mut self, raw_gf: f32) -> f32 {
        if !raw_gf.is_finite() {
            return self.latest_filtered_gf;
        }

        self.latest_raw_gf = raw_gf;
        self.buf[self.write_idx] = raw_gf;
        self.write_idx = (self.write_idx + 1) % MEDIAN_WINDOW;
        if self.count < MEDIAN_WINDOW {
            self.count += 1;
        }

        let median = median_of_prefix(&self.buf, self.count);

        if !self.ema_initialized {
            self.latest_filtered_gf = median;
            self.ema_initialized = true;
        } else {
            self.latest_filtered_gf =
                EMA_ALPHA * median + (1.0 - EMA_ALPHA) * self.latest_filtered_gf;
        }

        self.latest_filtered_gf
    }

    /// Returns the most recent finite raw thrust sample in gram-force.
    pub const fn latest_raw_gf(&self) -> f32 {
        self.latest_raw_gf
    }

    /// Returns the most recent filtered thrust estimate in gram-force.
    pub const fn latest_filtered_gf(&self) -> f32 {
        self.latest_filtered_gf
    }
}

impl Default for ThrustFilter {
    fn default() -> Self {
        Self::new()
    }
}

fn median_of_prefix(samples: &[f32; MEDIAN_WINDOW], len: usize) -> f32 {
    let mut sorted = *samples;
    let mut i = 1;
    while i < len {
        let key = sorted[i];
        let mut j = i;
        while j > 0 && sorted[j - 1].total_cmp(&key).is_gt() {
            sorted[j] = sorted[j - 1];
            j -= 1;
        }
        sorted[j] = key;
        i += 1;
    }

    if len % 2 == 1 {
        sorted[len / 2]
    } else {
        0.5 * (sorted[len / 2 - 1] + sorted[len / 2])
    }
}

/// Summary statistics computed over a 20-sample step-test snapshot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SnapshotStats {
    pub avg_kgf: f32,
    pub avg_gf: f32,
    pub std_dev_gf: f32,
}

/// Computes mean thrust (`gf` and `kgf`) and population standard deviation (`gf`).
pub fn compute_snapshot_stats(samples_gf: &[f32; SNAPSHOT_SAMPLES]) -> SnapshotStats {
    let n = SNAPSHOT_SAMPLES as f32;
    let mut sum = 0.0f32;
    for &sample in samples_gf {
        sum += sample;
    }

    let avg_gf = sum / n;
    let avg_kgf = avg_gf / 1000.0;

    let mut sq_diff_sum = 0.0f32;
    for &sample in samples_gf {
        let diff = sample - avg_gf;
        sq_diff_sum += diff * diff;
    }

    let std_dev_gf = libm::sqrtf(sq_diff_sum / n);

    SnapshotStats {
        avg_kgf,
        avg_gf,
        std_dev_gf,
    }
}

fn is_valid_cal_factor(cal_factor: f32) -> bool {
    cal_factor.is_finite() && libm::fabsf(cal_factor) >= MIN_VALID_CAL_FACTOR_ABS
}

/// Computes `cal_factor` (ADC counts per gram-force) from zero and loaded averages.
pub fn compute_cal_factor(
    raw_zero: i32,
    raw_loaded: i32,
    known_weight_kg: f32,
) -> Result<f32, DaqError> {
    if !known_weight_kg.is_finite() || known_weight_kg <= 0.0 {
        return Err(DaqError::InvalidWeight);
    }

    let known_weight_gf = known_weight_kg * 1000.0;
    if !known_weight_gf.is_finite() || known_weight_gf <= 0.0 {
        return Err(DaqError::InvalidWeight);
    }

    let delta = (raw_loaded as i64) - (raw_zero as i64);
    if delta.abs() < i64::from(MIN_CAL_ADC_DELTA) {
        return Err(DaqError::InsufficientAdcDelta);
    }

    let cal_factor = (delta as f32) / known_weight_gf;
    if !is_valid_cal_factor(cal_factor) {
        return Err(DaqError::InvalidWeight);
    }

    Ok(cal_factor)
}

/// Active load-cell scale, RAM tare offset, and two-step dry calibration state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CalibrationState {
    cal_factor: f32,
    tare_offset_raw: i32,
    persisted: bool,
    pending_zero_baseline: Option<i32>,
}

impl CalibrationState {
    /// Initializes calibration state, falling back to `DEFAULT_CAL_FACTOR` if invalid.
    pub fn new(cal_factor: f32, persisted: bool) -> Self {
        if is_valid_cal_factor(cal_factor) {
            Self {
                cal_factor,
                tare_offset_raw: 0,
                persisted,
                pending_zero_baseline: None,
            }
        } else {
            Self {
                cal_factor: DEFAULT_CAL_FACTOR,
                tare_offset_raw: 0,
                persisted: false,
                pending_zero_baseline: None,
            }
        }
    }

    /// Converts a raw signed 24-bit ADC count into gram-force using active offset and scale.
    pub fn raw_to_gf(&self, raw_adc: i32) -> f32 {
        let delta = (raw_adc as i64) - (self.tare_offset_raw as i64);
        (delta as f32) / self.cal_factor
    }

    /// Updates only the RAM tare offset without altering `cal_factor` or persistence status.
    pub fn apply_tare(&mut self, zero_avg_raw: i32) {
        self.tare_offset_raw = zero_avg_raw;
    }

    /// Starts dry calibration by recording the unloaded ADC zero baseline.
    pub fn begin_calibration(&mut self, raw_zero_baseline: i32) {
        self.pending_zero_baseline = Some(raw_zero_baseline);
    }

    /// Completes dry calibration against the pending baseline and updates scale & offset.
    pub fn commit_calibration(
        &mut self,
        raw_loaded: i32,
        known_weight_kg: f32,
    ) -> Result<f32, DaqError> {
        let Some(raw_zero) = self.pending_zero_baseline else {
            return Err(DaqError::CalibrationNotStarted);
        };

        let new_cal = compute_cal_factor(raw_zero, raw_loaded, known_weight_kg)?;
        self.cal_factor = new_cal;
        self.tare_offset_raw = raw_zero;
        self.persisted = true;
        self.pending_zero_baseline = None;
        Ok(new_cal)
    }

    /// Aborts any pending two-step dry calibration without modifying active scale/offset.
    pub fn cancel_calibration(&mut self) {
        self.pending_zero_baseline = None;
    }

    /// Active calibration factor in ADC counts per gram-force.
    pub const fn cal_factor(&self) -> f32 {
        self.cal_factor
    }

    /// Active tare offset in raw ADC counts.
    pub const fn tare_offset_raw(&self) -> i32 {
        self.tare_offset_raw
    }

    /// Whether the active calibration factor is backed by persistent storage.
    pub const fn is_persisted(&self) -> bool {
        self.persisted
    }

    /// Pending unloaded zero baseline captured during step 1 of dry calibration, if any.
    pub const fn pending_zero_baseline(&self) -> Option<i32> {
        self.pending_zero_baseline
    }
}

/// Tracks HX711 ready timeouts and consecutive ADC rail-stuck readings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SensorHealth {
    consecutive_rail: u8,
    status: SensorStatus,
}

impl SensorHealth {
    /// Creates a healthy `SensorHealth` tracker.
    pub const fn new() -> Self {
        Self {
            consecutive_rail: 0,
            status: SensorStatus::Ok,
        }
    }

    /// Records one signed 24-bit ADC sample and returns the updated `SensorStatus`.
    pub fn record_raw(&mut self, raw_adc: i32) -> SensorStatus {
        if raw_adc == HX711_RAIL_MAX || raw_adc == HX711_RAIL_MIN {
            self.consecutive_rail = self.consecutive_rail.saturating_add(1);
            if self.consecutive_rail >= RAIL_FAULT_THRESHOLD {
                self.status = SensorStatus::RailStuck;
            } else {
                self.status = SensorStatus::Ok;
            }
        } else {
            self.consecutive_rail = 0;
            self.status = SensorStatus::Ok;
        }
        self.status
    }

    /// Records an HX711 `DOUT` ready timeout and returns `SensorStatus::Timeout`.
    pub fn record_timeout(&mut self) -> SensorStatus {
        self.consecutive_rail = 0;
        self.status = SensorStatus::Timeout;
        self.status
    }

    /// Returns the current `SensorStatus`.
    pub const fn status(&self) -> SensorStatus {
        self.status
    }
}

impl Default for SensorHealth {
    fn default() -> Self {
        Self::new()
    }
}

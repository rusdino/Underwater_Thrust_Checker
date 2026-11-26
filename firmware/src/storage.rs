use core::ops::Range;

use daq_proto::DaqError;
use embassy_embedded_hal::adapter::BlockingAsync;
use esp_storage::FlashStorage;
use sequential_storage::{
    cache::NoCache,
    map::{fetch_item, store_item},
};

/// Dedicated 64 KB calibration partition in 4 MB SPI flash (`0x3F0000..0x400000`),
/// aligned to 4 KB erase sectors and isolated from the `factory` app partition.
pub const CAL_PARTITION_RANGE: Range<u32> = 0x3F0000..0x400000;

const CAL_FACTOR_KEY: u8 = 1;
const MIN_VALID_CAL_FACTOR_ABS: f32 = 1e-5;
const DATA_BUFFER_LEN: usize = 64;

/// 4-byte aligned stack buffer so `esp-storage` avoids its 4 KB sector fallback buffer.
#[repr(C, align(4))]
struct AlignedDataBuf([u8; DATA_BUFFER_LEN]);

/// Wear-leveled, power-loss-safe persistent calibration storage backed by `sequential-storage`.
pub struct CalibrationStorage<'d> {
    flash: BlockingAsync<FlashStorage<'d>>,
}

impl<'d> CalibrationStorage<'d> {
    /// Wraps the blocking `esp-storage` flash driver for async `sequential-storage` access.
    pub fn new(flash: FlashStorage<'d>) -> Self {
        Self {
            flash: BlockingAsync::new(flash),
        }
    }

    /// Loads the persisted calibration factor from `CAL_PARTITION_RANGE`.
    ///
    /// Returns `None` on virgin or corrupt flash, or if the stored float is non-finite / near-zero.
    pub async fn load_cal_factor(&mut self) -> Option<f32> {
        let mut buf = AlignedDataBuf([0u8; DATA_BUFFER_LEN]);
        let mut cache = NoCache::new();

        let stored: Option<&[u8]> = fetch_item(
            &mut self.flash,
            CAL_PARTITION_RANGE,
            &mut cache,
            &mut buf.0,
            &CAL_FACTOR_KEY,
        )
        .await
        .ok()
        .flatten();

        let bytes: [u8; 4] = stored?.try_into().ok()?;
        let cal_factor = f32::from_le_bytes(bytes);
        if is_valid_cal_factor(cal_factor) {
            Some(cal_factor)
        } else {
            None
        }
    }

    /// Persists `cal_factor` as little-endian IEEE-754 bytes under key `1u8`.
    pub async fn save_cal_factor(&mut self, cal_factor: f32) -> Result<(), DaqError> {
        if !is_valid_cal_factor(cal_factor) {
            return Err(DaqError::InvalidWeight);
        }

        let mut buf = AlignedDataBuf([0u8; DATA_BUFFER_LEN]);
        let mut cache = NoCache::new();
        let bytes = cal_factor.to_le_bytes();

        store_item(
            &mut self.flash,
            CAL_PARTITION_RANGE,
            &mut cache,
            &mut buf.0,
            &CAL_FACTOR_KEY,
            &bytes,
        )
        .await
        .map_err(|_| DaqError::FlashStorageError)
    }
}

fn is_valid_cal_factor(cal_factor: f32) -> bool {
    cal_factor.is_finite()
        && (cal_factor >= MIN_VALID_CAL_FACTOR_ABS || cal_factor <= -MIN_VALID_CAL_FACTOR_ABS)
}

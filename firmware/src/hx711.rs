use daq_dsp::sign_extend_24bit;
use daq_proto::DaqError;
use embassy_time::{with_timeout, Duration};
use esp_hal::{
    delay::Delay,
    gpio::{Input, Output},
};

/// Async HX711 24-bit bridge ADC driver (Channel A, Gain 128).
pub struct Hx711Driver<'d> {
    dout: Input<'d>,
    sck: Output<'d>,
    delay: Delay,
}

impl<'d> Hx711Driver<'d> {
    /// Creates a new `Hx711Driver` and ensures `SCK` starts `LOW` so the HX711 stays powered on.
    pub fn new(dout: Input<'d>, mut sck: Output<'d>) -> Self {
        sck.set_low();
        Self {
            dout,
            sck,
            delay: Delay::new(),
        }
    }

    /// Waits for `DOUT` to go `LOW` (up to `timeout_ms`) and reads one 24-bit signed sample.
    ///
    /// Executes 25 clock pulses (Channel A, Gain 128) inside a critical section with
    /// ~1-2 us pulse half-periods so `SCK` never stays `HIGH` longer than 60 us.
    pub async fn read_raw_timeout(&mut self, timeout_ms: u64) -> Result<i32, DaqError> {
        self.sck.set_low();

        if self.dout.is_high() {
            with_timeout(Duration::from_millis(timeout_ms), self.dout.wait_for_low())
                .await
                .map_err(|_| DaqError::SensorTimeout)?;
        }

        let raw24 = critical_section::with(|_cs| {
            let mut value: u32 = 0;
            for _ in 0..24 {
                self.sck.set_high();
                // 2 us nominal delay guarantees >= 1.06 us (over 0.2 us min, well under 60 us).
                self.delay.delay_micros(2);
                value = (value << 1) | u32::from(self.dout.is_high());
                self.sck.set_low();
                self.delay.delay_micros(2);
            }

            // 25th pulse selects Channel A, Gain 128 for the next conversion.
            self.sck.set_high();
            self.delay.delay_micros(2);
            self.sck.set_low();
            self.delay.delay_micros(2);

            value
        });

        Ok(sign_extend_24bit(raw24))
    }

    /// Reads and averages `samples` consecutive HX711 readings using `i64` accumulation.
    pub async fn read_average(&mut self, samples: usize, timeout_ms: u64) -> Result<i32, DaqError> {
        if samples == 0 {
            return Ok(0);
        }

        let mut sum: i64 = 0;
        for _ in 0..samples {
            let sample = self.read_raw_timeout(timeout_ms).await?;
            sum += i64::from(sample);
        }

        Ok((sum / (samples as i64)) as i32)
    }
}

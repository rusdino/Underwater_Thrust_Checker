#![no_std]
#![no_main]

mod hx711;
mod storage;

use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use esp_hal::{
    gpio::{Input, InputConfig, Level, Output, OutputConfig, Pull},
    timer::timg::TimerGroup,
};
use esp_storage::FlashStorage;

use crate::{
    hx711::Hx711Driver,
    storage::{CalibrationStorage, CAL_PARTITION_RANGE},
};

esp_bootloader_esp_idf::esp_app_desc!();

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    esp_hal::system::software_reset()
}

#[esp_rtos::main]
async fn main(_spawner: Spawner) {
    let peripherals = esp_hal::init(esp_hal::Config::default());

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    let dout = Input::new(
        peripherals.GPIO16,
        InputConfig::default().with_pull(Pull::None),
    );
    let sck = Output::new(peripherals.GPIO4, Level::Low, OutputConfig::default());
    let mut hx711 = Hx711Driver::new(dout, sck);

    let mut cal_storage = CalibrationStorage::new(FlashStorage::new(peripherals.FLASH));
    let _cal_range = CAL_PARTITION_RANGE;
    let _loaded_cal = cal_storage.load_cal_factor().await;

    if false {
        let _ = cal_storage
            .save_cal_factor(daq_dsp::DEFAULT_CAL_FACTOR)
            .await;
        let _ = hx711.read_raw_timeout(2000).await;
        let _ = hx711.read_average(daq_dsp::TARE_SAMPLES, 2000).await;
    }

    loop {
        Timer::after(Duration::from_secs(1)).await;
    }
}

#![no_std]
#![no_main]

// `Hx711Driver::read_average` is part of the driver API; `main` uses `read_checked_average` for per-sample heartbeats & rail checks.
#[allow(dead_code)]
mod hx711;
mod protocol_io;
mod storage;

use core::sync::atomic::Ordering;

use daq_dsp::{
    compute_cal_factor, compute_snapshot_stats, CalibrationState, SensorHealth, ThrustFilter,
    CALIBRATION_SAMPLES, DEFAULT_CAL_FACTOR, SNAPSHOT_SAMPLES, TARE_SAMPLES, VERIFY_SAMPLES,
};
use daq_proto::{Command, DaqError, Envelope, Response, SensorStatus, PROTOCOL_VERSION};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use esp_hal::{
    gpio::{Input, InputConfig, Level, Output, OutputConfig, Pull},
    timer::timg::{MwdtStage, MwdtStageAction, TimerGroup},
    uart::{Config as UartConfig, DataBits, Parity, StopBits, Uart},
};
use esp_storage::FlashStorage;

use crate::{
    hx711::Hx711Driver,
    protocol_io::{
        select2, uart_rx_task, uart_tx_task, Either, StreamSnapshot, CMD_CHAN, HEARTBEAT_HX711,
        HEARTBEAT_UART_RX, LATEST_SAMPLE, RESP_CHAN, SENSOR_BUSY, STREAMING_ACTIVE,
    },
    storage::CalibrationStorage,
};

const HX711_TIMEOUT_MS: u64 = 2000;
const WATCHDOG_TIMEOUT_MS: u64 = 5000;
const SUPERVISOR_INTERVAL_MS: u64 = 1000;
const UART_BAUD: u32 = 115_200;
const FAST_SAMPLE_THRESHOLD_MS: u64 = 5;
const SHORTED_DOUT_YIELD_MS: u64 = 10;

esp_bootloader_esp_idf::esp_app_desc!();

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    esp_hal::system::software_reset()
}

/// RAII guard keeping `SENSOR_BUSY` set for the full lifetime of multi-sample HX711 commands.
struct BusyGuard;

impl BusyGuard {
    fn acquire() -> Self {
        SENSOR_BUSY.store(true, Ordering::Release);
        Self
    }
}

impl Drop for BusyGuard {
    fn drop(&mut self) {
        SENSOR_BUSY.store(false, Ordering::Release);
    }
}

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let peripherals = esp_hal::init(esp_hal::Config::default());

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    let uart_config = UartConfig::default()
        .with_baudrate(UART_BAUD)
        .with_data_bits(DataBits::_8)
        .with_parity(Parity::None)
        .with_stop_bits(StopBits::_1);
    let uart0 = match Uart::new(peripherals.UART0, uart_config) {
        Ok(uart) => uart
            .with_rx(peripherals.GPIO3)
            .with_tx(peripherals.GPIO1)
            .into_async(),
        Err(_) => esp_hal::system::software_reset(),
    };
    let (uart_rx, uart_tx) = uart0.split();

    // Pull-up ensures an unplugged HX711 DOUT line reads HIGH and reports Timeout cleanly.
    let dout = Input::new(
        peripherals.GPIO16,
        InputConfig::default().with_pull(Pull::Up),
    );
    let sck = Output::new(peripherals.GPIO4, Level::Low, OutputConfig::default());
    let hx711 = Hx711Driver::new(dout, sck);

    let cal_storage = CalibrationStorage::new(FlashStorage::new(peripherals.FLASH));

    let timg1 = TimerGroup::new(peripherals.TIMG1);
    let mut wdt = timg1.wdt;
    wdt.set_timeout(
        MwdtStage::Stage0,
        esp_hal::time::Duration::from_millis(WATCHDOG_TIMEOUT_MS),
    );
    wdt.set_stage_action(MwdtStage::Stage0, MwdtStageAction::ResetSystem);
    wdt.enable();
    wdt.feed();

    match uart_rx_task(uart_rx) {
        Ok(token) => spawner.spawn(token),
        Err(_) => esp_hal::system::software_reset(),
    }
    match uart_tx_task(uart_tx) {
        Ok(token) => spawner.spawn(token),
        Err(_) => esp_hal::system::software_reset(),
    }
    match hx711_task(hx711, cal_storage) {
        Ok(token) => spawner.spawn(token),
        Err(_) => esp_hal::system::software_reset(),
    }

    let mut prev_hx711 = HEARTBEAT_HX711.load(Ordering::Relaxed);
    let mut prev_uart_rx = HEARTBEAT_UART_RX.load(Ordering::Relaxed);

    loop {
        Timer::after(Duration::from_millis(SUPERVISOR_INTERVAL_MS)).await;
        let cur_hx711 = HEARTBEAT_HX711.load(Ordering::Relaxed);
        let cur_uart_rx = HEARTBEAT_UART_RX.load(Ordering::Relaxed);
        if cur_hx711 != prev_hx711 && cur_uart_rx != prev_uart_rx {
            prev_hx711 = cur_hx711;
            prev_uart_rx = cur_uart_rx;
            wdt.feed();
        }
    }
}

/// Owns the HX711 sensor, DSP filter, calibration state, and flash storage.
#[embassy_executor::task]
async fn hx711_task(mut hx711: Hx711Driver<'static>, mut cal_storage: CalibrationStorage<'static>) {
    let (init_cal, persisted) = match cal_storage.load_cal_factor().await {
        Some(factor) => (factor, true),
        None => (DEFAULT_CAL_FACTOR, false),
    };
    let mut cal_state = CalibrationState::new(init_cal, persisted);
    let mut filter = ThrustFilter::new();
    let mut sensor_health = SensorHealth::new();

    perform_initial_tare(&mut hx711, &mut cal_state, &mut filter, &mut sensor_health).await;

    let mut sensor_deadline = Instant::now() + Duration::from_millis(HX711_TIMEOUT_MS);

    loop {
        let now = Instant::now();
        let remaining_ms = match sensor_deadline.checked_duration_since(now) {
            Some(rem) if rem.as_micros() > 0 => rem.as_micros().div_ceil(1000),
            _ => {
                // Poll immediately once deadline expires so command bursts cannot mask SensorTimeout.
                let sample_start = Instant::now();
                let res = hx711.read_raw_timeout(0).await;
                handle_idle_sample_result(
                    res,
                    sample_start,
                    &cal_state,
                    &mut filter,
                    &mut sensor_health,
                    &mut sensor_deadline,
                )
                .await;
                continue;
            }
        };

        let sample_start = Instant::now();
        match select2(CMD_CHAN.receive(), hx711.read_raw_timeout(remaining_ms)).await {
            Either::First(env) => {
                let (resp, touched_sensor) = handle_command(
                    env,
                    &mut hx711,
                    &mut cal_storage,
                    &mut cal_state,
                    &mut filter,
                    &mut sensor_health,
                )
                .await;
                RESP_CHAN.send(resp).await;
                HEARTBEAT_HX711.fetch_add(1, Ordering::Relaxed);
                if touched_sensor {
                    sensor_deadline = Instant::now() + Duration::from_millis(HX711_TIMEOUT_MS);
                }
            }
            Either::Second(res) => {
                handle_idle_sample_result(
                    res,
                    sample_start,
                    &cal_state,
                    &mut filter,
                    &mut sensor_health,
                    &mut sensor_deadline,
                )
                .await;
            }
        }
    }
}

async fn handle_idle_sample_result(
    res: Result<i32, DaqError>,
    sample_start: Instant,
    cal_state: &CalibrationState,
    filter: &mut ThrustFilter,
    sensor_health: &mut SensorHealth,
    sensor_deadline: &mut Instant,
) {
    HEARTBEAT_HX711.fetch_add(1, Ordering::Relaxed);
    match res {
        Ok(raw_adc) => {
            let _ = process_raw_sample(raw_adc, cal_state, filter, sensor_health);
            *sensor_deadline = Instant::now() + Duration::from_millis(HX711_TIMEOUT_MS);
            if sample_start.elapsed() < Duration::from_millis(FAST_SAMPLE_THRESHOLD_MS) {
                Timer::after(Duration::from_millis(SHORTED_DOUT_YIELD_MS)).await;
            }
        }
        Err(DaqError::SensorTimeout) => {
            sensor_health.record_timeout();
            LATEST_SAMPLE.sender().clear();
            *sensor_deadline = Instant::now() + Duration::from_millis(HX711_TIMEOUT_MS);
        }
        Err(_) => {}
    }
}

async fn perform_initial_tare(
    hx711: &mut Hx711Driver<'static>,
    cal_state: &mut CalibrationState,
    filter: &mut ThrustFilter,
    sensor_health: &mut SensorHealth,
) {
    let _busy = BusyGuard::acquire();
    if let Ok(avg) = read_checked_average(hx711, sensor_health, TARE_SAMPLES).await {
        cal_state.apply_tare(avg);
        filter.reset();
    }
}

async fn handle_command(
    env: Envelope<Command>,
    hx711: &mut Hx711Driver<'static>,
    cal_storage: &mut CalibrationStorage<'static>,
    cal_state: &mut CalibrationState,
    filter: &mut ThrustFilter,
    sensor_health: &mut SensorHealth,
) -> (Envelope<Response>, bool) {
    let mut touched_sensor = false;
    let result = match env.payload {
        Command::Ping => Ok(Response::Pong {
            uptime_ms: Instant::now().as_millis(),
        }),
        Command::GetInfo => Ok(Response::Info {
            cal_factor_counts_per_gf: cal_state.cal_factor(),
            tare_offset_raw: cal_state.tare_offset_raw(),
            streaming: STREAMING_ACTIVE.load(Ordering::Relaxed),
            sensor_status: sensor_health.status(),
            latest_raw_gf: filter.latest_raw_gf(),
            latest_filtered_gf: filter.latest_filtered_gf(),
            cal_persisted: cal_state.is_persisted(),
        }),
        Command::Tare => {
            touched_sensor = true;
            handle_tare(hx711, cal_state, filter, sensor_health).await
        }
        Command::CalReadZero => {
            touched_sensor = true;
            handle_cal_read_zero(hx711, cal_state, sensor_health).await
        }
        Command::CalCommitLoad { known_weight_kg } => {
            handle_cal_commit_load(
                known_weight_kg,
                hx711,
                cal_storage,
                cal_state,
                filter,
                sensor_health,
                &mut touched_sensor,
            )
            .await
        }
        Command::CalCancel => {
            cal_state.cancel_calibration();
            Ok(Response::CalCancelled)
        }
        Command::SetStreaming { enabled } => {
            STREAMING_ACTIVE.store(enabled, Ordering::Relaxed);
            Ok(Response::StreamState { enabled })
        }
        Command::ReadSnapshot => {
            touched_sensor = true;
            handle_read_snapshot(hx711, cal_state, filter, sensor_health).await
        }
    };

    let payload = match result {
        Ok(resp) => resp,
        Err(err) => Response::Error(err),
    };

    (
        Envelope {
            version: PROTOCOL_VERSION,
            seq: env.seq,
            payload,
        },
        touched_sensor,
    )
}

async fn handle_tare(
    hx711: &mut Hx711Driver<'static>,
    cal_state: &mut CalibrationState,
    filter: &mut ThrustFilter,
    sensor_health: &mut SensorHealth,
) -> Result<Response, DaqError> {
    let _busy = BusyGuard::acquire();
    let avg = read_checked_average(hx711, sensor_health, TARE_SAMPLES).await?;
    cal_state.apply_tare(avg);
    filter.reset();
    LATEST_SAMPLE.sender().clear();
    Ok(Response::TareOk {
        new_offset_raw: cal_state.tare_offset_raw(),
        cal_factor_counts_per_gf: cal_state.cal_factor(),
    })
}

async fn handle_cal_read_zero(
    hx711: &mut Hx711Driver<'static>,
    cal_state: &mut CalibrationState,
    sensor_health: &mut SensorHealth,
) -> Result<Response, DaqError> {
    let _busy = BusyGuard::acquire();
    let raw_zero_baseline = read_checked_average(hx711, sensor_health, CALIBRATION_SAMPLES).await?;
    cal_state.begin_calibration(raw_zero_baseline);
    Ok(Response::CalZeroReady { raw_zero_baseline })
}

async fn handle_cal_commit_load(
    known_weight_kg: f32,
    hx711: &mut Hx711Driver<'static>,
    cal_storage: &mut CalibrationStorage<'static>,
    cal_state: &mut CalibrationState,
    filter: &mut ThrustFilter,
    sensor_health: &mut SensorHealth,
    touched_sensor: &mut bool,
) -> Result<Response, DaqError> {
    let Some(raw_zero) = cal_state.pending_zero_baseline() else {
        return Err(DaqError::CalibrationNotStarted);
    };

    if !known_weight_kg.is_finite()
        || known_weight_kg <= 0.0
        || !(known_weight_kg * 1000.0).is_finite()
    {
        return Err(DaqError::InvalidWeight);
    }

    let _busy = BusyGuard::acquire();
    *touched_sensor = true;

    let raw_loaded = read_checked_average(hx711, sensor_health, CALIBRATION_SAMPLES).await?;
    let new_factor = compute_cal_factor(raw_zero, raw_loaded, known_weight_kg)?;

    // Persist to flash before mutating CalibrationState so `is_persisted()` stays truthful on I/O failure.
    cal_storage.save_cal_factor(new_factor).await?;
    HEARTBEAT_HX711.fetch_add(1, Ordering::Relaxed);

    let committed_factor = cal_state.commit_calibration(raw_loaded, known_weight_kg)?;
    filter.reset();
    LATEST_SAMPLE.sender().clear();

    let mut sum_gf: f32 = 0.0;
    for _ in 0..VERIFY_SAMPLES {
        let raw_adc = read_sample_cooperative(hx711, sensor_health).await?;
        let snap = process_raw_sample(raw_adc, cal_state, filter, sensor_health)?;
        sum_gf += snap.filtered_gf;
    }

    let verify_gf = sum_gf / (VERIFY_SAMPLES as f32);
    let verify_kgf = verify_gf / 1000.0;

    Ok(Response::CalCommitted {
        cal_factor_counts_per_gf: committed_factor,
        raw_zero_baseline: raw_zero,
        raw_loaded,
        verify_kgf,
        verify_gf,
    })
}

async fn handle_read_snapshot(
    hx711: &mut Hx711Driver<'static>,
    cal_state: &CalibrationState,
    filter: &mut ThrustFilter,
    sensor_health: &mut SensorHealth,
) -> Result<Response, DaqError> {
    let _busy = BusyGuard::acquire();
    let mut samples_gf = [0.0f32; SNAPSHOT_SAMPLES];

    for slot in samples_gf.iter_mut() {
        let raw_adc = read_sample_cooperative(hx711, sensor_health).await?;
        let snap = process_raw_sample(raw_adc, cal_state, filter, sensor_health)?;
        *slot = snap.filtered_gf;
    }

    let stats = compute_snapshot_stats(&samples_gf);
    Ok(Response::Snapshot {
        avg_kgf: stats.avg_kgf,
        avg_gf: stats.avg_gf,
        std_dev_gf: stats.std_dev_gf,
    })
}

async fn read_checked_average(
    hx711: &mut Hx711Driver<'static>,
    sensor_health: &mut SensorHealth,
    samples: usize,
) -> Result<i32, DaqError> {
    if samples == 0 {
        return Ok(0);
    }

    let mut sum: i64 = 0;
    for _ in 0..samples {
        let raw_adc = read_sample_cooperative(hx711, sensor_health).await?;
        if sensor_health.record_raw(raw_adc) == SensorStatus::RailStuck {
            LATEST_SAMPLE.sender().clear();
            return Err(DaqError::SensorRailStuck);
        }
        sum += i64::from(raw_adc);
    }

    Ok((sum / (samples as i64)) as i32)
}

async fn read_sample_cooperative(
    hx711: &mut Hx711Driver<'static>,
    sensor_health: &mut SensorHealth,
) -> Result<i32, DaqError> {
    let started = Instant::now();
    let res = hx711.read_raw_timeout(HX711_TIMEOUT_MS).await;
    HEARTBEAT_HX711.fetch_add(1, Ordering::Relaxed);

    if started.elapsed() < Duration::from_millis(FAST_SAMPLE_THRESHOLD_MS) {
        // Prevent tight CPU spinning and task starvation if DOUT is shorted LOW.
        Timer::after(Duration::from_millis(SHORTED_DOUT_YIELD_MS)).await;
    }

    match res {
        Ok(raw_adc) => Ok(raw_adc),
        Err(DaqError::SensorTimeout) => {
            sensor_health.record_timeout();
            LATEST_SAMPLE.sender().clear();
            Err(DaqError::SensorTimeout)
        }
        Err(err) => Err(err),
    }
}

fn process_raw_sample(
    raw_adc: i32,
    cal_state: &CalibrationState,
    filter: &mut ThrustFilter,
    sensor_health: &mut SensorHealth,
) -> Result<StreamSnapshot, DaqError> {
    if sensor_health.record_raw(raw_adc) == SensorStatus::RailStuck {
        LATEST_SAMPLE.sender().clear();
        return Err(DaqError::SensorRailStuck);
    }

    let raw_gf = cal_state.raw_to_gf(raw_adc);
    let filtered_gf = filter.update(raw_gf);
    let snapshot = StreamSnapshot {
        time_ms: Instant::now().as_millis(),
        raw_kgf: raw_gf / 1000.0,
        filtered_kgf: filtered_gf / 1000.0,
        filtered_gf,
    };
    LATEST_SAMPLE.sender().send(snapshot);
    Ok(snapshot)
}

# Underwater Thruster Load Cell DAQ (Rust + Embassy + Native GUI) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Rebuild the entire Underwater Thruster Load Cell DAQ on branch `main` as a zero-heap `no_std` ESP32 Embassy firmware paired with a shared binary protocol crate, a `no_std` DSP crate, and a native Rust desktop GUI + CLI host application (`daq-host`).

**Architecture:** The repository splits host-compiled crates (`crates/daq-proto`, `crates/daq-dsp`, `crates/daq-host`) in a root Cargo workspace (`stable` toolchain) from the standalone Xtensa bare-metal firmware crate (`firmware/`, `+esp` toolchain with `-Z build-std=core`), sharing `daq-proto` and `daq-dsp` via relative path dependencies. The ESP32 runs `esp-hal` + `esp-rtos` (Embassy) with serialized sensor ownership, critical-section HX711 timing, `sequential-storage` flash persistence on a dedicated 64 KB partition, and a `TIMG1` MWDT hardware watchdog; the host runs an `eframe`/`egui` + `egui_plot` desktop app (plus `clap` CLI fallback) over a COBS + CRC-32 framed `postcard` protocol and exports CSV logs and `plotters` PNG curves.

**Tech Stack:** Rust `stable` (1.100+), Rust `+esp` (1.97.0-nightly), `esp-hal` (1.x), `esp-rtos`, `embassy-executor`, `embassy-time`, `embassy-sync`, `esp-storage`, `sequential-storage`, `postcard`, `cobs`, `crc`, `libm`, `serialport`, `clap`, `csv`, `chrono`, `eframe`, `egui_plot`, `plotters`, `espflash`.

**Spec:** `docs/superpowers/specs/2026-11-26-rust-embassy-daq-design.md`

## Global Constraints

- Target MCU: `esp32doit-devkit-v1` (Xtensa LX6, 4 MB Flash, 320 KB RAM); HX711 on `GPIO 16` (`DOUT`), `GPIO 4` (`SCK`), `3V3` supply; UART0 at `115200` baud `8N1`.
- Firmware must be `#![no_std]`, `#![no_main]`, zero dynamic heap allocation (`no alloc`), and contain zero `unwrap()`/`expect()` calls on fallible runtime paths (serial parsing, HX711 reads, flash I/O).
- Firmware must emit zero unframed text logs on UART0; all UART0 traffic uses `COBS(postcard(Envelope) || crc32_ieee_le) || 0x00` with `MAX_FRAME_BYTES = 128` and `PROTOCOL_VERSION = 1`.
- DSP constants pinned by spec: `MEDIAN_WINDOW = 5`, `EMA_ALPHA = 0.35f32`, `DEFAULT_CAL_FACTOR = 100.0f32`, `MIN_CAL_ADC_DELTA = 100`, `CALIBRATION_SAMPLES = 30`, `TARE_SAMPLES = 25`, `SNAPSHOT_SAMPLES = 20`, `VERIFY_SAMPLES = 10`, `STREAM_INTERVAL_MS = 100`, `HX711_TIMEOUT_MS = 2000`.
- Dry Calibration (`CalReadZero` -> `CalCommitLoad`) and In-Water Tare (`Tare`) must remain strictly separated: `Tare` never modifies persisted `cal_factor`.
- Dedicated flash calibration partition `cal_store` at `0x3F0000`, size `0x10000` (64 KB, 4 KB sector-aligned) in `firmware/partitions.csv`.
- CSV output schemas in `logs/` must match the legacy Python logger headers exactly (`continuous_<YYYYMMDD_HHMMSS>.csv` and `step_test_<YYYYMMDD_HHMMSS>.csv`), flushing every row immediately.
- Branch `stable` remains untouched (local repository only, no remote pushes).

## Review Focus

1. **ROM Bootloader ASCII Noise Before First Valid Frame:** ESP32 reset emits raw ASCII text on UART0; `FrameDecoder` must discard invalid bytes before the first `0x00` delimiter and cleanly decode the next valid COBS+CRC frame without getting stuck. *(Pinned in Task 1 & Task 5)*
2. **Oversized Non-Delimited Byte Flood:** More than `MAX_FRAME_BYTES` (128) non-zero bytes without `0x00` must enter an overflow-discard state and recover cleanly after the next `0x00` delimiter without panicking. *(Pinned in Task 1)*
3. **Invalid Calibration Inputs & Tare Isolation:** `NaN`, `Inf`, `0.0`, negative `known_weight_kg`, or `|raw_loaded - raw_zero| < 100` must fail with explicit `DaqError` without mutating active state; `Tare` must update offset and reset filter while leaving `cal_factor` unchanged. *(Pinned in Task 2)*
4. **24-bit Two's-Complement Sign Extension & Rail-Stuck Fault Recovery:** Negative HX711 values (`0xFFFFFF` -> `-1`, `0x800000` -> `-8388608`) must sign-extend accurately, and 3 consecutive rail values (`0x7FFFFF` / `-0x800000`) must trigger `SensorStatus::RailStuck` and clear back to `Ok` when valid readings return. *(Pinned in Task 2)*
5. **Zero-Power, Reverse-Thrust, and Single-Row CSV Plotting Edge Cases:** `Power_W <= 1e-3` must compute `Efficiency_gf_per_W = 0.0` (never `Inf`/`NaN`), reverse thrust uses `|Thrust_gf| / Power_W`, and a 1-row CSV must still render a valid PNG without axis-range panics. *(Pinned in Task 5)*

---

## File Structure Map

- `Cargo.toml` — Root host workspace (`crates/daq-proto`, `crates/daq-dsp`, `crates/daq-host`; excludes `firmware`)
- `crates/daq-proto/src/lib.rs` — `#![no_std]` wire types (`Envelope`, `Command`, `Response`, `SensorStatus`, `DaqError`) and COBS + CRC-32 encoder/decoder
- `crates/daq-dsp/src/lib.rs` — `#![no_std]` `sign_extend_24bit`, `ThrustFilter`, `CalibrationState`, `compute_cal_factor`, `compute_snapshot_stats`, `SensorHealth`
- `firmware/Cargo.toml`, `firmware/.cargo/config.toml`, `firmware/partitions.csv`, `firmware/espflash.toml` — Standalone Xtensa ESP32 Embassy crate configuration & 4 MB flash partition layout
- `firmware/src/hx711.rs` — Async GPIO 16/4 HX711 driver with critical-section SCK pulses (< 60 µs)
- `firmware/src/storage.rs` — `esp-storage` + `sequential-storage` power-loss-safe calibration store on `0x3F0000..0x400000`
- `firmware/src/protocol_io.rs` — Async UART0 framed RX/TX tasks and 100 ms stream ticker
- `firmware/src/main.rs` — `#[esp_rtos::main]` entry, `hx711_task`, `TIMG1` MWDT supervisor, boot calibration load & non-fatal initial tare
- `crates/daq-host/src/serial_client.rs` — `Transport` trait, `SerialTransport`, port auto-detection, `DaqClient` with `Ping`/`Pong` handshake and `seq` matching
- `crates/daq-host/src/logger.rs` — `ContinuousCsvWriter`, `StepCsvWriter`, power & efficiency calculation, `logs/` path helpers
- `crates/daq-host/src/plotter.rs` — `plot_csv_to_png` (3-panel Step-Snapshot & 2-panel Continuous PNG export via `plotters`)
- `crates/daq-host/src/worker.rs` — Background serial I/O worker thread & `mpsc` channels for non-blocking GUI operation
- `crates/daq-host/src/gui.rs` — `DaqApp` (`eframe::App`) with Top Bar, Live Monitor & Continuous tab (`egui_plot`), Step-Snapshot tab, and Dry Calibration tab
- `crates/daq-host/src/cli.rs` & `crates/daq-host/src/main.rs` — `clap` CLI (default launches GUI; subcommands `gui`, `step`, `continuous`, `tare`, `calibrate`, `info`, `plot`)
- `README.md` — Updated Rust + Embassy build/flash guide, wiring table, SOP, and GUI/CLI instructions

---

### Task 1: Workspace Transition & `crates/daq-proto` (`no_std` Protocol Codec)

**Files:**
- Remove (on `main` only; preserved on `stable`): `platformio.ini`, `include/config.h`, `src/main.cpp`, `host_logger/daq_logger.py`, `host_logger/plot_curves.py`, `host_logger/requirements.txt`, `plan.md`, `structure.md`
- Create: `Cargo.toml`, `crates/daq-proto/Cargo.toml`, `crates/daq-proto/src/lib.rs`
- Test: `crates/daq-proto/tests/codec_tests.rs`

**Interfaces:**
- Consumes: none
- Produces (`daq_proto`):
  - `pub const PROTOCOL_VERSION: u8 = 1;`
  - `pub const MAX_FRAME_BYTES: usize = 128;`
  - `pub struct Envelope<T> { pub version: u8, pub seq: u16, pub payload: T }`
  - `pub enum SensorStatus { Ok, Timeout, RailStuck }`
  - `pub enum DaqError { SensorTimeout, SensorRailStuck, InvalidWeight, InsufficientAdcDelta, CalibrationNotStarted, FlashStorageError, ProtocolVersionMismatch, Busy }`
  - `pub enum Command { Ping, GetInfo, Tare, CalReadZero, CalCommitLoad { known_weight_kg: f32 }, CalCancel, SetStreaming { enabled: bool }, ReadSnapshot }`
  - `pub enum Response { Pong { uptime_ms: u64 }, Info { cal_factor_counts_per_gf: f32, tare_offset_raw: i32, streaming: bool, sensor_status: SensorStatus, latest_raw_gf: f32, latest_filtered_gf: f32, cal_persisted: bool }, TareOk { new_offset_raw: i32, cal_factor_counts_per_gf: f32 }, CalZeroReady { raw_zero_baseline: i32 }, CalCommitted { cal_factor_counts_per_gf: f32, raw_zero_baseline: i32, raw_loaded: i32, verify_kgf: f32, verify_gf: f32 }, CalCancelled, StreamState { enabled: bool }, StreamSample { time_ms: u64, raw_kgf: f32, filtered_kgf: f32, filtered_gf: f32 }, Snapshot { avg_kgf: f32, avg_gf: f32, std_dev_gf: f32 }, Error(DaqError) }`
  - `pub enum CodecError { BufferTooSmall, SerializeFailed, CobsFailed, CrcMismatch, DeserializeFailed, VersionMismatch(u8) }`
  - `pub fn encode_frame<T: Serialize>(env: &Envelope<T>, out: &mut [u8; MAX_FRAME_BYTES]) -> Result<usize, CodecError>`
  - `pub fn decode_frame<T: DeserializeOwned>(cobs_body_without_zero: &[u8]) -> Result<Envelope<T>, CodecError>`
  - `pub struct FrameDecoder { ... }` with `pub const fn new() -> Self` and `pub fn push_byte<T: DeserializeOwned>(&mut self, byte: u8) -> Option<Result<Envelope<T>, CodecError>>`

- [ ] **Step 1: Transition `main` to Rust workspace skeleton**
  Remove the legacy Arduino/Python files from git index/working tree on `main` (keeping `logs/.gitkeep`, `context.md`, `docs/`, `.gitignore`, `README.md`), create root `Cargo.toml` (`members = ["crates/daq-proto"]`, `exclude = ["firmware"]`, workspace resolver `"2"`), and create `crates/daq-proto/Cargo.toml` (`serde` with `default-features = false, features = ["derive"]`, `postcard` `default-features = false`, `cobs` `default-features = false`, `crc`).

- [ ] **Step 2: Write the failing protocol tests in `crates/daq-proto/tests/codec_tests.rs`**
  Write tests covering:
  ```rust
  #[test] fn roundtrip_all_commands_and_responses() { /* encode_frame -> decode_frame for every Command & Response variant; verify trailing 0x00 and exact field equality */ }
  #[test] fn rejects_single_bit_flip_crc() { /* flip 1 bit inside encoded frame body -> Err(CodecError::CrcMismatch) */ }
  #[test] fn rejects_protocol_version_mismatch() { /* encode Envelope with version = 99 -> Err(CodecError::VersionMismatch(99)) */ }
  #[test] fn recovers_from_rom_bootloader_ascii_noise() { /* feed b"ets Jun  8 2016 00:22:57\r\nrst:0x1\r\n" followed by a valid encoded Pong frame into FrameDecoder -> ignores/errors garbage, then yields Ok(Pong) */ }
  #[test] fn recovers_from_oversized_non_delimited_flood() { /* feed 200 non-zero bytes, then 0x00, then valid encoded Ping frame -> yields Err(CodecError::BufferTooSmall) on delimiter, then Ok(Ping) on next frame */ }
  ```

- [ ] **Step 3: Run test to verify it fails**
  Run: `cargo test -p daq-proto`
  Expected: FAIL with missing types/functions in `daq_proto`.

- [ ] **Step 4: Implement `crates/daq-proto/src/lib.rs` (`#![no_std]`)**
  Implement all types in the Interfaces block, using `crc::Crc::<u32>::new(&crc::CRC_32_ISO_HDLC)` appended as 4 little-endian bytes after `postcard::to_slice`, COBS-encoded into `out` with trailing `0x00`. Implement `FrameDecoder` with fixed `[u8; MAX_FRAME_BYTES]` buffer, `len: usize`, and `overflowed: bool` flag (resets cleanly upon seeing `0x00`).

- [ ] **Step 5: Run tests to verify they pass**
  Run: `cargo test -p daq-proto`
  Expected: PASS (5 tests passing, 0 warnings).

- [ ] **Step 6: Commit**
  ```bash
  git add -A
  git commit -m "feat(proto): transition main workspace and add no_std COBS+CRC32 daq-proto"
  ```

---

### Task 2: `crates/daq-dsp` (`no_std` Filter, Calibration Math, Snapshot Stats & Fault Health)

**Files:**
- Modify: `Cargo.toml` (add `"crates/daq-dsp"` to workspace `members`)
- Create: `crates/daq-dsp/Cargo.toml`, `crates/daq-dsp/src/lib.rs`
- Test: `crates/daq-dsp/tests/dsp_tests.rs`

**Interfaces:**
- Consumes: `daq_proto::{DaqError, SensorStatus}`
- Produces (`daq_dsp`):
  - Constants: `MEDIAN_WINDOW: usize = 5`, `EMA_ALPHA: f32 = 0.35`, `DEFAULT_CAL_FACTOR: f32 = 100.0`, `MIN_CAL_ADC_DELTA: i32 = 100`, `CALIBRATION_SAMPLES: usize = 30`, `TARE_SAMPLES: usize = 25`, `SNAPSHOT_SAMPLES: usize = 20`, `VERIFY_SAMPLES: usize = 10`, `RAIL_FAULT_THRESHOLD: u8 = 3`
  - `pub const fn sign_extend_24bit(raw24: u32) -> i32`
  - `pub struct ThrustFilter { ... }` with `pub const fn new() -> Self`, `pub fn reset(&mut self)`, `pub fn update(&mut self, raw_gf: f32) -> f32`, `pub fn latest_raw_gf(&self) -> f32`, `pub fn latest_filtered_gf(&self) -> f32`
  - `pub struct SnapshotStats { pub avg_kgf: f32, pub avg_gf: f32, pub std_dev_gf: f32 }`
  - `pub fn compute_cal_factor(raw_zero: i32, raw_loaded: i32, known_weight_kg: f32) -> Result<f32, DaqError>`
  - `pub fn compute_snapshot_stats(samples_gf: &[f32; SNAPSHOT_SAMPLES]) -> SnapshotStats`
  - `pub struct CalibrationState { ... }` with `pub fn new(cal_factor: f32, persisted: bool) -> Self`, `pub fn raw_to_gf(&self, raw_adc: i32) -> f32`, `pub fn apply_tare(&mut self, zero_avg_raw: i32)`, `pub fn begin_calibration(&mut self, raw_zero_baseline: i32)`, `pub fn commit_calibration(&mut self, raw_loaded: i32, known_weight_kg: f32) -> Result<f32, DaqError>`, `pub fn cancel_calibration(&mut self)`, getters `cal_factor()`, `tare_offset_raw()`, `is_persisted()`, `pending_zero_baseline()`
  - `pub struct SensorHealth { ... }` with `pub const fn new() -> Self`, `pub fn record_raw(&mut self, raw_adc: i32) -> SensorStatus`, `pub fn record_timeout(&mut self) -> SensorStatus`, `pub fn status(&self) -> SensorStatus`

- [ ] **Step 1: Add `crates/daq-dsp` to workspace & write failing tests in `crates/daq-dsp/tests/dsp_tests.rs`**
  Write tests covering:
  ```rust
  #[test] fn sign_extend_24bit_boundaries() { assert_eq!(sign_extend_24bit(0x000000), 0); assert_eq!(sign_extend_24bit(0x7FFFFF), 8_388_607); assert_eq!(sign_extend_24bit(0x800000), -8_388_608); assert_eq!(sign_extend_24bit(0xFFFFFF), -1); }
  #[test] fn median5_rejects_single_spike_and_ema_converges() { /* feed [100.0, 100.0, 9999.0, 100.0, 100.0] -> filtered remains ~100.0; verify reset() clears history */ }
  #[test] fn calibration_rejects_invalid_inputs_and_computes_valid_factor() { /* NaN, Inf, 0.0, -1.5 -> InvalidWeight; delta 50 -> InsufficientAdcDelta; delta 250_000 for 2.5 kg -> 100.0 counts/gf */ }
  #[test] fn tare_updates_offset_only_without_mutating_cal_factor() { /* set cal_factor=215.5, apply_tare(12345) -> tare_offset_raw()==12345 && cal_factor()==215.5 */ }
  #[test] fn snapshot_stats_mean_and_population_stddev() { /* 20 known values -> verify avg_gf, avg_kgf, std_dev_gf within 1e-4 */ }
  #[test] fn sensor_health_trips_rail_stuck_on_3_consecutive_and_recovers() { /* 2x 0x7FFFFF -> Ok; 3rd -> RailStuck; valid reading 1000 -> Ok; record_timeout -> Timeout */ }
  ```

- [ ] **Step 2: Run test to verify it fails**
  Run: `cargo test -p daq-dsp`
  Expected: FAIL with missing crate/items.

- [ ] **Step 3: Implement `crates/daq-dsp/src/lib.rs` (`#![no_std]`)**
  Use `libm::sqrtf` for standard deviation, insertion sort over `[f32; MEDIAN_WINDOW]` for median, and guard `CalibrationState::new` against `NaN`/`Inf`/`|cal| < 1e-5` by falling back to `DEFAULT_CAL_FACTOR`.

- [ ] **Step 4: Run tests to verify they pass**
  Run: `cargo test -p daq-dsp`
  Expected: PASS (all tests passing, 0 warnings).

- [ ] **Step 5: Commit**
  ```bash
  git add Cargo.toml crates/daq-dsp
  git commit -m "feat(dsp): add no_std Median+EMA filter, calibration math, and fault detection"
  ```

---

### Task 3: `firmware/` Scaffolding, Partition Table, HX711 Driver & Flash Storage

**Files:**
- Create: `firmware/Cargo.toml`, `firmware/.cargo/config.toml`, `firmware/partitions.csv`, `firmware/espflash.toml`, `firmware/src/hx711.rs`, `firmware/src/storage.rs`, `firmware/src/main.rs` (minimal compile stub for Task 3 check)

**Interfaces:**
- Consumes: `daq_proto::DaqError`, `daq_dsp::sign_extend_24bit`
- Produces:
  - `firmware/partitions.csv`: `nvs` (optional or omitted), `factory` app at `0x10000` size `0x300000`, `cal_store` data (`0x40`) at `0x3F0000` size `0x10000`
  - `Hx711Driver<'d>` in `firmware/src/hx711.rs`:
    - `pub fn new(dout: Input<'d>, sck: Output<'d>) -> Self`
    - `pub async fn read_raw_timeout(&mut self, timeout_ms: u64) -> Result<i32, DaqError>`
    - `pub async fn read_average(&mut self, samples: usize, timeout_ms: u64) -> Result<i32, DaqError>`
  - `CalibrationStorage<'d>` in `firmware/src/storage.rs`:
    - `pub const CAL_PARTITION_RANGE: core::ops::Range<u32> = 0x3F0000..0x400000;`
    - `pub fn new(flash: FlashStorage<'d>) -> Self`
    - `pub async fn load_cal_factor(&mut self) -> Option<f32>`
    - `pub async fn save_cal_factor(&mut self, cal_factor: f32) -> Result<(), DaqError>`

- [ ] **Step 1: Create `firmware/` configuration & `partitions.csv`**
  Configure `firmware/.cargo/config.toml` for `target = "xtensa-esp32-none-elf"`, `unstable.build-std = ["core"]`, and `runner = "espflash flash --monitor --partition-table partitions.csv"` (note: during production runtime use `daq-host`, not monitor). Configure `firmware/Cargo.toml` with `esp-hal` (`esp32`, `unstable`), `esp-rtos` (`esp32`, `embassy`), `esp-bootloader-esp-idf` (`esp32`), `embassy-executor`, `embassy-time`, `embassy-sync`, `esp-storage` (`esp32`), `sequential-storage`, `critical-section`, and path deps `daq-proto` + `daq-dsp`. Configure `firmware/espflash.toml` pointing to `partitions.csv`.

- [ ] **Step 2: Implement `firmware/src/hx711.rs`**
  Ensure `SCK` starts LOW; await `self.dout.wait_for_low()` inside `embassy_time::with_timeout(Duration::from_millis(timeout_ms), ...)`; execute 25 clock pulses (Channel A, Gain 128) inside `critical_section::with` using `esp_hal::delay::Delay` (~1–2 µs high, ~1–2 µs low) so SCK never stays high > 60 µs; return `sign_extend_24bit(raw24)`. Accumulate `read_average` in `i64` to prevent overflow.

- [ ] **Step 3: Implement `firmware/src/storage.rs`**
  Wrap `esp_storage::FlashStorage` with `sequential_storage::map` (using `NoCache` and a fixed stack data buffer `[u8; 64]`) over `CAL_PARTITION_RANGE` (`0x3F0000..0x400000`). Store a fixed key `1u8` -> `cal_factor.to_le_bytes()` (`[u8; 4]`). Validate loaded float is finite and `|v| >= 1e-5`; return `None` on virgin or corrupt flash without panicking.

- [ ] **Step 4: Verify Xtensa cross-compilation**
  Run: `bash -c 'source /home/rusdy/export-esp.sh && cd firmware && cargo +esp check --release'`
  Expected: Compiles cleanly with 0 errors and 0 warnings (no `alloc`, no `std`).

- [ ] **Step 5: Commit**
  ```bash
  git add firmware
  git commit -m "feat(firmware): add ESP32 Embassy scaffold, partitions, HX711 driver, and flash storage"
  ```

---

### Task 4: `firmware/` Embassy Tasks, UART0 Framed Protocol & MWDT Hardware Watchdog

**Files:**
- Create: `firmware/src/protocol_io.rs`
- Modify: `firmware/src/main.rs`

**Interfaces:**
- Consumes: `daq_proto::*`, `daq_dsp::*`, `Hx711Driver`, `CalibrationStorage`
- Produces: Complete flashable ESP32 binary image (`firmware/target/xtensa-esp32-none-elf/release/daq-firmware`)

- [ ] **Step 1: Implement `firmware/src/protocol_io.rs`**
  Define static `embassy_sync::channel::Channel` queues (`CMD_CHAN`, `RESP_CHAN`), `Watch` for latest `StreamSnapshot { time_ms, raw_kgf, filtered_kgf, filtered_gf }`, atomic `STREAMING_ACTIVE`, atomic `SENSOR_BUSY`, and atomic heartbeat counters (`HEARTBEAT_HX711`, `HEARTBEAT_UART_RX`).
  - `uart_rx_task`: reads UART0 RX async bytes into `FrameDecoder`, bumps `HEARTBEAT_UART_RX` periodically (even when idle via `with_timeout`), and pushes valid `Envelope<Command>` to `CMD_CHAN` (replies `Error(ProtocolVersionMismatch)` on version mismatch; drops malformed CRC frames silently).
  - `uart_tx_task`: selects between `RESP_CHAN.receive()` and a 100 ms `embassy_time::Ticker`; emits `StreamSample` (`seq = 0`) only when `STREAMING_ACTIVE && !SENSOR_BUSY`. Encodes all outgoing frames via `daq_proto::encode_frame` into a fixed `[u8; MAX_FRAME_BYTES]` buffer and writes asynchronously to UART0 TX.

- [ ] **Step 2: Implement `firmware/src/main.rs`**
  - Include `esp_bootloader_esp_idf::esp_app_desc!();` and clean panic handler (resets CPU via `esp_hal::system::software_reset()` rather than hanging silently, zero raw UART0 spam).
  - In `#[esp_rtos::main]`: initialize `esp_hal::init`, start `esp_rtos::start(timg0.timer0)`, configure UART0 (`115200 8N1`, async) split into RX/TX, configure `GPIO 16` (`Input`, `Pull::None`) & `GPIO 4` (`Output`, `Level::Low`), configure `TIMG1` MWDT (5 s timeout).
  - Spawn `hx711_task`, `uart_rx_task`, `uart_tx_task`.
  - In `hx711_task`: load `cal_factor` from `CalibrationStorage`, attempt non-fatal initial 25-sample tare, then loop selecting between incoming `CMD_CHAN` commands (`Ping`, `GetInfo`, `Tare`, `CalReadZero`, `CalCommitLoad`, `CalCancel`, `SetStreaming`, `ReadSnapshot`) and continuous HX711 sampling, updating `SensorHealth`, `ThrustFilter`, and `HEARTBEAT_HX711`. Set `SENSOR_BUSY = true` during multi-sample commands (`Tare`, `CalReadZero`, `CalCommitLoad`, `ReadSnapshot`).
  - In `main` supervisor loop: every 1 s verify both `HEARTBEAT_HX711` and `HEARTBEAT_UART_RX` advanced (or reset check window appropriately) before feeding `TIMG1` MWDT.

- [ ] **Step 3: Verify full release build & ESP32 image creation**
  Run: `bash -c 'source /home/rusdy/export-esp.sh && cd firmware && cargo +esp build --release && espflash save-image --chip esp32 --partition-table partitions.csv target/xtensa-esp32-none-elf/release/daq-firmware /tmp/daq-firmware-check.bin && rm -f /tmp/daq-firmware-check.bin'`
  Expected: Build succeeds with 0 warnings and `espflash save-image` succeeds cleanly.

- [ ] **Step 4: Commit**
  ```bash
  git add firmware/src/main.rs firmware/src/protocol_io.rs
  git commit -m "feat(firmware): implement Embassy tasks, UART0 COBS framing, and MWDT watchdog"
  ```

---

### Task 5: `crates/daq-host` Serial Client, CSV Loggers & Offline PNG Plotter

**Files:**
- Modify: `Cargo.toml` (add `"crates/daq-host"` to workspace `members`)
- Create: `crates/daq-host/Cargo.toml`, `crates/daq-host/src/lib.rs`, `crates/daq-host/src/serial_client.rs`, `crates/daq-host/src/logger.rs`, `crates/daq-host/src/plotter.rs`
- Test: `crates/daq-host/tests/host_core_tests.rs`

**Interfaces:**
- Consumes: `daq_proto::*`
- Produces (`daq_host`):
  - `pub trait ByteTransport: Send { fn write_all(&mut self, buf: &[u8]) -> std::io::Result<()>; fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize>; }`
  - `pub fn list_candidate_ports() -> Vec<PortChoice>` & `pub fn auto_detect_port() -> Option<String>`
  - `pub struct DaqClient<T: ByteTransport>` with `pub fn connect_and_handshake(transport: T, timeout: Duration) -> Result<Self, HostError>`, `pub fn send_command(&mut self, cmd: Command, timeout: Duration) -> Result<Response, HostError>`, `pub fn poll_next_response(&mut self, timeout: Duration) -> Result<Option<Envelope<Response>>, HostError>`
  - `pub struct StepRow { pub step_index: u32, pub timestamp_iso: String, pub throttle_dshot_pct: f64, pub voltage_v: f64, pub current_a: f64, pub power_w: f64, pub thrust_kgf: f64, pub thrust_gf: f64, pub thrust_stddev_gf: f64, pub efficiency_gf_per_w: f64 }`
  - `pub fn compute_power_and_efficiency(voltage_v: f64, current_a: f64, thrust_gf: f64) -> (f64, f64)`
  - `pub struct ContinuousCsvWriter` & `pub struct StepCsvWriter` (immediate `flush()` per row)
  - `pub fn plot_csv_to_png(csv_path: &Path, output_png: &Path) -> Result<PlotKind, HostError>` & `pub fn find_latest_csv(logs_dir: &Path) -> Option<PathBuf>`

- [ ] **Step 1: Add `crates/daq-host` to workspace & write failing tests in `crates/daq-host/tests/host_core_tests.rs`**
  Write tests covering:
  ```rust
  #[test] fn handshake_ignores_rom_boot_noise_and_syncs_pong() { /* MockTransport returns ASCII boot text + valid COBS Pong -> connect_and_handshake succeeds */ }
  #[test] fn power_and_efficiency_handles_zero_power_and_reverse_thrust() { assert_eq!(compute_power_and_efficiency(16.0, 0.0, -500.0), (0.0, 0.0)); let (p, e) = compute_power_and_efficiency(16.0, 10.0, -2000.0); assert!((p - 160.0).abs() < 1e-6); assert!((e - 12.5).abs() < 1e-6); }
  #[test] fn step_and_continuous_csv_headers_match_spec_exact() { /* write rows to temp files, assert exact header lines and flushed row contents */ }
  #[test] fn plotter_renders_step_3panel_single_row_and_continuous_2panel_pngs() { /* synthetic Step CSV (multi-row with negative thrust & 0W row), 1-row Step CSV, and Continuous CSV -> plot_csv_to_png produces files starting with PNG magic bytes \x89PNG\r\n\x1a\n */ }
  ```

- [ ] **Step 2: Run test to verify it fails**
  Run: `cargo test -p daq-host --test host_core_tests`
  Expected: FAIL with missing modules/items.

- [ ] **Step 3: Implement `serial_client.rs`, `logger.rs`, and `plotter.rs`**
  - `serial_client.rs`: implement `SerialTransport` over `serialport`, preferred keyword detection (`USB`, `UART`, `CP210`, `CH340`, `FTDI`, `ACM`), `seq` counter starting at `1` (wrapping skip `0`), `Ping` retry handshake discarding ROM boot garbage, and skipping unsolicited `StreamSample` (`seq == 0`) when awaiting a specific command reply.
  - `logger.rs`: exact CSV headers from spec, `chrono::Local::now()` ISO timestamps, immediate `writer.flush()`.
  - `plotter.rs`: `plotters` `BitMapBackend` (e.g., `1920x640` for 3-panel Step-Snapshot with `±StdDev` error bars & dual-axis Power/Current, `1400x800` for 2-panel Continuous time-series). Guard min==max axis ranges by adding padding (so single-row CSVs never panic).

- [ ] **Step 4: Run tests to verify they pass**
  Run: `cargo test -p daq-host --test host_core_tests`
  Expected: PASS (all tests passing, valid PNGs generated).

- [ ] **Step 5: Commit**
  ```bash
  git add Cargo.toml crates/daq-host
  git commit -m "feat(host): add serial client, CSV loggers, and offline plotters PNG generator"
  ```

---

### Task 6: `crates/daq-host` Native Desktop GUI (`eframe`/`egui` + `egui_plot`) & CLI Subcommands

**Files:**
- Modify: `crates/daq-host/Cargo.toml` (add `eframe`, `egui_plot` matched minor versions, `clap`)
- Create: `crates/daq-host/src/worker.rs`, `crates/daq-host/src/gui.rs`, `crates/daq-host/src/cli.rs`, `crates/daq-host/src/main.rs`
- Modify: `crates/daq-host/src/lib.rs` (export new modules)

**Interfaces:**
- Consumes: `serial_client::*`, `logger::*`, `plotter::*`, `daq_proto::*`
- Produces: Single binary `daq-host` (`target/release/daq-host`):
  - `daq-host` (no args) or `daq-host gui [--port ...] [--baud 115200]` -> launches native desktop GUI
  - `daq-host step|continuous|tare|calibrate|info [--port ...] [--baud 115200]` -> headless CLI operations
  - `daq-host plot [CSV_PATH] [-o OUTPUT_PNG]` -> offline PNG plot export

- [ ] **Step 1: Implement `crates/daq-host/src/worker.rs`**
  Dedicated `std::thread` owning `Option<DaqClient<SerialTransport>>` and optional `ContinuousCsvWriter`, communicating with UI via `mpsc::Sender<UiToWorker>` and `mpsc::Receiver<WorkerToUi>` (with `egui::Context::request_repaint()` callback on incoming samples/events so UI stays responsive at 60 FPS and never blocks on serial timeouts).

- [ ] **Step 2: Implement `crates/daq-host/src/gui.rs`**
  Implement `DaqApp` (`eframe::App`):
  - **Top Bar:** Serial port dropdown + Refresh button, Connect/Disconnect button, connection & `SensorStatus` badge (`OK` / `Timeout` / `RailStuck`), active `cal_factor` display (`counts/gf`, persisted badge), and one-click **In-Water Tare** button.
  - **Tab 1 — Live Monitor & Continuous Log:** Large real-time readout (`kgf` and `gf`), rolling `egui_plot::Plot` comparing `Raw (kgf)` vs `Filtered (kgf)`, and **Start/Stop Record CSV** button saving to `logs/continuous_<timestamp>.csv` + **Export PNG** button.
  - **Tab 2 — Step-Snapshot Test:** Numeric inputs for `Throttle_DShot_%`, `Voltage_V`, `Current_A` + **Take Snapshot (20 samples)** button (creates `logs/step_test_<timestamp>.csv` automatically on first step and appends/flushes every step), scrollable data table (`Step`, `Throttle`, `V`, `A`, `W`, `Thrust kgf/gf ± StdDev`, `Eff gf/W`), live 3-panel `egui_plot` curves (*Thrust vs Throttle*, *Power & Current vs Throttle*, *Efficiency vs Thrust*), **New Session** button, and **Export PNG** button (calls `plot_csv_to_png`).
  - **Tab 3 — Dry Calibration Wizard:** Explicit 2-step flow: Step 1 (*Remove all load -> Read Zero Baseline* showing raw ADC), Step 2 (input known weight in `kg` -> *Commit & Save to Flash*, showing verification `kgf`/`gf` & new `cal_factor`), plus *Cancel* button.
  - Bottom status/toast bar displaying exact `DaqError` or success messages.

- [ ] **Step 3: Implement `crates/daq-host/src/cli.rs` and `crates/daq-host/src/main.rs`**
  Wire `clap` subcommands (`gui`, `step`, `continuous`, `tare`, `calibrate`, `info`, `plot`) with default action launching `gui::run_gui(...)`. Implement clean `Ctrl+C` handling for `continuous` CLI mode (sending `SetStreaming { enabled: false }` before exit).

- [ ] **Step 4: Build & smoke-test `daq-host` binary**
  Run: `cargo test --workspace && cargo build --release -p daq-host && ./target/release/daq-host --help`
  Expected: All tests pass, release binary compiles cleanly on Linux Wayland/X11 with 0 errors, `--help` displays all subcommands.

- [ ] **Step 5: Commit**
  ```bash
  git add crates/daq-host
  git commit -m "feat(host): add native egui desktop GUI and clap CLI subcommands"
  ```

---

### Task 7: Documentation & Full End-to-End Verification

**Files:**
- Modify: `README.md`

**Interfaces:**
- Documents final Rust + Embassy architecture, wiring table, flashing with `espflash` + `firmware/partitions.csv`, `daq-host` GUI & CLI usage, Dry Calibration vs In-Water Tare SOP, and branch layout (`stable` = Arduino/Python, `main` = Rust).

- [ ] **Step 1: Update `README.md`**
  Update `README.md` to cover:
  - Branch note (`stable` = legacy Arduino + Python, `main` = Rust + Embassy + Native GUI).
  - Complete ESP32 $\leftrightarrow$ HX711 $\leftrightarrow$ Load Cell wiring table (unchanged: `3V3`, `GND`, `GPIO 16` DOUT, `GPIO 4` SCK).
  - Building & flashing firmware (`source ~/export-esp.sh && cd firmware && cargo +esp build --release`, `espflash flash --partition-table partitions.csv ...`).
  - Running `daq-host` (native GUI default + CLI subcommands `step`, `continuous`, `tare`, `calibrate`, `info`, `plot`).
  - SOP: Dry Calibration vs In-Water Tare, plus fault indicator meanings (`Timeout`, `RailStuck`).

- [ ] **Step 2: Run full workspace + firmware verification**
  Run:
  ```bash
  cargo test --workspace && cargo clippy --workspace --all-targets -- -D warnings && cargo build --release -p daq-host && bash -c 'source /home/rusdy/export-esp.sh && cd firmware && cargo +esp build --release'
  ```
  Expected: All host unit/integration tests pass, `clippy` passes cleanly, release host GUI binary builds, and release Xtensa ESP32 firmware builds with 0 errors.

- [ ] **Step 3: Commit**
  ```bash
  git add README.md
  git commit -m "docs: update README for Rust Embassy firmware and native GUI host"
  ```

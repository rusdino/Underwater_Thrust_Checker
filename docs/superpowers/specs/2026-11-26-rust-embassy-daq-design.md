# Design Specification: Underwater Thruster Load Cell DAQ (Rust + Embassy Rebuild)

**Date:** 2026-11-26  
**Target Branch:** `main` (existing Arduino + Python implementation preserved on local branch `stable`)

---

## 1. Intent & The Why

Rebuild the entire **Underwater Thruster Load Cell DAQ** system—both the ESP32 firmware and the host PC logger/plotter—in **Rust** to maximize memory safety, runtime determinism, and end-to-end data integrity during physical water-tank thruster characterization.

The existing Arduino + Python prototype on branch `stable` works functionally, but relies on C++ runtime libraries, dynamic heap usage (`String`, FreeRTOS/Arduino runtime), and unframed ASCII serial parsing. Moving to a zero-heap `no_std` Embassy firmware paired with a Rust host CLI sharing a compile-time-checked binary protocol eliminates whole classes of silent runtime bugs (memory corruption, heap fragmentation, HX711 bus races, dropped/corrupted serial lines, and silent sensor hangs).

---

## 2. Goals, Non-Goals, and Anti-Goals

### Goals
1. **Zero-Heap Bare-Metal Firmware (`no_std`):** Run on `esp32doit-devkit-v1` using `esp-hal` (1.0+) and `esp-rtos` (Embassy async runtime) with zero dynamic heap allocation (`no alloc`) and no C/ESP-IDF/FreeRTOS layer.
2. **Feature Parity with Pure Load Cell DAQ Spec:**
   - HX711 on `GPIO 16` (`DOUT`) and `GPIO 4` (`SCK`), powered at `3V3`.
   - Digital filtering: 5-sample Median filter followed by Exponential Moving Average (EMA, $\alpha = 0.35$).
   - Strict separation between **Dry Scale Calibration** (30-sample zero baseline, user weight input in **kg**, 30-sample loaded reading, `cal_factor = (raw_loaded - raw_zero) / (known_weight_kg * 1000.0)`, persisted to flash, 10-sample verification) and **In-Water Tare** (25-sample offset-only zeroing in RAM without modifying persisted `cal_factor`).
   - **Continuous Stream** at 10 Hz (`100 ms` interval) outputting raw & filtered thrust (`kgf`, `gf`).
   - **Single Snapshot** taking 20 consecutive fresh filtered samples and returning average (`kgf`, `gf`) and sample standard deviation (`gf`).
3. **Hardened Field Reliability:**
   - Hardware watchdog (`TIMG1` MWDT) fed only when core tasks report liveness.
   - Critical-section-protected HX711 bit-banging so SCK high pulses never exceed 60 µs (preventing accidental HX711 power-down).
   - Explicit HX711 fault detection (ready timeout and consecutive rail-stuck `0x7FFFFF` / `-0x800000` readings).
   - Power-loss-safe, wear-leveled flash persistence for calibration data via `esp-storage` + `sequential-storage` on a dedicated partition that firmware reflashes will not erase.
   - Compile-time shared binary serial protocol (`daq-proto`: `postcard` + COBS framing + CRC-32 + sequence numbers).
4. **Full Rust Host Tooling (`daq-host`):**
   - Single compiled Rust binary replacing `host_logger/daq_logger.py` and `host_logger/plot_curves.py`, providing a **native desktop GUI** (`eframe`/`egui` + `egui_plot`) by default—with live rolling plots, Step-Snapshot form/table/live curves, Dry Calibration wizard, one-click In-Water Tare, and high-res PNG export (`plotters`)—while retaining headless CLI subcommands (`step`, `continuous`, `tare`, `calibrate`, `info`, `plot`).
   - Auto-detects serial port with `Ping`/`Pong` device handshake, supports Continuous CSV logging, Interactive Step-Snapshot CSV logging (manual `Throttle_DShot_%`, `Voltage_V`, `Current_A` -> computed `Power_W` & `Efficiency_gf_per_W`), and high-resolution PNG curve plotting via `plotters`.
5. **Host-Testable Core Logic:** Protocol framing/CRC, DSP filtering, calibration math, and fault logic live in pure `#![no_std]` library crates tested on the host via `cargo test`.

### Non-Goals
- Adding ESC signal generation (PWM/DShot) or I2C voltage/current sensors to the ESP32—electrical isolation of the Wheatstone bridge remains strictly preserved.
- Supporting non-Xtensa MCUs (e.g., STM32, ESP32-C3/C6) or RTIC.
- Maintaining backwards wire compatibility with the old plain-ASCII Arduino commands (`c`, `t`, `s`, `r`, `p`).
- Building a web/browser frontend (Tauri/WebView/Node.js) or pushing to a remote git repository.

### Anti-Goals (Failure Conditions)
- **Silent data corruption:** Truncated, bit-flipped, or ROM-bootloader-interleaved serial bytes being accepted as valid thrust measurements or written to CSV.
- **Silent hangs:** Unplugged or stalled HX711 causing the firmware to block forever instead of returning an explicit error or resetting via watchdog.
- **Tare clobbering calibration:** Running in-water tare ever mutating or erasing persisted `cal_factor`.
- **Flash collision or power-loss corruption:** Writing calibration data into firmware flash space or losing calibration if power drops mid-write.
- **Reachable runtime panics:** Any `unwrap()`/`expect()` reachable from malformed serial input, invalid user numbers (`NaN`/`Inf`/zero), sensor timeouts, or flash I/O errors.

---

## 3. Constraints & Environment

- **Hardware:** `esp32doit-devkit-v1` (Xtensa LX6, 4 MB Flash, 320 KB RAM), HX711 (`VCC -> 3V3`, `GND -> GND`, `DOUT -> GPIO 16`, `SCK -> GPIO 4`), UART0 USB bridge at `115200` baud `8N1`.
- **Local Toolchain (Verified Installed):**
  - Host Rust: `stable-x86_64-unknown-linux-gnu`
  - Xtensa Rust: `esp` (`rustc 1.97.0-nightly`, env script at `/home/rusdy/export-esp.sh`)
  - Flasher: `espflash 4.7.0`
- **Git Workflow:** Local repository only. Branch `stable` preserves the working Arduino + Python codebase; branch `main` hosts the new Rust codebase (replacing the legacy files on `main` when implementation begins, keeping `logs/`).

---

## 4. Approaches Considered

**Dropped upfront:** **RTIC** was ruled out because it targets ARM Cortex-M and RISC-V and lacks mature support for the Xtensa LX6 architecture on `esp32doit-devkit-v1`.

| Approach | Summary | Trade-offs |
| :--- | :--- | :--- |
| **1. Embassy `no_std` + Shared Binary Protocol (`postcard` + COBS + CRC-32) + Rust Host** *(Chosen)* | Zero-heap bare-metal `esp-hal` + `esp-rtos` firmware, `sequential-storage` flash, shared `daq-proto` crate (`serde` + `postcard` + COBS + CRC-32), single Rust `daq-host` CLI + `plotters`. | **Pros:** Strictest memory safety (no C runtime, no heap), zero manual text parsing bugs, compile-time contract between ESP32 and PC, CRC-32 catches corruption & discards ESP32 ROM boot text cleanly. **Cons:** Cannot manually type commands in a raw serial terminal—all interaction goes through `daq-host`. |
| **2. Embassy `no_std` + Shared NMEA-Style Text Protocol (CRC-16) + Rust Host** | Same `no_std` Embassy firmware & `daq-host`, but wire format is human-readable text lines with CRC-16 suffix (`$SNAP,...*XX\n`). | **Pros:** Same MCU memory safety plus readable in plain serial monitors at the test tank. **Cons:** Still requires custom text formatting/parsing code in `no_std`. |
| **3. `esp-idf-svc` (`std` Rust on ESP-IDF + FreeRTOS) + Rust Host** | Uses Rust `std` atop C ESP-IDF + FreeRTOS with native `EspNvs`. | **Pros:** Built-in ESP-IDF NVS API. **Cons:** Heavy C/FreeRTOS runtime and heap allocator underneath, slower builds, weaker end-to-end memory-safety guarantee than pure `no_std`. |

**Decision:** **Approach 1** was selected by the user to maximize memory safety and eliminate parsing/runtime failure modes across both MCU and host.

---

## 5. System Architecture

### 5.1 Repository & Cargo Build Layout (on `main`)
Because Xtensa firmware requires the `+esp` toolchain, target `xtensa-esp32-none-elf`, and `-Z build-std=core`, whereas host libraries/CLI build on `stable` x86_64, the firmware is intentionally kept outside the root host workspace to prevent Cargo target/build-std conflicts:

```text
thrust_checker/
├── Cargo.toml                  # Host workspace: members = ["crates/daq-proto", "crates/daq-dsp", "crates/daq-host"], exclude = ["firmware"]
├── crates/
│   ├── daq-proto/              # #![no_std] shared wire types + postcard/COBS/CRC-32 codec
│   ├── daq-dsp/                # #![no_std] Median-5 + EMA filter, calibration & snapshot math, sanity checks
│   └── daq-host/               # std Rust native GUI (eframe/egui + egui_plot), CLI (clap), serial/CSV, PNG plotter (plotters)
│       └── src/
│           ├── main.rs         # Entry point (default GUI or clap CLI subcommand dispatch)
│           ├── cli.rs          # Headless CLI subcommands (step, continuous, tare, calibrate, info, plot)
│           ├── gui.rs          # eframe/egui desktop UI (Top Bar + 3 tabs)
│           ├── worker.rs       # Dedicated background serial I/O worker thread & mpsc channels
│           ├── serial_client.rs# Transport trait, SerialTransport, port auto-detect, Ping/Pong handshake
│           ├── logger.rs       # ContinuousCsvWriter & StepCsvWriter (immediate flush)
│           └── plotter.rs      # Offline PNG curve generator (plotters BitMapBackend)
├── firmware/                   # Standalone #![no_std] ESP32 Embassy binary crate
│   ├── Cargo.toml              # Depends on ../crates/daq-proto and ../crates/daq-dsp
│   ├── .cargo/config.toml      # target = "xtensa-esp32-none-elf", build-std = ["core"], espflash runner
│   ├── partitions.csv          # Explicit 4 MB partition table with dedicated calibration storage partition
│   └── src/
│       ├── main.rs             # esp-hal + esp-rtos entry, task spawning, MWDT watchdog
│       ├── hx711.rs            # Interrupt-driven async HX711 driver with critical-section SCK timing
│       ├── storage.rs          # esp-storage + sequential-storage calibration persistence
│       └── protocol_io.rs      # Async UART0 COBS/CRC RX & TX framing tasks
├── logs/                       # Runtime CSV and PNG outputs
├── docs/superpowers/specs/     # Design specifications
├── context.md                  # Hardware & mechanical rig context
└── README.md                   # Updated Rust build, flash, wiring, SOP & CLI usage guide
```

### 5.2 Shared Protocol (`crates/daq-proto`, `#![no_std]`)
- **Wire Frame Format:** `COBS_encode(postcard_serialize(Envelope) || crc32_ieee_le(4 bytes)) || 0x00`
- **Frame Size Bound:** Fixed `MAX_FRAME_BYTES = 128` bytes (zero dynamic allocation).
- **Envelope:**
  ```rust
  pub const PROTOCOL_VERSION: u8 = 1;

  pub struct Envelope<T> {
      pub version: u8,
      pub seq: u16,      // Matches request->response; 0 for unsolicited StreamSample
      pub payload: T,
  }
  ```
- **Commands (`Host -> ESP32`):**
  - `Ping` — Connectivity & protocol handshake check.
  - `GetInfo` — Query active calibration factor, tare offset, streaming flag, sensor health, latest raw/filtered thrust, and whether `cal_factor` was loaded from flash.
  - `Tare` — Execute 25-sample in-water zeroing (RAM offset only; `cal_factor` untouched).
  - `CalReadZero` — Step 1 of dry calibration: capture 30 raw ADC baseline samples with no load and store pending baseline in firmware state.
  - `CalCommitLoad { known_weight_kg: f32 }` — Step 2 of dry calibration: validate `known_weight_kg` (finite & `> 0.0`), capture 30 raw ADC loaded samples, check `|raw_loaded - raw_zero| >= MIN_CAL_ADC_DELTA` (`100` counts), compute `cal_factor`, persist to flash, apply scale & offset, reset filter, take 10-sample verification reading, return verification values.
  - `CalCancel` — Abort pending dry calibration state cleanly.
  - `SetStreaming { enabled: bool }` — Explicit idempotent stream control (replaces fragile toggle).
  - `ReadSnapshot` — Collect 20 consecutive fresh filtered samples and compute mean (`kgf`, `gf`) and population standard deviation (`gf`).
- **Responses (`ESP32 -> Host`):**
  - `Pong { uptime_ms: u64 }`
  - `Info { cal_factor_counts_per_gf: f32, tare_offset_raw: i32, streaming: bool, sensor_status: SensorStatus, latest_raw_gf: f32, latest_filtered_gf: f32, cal_persisted: bool }`
  - `TareOk { new_offset_raw: i32, cal_factor_counts_per_gf: f32 }`
  - `CalZeroReady { raw_zero_baseline: i32 }`
  - `CalCommitted { cal_factor_counts_per_gf: f32, raw_zero_baseline: i32, raw_loaded: i32, verify_kgf: f32, verify_gf: f32 }`
  - `CalCancelled`
  - `StreamState { enabled: bool }`
  - `StreamSample { time_ms: u64, raw_kgf: f32, filtered_kgf: f32, filtered_gf: f32 }`
  - `Snapshot { avg_kgf: f32, avg_gf: f32, std_dev_gf: f32 }`
  - `Error(DaqError)` (`SensorTimeout`, `SensorRailStuck`, `InvalidWeight`, `InsufficientAdcDelta`, `CalibrationNotStarted`, `FlashStorageError`, `ProtocolVersionMismatch`, `Busy`).
- **UART0 Boot-Noise Resilience:** The ESP32 ROM bootloader prints ASCII diagnostic text on UART0 at reset. Firmware emits **no** raw unframed logs to UART0 (`defmt`/panic text is not printed on UART0 during normal operation). The host COBS/CRC decoder drops any pre-sync garbage until a valid `Pong` frame arrives during connect handshake.

### 5.3 Core DSP & Calibration Math (`crates/daq-dsp`, `#![no_std]`)
- `ThrustFilter`: Fixed 5-element ring buffer + insertion-sort median (`MEDIAN_WINDOW = 5`) feeding an EMA filter (`EMA_ALPHA = 0.35f32`), with `reset()` called after calibration or tare so pre-tare readings cannot bleed through.
- `CalibrationMath`:
  - `cal_factor = (raw_loaded - raw_zero_baseline) as f32 / (known_weight_kg * 1000.0)` (units: ADC counts per gram-force `gf`).
  - `DEFAULT_CAL_FACTOR = 100.0f32` (fallback on virgin flash).
  - Rejects `NaN`, `Inf`, `|cal_factor| < 1e-5`, and `|raw_loaded - raw_zero| < 100`.
- `SnapshotStats`: Computes `avg_gf`, `avg_kgf = avg_gf / 1000.0`, and `std_dev_gf` over 20 filtered samples using `libm::sqrtf` (no `std` dependency).
- `SensorHealth`: Flags `SensorRailStuck` if 3 consecutive raw 24-bit readings equal `0x7FFFFF` (`8388607`) or `-0x800000` (`-8388608`), indicating open/shorted load cell excitation or signal lines.

### 5.4 ESP32 Firmware Design (`firmware/`)
- **Runtime:** `esp-hal` (1.0+) + `esp-rtos` using `TIMG0` timer0 for Embassy time driver and executor.
- **HX711 Driver (`hx711.rs`):**
  - Channel A, Gain 128 (25 SCK pulses per read).
  - Awaits `DOUT` low asynchronously (`Input::wait_for_low()`) wrapped in `embassy_time::with_timeout(Duration::from_millis(2000))`.
  - Executes the 25 clock/read pulses inside `critical_section::with` with ~1–2 µs pulse delays (`esp_hal::delay::Delay`) so interrupt preemption can never hold `SCK` HIGH for > 60 µs.
  - Performs 24-bit two's complement sign extension into `i32`.
- **Concurrency & Ownership (Zero Data Races):**
  - `hx711_task`: Sole owner of HX711 GPIO pins, `ThrustFilter`, calibration state machine, and flash storage handle. Continuously samples when `DOUT` asserts low, updates latest `SampleSnapshot` in an `embassy_sync::watch::Watch`, and handles serialized requests (`Tare`, `CalReadZero`, `CalCommitLoad`, `CalCancel`, `ReadSnapshot`, `GetInfo`) arriving on a bounded `embassy_sync::channel::Channel`. Streaming output is automatically paused while `Tare`, `Calibration`, or `ReadSnapshot` is active so exclusive sensor access is guaranteed.
  - `uart_rx_task`: Owns UART0 RX (`115200 8N1`). Reads bytes asynchronously into a fixed COBS accumulator, validates CRC-32 and `PROTOCOL_VERSION`, and forwards valid `Envelope<Command>` to the command channel. Drops malformed frames safely without panicking.
  - `uart_tx_task`: Owns UART0 TX. Selects between immediate command responses from `response_channel` and a 100 ms `embassy_time::Ticker` (when streaming is active and sensor is idle) to emit `StreamSample` frames.
  - **Hardware Watchdog:** Configures `TIMG1` MWDT (5-second timeout). A supervisor loop checks atomic liveness heartbeats set by `hx711_task` and `uart_rx_task` before feeding the watchdog; if either task wedges, the hardware watchdog resets the ESP32 cleanly.
- **Flash Persistence (`storage.rs` & `partitions.csv`):**
  - Custom `firmware/partitions.csv` for 4 MB flash:
    - `factory` app partition starting at `0x10000` (e.g., `3M` / `0x300000` max size).
    - Dedicated `cal_store` data partition at `0x3F0000` with size `0x10000` (64 KB = 16 sectors of 4 KB, strictly sector-aligned, far beyond the app partition so normal `espflash flash` never touches saved calibration).
  - Uses `esp-storage::FlashStorage` + `sequential-storage::map` storing a versioned key/value entry for `cal_factor: f32`. Handles flash corruption or virgin flash gracefully by returning `cal_persisted = false` and falling back to `DEFAULT_CAL_FACTOR`.
- **Boot Behavior:** Loads `cal_factor` from flash, applies scale, and attempts initial 25-sample tare (with 2 s timeout). If HX711 is disconnected at boot, firmware still boots cleanly into `SensorStatus::Timeout` so `daq-host info` reports the exact hardware fault instead of hanging.

### 5.5 Host Application: Native GUI & CLI (`crates/daq-host/`)
- **Native Desktop GUI (`eframe`/`egui` + `egui_plot`, default launch):**
  - **Background Serial Worker (`worker.rs`):** Dedicated `std::thread` owning `Option<DaqClient<SerialTransport>>` and optional `ContinuousCsvWriter`, communicating with the UI thread over `std::sync::mpsc` channels (and calling `egui::Context::request_repaint()` on incoming samples/events) so the 60 FPS UI never blocks on serial I/O or timeouts.
  - **Top Bar:** Serial port dropdown + Refresh button, Connect/Disconnect button, connection & `SensorStatus` indicator (`OK` / `Timeout` / `RailStuck`), active `cal_factor` display (`counts/gf`, persisted badge), and one-click **In-Water Tare** button.
  - **Tab 1 — Live Monitor & Continuous Log:** Large real-time readout (`kgf` & `gf`), rolling `egui_plot` chart (`Raw` vs `Filtered`), **Start/Stop Record CSV** button (`logs/continuous_<timestamp>.csv`), and **Export PNG** button.
  - **Tab 2 — Step-Snapshot Test:** Inputs for `Throttle_DShot_%`, `Voltage_V`, `Current_A` + **Take Snapshot (20 samples)** button (creates/appends/flushes `logs/step_test_<timestamp>.csv`), scrollable data table (`Power_W` & `Efficiency_gf_per_W`), live 3-panel `egui_plot` curves (*Thrust vs Throttle*, *Power & Current vs Throttle*, *Efficiency vs Thrust*), **New Session** button, and **Export PNG** button (`plotters`).
  - **Tab 3 — Dry Calibration Wizard:** 2-step flow (*Read Zero Baseline* $\to$ input known weight in `kg` $\to$ *Commit & Save to Flash* with verification `kgf`/`gf` & `Cancel`).
- **Headless CLI Fallback (`clap`):**
  - Default (no args) or `gui`: launches the native desktop GUI (`eframe`).
  - Direct subcommands: `step`, `continuous`, `tare`, `calibrate`, `info`, `plot [CSV_PATH] [-o OUTPUT_PNG]`.
  - Common serial flags: `--port <PATH>` (optional; auto-detects preferring `CP210`/`CH340`/`FTDI`/`USB`/`ACM` with selection prompt in CLI if multiple found), `--baud <RATE>` (default `115200`).
- **Connection Handshake:** On serial open, waits briefly for ESP32 auto-reset, then sends `Ping` with retries (up to 3 s) until a valid `Pong` is decoded, ensuring clean sync past ROM bootloader text.
- **CSV Log Schemas (Preserved Identically in `logs/`):**
  - Continuous (`logs/continuous_<YYYYMMDD_HHMMSS>.csv`):  
    `Host_Timestamp_ISO,Elapsed_s,ESP32_Time_ms,Thrust_Raw_kgf,Thrust_Filtered_kgf,Thrust_Filtered_gf`
  - Step-Snapshot (`logs/step_test_<YYYYMMDD_HHMMSS>.csv`):  
    `Step_Index,Timestamp_ISO,Throttle_DShot_%,Voltage_V,Current_A,Power_W,Thrust_kgf,Thrust_gf,Thrust_StdDev_gf,Efficiency_gf_per_W`  
    where `Power_W = Voltage_V * Current_A`, and `Efficiency_gf_per_W = if Power_W > 1e-3 { Thrust_gf.abs() / Power_W } else { 0.0 }`.
  - Flushes each row immediately to disk so `Ctrl+C` or power loss never loses already-recorded steps.
- **Plotting (`plotters` `BitMapBackend` -> `.png`):**
  - Auto-detects CSV mode from header columns; if no CSV path is supplied, selects the most recently modified `.csv` in `logs/`.
  - **Step-Snapshot Plot:** 3-panel high-resolution PNG (`Thrust (kgf) vs Throttle (%)` with `±StdDev` error bars, `Power (W) & Current (A) vs Throttle (%)` dual-axis, `Efficiency (gf/W) vs Thrust (kgf)`).
  - **Continuous Plot:** 2-panel time-series PNG (`Raw vs Filtered Thrust (kgf)` and `Filtered Thrust (gf)` over elapsed time).
  - Text rendering must work cleanly offline on Linux without external Python/matplotlib dependencies.

---

## 6. Verification & Testing Strategy

1. **Host Unit & Integration Tests (`cargo test`):**
   - `daq-proto`: Round-trip encode/decode for every `Command` and `Response` variant, CRC-32 bit-flip rejection, protocol version mismatch rejection, buffer-overflow guard, and recovery from leading ROM-bootloader ASCII noise before a valid COBS frame.
   - `daq-dsp`: Median-5 outlier/spike rejection, EMA step convergence, `reset()` clearing stale state, calibration factor math & negative/zero/small-delta rejection, 20-sample mean & standard deviation accuracy, and rail-stuck fault detection.
   - `daq-host`: CSV schema generation and end-to-end PNG plot rendering against synthetic Step-Snapshot and Continuous CSV fixtures (verifying non-empty valid PNG files are generated).
2. **Firmware Cross-Compilation Check:**
   - Run `source /home/rusdy/export-esp.sh && cargo +esp build --release` in `firmware/` verifying zero compiler warnings and clean Xtensa ELF generation (plus `espflash save-image --chip esp32` image check if applicable).

---

## 7. Left to the Builder

- Selecting exact compatible crate versions in `Cargo.toml` for `rustc +esp 1.97.0-nightly` and `rustc 1.100.0` (`esp-hal`, `esp-rtos`, `embassy-executor`, `embassy-time`, `embassy-sync`, `esp-storage`, `sequential-storage`, `postcard`, `cobs`, `crc`, `eframe` and `egui_plot` with matched minor versions e.g. `0.31`–`0.38`, `plotters`, `serialport`, `clap`, `csv`, `chrono`).
- Exact internal `embassy-sync` channel capacities, retry counts, and `plotters` visual styling/font configuration on Linux.
- Exact `espflash` configuration file (`espflash.toml` if helpful for automatic `partitions.csv` usage).

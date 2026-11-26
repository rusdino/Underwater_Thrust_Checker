# Implementation Plan: Underwater Thruster Load Cell DAQ

## Phase 1: Project Scaffolding & Configuration
- [x] 1.1 Buat struktur direktori: `include/`, `src/`, `host_logger/`, dan `logs/`.
- [x] 1.2 Buat `platformio.ini` untuk board `esp32doit-devkit-v1`, framework `arduino`, monitor speed `115200`, dan library dependency `bogde/HX711@^0.7.5`.
- [x] 1.3 Buat `include/config.h` yang mendefinisikan pin GPIO (`HX711_DOUT_PIN 16`, `HX711_SCK_PIN 4`), parameter filter (`MEDIAN_WINDOW 5`, `EMA_ALPHA 0.35f`), NVS keys, dan interval streaming (`100` ms).

## Phase 2: ESP32 Firmware Implementation (`src/main.cpp`)
- [x] 2.1 Implementasikan filter ringan: fungsi `computeMedian5()` dan state EMA untuk meredam osilasi mekanis batang cantilever di dalam air.
- [x] 2.2 Implementasikan inisialisasi `Preferences` (NVS) untuk memuat `cal_factor` saat boot.
- [x] 2.3 Implementasikan parser perintah Serial non-blocking (`c`, `t`, `s`, `r`, `p`, `h`).
- [x] 2.4 Implementasikan `runCalibrationOnly()` menggunakan selisih ADC mentah (`read_average(30)`) dengan input satuan **kg**, lengkap dengan validasi nilai dan penyimpanan ke NVS.
- [x] 2.5 Implementasikan `runTareOnly()` untuk meng-nol-kan offset di dalam air tanpa menimpa faktor skala.
- [x] 2.6 Implementasikan `sendSnapshotSample()` (perintah `r`) untuk mengirimkan rata-rata 20 pembacaan stabil ke script Python.

## Phase 3: Python Host Logger & Visualization (`host_logger/`)
- [x] 3.1 Buat `host_logger/requirements.txt` berisi `pyserial`, `pandas`, dan `matplotlib`.
- [x] 3.2 Buat `host_logger/daq_logger.py` dengan CLI interaktif:
  - Fitur auto-detect port serial atau input manual.
  - Trigger Tare (`t`) dan Kalibrasi (`c`) langsung dari terminal Python.
  - Mode 1: Continuous Time-Series CSV Logger.
  - Mode 2: Step-Snapshot Logger (menggabungkan pembacaan Thrust ESP32 dengan input manual Throttle DShot, Tegangan Watt Meter, dan Arus Tang Ampere).
- [x] 3.3 Buat `host_logger/plot_curves.py` untuk mem-plot grafik kurva performa thruster (Thrust, Power, Efficiency) dan menyimpannya sebagai PNG resolusi tinggi.

## Phase 4: Documentation & Verification
- [x] 4.1 Buat `README.md` berisi panduan instalasi, wiring diagram teks, SOP Kalibrasi Kering vs Tare Basah, dan cara menjalankan script Python.
- [x] 4.2 Verifikasi kompilasi firmware menggunakan `pio check` atau `pio run` (jika PlatformIO CLI terinstal di environment).
- [x] 4.3 Verifikasi sintaks script Python menggunakan `python3 -m py_compile`.

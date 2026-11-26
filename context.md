# Project Context: Underwater Thruster Load Cell DAQ (ESP32 + HX711)

## 1. System Overview
Sistem akuisisi data (DAQ) berbasis ESP32 dan ADC 24-bit HX711 untuk mengkarakterisasi gaya dorong (forward & reverse thrust) thruster bawah air (ROV).
- **Konfigurasi Mekanis:** Vertical In-Line Cantilever. Load cell kapasitas >= 20 kg dipasang berdiri vertikal di atas permukaan air. Ujung atas dibaut kaku ke bracket statis menggunakan spacer (2-3 mm), sedangkan ujung bawah menggantung bebas (3-5 cm di atas air) dan tersambung segaris dengan balok aluminium vertikal menuju thruster di dalam air. Lubang angka-8 menghadap ke samping sehingga permukaan sensitif menghadap searah dorongan horizontal thruster.
- **Isolasi Sistem:** Kontrol sinyal ESC (DShot) dan pengukuran daya (Watt Meter & Tang Ampere) dilakukan secara eksternal/terpisah untuk mencegah jitter timing dan ground-loop noise pada jembatan Wheatstone load cell.

## 2. Hardware & Pinout Specifications
- **MCU:** ESP32 DevKit V1 (`esp32doit-devkit-v1`)
- **Sensor ADC:** Modul HX711 (Sampling rate: 10 SPS default atau 80 SPS)
- **Pin Mapping:**
  - `HX711 VCC` -> `ESP32 3V3` (agar logika DOUT kompatibel 3.3V)
  - `HX711 GND` -> `ESP32 GND`
  - `HX711 DT (DOUT)` -> `GPIO 16`
  - `HX711 SCK` -> `GPIO 4`
- **Serial Interface:** UART USB @ `115200` baud, newline (`\n`) terminated.

## 3. Firmware Architecture (`src/main.cpp` & `include/config.h`)
- **Dependencies:** `bogde/HX711` (`^0.7.5`), `Preferences` (ESP32 built-in NVS).
- **Non-Blocking Acquisition & Filtering:**
  - Menggunakan pengecekan `scale.is_ready()` di dalam `loop()` tanpa `delay()` yang memblokir pembacaan Serial.
  - Menyimpan pembacaan terbaru ke dalam *ring buffer* (ukuran 5 sampel) untuk menghitung **Median Filter** (menolak spike getaran mekanis), dilanjutkan dengan **Exponential Moving Average (EMA)** dengan $\alpha = 0.35$.
- **Independent Calibration (`c`) vs Tare (`t`):**
  - **Command `c` (Scale Calibration):** Dapat dilakukan di darat/kering. Mengambil baseline ADC lokal (`rawZeroBaseline = scale.read_average(30)`), meminta input massa beban tarik horizontal dalam satuan **kilogram (kg)** via Serial, membaca `rawLoaded = scale.read_average(30)`, lalu menghitung `calibrationFactor = (rawLoaded - rawZeroBaseline) / (knownWeightKg * 1000.0)`. Menyimpan nilai ke NVS (`Preferences` namespace `"thrust_daq"`, key `"cal_factor"`).
  - **Command `t` (In-Water Tare/Zeroing):** Dilakukan saat thruster sudah tercelup air dan diam. Memanggil `scale.tare(25)` untuk meng-nol-kan offset gaya apung (buoyancy) tanpa mengubah `calibrationFactor`.
  - **Command `s` (Toggle Continuous CSV Stream):** Mencetak data ke Serial pada interval 100 ms (10 Hz) dengan format:
    `Time_ms,Thrust_Raw_kgf,Thrust_Filtered_kgf,Thrust_Filtered_gf`
  - **Command `r` (Single Snapshot Read):** Mengembalikan rata-rata 20 sampel terfilter dalam satu baris JSON/CSV untuk dipanggil oleh script Python saat pengambilan data per titik throttle.
  - **Command `p` (Print Info):** Menampilkan `calibrationFactor` aktif dan offset saat ini.

## 4. Host Side Python Tooling (`host_logger/`)
- **`daq_logger.py`:**
  - Terhubung ke port Serial ESP32 menggunakan `pyserial`.
  - Memiliki 2 mode operasi:
    1. **Continuous Log Mode:** Merekam seluruh stream `s` dari ESP32 ke `logs/continuous_<timestamp>.csv`.
    2. **Interactive Step-Test Mode (Untuk DShot + Watt Meter Manual):** Pengguna mengatur throttle DShot secara eksternal, lalu di terminal Python menginput `Throttle (%)` (misal `-50` untuk reverse, `75` untuk forward), `Voltage (V)`, dan `Current (A)` dari Watt Meter/Tang Ampere. Script otomatis meminta 20 sampel stabil dari ESP32, menghitung `Power_W` dan `Efficiency_gf_per_W`, lalu menyimpannya ke `logs/step_test_<timestamp>.csv`.
- **`plot_curves.py`:**
  - Membaca file CSV hasil pengujian dan menghasilkan grafik multi-panel menggunakan `matplotlib`:
    1. Thrust (kgf) vs Throttle (%)
    2. Power (W) & Current (A) vs Throttle (%)
    3. Thruster Efficiency (gf/W) vs Thrust (kgf)

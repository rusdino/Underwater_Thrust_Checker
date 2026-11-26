# Underwater Thruster Load Cell DAQ (ESP32 + HX711 — Rust & Embassy)

Sistem Data Acquisition (DAQ) berbasis **ESP32 DevKit V1** (`esp-hal` + `esp-rtos`/Embassy) dan ADC 24-bit **HX711** beserta aplikasi host desktop native (`daq-host` berbasis `eframe`/`egui`) untuk mengkarakterisasi gaya dorong (*forward* & *reverse thrust*), konsumsi daya listrik, serta efisiensi propulsi (*gf/W*) pada *underwater thruster* (ROV/AUV).

> **Layout Branch Git:**
> - `main` — Implementasi **Rust + Embassy firmware + Native GUI / CLI host** (aktif saat ini).
> - `stable` — Versi legacy **Arduino (PlatformIO) + Python (`host_logger/`)** yang dipertahankan sebagai rujukan stabil.

---

## 1. Arsitektur Sistem & Workspace

### A. Arsitektur Mekanis & Isolasi Elektrikal
- **Konfigurasi Mekanis (Vertical In-Line Cantilever):**
  - Load cell kapasitas $\ge 20\text{ kg}$ dipasang berdiri vertikal di atas permukaan air.
  - Ujung atas dibaut kaku ke *bracket* statis menggunakan *spacer* ($2\text{--}3\text{ mm}$), sedangkan ujung bawah menggantung bebas ($3\text{--}5\text{ cm}$ di atas air) dan tersambung segaris dengan lengan/balok aluminium vertikal menuju thruster di dalam air.
  - Lubang angka-8 (*binocular strain gauge*) menghadap ke samping sehingga permukaan sensitif menghadap searah vektor dorongan horizontal thruster.
- **Isolasi Elektrikal:**
  - Pembangkitan sinyal ESC (**DShot**) serta pembacaan daya (**Watt Meter** & **Tang Ampere**) diisolasi dari ESP32 DAQ untuk menghindari *ground-loop noise* pada jembatan Wheatstone load cell dan mencegah *timing jitter*.

### B. Struktur Workspace Rust
| Komponen | Lokasi | Deskripsi |
| :--- | :--- | :--- |
| **Protokol Framing** | `crates/daq-proto` | `#![no_std]` — COBS + `postcard` + CRC32-IEEE (`PROTOCOL_VERSION = 1`, `MAX_FRAME_BYTES = 128`) diakhiri delimiter `0x00` melalui `UART0` (`115200 8N1`). |
| **DSP & Kalibrasi** | `crates/daq-dsp` | `#![no_std]` — Filter **Median-5** + **EMA** ($\alpha = 0.35$), statistik snapshot 20 sampel (`avg_kgf`, `avg_gf`, `std_dev_gf`), logika Dry Calibration & In-Water Tare, serta deteksi fault `Timeout` / `RailStuck`. |
| **Firmware ESP32** | `firmware/` | `#![no_std]` `#![no_main]` — `esp-hal` + `esp-rtos` (Embassy) pada target `xtensa-esp32-none-elf` (`esp32doit-devkit-v1`), hardware watchdog `TIMG1` 5 detik, dan penyimpanan kalibrasi *wear-leveled* di partisi flash `cal_store` (`sequential-storage` + `esp-storage`). |
| **Host Desktop & CLI** | `crates/daq-host` | Binary tunggal `daq-host` (`./target/release/daq-host`): default membuka GUI native (`eframe`/`egui` + `egui_plot`), dilengkapi subcommand CLI (`gui`, `step`, `continuous`, `tare`, `calibrate`, `info`, `plot`), pencatatan CSV ke `logs/`, dan ekspor plot PNG offline via `plotters`. |

---

## 2. Tabel Wiring (ESP32 DevKit V1 $\leftrightarrow$ HX711 $\leftrightarrow$ Load Cell)

### A. Koneksi Modul HX711 ke ESP32
> **Penting:** Gunakan pin **3V3** (bukan `5V`/`VIN`) untuk mencatu `VCC` HX711 agar level tegangan sinyal `DOUT` aman dan kompatibel dengan GPIO 3.3V pada ESP32.

| Pin Modul HX711 | Pin ESP32 DevKit V1 | Keterangan Fungsi |
| :--- | :--- | :--- |
| **VCC** | **3V3** | Catu daya analog & logika 3.3V |
| **GND** | **GND** | Ground referensi bersama |
| **DT (DOUT)** | **GPIO 16** | Jalur data serial output HX711 |
| **SCK** | **GPIO 4** | Jalur serial clock input HX711 |

### B. Koneksi Kabel Load Cell (Jembatan Wheatstone) ke HX711

| Warna Kabel Load Cell | Pin HX711 | Fungsi |
| :--- | :--- | :--- |
| **Merah (Red)** | **E+** | Excitation Positif |
| **Hitam (Black)** | **E-** | Excitation Negatif (GND) |
| **Putih (White)** | **A-** | Signal Output Negatif |
| **Hijau / Biru (Green/Blue)** | **A+** | Signal Output Positif |

### C. Diagram Arsitektur

```text
  [ Beban / Thruster di Air ]
              │ (Gaya Dorong Horizontal -> kgf / gf)
              ▼
    ┌───────────────────┐
    │ Load Cell (>=20kg)│
    └─────────┬─────────┘
              │ E+, E-, A+, A-
              ▼
    ┌───────────────────┐       VCC -> 3V3
    │  ADC 24-b HX711   │────── GND -> GND
    └─────────┬─────────┘       DT  -> GPIO 16
              │                 SCK -> GPIO 4
              ▼
    ┌────────────────────────────────────────────────────────┐
    │ ESP32 DevKit V1 (Rust + Embassy RTOS + TIMG1 5s MWDT)  │
    │ Median-5 + EMA(0.35) + Flash cal_store (0x3F0000)      │
    └─────────┬──────────────────────────────────────────────┘
              │ USB UART0 @ 115200 8N1 (COBS + postcard + CRC32)
              ▼
    ┌────────────────────────────────────────────────────────┐
    │ Host PC: `daq-host` (Native egui GUI & Headless CLI)   │
    │  + Input Manual: Throttle DShot (%), Voltage (V), A    │
    │  + Output: logs/*.csv & High-DPI PNG (`plotters`)      │
    └────────────────────────────────────────────────────────┘
```

---

## 3. Build & Flash Firmware ESP32

Firmware berada di direktori `firmware/` (dikecualikan dari workspace host root karena menargetkan arsitektur Xtensa `xtensa-esp32-none-elf`).

### A. Prasyarat Toolchain
- Toolchain Rust Xtensa (`+esp`) beserta `~/export-esp.sh` (dari `espup`).
- `espflash` untuk mem-flash firmware beserta tabel partisi khusus.

### B. Tabel Partisi Flash (`firmware/partitions.csv`)
`firmware/espflash.toml` secara otomatis mengarahkan `espflash` untuk menggunakan `firmware/partitions.csv`:
- `factory` (`app`, `factory`, offset `0x10000`, size `0x300000`) — aplikasi firmware.
- `cal_store` (`data`, `undefined`, offset `0x3F0000`, size `0x10000`) — penyimpanan *wear-leveled* `cal_factor` oleh `sequential-storage`.

### C. Perintah Build & Flash
```bash
# 1. Aktifkan environment toolchain ESP (Xtensa)
source ~/export-esp.sh

# 2. Masuk ke direktori firmware dan build release
cd firmware
cargo +esp build --release

# 3. Flash ke ESP32 DevKit V1 dengan tabel partisi khusus
espflash flash --partition-table partitions.csv target/xtensa-esp32-none-elf/release/daq-firmware

# Atau build + flash + monitor langsung via cargo runner:
# cargo +esp run --release
```

---

## 4. Build & Penggunaan Host (`daq-host`)

### A. Build Aplikasi Host (Release)
Dari root repositori:
```bash
cargo build --release -p daq-host
```
Binary hasil kompilasi tersedia di `./target/release/daq-host`.

### B. Menjalankan Native Desktop GUI (Default)
Menjalankan `daq-host` tanpa subcommand (atau dengan `gui`) akan membuka GUI desktop native (`eframe`/`egui` + `egui_plot`):
```bash
# Deteksi port serial otomatis
./target/release/daq-host

# Atau tentukan port dan baud rate secara eksplisit
./target/release/daq-host --port /dev/ttyUSB0 --baud 115200
# atau:
./target/release/daq-host gui --port /dev/ttyUSB0
```
Fitur di dalam GUI meliputi:
- Pemilihan port serial & koneksi langsung ke ESP32 (dengan status badge **CONNECTED · OK / Timeout / RailStuck** dan badge **Flash Persisted / Unconfigured (default 100.0)**).
- Live telemetry readout (`Thrust_Filtered_kgf`, `Thrust_Filtered_gf`, `Thrust_Raw_kgf`) & grafik *time-series* real-time (`Start/Stop Stream 10 Hz` + perekaman `Continuous CSV`).
- Panel **Step-Snapshot Test**: input `Throttle_DShot_%`, `Voltage_V`, `Current_A`, tombol **Take Snapshot** (20 sampel terfilter), tabel hasil live lengkap dengan `Power_W` & `Efficiency_gf_per_W`, serta ekspor grafik PNG.
- Wizard **Dry Scale Calibration** dan tombol **In-Water Tare (0.00 kgf)**.

### C. Subcommand CLI (`daq-host`)
Seluruh mode juga dapat dijalankan secara *headless* dari terminal:

| Perintah | Deskripsi |
| :--- | :--- |
| `daq-host [gui] [-p PORT] [-b BAUD]` | Membuka Native Desktop GUI (mode default). |
| `daq-host step [-p PORT] [-b BAUD] [-o OUTPUT_CSV] [--no-tare]` | Sesi interaktif **Step-Snapshot**: menanyakan tare awal (kecuali `--no-tare`), meminta input `Throttle_DShot_%`, `Voltage_V`, `Current_A`, mengambil 20-sample snapshot, dan menulis CSV ke `logs/step_test_<timestamp>.csv`. |
| `daq-host continuous [-p PORT] [-b BAUD] [-o OUTPUT_CSV]` | Mengaktifkan stream 10 Hz dari ESP32 dan merekam hingga `Ctrl+C` ke `logs/continuous_<timestamp>.csv`. |
| `daq-host tare [-p PORT] [-b BAUD]` | Menjalankan **In-Water Tare** (25 sampel, hanya meng-update offset di RAM tanpa menyentuh flash `cal_factor`). |
| `daq-host calibrate [-p PORT] [-b BAUD] [-w WEIGHT_KG]` | Menjalankan wizard 2-langkah **Dry Scale Calibration** (baseline tanpa beban -> pasang beban `WEIGHT_KG` -> hitung `cal_factor` & simpan ke flash `cal_store`). |
| `daq-host info [-p PORT] [-b BAUD]` | Membaca dan menampilkan `cal_factor` aktif, status persistensi flash, `tare_offset_raw`, status streaming, pembacaan terakhir, serta `SensorStatus`. |
| `daq-host plot [CSV_PATH] [-o OUTPUT_PNG]` | Merender grafik PNG beresolusi tinggi secara offline dari file CSV **Step-Snapshot** (3 panel: Thrust vs Throttle dengan error bar, Power & Current dual Y-axis, Efficiency vs Thrust) atau **Continuous** (`Thrust_Raw_kgf`, `Thrust_Filtered_kgf`, `Thrust_Filtered_gf`). Jika `CSV_PATH` dikosongkan, otomatis memilih `.csv` terbaru di `logs/`. |

Contoh penggunaan CLI:
```bash
# Cek info kalibrasi & status sensor
./target/release/daq-host info --port /dev/ttyUSB0

# Dry calibration dengan beban 2.5 kg
./target/release/daq-host calibrate --port /dev/ttyUSB0 --weight-kg 2.5

# In-water tare
./target/release/daq-host tare --port /dev/ttyUSB0

# Step-snapshot & continuous logging
./target/release/daq-host step --port /dev/ttyUSB0
./target/release/daq-host continuous --port /dev/ttyUSB0

# Render plot PNG dari CSV terbaru di logs/
./target/release/daq-host plot
./target/release/daq-host plot logs/step_test_20261126_140000.csv -o logs/kurva_thruster.png
```

### D. Skema Output CSV (`logs/`)
- **Step-Snapshot (`logs/step_test_<YYYYMMDD_HHMMSS>.csv`):**
  `Step_Index,Timestamp_ISO,Throttle_DShot_%,Voltage_V,Current_A,Power_W,Thrust_kgf,Thrust_gf,Thrust_StdDev_gf,Efficiency_gf_per_W`
- **Continuous Stream (`logs/continuous_<YYYYMMDD_HHMMSS>.csv`):**
  `Host_Timestamp_ISO,Elapsed_s,ESP32_Time_ms,Thrust_Raw_kgf,Thrust_Filtered_kgf,Thrust_Filtered_gf`

---

## 5. SOP: Dry Calibration vs In-Water Tare

Sistem memisahkan secara ketat antara **Dry Scale Calibration** (persisten di flash) dan **In-Water Tare** (hanya offset RAM):

### A. Dry Scale Calibration (Dilakukan di Darat / Meja Uji)
Bertujuan menentukan faktor skala (*ADC counts per gram-force*) dari load cell dan menyimpannya secara permanen di partisi flash `cal_store` (offset `0x3F0000`). Jika belum pernah dikalibrasi, firmware memakai fallback `DEFAULT_CAL_FACTOR = 100.0` (ditampilkan sebagai *Unconfigured* pada host).
1. Pastikan rig mekanis terpasang di meja uji dan **tidak ada beban** yang bekerja.
2. Jalankan `daq-host calibrate` atau klik **Dry Scale Calibration** di GUI.
3. Pada langkah 1 (`CalReadZero`), firmware merata-ratakan `30` sampel ADC mentah (`raw_zero_baseline`).
4. Pasang beban kalibrasi yang diketahui massanya secara akurat dalam satuan **kilogram (`kg`)**, misalnya `2.5` untuk $2.5\text{ kg}$, searah vektor dorong load cell.
5. Pada langkah 2 (`CalCommitLoad`), masukkan massa beban dalam **kg**. Firmware merata-ratakan `30` sampel ADC berbeban (`raw_loaded`), memvalidasi selisih ADC minimal (`|raw_loaded - raw_zero_baseline| >= 100`), menghitung:
   $$\text{cal\_factor} = \frac{\text{raw\_loaded} - \text{raw\_zero\_baseline}}{\text{known\_weight\_kg} \times 1000.0}$$
   menyimpan hasilnya ke flash `cal_store`, lalu memverifikasi pembacaan (`10` sampel) dalam `kgf` dan `gf`.

### B. In-Water Tare / Zeroing (Dilakukan Saat Thruster di Dalam Air)
Saat thruster dicelupkan ke tangki/kolam uji, gaya apung (*buoyancy*) thruster dan tarikan kabel menggeser titik nol (*offset*) tanpa mengubah sensitivitas skala load cell.
1. Celupkan thruster pada posisi uji dan pastikan baling-baling **diam sempurna** (Throttle = $0\%$).
2. Jalankan `daq-host tare` atau klik **In-Water Tare** di GUI.
3. Firmware mengambil rata-rata `25` sampel ADC, memperbarui `tare_offset_raw` di RAM, dan me-reset buffer filter **Median-5 + EMA** tanpa mengubah `cal_factor` yang tersimpan di flash. Pembacaan kini kembali ke `0.000 kgf` di dalam air.

---

## 6. Indikator Fault Sensor & Watchdog

Firmware memantau kesehatan HX711 (`SensorHealth`) pada setiap siklus akuisisi dan melaporkannya melalui `Response::Info` / status GUI & `DaqError`:

| Indikator / Fault | Kondisi Pemicu | Tindak Lanjut Pemeriksaan |
| :--- | :--- | :--- |
| **`OK`** | Pembacaan HX711 normal dalam rentang 24-bit yang valid. | Sistem siap ukur. |
| **`Timeout`** (`DaqError::SensorTimeout`) | Pin `DOUT` (`GPIO 16`) tidak menjadi *ready* (`LOW`) dalam batas waktu **2000 ms** (`HX711_TIMEOUT_MS`). | Periksa kabel `DOUT` (`GPIO 16`), `SCK` (`GPIO 4`), catu daya `3V3` & `GND`, serta solderan modul HX711. |
| **`RailStuck`** (`DaqError::SensorRailStuck`) | ADC HX711 menghasilkan nilai penuh 24-bit (*rail* positif `0x7FFFFF` atau negatif `-0x800000`) selama **3 pembacaan berturut-turut** (`RAIL_FAULT_THRESHOLD = 3`). | Periksa kabel jembatan Wheatstone load cell (`E+`, `E-`, `A+`, `A-`), kemungkinan kabel putus/terlepas, beban berlebih (*overload*), atau pin `DOUT` terhubung pendek ke rail. |
| **Watchdog Reset (`TIMG1` 5s MWDT)** | Task akuisisi HX711 atau UART RX gagal memperbarui heartbeat selama **5 detik**. | Firmware melakukan reset perangkat lunak/MWDT otomatis untuk memulihkan sistem; host akan mendeteksi terputusnya link dan dapat melakukan koneksi ulang. |

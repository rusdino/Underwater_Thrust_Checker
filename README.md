# Underwater Thruster Load Cell DAQ (ESP32 + HX711)

Sistem Data Acquisition (DAQ) berbasis **ESP32 DevKit V1** dan modul ADC 24-bit **HX711** untuk mengkarakterisasi gaya dorong (*forward* & *reverse thrust*), konsumsi daya listrik, serta efisiensi propulsi (*gf/W*) pada *underwater thruster* (ROV/AUV).

---

## 1. Arsitektur Mekanis & Isolasi Sistem

- **Konfigurasi Mekanis (Vertical In-Line Cantilever):**
  - Load cell kapasitas $\ge 20\text{ kg}$ dipasang berdiri vertikal di atas permukaan air.
  - Ujung atas dibaut kaku ke *bracket* statis menggunakan *spacer* ($2\text{--}3\text{ mm}$), sedangkan ujung bawah menggantung bebas ($3\text{--}5\text{ cm}$ di atas air) dan tersambung segaris dengan lengan/balok aluminium vertikal menuju thruster di dalam air.
  - Lubang angka-8 (*binocular strain gauge*) menghadap ke samping sehingga permukaan sensitif menghadap searah vektor dorongan horizontal thruster.
- **Isolasi Elektrikal & Akuisisi:**
  - Pembangkitan sinyal ESC (**DShot**) serta pembacaan daya (**Watt Meter** & **Tang Ampere**) diisolasi dari ESP32 DAQ untuk menghindari *ground-loop noise* pada jembatan Wheatstone load cell dan mencegah *timing jitter*.
- **Pemrosesan Sinyal (Digital Filtering):**
  - Pembacaan HX711 dilakukan secara *non-blocking* (`scale.is_ready()`), diproses melalui **Median Filter** (*window* = 5 sampel) untuk membuang *spike* getaran mekanis di air, lalu dihaluskan menggunakan **Exponential Moving Average (EMA)** dengan $\alpha = 0.35$.

---

## 2. Tabel Wiring (ESP32 DevKit V1 $\leftrightarrow$ HX711 $\leftrightarrow$ Load Cell)

### A. Koneksi Modul HX711 ke ESP32
> **Penting:** Gunakan pin **3V3** (bukan 5V/VIN) untuk mencatu daya `VCC` HX711 agar level tegangan sinyal `DOUT` aman dan kompatibel dengan GPIO 3.3V pada ESP32.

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

### C. Diagram Teks Arsitektur Sistem

```text
  [ Beban / Thruster di Air ]
              │ (Gaya Dorong Horizontal -> Kgf / gf)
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
    ┌───────────────────┐
    │  ESP32 DevKit V1  │ (Median Window=5 + EMA alpha=0.35 + NVS)
    └─────────┬─────────┘
              │ USB UART @ 115200 baud
              ▼
    ┌──────────────────────────────────────────────────────────┐
    │ Host PC (host_logger/daq_logger.py & plot_curves.py)     │
    │  + Input Manual: Throttle DShot (%), Voltage (V), Arus(A)│
    └──────────────────────────────────────────────────────────┘
```

---

## 3. SOP: Kalibrasi Skala Kering (`c`) vs Tare di Dalam Air (`t`)

Firmware memisahkan secara ketat antara **Kalibrasi Faktor Skala (`c`)** dan **Tare/Zeroing (`t`)**:

### A. Prosedur Kalibrasi Skala (`c` — Dilakukan Sekali di Darat / Meja Uji)
Kalibrasi skala bertujuan mencari kemiringan kurva (*counts per gram-force*) dari load cell dan lengan mekanis, kemudian menyimpannya secara permanen di memori flash **NVS** (`Preferences` namespace `thrust_daq`, key `cal_factor`).
1. Pastikan rangkaian mekanis terpasang dan tidak ada beban tarik yang bekerja.
2. Kirim perintah `c` melalui Serial Monitor atau pilih menu **[4] Dry Scale Calibration** pada `daq_logger.py`.
3. Ketik `ok` saat diminta untuk mengambil baseline ADC mentah tanpa beban (`read_average(30)`).
4. Pasang beban kalibrasi yang diketahui massanya secara akurat (misal menggunakan timbangan gantung/katrol searah vektor dorong thruster).
5. Masukkan nilai massa beban dalam satuan **KILOGRAM (kg)** (contoh: `2.50` untuk $2.5\text{ kg}$) lalu tekan **ENTER**.
6. ESP32 membaca ADC berbeban (`read_average(30)`), menghitung:
   $$\text{cal\_factor} = \frac{\text{rawLoaded} - \text{rawZeroBaseline}}{\text{knownWeightKg} \times 1000.0}$$
   menyimpannya ke NVS, dan menampilkan hasil verifikasi pembacaan dalam satuan **kgf** dan **gf**.

### B. Prosedur In-Water Tare / Zeroing (`t` — Dilakukan Saat Thruster di Dalam Air)
Saat rig dicelupkan ke dalam kolam/tangki uji, gaya apung (*buoyancy*) dari thruster dan kabel akan menggeser titik nol (*offset*) load cell, tetapi **tidak mengubah sensitivitas/faktor skala** load cell.
1. Celupkan thruster ke dalam air pada posisi uji dan pastikan baling-baling **diam sempurna** (Throttle = $0\%$).
2. Kirim perintah `t` melalui Serial Monitor atau pilih menu **[3] In-Water Tare / Zeroing** pada `daq_logger.py`.
3. ESP32 memanggil `scale.tare(25)` dan me-reset buffer filter tanpa menyentuh `cal_factor` yang tersimpan di NVS. Pembacaan kini kembali ke $0.0000\text{ kgf}$ di dalam air.

---

## 4. Daftar Perintah Serial ESP32 (`115200` baud)

| Perintah | Nama Fungsi | Deskripsi Output / Aksi |
| :---: | :--- | :--- |
| `c` | **Scale Calibration** | Kalibrasi interaktif dengan input beban dalam **kg**; menyimpan `cal_factor` ke NVS. |
| `t` | **In-Water Tare** | Meng-nol-kan offset (`scale.tare(25)`) saat thruster di air tanpa mengubah `cal_factor`. |
| `s` | **Toggle Stream** | Mengaktifkan/menghentikan stream CSV 10 Hz (`100 ms`): `Time_ms,Thrust_Raw_kgf,Thrust_Filtered_kgf,Thrust_Filtered_gf` |
| `r` | **Single Snapshot** | Mengambil 20 sampel terfilter berturut-turut dan mencetak 1 baris: `SNAPSHOT,<avg_kgf>,<avg_gf>,<std_dev_gf>` |
| `p` | **Print Info** | Menampilkan `cal_factor` aktif, offset ADC saat ini, serta pembacaan thrust terakhir. |
| `h` | **Help Menu** | Menampilkan daftar perintah pada Serial Monitor. |

---

## 5. Instalasi & Penggunaan Host Python Logger

### A. Build & Upload Firmware ESP32 (PlatformIO)
```bash
# Build firmware
pio run

# Upload ke board ESP32 DevKit V1
pio run --target upload

# Buka Serial Monitor (opsional)
pio device monitor
```

### B. Instalasi Dependensi Python
```bash
pip install -r host_logger/requirements.txt
```

### C. Menjalankan `daq_logger.py`
```bash
# Menjalankan menu interaktif (otomatis mendeteksi port serial ESP32)
python3 host_logger/daq_logger.py

# Atau menentukan port dan mode secara langsung:
python3 host_logger/daq_logger.py --port /dev/ttyUSB0 --mode step
python3 host_logger/daq_logger.py --port /dev/ttyUSB0 --mode continuous
```

- **Mode 1 — Interactive Step-Snapshot (`step`):**
  1. Atur throttle DShot pada controller eksternal hingga putaran tunak (*steady-state*).
  2. Masukkan nilai `Throttle_DShot_%` (contoh: `-50`, `25`, `50`, `75`, `100`), `Voltage_V` (dari Watt Meter), dan `Current_A` (dari Tang Ampere / Watt Meter).
  3. Script otomatis mengirim perintah `r` ke ESP32, menerima rata-rata 20 sampel (`Thrust_kgf`, `Thrust_gf`, `Thrust_StdDev_gf`), menghitung `Power_W` dan `Efficiency_gf_per_W`, lalu menyimpannya ke `logs/step_test_<timestamp>.csv`.
- **Mode 2 — Continuous Stream (`continuous`):**
  - Merekam seluruh data transien 10 Hz (`s`) ke `logs/continuous_<timestamp>.csv` hingga pengguna menekan `Ctrl+C`.

### D. Membuat Grafik Karakteristik Thruster (`plot_curves.py`)
```bash
# Otomatis mem-plot file CSV terbaru di dalam folder logs/
python3 host_logger/plot_curves.py

# Atau memilih file CSV tertentu dan menentukan lokasi output PNG
python3 host_logger/plot_curves.py logs/step_test_20261115_140000.csv -o logs/kurva_thruster.png
```
- Untuk data **Step-Snapshot**, `plot_curves.py` menghasilkan grafik 3 panel beresolusi tinggi (`.png`):
  1. **Thrust (kgf) vs Throttle DShot (%)** lengkap dengan *error bar* standar deviasi.
  2. **Electrical Power (W) & Current (A) vs Throttle DShot (%)** (*dual Y-axis*).
  3. **Propulsive Efficiency (gf/W) vs Thrust (kgf)**.
- Untuk data **Continuous Stream**, `plot_curves.py` menghasilkan grafik *time-series* perbandingan `Thrust_Raw_kgf` terhadap `Thrust_Filtered_kgf` dan `Thrust_Filtered_gf`.

#include <Arduino.h>
#include <HX711.h>
#include <Preferences.h>
#include <math.h>
#include "config.h"

// ============================================================================
// Global Objects & State
// ============================================================================
HX711 scale;
Preferences prefs;

float calibrationFactor = DEFAULT_CAL_FACTOR; // ADC counts per gram-force (gf)
bool isStreaming = false;
unsigned long lastStreamTimeMs = 0;

// Filter state (stores values in gram-force, gf)
float medianBuffer[MEDIAN_WINDOW] = {0.0f};
uint8_t medianIndex = 0;
uint8_t medianCount = 0;
bool emaInitialized = false;
float emaValueGf = 0.0f;
float latestRawGf = 0.0f;

// ============================================================================
// Filter Functions (Median Window 5 + EMA)
// ============================================================================
float computeMedian5(const float *buf, uint8_t count) {
    if (count == 0) {
        return 0.0f;
    }
    float temp[MEDIAN_WINDOW];
    for (uint8_t i = 0; i < count; i++) {
        temp[i] = buf[i];
    }
    // Insertion sort for small window (<= 5 elements)
    for (uint8_t i = 1; i < count; i++) {
        float key = temp[i];
        int8_t j = i - 1;
        while (j >= 0 && temp[j] > key) {
            temp[j + 1] = temp[j];
            j--;
        }
        temp[j + 1] = key;
    }
    return temp[count / 2];
}

void resetFilterState() {
    for (uint8_t i = 0; i < MEDIAN_WINDOW; i++) {
        medianBuffer[i] = 0.0f;
    }
    medianIndex = 0;
    medianCount = 0;
    emaInitialized = false;
    emaValueGf = 0.0f;
    latestRawGf = 0.0f;
}

float updateFilter(float sampleGf) {
    latestRawGf = sampleGf;
    medianBuffer[medianIndex] = sampleGf;
    medianIndex = (medianIndex + 1) % MEDIAN_WINDOW;
    if (medianCount < MEDIAN_WINDOW) {
        medianCount++;
    }

    float medianGf = computeMedian5(medianBuffer, medianCount);
    if (!emaInitialized) {
        emaValueGf = medianGf;
        emaInitialized = true;
    } else {
        emaValueGf = (EMA_ALPHA * medianGf) + ((1.0f - EMA_ALPHA) * emaValueGf);
    }
    return emaValueGf;
}

// ============================================================================
// Serial Helper Functions
// ============================================================================
void clearSerialRxBuffer() {
    while (Serial.available() > 0) {
        Serial.read();
    }
}

String waitSerialLine() {
    String line = "";
    while (true) {
        if (Serial.available() > 0) {
            char c = (char)Serial.read();
            if (c == '\r') {
                continue;
            }
            if (c == '\n') {
                line.trim();
                if (line.length() > 0) {
                    return line;
                }
            } else {
                line += c;
            }
        }
        delay(5);
    }
}

void printHelpMenu() {
    Serial.println();
    Serial.println(F("============================================================"));
    Serial.println(F("  Underwater Thruster Load Cell DAQ (ESP32 + HX711)"));
    Serial.println(F("============================================================"));
    Serial.println(F("Commands:"));
    Serial.println(F("  c : Run Scale Calibration (Dry/Bench setup, input in kg)"));
    Serial.println(F("  t : Run In-Water Tare / Zeroing (keeps calibration factor)"));
    Serial.println(F("  s : Toggle Continuous CSV Stream (10 Hz / 100 ms)"));
    Serial.println(F("  r : Single Snapshot Read (20 filtered samples for Python)"));
    Serial.println(F("  p : Print Active Calibration Factor & Offset Info"));
    Serial.println(F("  h : Show this Help Menu"));
    Serial.println(F("============================================================"));
}

void printSystemInfo() {
    Serial.println(F("--- DAQ STATUS & PARAMETERS ---"));
    Serial.printf("Calibration Factor (counts/gf) : %.6f\n", calibrationFactor);
    Serial.printf("Calibration Factor (counts/kgf): %.3f\n", calibrationFactor * 1000.0f);
    Serial.printf("Current Tare Offset (raw ADC)  : %ld\n", scale.get_offset());
    Serial.printf("Latest Raw Thrust              : %.4f kgf (%.1f gf)\n", latestRawGf / 1000.0f, latestRawGf);
    Serial.printf("Latest Filtered Thrust         : %.4f kgf (%.1f gf)\n", emaValueGf / 1000.0f, emaValueGf);
    Serial.println(F("-------------------------------"));
}

// ============================================================================
// Core Operations: Tare ('t'), Calibration ('c'), Snapshot ('r')
// ============================================================================
void runTareOnly() {
    bool wasStreaming = isStreaming;
    isStreaming = false;

    Serial.println(F("[TARE] Menjalankan In-Water Tare/Zeroing... Pastikan thruster diam."));
    if (!scale.wait_ready_timeout(HX711_TIMEOUT_MS)) {
        Serial.println(F("[ERROR] HX711 tidak merespons (timeout)! Periksa kabel DOUT/SCK."));
        isStreaming = wasStreaming;
        return;
    }

    scale.tare(TARE_SAMPLES);
    resetFilterState();

    Serial.printf("[TARE OK] Offset baru disimpan di RAM: %ld (cal_factor tetap: %.6f counts/gf)\n",
                  scale.get_offset(), calibrationFactor);

    isStreaming = wasStreaming;
}

void runCalibrationOnly() {
    bool wasStreaming = isStreaming;
    isStreaming = false;

    Serial.println();
    Serial.println(F("=== KALIBRASI SKALA LOAD CELL (INDEPENDENT OF TARE) ==="));
    Serial.println(F("Langkah 1: Lepaskan seluruh beban tarik horizontal dari rangkaian."));
    Serial.println(F("           Ketik 'ok' lalu tekan ENTER untuk membaca baseline tanpa beban..."));

    clearSerialRxBuffer();
    String confirm = waitSerialLine();
    if (confirm.equalsIgnoreCase("q") || confirm.equalsIgnoreCase("cancel")) {
        Serial.println(F("[CAL] Kalibrasi dibatalkan."));
        isStreaming = wasStreaming;
        return;
    }

    if (!scale.wait_ready_timeout(HX711_TIMEOUT_MS)) {
        Serial.println(F("[ERROR] HX711 tidak merespons (timeout)!"));
        isStreaming = wasStreaming;
        return;
    }

    Serial.printf("[CAL] Membaca baseline ADC mentah (%d sampel)...\n", CALIBRATION_SAMPLES);
    long rawZeroBaseline = scale.read_average(CALIBRATION_SAMPLES);
    Serial.printf("[CAL] Raw Zero Baseline = %ld\n", rawZeroBaseline);

    Serial.println(F("Langkah 2: Pasang beban kalibrasi yang diketahui massanya."));
    Serial.println(F("           Masukkan massa beban dalam satuan KILOGRAM (kg), contoh: 2.50"));
    Serial.println(F("           (Atau ketik 'q' untuk batal):"));

    clearSerialRxBuffer();
    String weightStr = waitSerialLine();
    if (weightStr.equalsIgnoreCase("q") || weightStr.equalsIgnoreCase("cancel")) {
        Serial.println(F("[CAL] Kalibrasi dibatalkan."));
        isStreaming = wasStreaming;
        return;
    }

    float knownWeightKg = weightStr.toFloat();
    if (knownWeightKg <= 0.0f) {
        Serial.println(F("[ERROR] Input massa tidak valid! Massa harus > 0.0 kg."));
        isStreaming = wasStreaming;
        return;
    }

    Serial.printf("[CAL] Massa beban terkonfirmasi: %.4f kg (%.1f gf).\n",
                  knownWeightKg, knownWeightKg * 1000.0f);
    Serial.printf("[CAL] Membaca ADC berbeban (%d sampel)... Jaga beban tetap stabil.\n",
                  CALIBRATION_SAMPLES);

    long rawLoaded = scale.read_average(CALIBRATION_SAMPLES);
    Serial.printf("[CAL] Raw Loaded ADC = %ld\n", rawLoaded);

    long rawDelta = rawLoaded - rawZeroBaseline;
    if (abs(rawDelta) < 100) {
        Serial.println(F("[ERROR] Perubahan nilai ADC terlalu kecil! Periksa pemasangan load cell."));
        isStreaming = wasStreaming;
        return;
    }

    float newCalFactor = (float)(rawLoaded - rawZeroBaseline) / (knownWeightKg * 1000.0f);
    calibrationFactor = newCalFactor;

    scale.set_offset(rawZeroBaseline);
    scale.set_scale(calibrationFactor);
    resetFilterState();

    // Save to ESP32 NVS
    prefs.begin(NVS_NAMESPACE, false);
    prefs.putFloat(NVS_KEY_CAL_FACTOR, calibrationFactor);
    prefs.end();

    // Verification reading
    float verifyGf = scale.get_units(10);
    float verifyKgf = verifyGf / 1000.0f;

    Serial.println(F("=== KALIBRASI BERHASIL & DISIMPAN KE NVS ==="));
    Serial.printf("New Calibration Factor : %.6f counts/gf\n", calibrationFactor);
    Serial.printf("Verifikasi Pembacaan   : %.4f kgf (%.1f gf) [Target: %.4f kgf]\n",
                  verifyKgf, verifyGf, knownWeightKg);
    Serial.println(F("Catatan: Saat rig dimasukkan ke dalam air, cukup jalankan perintah 't' (Tare)."));
    Serial.println(F("============================================"));

    isStreaming = wasStreaming;
}

void sendSnapshotSample() {
    if (!scale.wait_ready_timeout(HX711_TIMEOUT_MS)) {
        Serial.println(F("SNAPSHOT_ERROR,HX711_TIMEOUT"));
        return;
    }

    float samplesGf[SNAPSHOT_SAMPLES];
    float sumGf = 0.0f;

    for (int i = 0; i < SNAPSHOT_SAMPLES; i++) {
        if (!scale.wait_ready_timeout(HX711_TIMEOUT_MS)) {
            Serial.println(F("SNAPSHOT_ERROR,HX711_TIMEOUT"));
            return;
        }
        float rawGf = scale.get_units(1);
        float filtGf = updateFilter(rawGf);
        samplesGf[i] = filtGf;
        sumGf += filtGf;
    }

    float avgGf = sumGf / (float)SNAPSHOT_SAMPLES;
    float avgKgf = avgGf / 1000.0f;

    float varianceSum = 0.0f;
    for (int i = 0; i < SNAPSHOT_SAMPLES; i++) {
        float diff = samplesGf[i] - avgGf;
        varianceSum += diff * diff;
    }
    float stdDevGf = sqrtf(varianceSum / (float)SNAPSHOT_SAMPLES);

    // Format: SNAPSHOT,<avg_kgf>,<avg_gf>,<std_dev_gf>
    Serial.printf("SNAPSHOT,%.4f,%.2f,%.2f\n", avgKgf, avgGf, stdDevGf);
}

// ============================================================================
// Command Parser
// ============================================================================
void handleSerialCommand() {
    if (Serial.available() <= 0) {
        return;
    }

    char cmd = (char)Serial.read();
    // Drain trailing newline/carriage return characters from single-char command
    while (Serial.available() > 0) {
        char nextChar = (char)Serial.peek();
        if (nextChar == '\r' || nextChar == '\n' || nextChar == ' ') {
            Serial.read();
        } else {
            break;
        }
    }

    switch (cmd) {
        case 'c':
        case 'C':
            runCalibrationOnly();
            break;

        case 't':
        case 'T':
            runTareOnly();
            break;

        case 's':
        case 'S':
            isStreaming = !isStreaming;
            if (isStreaming) {
                lastStreamTimeMs = millis();
                Serial.println(F("Time_ms,Thrust_Raw_kgf,Thrust_Filtered_kgf,Thrust_Filtered_gf"));
            } else {
                Serial.println(F("[STREAM] Dihentikan."));
            }
            break;

        case 'r':
        case 'R':
            sendSnapshotSample();
            break;

        case 'p':
        case 'P':
            printSystemInfo();
            break;

        case 'h':
        case 'H':
        case '?':
            printHelpMenu();
            break;

        default:
            break;
    }
}

// ============================================================================
// Arduino Setup & Main Loop
// ============================================================================
void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    delay(200);

    Serial.println();
    Serial.println(F("[BOOT] Menginisialisasi HX711 & NVS..."));

    scale.begin(HX711_DOUT_PIN, HX711_SCK_PIN);

    prefs.begin(NVS_NAMESPACE, true);
    calibrationFactor = prefs.getFloat(NVS_KEY_CAL_FACTOR, DEFAULT_CAL_FACTOR);
    prefs.end();

    if (isnan(calibrationFactor) || fabs(calibrationFactor) < 1e-5f) {
        calibrationFactor = DEFAULT_CAL_FACTOR;
    }

    scale.set_scale(calibrationFactor);

    if (scale.wait_ready_timeout(HX711_TIMEOUT_MS)) {
        scale.tare(TARE_SAMPLES);
        Serial.printf("[BOOT] HX711 Siap. Loaded cal_factor = %.6f counts/gf\n", calibrationFactor);
    } else {
        Serial.println(F("[WARN] HX711 belum terdeteksi saat boot. Periksa koneksi pin GPIO 16 (DOUT) & GPIO 4 (SCK)."));
    }

    printHelpMenu();
}

void loop() {
    // 1. Non-blocking check for incoming serial commands
    handleSerialCommand();

    // 2. Non-blocking HX711 sample acquisition & filtering
    if (scale.is_ready()) {
        float rawGf = scale.get_units(1);
        updateFilter(rawGf);
    }

    // 3. Periodic CSV output when streaming mode ('s') is active
    if (isStreaming) {
        unsigned long nowMs = millis();
        if (nowMs - lastStreamTimeMs >= STREAM_INTERVAL_MS) {
            lastStreamTimeMs = nowMs;
            float rawKgf = latestRawGf / 1000.0f;
            float filteredKgf = emaValueGf / 1000.0f;
            Serial.printf("%lu,%.4f,%.4f,%.2f\n",
                          nowMs, rawKgf, filteredKgf, emaValueGf);
        }
    }
}

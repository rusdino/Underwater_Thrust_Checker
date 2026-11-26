#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ============================================================================
// Hardware Pin Definitions (HX711 -> ESP32 DevKit V1)
// ============================================================================
#define HX711_DOUT_PIN          16
#define HX711_SCK_PIN           4

// ============================================================================
// Serial & DAQ Timing Configuration
// ============================================================================
#define SERIAL_BAUD_RATE        115200
#define STREAM_INTERVAL_MS      100UL   // 10 Hz continuous CSV output
#define SNAPSHOT_SAMPLES        20      // Number of samples for 'r' command
#define CALIBRATION_SAMPLES     30      // Number of raw ADC samples for 'c' command
#define TARE_SAMPLES            25      // Number of samples for 't' command
#define HX711_TIMEOUT_MS        2000UL  // Timeout waiting for HX711 ready state

// ============================================================================
// Signal Filtering Configuration (Median + EMA)
// ============================================================================
#define MEDIAN_WINDOW           5
#define EMA_ALPHA               0.35f

// ============================================================================
// Non-Volatile Storage (NVS / Preferences) Configuration
// ============================================================================
#define NVS_NAMESPACE           "thrust_daq"
#define NVS_KEY_CAL_FACTOR      "cal_factor"
#define DEFAULT_CAL_FACTOR      100.0f  // Default fallback (ADC counts per gram-force)

#endif // CONFIG_H

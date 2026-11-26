#!/usr/bin/env python3
"""
Underwater Thruster Load Cell DAQ - Host Serial Logger
Supports:
  1. In-Water Tare ('t') & Dry Scale Calibration ('c') over Serial
  2. Continuous Stream CSV Logging ('s') -> logs/continuous_<timestamp>.csv
  3. Interactive Step-Snapshot Logging ('r') with manual DShot Throttle (%),
     Watt Meter Voltage (V), and Clamp Meter Current (A) -> logs/step_test_<timestamp>.csv
"""

import argparse
import csv
import datetime
import os
import sys
import time
from typing import Optional, Tuple

import serial
import serial.tools.list_ports

DEFAULT_BAUD = 115200
PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
LOGS_DIR = os.path.join(PROJECT_ROOT, "logs")


def ensure_logs_dir() -> None:
    os.makedirs(LOGS_DIR, exist_ok=True)


def auto_detect_serial_port() -> Optional[str]:
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        return None

    preferred_keywords = ("USB", "UART", "CP210", "CH340", "FTDI", "ACM")
    for p in ports:
        desc = f"{p.device} {p.description} {p.manufacturer or ''}".upper()
        if any(k in desc for k in preferred_keywords):
            return p.device

    return ports[0].device


def select_serial_port(cli_port: Optional[str]) -> str:
    if cli_port:
        return cli_port

    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("[WARN] Tidak ada port serial yang terdeteksi secara otomatis.")
        manual = input("Masukkan path port serial (contoh: /dev/ttyUSB0 atau COM3): ").strip()
        if not manual:
            sys.exit("[ERROR] Port serial tidak diberikan. Keluar.")
        return manual

    print("\n=== Daftar Port Serial Terdeteksi ===")
    for idx, p in enumerate(ports, start=1):
        print(f"  [{idx}] {p.device} - {p.description}")

    default_port = auto_detect_serial_port() or ports[0].device
    choice = input(f"Pilih nomor port atau tekan ENTER untuk default [{default_port}]: ").strip()
    if not choice:
        return default_port
    if choice.isdigit():
        idx = int(choice)
        if 1 <= idx <= len(ports):
            return ports[idx - 1].device
    return choice


def flush_and_print_serial(ser: serial.Serial, wait_sec: float = 0.4) -> None:
    end_time = time.time() + wait_sec
    while time.time() < end_time:
        if ser.in_waiting > 0:
            line = ser.readline().decode("utf-8", errors="replace").rstrip()
            if line:
                print(f"  [ESP32] {line}")
        else:
            time.sleep(0.02)


def trigger_tare(ser: serial.Serial) -> None:
    print("\n[INFO] Mengirim perintah Tare ('t') ke ESP32...")
    ser.reset_input_buffer()
    ser.write(b"t\n")
    flush_and_print_serial(ser, wait_sec=2.5)


def trigger_print_info(ser: serial.Serial) -> None:
    print("\n[INFO] Meminta status kalibrasi ('p') dari ESP32...")
    ser.reset_input_buffer()
    ser.write(b"p\n")
    flush_and_print_serial(ser, wait_sec=0.8)


def run_interactive_calibration(ser: serial.Serial) -> None:
    print("\n=== Mode Kalibrasi Skala Interaktif ('c') ===")
    ser.reset_input_buffer()
    ser.write(b"c\n")

    while True:
        flush_and_print_serial(ser, wait_sec=0.6)
        user_in = input("Input ke ESP32 ('ok', massa dalam kg misal '2.50', atau 'q' untuk selesai): ").strip()
        if not user_in:
            continue
        ser.write((user_in + "\n").encode("utf-8"))
        flush_and_print_serial(ser, wait_sec=2.5)
        if user_in.lower() in ("q", "cancel"):
            break
        # Check if weight was entered (numeric) -> calibration completes after reading loaded ADC
        try:
            float(user_in)
            flush_and_print_serial(ser, wait_sec=2.0)
            break
        except ValueError:
            pass


def request_snapshot_from_esp32(
    ser: serial.Serial, timeout_sec: float = 6.0
) -> Optional[Tuple[float, float, float]]:
    """
    Sends 'r' to ESP32 and parses: SNAPSHOT,<avg_kgf>,<avg_gf>,<std_dev_gf>
    Returns (avg_kgf, avg_gf, std_dev_gf) or None on error.
    """
    ser.reset_input_buffer()
    ser.write(b"r\n")

    deadline = time.time() + timeout_sec
    while time.time() < deadline:
        if ser.in_waiting > 0:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if not line:
                continue
            if line.startswith("SNAPSHOT,"):
                parts = line.split(",")
                if len(parts) >= 4:
                    try:
                        avg_kgf = float(parts[1])
                        avg_gf = float(parts[2])
                        std_gf = float(parts[3])
                        return avg_kgf, avg_gf, std_gf
                    except ValueError:
                        print(f"[ERROR] Gagal mem-parsing baris SNAPSHOT: {line}")
                        return None
            elif line.startswith("SNAPSHOT_ERROR"):
                print(f"[ERROR] ESP32 melaporkan error snapshot: {line}")
                return None
            else:
                print(f"  [ESP32] {line}")
        else:
            time.sleep(0.02)

    print("[ERROR] Timeout menunggu respons SNAPSHOT dari ESP32.")
    return None


def run_continuous_logger(ser: serial.Serial) -> None:
    ensure_logs_dir()
    timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(LOGS_DIR, f"continuous_{timestamp}.csv")

    print(f"\n=== Continuous Stream Mode ===")
    print(f"Menyimpan data ke: {csv_path}")
    print("Tekan Ctrl+C untuk menghentikan perekaman.\n")

    ser.reset_input_buffer()
    ser.write(b"s\n")

    row_count = 0
    start_wall = time.time()

    try:
        with open(csv_path, mode="w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "Host_Timestamp_ISO",
                "Elapsed_s",
                "ESP32_Time_ms",
                "Thrust_Raw_kgf",
                "Thrust_Filtered_kgf",
                "Thrust_Filtered_gf",
            ])

            while True:
                if ser.in_waiting > 0:
                    line = ser.readline().decode("utf-8", errors="replace").strip()
                    if not line or line.startswith("Time_ms") or line.startswith("["):
                        continue
                    parts = line.split(",")
                    if len(parts) == 4:
                        try:
                            esp_ms = int(parts[0])
                            raw_kgf = float(parts[1])
                            filt_kgf = float(parts[2])
                            filt_gf = float(parts[3])
                        except ValueError:
                            continue

                        now_iso = datetime.datetime.now().isoformat(timespec="milliseconds")
                        elapsed_s = round(time.time() - start_wall, 3)

                        writer.writerow([
                            now_iso,
                            elapsed_s,
                            esp_ms,
                            f"{raw_kgf:.4f}",
                            f"{filt_kgf:.4f}",
                            f"{filt_gf:.2f}",
                        ])
                        f.flush()
                        row_count += 1
                        print(
                            f"\r[REC #{row_count:04d}] t={elapsed_s:6.2f}s | "
                            f"Raw: {raw_kgf:+7.4f} kgf | "
                            f"Filtered: {filt_kgf:+7.4f} kgf ({filt_gf:+8.2f} gf)",
                            end="",
                            flush=True,
                        )
                else:
                    time.sleep(0.01)
    except KeyboardInterrupt:
        print("\n\n[INFO] Menghentikan stream ('s')...")
        ser.write(b"s\n")
        flush_and_print_serial(ser, wait_sec=0.5)
        print(f"[DONE] Total {row_count} sampel tersimpan di: {csv_path}")


def prompt_float(prompt_text: str) -> Optional[float]:
    while True:
        val_str = input(prompt_text).strip()
        if val_str.lower() in ("q", "quit", "exit"):
            return None
        try:
            return float(val_str)
        except ValueError:
            print("  [!] Masukkan angka desimal yang valid (atau ketik 'q' untuk selesai).")


def run_step_snapshot_logger(ser: serial.Serial) -> None:
    ensure_logs_dir()
    timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(LOGS_DIR, f"step_test_{timestamp}.csv")

    print("\n=====================================================================")
    print("  Interactive Step-Snapshot Mode (DShot + Watt Meter + Tang Ampere)")
    print("=====================================================================")
    print(f"File Output CSV : {csv_path}")
    print("Petunjuk:")
    print("  1. Set nilai throttle DShot pada controller eksternal hingga tunak.")
    print("  2. Masukkan Throttle (%), Tegangan (V), dan Arus (A) saat diminta.")
    print("  3. Script akan mengambil 20 sampel terfilter dari ESP32 ('r').")
    print("  4. Ketik 'q' pada prompt Throttle untuk mengakhiri sesi pengujian.\n")

    ask_tare = input("Jalankan In-Water Tare ('t') sebelum mulai? [Y/n]: ").strip().lower()
    if ask_tare in ("", "y", "yes"):
        trigger_tare(ser)

    step_index = 0
    with open(csv_path, mode="w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "Step_Index",
            "Timestamp_ISO",
            "Throttle_DShot_%",
            "Voltage_V",
            "Current_A",
            "Power_W",
            "Thrust_kgf",
            "Thrust_gf",
            "Thrust_StdDev_gf",
            "Efficiency_gf_per_W",
        ])

        while True:
            print("\n---------------------------------------------------------------------")
            throttle_pct = prompt_float(
                "Masukkan Throttle_DShot_% (misal -50 s/d 100, atau 'q' selesai): "
            )
            if throttle_pct is None:
                break

            voltage_v = prompt_float("Masukkan Voltage_V (dari Watt Meter)                  : ")
            if voltage_v is None:
                break

            current_a = prompt_float("Masukkan Current_A (dari Tang Ampere / Watt Meter)    : ")
            if current_a is None:
                break

            print("[DAQ] Mengambil 20 sampel stabil dari ESP32 (perintah 'r')...")
            snapshot = request_snapshot_from_esp32(ser)
            if snapshot is None:
                print("[WARN] Pengambilan sampel gagal. Silakan ulangi titik throttle ini.")
                continue

            thrust_kgf, thrust_gf, std_dev_gf = snapshot
            power_w = voltage_v * current_a
            if power_w > 1e-3:
                efficiency_gf_per_w = abs(thrust_gf) / power_w
            else:
                efficiency_gf_per_w = 0.0

            step_index += 1
            now_iso = datetime.datetime.now().isoformat(timespec="seconds")

            writer.writerow([
                step_index,
                now_iso,
                f"{throttle_pct:.1f}",
                f"{voltage_v:.2f}",
                f"{current_a:.2f}",
                f"{power_w:.2f}",
                f"{thrust_kgf:.4f}",
                f"{thrust_gf:.2f}",
                f"{std_dev_gf:.2f}",
                f"{efficiency_gf_per_w:.3f}",
            ])
            f.flush()

            print(
                f"  -> [SAVED Step #{step_index}] "
                f"Throttle: {throttle_pct:+6.1f}% | "
                f"Power: {power_w:6.2f} W ({voltage_v:.2f}V, {current_a:.2f}A) | "
                f"Thrust: {thrust_kgf:+.4f} kgf ({thrust_gf:+.1f} ± {std_dev_gf:.1f} gf) | "
                f"Eff: {efficiency_gf_per_w:.2f} gf/W"
            )

    print(f"\n[DONE] Sesi Step-Snapshot selesai ({step_index} titik data).")
    print(f"       Data tersimpan di: {csv_path}")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Underwater Thruster Load Cell DAQ Logger (ESP32 + HX711)"
    )
    parser.add_argument("-p", "--port", help="Port serial ESP32 (contoh: /dev/ttyUSB0 atau COM3)")
    parser.add_argument(
        "-b", "--baud", type=int, default=DEFAULT_BAUD, help=f"Baud rate (default: {DEFAULT_BAUD})"
    )
    parser.add_argument(
        "-m",
        "--mode",
        choices=["step", "continuous", "tare", "calibrate"],
        help="Langsung jalankan mode tertentu tanpa menu utama",
    )
    args = parser.parse_args()

    port = select_serial_port(args.port)
    print(f"[CONNECT] Membuka port serial {port} @ {args.baud} baud...")

    try:
        ser = serial.Serial(port=port, baudrate=args.baud, timeout=0.2)
    except serial.SerialException as exc:
        sys.exit(f"[ERROR] Gagal membuka port serial {port}: {exc}")

    # Wait briefly for ESP32 auto-reset on serial open
    time.sleep(1.5)
    flush_and_print_serial(ser, wait_sec=0.5)

    try:
        if args.mode == "step":
            run_step_snapshot_logger(ser)
            return
        elif args.mode == "continuous":
            run_continuous_logger(ser)
            return
        elif args.mode == "tare":
            trigger_tare(ser)
            return
        elif args.mode == "calibrate":
            run_interactive_calibration(ser)
            return

        while True:
            print("\n=======================================================")
            print("  UNDERWATER THRUSTER DAQ - MENU UTAMA")
            print("=======================================================")
            print("  [1] Interactive Step-Snapshot Mode (Throttle + V + A)")
            print("  [2] Continuous Time-Series Stream Mode (10 Hz CSV)")
            print("  [3] In-Water Tare / Zeroing ('t')")
            print("  [4] Dry Scale Calibration ('c' - Input dalam kg)")
            print("  [5] Tampilkan Info Kalibrasi & Offset Aktif ('p')")
            print("  [q] Keluar")
            print("=======================================================")
            choice = input("Pilih menu [1-5 / q]: ").strip().lower()

            if choice == "1":
                run_step_snapshot_logger(ser)
            elif choice == "2":
                run_continuous_logger(ser)
            elif choice == "3":
                trigger_tare(ser)
            elif choice == "4":
                run_interactive_calibration(ser)
            elif choice == "5":
                trigger_print_info(ser)
            elif choice in ("q", "quit", "exit"):
                print("[INFO] Menutup koneksi serial. Sampai jumpa!")
                break
            else:
                print("[WARN] Pilihan tidak dikenal.")
    finally:
        ser.close()


if __name__ == "__main__":
    main()

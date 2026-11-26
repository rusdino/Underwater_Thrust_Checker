use std::{
    io::{self, BufRead, Write},
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::Duration,
};

use clap::{Args, Parser, Subcommand};
use daq_proto::{Command, Response};

use crate::{
    default_continuous_csv_path, default_output_png_path, default_step_csv_path, find_latest_csv,
    gui, list_candidate_ports, plot_csv_to_png,
    serial_client::select_preferred_port,
    worker::{format_daq_error, format_host_error},
    ByteTransport, ContinuousCsvWriter, DaqClient, HostError, SerialTransport, StepCsvWriter,
    DEFAULT_BAUD,
};

const LOGS_DIR: &str = "logs";
const HANDSHAKE_TIMEOUT: Duration = Duration::from_secs(4);
const SHORT_CMD_TIMEOUT: Duration = Duration::from_millis(1200);
const TARE_TIMEOUT: Duration = Duration::from_secs(6);
const SNAPSHOT_TIMEOUT: Duration = Duration::from_secs(6);
const CAL_ZERO_TIMEOUT: Duration = Duration::from_secs(7);
const CAL_COMMIT_TIMEOUT: Duration = Duration::from_secs(9);

/// Top-level command-line parser for `daq-host`.
#[derive(Debug, Parser)]
#[command(
    name = "daq-host",
    version,
    about = "Underwater Thruster Load Cell DAQ (Native Desktop GUI & Headless CLI)"
)]
pub struct Cli {
    /// Serial port path when launching the default GUI (e.g. /dev/ttyUSB0 or COM3)
    #[arg(short = 'p', long)]
    pub port: Option<String>,

    /// Serial baud rate when launching the default GUI
    #[arg(short = 'b', long, default_value_t = DEFAULT_BAUD)]
    pub baud: u32,

    #[command(subcommand)]
    pub command: Option<Commands>,
}

/// Shared serial connection flags for hardware subcommands.
#[derive(Debug, Clone, Args)]
pub struct SerialArgs {
    /// Serial port path (auto-detects USB/UART bridges when omitted)
    #[arg(short = 'p', long)]
    pub port: Option<String>,

    /// Serial baud rate
    #[arg(short = 'b', long, default_value_t = DEFAULT_BAUD)]
    pub baud: u32,
}

/// Supported `daq-host` operating modes.
#[derive(Debug, Subcommand)]
pub enum Commands {
    /// Launch the native desktop GUI (default when no subcommand is specified)
    Gui(SerialArgs),

    /// Interactive Step-Snapshot CSV logging (manual Throttle_DShot_%, Voltage_V, Current_A)
    Step {
        #[command(flatten)]
        serial: SerialArgs,

        /// Custom output CSV path (defaults to logs/step_test_<timestamp>.csv)
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Skip the initial In-Water Tare prompt
        #[arg(long)]
        no_tare: bool,
    },

    /// Continuous 10 Hz CSV stream logging until Ctrl+C
    Continuous {
        #[command(flatten)]
        serial: SerialArgs,

        /// Custom output CSV path (defaults to logs/continuous_<timestamp>.csv)
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,
    },

    /// Execute a 25-sample In-Water Tare (RAM offset only, preserves cal_factor)
    Tare(SerialArgs),

    /// Run the 2-step Dry Scale Calibration wizard and save to ESP32 flash
    Calibrate {
        #[command(flatten)]
        serial: SerialArgs,

        /// Known calibration mass in kg (prompts interactively if omitted)
        #[arg(short = 'w', long = "weight-kg", allow_negative_numbers = true)]
        weight_kg: Option<f32>,
    },

    /// Query active calibration factor, tare offset, and HX711 sensor status
    Info(SerialArgs),

    /// Render a high-resolution PNG plot offline from a Step-Snapshot or Continuous CSV log
    Plot {
        /// Input CSV file path (defaults to the most recent .csv file in logs/)
        #[arg(value_name = "CSV_PATH")]
        csv_path: Option<PathBuf>,

        /// Output PNG file path (defaults to <csv_stem>.png alongside the CSV)
        #[arg(short = 'o', long = "output", value_name = "OUTPUT_PNG")]
        output_png: Option<PathBuf>,
    },
}

/// Parses command-line arguments and executes the selected mode.
pub fn run() -> Result<(), HostError> {
    let cli = Cli::parse();
    dispatch(cli)
}

/// Executes a parsed [`Cli`] command structure.
pub fn dispatch(cli: Cli) -> Result<(), HostError> {
    match cli.command {
        None => gui::run_gui(cli.port, cli.baud),
        Some(Commands::Gui(args)) => {
            let port = args.port.or(cli.port);
            let baud = if args.baud != DEFAULT_BAUD {
                args.baud
            } else {
                cli.baud
            };
            gui::run_gui(port, baud)
        }
        Some(Commands::Info(args)) => run_info_mode(args),
        Some(Commands::Tare(args)) => run_tare_mode(args),
        Some(Commands::Calibrate { serial, weight_kg }) => run_calibrate_mode(serial, weight_kg),
        Some(Commands::Continuous { serial, output }) => run_continuous_mode(serial, output),
        Some(Commands::Step {
            serial,
            output,
            no_tare,
        }) => run_step_mode(serial, output, no_tare),
        Some(Commands::Plot {
            csv_path,
            output_png,
        }) => run_plot_mode(csv_path, output_png),
    }
}

/// Resolves input CSV and output PNG paths for `daq-host plot`.
pub fn resolve_plot_paths(
    csv_path: Option<PathBuf>,
    output_png: Option<PathBuf>,
    logs_dir: &Path,
) -> Result<(PathBuf, PathBuf), HostError> {
    let resolved_csv = match csv_path {
        Some(path) => path,
        None => find_latest_csv(logs_dir).ok_or_else(|| {
            HostError::InvalidInput(format!(
                "no CSV files found in '{}' (pass CSV_PATH explicitly)",
                logs_dir.display()
            ))
        })?,
    };
    let resolved_png = output_png.unwrap_or_else(|| default_output_png_path(&resolved_csv));
    Ok((resolved_csv, resolved_png))
}

fn run_plot_mode(csv_path: Option<PathBuf>, output_png: Option<PathBuf>) -> Result<(), HostError> {
    let (resolved_csv, resolved_png) =
        resolve_plot_paths(csv_path, output_png, Path::new(LOGS_DIR))?;
    let kind = plot_csv_to_png(&resolved_csv, &resolved_png)?;
    println!(
        "[PLOT] Rendered {:?} chart from '{}' -> '{}'",
        kind,
        resolved_csv.display(),
        resolved_png.display()
    );
    Ok(())
}

fn select_port_for_cli(cli_port: Option<String>) -> Result<String, HostError> {
    if let Some(port) = cli_port {
        let trimmed = port.trim();
        if trimmed.is_empty() {
            return Err(HostError::InvalidInput(
                "serial port path cannot be empty".to_string(),
            ));
        }
        return Ok(trimmed.to_string());
    }

    let ports = list_candidate_ports();
    if ports.is_empty() {
        eprintln!("[WARN] No serial ports detected automatically.");
        print!("Enter serial port path (e.g. /dev/ttyUSB0 or COM3): ");
        io::stdout().flush()?;
        let mut line = String::new();
        io::stdin().lock().read_line(&mut line)?;
        let trimmed = line.trim();
        if trimmed.is_empty() {
            return Err(HostError::InvalidInput(
                "no serial port detected or provided (pass --port)".to_string(),
            ));
        }
        return Ok(trimmed.to_string());
    }

    if ports.len() == 1 {
        let chosen = ports[0].port_name.clone();
        println!("[PORT] Auto-selected {} ({})", chosen, ports[0].description);
        return Ok(chosen);
    }

    println!("\n=== Detected Serial Ports ===");
    for (idx, p) in ports.iter().enumerate() {
        let tag = if p.preferred { " [USB]" } else { "" };
        println!("  [{}] {}{} - {}", idx + 1, p.port_name, tag, p.description);
    }

    let default_port = select_preferred_port(&ports).unwrap_or_else(|| ports[0].port_name.clone());
    print!("Select port number or press ENTER for default [{default_port}]: ");
    io::stdout().flush()?;

    let mut input = String::new();
    let bytes = io::stdin().lock().read_line(&mut input)?;
    if bytes == 0 {
        return Ok(default_port);
    }

    let trimmed = input.trim();
    if trimmed.is_empty() {
        return Ok(default_port);
    }

    if let Ok(index) = trimmed.parse::<usize>() {
        if (1..=ports.len()).contains(&index) {
            return Ok(ports[index - 1].port_name.clone());
        }
        return Err(HostError::InvalidInput(format!(
            "port selection {index} out of range (1..={})",
            ports.len()
        )));
    }

    Ok(trimmed.to_string())
}

fn connect_cli_client(args: SerialArgs) -> Result<DaqClient<SerialTransport>, HostError> {
    let port = select_port_for_cli(args.port)?;
    println!(
        "[CONNECT] Opening {port} @ {} baud (awaiting Ping/Pong handshake)...",
        args.baud
    );
    let transport = SerialTransport::open(&port, args.baud)?;
    let client = DaqClient::connect_and_handshake(transport, HANDSHAKE_TIMEOUT)?;
    println!("[CONNECT] Handshake synchronized.");
    Ok(client)
}

fn run_info_mode(args: SerialArgs) -> Result<(), HostError> {
    let mut client = connect_cli_client(args)?;
    match client.send_command(Command::GetInfo, SHORT_CMD_TIMEOUT)? {
        Response::Info {
            cal_factor_counts_per_gf,
            tare_offset_raw,
            streaming,
            sensor_status,
            latest_raw_gf,
            latest_filtered_gf,
            cal_persisted,
        } => {
            println!("\n=== ESP32 DAQ Status ===");
            println!(
                "  Cal factor     : {:.4} counts/gf ({})",
                cal_factor_counts_per_gf,
                if cal_persisted {
                    "flash persisted"
                } else {
                    "default RAM fallback"
                }
            );
            println!("  Tare offset    : {tare_offset_raw} raw counts");
            println!("  Streaming      : {streaming}");
            println!("  Sensor status  : {sensor_status:?}");
            println!(
                "  Latest raw     : {:+.2} gf ({:+.4} kgf)",
                latest_raw_gf,
                latest_raw_gf / 1000.0
            );
            println!(
                "  Latest filtered: {:+.2} gf ({:+.4} kgf)",
                latest_filtered_gf,
                latest_filtered_gf / 1000.0
            );
            Ok(())
        }
        other => Err(HostError::Protocol(format!(
            "unexpected response to GetInfo: {other:?}"
        ))),
    }
}

fn run_tare_mode(args: SerialArgs) -> Result<(), HostError> {
    let mut client = connect_cli_client(args)?;
    execute_tare(&mut client)
}

fn execute_tare<T: ByteTransport>(client: &mut DaqClient<T>) -> Result<(), HostError> {
    println!("[TARE] Running 25-sample In-Water Tare...");
    match client.send_command(Command::Tare, TARE_TIMEOUT)? {
        Response::TareOk {
            new_offset_raw,
            cal_factor_counts_per_gf,
        } => {
            println!(
                "[TARE] Complete: new_offset_raw={new_offset_raw}, cal_factor={cal_factor_counts_per_gf:.4} counts/gf (preserved)"
            );
            Ok(())
        }
        other => Err(HostError::Protocol(format!(
            "unexpected response to Tare: {other:?}"
        ))),
    }
}

fn run_calibrate_mode(args: SerialArgs, weight_kg_arg: Option<f32>) -> Result<(), HostError> {
    if let Some(w) = weight_kg_arg {
        validate_positive_weight_kg(w)?;
    }

    let mut client = connect_cli_client(args)?;
    let stdin = io::stdin();
    let mut stdin_lock = stdin.lock();
    let mut stdout = io::stdout();
    run_calibrate_with_io(&mut client, weight_kg_arg, &mut stdin_lock, &mut stdout)
}

/// Runs the 2-step Dry Scale Calibration flow against an open `DaqClient`.
///
/// Validates any pre-supplied `--weight-kg` before issuing `CalReadZero` and sends
/// best-effort `Command::CalCancel` if Step 2 is aborted or errors after `CalReadZero`.
pub fn run_calibrate_with_io<T: ByteTransport>(
    client: &mut DaqClient<T>,
    weight_kg_arg: Option<f32>,
    reader: &mut dyn BufRead,
    out: &mut dyn Write,
) -> Result<(), HostError> {
    if let Some(w) = weight_kg_arg {
        validate_positive_weight_kg(w)?;
    }

    writeln!(
        out,
        "\n=== Dry Scale Calibration Wizard (Persisted to ESP32 Flash) ==="
    )?;
    writeln!(out, "Step 1: Remove ALL weight/load from the load cell.")?;
    write!(
        out,
        "Press ENTER when unloaded to read 30-sample zero baseline (or 'q' to cancel): "
    )?;
    out.flush()?;

    let mut line = String::new();
    let read_bytes = reader.read_line(&mut line)?;
    if read_bytes == 0
        || matches!(
            line.trim().to_ascii_lowercase().as_str(),
            "q" | "quit" | "cancel"
        )
    {
        writeln!(out, "[CAL] Cancelled before Step 1.")?;
        return Ok(());
    }

    writeln!(out, "[CAL] Reading 30-sample zero baseline...")?;
    let raw_zero = match client.send_command(Command::CalReadZero, CAL_ZERO_TIMEOUT)? {
        Response::CalZeroReady { raw_zero_baseline } => {
            writeln!(
                out,
                "[CAL] Step 1 complete: raw_zero_baseline = {raw_zero_baseline} counts"
            )?;
            raw_zero_baseline
        }
        other => {
            return Err(HostError::Protocol(format!(
                "unexpected response to CalReadZero: {other:?}"
            )));
        }
    };

    let known_weight_kg = match weight_kg_arg {
        Some(w) => {
            writeln!(
                out,
                "[CAL] Using --weight-kg = {w:.4} kg; place weight on load cell now."
            )?;
            write!(
                out,
                "Press ENTER when weight is stable (or 'q' to cancel): "
            )?;
            if let Err(err) = out.flush() {
                let _ = client.send_command(Command::CalCancel, SHORT_CMD_TIMEOUT);
                return Err(err.into());
            }
            let mut confirm = String::new();
            let n = match reader.read_line(&mut confirm) {
                Ok(n) => n,
                Err(err) => {
                    let _ = client.send_command(Command::CalCancel, SHORT_CMD_TIMEOUT);
                    return Err(err.into());
                }
            };
            if n == 0
                || matches!(
                    confirm.trim().to_ascii_lowercase().as_str(),
                    "q" | "quit" | "cancel"
                )
            {
                let _ = client.send_command(Command::CalCancel, SHORT_CMD_TIMEOUT);
                writeln!(out, "[CAL] Calibration cancelled.")?;
                return Ok(());
            }
            w
        }
        None => {
            writeln!(
                out,
                "\nStep 2: Place the known calibration weight on the load cell."
            )?;
            match prompt_positive_f32_with_io(
                "Enter known weight in kg (e.g. 2.50), or 'q' to cancel: ",
                reader,
                out,
            ) {
                Ok(Some(w)) => w,
                Ok(None) => {
                    let _ = client.send_command(Command::CalCancel, SHORT_CMD_TIMEOUT);
                    writeln!(out, "[CAL] Calibration cancelled.")?;
                    return Ok(());
                }
                Err(err) => {
                    let _ = client.send_command(Command::CalCancel, SHORT_CMD_TIMEOUT);
                    return Err(err);
                }
            }
        }
    };

    writeln!(
        out,
        "[CAL] Reading 30 loaded samples for {known_weight_kg:.4} kg, saving flash & verifying (10 samples)..."
    )?;
    match client.send_command(
        Command::CalCommitLoad { known_weight_kg },
        CAL_COMMIT_TIMEOUT,
    ) {
        Ok(Response::CalCommitted {
            cal_factor_counts_per_gf,
            raw_zero_baseline,
            raw_loaded,
            verify_kgf,
            verify_gf,
        }) => {
            writeln!(out, "\n[CAL] Calibration committed and saved to flash!")?;
            writeln!(
                out,
                "  Zero baseline raw : {raw_zero_baseline} (step1={raw_zero})"
            )?;
            writeln!(out, "  Loaded raw        : {raw_loaded}")?;
            writeln!(
                out,
                "  New cal_factor    : {cal_factor_counts_per_gf:.4} counts/gf"
            )?;
            writeln!(
                out,
                "  Verification read : {verify_kgf:+.4} kgf ({verify_gf:+.2} gf)"
            )?;
            Ok(())
        }
        Ok(other) => {
            let _ = client.send_command(Command::CalCancel, SHORT_CMD_TIMEOUT);
            Err(HostError::Protocol(format!(
                "unexpected response to CalCommitLoad: {other:?}"
            )))
        }
        Err(err) => {
            let _ = client.send_command(Command::CalCancel, SHORT_CMD_TIMEOUT);
            Err(err)
        }
    }
}

fn run_continuous_mode(args: SerialArgs, output: Option<PathBuf>) -> Result<(), HostError> {
    let mut client = connect_cli_client(args)?;
    let csv_path = output.unwrap_or_else(|| default_continuous_csv_path(Path::new(LOGS_DIR)));
    let mut writer = ContinuousCsvWriter::create(&csv_path)?;

    let running = Arc::new(AtomicBool::new(true));
    let signal_flag = Arc::clone(&running);
    if let Err(err) = ctrlc::set_handler(move || {
        signal_flag.store(false, Ordering::SeqCst);
    }) {
        eprintln!("[WARN] Could not register Ctrl+C handler: {err}");
    }

    println!("\n=== Continuous Stream Mode ===");
    println!("Saving CSV to: {}", csv_path.display());
    println!("Press Ctrl+C to stop recording cleanly.\n");

    let mut stdout = io::stdout();
    let res = run_continuous_loop(&mut client, &mut writer, &running, &mut stdout);
    println!(
        "\n[DONE] Saved {} samples to '{}'.",
        writer.row_count(),
        writer.path().display()
    );
    res
}

/// Runs the continuous streaming loop until `running` becomes `false` or a transport error occurs.
///
/// Always attempts to send `Command::SetStreaming { enabled: false }` before returning.
pub fn run_continuous_loop<T: ByteTransport>(
    client: &mut DaqClient<T>,
    writer: &mut ContinuousCsvWriter,
    running: &AtomicBool,
    out: &mut dyn Write,
) -> Result<(), HostError> {
    client.send_command(Command::SetStreaming { enabled: true }, SHORT_CMD_TIMEOUT)?;

    let mut loop_err: Option<HostError> = None;
    while running.load(Ordering::Acquire) {
        match client.poll_next_response(Duration::from_millis(100)) {
            Ok(None) => {}
            Ok(Some(env)) => match env.payload {
                Response::StreamSample {
                    time_ms,
                    raw_kgf,
                    filtered_kgf,
                    filtered_gf,
                } => {
                    match writer.write_sample(
                        time_ms,
                        f64::from(raw_kgf),
                        f64::from(filtered_kgf),
                        f64::from(filtered_gf),
                    ) {
                        Ok(row) => {
                            let _ = write!(
                                out,
                                "\r[REC #{:04}] t={:6.2}s | Raw: {:+7.4} kgf | Filtered: {:+7.4} kgf ({:+8.2} gf)",
                                writer.row_count(),
                                row.elapsed_s,
                                raw_kgf,
                                filtered_kgf,
                                filtered_gf
                            );
                            let _ = out.flush();
                        }
                        Err(err) => {
                            loop_err = Some(err);
                            break;
                        }
                    }
                }
                Response::Error(daq_err) => {
                    let _ = writeln!(out, "\n[DEVICE ERROR] {}", format_daq_error(daq_err));
                }
                _ => {}
            },
            Err(HostError::Codec(_)) => {
                // Skip isolated malformed frames cleanly.
            }
            Err(err) => {
                loop_err = Some(err);
                break;
            }
        }
    }

    let _ = writeln!(out, "\n[STREAM] Stopping ESP32 stream...");
    let stop_res = client.send_command(Command::SetStreaming { enabled: false }, SHORT_CMD_TIMEOUT);

    if let Some(err) = loop_err {
        return Err(err);
    }
    if let Err(err) = stop_res {
        eprintln!(
            "[WARN] Failed to confirm SetStreaming(false): {}",
            format_host_error(&err)
        );
    }
    Ok(())
}

fn run_step_mode(
    args: SerialArgs,
    output: Option<PathBuf>,
    no_tare: bool,
) -> Result<(), HostError> {
    let mut client = connect_cli_client(args)?;
    let csv_path = output.unwrap_or_else(|| default_step_csv_path(Path::new(LOGS_DIR)));

    println!("\n=====================================================================");
    println!("  Interactive Step-Snapshot Mode (DShot + Watt Meter + Clamp Meter)");
    println!("=====================================================================");
    println!("Output CSV : {}", csv_path.display());
    println!("Instructions:");
    println!("  1. Set external ESC DShot throttle and wait for steady state.");
    println!("  2. Enter Throttle (%), Voltage (V), and Current (A).");
    println!("  3. Host reads 20 filtered samples from ESP32 and flushes CSV row.");
    println!("  4. Enter 'q' at any prompt to end the session.\n");

    if !no_tare {
        print!("Run In-Water Tare before starting? [Y/n]: ");
        io::stdout().flush()?;
        let mut ans = String::new();
        let _ = io::stdin().lock().read_line(&mut ans)?;
        let lower = ans.trim().to_ascii_lowercase();
        if lower.is_empty() || lower == "y" || lower == "yes" {
            execute_tare(&mut client)?;
        }
    }

    let mut writer: Option<StepCsvWriter> = None;

    loop {
        println!("\n---------------------------------------------------------------------");
        let Some(throttle_pct) = prompt_finite_f64(
            "Enter Throttle_DShot_% (e.g. -50 to 100, or 'q' to finish): ",
            true,
        )?
        else {
            break;
        };

        let Some(voltage_v) = prompt_finite_f64("Enter Voltage_V (Watt Meter): ", false)? else {
            break;
        };

        let Some(current_a) = prompt_finite_f64("Enter Current_A (Clamp/Watt Meter): ", false)?
        else {
            break;
        };

        println!("[DAQ] Reading 20 filtered samples from ESP32...");
        match client.send_command(Command::ReadSnapshot, SNAPSHOT_TIMEOUT) {
            Ok(Response::Snapshot {
                avg_kgf,
                avg_gf,
                std_dev_gf,
            }) => {
                if writer.is_none() {
                    writer = Some(StepCsvWriter::create(&csv_path)?);
                }
                if let Some(w) = writer.as_mut() {
                    let row = w.record_snapshot(
                        throttle_pct,
                        voltage_v,
                        current_a,
                        f64::from(avg_kgf),
                        f64::from(avg_gf),
                        f64::from(std_dev_gf),
                    )?;
                    println!(
                        "  -> [SAVED Step #{}] Throttle: {:+6.1}% | Power: {:6.2} W ({:.2}V, {:.2}A) | Thrust: {:+.4} kgf ({:+.1} ± {:.1} gf) | Eff: {:.2} gf/W",
                        row.step_index,
                        row.throttle_dshot_pct,
                        row.power_w,
                        row.voltage_v,
                        row.current_a,
                        row.thrust_kgf,
                        row.thrust_gf,
                        row.thrust_stddev_gf,
                        row.efficiency_gf_per_w
                    );
                }
            }
            Ok(other) => {
                eprintln!("[WARN] Unexpected response to ReadSnapshot: {other:?}");
            }
            Err(err) => {
                eprintln!(
                    "[WARN] Snapshot failed ({}). Please retry this throttle step.",
                    format_host_error(&err)
                );
            }
        }
    }

    let total_steps = writer.as_ref().map_or(0, StepCsvWriter::step_count);
    println!("\n[DONE] Step-Snapshot session complete ({total_steps} steps).");
    if total_steps > 0 {
        println!("       Data saved to: {}", csv_path.display());
    } else {
        println!("       No steps recorded; no CSV file created.");
    }
    Ok(())
}

fn validate_positive_weight_kg(w: f32) -> Result<(), HostError> {
    if !w.is_finite() || w <= 0.0 || !(w * 1000.0).is_finite() {
        return Err(HostError::InvalidInput(
            "known weight in kg must be finite and > 0.0".to_string(),
        ));
    }
    Ok(())
}

fn prompt_positive_f32_with_io(
    prompt: &str,
    reader: &mut dyn BufRead,
    out: &mut dyn Write,
) -> Result<Option<f32>, HostError> {
    loop {
        write!(out, "{prompt}")?;
        out.flush()?;
        let mut line = String::new();
        let bytes = reader.read_line(&mut line)?;
        if bytes == 0 {
            return Ok(None);
        }
        let trimmed = line.trim();
        if matches!(
            trimmed.to_ascii_lowercase().as_str(),
            "q" | "quit" | "exit" | "cancel"
        ) {
            return Ok(None);
        }
        match trimmed.parse::<f32>() {
            Ok(val) if validate_positive_weight_kg(val).is_ok() => return Ok(Some(val)),
            _ => writeln!(
                out,
                "  [!] Enter a valid positive finite weight in kg (or 'q' to cancel)."
            )?,
        }
    }
}

fn prompt_finite_f64(prompt: &str, allow_negative: bool) -> Result<Option<f64>, HostError> {
    let stdin = io::stdin();
    loop {
        print!("{prompt}");
        io::stdout().flush()?;
        let mut line = String::new();
        let bytes = stdin.lock().read_line(&mut line)?;
        if bytes == 0 {
            return Ok(None);
        }
        let trimmed = line.trim();
        if matches!(trimmed.to_ascii_lowercase().as_str(), "q" | "quit" | "exit") {
            return Ok(None);
        }
        match trimmed.parse::<f64>() {
            Ok(val) if val.is_finite() && (allow_negative || val >= 0.0) => return Ok(Some(val)),
            _ if !allow_negative => {
                println!("  [!] Enter a valid finite number >= 0 (or 'q' to finish).")
            }
            _ => println!("  [!] Enter a valid finite decimal number (or 'q' to finish)."),
        }
    }
}

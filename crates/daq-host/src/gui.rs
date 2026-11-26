use std::{
    collections::VecDeque,
    path::{Path, PathBuf},
    sync::Arc,
};

use daq_proto::SensorStatus;
use eframe::egui::{self, Color32, RichText};
use egui_plot::{Corner, HLine, Legend, Line, MarkerShape, Plot, PlotPoints, Points};

use crate::{
    default_continuous_csv_path, default_output_png_path, default_step_csv_path, plot_csv_to_png,
    worker::{spawn_worker, DeviceInfoSnapshot, UiToWorker, WorkerHandle, WorkerToUi},
    HostError, PortChoice, StepCsvWriter, StepRow,
};

const LOGS_DIR: &str = "logs";
const MAX_LIVE_POINTS: usize = 600;

const COLOR_BLUE: Color32 = Color32::from_rgb(31, 119, 180);
const COLOR_LIGHT_BLUE: Color32 = Color32::from_rgb(120, 175, 225);
const COLOR_RED: Color32 = Color32::from_rgb(214, 39, 40);
const COLOR_ORANGE: Color32 = Color32::from_rgb(255, 127, 14);
const COLOR_GREEN: Color32 = Color32::from_rgb(44, 160, 44);
const COLOR_GRAY: Color32 = Color32::from_rgb(130, 130, 130);
const COLOR_AMBER: Color32 = Color32::from_rgb(220, 150, 30);

/// Launches the native desktop `eframe`/`egui` application.
pub fn run_gui(initial_port: Option<String>, baud: u32) -> Result<(), HostError> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Underwater Thruster Load Cell DAQ")
            .with_inner_size([1280.0, 840.0])
            .with_min_inner_size([920.0, 620.0]),
        ..Default::default()
    };

    eframe::run_native(
        "daq-host",
        options,
        Box::new(move |cc| Ok(Box::new(DaqApp::new(cc, initial_port, baud)))),
    )
    .map_err(|err| HostError::Gui(err.to_string()))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DaqTab {
    LiveMonitor,
    StepTest,
    DryCalibration,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ToastSeverity {
    Info,
    Success,
    Error,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PendingOp {
    Connecting,
    Tare,
    Snapshot,
    CalZero,
    CalCommit,
    CalCancel,
}

impl PendingOp {
    fn label(self) -> &'static str {
        match self {
            Self::Connecting => "Connecting and handshaking with ESP32...",
            Self::Tare => "Running In-Water Tare (25 samples)...",
            Self::Snapshot => "Acquiring Step Snapshot (20 samples)...",
            Self::CalZero => "Calibration Step 1: Reading Zero Baseline (30 samples)...",
            Self::CalCommit => {
                "Calibration Step 2: Reading Loaded ADC, Saving Flash & Verifying..."
            }
            Self::CalCancel => "Cancelling pending calibration...",
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct LiveSamplePoint {
    elapsed_s: f64,
    raw_kgf: f32,
    filtered_kgf: f32,
}

#[derive(Debug, Clone, Copy)]
struct CalVerification {
    cal_factor_counts_per_gf: f32,
    raw_zero_baseline: i32,
    raw_loaded: i32,
    verify_kgf: f32,
    verify_gf: f32,
}

/// Native `eframe::App` state for the Underwater Thruster Load Cell DAQ desktop GUI.
pub struct DaqApp {
    worker: WorkerHandle,
    ports: Vec<PortChoice>,
    selected_port: String,
    baud: u32,
    connected: bool,
    connected_port: Option<String>,
    device_info: Option<DeviceInfoSnapshot>,
    pending_op: Option<PendingOp>,
    active_tab: DaqTab,

    // Tab 1: Live Monitor & Continuous Log
    live_points: VecDeque<LiveSamplePoint>,
    live_window_secs: f64,
    stream_epoch_ms: Option<u64>,
    latest_raw_kgf: Option<f32>,
    latest_filtered_kgf: Option<f32>,
    latest_filtered_gf: Option<f32>,
    recording_csv: Option<PathBuf>,
    recording_rows: u64,
    last_continuous_csv: Option<PathBuf>,

    // Tab 2: Step-Snapshot Test
    throttle_input: String,
    voltage_input: String,
    current_input: String,
    step_writer: Option<StepCsvWriter>,
    step_csv_path: Option<PathBuf>,
    step_rows: Vec<StepRow>,

    // Tab 3: Dry Calibration Wizard
    cal_zero_baseline: Option<i32>,
    cal_weight_kg_input: String,
    cal_verification: Option<CalVerification>,

    // Bottom status / toast bar
    status_severity: ToastSeverity,
    status_message: String,
}

impl DaqApp {
    fn new(cc: &eframe::CreationContext<'_>, initial_port: Option<String>, baud: u32) -> Self {
        let ctx = cc.egui_ctx.clone();
        let repaint = Arc::new(move || ctx.request_repaint());
        let worker = spawn_worker(repaint);

        let _ = worker.send(UiToWorker::RefreshPorts);

        let mut app = Self {
            worker,
            ports: Vec::new(),
            selected_port: initial_port.clone().unwrap_or_default(),
            baud,
            connected: false,
            connected_port: None,
            device_info: None,
            pending_op: None,
            active_tab: DaqTab::LiveMonitor,
            live_points: VecDeque::with_capacity(MAX_LIVE_POINTS),
            live_window_secs: 30.0,
            stream_epoch_ms: None,
            latest_raw_kgf: None,
            latest_filtered_kgf: None,
            latest_filtered_gf: None,
            recording_csv: None,
            recording_rows: 0,
            last_continuous_csv: None,
            throttle_input: "0.0".to_string(),
            voltage_input: "16.0".to_string(),
            current_input: "0.0".to_string(),
            step_writer: None,
            step_csv_path: None,
            step_rows: Vec::new(),
            cal_zero_baseline: None,
            cal_weight_kg_input: "1.000".to_string(),
            cal_verification: None,
            status_severity: ToastSeverity::Info,
            status_message: "Ready. Select a serial port and click Connect.".to_string(),
        };

        if let Some(port) = initial_port {
            app.send_connect(port);
        }

        app
    }

    fn set_status(&mut self, severity: ToastSeverity, msg: impl Into<String>) {
        self.status_severity = severity;
        self.status_message = msg.into();
    }

    fn export_png_and_set_status(&mut self, csv_path: &Path, label: &str) {
        let png_path = default_output_png_path(csv_path);
        match plot_csv_to_png(csv_path, &png_path) {
            Ok(_) => self.set_status(
                ToastSeverity::Success,
                format!("Exported {label} to {}", png_path.display()),
            ),
            Err(err) => self.set_status(ToastSeverity::Error, format!("Export PNG failed: {err}")),
        }
    }

    fn send_worker(&mut self, cmd: UiToWorker) -> bool {
        if let Err(err) = self.worker.send(cmd) {
            self.pending_op = None;
            self.set_status(ToastSeverity::Error, err.to_string());
            return false;
        }
        true
    }

    fn send_connect(&mut self, port: String) {
        let trimmed = port.trim().to_string();
        if trimmed.is_empty() {
            self.set_status(
                ToastSeverity::Error,
                "Please select or enter a serial port path before connecting.",
            );
            return;
        }
        self.selected_port = trimmed.clone();
        self.pending_op = Some(PendingOp::Connecting);
        self.set_status(
            ToastSeverity::Info,
            format!("Connecting to {trimmed} @ {} baud...", self.baud),
        );
        self.send_worker(UiToWorker::Connect {
            port: trimmed,
            baud: self.baud,
        });
    }

    fn drain_worker_events(&mut self) {
        while let Some(event) = self.worker.try_recv() {
            self.handle_worker_event(event);
        }
    }

    fn handle_worker_event(&mut self, event: WorkerToUi) {
        match event {
            WorkerToUi::PortsRefreshed(ports) => {
                self.ports = ports;
                if self.selected_port.is_empty() {
                    if let Some(first) = self.ports.first() {
                        self.selected_port = first.port_name.clone();
                    }
                }
            }
            WorkerToUi::Connected { port, baud, info } => {
                self.pending_op = None;
                self.connected = true;
                self.connected_port = Some(port.clone());
                self.device_info = Some(info.clone());
                self.stream_epoch_ms = None;
                self.live_points.clear();
                self.latest_raw_kgf = Some(info.latest_raw_gf / 1000.0);
                self.latest_filtered_kgf = Some(info.latest_filtered_gf / 1000.0);
                self.latest_filtered_gf = Some(info.latest_filtered_gf);
                self.cal_zero_baseline = None;
                self.set_status(
                    ToastSeverity::Success,
                    format!(
                        "Connected to {port} @ {baud} baud (cal_factor={:.3} counts/gf, status={:?}).",
                        info.cal_factor_counts_per_gf, info.sensor_status
                    ),
                );
            }
            WorkerToUi::Disconnected { reason } => {
                self.pending_op = None;
                self.connected = false;
                self.connected_port = None;
                self.device_info = None;
                self.recording_csv = None;
                self.cal_zero_baseline = None;
                match reason {
                    Some(msg) => {
                        self.set_status(ToastSeverity::Error, format!("Disconnected: {msg}"))
                    }
                    None => self.set_status(ToastSeverity::Info, "Disconnected from ESP32."),
                }
            }
            WorkerToUi::InfoUpdated(info) => {
                if self.live_points.is_empty()
                    || !info.streaming
                    || info.sensor_status != SensorStatus::Ok
                {
                    self.latest_raw_kgf = Some(info.latest_raw_gf / 1000.0);
                    self.latest_filtered_kgf = Some(info.latest_filtered_gf / 1000.0);
                    self.latest_filtered_gf = Some(info.latest_filtered_gf);
                }
                self.device_info = Some(info);
            }
            WorkerToUi::StreamSample {
                time_ms,
                raw_kgf,
                filtered_kgf,
                filtered_gf,
                recording_rows,
            } => {
                let epoch = *self.stream_epoch_ms.get_or_insert(time_ms);
                let elapsed_s = time_ms.saturating_sub(epoch) as f64 / 1000.0;
                if self.live_points.len() >= MAX_LIVE_POINTS {
                    self.live_points.pop_front();
                }
                self.live_points.push_back(LiveSamplePoint {
                    elapsed_s,
                    raw_kgf,
                    filtered_kgf,
                });
                self.latest_raw_kgf = Some(raw_kgf);
                self.latest_filtered_kgf = Some(filtered_kgf);
                self.latest_filtered_gf = Some(filtered_gf);
                if let Some(rows) = recording_rows {
                    self.recording_rows = rows;
                }
                if let Some(info) = self.device_info.as_mut() {
                    info.sensor_status = SensorStatus::Ok;
                }
            }
            WorkerToUi::TareCompleted {
                new_offset_raw,
                cal_factor_counts_per_gf,
            } => {
                self.pending_op = None;
                self.set_status(
                    ToastSeverity::Success,
                    format!(
                        "In-Water Tare complete: offset={new_offset_raw} counts (cal_factor={cal_factor_counts_per_gf:.3} counts/gf preserved)."
                    ),
                );
            }
            WorkerToUi::SnapshotCompleted {
                throttle_pct,
                voltage_v,
                current_a,
                avg_kgf,
                avg_gf,
                std_dev_gf,
            } => {
                self.pending_op = None;
                self.record_step_snapshot(
                    throttle_pct,
                    voltage_v,
                    current_a,
                    f64::from(avg_kgf),
                    f64::from(avg_gf),
                    f64::from(std_dev_gf),
                );
            }
            WorkerToUi::CalZeroReady { raw_zero_baseline } => {
                self.pending_op = None;
                self.cal_zero_baseline = Some(raw_zero_baseline);
                self.cal_verification = None;
                self.set_status(
                    ToastSeverity::Success,
                    format!(
                        "Calibration Step 1 ready: raw_zero_baseline = {raw_zero_baseline}. Place known weight and click Commit & Save."
                    ),
                );
            }
            WorkerToUi::CalCommitted {
                cal_factor_counts_per_gf,
                raw_zero_baseline,
                raw_loaded,
                verify_kgf,
                verify_gf,
            } => {
                self.pending_op = None;
                self.cal_zero_baseline = None;
                self.cal_verification = Some(CalVerification {
                    cal_factor_counts_per_gf,
                    raw_zero_baseline,
                    raw_loaded,
                    verify_kgf,
                    verify_gf,
                });
                self.set_status(
                    ToastSeverity::Success,
                    format!(
                        "Calibration saved to flash! cal_factor={cal_factor_counts_per_gf:.3} counts/gf, verify={verify_kgf:+.4} kgf ({verify_gf:+.1} gf)."
                    ),
                );
            }
            WorkerToUi::CalCancelled => {
                self.pending_op = None;
                self.cal_zero_baseline = None;
                self.set_status(ToastSeverity::Info, "Dry calibration cancelled.");
            }
            WorkerToUi::ContinuousCsvStarted { path } => {
                self.last_continuous_csv = Some(path.clone());
                self.recording_csv = Some(path.clone());
                self.recording_rows = 0;
                self.set_status(
                    ToastSeverity::Success,
                    format!("Recording continuous CSV to {}", path.display()),
                );
            }
            WorkerToUi::ContinuousCsvStopped { path, row_count } => {
                self.recording_csv = None;
                self.last_continuous_csv = Some(path.clone());
                self.recording_rows = row_count;
                self.set_status(
                    ToastSeverity::Success,
                    format!(
                        "Stopped CSV recording: {row_count} rows saved to {}",
                        path.display()
                    ),
                );
            }
            WorkerToUi::CommandFailed { context, error } => {
                self.pending_op = None;
                self.set_status(ToastSeverity::Error, format!("{context} failed: {error}"));
            }
        }
    }

    fn record_step_snapshot(
        &mut self,
        throttle_pct: f64,
        voltage_v: f64,
        current_a: f64,
        avg_kgf: f64,
        avg_gf: f64,
        std_dev_gf: f64,
    ) {
        if self.step_writer.is_none() {
            let path = default_step_csv_path(Path::new(LOGS_DIR));
            match StepCsvWriter::create(&path) {
                Ok(writer) => {
                    self.step_csv_path = Some(path);
                    self.step_writer = Some(writer);
                }
                Err(err) => {
                    self.set_status(
                        ToastSeverity::Error,
                        format!("Failed to create step CSV file: {err}"),
                    );
                    return;
                }
            }
        }

        let Some(writer) = self.step_writer.as_mut() else {
            return;
        };

        match writer.record_snapshot(
            throttle_pct,
            voltage_v,
            current_a,
            avg_kgf,
            avg_gf,
            std_dev_gf,
        ) {
            Ok(row) => {
                let step_idx = row.step_index;
                let csv_disp = writer.path().display().to_string();
                self.step_rows.push(row);
                self.set_status(
                    ToastSeverity::Success,
                    format!(
                        "Recorded Step #{step_idx} ({avg_kgf:+.4} kgf ± {std_dev_gf:.2} gf) -> {csv_disp}"
                    ),
                );
            }
            Err(err) => {
                self.set_status(
                    ToastSeverity::Error,
                    format!("Failed to write step snapshot CSV row: {err}"),
                );
            }
        }
    }

    fn render_top_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Port:").strong());

            let combo_label = if self.selected_port.is_empty() {
                "Select serial port...".to_string()
            } else {
                self.selected_port.clone()
            };

            egui::ComboBox::from_id_salt("serial_port_combo")
                .selected_text(combo_label)
                .width(240.0)
                .show_ui(ui, |ui| {
                    if self.ports.is_empty() {
                        ui.label("No serial ports detected");
                    } else {
                        for choice in &self.ports {
                            let tag = if choice.preferred { " [USB]" } else { "" };
                            let label =
                                format!("{}{} — {}", choice.port_name, tag, choice.description);
                            ui.selectable_value(
                                &mut self.selected_port,
                                choice.port_name.clone(),
                                label,
                            );
                        }
                    }
                });

            ui.add_enabled(
                !self.connected && self.pending_op != Some(PendingOp::Connecting),
                egui::TextEdit::singleline(&mut self.selected_port)
                    .desired_width(140.0)
                    .hint_text("/dev/ttyUSB0"),
            );

            if ui
                .add_enabled(
                    self.pending_op != Some(PendingOp::Connecting),
                    egui::Button::new("Refresh"),
                )
                .clicked()
            {
                self.send_worker(UiToWorker::RefreshPorts);
            }

            if self.connected {
                if ui.button("Disconnect").clicked() {
                    self.send_worker(UiToWorker::Disconnect);
                }
            } else {
                let is_connecting = self.pending_op == Some(PendingOp::Connecting);
                let label = if is_connecting {
                    "Connecting..."
                } else {
                    "Connect"
                };
                if ui
                    .add_enabled(!is_connecting, egui::Button::new(label))
                    .clicked()
                {
                    let port = self.selected_port.clone();
                    self.send_connect(port);
                }
            }

            ui.separator();

            // Connection & SensorStatus badge
            let (badge_text, badge_color) = if !self.connected {
                ("DISCONNECTED".to_string(), COLOR_GRAY)
            } else {
                match self.device_info.as_ref().map(|i| i.sensor_status) {
                    Some(SensorStatus::Ok) => ("CONNECTED · OK".to_string(), COLOR_GREEN),
                    Some(SensorStatus::Timeout) => ("CONNECTED · Timeout".to_string(), COLOR_RED),
                    Some(SensorStatus::RailStuck) => {
                        ("CONNECTED · RailStuck".to_string(), COLOR_RED)
                    }
                    None => ("CONNECTED".to_string(), COLOR_AMBER),
                }
            };
            draw_badge(ui, &badge_text, badge_color);

            ui.separator();

            // Active cal_factor & persisted badge
            if let Some(info) = &self.device_info {
                ui.label(
                    RichText::new(format!(
                        "Cal: {:.3} counts/gf",
                        info.cal_factor_counts_per_gf
                    ))
                    .monospace()
                    .strong(),
                );
                if info.cal_persisted {
                    draw_badge(ui, "Flash Persisted", COLOR_GREEN);
                } else {
                    draw_badge(ui, "Default (Uncalibrated)", COLOR_AMBER);
                }
            } else {
                ui.label(RichText::new("Cal: -- counts/gf").monospace());
            }

            ui.separator();

            // One-click In-Water Tare button
            let tare_enabled = self.connected && self.pending_op.is_none();
            if ui
                .add_enabled(tare_enabled, egui::Button::new("In-Water Tare"))
                .on_hover_text("Zero offset in RAM (25 samples) without changing cal_factor")
                .clicked()
            {
                self.pending_op = Some(PendingOp::Tare);
                self.set_status(ToastSeverity::Info, "Running In-Water Tare (25 samples)...");
                self.send_worker(UiToWorker::Tare);
            }
        });
    }

    fn render_tabs(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.selectable_value(
                &mut self.active_tab,
                DaqTab::LiveMonitor,
                "1. Live Monitor & Continuous Log",
            );
            ui.selectable_value(
                &mut self.active_tab,
                DaqTab::StepTest,
                "2. Step-Snapshot Test",
            );
            ui.selectable_value(
                &mut self.active_tab,
                DaqTab::DryCalibration,
                "3. Dry Calibration Wizard",
            );
        });
        ui.separator();

        match self.active_tab {
            DaqTab::LiveMonitor => self.render_live_monitor_tab(ui),
            DaqTab::StepTest => self.render_step_test_tab(ui),
            DaqTab::DryCalibration => self.render_calibration_tab(ui),
        }
    }

    fn render_live_monitor_tab(&mut self, ui: &mut egui::Ui) {
        // Large real-time readout + controls
        ui.horizontal_wrapped(|ui| {
            egui::Frame::group(ui.style()).show(ui, |ui| {
                ui.vertical(|ui| {
                    ui.label(RichText::new("Filtered Thrust").small().weak());
                    let (kgf_text, gf_text) =
                        match (self.latest_filtered_kgf, self.latest_filtered_gf) {
                            (Some(kgf), Some(gf)) => {
                                (format!("{kgf:+.4} kgf"), format!("{gf:+.1} gf"))
                            }
                            _ => ("---.---- kgf".to_string(), "---.- gf".to_string()),
                        };
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(kgf_text)
                                .size(32.0)
                                .monospace()
                                .strong()
                                .color(COLOR_BLUE),
                        );
                        ui.add_space(12.0);
                        ui.label(RichText::new(gf_text).size(24.0).monospace());
                    });
                    let raw_text = match self.latest_raw_kgf {
                        Some(raw) => format!("Raw: {raw:+.4} kgf"),
                        None => "Raw: ---.---- kgf".to_string(),
                    };
                    ui.label(RichText::new(raw_text).monospace().weak());
                });
            });

            ui.add_space(16.0);

            ui.vertical(|ui| {
                ui.horizontal(|ui| {
                    let is_recording = self.recording_csv.is_some();
                    if is_recording {
                        if ui.button("Stop Record CSV").clicked() {
                            self.send_worker(UiToWorker::StopContinuousCsv);
                        }
                    } else if ui
                        .add_enabled(self.connected, egui::Button::new("Start Record CSV"))
                        .clicked()
                    {
                        let path = default_continuous_csv_path(Path::new(LOGS_DIR));
                        self.send_worker(UiToWorker::StartContinuousCsv { path });
                    }

                    let export_target = self
                        .recording_csv
                        .as_ref()
                        .or(self.last_continuous_csv.as_ref())
                        .cloned();
                    if ui
                        .add_enabled(export_target.is_some(), egui::Button::new("Export PNG"))
                        .clicked()
                    {
                        if let Some(csv_path) = export_target {
                            self.export_png_and_set_status(&csv_path, "PNG");
                        }
                    }

                    if ui.button("Clear Plot").clicked() {
                        self.live_points.clear();
                        self.stream_epoch_ms = None;
                    }

                    ui.label("Window:");
                    for secs in [15.0, 30.0, 60.0] {
                        ui.selectable_value(
                            &mut self.live_window_secs,
                            secs,
                            format!("{secs:.0}s"),
                        );
                    }
                });

                if let Some(path) = &self.recording_csv {
                    ui.label(
                        RichText::new(format!(
                            "Recording: {} ({} rows flushed)",
                            path.display(),
                            self.recording_rows
                        ))
                        .color(COLOR_GREEN)
                        .monospace(),
                    );
                } else if let Some(path) = &self.last_continuous_csv {
                    ui.label(
                        RichText::new(format!(
                            "Last log: {} ({} rows)",
                            path.display(),
                            self.recording_rows
                        ))
                        .monospace()
                        .weak(),
                    );
                } else {
                    ui.label(
                        RichText::new("Not recording CSV (live preview active when connected).")
                            .weak(),
                    );
                }
            });
        });

        ui.add_space(8.0);

        // Rolling plot comparing Raw (kgf) vs Filtered (kgf)
        let latest_t = self.live_points.back().map_or(0.0, |p| p.elapsed_s);
        let min_t = (latest_t - self.live_window_secs).max(0.0);

        let raw_pts: Vec<[f64; 2]> = self
            .live_points
            .iter()
            .filter(|p| p.elapsed_s >= min_t)
            .map(|p| [p.elapsed_s, f64::from(p.raw_kgf)])
            .collect();
        let filt_pts: Vec<[f64; 2]> = self
            .live_points
            .iter()
            .filter(|p| p.elapsed_s >= min_t)
            .map(|p| [p.elapsed_s, f64::from(p.filtered_kgf)])
            .collect();

        let plot_height = ui.available_height().max(240.0);
        Plot::new("live_thrust_plot")
            .height(plot_height)
            .legend(Legend::default().position(Corner::LeftTop))
            .x_axis_label("Elapsed Time (s)")
            .y_axis_label("Thrust (kgf)")
            .include_y(0.0)
            .show(ui, |plot_ui| {
                plot_ui.hline(
                    HLine::new("", 0.0)
                        .color(Color32::from_gray(120))
                        .width(1.0),
                );
                plot_ui.line(
                    Line::new("Raw (kgf)", PlotPoints::new(raw_pts))
                        .color(COLOR_LIGHT_BLUE)
                        .width(1.5),
                );
                plot_ui.line(
                    Line::new("Filtered - Median+EMA (kgf)", PlotPoints::new(filt_pts))
                        .color(COLOR_BLUE)
                        .width(2.5),
                );
            });
    }

    fn render_step_test_tab(&mut self, ui: &mut egui::Ui) {
        // Controls & numeric inputs
        ui.horizontal_wrapped(|ui| {
            ui.label("Throttle_DShot_%:");
            ui.add(egui::TextEdit::singleline(&mut self.throttle_input).desired_width(72.0));
            ui.label("Voltage_V:");
            ui.add(egui::TextEdit::singleline(&mut self.voltage_input).desired_width(72.0));
            ui.label("Current_A:");
            ui.add(egui::TextEdit::singleline(&mut self.current_input).desired_width(72.0));

            let can_snapshot = self.connected && self.pending_op.is_none();
            if ui
                .add_enabled(
                    can_snapshot,
                    egui::Button::new("Take Snapshot (20 samples)"),
                )
                .clicked()
            {
                match self.parse_step_inputs() {
                    Ok((throttle_pct, voltage_v, current_a)) => {
                        self.pending_op = Some(PendingOp::Snapshot);
                        self.set_status(
                            ToastSeverity::Info,
                            format!(
                                "Acquiring 20-sample snapshot at Throttle={throttle_pct:.1}%, {voltage_v:.2}V, {current_a:.2}A..."
                            ),
                        );
                        self.send_worker(UiToWorker::ReadSnapshot {
                            throttle_pct,
                            voltage_v,
                            current_a,
                        });
                    }
                    Err(msg) => {
                        self.set_status(ToastSeverity::Error, msg);
                    }
                }
            }

            if ui.button("New Session").clicked() {
                self.step_writer = None;
                self.step_csv_path = None;
                self.step_rows.clear();
                self.set_status(
                    ToastSeverity::Info,
                    "Started new Step-Snapshot session (CSV will be created on first snapshot).",
                );
            }

            let export_path = self.step_csv_path.clone();
            if ui
                .add_enabled(
                    !self.step_rows.is_empty() && export_path.is_some(),
                    egui::Button::new("Export PNG"),
                )
                .clicked()
            {
                if let Some(csv_path) = export_path {
                    self.export_png_and_set_status(&csv_path, "3-panel Step PNG");
                }
            }
        });

        if let Some(path) = &self.step_csv_path {
            ui.label(
                RichText::new(format!(
                    "Session CSV: {} ({} steps flushed)",
                    path.display(),
                    self.step_rows.len()
                ))
                .monospace()
                .color(COLOR_GREEN),
            );
        } else {
            ui.label(
                RichText::new(
                    "Session CSV will be created automatically in logs/ on first snapshot.",
                )
                .weak(),
            );
        }

        ui.add_space(6.0);

        // Scrollable data table
        let table_height = (ui.available_height() * 0.34).clamp(130.0, 240.0);
        egui::Frame::group(ui.style()).show(ui, |ui| {
            egui::ScrollArea::vertical()
                .id_salt("step_table_scroll")
                .max_height(table_height)
                .show(ui, |ui| {
                    egui::Grid::new("step_snapshot_table")
                        .striped(true)
                        .num_columns(8)
                        .min_col_width(72.0)
                        .show(ui, |ui| {
                            for hdr in [
                                "Step",
                                "Throttle (%)",
                                "V",
                                "A",
                                "W",
                                "Thrust (kgf)",
                                "Thrust (gf ± StdDev)",
                                "Eff (gf/W)",
                            ] {
                                ui.label(RichText::new(hdr).strong());
                            }
                            ui.end_row();

                            for row in &self.step_rows {
                                ui.label(RichText::new(row.step_index.to_string()).monospace());
                                ui.label(
                                    RichText::new(format!("{:+.1}", row.throttle_dshot_pct))
                                        .monospace(),
                                );
                                ui.label(
                                    RichText::new(format!("{:.2}", row.voltage_v)).monospace(),
                                );
                                ui.label(
                                    RichText::new(format!("{:.2}", row.current_a)).monospace(),
                                );
                                ui.label(RichText::new(format!("{:.2}", row.power_w)).monospace());
                                ui.label(
                                    RichText::new(format!("{:+.4}", row.thrust_kgf)).monospace(),
                                );
                                ui.label(
                                    RichText::new(format!(
                                        "{:+.1} ± {:.2}",
                                        row.thrust_gf, row.thrust_stddev_gf
                                    ))
                                    .monospace(),
                                );
                                ui.label(
                                    RichText::new(format!("{:.3}", row.efficiency_gf_per_w))
                                        .monospace(),
                                );
                                ui.end_row();
                            }
                        });
                });
        });

        ui.add_space(8.0);

        // Live 3-panel egui_plot curves
        let mut by_throttle: Vec<&StepRow> = self.step_rows.iter().collect();
        by_throttle.sort_by(|a, b| a.throttle_dshot_pct.total_cmp(&b.throttle_dshot_pct));

        let thrust_pts: Vec<[f64; 2]> = by_throttle
            .iter()
            .map(|r| [r.throttle_dshot_pct, r.thrust_kgf])
            .collect();
        let power_pts: Vec<[f64; 2]> = by_throttle
            .iter()
            .map(|r| [r.throttle_dshot_pct, r.power_w])
            .collect();
        let current_pts: Vec<[f64; 2]> = by_throttle
            .iter()
            .map(|r| [r.throttle_dshot_pct, r.current_a])
            .collect();

        let mut eff_rows: Vec<&StepRow> =
            self.step_rows.iter().filter(|r| r.power_w > 0.1).collect();
        if eff_rows.is_empty() {
            eff_rows = self.step_rows.iter().collect();
        }
        eff_rows.sort_by(|a, b| a.thrust_kgf.total_cmp(&b.thrust_kgf));
        let eff_pts: Vec<[f64; 2]> = eff_rows
            .iter()
            .map(|r| [r.thrust_kgf, r.efficiency_gf_per_w])
            .collect();

        let curve_height = ui.available_height().max(210.0);
        ui.columns(3, |cols| {
            // Panel 1: Thrust vs Throttle
            cols[0].label(RichText::new("1. Thrust vs Throttle").strong());
            Plot::new("step_plot_thrust")
                .height(curve_height - 22.0)
                .legend(Legend::default().position(Corner::LeftTop))
                .x_axis_label("Throttle (%)")
                .y_axis_label("Thrust (kgf)")
                .include_y(0.0)
                .show(&mut cols[0], |plot_ui| {
                    plot_ui.hline(
                        HLine::new("", 0.0)
                            .color(Color32::from_gray(120))
                            .width(1.0),
                    );
                    for row in &by_throttle {
                        let err_kgf = row.thrust_stddev_gf.abs() / 1000.0;
                        if err_kgf > 0.0 {
                            plot_ui.line(
                                Line::new(
                                    "",
                                    PlotPoints::new(vec![
                                        [row.throttle_dshot_pct, row.thrust_kgf - err_kgf],
                                        [row.throttle_dshot_pct, row.thrust_kgf + err_kgf],
                                    ]),
                                )
                                .color(COLOR_GRAY)
                                .width(1.5),
                            );
                        }
                    }
                    plot_ui.line(
                        Line::new("Thrust (kgf)", PlotPoints::new(thrust_pts.clone()))
                            .color(COLOR_BLUE)
                            .width(2.0),
                    );
                    plot_ui.points(
                        Points::new("Thrust (kgf)", PlotPoints::new(thrust_pts))
                            .color(COLOR_BLUE)
                            .shape(MarkerShape::Circle)
                            .radius(4.0),
                    );
                });

            // Panel 2: Power & Current vs Throttle
            cols[1].label(RichText::new("2. Power & Current vs Throttle").strong());
            Plot::new("step_plot_power_current")
                .height(curve_height - 22.0)
                .legend(Legend::default().position(Corner::LeftTop))
                .x_axis_label("Throttle (%)")
                .y_axis_label("Power (W) / Current (A)")
                .include_y(0.0)
                .show(&mut cols[1], |plot_ui| {
                    plot_ui.line(
                        Line::new("Power (W)", PlotPoints::new(power_pts.clone()))
                            .color(COLOR_RED)
                            .width(2.0),
                    );
                    plot_ui.points(
                        Points::new("Power (W)", PlotPoints::new(power_pts))
                            .color(COLOR_RED)
                            .shape(MarkerShape::Circle)
                            .radius(4.0),
                    );
                    plot_ui.line(
                        Line::new("Current (A)", PlotPoints::new(current_pts.clone()))
                            .color(COLOR_ORANGE)
                            .width(2.0),
                    );
                    plot_ui.points(
                        Points::new("Current (A)", PlotPoints::new(current_pts))
                            .color(COLOR_ORANGE)
                            .shape(MarkerShape::Diamond)
                            .radius(4.0),
                    );
                });

            // Panel 3: Efficiency vs Thrust
            cols[2].label(RichText::new("3. Efficiency vs Thrust").strong());
            Plot::new("step_plot_efficiency")
                .height(curve_height - 22.0)
                .legend(Legend::default().position(Corner::RightTop))
                .x_axis_label("Thrust (kgf)")
                .y_axis_label("Efficiency (gf/W)")
                .include_y(0.0)
                .show(&mut cols[2], |plot_ui| {
                    plot_ui.line(
                        Line::new("Efficiency (gf/W)", PlotPoints::new(eff_pts.clone()))
                            .color(COLOR_GREEN)
                            .width(2.0),
                    );
                    plot_ui.points(
                        Points::new("Efficiency (gf/W)", PlotPoints::new(eff_pts))
                            .color(COLOR_GREEN)
                            .shape(MarkerShape::Circle)
                            .radius(4.0),
                    );
                });
        });
    }

    fn parse_step_inputs(&self) -> Result<(f64, f64, f64), String> {
        let throttle = parse_finite_f64(&self.throttle_input, "Throttle_DShot_%")?;
        let voltage = parse_finite_f64(&self.voltage_input, "Voltage_V")?;
        let current = parse_finite_f64(&self.current_input, "Current_A")?;

        if voltage < 0.0 {
            return Err("Voltage_V must be >= 0.0".to_string());
        }
        if current < 0.0 {
            return Err("Current_A must be >= 0.0".to_string());
        }
        Ok((throttle, voltage, current))
    }

    fn render_calibration_tab(&mut self, ui: &mut egui::Ui) {
        ui.heading("Dry Scale Calibration Wizard (Persisted to ESP32 Flash)");
        ui.label(
            "Keep Dry Calibration strictly separate from In-Water Tare. Tare only adjusts RAM zero offset without altering the persisted calibration factor.",
        );
        ui.add_space(12.0);

        // Step 1
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.label(RichText::new("Step 1 — Zero Baseline").strong().size(16.0));
            ui.label("Remove all weights / propellers from the rig so the load cell is completely unloaded.");
            ui.add_space(6.0);

            ui.horizontal(|ui| {
                let can_read_zero = self.connected && self.pending_op.is_none();
                if ui
                    .add_enabled(
                        can_read_zero,
                        egui::Button::new("Read Zero Baseline (30 samples)"),
                    )
                    .clicked()
                {
                    self.pending_op = Some(PendingOp::CalZero);
                    self.set_status(
                        ToastSeverity::Info,
                        "Reading 30-sample zero baseline ADC...",
                    );
                    self.send_worker(UiToWorker::CalReadZero);
                }

                if let Some(raw_zero) = self.cal_zero_baseline {
                    ui.label(
                        RichText::new(format!("Raw Zero Baseline: {raw_zero} counts"))
                            .monospace()
                            .strong()
                            .color(COLOR_GREEN),
                    );
                } else {
                    ui.label(RichText::new("Raw Zero Baseline: not read yet").weak());
                }
            });
        });

        ui.add_space(12.0);

        // Step 2
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.label(
                RichText::new("Step 2 — Known Weight Load & Save to Flash")
                    .strong()
                    .size(16.0),
            );
            ui.label("Place a precisely known calibration mass on the load cell, enter its mass in kg, and commit.");
            ui.add_space(6.0);

            ui.horizontal(|ui| {
                ui.label("Known Weight (kg):");
                ui.add(
                    egui::TextEdit::singleline(&mut self.cal_weight_kg_input).desired_width(110.0),
                );

                let can_commit =
                    self.connected && self.pending_op.is_none() && self.cal_zero_baseline.is_some();
                if ui
                    .add_enabled(can_commit, egui::Button::new("Commit & Save to Flash"))
                    .clicked()
                {
                    match parse_positive_f32(&self.cal_weight_kg_input, "Known Weight (kg)") {
                        Ok(known_weight_kg) => {
                            self.pending_op = Some(PendingOp::CalCommit);
                            self.set_status(
                                ToastSeverity::Info,
                                format!(
                                    "Reading 30 loaded samples for {known_weight_kg:.3} kg, saving flash & verifying..."
                                ),
                            );
                            self.send_worker(UiToWorker::CalCommitLoad { known_weight_kg });
                        }
                        Err(msg) => {
                            self.set_status(ToastSeverity::Error, msg);
                        }
                    }
                }

                let can_cancel = self.connected
                    && self.pending_op.is_none()
                    && self.cal_zero_baseline.is_some();
                if ui
                    .add_enabled(can_cancel, egui::Button::new("Cancel"))
                    .clicked()
                {
                    self.pending_op = Some(PendingOp::CalCancel);
                    self.send_worker(UiToWorker::CalCancel);
                }
            });
        });

        ui.add_space(12.0);

        if let Some(ver) = self.cal_verification {
            egui::Frame::group(ui.style()).show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.label(
                    RichText::new("Latest Saved Calibration Verification")
                        .strong()
                        .color(COLOR_GREEN),
                );
                ui.label(
                    RichText::new(format!(
                        "New cal_factor: {:.4} counts/gf | Zero raw: {} | Loaded raw: {} | Delta: {} counts",
                        ver.cal_factor_counts_per_gf,
                        ver.raw_zero_baseline,
                        ver.raw_loaded,
                        ver.raw_loaded.saturating_sub(ver.raw_zero_baseline)
                    ))
                    .monospace(),
                );
                ui.label(
                    RichText::new(format!(
                        "10-sample verification reading: {:+.4} kgf ({:+.2} gf)",
                        ver.verify_kgf, ver.verify_gf
                    ))
                    .monospace()
                    .strong(),
                );
            });
        }
    }

    fn render_status_bar(&self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            if let Some(op) = self.pending_op {
                ui.spinner();
                ui.label(RichText::new(op.label()).color(COLOR_AMBER).strong());
            } else {
                let color = match self.status_severity {
                    ToastSeverity::Info => ui.visuals().text_color(),
                    ToastSeverity::Success => COLOR_GREEN,
                    ToastSeverity::Error => COLOR_RED,
                };
                ui.label(RichText::new(&self.status_message).color(color));
            }
        });
    }
}

impl eframe::App for DaqApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.drain_worker_events();

        egui::Panel::top("top_bar").show(ui, |ui| {
            self.render_top_bar(ui);
        });

        egui::Panel::bottom("status_bar").show(ui, |ui| {
            self.render_status_bar(ui);
        });

        egui::CentralPanel::default().show(ui, |ui| {
            self.render_tabs(ui);
        });
    }
}

impl Drop for DaqApp {
    fn drop(&mut self) {
        self.worker.shutdown();
    }
}

fn draw_badge(ui: &mut egui::Ui, text: &str, color: Color32) {
    let frame = egui::Frame::NONE
        .fill(color.linear_multiply(0.20))
        .stroke(egui::Stroke::new(1.0, color))
        .corner_radius(4.0)
        .inner_margin(egui::Margin::symmetric(8, 3));
    frame.show(ui, |ui| {
        ui.label(RichText::new(text).color(color).strong().small());
    });
}

fn parse_finite_f64(raw: &str, name: &str) -> Result<f64, String> {
    let val: f64 = raw
        .trim()
        .parse()
        .map_err(|_| format!("Invalid number for {name}: '{}'", raw.trim()))?;
    if !val.is_finite() {
        return Err(format!("{name} must be a finite number"));
    }
    Ok(val)
}

fn parse_positive_f32(raw: &str, name: &str) -> Result<f32, String> {
    let val: f32 = raw
        .trim()
        .parse()
        .map_err(|_| format!("Invalid number for {name}: '{}'", raw.trim()))?;
    if !val.is_finite() || val <= 0.0 || !(val * 1000.0).is_finite() {
        return Err(format!("{name} must be finite and > 0.0"));
    }
    Ok(val)
}

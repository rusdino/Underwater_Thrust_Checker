use std::{
    path::PathBuf,
    sync::{
        mpsc::{self, Receiver, RecvTimeoutError, Sender},
        Arc,
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use daq_proto::{Command, DaqError, Response, SensorStatus};

use crate::{
    list_candidate_ports, ByteTransport, ContinuousCsvWriter, DaqClient, HostError, PortChoice,
    SerialTransport,
};

const HANDSHAKE_TIMEOUT: Duration = Duration::from_secs(4);
const SHORT_CMD_TIMEOUT: Duration = Duration::from_millis(1000);
const TARE_TIMEOUT: Duration = Duration::from_secs(6);
const SNAPSHOT_TIMEOUT: Duration = Duration::from_secs(6);
const CAL_ZERO_TIMEOUT: Duration = Duration::from_secs(7);
const CAL_COMMIT_TIMEOUT: Duration = Duration::from_secs(9);
const DISCONNECT_CMD_TIMEOUT: Duration = Duration::from_millis(300);

const IDLE_POLL_SLICE: Duration = Duration::from_millis(20);
const DISCONNECTED_RECV_WAIT: Duration = Duration::from_millis(25);
const HEALTH_POLL_SILENT_INTERVAL: Duration = Duration::from_millis(1500);
const HEALTH_POLL_ACTIVE_INTERVAL: Duration = Duration::from_secs(4);
const STREAM_SILENCE_THRESHOLD: Duration = Duration::from_millis(1200);
const MAX_DRAIN_FRAMES_PER_TICK: usize = 16;

/// Callback invoked by the worker thread whenever new events/samples are queued for the UI.
pub type RepaintCallback = Arc<dyn Fn() + Send + Sync>;

/// Snapshot of device status reported by `Command::GetInfo`.
#[derive(Debug, Clone, PartialEq)]
pub struct DeviceInfoSnapshot {
    pub cal_factor_counts_per_gf: f32,
    pub tare_offset_raw: i32,
    pub streaming: bool,
    pub sensor_status: SensorStatus,
    pub latest_raw_gf: f32,
    pub latest_filtered_gf: f32,
    pub cal_persisted: bool,
}

/// Commands sent from the egui UI thread to the background serial worker thread.
#[derive(Debug, Clone)]
pub enum UiToWorker {
    RefreshPorts,
    Connect {
        port: String,
        baud: u32,
    },
    Disconnect,
    RequestInfo,
    Tare,
    ReadSnapshot {
        throttle_pct: f64,
        voltage_v: f64,
        current_a: f64,
    },
    CalReadZero,
    CalCommitLoad {
        known_weight_kg: f32,
    },
    CalCancel,
    StartContinuousCsv {
        path: PathBuf,
    },
    StopContinuousCsv,
    Shutdown,
}

/// Asynchronous events emitted by the background serial worker thread to the UI.
#[derive(Debug, Clone)]
pub enum WorkerToUi {
    PortsRefreshed(Vec<PortChoice>),
    Connected {
        port: String,
        baud: u32,
        info: DeviceInfoSnapshot,
    },
    Disconnected {
        reason: Option<String>,
    },
    InfoUpdated(DeviceInfoSnapshot),
    StreamSample {
        time_ms: u64,
        raw_kgf: f32,
        filtered_kgf: f32,
        filtered_gf: f32,
        recording_rows: Option<u64>,
    },
    TareCompleted {
        new_offset_raw: i32,
        cal_factor_counts_per_gf: f32,
    },
    SnapshotCompleted {
        throttle_pct: f64,
        voltage_v: f64,
        current_a: f64,
        avg_kgf: f32,
        avg_gf: f32,
        std_dev_gf: f32,
    },
    CalZeroReady {
        raw_zero_baseline: i32,
    },
    CalCommitted {
        cal_factor_counts_per_gf: f32,
        raw_zero_baseline: i32,
        raw_loaded: i32,
        verify_kgf: f32,
        verify_gf: f32,
    },
    CalCancelled,
    ContinuousCsvStarted {
        path: PathBuf,
    },
    ContinuousCsvStopped {
        path: PathBuf,
        row_count: u64,
    },
    CommandFailed {
        context: String,
        error: String,
    },
}

/// Formats a firmware `DaqError` preserving the exact variant name plus diagnostic detail.
pub fn format_daq_error(err: DaqError) -> String {
    match err {
        DaqError::SensorTimeout => {
            "DaqError::SensorTimeout (HX711 DOUT ready timeout; check wiring)".to_string()
        }
        DaqError::SensorRailStuck => {
            "DaqError::SensorRailStuck (HX711 stuck at ADC rail; check bridge/DOUT)".to_string()
        }
        DaqError::InvalidWeight => {
            "DaqError::InvalidWeight (known weight must be finite and > 0 kg)".to_string()
        }
        DaqError::InsufficientAdcDelta => {
            "DaqError::InsufficientAdcDelta (loaded vs zero ADC delta < 100 counts)".to_string()
        }
        DaqError::CalibrationNotStarted => {
            "DaqError::CalibrationNotStarted (run Step 1 Read Zero Baseline first)".to_string()
        }
        DaqError::FlashStorageError => {
            "DaqError::FlashStorageError (ESP32 flash storage write failed)".to_string()
        }
        DaqError::ProtocolVersionMismatch => {
            "DaqError::ProtocolVersionMismatch (host/firmware protocol version mismatch)"
                .to_string()
        }
        DaqError::Busy => "DaqError::Busy (firmware busy executing another command)".to_string(),
    }
}

/// Formats any `HostError` cleanly for GUI toasts and CLI stderr/stdout output.
pub fn format_host_error(err: &HostError) -> String {
    match err {
        HostError::DeviceError(daq_err) => format_daq_error(*daq_err),
        other => other.to_string(),
    }
}

/// Handle held by the UI (or tests) to communicate with the dedicated serial worker thread.
pub struct WorkerHandle {
    tx: Sender<UiToWorker>,
    rx: Receiver<WorkerToUi>,
    join_handle: Option<JoinHandle<()>>,
}

impl WorkerHandle {
    /// Sends a command to the worker thread without blocking.
    pub fn send(&self, cmd: UiToWorker) -> Result<(), HostError> {
        self.tx
            .send(cmd)
            .map_err(|_| HostError::Io(std::io::Error::other("serial worker thread stopped")))
    }

    /// Drains one queued event if available without blocking.
    pub fn try_recv(&self) -> Option<WorkerToUi> {
        self.rx.try_recv().ok()
    }

    /// Waits up to `timeout` for the next worker event (primarily for deterministic tests).
    pub fn recv_timeout(&self, timeout: Duration) -> Option<WorkerToUi> {
        self.rx.recv_timeout(timeout).ok()
    }

    /// Signals the worker thread to stop streaming, close CSV/serial, and join cleanly.
    pub fn shutdown(&mut self) {
        if let Some(handle) = self.join_handle.take() {
            let _ = self.tx.send(UiToWorker::Shutdown);
            let _ = handle.join();
        }
    }
}

impl Drop for WorkerHandle {
    fn drop(&mut self) {
        self.shutdown();
    }
}

/// Spawns the production background serial worker owning `Option<DaqClient<SerialTransport>>`.
pub fn spawn_worker(repaint: RepaintCallback) -> WorkerHandle {
    spawn_worker_with_connector(SerialTransport::open, list_candidate_ports, repaint)
}

/// Spawns a background worker using a custom transport connector and port lister (for testing).
pub fn spawn_worker_with_connector<T, F>(
    connector: F,
    port_lister: fn() -> Vec<PortChoice>,
    repaint: RepaintCallback,
) -> WorkerHandle
where
    T: ByteTransport + 'static,
    F: FnMut(&str, u32) -> Result<T, HostError> + Send + 'static,
{
    let (ui_tx, worker_rx) = mpsc::channel::<UiToWorker>();
    let (worker_tx, ui_rx) = mpsc::channel::<WorkerToUi>();

    let join_handle = thread::spawn(move || {
        let mut runtime = WorkerRuntime {
            connector,
            port_lister,
            client: None,
            continuous_writer: None,
            tx: worker_tx,
            repaint,
            last_info_poll: Instant::now(),
            last_sample_at: None,
        };
        runtime.run(worker_rx);
    });

    WorkerHandle {
        tx: ui_tx,
        rx: ui_rx,
        join_handle: Some(join_handle),
    }
}

struct WorkerRuntime<T: ByteTransport, F> {
    connector: F,
    port_lister: fn() -> Vec<PortChoice>,
    client: Option<DaqClient<T>>,
    continuous_writer: Option<ContinuousCsvWriter>,
    tx: Sender<WorkerToUi>,
    repaint: RepaintCallback,
    last_info_poll: Instant,
    last_sample_at: Option<Instant>,
}

impl<T: ByteTransport, F: FnMut(&str, u32) -> Result<T, HostError>> WorkerRuntime<T, F> {
    fn emit(&self, event: WorkerToUi) {
        let _ = self.tx.send(event);
        (self.repaint)();
    }

    fn run(&mut self, rx: Receiver<UiToWorker>) {
        loop {
            if self.client.is_none() {
                match rx.recv_timeout(DISCONNECTED_RECV_WAIT) {
                    Ok(cmd) => {
                        if !self.handle_ui_command(cmd) {
                            break;
                        }
                    }
                    Err(RecvTimeoutError::Timeout) => {}
                    Err(RecvTimeoutError::Disconnected) => {
                        self.disconnect_cleanly(None, false);
                        break;
                    }
                }
                continue;
            }

            let mut should_exit = false;
            loop {
                match rx.try_recv() {
                    Ok(cmd) => {
                        if !self.handle_ui_command(cmd) {
                            should_exit = true;
                            break;
                        }
                    }
                    Err(mpsc::TryRecvError::Empty) => break,
                    Err(mpsc::TryRecvError::Disconnected) => {
                        self.disconnect_cleanly(None, true);
                        should_exit = true;
                        break;
                    }
                }
            }
            if should_exit {
                break;
            }

            if self.client.is_some() {
                self.poll_incoming_frames();
            }
            if self.client.is_some() {
                self.maybe_poll_health();
            }
        }
    }

    /// Returns `false` when the worker loop should terminate.
    fn handle_ui_command(&mut self, cmd: UiToWorker) -> bool {
        match cmd {
            UiToWorker::RefreshPorts => {
                let ports = (self.port_lister)();
                self.emit(WorkerToUi::PortsRefreshed(ports));
            }
            UiToWorker::Connect { port, baud } => {
                self.handle_connect(&port, baud);
            }
            UiToWorker::Disconnect => {
                self.disconnect_cleanly(None, true);
            }
            UiToWorker::RequestInfo => {
                self.handle_request_info();
            }
            UiToWorker::Tare => {
                self.handle_tare();
            }
            UiToWorker::ReadSnapshot {
                throttle_pct,
                voltage_v,
                current_a,
            } => {
                self.handle_read_snapshot(throttle_pct, voltage_v, current_a);
            }
            UiToWorker::CalReadZero => {
                self.handle_cal_read_zero();
            }
            UiToWorker::CalCommitLoad { known_weight_kg } => {
                self.handle_cal_commit_load(known_weight_kg);
            }
            UiToWorker::CalCancel => {
                self.handle_cal_cancel();
            }
            UiToWorker::StartContinuousCsv { path } => {
                self.handle_start_continuous_csv(path);
            }
            UiToWorker::StopContinuousCsv => {
                self.stop_continuous_writer();
            }
            UiToWorker::Shutdown => {
                self.disconnect_cleanly(None, true);
                return false;
            }
        }
        true
    }

    fn handle_connect(&mut self, port: &str, baud: u32) {
        if self.client.is_some() {
            self.disconnect_cleanly(None, true);
        }

        let transport = match (self.connector)(port, baud) {
            Ok(t) => t,
            Err(err) => {
                self.emit(WorkerToUi::CommandFailed {
                    context: format!("Connect {port}"),
                    error: format_host_error(&err),
                });
                return;
            }
        };

        let mut client = match DaqClient::connect_and_handshake(transport, HANDSHAKE_TIMEOUT) {
            Ok(c) => c,
            Err(err) => {
                self.emit(WorkerToUi::CommandFailed {
                    context: format!("Handshake {port}"),
                    error: format_host_error(&err),
                });
                return;
            }
        };

        let mut info = match Self::query_info(&mut client) {
            Ok(info) => info,
            Err(err) => {
                self.emit(WorkerToUi::CommandFailed {
                    context: "GetInfo".to_string(),
                    error: format_host_error(&err),
                });
                return;
            }
        };

        match client.send_command(Command::SetStreaming { enabled: true }, SHORT_CMD_TIMEOUT) {
            Ok(Response::StreamState { enabled }) => {
                info.streaming = enabled;
            }
            Ok(other) => {
                self.emit(WorkerToUi::CommandFailed {
                    context: "Start stream".to_string(),
                    error: format!("Unexpected firmware response: {other:?}"),
                });
                return;
            }
            Err(err) => {
                self.emit(WorkerToUi::CommandFailed {
                    context: "Start stream".to_string(),
                    error: format_host_error(&err),
                });
                return;
            }
        }

        self.client = Some(client);
        self.last_info_poll = Instant::now();
        self.last_sample_at = None;
        self.emit(WorkerToUi::Connected {
            port: port.to_string(),
            baud,
            info,
        });
    }

    fn handle_request_info(&mut self) {
        let Some(client) = self.client.as_mut() else {
            self.emit(WorkerToUi::CommandFailed {
                context: "GetInfo".to_string(),
                error: "Not connected to ESP32".to_string(),
            });
            return;
        };

        match Self::query_info(client) {
            Ok(info) => {
                self.last_info_poll = Instant::now();
                self.emit(WorkerToUi::InfoUpdated(info));
            }
            Err(err) => self.handle_command_error("GetInfo", err),
        }
    }

    fn handle_tare(&mut self) {
        let Some(client) = self.client.as_mut() else {
            self.emit(WorkerToUi::CommandFailed {
                context: "In-Water Tare".to_string(),
                error: "Not connected to ESP32".to_string(),
            });
            return;
        };

        match client.send_command(Command::Tare, TARE_TIMEOUT) {
            Ok(Response::TareOk {
                new_offset_raw,
                cal_factor_counts_per_gf,
            }) => {
                self.emit(WorkerToUi::TareCompleted {
                    new_offset_raw,
                    cal_factor_counts_per_gf,
                });
                self.refresh_info_best_effort();
            }
            Ok(other) => {
                self.emit(WorkerToUi::CommandFailed {
                    context: "In-Water Tare".to_string(),
                    error: format!("Unexpected firmware response: {other:?}"),
                });
            }
            Err(err) => self.handle_command_error("In-Water Tare", err),
        }
    }

    fn handle_read_snapshot(&mut self, throttle_pct: f64, voltage_v: f64, current_a: f64) {
        let Some(client) = self.client.as_mut() else {
            self.emit(WorkerToUi::CommandFailed {
                context: "ReadSnapshot".to_string(),
                error: "Not connected to ESP32".to_string(),
            });
            return;
        };

        match client.send_command(Command::ReadSnapshot, SNAPSHOT_TIMEOUT) {
            Ok(Response::Snapshot {
                avg_kgf,
                avg_gf,
                std_dev_gf,
            }) => {
                self.emit(WorkerToUi::SnapshotCompleted {
                    throttle_pct,
                    voltage_v,
                    current_a,
                    avg_kgf,
                    avg_gf,
                    std_dev_gf,
                });
                self.refresh_info_best_effort();
            }
            Ok(other) => {
                self.emit(WorkerToUi::CommandFailed {
                    context: "ReadSnapshot".to_string(),
                    error: format!("Unexpected firmware response: {other:?}"),
                });
            }
            Err(err) => self.handle_command_error("ReadSnapshot", err),
        }
    }

    fn handle_cal_read_zero(&mut self) {
        let Some(client) = self.client.as_mut() else {
            self.emit(WorkerToUi::CommandFailed {
                context: "Calibration Step 1".to_string(),
                error: "Not connected to ESP32".to_string(),
            });
            return;
        };

        match client.send_command(Command::CalReadZero, CAL_ZERO_TIMEOUT) {
            Ok(Response::CalZeroReady { raw_zero_baseline }) => {
                self.emit(WorkerToUi::CalZeroReady { raw_zero_baseline });
                self.refresh_info_best_effort();
            }
            Ok(other) => {
                self.emit(WorkerToUi::CommandFailed {
                    context: "Calibration Step 1".to_string(),
                    error: format!("Unexpected firmware response: {other:?}"),
                });
            }
            Err(err) => self.handle_command_error("Calibration Step 1", err),
        }
    }

    fn handle_cal_commit_load(&mut self, known_weight_kg: f32) {
        let Some(client) = self.client.as_mut() else {
            self.emit(WorkerToUi::CommandFailed {
                context: "Calibration Step 2".to_string(),
                error: "Not connected to ESP32".to_string(),
            });
            return;
        };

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
                self.emit(WorkerToUi::CalCommitted {
                    cal_factor_counts_per_gf,
                    raw_zero_baseline,
                    raw_loaded,
                    verify_kgf,
                    verify_gf,
                });
                self.refresh_info_best_effort();
            }
            Ok(other) => {
                self.emit(WorkerToUi::CommandFailed {
                    context: "Calibration Step 2".to_string(),
                    error: format!("Unexpected firmware response: {other:?}"),
                });
            }
            Err(err) => self.handle_command_error("Calibration Step 2", err),
        }
    }

    fn handle_cal_cancel(&mut self) {
        let Some(client) = self.client.as_mut() else {
            self.emit(WorkerToUi::CalCancelled);
            return;
        };

        match client.send_command(Command::CalCancel, SHORT_CMD_TIMEOUT) {
            Ok(Response::CalCancelled) => {
                self.emit(WorkerToUi::CalCancelled);
            }
            Ok(other) => {
                self.emit(WorkerToUi::CommandFailed {
                    context: "Cancel Calibration".to_string(),
                    error: format!("Unexpected firmware response: {other:?}"),
                });
            }
            Err(err) => self.handle_command_error("Cancel Calibration", err),
        }
    }

    fn handle_start_continuous_csv(&mut self, path: PathBuf) {
        if self.client.is_none() {
            self.emit(WorkerToUi::CommandFailed {
                context: "Start Continuous CSV".to_string(),
                error: "Connect to ESP32 before recording CSV".to_string(),
            });
            return;
        }

        self.stop_continuous_writer();

        match ContinuousCsvWriter::create(&path) {
            Ok(writer) => {
                self.continuous_writer = Some(writer);
                if let Some(client) = self.client.as_mut() {
                    let _ = client
                        .send_command(Command::SetStreaming { enabled: true }, SHORT_CMD_TIMEOUT);
                }
                self.emit(WorkerToUi::ContinuousCsvStarted { path });
            }
            Err(err) => {
                self.emit(WorkerToUi::CommandFailed {
                    context: "Start Continuous CSV".to_string(),
                    error: format_host_error(&err),
                });
            }
        }
    }

    fn stop_continuous_writer(&mut self) {
        if let Some(writer) = self.continuous_writer.take() {
            self.emit(WorkerToUi::ContinuousCsvStopped {
                path: writer.path().to_path_buf(),
                row_count: writer.row_count(),
            });
        }
    }

    fn disconnect_cleanly(&mut self, reason: Option<String>, try_stop_stream: bool) {
        self.stop_continuous_writer();
        if let Some(mut client) = self.client.take() {
            if try_stop_stream {
                let _ = client.send_command(
                    Command::SetStreaming { enabled: false },
                    DISCONNECT_CMD_TIMEOUT,
                );
            }
        }
        self.last_sample_at = None;
        self.emit(WorkerToUi::Disconnected { reason });
    }

    fn poll_incoming_frames(&mut self) {
        for idx in 0..MAX_DRAIN_FRAMES_PER_TICK {
            let timeout = if idx == 0 {
                IDLE_POLL_SLICE
            } else {
                Duration::ZERO
            };
            let poll_res = {
                let Some(client) = self.client.as_mut() else {
                    return;
                };
                client.poll_next_response(timeout)
            };

            match poll_res {
                Ok(None) => break,
                Ok(Some(env)) => match env.payload {
                    Response::StreamSample {
                        time_ms,
                        raw_kgf,
                        filtered_kgf,
                        filtered_gf,
                    } => {
                        self.last_sample_at = Some(Instant::now());
                        let recording_rows = if let Some(writer) = self.continuous_writer.as_mut() {
                            match writer.write_sample(
                                time_ms,
                                f64::from(raw_kgf),
                                f64::from(filtered_kgf),
                                f64::from(filtered_gf),
                            ) {
                                Ok(_) => Some(writer.row_count()),
                                Err(err) => {
                                    self.stop_continuous_writer();
                                    self.emit(WorkerToUi::CommandFailed {
                                        context: "Continuous CSV write".to_string(),
                                        error: format_host_error(&err),
                                    });
                                    None
                                }
                            }
                        } else {
                            None
                        };

                        self.emit(WorkerToUi::StreamSample {
                            time_ms,
                            raw_kgf,
                            filtered_kgf,
                            filtered_gf,
                            recording_rows,
                        });
                    }
                    Response::Error(daq_err) => {
                        self.emit(WorkerToUi::CommandFailed {
                            context: "Device".to_string(),
                            error: format_daq_error(daq_err),
                        });
                        self.refresh_info_best_effort();
                    }
                    _ => {}
                },
                Err(HostError::Codec(_)) => {
                    // Ignore transient line noise; next delimited valid frame recovers cleanly.
                }
                Err(err @ (HostError::Io(_) | HostError::Serial(_))) => {
                    let msg = format_host_error(&err);
                    self.disconnect_cleanly(Some(msg), false);
                    break;
                }
                Err(err) => {
                    self.emit(WorkerToUi::CommandFailed {
                        context: "Serial poll".to_string(),
                        error: format_host_error(&err),
                    });
                }
            }
        }
    }

    fn maybe_poll_health(&mut self) {
        let elapsed_since_poll = self.last_info_poll.elapsed();
        let stream_silent = self
            .last_sample_at
            .is_none_or(|t| t.elapsed() >= STREAM_SILENCE_THRESHOLD);
        let interval = if stream_silent {
            HEALTH_POLL_SILENT_INTERVAL
        } else {
            HEALTH_POLL_ACTIVE_INTERVAL
        };

        if elapsed_since_poll >= interval {
            self.refresh_info_best_effort();
        }
    }

    fn refresh_info_best_effort(&mut self) {
        let Some(client) = self.client.as_mut() else {
            return;
        };
        self.last_info_poll = Instant::now();
        match Self::query_info(client) {
            Ok(info) => self.emit(WorkerToUi::InfoUpdated(info)),
            Err(err @ (HostError::Io(_) | HostError::Serial(_))) => {
                let msg = format_host_error(&err);
                self.disconnect_cleanly(Some(msg), false);
            }
            Err(_) => {}
        }
    }

    fn handle_command_error(&mut self, context: &str, err: HostError) {
        let formatted = format_host_error(&err);
        match err {
            HostError::Io(_) | HostError::Serial(_) => {
                self.disconnect_cleanly(Some(formatted.clone()), false);
                self.emit(WorkerToUi::CommandFailed {
                    context: context.to_string(),
                    error: formatted,
                });
            }
            HostError::DeviceError(_) => {
                self.emit(WorkerToUi::CommandFailed {
                    context: context.to_string(),
                    error: formatted,
                });
                self.refresh_info_best_effort();
            }
            _ => {
                self.emit(WorkerToUi::CommandFailed {
                    context: context.to_string(),
                    error: formatted,
                });
            }
        }
    }

    fn query_info(client: &mut DaqClient<T>) -> Result<DeviceInfoSnapshot, HostError> {
        match client.send_command(Command::GetInfo, SHORT_CMD_TIMEOUT)? {
            Response::Info {
                cal_factor_counts_per_gf,
                tare_offset_raw,
                streaming,
                sensor_status,
                latest_raw_gf,
                latest_filtered_gf,
                cal_persisted,
            } => Ok(DeviceInfoSnapshot {
                cal_factor_counts_per_gf,
                tare_offset_raw,
                streaming,
                sensor_status,
                latest_raw_gf,
                latest_filtered_gf,
                cal_persisted,
            }),
            other => Err(HostError::Protocol(format!(
                "expected Response::Info, got {other:?}"
            ))),
        }
    }
}

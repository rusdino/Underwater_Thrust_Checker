use std::{
    collections::VecDeque,
    fs,
    io::{self, BufRead, Cursor, ErrorKind},
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
        Arc, Mutex,
    },
    time::Duration,
};

use clap::Parser;
use daq_host::{
    cli::{
        dispatch, resolve_plot_paths, run_calibrate_with_io, run_continuous_loop, Cli, Commands,
    },
    worker::{spawn_worker_with_connector, UiToWorker, WorkerToUi},
    ByteTransport, ContinuousCsvWriter, DaqClient, HostError, PortChoice,
};
use daq_proto::{
    encode_frame, Command, DaqError, Envelope, FrameDecoder, Response, SensorStatus,
    MAX_FRAME_BYTES, PROTOCOL_VERSION,
};

static TEMP_COUNTER: AtomicU64 = AtomicU64::new(0);

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(prefix: &str) -> Self {
        let id = TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "daq_host_cli_worker_test_{prefix}_{}_{}",
            std::process::id(),
            id
        ));
        fs::create_dir_all(&dir).expect("create temp dir");
        Self { path: dir }
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn encode_response_bytes(seq: u16, payload: Response) -> Vec<u8> {
    let env = Envelope {
        version: PROTOCOL_VERSION,
        seq,
        payload,
    };
    let mut buf = [0u8; MAX_FRAME_BYTES];
    let len = encode_frame(&env, &mut buf).expect("encode response");
    buf[..len].to_vec()
}

type MockResponder = Box<dyn FnMut(&Envelope<Command>) -> Vec<Vec<u8>> + Send>;

struct SharedMockTransport {
    rx_queue: VecDeque<u8>,
    tx_decoder: FrameDecoder,
    sent_commands: Arc<Mutex<Vec<Command>>>,
    on_command: MockResponder,
}

impl SharedMockTransport {
    fn new(
        sent_commands: Arc<Mutex<Vec<Command>>>,
        on_command: impl FnMut(&Envelope<Command>) -> Vec<Vec<u8>> + Send + 'static,
    ) -> Self {
        Self {
            rx_queue: VecDeque::new(),
            tx_decoder: FrameDecoder::new(),
            sent_commands,
            on_command: Box::new(on_command),
        }
    }
}

impl ByteTransport for SharedMockTransport {
    fn write_all(&mut self, buf: &[u8]) -> io::Result<()> {
        for &byte in buf {
            if let Some(decoded) = self.tx_decoder.push_byte::<Command>(byte) {
                let env = decoded.map_err(|err| {
                    io::Error::new(ErrorKind::InvalidData, format!("bad cmd frame: {err:?}"))
                })?;
                if let Ok(mut guard) = self.sent_commands.lock() {
                    guard.push(env.payload);
                }
                for chunk in (self.on_command)(&env) {
                    self.rx_queue.extend(chunk);
                }
            }
        }
        Ok(())
    }

    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if self.rx_queue.is_empty() {
            return Err(io::Error::new(ErrorKind::TimedOut, "mock rx empty"));
        }
        let count = buf.len().min(self.rx_queue.len());
        for slot in buf.iter_mut().take(count) {
            *slot = self.rx_queue.pop_front().expect("checked non-empty");
        }
        Ok(count)
    }
}

fn mock_port_lister() -> Vec<PortChoice> {
    vec![PortChoice {
        port_name: "/dev/ttyUSB0".to_string(),
        description: "CP2102 USB UART".to_string(),
        preferred: true,
    }]
}

#[test]
fn cli_parses_all_subcommands_and_default_gui() {
    let default_cli = Cli::try_parse_from(["daq-host"]).expect("default no-arg parse");
    assert!(default_cli.command.is_none());
    assert_eq!(default_cli.baud, 115_200);

    let gui_cli = Cli::try_parse_from([
        "daq-host",
        "gui",
        "--port",
        "/dev/ttyUSB0",
        "--baud",
        "921600",
    ])
    .expect("gui parse");
    assert!(matches!(
        gui_cli.command,
        Some(Commands::Gui(args)) if args.port.as_deref() == Some("/dev/ttyUSB0") && args.baud == 921_600
    ));

    let step_cli = Cli::try_parse_from(["daq-host", "step", "-p", "/dev/ttyACM0", "--no-tare"])
        .expect("step parse");
    assert!(matches!(
        step_cli.command,
        Some(Commands::Step { no_tare: true, .. })
    ));

    let cont_cli = Cli::try_parse_from(["daq-host", "continuous", "-o", "logs/custom.csv"])
        .expect("cont parse");
    assert!(matches!(
        cont_cli.command,
        Some(Commands::Continuous {
            output: Some(_),
            ..
        })
    ));

    let tare_cli = Cli::try_parse_from(["daq-host", "tare"]).expect("tare parse");
    assert!(matches!(tare_cli.command, Some(Commands::Tare(_))));

    let cal_cli =
        Cli::try_parse_from(["daq-host", "calibrate", "--weight-kg", "2.5"]).expect("cal parse");
    assert!(matches!(
        cal_cli.command,
        Some(Commands::Calibrate { weight_kg: Some(w), .. }) if (w - 2.5).abs() < 1e-6
    ));

    let info_cli = Cli::try_parse_from(["daq-host", "info"]).expect("info parse");
    assert!(matches!(info_cli.command, Some(Commands::Info(_))));

    let plot_default = Cli::try_parse_from(["daq-host", "plot"]).expect("plot default parse");
    assert!(matches!(
        plot_default.command,
        Some(Commands::Plot {
            csv_path: None,
            output_png: None
        })
    ));

    let plot_explicit = Cli::try_parse_from(["daq-host", "plot", "logs/a.csv", "-o", "out.png"])
        .expect("plot explicit parse");
    assert!(matches!(
        plot_explicit.command,
        Some(Commands::Plot {
            csv_path: Some(_),
            output_png: Some(_)
        })
    ));
}

#[test]
fn resolve_plot_paths_picks_latest_csv_or_errors_when_empty() {
    let dir = TempDir::new("plot_paths");
    let err =
        resolve_plot_paths(None, None, dir.path()).expect_err("empty directory must fail cleanly");
    assert!(matches!(err, HostError::InvalidInput(_)));

    let older = dir.path().join("continuous_20261126_100000.csv");
    let newer = dir.path().join("step_test_20261126_120000.csv");
    fs::write(&older, "a\n1\n").unwrap();
    std::thread::sleep(Duration::from_millis(20));
    fs::write(&newer, "a\n2\n").unwrap();

    let (csv, png) = resolve_plot_paths(None, None, dir.path()).expect("resolve latest");
    assert_eq!(csv, newer);
    assert_eq!(png, dir.path().join("step_test_20261126_120000.png"));

    let custom_png = dir.path().join("custom.png");
    let (csv2, png2) =
        resolve_plot_paths(Some(older.clone()), Some(custom_png.clone()), dir.path())
            .expect("resolve explicit");
    assert_eq!(csv2, older);
    assert_eq!(png2, custom_png);
}

#[test]
fn continuous_cli_loop_records_samples_and_stops_streaming_on_signal() {
    let dir = TempDir::new("cont_loop");
    let csv_path = dir.path().join("continuous_test.csv");
    let sent = Arc::new(Mutex::new(Vec::new()));
    let running = Arc::new(AtomicBool::new(true));
    let running_in_mock = Arc::clone(&running);

    let transport = SharedMockTransport::new(Arc::clone(&sent), move |env| match env.payload {
        Command::Ping => vec![encode_response_bytes(
            env.seq,
            Response::Pong { uptime_ms: 1 },
        )],
        Command::SetStreaming { enabled: true } => vec![
            encode_response_bytes(env.seq, Response::StreamState { enabled: true }),
            encode_response_bytes(
                0,
                Response::StreamSample {
                    time_ms: 100,
                    raw_kgf: 0.50,
                    filtered_kgf: 0.49,
                    filtered_gf: 490.0,
                },
            ),
            encode_response_bytes(
                0,
                Response::StreamSample {
                    time_ms: 200,
                    raw_kgf: 0.52,
                    filtered_kgf: 0.50,
                    filtered_gf: 500.0,
                },
            ),
        ],
        Command::SetStreaming { enabled: false } => vec![encode_response_bytes(
            env.seq,
            Response::StreamState { enabled: false },
        )],
        other => panic!("unexpected command: {other:?}"),
    });

    let mut client =
        DaqClient::connect_and_handshake(transport, Duration::from_millis(500)).unwrap();
    let mut writer = ContinuousCsvWriter::create(&csv_path).unwrap();

    // Stop the loop cleanly after ~150 ms (simulated Ctrl+C).
    thread_stop_after(&running_in_mock, Duration::from_millis(150));

    let mut sink = Vec::new();
    run_continuous_loop(&mut client, &mut writer, &running, &mut sink)
        .expect("continuous loop exits cleanly");

    assert_eq!(writer.row_count(), 2);
    let csv_text = fs::read_to_string(&csv_path).unwrap();
    assert_eq!(csv_text.lines().count(), 3);

    let recorded_cmds = sent.lock().unwrap();
    assert_eq!(recorded_cmds.first(), Some(&Command::Ping));
    assert!(recorded_cmds.contains(&Command::SetStreaming { enabled: true }));
    assert_eq!(
        recorded_cmds.last(),
        Some(&Command::SetStreaming { enabled: false })
    );
}

fn thread_stop_after(flag: &Arc<AtomicBool>, delay: Duration) {
    let cloned = Arc::clone(flag);
    std::thread::spawn(move || {
        std::thread::sleep(delay);
        cloned.store(false, Ordering::SeqCst);
    });
}

#[test]
fn worker_handles_connect_streaming_csv_snapshot_calibration_errors_and_shutdown() {
    let dir = TempDir::new("worker");
    let cont_csv = dir.path().join("continuous_worker.csv");

    let sent = Arc::new(Mutex::new(Vec::new()));
    let sent_for_conn = Arc::clone(&sent);
    let repaint_count = Arc::new(AtomicUsize::new(0));
    let repaint_cb = {
        let rc = Arc::clone(&repaint_count);
        Arc::new(move || {
            rc.fetch_add(1, Ordering::Relaxed);
        })
    };

    let mut worker = spawn_worker_with_connector(
        move |_port, _baud| {
            Ok(SharedMockTransport::new(
                Arc::clone(&sent_for_conn),
                |env| match env.payload {
                    Command::Ping => vec![encode_response_bytes(
                        env.seq,
                        Response::Pong { uptime_ms: 10 },
                    )],
                    Command::GetInfo => vec![encode_response_bytes(
                        env.seq,
                        Response::Info {
                            cal_factor_counts_per_gf: 210.0,
                            tare_offset_raw: -500,
                            streaming: false,
                            sensor_status: SensorStatus::Ok,
                            latest_raw_gf: 0.0,
                            latest_filtered_gf: 0.0,
                            cal_persisted: true,
                        },
                    )],
                    Command::SetStreaming { enabled: true } => vec![
                        encode_response_bytes(env.seq, Response::StreamState { enabled: true }),
                        encode_response_bytes(
                            0,
                            Response::StreamSample {
                                time_ms: 1000,
                                raw_kgf: 1.05,
                                filtered_kgf: 1.00,
                                filtered_gf: 1000.0,
                            },
                        ),
                    ],
                    Command::SetStreaming { enabled: false } => vec![encode_response_bytes(
                        env.seq,
                        Response::StreamState { enabled: false },
                    )],
                    Command::Tare => vec![encode_response_bytes(
                        env.seq,
                        Response::TareOk {
                            new_offset_raw: -510,
                            cal_factor_counts_per_gf: 210.0,
                        },
                    )],
                    Command::ReadSnapshot => vec![encode_response_bytes(
                        env.seq,
                        Response::Snapshot {
                            avg_kgf: 1.500,
                            avg_gf: 1500.0,
                            std_dev_gf: 3.2,
                        },
                    )],
                    Command::CalReadZero => vec![encode_response_bytes(
                        env.seq,
                        Response::CalZeroReady {
                            raw_zero_baseline: 1200,
                        },
                    )],
                    Command::CalCommitLoad { known_weight_kg } if known_weight_kg < 0.01 => {
                        vec![encode_response_bytes(
                            env.seq,
                            Response::Error(DaqError::InsufficientAdcDelta),
                        )]
                    }
                    Command::CalCommitLoad { .. } => vec![encode_response_bytes(
                        env.seq,
                        Response::CalCommitted {
                            cal_factor_counts_per_gf: 225.0,
                            raw_zero_baseline: 1200,
                            raw_loaded: 226_200,
                            verify_kgf: 1.001,
                            verify_gf: 1001.0,
                        },
                    )],
                    Command::CalCancel => {
                        vec![encode_response_bytes(env.seq, Response::CalCancelled)]
                    }
                },
            ))
        },
        mock_port_lister,
        repaint_cb,
    );

    worker.send(UiToWorker::RefreshPorts).unwrap();
    let ports_evt = worker
        .recv_timeout(Duration::from_secs(1))
        .expect("ports event");
    assert!(matches!(ports_evt, WorkerToUi::PortsRefreshed(p) if p.len() == 1));

    worker
        .send(UiToWorker::Connect {
            port: "/dev/ttyUSB0".to_string(),
            baud: 115_200,
        })
        .unwrap();

    // Expect Connected + initial StreamSample emitted by SetStreaming(true)
    let mut saw_connected = false;
    let mut saw_sample = false;
    for _ in 0..10 {
        if let Some(ev) = worker.recv_timeout(Duration::from_millis(250)) {
            match ev {
                WorkerToUi::Connected { info, .. } => {
                    assert!(info.cal_persisted);
                    saw_connected = true;
                }
                WorkerToUi::StreamSample { filtered_gf, .. } => {
                    assert!((filtered_gf - 1000.0).abs() < 1e-3);
                    saw_sample = true;
                }
                _ => {}
            }
            if saw_connected && saw_sample {
                break;
            }
        }
    }
    assert!(saw_connected && saw_sample);

    // Start Continuous CSV, re-trigger StreamSample via StartContinuousCsv's SetStreaming(true)
    worker
        .send(UiToWorker::StartContinuousCsv {
            path: cont_csv.clone(),
        })
        .unwrap();
    let mut saw_csv_row = false;
    for _ in 0..10 {
        if let Some(WorkerToUi::StreamSample {
            recording_rows: Some(1),
            ..
        }) = worker.recv_timeout(Duration::from_millis(250))
        {
            saw_csv_row = true;
            break;
        }
    }
    assert!(saw_csv_row);

    worker.send(UiToWorker::StopContinuousCsv).unwrap();
    let mut saw_stopped = false;
    for _ in 0..10 {
        if let Some(WorkerToUi::ContinuousCsvStopped { row_count, .. }) =
            worker.recv_timeout(Duration::from_millis(250))
        {
            assert_eq!(row_count, 1);
            saw_stopped = true;
            break;
        }
    }
    assert!(saw_stopped);
    assert_eq!(fs::read_to_string(&cont_csv).unwrap().lines().count(), 2);

    // Tare & ReadSnapshot
    worker.send(UiToWorker::Tare).unwrap();
    let mut saw_tare = false;
    for _ in 0..10 {
        if let Some(WorkerToUi::TareCompleted { new_offset_raw, .. }) =
            worker.recv_timeout(Duration::from_millis(250))
        {
            assert_eq!(new_offset_raw, -510);
            saw_tare = true;
            break;
        }
    }
    assert!(saw_tare);

    worker
        .send(UiToWorker::ReadSnapshot {
            throttle_pct: 50.0,
            voltage_v: 16.0,
            current_a: 10.0,
        })
        .unwrap();
    let mut saw_snap = false;
    for _ in 0..10 {
        if let Some(WorkerToUi::SnapshotCompleted {
            throttle_pct,
            voltage_v,
            current_a,
            avg_gf,
            ..
        }) = worker.recv_timeout(Duration::from_millis(250))
        {
            assert!((throttle_pct - 50.0).abs() < 1e-6);
            assert!((voltage_v - 16.0).abs() < 1e-6);
            assert!((current_a - 10.0).abs() < 1e-6);
            assert!((avg_gf - 1500.0).abs() < 1e-3);
            saw_snap = true;
            break;
        }
    }
    assert!(saw_snap);

    // Calibration Step 1 + DeviceError handling + Step 2 Commit
    worker.send(UiToWorker::CalReadZero).unwrap();
    let mut saw_zero = false;
    for _ in 0..10 {
        if let Some(WorkerToUi::CalZeroReady { raw_zero_baseline }) =
            worker.recv_timeout(Duration::from_millis(250))
        {
            assert_eq!(raw_zero_baseline, 1200);
            saw_zero = true;
            break;
        }
    }
    assert!(saw_zero);

    worker
        .send(UiToWorker::CalCommitLoad {
            known_weight_kg: 0.001,
        })
        .unwrap();
    let mut saw_err = false;
    for _ in 0..10 {
        if let Some(WorkerToUi::CommandFailed { error, .. }) =
            worker.recv_timeout(Duration::from_millis(250))
        {
            assert!(error.contains("InsufficientAdcDelta"));
            saw_err = true;
            break;
        }
    }
    assert!(saw_err);

    worker
        .send(UiToWorker::CalCommitLoad {
            known_weight_kg: 1.0,
        })
        .unwrap();
    let mut saw_commit = false;
    for _ in 0..10 {
        if let Some(WorkerToUi::CalCommitted {
            cal_factor_counts_per_gf,
            ..
        }) = worker.recv_timeout(Duration::from_millis(250))
        {
            assert!((cal_factor_counts_per_gf - 225.0).abs() < 1e-3);
            saw_commit = true;
            break;
        }
    }
    assert!(saw_commit);

    worker.shutdown();
    assert!(repaint_count.load(Ordering::Relaxed) > 0);
    let recorded_cmds = sent.lock().unwrap();
    assert_eq!(
        recorded_cmds.last(),
        Some(&Command::SetStreaming { enabled: false })
    );
}

struct FailOnSecondLineReader {
    lines_read: usize,
}

impl io::Read for FailOnSecondLineReader {
    fn read(&mut self, _buf: &mut [u8]) -> io::Result<usize> {
        Ok(0)
    }
}

impl BufRead for FailOnSecondLineReader {
    fn fill_buf(&mut self) -> io::Result<&[u8]> {
        Ok(&[])
    }

    fn consume(&mut self, _amt: usize) {}

    fn read_line(&mut self, buf: &mut String) -> io::Result<usize> {
        self.lines_read += 1;
        if self.lines_read == 1 {
            buf.push('\n');
            Ok(1)
        } else {
            Err(io::Error::new(
                ErrorKind::BrokenPipe,
                "simulated stdin read failure",
            ))
        }
    }
}

#[test]
fn calibrate_rejects_invalid_weight_before_serial_and_cancels_on_step2_abort() {
    // Invalid --weight-kg must fail before attempting to open the serial port.
    for bad_weight in ["0", "-1.5", "NaN"] {
        let cli = Cli::try_parse_from([
            "daq-host",
            "calibrate",
            "--port",
            "/dev/nonexistent_serial_port_xyz",
            "--weight-kg",
            bad_weight,
        ])
        .expect("clap parses calibrate flag");
        let err = dispatch(cli).expect_err("invalid --weight-kg must fail before serial open");
        assert!(
            matches!(err, HostError::InvalidInput(_)),
            "expected InvalidInput for {bad_weight}, got {err:?}"
        );
    }

    // Cancelling at Step 2 after CalReadZero must send Command::CalCancel.
    let sent_cancel = Arc::new(Mutex::new(Vec::new()));
    let transport_cancel =
        SharedMockTransport::new(Arc::clone(&sent_cancel), |env| match env.payload {
            Command::Ping => vec![encode_response_bytes(
                env.seq,
                Response::Pong { uptime_ms: 1 },
            )],
            Command::CalReadZero => vec![encode_response_bytes(
                env.seq,
                Response::CalZeroReady {
                    raw_zero_baseline: 4200,
                },
            )],
            Command::CalCancel => vec![encode_response_bytes(env.seq, Response::CalCancelled)],
            other => panic!("unexpected command: {other:?}"),
        });
    let mut client =
        DaqClient::connect_and_handshake(transport_cancel, Duration::from_millis(500)).unwrap();
    let mut input = Cursor::new(b"\nq\n".to_vec());
    let mut out = Vec::new();
    run_calibrate_with_io(&mut client, None, &mut input, &mut out)
        .expect("cancel should return Ok(())");
    assert_eq!(
        sent_cancel.lock().unwrap().as_slice(),
        &[Command::Ping, Command::CalReadZero, Command::CalCancel]
    );

    // A stdin I/O failure on Step 2 after CalReadZero must also send Command::CalCancel.
    let sent_err = Arc::new(Mutex::new(Vec::new()));
    let transport_err = SharedMockTransport::new(Arc::clone(&sent_err), |env| match env.payload {
        Command::Ping => vec![encode_response_bytes(
            env.seq,
            Response::Pong { uptime_ms: 2 },
        )],
        Command::CalReadZero => vec![encode_response_bytes(
            env.seq,
            Response::CalZeroReady {
                raw_zero_baseline: 4300,
            },
        )],
        Command::CalCancel => vec![encode_response_bytes(env.seq, Response::CalCancelled)],
        other => panic!("unexpected command: {other:?}"),
    });
    let mut client_err =
        DaqClient::connect_and_handshake(transport_err, Duration::from_millis(500)).unwrap();
    let mut failing_reader = FailOnSecondLineReader { lines_read: 0 };
    let mut out2 = Vec::new();
    let err = run_calibrate_with_io(&mut client_err, Some(2.0), &mut failing_reader, &mut out2)
        .expect_err("Step 2 read error should propagate");
    assert!(matches!(err, HostError::Io(_)));
    assert_eq!(
        sent_err.lock().unwrap().as_slice(),
        &[Command::Ping, Command::CalReadZero, Command::CalCancel]
    );
}

#[test]
fn continuous_cli_loop_sends_stop_streaming_when_csv_write_fails() {
    let dir = TempDir::new("cont_write_err");
    let csv_path = dir.path().join("continuous_err.csv");
    let sent = Arc::new(Mutex::new(Vec::new()));
    let running = Arc::new(AtomicBool::new(true));

    let transport = SharedMockTransport::new(Arc::clone(&sent), |env| match env.payload {
        Command::Ping => vec![encode_response_bytes(
            env.seq,
            Response::Pong { uptime_ms: 1 },
        )],
        Command::SetStreaming { enabled: true } => vec![
            encode_response_bytes(env.seq, Response::StreamState { enabled: true }),
            encode_response_bytes(
                0,
                Response::StreamSample {
                    time_ms: 100,
                    raw_kgf: f32::NAN,
                    filtered_kgf: 0.0,
                    filtered_gf: 0.0,
                },
            ),
        ],
        Command::SetStreaming { enabled: false } => vec![encode_response_bytes(
            env.seq,
            Response::StreamState { enabled: false },
        )],
        other => panic!("unexpected command: {other:?}"),
    });

    let mut client =
        DaqClient::connect_and_handshake(transport, Duration::from_millis(500)).unwrap();
    let mut writer = ContinuousCsvWriter::create(&csv_path).unwrap();
    let mut sink = Vec::new();

    let err = run_continuous_loop(&mut client, &mut writer, &running, &mut sink)
        .expect_err("non-finite StreamSample must fail CSV write");
    assert!(matches!(err, HostError::InvalidInput(_)));

    let recorded_cmds = sent.lock().unwrap();
    assert_eq!(
        recorded_cmds.as_slice(),
        &[
            Command::Ping,
            Command::SetStreaming { enabled: true },
            Command::SetStreaming { enabled: false },
        ]
    );
}

struct LiveFeedMockTransport {
    shared_rx: Arc<Mutex<VecDeque<u8>>>,
    tx_decoder: FrameDecoder,
    sent_commands: Arc<Mutex<Vec<Command>>>,
    on_command: MockResponder,
}

impl ByteTransport for LiveFeedMockTransport {
    fn write_all(&mut self, buf: &[u8]) -> io::Result<()> {
        for &byte in buf {
            if let Some(decoded) = self.tx_decoder.push_byte::<Command>(byte) {
                let env = decoded.map_err(|err| {
                    io::Error::new(ErrorKind::InvalidData, format!("bad cmd frame: {err:?}"))
                })?;
                if let Ok(mut guard) = self.sent_commands.lock() {
                    guard.push(env.payload);
                }
                let chunks = (self.on_command)(&env);
                if let Ok(mut rx) = self.shared_rx.lock() {
                    for chunk in chunks {
                        rx.extend(chunk);
                    }
                }
            }
        }
        Ok(())
    }

    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let mut rx = self
            .shared_rx
            .lock()
            .map_err(|_| io::Error::other("poisoned rx mutex"))?;
        if rx.is_empty() {
            return Err(io::Error::new(ErrorKind::TimedOut, "mock rx empty"));
        }
        let count = buf.len().min(rx.len());
        for slot in buf.iter_mut().take(count) {
            *slot = rx.pop_front().expect("checked non-empty");
        }
        Ok(count)
    }
}

#[test]
fn worker_does_not_interrupt_active_streaming_with_get_info() {
    let dir = TempDir::new("worker_no_active_poll");
    let cont_csv = dir.path().join("continuous_no_drop.csv");

    let sent = Arc::new(Mutex::new(Vec::new()));
    let sent_for_conn = Arc::clone(&sent);
    let shared_rx = Arc::new(Mutex::new(VecDeque::new()));
    let rx_for_conn = Arc::clone(&shared_rx);
    let repaint_cb = Arc::new(|| {});

    let mut worker = spawn_worker_with_connector(
        move |_port, _baud| {
            Ok(LiveFeedMockTransport {
                shared_rx: Arc::clone(&rx_for_conn),
                tx_decoder: FrameDecoder::new(),
                sent_commands: Arc::clone(&sent_for_conn),
                on_command: Box::new(|env| match env.payload {
                    Command::Ping => vec![encode_response_bytes(
                        env.seq,
                        Response::Pong { uptime_ms: 10 },
                    )],
                    Command::GetInfo => vec![encode_response_bytes(
                        env.seq,
                        Response::Info {
                            cal_factor_counts_per_gf: 210.0,
                            tare_offset_raw: 0,
                            streaming: true,
                            sensor_status: SensorStatus::Ok,
                            latest_raw_gf: 0.0,
                            latest_filtered_gf: 0.0,
                            cal_persisted: true,
                        },
                    )],
                    Command::SetStreaming { enabled } => vec![encode_response_bytes(
                        env.seq,
                        Response::StreamState { enabled },
                    )],
                    other => panic!("unexpected command during stream test: {other:?}"),
                }),
            })
        },
        mock_port_lister,
        repaint_cb,
    );

    worker
        .send(UiToWorker::Connect {
            port: "/dev/ttyUSB0".to_string(),
            baud: 115_200,
        })
        .unwrap();

    let mut connected = false;
    for _ in 0..10 {
        if let Some(WorkerToUi::Connected { .. }) = worker.recv_timeout(Duration::from_millis(200))
        {
            connected = true;
            break;
        }
    }
    assert!(connected);

    worker
        .send(UiToWorker::StartContinuousCsv {
            path: cont_csv.clone(),
        })
        .unwrap();
    let mut started = false;
    for _ in 0..10 {
        if let Some(WorkerToUi::ContinuousCsvStarted { .. }) =
            worker.recv_timeout(Duration::from_millis(200))
        {
            started = true;
            break;
        }
    }
    assert!(started);

    // Feed 17 samples at 100 ms intervals (~1.7 s, longer than HEALTH_POLL_SILENT_INTERVAL = 1.5 s).
    let expected_samples = 17usize;
    for i in 0..expected_samples {
        let bytes = encode_response_bytes(
            0,
            Response::StreamSample {
                time_ms: (i as u64 + 1) * 100,
                raw_kgf: 1.0 + i as f32 * 0.01,
                filtered_kgf: 1.0 + i as f32 * 0.01,
                filtered_gf: 1000.0 + i as f32 * 10.0,
            },
        );
        shared_rx.lock().unwrap().extend(bytes);
        std::thread::sleep(Duration::from_millis(100));
    }

    let mut received_samples = 0usize;
    let drain_deadline = std::time::Instant::now() + Duration::from_millis(500);
    while received_samples < expected_samples && std::time::Instant::now() < drain_deadline {
        if let Some(WorkerToUi::StreamSample { .. }) =
            worker.recv_timeout(Duration::from_millis(50))
        {
            received_samples += 1;
        }
    }
    assert_eq!(received_samples, expected_samples);

    worker.send(UiToWorker::StopContinuousCsv).unwrap();
    let mut stopped_rows = None;
    for _ in 0..10 {
        if let Some(WorkerToUi::ContinuousCsvStopped { row_count, .. }) =
            worker.recv_timeout(Duration::from_millis(200))
        {
            stopped_rows = Some(row_count);
            break;
        }
    }
    assert_eq!(stopped_rows, Some(expected_samples as u64));

    let get_info_count_during_stream = sent
        .lock()
        .unwrap()
        .iter()
        .filter(|cmd| matches!(cmd, Command::GetInfo))
        .count();
    assert_eq!(
        get_info_count_during_stream, 1,
        "only initial handshake GetInfo should run while 10 Hz samples are arriving"
    );

    // Once streaming goes silent past STREAM_SILENCE_THRESHOLD (1.2 s), health polling resumes.
    std::thread::sleep(Duration::from_millis(1400));
    let get_info_count_after_silence = sent
        .lock()
        .unwrap()
        .iter()
        .filter(|cmd| matches!(cmd, Command::GetInfo))
        .count();
    assert!(
        get_info_count_after_silence >= 2,
        "GetInfo polling should resume after stream silence"
    );

    worker.shutdown();
    assert_eq!(
        fs::read_to_string(&cont_csv).unwrap().lines().count(),
        expected_samples + 1
    );
}

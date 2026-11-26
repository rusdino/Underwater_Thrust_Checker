use std::{
    collections::VecDeque,
    fs,
    io::{self, ErrorKind},
    path::{Path, PathBuf},
    sync::atomic::{AtomicU64, Ordering},
    time::{Duration, SystemTime},
};

use daq_host::{
    compute_power_and_efficiency, default_continuous_csv_path, default_output_png_path,
    default_step_csv_path, find_latest_csv, plot_csv_to_png,
    serial_client::{build_port_choice, select_preferred_port},
    ByteTransport, ContinuousCsvWriter, ContinuousRow, DaqClient, HostError, PlotKind,
    StepCsvWriter, StepRow,
};
use daq_proto::{
    encode_frame, Command, DaqError, Envelope, FrameDecoder, Response, SensorStatus,
    MAX_FRAME_BYTES, PROTOCOL_VERSION,
};

const PNG_MAGIC: &[u8; 8] = b"\x89PNG\r\n\x1a\n";
static TEMP_COUNTER: AtomicU64 = AtomicU64::new(0);

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(prefix: &str) -> Self {
        let id = TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "daq_host_test_{prefix}_{}_{}",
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

struct MockTransport {
    rx_queue: VecDeque<u8>,
    tx_decoder: FrameDecoder,
    sent_commands: Vec<Envelope<Command>>,
    max_chunk_read: usize,
    on_command: MockResponder,
}

impl MockTransport {
    fn new(
        initial_rx: &[u8],
        max_chunk_read: usize,
        on_command: impl FnMut(&Envelope<Command>) -> Vec<Vec<u8>> + Send + 'static,
    ) -> Self {
        Self {
            rx_queue: initial_rx.iter().copied().collect(),
            tx_decoder: FrameDecoder::new(),
            sent_commands: Vec::new(),
            max_chunk_read: max_chunk_read.max(1),
            on_command: Box::new(on_command),
        }
    }
}

impl ByteTransport for MockTransport {
    fn write_all(&mut self, buf: &[u8]) -> io::Result<()> {
        for &byte in buf {
            if let Some(decoded) = self.tx_decoder.push_byte::<Command>(byte) {
                let env = decoded.map_err(|err| {
                    io::Error::new(
                        ErrorKind::InvalidData,
                        format!("bad command frame: {err:?}"),
                    )
                })?;
                self.sent_commands.push(env);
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
        let count = buf.len().min(self.max_chunk_read).min(self.rx_queue.len());
        for slot in buf.iter_mut().take(count) {
            *slot = self.rx_queue.pop_front().expect("checked non-empty");
        }
        Ok(count)
    }
}

#[test]
fn handshake_ignores_rom_boot_noise_and_syncs_pong() {
    let rom_boot_noise =
        b"ets Jun  8 2016 00:22:57\r\nrst:0x1 (POWERON_RESET)\r\nload:0x3fff0030,len:1344\r\n";

    let transport = MockTransport::new(rom_boot_noise, 7, |cmd_env| match cmd_env.payload {
        Command::Ping => vec![encode_response_bytes(
            cmd_env.seq,
            Response::Pong { uptime_ms: 42_000 },
        )],
        Command::GetInfo => vec![encode_response_bytes(
            cmd_env.seq,
            Response::Info {
                cal_factor_counts_per_gf: 210.5,
                tare_offset_raw: -1200,
                streaming: false,
                sensor_status: SensorStatus::Ok,
                latest_raw_gf: 1.5,
                latest_filtered_gf: 1.2,
                cal_persisted: true,
            },
        )],
        other => panic!("unexpected command in handshake test: {other:?}"),
    });

    let mut client = DaqClient::connect_and_handshake(transport, Duration::from_secs(1))
        .expect("handshake should discard ROM boot noise and sync on Pong");

    let info = client
        .send_command(Command::GetInfo, Duration::from_millis(500))
        .expect("GetInfo after handshake should succeed");
    assert_eq!(
        info,
        Response::Info {
            cal_factor_counts_per_gf: 210.5,
            tare_offset_raw: -1200,
            streaming: false,
            sensor_status: SensorStatus::Ok,
            latest_raw_gf: 1.5,
            latest_filtered_gf: 1.2,
            cal_persisted: true,
        }
    );
}

#[test]
fn send_command_skips_unsolicited_stream_samples_and_wraps_seq() {
    let transport = MockTransport::new(&[], 64, |cmd_env| {
        assert_ne!(cmd_env.seq, 0, "host command seq must never be 0");
        match cmd_env.payload {
            Command::ReadSnapshot => vec![
                encode_response_bytes(
                    0,
                    Response::StreamSample {
                        time_ms: 100,
                        raw_kgf: 0.5,
                        filtered_kgf: 0.49,
                        filtered_gf: 490.0,
                    },
                ),
                encode_response_bytes(
                    0,
                    Response::StreamSample {
                        time_ms: 200,
                        raw_kgf: 0.51,
                        filtered_kgf: 0.50,
                        filtered_gf: 500.0,
                    },
                ),
                encode_response_bytes(
                    cmd_env.seq,
                    Response::Snapshot {
                        avg_kgf: 1.234,
                        avg_gf: 1234.0,
                        std_dev_gf: 2.5,
                    },
                ),
                encode_response_bytes(
                    0,
                    Response::StreamSample {
                        time_ms: 300,
                        raw_kgf: 0.52,
                        filtered_kgf: 0.51,
                        filtered_gf: 510.0,
                    },
                ),
            ],
            Command::Ping => vec![encode_response_bytes(
                cmd_env.seq,
                Response::Pong { uptime_ms: 1 },
            )],
            other => panic!("unexpected command: {other:?}"),
        }
    });

    let mut client = DaqClient::connect_and_handshake(transport, Duration::from_millis(500))
        .expect("handshake should succeed");

    let snap = client
        .send_command(Command::ReadSnapshot, Duration::from_millis(500))
        .expect("ReadSnapshot should skip unsolicited StreamSamples");
    assert_eq!(
        snap,
        Response::Snapshot {
            avg_kgf: 1.234,
            avg_gf: 1234.0,
            std_dev_gf: 2.5,
        }
    );

    let polled = client
        .poll_next_response(Duration::from_millis(100))
        .expect("poll_next_response should succeed")
        .expect("buffered trailing StreamSample should be returned");
    assert_eq!(polled.seq, 0);
    assert_eq!(
        polled.payload,
        Response::StreamSample {
            time_ms: 300,
            raw_kgf: 0.52,
            filtered_kgf: 0.51,
            filtered_gf: 510.0,
        }
    );

    // Exhaust 16-bit sequence numbers across u16::MAX -> 1 wraparound and confirm 0 is skipped.
    for _ in 0..=u16::MAX {
        let resp = client
            .send_command(Command::Ping, Duration::from_millis(200))
            .expect("Ping across seq wraparound should succeed");
        assert!(matches!(resp, Response::Pong { .. }));
    }
}

#[test]
fn send_command_maps_device_error_to_host_error() {
    let transport = MockTransport::new(&[], 32, |cmd_env| match cmd_env.payload {
        Command::Ping => vec![encode_response_bytes(
            cmd_env.seq,
            Response::Pong { uptime_ms: 10 },
        )],
        Command::CalCommitLoad { .. } => vec![encode_response_bytes(
            cmd_env.seq,
            Response::Error(DaqError::InsufficientAdcDelta),
        )],
        other => panic!("unexpected command: {other:?}"),
    });

    let mut client = DaqClient::connect_and_handshake(transport, Duration::from_millis(500))
        .expect("handshake succeeds");

    let err = client
        .send_command(
            Command::CalCommitLoad {
                known_weight_kg: 1.0,
            },
            Duration::from_millis(500),
        )
        .expect_err("device error should map to HostError::DeviceError");

    assert!(matches!(
        err,
        HostError::DeviceError(DaqError::InsufficientAdcDelta)
    ));
}

#[test]
fn preferred_port_selection_prioritizes_usb_uart_keywords() {
    let ports = vec![
        build_port_choice("/dev/ttyS0".to_string(), "PCI serial port".to_string()),
        build_port_choice(
            "/dev/ttyUSB0".to_string(),
            "Silicon Labs CP2102 USB to UART Bridge".to_string(),
        ),
    ];
    assert_eq!(
        select_preferred_port(&ports).as_deref(),
        Some("/dev/ttyUSB0")
    );

    let fallback_only = vec![build_port_choice(
        "/dev/ttyS4".to_string(),
        "Legacy port".to_string(),
    )];
    assert_eq!(
        select_preferred_port(&fallback_only).as_deref(),
        Some("/dev/ttyS4")
    );

    assert_eq!(select_preferred_port(&[]), None);
}

#[test]
fn power_and_efficiency_handles_zero_power_and_reverse_thrust() {
    assert_eq!(compute_power_and_efficiency(16.0, 0.0, -500.0), (0.0, 0.0));
    let (p, e) = compute_power_and_efficiency(16.0, 10.0, -2000.0);
    assert!((p - 160.0).abs() < 1e-6);
    assert!((e - 12.5).abs() < 1e-6);

    let (low_p, low_e) = compute_power_and_efficiency(1.0, 0.0005, 50.0);
    assert!((low_p - 0.0005).abs() < 1e-9);
    assert_eq!(low_e, 0.0);
}

#[test]
fn step_and_continuous_csv_headers_match_spec_exact() {
    let dir = TempDir::new("csv_headers");
    let step_path = dir.path().join("step_test_20261126_120000.csv");
    let cont_path = dir.path().join("continuous_20261126_120000.csv");

    let mut step_writer = StepCsvWriter::create(&step_path).expect("create step csv");
    let row = StepRow {
        step_index: 1,
        timestamp_iso: "2026-11-26T12:00:01".to_string(),
        throttle_dshot_pct: -25.0,
        voltage_v: 16.0,
        current_a: 10.0,
        power_w: 160.0,
        thrust_kgf: -2.0,
        thrust_gf: -2000.0,
        thrust_stddev_gf: 4.5,
        efficiency_gf_per_w: 12.5,
    };
    step_writer.write_row(&row).expect("write step row");

    // Read while writer is still alive to verify immediate flush per row.
    let step_contents = fs::read_to_string(&step_path).expect("read step csv");
    let step_lines: Vec<&str> = step_contents.lines().collect();
    assert_eq!(step_lines.len(), 2);
    assert_eq!(
        step_lines[0],
        "Step_Index,Timestamp_ISO,Throttle_DShot_%,Voltage_V,Current_A,Power_W,Thrust_kgf,Thrust_gf,Thrust_StdDev_gf,Efficiency_gf_per_W"
    );
    assert_eq!(
        step_lines[1],
        "1,2026-11-26T12:00:01,-25.0,16.00,10.00,160.00,-2.0000,-2000.00,4.50,12.500"
    );

    let mut cont_writer = ContinuousCsvWriter::create(&cont_path).expect("create continuous csv");
    let cont_row = ContinuousRow {
        host_timestamp_iso: "2026-11-26T12:00:02.125".to_string(),
        elapsed_s: 1.25,
        esp32_time_ms: 5432,
        thrust_raw_kgf: 1.5123,
        thrust_filtered_kgf: 1.5,
        thrust_filtered_gf: 1500.0,
    };
    cont_writer
        .write_row(&cont_row)
        .expect("write continuous row");

    let cont_contents = fs::read_to_string(&cont_path).expect("read continuous csv");
    let cont_lines: Vec<&str> = cont_contents.lines().collect();
    assert_eq!(cont_lines.len(), 2);
    assert_eq!(
        cont_lines[0],
        "Host_Timestamp_ISO,Elapsed_s,ESP32_Time_ms,Thrust_Raw_kgf,Thrust_Filtered_kgf,Thrust_Filtered_gf"
    );
    assert_eq!(
        cont_lines[1],
        "2026-11-26T12:00:02.125,1.250,5432,1.5123,1.5000,1500.00"
    );
}

#[test]
fn plotter_renders_step_3panel_single_row_and_continuous_2panel_pngs() {
    let dir = TempDir::new("plotter");

    // 1. Multi-row Step-Snapshot CSV including negative thrust and a 0 W idle point.
    let step_multi_csv = dir.path().join("step_multi.csv");
    let step_multi_png = dir.path().join("step_multi.png");
    {
        let mut w = StepCsvWriter::create(&step_multi_csv).unwrap();
        let samples = [
            (-50.0, 16.2, 8.0, -0.950, -950.0, 6.0),
            (0.0, 16.4, 0.0, 0.000, 0.0, 1.2),
            (50.0, 16.0, 10.0, 1.800, 1800.0, 8.5),
            (100.0, 15.6, 22.0, 3.400, 3400.0, 14.0),
        ];
        for (i, (thr, v, a, kgf, gf, sd)) in samples.into_iter().enumerate() {
            let (p, eff) = compute_power_and_efficiency(v, a, gf);
            w.write_row(&StepRow {
                step_index: (i + 1) as u32,
                timestamp_iso: format!("2026-11-26T12:00:0{i}"),
                throttle_dshot_pct: thr,
                voltage_v: v,
                current_a: a,
                power_w: p,
                thrust_kgf: kgf,
                thrust_gf: gf,
                thrust_stddev_gf: sd,
                efficiency_gf_per_w: eff,
            })
            .unwrap();
        }
    }
    let kind = plot_csv_to_png(&step_multi_csv, &step_multi_png).expect("plot multi-row step csv");
    assert_eq!(kind, PlotKind::StepSnapshot);
    let bytes = fs::read(&step_multi_png).expect("read step_multi.png");
    assert!(bytes.len() > 1000 && bytes.starts_with(PNG_MAGIC));

    // 2. Single-row Step-Snapshot CSV (min == max on every axis -> must not panic).
    let step_single_csv = dir.path().join("step_single.csv");
    let step_single_png = dir.path().join("step_single.png");
    {
        let mut w = StepCsvWriter::create(&step_single_csv).unwrap();
        w.write_row(&StepRow {
            step_index: 1,
            timestamp_iso: "2026-11-26T12:00:00".to_string(),
            throttle_dshot_pct: 0.0,
            voltage_v: 16.0,
            current_a: 0.0,
            power_w: 0.0,
            thrust_kgf: 0.0,
            thrust_gf: 0.0,
            thrust_stddev_gf: 0.0,
            efficiency_gf_per_w: 0.0,
        })
        .unwrap();
    }
    let kind =
        plot_csv_to_png(&step_single_csv, &step_single_png).expect("plot single-row step csv");
    assert_eq!(kind, PlotKind::StepSnapshot);
    let bytes = fs::read(&step_single_png).expect("read step_single.png");
    assert!(bytes.len() > 1000 && bytes.starts_with(PNG_MAGIC));

    // 3. Continuous CSV (multi-row + single-row).
    let cont_csv = dir.path().join("continuous.csv");
    let cont_png = dir.path().join("continuous.png");
    {
        let mut w = ContinuousCsvWriter::create(&cont_csv).unwrap();
        for i in 0..5 {
            let t = i as f64 * 0.1;
            let raw = (i as f64) * 0.25 - 0.2;
            let filt = (i as f64) * 0.20 - 0.15;
            w.write_row(&ContinuousRow {
                host_timestamp_iso: format!("2026-11-26T12:00:00.{i}00"),
                elapsed_s: t,
                esp32_time_ms: 1000 + i * 100,
                thrust_raw_kgf: raw,
                thrust_filtered_kgf: filt,
                thrust_filtered_gf: filt * 1000.0,
            })
            .unwrap();
        }
    }
    let kind = plot_csv_to_png(&cont_csv, &cont_png).expect("plot continuous csv");
    assert_eq!(kind, PlotKind::Continuous);
    let bytes = fs::read(&cont_png).expect("read continuous.png");
    assert!(bytes.len() > 1000 && bytes.starts_with(PNG_MAGIC));

    let cont_single_csv = dir.path().join("continuous_single.csv");
    let cont_single_png = dir.path().join("continuous_single.png");
    {
        let mut w = ContinuousCsvWriter::create(&cont_single_csv).unwrap();
        w.write_row(&ContinuousRow {
            host_timestamp_iso: "2026-11-26T12:00:00.000".to_string(),
            elapsed_s: 0.0,
            esp32_time_ms: 1000,
            thrust_raw_kgf: 0.0,
            thrust_filtered_kgf: 0.0,
            thrust_filtered_gf: 0.0,
        })
        .unwrap();
    }
    let kind = plot_csv_to_png(&cont_single_csv, &cont_single_png)
        .expect("plot single-row continuous csv");
    assert_eq!(kind, PlotKind::Continuous);
    let bytes = fs::read(&cont_single_png).expect("read continuous_single.png");
    assert!(bytes.len() > 1000 && bytes.starts_with(PNG_MAGIC));
}

#[test]
fn find_latest_csv_selects_most_recent_csv_file() {
    let dir = TempDir::new("latest_csv");
    assert_eq!(find_latest_csv(dir.path()), None);
    assert_eq!(find_latest_csv(&dir.path().join("missing")), None);

    let older = dir.path().join("continuous_20261126_100000.csv");
    let newer = dir.path().join("step_test_20261126_120000.csv");
    let ignored_png = dir.path().join("zzz_chart.png");

    fs::write(&older, "a,b\n1,2\n").unwrap();
    std::thread::sleep(Duration::from_millis(25));
    fs::write(&newer, "a,b\n3,4\n").unwrap();
    std::thread::sleep(Duration::from_millis(25));
    fs::write(&ignored_png, "not a csv").unwrap();

    let latest = find_latest_csv(dir.path()).expect("should find newest CSV");
    assert_eq!(latest, newer);
    assert!(older.exists());
    let _ = SystemTime::now();
}

#[test]
fn plotter_rejects_empty_and_unrecognized_csv() {
    let dir = TempDir::new("invalid_csv");

    let empty_csv = dir.path().join("empty_step.csv");
    let _w = StepCsvWriter::create(&empty_csv).unwrap();
    let empty_png = dir.path().join("empty.png");
    let err = plot_csv_to_png(&empty_csv, &empty_png).expect_err("empty CSV must error");
    assert!(matches!(err, HostError::InvalidInput(_)));

    let unknown_csv = dir.path().join("unknown.csv");
    fs::write(&unknown_csv, "Foo,Bar\n1,2\n").unwrap();
    let unknown_png = dir.path().join("unknown.png");
    let err = plot_csv_to_png(&unknown_csv, &unknown_png).expect_err("unknown CSV must error");
    assert!(matches!(err, HostError::InvalidInput(_)));
}

#[test]
fn writers_record_high_level_rows_reject_non_finite_and_format_default_paths() {
    let dir = TempDir::new("writer_high_level");
    let step_path = default_step_csv_path(dir.path());
    let cont_path = default_continuous_csv_path(dir.path());

    assert!(step_path
        .file_name()
        .unwrap()
        .to_string_lossy()
        .starts_with("step_test_"));
    assert!(cont_path
        .file_name()
        .unwrap()
        .to_string_lossy()
        .starts_with("continuous_"));
    assert_eq!(
        default_output_png_path(&step_path).extension().unwrap(),
        "png"
    );

    let mut step_writer = StepCsvWriter::create(&step_path).unwrap();
    let recorded = step_writer
        .record_snapshot(40.0, 16.0, 10.0, -2.0, -2000.0, 3.25)
        .expect("record_snapshot should succeed");
    assert_eq!(recorded.step_index, 1);
    assert!((recorded.power_w - 160.0).abs() < 1e-6);
    assert!((recorded.efficiency_gf_per_w - 12.5).abs() < 1e-6);
    assert_eq!(step_writer.step_count(), 1);

    let bad = step_writer.record_snapshot(f64::NAN, 16.0, 1.0, 0.0, 0.0, 0.0);
    assert!(matches!(bad, Err(HostError::InvalidInput(_))));

    let mut cont_writer = ContinuousCsvWriter::create(&cont_path).unwrap();
    let sample = cont_writer
        .write_sample(2500, 1.1234, 1.1000, 1100.0)
        .expect("write_sample should succeed");
    assert_eq!(sample.esp32_time_ms, 2500);
    assert_eq!(cont_writer.row_count(), 1);

    let bad_cont = cont_writer.write_sample(2600, f64::INFINITY, 1.0, 1000.0);
    assert!(matches!(bad_cont, Err(HostError::InvalidInput(_))));

    let step_lines: Vec<String> = fs::read_to_string(&step_path)
        .unwrap()
        .lines()
        .map(str::to_string)
        .collect();
    assert_eq!(step_lines.len(), 2);

    let cont_lines: Vec<String> = fs::read_to_string(&cont_path)
        .unwrap()
        .lines()
        .map(str::to_string)
        .collect();
    assert_eq!(cont_lines.len(), 2);
}

struct DripNoiseTransport;

impl ByteTransport for DripNoiseTransport {
    fn write_all(&mut self, _buf: &[u8]) -> io::Result<()> {
        Ok(())
    }

    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        std::thread::sleep(Duration::from_millis(5));
        buf[0] = b'A';
        Ok(1)
    }
}

#[test]
fn poll_next_response_surfaces_codec_error_and_enforces_deadline() {
    let mut corrupted = encode_response_bytes(
        0,
        Response::StreamSample {
            time_ms: 1,
            raw_kgf: 0.1,
            filtered_kgf: 0.1,
            filtered_gf: 100.0,
        },
    );
    let body_len = corrupted.len() - 1;
    corrupted[body_len / 2] ^= 0x01;
    if corrupted[body_len / 2] == 0 {
        corrupted[body_len / 2] = 0x02;
    }

    let transport = MockTransport::new(&corrupted, 64, |_| vec![]);
    let mut client = DaqClient::new(transport);
    let err = client
        .poll_next_response(Duration::from_millis(100))
        .expect_err("corrupted frame should surface Codec error");
    assert!(matches!(err, HostError::Codec(_)));

    let mut drip_client = DaqClient::new(DripNoiseTransport);
    let start = std::time::Instant::now();
    let res = drip_client
        .poll_next_response(Duration::from_millis(25))
        .expect("deadline reached without delimiter should return Ok(None)");
    assert!(res.is_none());
    assert!(start.elapsed() < Duration::from_millis(250));
}

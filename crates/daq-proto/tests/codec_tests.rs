use daq_proto::{
    decode_frame, encode_frame, CodecError, Command, DaqError, Envelope, FrameDecoder, Response,
    SensorStatus, MAX_FRAME_BYTES, PROTOCOL_VERSION,
};

#[test]
fn roundtrip_all_commands_and_responses() {
    let commands = [
        Command::Ping,
        Command::GetInfo,
        Command::Tare,
        Command::CalReadZero,
        Command::CalCommitLoad {
            known_weight_kg: 2.5,
        },
        Command::CalCancel,
        Command::SetStreaming { enabled: true },
        Command::SetStreaming { enabled: false },
        Command::ReadSnapshot,
    ];

    for (idx, cmd) in commands.iter().enumerate() {
        let env = Envelope {
            version: PROTOCOL_VERSION,
            seq: (idx as u16) + 1,
            payload: *cmd,
        };
        let mut buf = [0u8; MAX_FRAME_BYTES];
        let len = encode_frame(&env, &mut buf).expect("command encode should succeed");
        assert!((2..=MAX_FRAME_BYTES).contains(&len));
        assert_eq!(buf[len - 1], 0x00, "frame must end with 0x00 delimiter");
        assert!(
            !buf[..len - 1].contains(&0x00),
            "COBS body must not contain 0x00"
        );

        let decoded: Envelope<Command> =
            decode_frame(&buf[..len - 1]).expect("command decode should succeed");
        assert_eq!(decoded, env);
    }

    let responses = [
        Response::Pong {
            uptime_ms: 123_456_789,
        },
        Response::Info {
            cal_factor_counts_per_gf: 215.5,
            tare_offset_raw: -42_000,
            streaming: true,
            sensor_status: SensorStatus::Ok,
            latest_raw_gf: 1024.25,
            latest_filtered_gf: 1020.5,
            cal_persisted: true,
        },
        Response::Info {
            cal_factor_counts_per_gf: 100.0,
            tare_offset_raw: 0,
            streaming: false,
            sensor_status: SensorStatus::Timeout,
            latest_raw_gf: 0.0,
            latest_filtered_gf: 0.0,
            cal_persisted: false,
        },
        Response::Info {
            cal_factor_counts_per_gf: 100.0,
            tare_offset_raw: 15,
            streaming: false,
            sensor_status: SensorStatus::RailStuck,
            latest_raw_gf: -99.5,
            latest_filtered_gf: -99.0,
            cal_persisted: true,
        },
        Response::TareOk {
            new_offset_raw: 54_321,
            cal_factor_counts_per_gf: 187.25,
        },
        Response::CalZeroReady {
            raw_zero_baseline: -12_345,
        },
        Response::CalCommitted {
            cal_factor_counts_per_gf: 199.75,
            raw_zero_baseline: -10_000,
            raw_loaded: 489_375,
            verify_kgf: 2.5,
            verify_gf: 2500.0,
        },
        Response::CalCancelled,
        Response::StreamState { enabled: true },
        Response::StreamSample {
            time_ms: 98_765,
            raw_kgf: 1.234,
            filtered_kgf: 1.200,
            filtered_gf: 1200.0,
        },
        Response::Snapshot {
            avg_kgf: 3.456,
            avg_gf: 3456.0,
            std_dev_gf: 1.25,
        },
        Response::Error(DaqError::SensorTimeout),
        Response::Error(DaqError::SensorRailStuck),
        Response::Error(DaqError::InvalidWeight),
        Response::Error(DaqError::InsufficientAdcDelta),
        Response::Error(DaqError::CalibrationNotStarted),
        Response::Error(DaqError::FlashStorageError),
        Response::Error(DaqError::ProtocolVersionMismatch),
        Response::Error(DaqError::Busy),
    ];

    for (idx, resp) in responses.iter().enumerate() {
        let env = Envelope {
            version: PROTOCOL_VERSION,
            seq: idx as u16,
            payload: *resp,
        };
        let mut buf = [0u8; MAX_FRAME_BYTES];
        let len = encode_frame(&env, &mut buf).expect("response encode should succeed");
        assert!((2..=MAX_FRAME_BYTES).contains(&len));
        assert_eq!(buf[len - 1], 0x00, "frame must end with 0x00 delimiter");
        assert!(
            !buf[..len - 1].contains(&0x00),
            "COBS body must not contain 0x00"
        );

        let decoded: Envelope<Response> =
            decode_frame(&buf[..len - 1]).expect("response decode should succeed");
        assert_eq!(decoded, env);
    }
}

#[test]
fn rejects_single_bit_flip_crc() {
    let env = Envelope {
        version: PROTOCOL_VERSION,
        seq: 42,
        payload: Response::Pong { uptime_ms: 999_999 },
    };
    let mut buf = [0u8; MAX_FRAME_BYTES];
    let len = encode_frame(&env, &mut buf).unwrap();

    // Flip 1 bit in the middle of the COBS body (avoiding 0x00, or if flipping creates 0x00,
    // test a bit flip that stays non-zero so it exercises CRC check specifically).
    let body_len = len - 1;
    let target_idx = body_len / 2;
    let original = buf[target_idx];
    let mutated = if original ^ 0x01 != 0 {
        original ^ 0x01
    } else {
        original ^ 0x02
    };
    buf[target_idx] = mutated;

    let res: Result<Envelope<Response>, CodecError> = decode_frame(&buf[..body_len]);
    assert!(
        matches!(
            res,
            Err(CodecError::CrcMismatch) | Err(CodecError::CobsFailed)
        ),
        "expected CrcMismatch (or CobsFailed if overhead byte hit), got {res:?}"
    );

    // Specifically flip a data byte inside the payload/CRC region (not a COBS overhead byte)
    // by trying indices from the end backwards until COBS succeeds and CRC catches it.
    let mut caught_crc_mismatch = false;
    for i in (1..body_len).rev() {
        let mut corrupted = [0u8; MAX_FRAME_BYTES];
        corrupted[..body_len].copy_from_slice(&buf[..body_len]);
        // restore target_idx first
        corrupted[target_idx] = original;
        let cand = corrupted[i] ^ 0x01;
        if cand == 0 {
            continue;
        }
        corrupted[i] = cand;
        if let Err(CodecError::CrcMismatch) = decode_frame::<Response>(&corrupted[..body_len]) {
            caught_crc_mismatch = true;
            break;
        }
    }
    assert!(
        caught_crc_mismatch,
        "flipping a payload/CRC bit must return Err(CodecError::CrcMismatch)"
    );
}

#[test]
fn rejects_protocol_version_mismatch() {
    let env = Envelope {
        version: 99,
        seq: 7,
        payload: Command::Ping,
    };
    let mut buf = [0u8; MAX_FRAME_BYTES];
    let len = encode_frame(&env, &mut buf).unwrap();
    let res: Result<Envelope<Command>, CodecError> = decode_frame(&buf[..len - 1]);
    assert_eq!(res, Err(CodecError::VersionMismatch(99)));
}

#[test]
fn recovers_from_rom_bootloader_ascii_noise() {
    let noise = b"ets Jun  8 2016 00:22:57\r\nrst:0x1\r\n";
    let pong_env = Envelope {
        version: PROTOCOL_VERSION,
        seq: 1,
        payload: Response::Pong { uptime_ms: 42_000 },
    };
    let mut frame = [0u8; MAX_FRAME_BYTES];
    let frame_len = encode_frame(&pong_env, &mut frame).unwrap();

    let mut decoder = FrameDecoder::new();

    // Feed un-delimited ROM bootloader ASCII noise followed by first valid Pong frame:
    // the un-delimited noise merges with the first frame and fails on its 0x00 delimiter,
    // resetting the decoder cleanly so the next Pong frame decodes as Ok(Pong).
    for &b in noise {
        assert!(decoder.push_byte::<Response>(b).is_none());
    }

    let mut saw_error_on_corrupted_first_frame = false;
    for &b in &frame[..frame_len] {
        if let Some(res) = decoder.push_byte::<Response>(b) {
            assert!(res.is_err(), "merged noise+frame should fail cleanly");
            saw_error_on_corrupted_first_frame = true;
        }
    }
    assert!(saw_error_on_corrupted_first_frame);

    let mut decoded = None;
    for &b in &frame[..frame_len] {
        if let Some(res) = decoder.push_byte::<Response>(b) {
            decoded = Some(res);
        }
    }
    assert_eq!(decoded, Some(Ok(pong_env)));
}

#[test]
fn recovers_from_oversized_non_delimited_flood() {
    let ping_env = Envelope {
        version: PROTOCOL_VERSION,
        seq: 5,
        payload: Command::Ping,
    };
    let mut frame = [0u8; MAX_FRAME_BYTES];
    let frame_len = encode_frame(&ping_env, &mut frame).unwrap();

    let mut decoder = FrameDecoder::new();

    // Feed 200 non-zero bytes (> MAX_FRAME_BYTES)
    for i in 0..200u8 {
        let byte = (i % 250) + 1; // guaranteed non-zero
        assert!(decoder.push_byte::<Command>(byte).is_none());
    }

    // Delimiter 0x00 should yield Err(CodecError::BufferTooSmall) and reset state
    assert_eq!(
        decoder.push_byte::<Command>(0x00),
        Some(Err(CodecError::BufferTooSmall))
    );

    // Next valid Ping frame should decode cleanly
    let mut decoded = None;
    for &b in &frame[..frame_len] {
        if let Some(res) = decoder.push_byte::<Command>(b) {
            decoded = Some(res);
        }
    }
    assert_eq!(decoded, Some(Ok(ping_env)));
}

use daq_dsp::{
    compute_cal_factor, compute_snapshot_stats, sign_extend_24bit, CalibrationState, SensorHealth,
    SnapshotStats, ThrustFilter, CALIBRATION_SAMPLES, DEFAULT_CAL_FACTOR, EMA_ALPHA, MEDIAN_WINDOW,
    MIN_CAL_ADC_DELTA, RAIL_FAULT_THRESHOLD, SNAPSHOT_SAMPLES, TARE_SAMPLES, VERIFY_SAMPLES,
};
use daq_proto::{DaqError, SensorStatus};

#[test]
fn exported_constants_match_spec() {
    assert_eq!(MEDIAN_WINDOW, 5);
    assert!((EMA_ALPHA - 0.35).abs() < 1e-6);
    assert!((DEFAULT_CAL_FACTOR - 100.0).abs() < 1e-6);
    assert_eq!(MIN_CAL_ADC_DELTA, 100);
    assert_eq!(CALIBRATION_SAMPLES, 30);
    assert_eq!(TARE_SAMPLES, 25);
    assert_eq!(SNAPSHOT_SAMPLES, 20);
    assert_eq!(VERIFY_SAMPLES, 10);
    assert_eq!(RAIL_FAULT_THRESHOLD, 3);
}

#[test]
fn sign_extend_24bit_boundaries() {
    assert_eq!(sign_extend_24bit(0x000000), 0);
    assert_eq!(sign_extend_24bit(0x7FFFFF), 8_388_607);
    assert_eq!(sign_extend_24bit(0x800000), -8_388_608);
    assert_eq!(sign_extend_24bit(0xFFFFFF), -1);
    assert_eq!(sign_extend_24bit(0xFF00_0001), 1);
    assert_eq!(sign_extend_24bit(0x1280_0000), -8_388_608);
}

#[test]
fn median5_rejects_single_spike_and_ema_converges() {
    let mut filter = ThrustFilter::new();

    for &sample in &[100.0, 100.0, 9999.0, 100.0, 100.0] {
        let out = filter.update(sample);
        assert!(
            (out - 100.0).abs() < 1e-4,
            "unexpected filtered output {out}"
        );
    }
    assert!((filter.latest_raw_gf() - 100.0).abs() < 1e-4);
    assert!((filter.latest_filtered_gf() - 100.0).abs() < 1e-4);

    // Step input to 200.0 while 9999.0 is at index 2 of the ring buffer:
    // 1st 200.0: window [200, 100, 9999, 100, 100] -> median 100.0 -> EMA = 100.0
    assert!((filter.update(200.0) - 100.0).abs() < 1e-4);
    // 2nd 200.0: window [200, 200, 9999, 100, 100] -> median 200.0 -> EMA = 0.35*200 + 0.65*100 = 135.0
    let ema1 = filter.update(200.0);
    assert!((ema1 - 135.0).abs() < 1e-4, "expected 135.0, got {ema1}");
    // 3rd 200.0: window [200, 200, 200, 100, 100] -> median 200.0 -> EMA = 0.35*200 + 0.65*135 = 157.75
    let ema2 = filter.update(200.0);
    assert!((ema2 - 157.75).abs() < 1e-4, "expected 157.75, got {ema2}");

    // Verify reset() clears history so pre-reset values do not bleed through
    filter.reset();
    assert!((filter.latest_raw_gf() - 0.0).abs() < 1e-6);
    assert!((filter.latest_filtered_gf() - 0.0).abs() < 1e-6);
    let post_reset = filter.update(10.0);
    assert!(
        (post_reset - 10.0).abs() < 1e-4,
        "bleed through after reset: {post_reset}"
    );
}

#[test]
fn calibration_rejects_invalid_inputs_and_computes_valid_factor() {
    assert_eq!(
        compute_cal_factor(0, 250_000, f32::NAN),
        Err(DaqError::InvalidWeight)
    );
    assert_eq!(
        compute_cal_factor(0, 250_000, f32::INFINITY),
        Err(DaqError::InvalidWeight)
    );
    assert_eq!(
        compute_cal_factor(0, 250_000, 0.0),
        Err(DaqError::InvalidWeight)
    );
    assert_eq!(
        compute_cal_factor(0, 250_000, -1.5),
        Err(DaqError::InvalidWeight)
    );
    assert_eq!(
        compute_cal_factor(1000, 1050, 1.0),
        Err(DaqError::InsufficientAdcDelta)
    );
    assert_eq!(
        compute_cal_factor(1000, 950, 1.0),
        Err(DaqError::InsufficientAdcDelta)
    );

    let cal = compute_cal_factor(10_000, 260_000, 2.5).expect("valid cal");
    assert!((cal - 100.0).abs() < 1e-4, "expected 100.0, got {cal}");

    // Negative delta (reverse-mounted load cell) should also be supported
    let neg_cal = compute_cal_factor(260_000, 10_000, 2.5).expect("valid reverse cal");
    assert!(
        (neg_cal - (-100.0)).abs() < 1e-4,
        "expected -100.0, got {neg_cal}"
    );
}

#[test]
fn calibration_state_guards_invalid_initial_factor_and_lifecycle() {
    let invalid = CalibrationState::new(f32::NAN, true);
    assert!((invalid.cal_factor() - DEFAULT_CAL_FACTOR).abs() < 1e-6);
    assert!(!invalid.is_persisted());

    let tiny = CalibrationState::new(1e-7, true);
    assert!((tiny.cal_factor() - DEFAULT_CAL_FACTOR).abs() < 1e-6);
    assert!(!tiny.is_persisted());

    let mut state = CalibrationState::new(100.0, false);
    assert_eq!(
        state.commit_calibration(200_000, 1.0),
        Err(DaqError::CalibrationNotStarted)
    );

    state.begin_calibration(1_000);
    assert_eq!(state.pending_zero_baseline(), Some(1_000));
    state.cancel_calibration();
    assert_eq!(state.pending_zero_baseline(), None);
    assert_eq!(
        state.commit_calibration(200_000, 1.0),
        Err(DaqError::CalibrationNotStarted)
    );

    state.begin_calibration(1_000);
    let committed = state.commit_calibration(201_000, 2.0).expect("commit cal");
    assert!((committed - 100.0).abs() < 1e-4);
    assert!((state.cal_factor() - 100.0).abs() < 1e-4);
    assert_eq!(state.tare_offset_raw(), 1_000);
    assert_eq!(state.pending_zero_baseline(), None);
    assert!(state.is_persisted());
    assert!((state.raw_to_gf(201_000) - 2000.0).abs() < 1e-3);
}

#[test]
fn tare_updates_offset_only_without_mutating_cal_factor() {
    let mut state = CalibrationState::new(215.5, true);
    state.apply_tare(12_345);
    assert_eq!(state.tare_offset_raw(), 12_345);
    assert!((state.cal_factor() - 215.5).abs() < 1e-6);
    assert!(state.is_persisted());
    assert!((state.raw_to_gf(12_345) - 0.0).abs() < 1e-6);
    assert!((state.raw_to_gf(12_345 + 2155) - 10.0).abs() < 1e-3);
}

#[test]
fn snapshot_stats_mean_and_population_stddev() {
    // 10 samples of 90.0 and 10 samples of 110.0 -> mean = 100.0 gf, 0.1 kgf, pop stddev = 10.0 gf
    let mut samples = [0.0f32; SNAPSHOT_SAMPLES];
    for (i, slot) in samples.iter_mut().enumerate() {
        *slot = if i % 2 == 0 { 90.0 } else { 110.0 };
    }

    let stats: SnapshotStats = compute_snapshot_stats(&samples);
    assert!((stats.avg_gf - 100.0).abs() < 1e-4);
    assert!((stats.avg_kgf - 0.1).abs() < 1e-4);
    assert!((stats.std_dev_gf - 10.0).abs() < 1e-4);
}

#[test]
fn sensor_health_trips_rail_stuck_on_3_consecutive_and_recovers() {
    let mut health = SensorHealth::new();
    assert_eq!(health.status(), SensorStatus::Ok);

    assert_eq!(health.record_raw(0x7FFFFF), SensorStatus::Ok);
    assert_eq!(health.record_raw(0x7FFFFF), SensorStatus::Ok);
    assert_eq!(health.record_raw(0x7FFFFF), SensorStatus::RailStuck);
    assert_eq!(health.status(), SensorStatus::RailStuck);

    // Valid reading clears fault
    assert_eq!(health.record_raw(1000), SensorStatus::Ok);
    assert_eq!(health.status(), SensorStatus::Ok);

    // Negative rail also trips on 3 consecutive readings
    assert_eq!(health.record_raw(-0x800000), SensorStatus::Ok);
    assert_eq!(health.record_raw(-0x800000), SensorStatus::Ok);
    assert_eq!(health.record_raw(-0x800000), SensorStatus::RailStuck);

    // Timeout sets Timeout and clears consecutive rail counter
    assert_eq!(health.record_timeout(), SensorStatus::Timeout);
    assert_eq!(health.status(), SensorStatus::Timeout);
    assert_eq!(health.record_raw(0x7FFFFF), SensorStatus::Ok);
}

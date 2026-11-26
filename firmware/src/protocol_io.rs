use core::{
    future::{poll_fn, Future},
    pin::pin,
    sync::atomic::{AtomicBool, AtomicU32, Ordering},
    task::Poll,
};

use daq_proto::{
    encode_frame, CodecError, Command, DaqError, Envelope, FrameDecoder, Response, MAX_FRAME_BYTES,
    PROTOCOL_VERSION,
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, watch::Watch};
use embassy_time::{with_timeout, Duration, Ticker, Timer};
use esp_hal::{
    uart::{UartRx, UartTx},
    Async,
};

/// Interval in milliseconds between unsolicited `StreamSample` frames when streaming is active.
pub const STREAM_INTERVAL_MS: u64 = 100;

const RX_HEARTBEAT_TIMEOUT_MS: u64 = 250;
const RX_ERROR_BACKOFF_MS: u64 = 10;
const CMD_CHAN_CAPACITY: usize = 8;
const RESP_CHAN_CAPACITY: usize = 16;

/// Latest processed thrust reading shared between `hx711_task` and `uart_tx_task`.
#[derive(Debug, Clone, Copy)]
pub struct StreamSnapshot {
    pub time_ms: u64,
    pub raw_kgf: f32,
    pub filtered_kgf: f32,
    pub filtered_gf: f32,
}

/// Queue of validated incoming host commands routed from `uart_rx_task` to `hx711_task`.
pub static CMD_CHAN: Channel<CriticalSectionRawMutex, Envelope<Command>, CMD_CHAN_CAPACITY> =
    Channel::new();

/// Queue of outgoing command responses routed to `uart_tx_task`.
pub static RESP_CHAN: Channel<CriticalSectionRawMutex, Envelope<Response>, RESP_CHAN_CAPACITY> =
    Channel::new();

/// Latest calibrated & filtered thrust snapshot for 10 Hz streaming.
pub static LATEST_SAMPLE: Watch<CriticalSectionRawMutex, StreamSnapshot, 2> = Watch::new();

/// Enables or disables periodic `StreamSample` emission in `uart_tx_task`.
pub static STREAMING_ACTIVE: AtomicBool = AtomicBool::new(false);

/// Pauses `StreamSample` emission while `hx711_task` owns the HX711 for multi-sample commands.
pub static SENSOR_BUSY: AtomicBool = AtomicBool::new(false);

/// Liveness counter incremented by `hx711_task` and checked by the MWDT supervisor.
pub static HEARTBEAT_HX711: AtomicU32 = AtomicU32::new(0);

/// Liveness counter incremented by `uart_rx_task` (both on traffic and idle timeouts).
pub static HEARTBEAT_UART_RX: AtomicU32 = AtomicU32::new(0);

/// Outcome of racing two futures with `select2`.
pub enum Either<A, B> {
    First(A),
    Second(B),
}

/// Biased two-way future select (`fut_a` is polled first on every wake).
pub async fn select2<A, B, FA, FB>(fut_a: FA, fut_b: FB) -> Either<A, B>
where
    FA: Future<Output = A>,
    FB: Future<Output = B>,
{
    let mut fut_a = pin!(fut_a);
    let mut fut_b = pin!(fut_b);

    poll_fn(|cx| {
        if let Poll::Ready(a) = fut_a.as_mut().poll(cx) {
            return Poll::Ready(Either::First(a));
        }
        if let Poll::Ready(b) = fut_b.as_mut().poll(cx) {
            return Poll::Ready(Either::Second(b));
        }
        Poll::Pending
    })
    .await
}

/// Reads UART0 RX bytes asynchronously into `FrameDecoder` and dispatches valid commands.
///
/// Bumps `HEARTBEAT_UART_RX` periodically even when idle so the MWDT supervisor distinguishes
/// quiet serial links from a wedged RX task. Malformed CRC/COBS/ROM-boot bytes are dropped
/// silently; protocol version mismatches reply immediately with `DaqError::ProtocolVersionMismatch`.
#[embassy_executor::task]
pub async fn uart_rx_task(mut uart_rx: UartRx<'static, Async>) {
    let mut decoder = FrameDecoder::new();
    let mut rx_buf = [0u8; 64];

    loop {
        match with_timeout(
            Duration::from_millis(RX_HEARTBEAT_TIMEOUT_MS),
            uart_rx.read_async(&mut rx_buf),
        )
        .await
        {
            Ok(Ok(n)) => {
                HEARTBEAT_UART_RX.fetch_add(1, Ordering::Relaxed);
                for &byte in &rx_buf[..n] {
                    match decoder.push_byte::<Command>(byte) {
                        Some(Ok(env)) => {
                            if CMD_CHAN.try_send(env).is_err() {
                                let _ = RESP_CHAN.try_send(Envelope {
                                    version: PROTOCOL_VERSION,
                                    seq: env.seq,
                                    payload: Response::Error(DaqError::Busy),
                                });
                            }
                        }
                        Some(Err(CodecError::VersionMismatch(_))) => {
                            let _ = RESP_CHAN.try_send(Envelope {
                                version: PROTOCOL_VERSION,
                                seq: 0,
                                payload: Response::Error(DaqError::ProtocolVersionMismatch),
                            });
                        }
                        Some(Err(_)) | None => {}
                    }
                }
            }
            Ok(Err(_)) => {
                HEARTBEAT_UART_RX.fetch_add(1, Ordering::Relaxed);
                let _ = uart_rx.check_for_errors();
                decoder = FrameDecoder::new();
                // Back off briefly if the RX line has a persistent break/framing fault.
                Timer::after(Duration::from_millis(RX_ERROR_BACKOFF_MS)).await;
            }
            Err(_) => {
                HEARTBEAT_UART_RX.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

/// Encodes and transmits command responses and 10 Hz `StreamSample` frames over UART0 TX.
#[embassy_executor::task]
pub async fn uart_tx_task(mut uart_tx: UartTx<'static, Async>) {
    let mut ticker = Ticker::every(Duration::from_millis(STREAM_INTERVAL_MS));
    let mut tx_buf = [0u8; MAX_FRAME_BYTES];

    loop {
        match select2(RESP_CHAN.receive(), ticker.next()).await {
            Either::First(resp) => {
                write_frame_async(&mut uart_tx, &resp, &mut tx_buf).await;
            }
            Either::Second(()) => {
                if STREAMING_ACTIVE.load(Ordering::Relaxed) && !SENSOR_BUSY.load(Ordering::Acquire)
                {
                    if let Some(sample) = LATEST_SAMPLE.try_get() {
                        let env = Envelope {
                            version: PROTOCOL_VERSION,
                            seq: 0,
                            payload: Response::StreamSample {
                                time_ms: sample.time_ms,
                                raw_kgf: sample.raw_kgf,
                                filtered_kgf: sample.filtered_kgf,
                                filtered_gf: sample.filtered_gf,
                            },
                        };
                        write_frame_async(&mut uart_tx, &env, &mut tx_buf).await;
                    }
                }
            }
        }
    }
}

async fn write_frame_async(
    uart_tx: &mut UartTx<'static, Async>,
    env: &Envelope<Response>,
    tx_buf: &mut [u8; MAX_FRAME_BYTES],
) {
    let Ok(len) = encode_frame(env, tx_buf) else {
        return;
    };

    let mut offset = 0;
    while offset < len {
        match uart_tx.write_async(&tx_buf[offset..len]).await {
            Ok(0) | Err(_) => break,
            Ok(n) => offset += n,
        }
    }
}

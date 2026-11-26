use std::{
    io::{self, ErrorKind},
    time::{Duration, Instant},
};

use daq_proto::{
    encode_frame, CodecError, Command, DaqError, Envelope, FrameDecoder, Response, MAX_FRAME_BYTES,
    PROTOCOL_VERSION,
};
use serialport::{SerialPort, SerialPortType};

use crate::HostError;

/// Default UART baud rate shared with the ESP32 firmware (`115200 8N1`).
pub const DEFAULT_BAUD: u32 = 115_200;

const SERIAL_READ_TIMEOUT_MS: u64 = 25;
const RX_STAGING_BUF_BYTES: usize = 256;
const PREFERRED_PORT_KEYWORDS: [&str; 6] = ["USB", "UART", "CP210", "CH340", "FTDI", "ACM"];

/// Abstract byte-stream transport implemented by both `SerialTransport` and test mocks.
pub trait ByteTransport: Send {
    fn write_all(&mut self, buf: &[u8]) -> std::io::Result<()>;
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize>;
}

/// Candidate serial port metadata returned by `list_candidate_ports`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PortChoice {
    pub port_name: String,
    pub description: String,
    pub preferred: bool,
}

/// Returns `true` if `text` contains any preferred USB-UART bridge identifier.
pub fn is_preferred_port_text(text: &str) -> bool {
    let upper = text.to_ascii_uppercase();
    PREFERRED_PORT_KEYWORDS
        .iter()
        .any(|keyword| upper.contains(keyword))
}

/// Constructs a `PortChoice` and evaluates whether it matches preferred USB/UART keywords.
pub fn build_port_choice(port_name: String, description: String) -> PortChoice {
    let preferred = is_preferred_port_text(&port_name) || is_preferred_port_text(&description);
    PortChoice {
        port_name,
        description,
        preferred,
    }
}

/// Picks the first preferred USB/UART port, falling back to the first available port.
pub fn select_preferred_port(ports: &[PortChoice]) -> Option<String> {
    ports
        .iter()
        .find(|port| port.preferred)
        .or_else(|| ports.first())
        .map(|port| port.port_name.clone())
}

/// Enumerates detected host serial ports, sorting preferred USB/UART bridges first.
pub fn list_candidate_ports() -> Vec<PortChoice> {
    let Ok(ports) = serialport::available_ports() else {
        return Vec::new();
    };

    let mut choices: Vec<PortChoice> = ports
        .into_iter()
        .map(|info| {
            let description = match info.port_type {
                SerialPortType::UsbPort(usb) => {
                    let mut parts = Vec::new();
                    if let Some(mfg) = usb.manufacturer {
                        parts.push(mfg);
                    }
                    if let Some(prod) = usb.product {
                        parts.push(prod);
                    }
                    if parts.is_empty() {
                        format!("USB ({:04X}:{:04X})", usb.vid, usb.pid)
                    } else {
                        format!("{} ({:04X}:{:04X})", parts.join(" "), usb.vid, usb.pid)
                    }
                }
                SerialPortType::BluetoothPort => "Bluetooth serial".to_string(),
                SerialPortType::PciPort => "PCI serial".to_string(),
                SerialPortType::Unknown => "Serial port".to_string(),
            };
            build_port_choice(info.port_name, description)
        })
        .collect();

    choices.sort_by_key(|choice| !choice.preferred);
    choices
}

/// Automatically detects the best candidate serial port on the host.
pub fn auto_detect_port() -> Option<String> {
    let ports = list_candidate_ports();
    select_preferred_port(&ports)
}

/// OS serial-port transport backed by `serialport`.
pub struct SerialTransport {
    port: Box<dyn SerialPort>,
}

impl SerialTransport {
    /// Opens `port_name` at `baud_rate` (`8N1`) with a short read timeout for responsive polling.
    pub fn open(port_name: &str, baud_rate: u32) -> Result<Self, HostError> {
        let port = serialport::new(port_name, baud_rate)
            .timeout(Duration::from_millis(SERIAL_READ_TIMEOUT_MS))
            .open()?;
        Ok(Self { port })
    }

    /// Returns the OS port path if available.
    pub fn port_name(&self) -> Option<String> {
        self.port.name()
    }
}

impl ByteTransport for SerialTransport {
    fn write_all(&mut self, buf: &[u8]) -> io::Result<()> {
        self.port.write_all(buf)
    }

    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.port.read(buf)
    }
}

/// Framed binary COBS + CRC-32 client communicating with the ESP32 DAQ firmware.
pub struct DaqClient<T: ByteTransport> {
    transport: T,
    decoder: FrameDecoder,
    rx_buf: [u8; RX_STAGING_BUF_BYTES],
    rx_pos: usize,
    rx_len: usize,
    next_seq: u16,
}

impl<T: ByteTransport> DaqClient<T> {
    /// Wraps an already-synchronized transport with a fresh frame decoder (`seq` starting at 1).
    pub fn new(transport: T) -> Self {
        Self {
            transport,
            decoder: FrameDecoder::new(),
            rx_buf: [0u8; RX_STAGING_BUF_BYTES],
            rx_pos: 0,
            rx_len: 0,
            next_seq: 1,
        }
    }

    /// Sends `Ping` retries across `timeout`, discarding ROM boot garbage until `Pong` syncs.
    pub fn connect_and_handshake(transport: T, timeout: Duration) -> Result<Self, HostError> {
        let mut client = Self::new(transport);
        let deadline = Instant::now() + timeout;
        let retry_interval =
            (timeout / 6).clamp(Duration::from_millis(25), Duration::from_millis(400));

        let first_seq = client.allocate_seq();
        client.write_command_with_seq(first_seq, Command::Ping)?;
        let mut sent_seqs = vec![first_seq];
        let mut next_retry = Instant::now() + retry_interval;

        loop {
            let now = Instant::now();
            if now >= next_retry && now < deadline {
                let seq = client.allocate_seq();
                client.write_command_with_seq(seq, Command::Ping)?;
                sent_seqs.push(seq);
                next_retry = now + retry_interval;
            }

            let Some(remaining) = deadline.checked_duration_since(Instant::now()) else {
                break;
            };
            let poll_slice = match next_retry.checked_duration_since(Instant::now()) {
                Some(until_retry) => remaining.min(until_retry),
                None => Duration::ZERO,
            };

            match client.read_next_decoded(poll_slice)? {
                Some(Ok(env)) if sent_seqs.contains(&env.seq) => match env.payload {
                    Response::Pong { .. } => return Ok(client),
                    Response::Error(DaqError::Busy) => {}
                    Response::Error(err) => return Err(HostError::DeviceError(err)),
                    _ => {}
                },
                Some(Ok(_)) | Some(Err(_)) | None => {}
            }
        }

        Err(HostError::Timeout(
            "timed out waiting for ESP32 Pong handshake".to_string(),
        ))
    }

    /// Sends `cmd` with a monotonically increasing non-zero `seq` and awaits its matching reply.
    ///
    /// Unsolicited `StreamSample` frames (`seq == 0`) and stale/corrupted frames are skipped.
    /// Returns `Err(HostError::DeviceError(err))` if the firmware replies with `Response::Error(err)`.
    pub fn send_command(&mut self, cmd: Command, timeout: Duration) -> Result<Response, HostError> {
        let seq = self.allocate_seq();
        self.write_command_with_seq(seq, cmd)?;
        let deadline = Instant::now() + timeout;

        loop {
            let Some(remaining) = deadline.checked_duration_since(Instant::now()) else {
                return Err(HostError::Timeout(format!(
                    "timed out waiting for response to {cmd:?}"
                )));
            };

            match self.read_next_decoded(remaining)? {
                None => {
                    return Err(HostError::Timeout(format!(
                        "timed out waiting for response to {cmd:?}"
                    )));
                }
                Some(Err(_)) => continue,
                Some(Ok(env)) => {
                    if env.seq == 0
                        && matches!(
                            env.payload,
                            Response::Error(DaqError::ProtocolVersionMismatch)
                        )
                    {
                        return Err(HostError::DeviceError(DaqError::ProtocolVersionMismatch));
                    }
                    if env.seq != seq {
                        continue;
                    }
                    return match env.payload {
                        Response::Error(err) => Err(HostError::DeviceError(err)),
                        other => Ok(other),
                    };
                }
            }
        }
    }

    /// Polls for the next decoded `Envelope<Response>` (including `StreamSample`) up to `timeout`.
    pub fn poll_next_response(
        &mut self,
        timeout: Duration,
    ) -> Result<Option<Envelope<Response>>, HostError> {
        match self.read_next_decoded(timeout)? {
            None => Ok(None),
            Some(Ok(env)) => Ok(Some(env)),
            Some(Err(err)) => Err(HostError::Codec(err)),
        }
    }

    /// Returns a shared reference to the underlying transport.
    pub fn transport(&self) -> &T {
        &self.transport
    }

    /// Returns a mutable reference to the underlying transport.
    pub fn transport_mut(&mut self) -> &mut T {
        &mut self.transport
    }

    /// Consumes the client and returns the underlying transport.
    pub fn into_inner(self) -> T {
        self.transport
    }

    fn allocate_seq(&mut self) -> u16 {
        let seq = self.next_seq;
        self.next_seq = if self.next_seq == u16::MAX {
            1
        } else {
            self.next_seq + 1
        };
        seq
    }

    fn write_command_with_seq(&mut self, seq: u16, cmd: Command) -> Result<(), HostError> {
        let env = Envelope {
            version: PROTOCOL_VERSION,
            seq,
            payload: cmd,
        };
        let mut frame = [0u8; MAX_FRAME_BYTES];
        let len = encode_frame(&env, &mut frame)?;
        self.transport.write_all(&frame[..len])?;
        Ok(())
    }

    fn read_next_decoded(
        &mut self,
        timeout: Duration,
    ) -> Result<Option<Result<Envelope<Response>, CodecError>>, HostError> {
        let deadline = Instant::now() + timeout;
        let mut attempted_read = false;

        loop {
            while self.rx_pos < self.rx_len {
                let byte = self.rx_buf[self.rx_pos];
                self.rx_pos += 1;
                if let Some(frame_res) = self.decoder.push_byte::<Response>(byte) {
                    return Ok(Some(frame_res));
                }
            }

            self.rx_pos = 0;
            self.rx_len = 0;

            if attempted_read && Instant::now() >= deadline {
                return Ok(None);
            }
            attempted_read = true;

            match self.transport.read(&mut self.rx_buf) {
                Ok(0) => {
                    return Err(HostError::Io(io::Error::new(
                        ErrorKind::UnexpectedEof,
                        "serial transport closed (EOF)",
                    )));
                }
                Ok(n) => {
                    self.rx_pos = 0;
                    self.rx_len = n;
                }
                Err(err)
                    if matches!(
                        err.kind(),
                        ErrorKind::TimedOut | ErrorKind::WouldBlock | ErrorKind::Interrupted
                    ) =>
                {
                    let Some(rem) = deadline.checked_duration_since(Instant::now()) else {
                        return Ok(None);
                    };
                    if rem.is_zero() {
                        return Ok(None);
                    }
                    // Yield briefly so in-memory mocks or non-blocking descriptors do not spin at 100% CPU.
                    std::thread::sleep(rem.min(Duration::from_millis(1)));
                }
                Err(err) => return Err(HostError::Io(err)),
            }
        }
    }
}

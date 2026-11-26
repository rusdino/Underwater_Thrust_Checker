pub mod cli;
pub mod gui;
pub mod logger;
pub mod plotter;
pub mod serial_client;
pub mod worker;

use std::fmt;

use daq_proto::{CodecError, DaqError};

pub use logger::{
    compute_power_and_efficiency, default_continuous_csv_path, default_step_csv_path,
    ContinuousCsvWriter, ContinuousRow, StepCsvWriter, StepRow, CONTINUOUS_CSV_HEADER,
    STEP_CSV_HEADER,
};
pub use plotter::{default_output_png_path, find_latest_csv, plot_csv_to_png, PlotKind};
pub use serial_client::{
    auto_detect_port, is_preferred_port_text, list_candidate_ports, ByteTransport, DaqClient,
    PortChoice, SerialTransport, DEFAULT_BAUD,
};

/// Unified error type returned by `daq-host` transport, logging, and plotting operations.
#[derive(Debug)]
pub enum HostError {
    Io(std::io::Error),
    Serial(serialport::Error),
    Csv(csv::Error),
    Codec(CodecError),
    DeviceError(DaqError),
    Timeout(String),
    Protocol(String),
    InvalidInput(String),
    Plot(String),
    Gui(String),
}

impl fmt::Display for HostError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(err) => write!(f, "I/O error: {err}"),
            Self::Serial(err) => write!(f, "Serial port error: {err}"),
            Self::Csv(err) => write!(f, "CSV error: {err}"),
            Self::Codec(err) => write!(f, "Protocol codec error: {err:?}"),
            Self::DeviceError(err) => write!(f, "ESP32 device error: {err:?}"),
            Self::Timeout(msg) => write!(f, "Timeout: {msg}"),
            Self::Protocol(msg) => write!(f, "Protocol error: {msg}"),
            Self::InvalidInput(msg) => write!(f, "Invalid input: {msg}"),
            Self::Plot(msg) => write!(f, "Plotting error: {msg}"),
            Self::Gui(msg) => write!(f, "GUI error: {msg}"),
        }
    }
}

impl std::error::Error for HostError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(err) => Some(err),
            Self::Serial(err) => Some(err),
            Self::Csv(err) => Some(err),
            Self::Codec(_)
            | Self::DeviceError(_)
            | Self::Timeout(_)
            | Self::Protocol(_)
            | Self::InvalidInput(_)
            | Self::Plot(_)
            | Self::Gui(_) => None,
        }
    }
}

impl From<std::io::Error> for HostError {
    fn from(err: std::io::Error) -> Self {
        Self::Io(err)
    }
}

impl From<serialport::Error> for HostError {
    fn from(err: serialport::Error) -> Self {
        Self::Serial(err)
    }
}

impl From<csv::Error> for HostError {
    fn from(err: csv::Error) -> Self {
        Self::Csv(err)
    }
}

impl From<CodecError> for HostError {
    fn from(err: CodecError) -> Self {
        Self::Codec(err)
    }
}

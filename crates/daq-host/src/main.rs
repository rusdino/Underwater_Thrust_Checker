use std::process::ExitCode;

use daq_host::{cli, worker::format_host_error};

fn main() -> ExitCode {
    if let Err(err) = cli::run() {
        eprintln!("[ERROR] {}", format_host_error(&err));
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

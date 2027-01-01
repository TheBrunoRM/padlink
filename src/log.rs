use std::fmt;
use std::io::{self, Write};

/// Writes a line that aligns properly both in normal terminal mode and crossterm raw mode.
pub fn log_info(msg: &str) {
    let mut out = io::stdout().lock();
    let _ = write!(out, "{msg}\r\n");
    let _ = out.flush();
}

/// Formats directly into locked stdout without allocating an intermediate `String`.
pub fn log_info_fmt(args: fmt::Arguments<'_>) {
    let mut out = io::stdout().lock();
    let _ = write!(out, "{args}\r\n");
    let _ = out.flush();
}

/// Lazily formats and prints a verbose log line only when `verbose` is enabled,
/// avoiding `format!()` heap allocations on the hot packet path.
macro_rules! log_verbose {
    ($verbose:expr, $($arg:tt)*) => {
        if ($verbose).load(std::sync::atomic::Ordering::Relaxed) {
            crate::log::log_info_fmt(format_args!($($arg)*));
        }
    };
}

pub(crate) use log_verbose;

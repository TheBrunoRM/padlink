use std::io::{self, Write};
use std::sync::atomic::{AtomicBool, Ordering};

/// Writes a line that aligns properly both in normal terminal mode and crossterm raw mode.
pub fn log_info(msg: &str) {
    let mut out = io::stdout().lock();
    let _ = write!(out, "{msg}\r\n");
    let _ = out.flush();
}

pub fn log_verbose(verbose: &AtomicBool, msg: &str) {
    if verbose.load(Ordering::Relaxed) {
        log_info(msg);
    }
}

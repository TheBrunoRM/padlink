use std::fmt;
use std::io::{self, Write};
use std::time::{Duration, Instant};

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

/// Lazily formats and prints a throttled log line only when `cooldown` has elapsed since
/// `*last_warn`, avoiding `format!()` heap allocations during cooldown windows.
macro_rules! maybe_log_throttled {
    ($last_warn:expr, $cooldown:expr, $($arg:tt)*) => {{
        let now = std::time::Instant::now();
        let last: &mut Option<std::time::Instant> = $last_warn;
        if last.is_none_or(|t| now.duration_since(t) >= $cooldown) {
            *last = Some(now);
            crate::log::log_info_fmt(format_args!($($arg)*));
        }
    }};
}

/// Tracks UDP transmit failures on hot paths without allocating on success or benign
/// non-blocking errors (`WouldBlock` / `Interrupted`), throttling real network error logs.
#[derive(Default)]
pub struct UdpTxMonitor {
    last_warn: Option<Instant>,
    suppressed: u64,
}

impl UdpTxMonitor {
    pub fn record_result(&mut self, res: io::Result<usize>, cooldown: Duration, context: &str) {
        let Err(e) = res else {
            return;
        };
        if matches!(
            e.kind(),
            io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
        ) {
            return;
        }
        let now = Instant::now();
        if self
            .last_warn
            .is_some_and(|t| now.duration_since(t) < cooldown)
        {
            self.suppressed = self.suppressed.saturating_add(1);
            return;
        }
        self.last_warn = Some(now);
        let suppressed = std::mem::take(&mut self.suppressed);
        if suppressed > 0 {
            log_info_fmt(format_args!(
                "[WARN] {context}: {e} ({suppressed} earlier send errors suppressed)"
            ));
        } else {
            log_info_fmt(format_args!("[WARN] {context}: {e}"));
        }
    }
}

pub(crate) use log_verbose;
pub(crate) use maybe_log_throttled;

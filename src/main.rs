mod client;
#[cfg(any(target_os = "windows", test))]
mod dinput;
mod log;
mod protocol;
mod server;
mod virtual_pad;
#[cfg(any(target_os = "windows", test))]
mod xinput;

use clap::Parser;
use crossterm::event::{self, Event as KeyEventWrapper, KeyCode, KeyEventKind, KeyModifiers};
use crossterm::terminal::{disable_raw_mode, enable_raw_mode};
use log::log_info;
use protocol::DEFAULT_PORT;
use std::io::{self, IsTerminal, Write};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, ToSocketAddrs};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::Duration;

static INTERACTIVE_SESSION: AtomicBool = AtomicBool::new(false);

#[derive(Parser, Debug)]
#[command(
    name = "padwarp",
    version,
    about = "Lightweight single-binary UDP gamepad forwarder for LAN"
)]
struct Cli {
    /// Start directly in server mode (receives inputs & creates virtual controllers)
    #[arg(short = 's', long = "server", conflicts_with = "client")]
    server: bool,

    /// Start directly in client mode (reads local gamepads & streams them over UDP)
    #[arg(short = 'c', long = "client", conflicts_with = "server")]
    client: bool,

    /// Target server IPv4 address or hostname (implies --client, skips LAN auto-discovery)
    #[arg(short = 'H', long = "host", conflicts_with = "server")]
    host: Option<String>,

    /// Local IPv4 address to bind to in server mode (implies --server, default: 0.0.0.0)
    #[arg(short = 'b', long = "bind", conflicts_with_all = ["client", "host"])]
    bind: Option<Ipv4Addr>,

    /// UDP port to use for discovery and input streaming (1-65535)
    #[arg(
        short = 'p',
        long = "port",
        default_value_t = DEFAULT_PORT,
        value_parser = clap::value_parser!(u16).range(1..)
    )]
    port: u16,

    /// Start with verbose packet logging enabled (can also toggle live with [V])
    #[arg(short = 'v', long = "verbose")]
    verbose: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Server,
    Client,
}

struct RawModeGuard;

impl RawModeGuard {
    fn enter() -> io::Result<Self> {
        if !io::stdin().is_terminal() {
            return Err(io::Error::other("stdin is not a terminal"));
        }
        enable_raw_mode()?;
        Ok(Self)
    }
}

impl Drop for RawModeGuard {
    fn drop(&mut self) {
        let _ = disable_raw_mode();
    }
}

/// Raises the Windows system timer resolution to 1 ms while streaming so 2 ms sleep/timeout
/// intervals do not get rounded up to the default 15.6 ms tick granularity.
#[cfg(target_os = "windows")]
struct HighResTimerGuard {
    active: bool,
}

#[cfg(target_os = "windows")]
impl HighResTimerGuard {
    fn acquire() -> Self {
        let active = unsafe {
            windows::Win32::Media::timeBeginPeriod(1) == windows::Win32::Media::TIMERR_NOERROR
        };
        Self { active }
    }
}

#[cfg(target_os = "windows")]
impl Drop for HighResTimerGuard {
    fn drop(&mut self) {
        if self.active {
            unsafe {
                let _ = windows::Win32::Media::timeEndPeriod(1);
            }
        }
    }
}

#[cfg(target_os = "linux")]
fn read_single_key() -> io::Result<Option<(KeyCode, KeyModifiers)>> {
    // Poll stdin directly first because crossterm 0.28 ignores POLLHUP/POLLERR/POLLNVAL
    // from poll(), causing a 100% single-core busy-spin after a PTY hangs up.
    let mut pfd = libc::pollfd {
        fd: libc::STDIN_FILENO,
        events: libc::POLLIN,
        revents: 0,
    };
    let ret = unsafe { libc::poll(&mut pfd, 1, 50) };
    if ret < 0 {
        let err = io::Error::last_os_error();
        return if err.kind() == io::ErrorKind::Interrupted {
            Ok(None)
        } else {
            Err(err)
        };
    }
    if ret == 0 {
        return Ok(None);
    }
    if (pfd.revents & (libc::POLLHUP | libc::POLLERR | libc::POLLNVAL)) != 0 {
        return Err(io::Error::new(
            io::ErrorKind::BrokenPipe,
            "terminal input closed",
        ));
    }
    if (pfd.revents & libc::POLLIN) != 0
        && event::poll(Duration::from_millis(5))?
        && let KeyEventWrapper::Key(k) = event::read()?
        && k.kind == KeyEventKind::Press
    {
        return Ok(Some((k.code, k.modifiers)));
    }
    Ok(None)
}

#[cfg(not(target_os = "linux"))]
fn read_single_key() -> io::Result<Option<(KeyCode, KeyModifiers)>> {
    if event::poll(Duration::from_millis(50))?
        && let KeyEventWrapper::Key(k) = event::read()?
        && k.kind == KeyEventKind::Press
    {
        return Ok(Some((k.code, k.modifiers)));
    }
    Ok(None)
}

fn is_ctrl_c(code: KeyCode, mods: KeyModifiers) -> bool {
    matches!(code, KeyCode::Char('c') | KeyCode::Char('C'))
        && mods.contains(KeyModifiers::CONTROL)
}

fn wait_for_exit_key() {
    log_info("Press any key to exit...");
    if let Ok(_guard) = RawModeGuard::enter() {
        while matches!(read_single_key(), Ok(None)) {}
    }
}

fn reject_port_zero(addr: SocketAddr) -> io::Result<SocketAddr> {
    if addr.port() == 0 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "Port 0 is not valid; please specify a port between 1 and 65535.",
        ));
    }
    Ok(addr)
}

fn parse_host_addr(host: &str, default_port: u16) -> io::Result<SocketAddr> {
    let trimmed = host.trim();
    if let Ok(addr) = trimmed.parse::<SocketAddr>() {
        if addr.is_ipv4() {
            return reject_port_zero(addr);
        }
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("IPv6 address \"{trimmed}\" is not supported yet; please use an IPv4 address."),
        ));
    }
    if let Ok(ip) = trimmed.parse::<IpAddr>() {
        if ip.is_ipv4() {
            return reject_port_zero(SocketAddr::new(ip, default_port));
        }
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("IPv6 address \"{trimmed}\" is not supported yet; please use an IPv4 address."),
        ));
    }
    let resolved: Vec<SocketAddr> = if trimmed.contains(':') {
        trimmed.to_socket_addrs()?.collect()
    } else {
        (trimmed, default_port).to_socket_addrs()?.collect()
    };
    let addr = resolved
        .into_iter()
        .find(SocketAddr::is_ipv4)
        .ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "Could not resolve \"{trimmed}\" to an IPv4 address (IPv6 is not supported yet)."
                ),
            )
        })?;
    reject_port_zero(addr)
}

fn prompt_mode() -> io::Result<Option<Mode>> {
    log_info(&format!("=== padwarp v{} ===", env!("CARGO_PKG_VERSION")));
    log_info("Select mode: [S] Server (host PC)  |  [C] Client (controllers PC)  |  [Q] Quit");

    let _guard = RawModeGuard::enter()?;
    loop {
        if let Some((code, mods)) = read_single_key()? {
            if is_ctrl_c(code, mods) {
                return Ok(None);
            }
            match code {
                KeyCode::Char('s') | KeyCode::Char('S') => return Ok(Some(Mode::Server)),
                KeyCode::Char('c') | KeyCode::Char('C') => return Ok(Some(Mode::Client)),
                KeyCode::Char('q') | KeyCode::Char('Q') | KeyCode::Esc => return Ok(None),
                _ => {}
            }
        }
    }
}

fn prompt_manual_ip(port: u16) -> io::Result<Option<SocketAddr>> {
    loop {
        print!("Enter server IPv4 or hostname (empty to go back): ");
        io::stdout().flush()?;
        let mut input = String::new();
        io::stdin().read_line(&mut input)?;
        let trimmed = input.trim();
        if trimmed.is_empty() {
            return Ok(None);
        }
        match parse_host_addr(trimmed, port) {
            Ok(addr) => return Ok(Some(addr)),
            Err(e) => {
                println!("Invalid host \"{trimmed}\": {e}");
            }
        }
    }
}

fn resolve_server(host: Option<String>, port: u16) -> io::Result<Option<SocketAddr>> {
    if let Some(h) = host {
        return parse_host_addr(&h, port).map(Some);
    }

    loop {
        log_info(&format!("[DISCOVER] Scanning LAN on UDP port {port}..."));
        let servers = client::discover_servers(port)?;

        match servers.len() {
            0 => {
                log_info("[DISCOVER] No servers found. [R] Retry  |  [M] Manual IP  |  [Q] Quit");
                let choice = {
                    let _guard = RawModeGuard::enter()?;
                    loop {
                        if let Some((code, mods)) = read_single_key()? {
                            if is_ctrl_c(code, mods) {
                                break 'q';
                            }
                            match code {
                                KeyCode::Char('r') | KeyCode::Char('R') => break 'r',
                                KeyCode::Char('m') | KeyCode::Char('M') => break 'm',
                                KeyCode::Char('q') | KeyCode::Char('Q') | KeyCode::Esc => break 'q',
                                _ => {}
                            }
                        }
                    }
                };
                match choice {
                    'r' => continue,
                    'm' => {
                        if let Some(addr) = prompt_manual_ip(port)? {
                            return Ok(Some(addr));
                        }
                    }
                    _ => return Ok(None),
                }
            }
            1 => {
                let s = &servers[0];
                log_info(&format!(
                    "[DISCOVER] Found server \"{}\" ({}) — connecting automatically.",
                    s.hostname, s.addr
                ));
                return Ok(Some(s.addr));
            }
            _ => {
                enum MultiChoice {
                    Index(usize),
                    Retry,
                    Manual,
                    Quit,
                }

                log_info(
                    "[DISCOVER] Multiple servers found. Press a number to connect | [R] Retry | [M] Manual IP | [Q] Quit",
                );
                for (idx, s) in servers.iter().enumerate() {
                    log_info(&format!("  [{}] {} ({})", idx + 1, s.hostname, s.addr));
                }
                let choice = {
                    let _guard = RawModeGuard::enter()?;
                    loop {
                        if let Some((code, mods)) = read_single_key()? {
                            if is_ctrl_c(code, mods) {
                                break MultiChoice::Quit;
                            }
                            match code {
                                KeyCode::Char('r') | KeyCode::Char('R') => break MultiChoice::Retry,
                                KeyCode::Char('m') | KeyCode::Char('M') => {
                                    break MultiChoice::Manual;
                                }
                                KeyCode::Char('q') | KeyCode::Char('Q') | KeyCode::Esc => {
                                    break MultiChoice::Quit;
                                }
                                KeyCode::Char(c) if c.is_ascii_digit() => {
                                    let num = c.to_digit(10).unwrap() as usize;
                                    if (1..=servers.len()).contains(&num) {
                                        break MultiChoice::Index(num - 1);
                                    }
                                }
                                _ => {}
                            }
                        }
                    }
                };
                match choice {
                    MultiChoice::Index(idx) => return Ok(Some(servers[idx].addr)),
                    MultiChoice::Retry => continue,
                    MultiChoice::Manual => {
                        if let Some(addr) = prompt_manual_ip(port)? {
                            return Ok(Some(addr));
                        }
                    }
                    MultiChoice::Quit => return Ok(None),
                }
            }
        }
    }
}

fn spawn_key_listener(running: Arc<AtomicBool>, verbose: Arc<AtomicBool>) -> thread::JoinHandle<()> {
    thread::spawn(move || {
        while running.load(Ordering::Relaxed) {
            match read_single_key() {
                Ok(Some((code, mods))) => {
                    if is_ctrl_c(code, mods) {
                        running.store(false, Ordering::Relaxed);
                        break;
                    }
                    match code {
                        KeyCode::Char('v') | KeyCode::Char('V') => {
                            let prev = verbose.fetch_xor(true, Ordering::Relaxed);
                            let state_str = if !prev { "ON" } else { "OFF" };
                            log_info(&format!("[LOG] Verbose mode: {state_str}"));
                        }
                        KeyCode::Char('q') | KeyCode::Char('Q') | KeyCode::Esc => {
                            running.store(false, Ordering::Relaxed);
                            break;
                        }
                        _ => {}
                    }
                }
                Ok(None) => {}
                Err(_) => break,
            }
        }
    })
}

/// Install Ctrl+C, SIGTERM, and Windows console [X] close handlers right before streaming
/// starts so discovery and manual IP prompts still exit immediately on Ctrl+C / SIGTERM.
fn install_signal_handler(running: &Arc<AtomicBool>) {
    let signal_running = Arc::clone(running);
    let _ = ctrlc::set_handler(move || {
        signal_running.store(false, Ordering::Relaxed);
    });
}

fn main() {
    std::panic::set_hook(Box::new(|info| {
        let _ = disable_raw_mode();
        eprintln!("\n[PANIC] padwarp encountered an unexpected error: {info}");
        eprintln!("Please report this at https://github.com/TheBrunoRM/padwarp/issues");
        if INTERACTIVE_SESSION.load(Ordering::Relaxed) {
            wait_for_exit_key();
        }
    }));

    let cli = Cli::parse();
    let interactive = !cli.server && !cli.client && cli.host.is_none() && cli.bind.is_none();
    INTERACTIVE_SESSION.store(interactive, Ordering::Relaxed);

    let mode = if cli.server || cli.bind.is_some() {
        Mode::Server
    } else if cli.client || cli.host.is_some() {
        Mode::Client
    } else {
        match prompt_mode() {
            Ok(Some(m)) => m,
            Ok(None) => return,
            Err(e) => {
                eprintln!("Terminal error: {e}");
                std::process::exit(1);
            }
        }
    };

    let running = Arc::new(AtomicBool::new(true));
    let verbose = Arc::new(AtomicBool::new(cli.verbose));

    let result = match mode {
        Mode::Server => {
            install_signal_handler(&running);
            #[cfg(target_os = "windows")]
            let _timer_guard = HighResTimerGuard::acquire();
            let raw_guard = RawModeGuard::enter().ok();
            let key_handle = raw_guard
                .as_ref()
                .map(|_| spawn_key_listener(Arc::clone(&running), Arc::clone(&verbose)));
            let res = server::run_server(
                cli.bind.unwrap_or(Ipv4Addr::UNSPECIFIED),
                cli.port,
                Arc::clone(&running),
                Arc::clone(&verbose),
            );
            running.store(false, Ordering::Relaxed);
            if let Some(handle) = key_handle {
                let _ = handle.join();
            }
            drop(raw_guard);
            res
        }
        Mode::Client => match resolve_server(cli.host, cli.port) {
            Ok(Some(addr)) => {
                install_signal_handler(&running);
                #[cfg(target_os = "windows")]
                let _timer_guard = HighResTimerGuard::acquire();
                let raw_guard = RawModeGuard::enter().ok();
                let key_handle = raw_guard
                    .as_ref()
                    .map(|_| spawn_key_listener(Arc::clone(&running), Arc::clone(&verbose)));
                let res = client::run_client(addr, Arc::clone(&running), Arc::clone(&verbose));
                running.store(false, Ordering::Relaxed);
                if let Some(handle) = key_handle {
                    let _ = handle.join();
                }
                drop(raw_guard);
                res
            }
            Ok(None) => Ok(()),
            Err(e) => Err(e.into()),
        },
    };

    if let Err(e) = result {
        eprintln!("[ERROR] {e}");
        if interactive {
            wait_for_exit_key();
        }
        std::process::exit(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_host_addr_ipv4_and_port() {
        assert_eq!(
            parse_host_addr("192.168.1.50", 42069).unwrap(),
            "192.168.1.50:42069".parse().unwrap()
        );
        assert_eq!(
            parse_host_addr(" 192.168.1.50:50000 ", 42069).unwrap(),
            "192.168.1.50:50000".parse().unwrap()
        );
    }

    #[test]
    fn parse_host_addr_rejects_ipv6() {
        assert!(parse_host_addr("::1", 42069).is_err());
        assert!(parse_host_addr("[::1]:42069", 42069).is_err());
    }

    #[test]
    fn parse_host_addr_rejects_port_zero() {
        assert!(parse_host_addr("192.168.1.50:0", 42069).is_err());
        assert!(parse_host_addr("192.168.1.50", 0).is_err());
        assert!(parse_host_addr("localhost:0", 42069).is_err());
    }

    #[test]
    fn cli_host_implies_client_and_conflicts_with_server() {
        let cli = Cli::try_parse_from(["padwarp", "--host", "192.168.1.10"]).unwrap();
        assert!(!cli.server);
        assert!(!cli.client);
        assert_eq!(cli.host.as_deref(), Some("192.168.1.10"));
        assert!(Cli::try_parse_from(["padwarp", "--server", "--host", "192.168.1.10"]).is_err());
    }

    #[test]
    fn cli_bind_implies_server_and_conflicts_with_client_and_host() {
        let cli = Cli::try_parse_from(["padwarp", "--bind", "192.168.1.50"]).unwrap();
        assert!(!cli.server);
        assert!(!cli.client);
        assert!(cli.host.is_none());
        assert_eq!(cli.bind, Some(Ipv4Addr::new(192, 168, 1, 50)));
        assert!(Cli::try_parse_from(["padwarp", "--server", "--bind", "127.0.0.1"]).is_ok());
        assert!(Cli::try_parse_from(["padwarp", "--client", "--bind", "192.168.1.50"]).is_err());
        assert!(
            Cli::try_parse_from([
                "padwarp",
                "--host",
                "192.168.1.10",
                "--bind",
                "192.168.1.50"
            ])
            .is_err()
        );
        assert!(Cli::try_parse_from(["padwarp", "--bind", "::1"]).is_err());
    }
}

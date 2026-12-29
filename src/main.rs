mod client;
mod log;
mod protocol;
mod server;
mod virtual_pad;

use clap::Parser;
use crossterm::event::{self, Event as KeyEventWrapper, KeyCode, KeyEventKind, KeyModifiers};
use crossterm::terminal::{disable_raw_mode, enable_raw_mode};
use log::log_info;
use protocol::DEFAULT_PORT;
use std::io::{self, Write};
use std::net::{IpAddr, SocketAddr, ToSocketAddrs};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::Duration;

#[derive(Parser, Debug)]
#[command(
    name = "padlink",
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

    /// Target server IP address or hostname in client mode (skips LAN auto-discovery)
    #[arg(short = 'H', long = "host")]
    host: Option<String>,

    /// UDP port to use for discovery and input streaming
    #[arg(short = 'p', long = "port", default_value_t = DEFAULT_PORT)]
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
        enable_raw_mode()?;
        Ok(Self)
    }
}

impl Drop for RawModeGuard {
    fn drop(&mut self) {
        let _ = disable_raw_mode();
    }
}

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

fn parse_host_addr(host: &str, default_port: u16) -> io::Result<SocketAddr> {
    let trimmed = host.trim();
    if let Ok(addr) = trimmed.parse::<SocketAddr>() {
        return Ok(addr);
    }
    if let Ok(ip) = trimmed.parse::<IpAddr>() {
        return Ok(SocketAddr::new(ip, default_port));
    }
    let resolved: Vec<SocketAddr> = if trimmed.contains(':') {
        trimmed.to_socket_addrs()?.collect()
    } else {
        (trimmed, default_port).to_socket_addrs()?.collect()
    };
    resolved
        .iter()
        .copied()
        .find(SocketAddr::is_ipv4)
        .or_else(|| resolved.into_iter().next())
        .ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("Could not resolve host \"{trimmed}\""),
            )
        })
}

fn prompt_mode() -> io::Result<Option<Mode>> {
    log_info("=== padlink ===");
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
    print!("Enter server IP or hostname (e.g. 192.168.1.50): ");
    io::stdout().flush()?;
    let mut input = String::new();
    io::stdin().read_line(&mut input)?;
    let trimmed = input.trim();
    if trimmed.is_empty() {
        return Ok(None);
    }
    match parse_host_addr(trimmed, port) {
        Ok(addr) => Ok(Some(addr)),
        Err(e) => {
            println!("Invalid host \"{trimmed}\": {e}");
            Ok(None)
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
                log_info("[DISCOVER] Multiple servers found. Press a number to connect (or [Q] to quit):");
                for (idx, s) in servers.iter().enumerate() {
                    log_info(&format!("  [{}] {} ({})", idx + 1, s.hostname, s.addr));
                }
                let _guard = RawModeGuard::enter()?;
                loop {
                    if let Some((code, mods)) = read_single_key()? {
                        if is_ctrl_c(code, mods) {
                            return Ok(None);
                        }
                        match code {
                            KeyCode::Char('q') | KeyCode::Char('Q') | KeyCode::Esc => return Ok(None),
                            KeyCode::Char(c) if c.is_ascii_digit() => {
                                let num = c.to_digit(10).unwrap() as usize;
                                if num >= 1 && num <= servers.len() {
                                    return Ok(Some(servers[num - 1].addr));
                                }
                            }
                            _ => {}
                        }
                    }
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

fn main() {
    let cli = Cli::parse();
    let interactive = !cli.server && !cli.client;

    let mode = if cli.server {
        Mode::Server
    } else if cli.client {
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
            let raw_guard = RawModeGuard::enter().ok();
            let key_handle = raw_guard
                .as_ref()
                .map(|_| spawn_key_listener(Arc::clone(&running), Arc::clone(&verbose)));
            let res = server::run_server(cli.port, Arc::clone(&running), Arc::clone(&verbose));
            running.store(false, Ordering::Relaxed);
            if let Some(handle) = key_handle {
                let _ = handle.join();
            }
            drop(raw_guard);
            res
        }
        Mode::Client => match resolve_server(cli.host, cli.port) {
            Ok(Some(addr)) => {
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

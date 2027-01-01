mod client;
#[cfg(any(target_os = "windows", test))]
mod dinput;
mod imu;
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
use protocol::{DEFAULT_PORT, EmulationMode};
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

    /// Emulate DualShock 4 controllers with gyroscope/accelerometer instead of Xbox 360 (can also toggle live with [M])
    #[arg(long = "ds4", conflicts_with_all = ["server", "bind", "inspect"])]
    ds4: bool,

    /// Optional radial stick deadzone percentage (0-30, default: 0) to tame drifting generic sticks
    #[arg(
        long = "deadzone",
        default_value_t = 0,
        value_parser = clap::value_parser!(u8).range(0..=30),
        conflicts_with_all = ["server", "bind"]
    )]
    deadzone: u8,

    /// Inspect local controllers without connecting to a server (shows VID:PID, GUID, profile & live inputs)
    #[arg(long = "inspect", conflicts_with_all = ["server", "client", "host", "bind", "ds4"])]
    inspect: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Server,
    Client,
    Inspect,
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
        if err.kind() == io::ErrorKind::Interrupted {
            return Ok(None);
        }
        return Err(err);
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
    matches!(code, KeyCode::Char('c') | KeyCode::Char('C')) && mods.contains(KeyModifiers::CONTROL)
}

fn wait_for_exit_key() {
    log_info("Press any key to exit...");
    let Ok(_guard) = RawModeGuard::enter() else {
        return;
    };
    while matches!(read_single_key(), Ok(None)) {}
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
    let resolved = if trimmed.contains(':') {
        trimmed.to_socket_addrs()?.find(SocketAddr::is_ipv4)
    } else {
        (trimmed, default_port)
            .to_socket_addrs()?
            .find(SocketAddr::is_ipv4)
    };
    let addr = resolved.ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::InvalidInput,
            format!(
                "Could not resolve \"{trimmed}\" to an IPv4 address (IPv6 is not supported yet)."
            ),
        )
    })?;
    reject_port_zero(addr)
}

/// Blocks until a key press arrives. Ctrl+C is reported as `KeyCode::Esc` so callers only
/// need to handle a single "cancel" key.
fn wait_for_key() -> io::Result<KeyCode> {
    loop {
        let Some((code, mods)) = read_single_key()? else {
            continue;
        };
        return Ok(if is_ctrl_c(code, mods) {
            KeyCode::Esc
        } else {
            code
        });
    }
}

fn prompt_mode(mut emulation: EmulationMode) -> io::Result<Option<(Mode, EmulationMode)>> {
    log_info(&format!("=== padwarp v{} ===", env!("CARGO_PKG_VERSION")));
    log_info(&format!(
        "Client emulation mode: {}  (press [M] to toggle Xbox 360 / DualShock 4)",
        emulation.label()
    ));
    log_info(
        "Select mode: [S] Server (host PC)  |  [C] Client (controllers PC)  |  [I] Inspect Pads  |  [M] Pad Mode  |  [Q] Quit",
    );

    let _guard = RawModeGuard::enter()?;
    loop {
        match wait_for_key()? {
            KeyCode::Char('s' | 'S') => return Ok(Some((Mode::Server, emulation))),
            KeyCode::Char('c' | 'C') => return Ok(Some((Mode::Client, emulation))),
            KeyCode::Char('i' | 'I') => return Ok(Some((Mode::Inspect, emulation))),
            KeyCode::Char('m' | 'M') => {
                emulation = emulation.toggle();
                log_info(&format!("[MODE] Client emulation mode: {}", emulation.label()));
            }
            KeyCode::Char('q' | 'Q') | KeyCode::Esc => return Ok(None),
            _ => {}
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

/// A user decision made at the server-discovery prompt.
enum DiscoveryChoice {
    /// Zero-based index into the discovered server list.
    Server(usize),
    Retry,
    Manual,
    Quit,
}

/// Maps a key to a discovery decision. Digits `1..=server_count` select a server;
/// `R`/`M`/`Q`/`Esc` map to the rest. Returns `None` for unrecognised keys.
fn choice_for_key(code: KeyCode, server_count: usize) -> Option<DiscoveryChoice> {
    match code {
        KeyCode::Char('r' | 'R') => Some(DiscoveryChoice::Retry),
        KeyCode::Char('m' | 'M') => Some(DiscoveryChoice::Manual),
        KeyCode::Char('q' | 'Q') | KeyCode::Esc => Some(DiscoveryChoice::Quit),
        KeyCode::Char(c) => c
            .to_digit(10)
            .map(|n| n as usize)
            .filter(|n| (1..=server_count).contains(n))
            .map(|n| DiscoveryChoice::Server(n.saturating_sub(1))),
        _ => None,
    }
}

/// Blocks until the user presses a recognised discovery key.
fn read_discovery_choice(server_count: usize) -> io::Result<DiscoveryChoice> {
    let _guard = RawModeGuard::enter()?;
    loop {
        if let Some(choice) = choice_for_key(wait_for_key()?, server_count) {
            return Ok(choice);
        }
    }
}

fn log_discovery_prompt(servers: &[client::DiscoveredServer]) {
    if servers.is_empty() {
        log_info("[DISCOVER] No servers found. [R] Retry  |  [M] Manual IP  |  [Q] Quit");
        return;
    }
    log_info(
        "[DISCOVER] Multiple servers found. Press a number to connect | [R] Retry | [M] Manual IP | [Q] Quit",
    );
    for (idx, s) in servers.iter().enumerate() {
        log_info(&format!(
            "  [{}] {} ({})",
            idx.saturating_add(1),
            s.hostname,
            s.addr
        ));
    }
}

/// Outcome of one discovery round.
enum DiscoveryStep {
    /// Discovery finished: `Some(addr)` to connect, `None` to quit.
    Done(Option<SocketAddr>),
    Retry,
}

fn apply_discovery_choice(
    choice: DiscoveryChoice,
    servers: &[client::DiscoveredServer],
    port: u16,
) -> io::Result<DiscoveryStep> {
    Ok(match choice {
        DiscoveryChoice::Server(idx) => servers
            .get(idx)
            .map_or(DiscoveryStep::Retry, |s| DiscoveryStep::Done(Some(s.addr))),
        DiscoveryChoice::Retry => DiscoveryStep::Retry,
        DiscoveryChoice::Manual => prompt_manual_ip(port)?
            .map_or(DiscoveryStep::Retry, |addr| DiscoveryStep::Done(Some(addr))),
        DiscoveryChoice::Quit => DiscoveryStep::Done(None),
    })
}

fn resolve_server(host: Option<String>, port: u16) -> io::Result<Option<SocketAddr>> {
    if let Some(h) = host {
        return parse_host_addr(&h, port).map(Some);
    }

    loop {
        log_info(&format!("[DISCOVER] Scanning LAN on UDP port {port}..."));
        let servers = client::discover_servers(port)?;

        if let [only] = servers.as_slice() {
            log_info(&format!(
                "[DISCOVER] Found server \"{}\" ({}) — connecting automatically.",
                only.hostname, only.addr
            ));
            return Ok(Some(only.addr));
        }

        log_discovery_prompt(&servers);
        let choice = read_discovery_choice(servers.len())?;
        if let DiscoveryStep::Done(result) = apply_discovery_choice(choice, &servers, port)? {
            return Ok(result);
        }
    }
}

/// Handles one key press in the background listener. Returns `false` when the listener
/// should stop (quit requested).
fn handle_listener_key(
    code: KeyCode,
    mods: KeyModifiers,
    running: &AtomicBool,
    verbose: &AtomicBool,
    ds4_mode: Option<&AtomicBool>,
    status_requested: Option<&AtomicBool>,
) -> bool {
    if is_ctrl_c(code, mods) {
        running.store(false, Ordering::Relaxed);
        return false;
    }
    match code {
        KeyCode::Char('i' | 'I') => {
            if let Some(flag) = status_requested {
                flag.store(true, Ordering::Relaxed);
            }
            true
        }
        KeyCode::Char('v' | 'V') => {
            let prev = verbose.fetch_xor(true, Ordering::Relaxed);
            let state_str = if prev { "OFF" } else { "ON" };
            log_info(&format!("[LOG] Verbose mode: {state_str}"));
            true
        }
        KeyCode::Char('m' | 'M') => {
            if let Some(mode_flag) = ds4_mode {
                let prev = mode_flag.fetch_xor(true, Ordering::Relaxed);
                let next = EmulationMode::from_ds4_flag(!prev);
                log_info(&format!("[MODE] Emulation mode: {}", next.label()));
            }
            true
        }
        KeyCode::Char('q' | 'Q') | KeyCode::Esc => {
            running.store(false, Ordering::Relaxed);
            false
        }
        _ => true,
    }
}

fn key_listener_loop(
    running: &AtomicBool,
    verbose: &AtomicBool,
    ds4_mode: Option<&AtomicBool>,
    status_requested: Option<&AtomicBool>,
) {
    while running.load(Ordering::Relaxed) {
        let Ok(key) = read_single_key() else {
            break;
        };
        let Some((code, mods)) = key else {
            continue;
        };
        if !handle_listener_key(code, mods, running, verbose, ds4_mode, status_requested) {
            break;
        }
    }
}

fn spawn_key_listener(
    running: Arc<AtomicBool>,
    verbose: Arc<AtomicBool>,
    ds4_mode: Option<Arc<AtomicBool>>,
    status_requested: Option<Arc<AtomicBool>>,
) -> thread::JoinHandle<()> {
    thread::spawn(move || {
        key_listener_loop(
            &running,
            &verbose,
            ds4_mode.as_deref(),
            status_requested.as_deref(),
        );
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

/// Runs `run` with signal handling, a high-resolution timer (Windows), raw-mode key
/// listening, and orderly shutdown of the key-listener thread afterwards.
fn run_streaming(
    running: &Arc<AtomicBool>,
    verbose: &Arc<AtomicBool>,
    ds4_mode: Option<&Arc<AtomicBool>>,
    status_requested: Option<&Arc<AtomicBool>>,
    run: impl FnOnce() -> Result<(), Box<dyn std::error::Error>>,
) -> Result<(), Box<dyn std::error::Error>> {
    install_signal_handler(running);
    #[cfg(target_os = "windows")]
    let _timer_guard = HighResTimerGuard::acquire();
    let raw_guard = RawModeGuard::enter().ok();
    let key_handle = raw_guard.as_ref().map(|_| {
        spawn_key_listener(
            Arc::clone(running),
            Arc::clone(verbose),
            ds4_mode.map(Arc::clone),
            status_requested.map(Arc::clone),
        )
    });
    let res = run();
    running.store(false, Ordering::Relaxed);
    if let Some(handle) = key_handle {
        let _ = handle.join();
    }
    drop(raw_guard);
    res
}

fn run_client_mode(
    host: Option<String>,
    port: u16,
    running: &Arc<AtomicBool>,
    verbose: &Arc<AtomicBool>,
    ds4_mode: &Arc<AtomicBool>,
    status_requested: &Arc<AtomicBool>,
    deadzone: u8,
) -> Result<(), Box<dyn std::error::Error>> {
    let Some(addr) = resolve_server(host, port)? else {
        return Ok(());
    };
    run_streaming(running, verbose, Some(ds4_mode), Some(status_requested), || {
        client::run_client(
            addr,
            Arc::clone(running),
            Arc::clone(verbose),
            Arc::clone(ds4_mode),
            Arc::clone(status_requested),
            deadzone,
        )
    })
}

fn resolve_mode(cli: &Cli) -> Option<(Mode, EmulationMode)> {
    let initial_emulation = EmulationMode::from_ds4_flag(cli.ds4);
    if cli.inspect {
        return Some((Mode::Inspect, EmulationMode::Xbox360));
    }
    if cli.server || cli.bind.is_some() {
        return Some((Mode::Server, EmulationMode::Xbox360));
    }
    if cli.client || cli.host.is_some() {
        return Some((Mode::Client, initial_emulation));
    }
    match prompt_mode(initial_emulation) {
        Ok(selection) => selection,
        Err(e) => {
            eprintln!("Terminal error: {e}");
            std::process::exit(1);
        }
    }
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
    let interactive =
        !cli.server && !cli.client && !cli.inspect && cli.host.is_none() && cli.bind.is_none();
    INTERACTIVE_SESSION.store(interactive, Ordering::Relaxed);

    let Some((mode, emulation)) = resolve_mode(&cli) else {
        return;
    };

    let running = Arc::new(AtomicBool::new(true));
    let verbose = Arc::new(AtomicBool::new(cli.verbose));
    let ds4_mode = Arc::new(AtomicBool::new(emulation.is_ds4()));
    let status_requested = Arc::new(AtomicBool::new(false));

    let result = match mode {
        Mode::Server => run_streaming(&running, &verbose, None, Some(&status_requested), || {
            server::run_server(
                cli.bind.unwrap_or(Ipv4Addr::UNSPECIFIED),
                cli.port,
                Arc::clone(&running),
                Arc::clone(&verbose),
                Arc::clone(&status_requested),
            )
        }),
        Mode::Client => run_client_mode(
            cli.host,
            cli.port,
            &running,
            &verbose,
            &ds4_mode,
            &status_requested,
            cli.deadzone,
        ),
        Mode::Inspect => run_streaming(&running, &verbose, None, None, || {
            client::inspect_controllers(Arc::clone(&running), cli.deadzone)
        }),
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

    #[test]
    fn cli_ds4_flag_works_with_client_host_and_interactive_but_not_server() {
        let cli_default = Cli::try_parse_from(["padwarp"]).unwrap();
        assert!(!cli_default.ds4);

        let cli_interactive = Cli::try_parse_from(["padwarp", "--ds4"]).unwrap();
        assert!(cli_interactive.ds4);
        assert!(!cli_interactive.client);
        assert!(!cli_interactive.server);

        let cli_client = Cli::try_parse_from(["padwarp", "--client", "--ds4"]).unwrap();
        assert!(cli_client.client);
        assert!(cli_client.ds4);

        let cli_host =
            Cli::try_parse_from(["padwarp", "--host", "192.168.1.10", "--ds4"]).unwrap();
        assert_eq!(cli_host.host.as_deref(), Some("192.168.1.10"));
        assert!(cli_host.ds4);

        assert!(Cli::try_parse_from(["padwarp", "--server", "--ds4"]).is_err());
        assert!(Cli::try_parse_from(["padwarp", "--bind", "127.0.0.1", "--ds4"]).is_err());
    }

    #[test]
    fn cli_deadzone_and_inspect_flags_validate_bounds_and_conflicts() {
        let cli_dz = Cli::try_parse_from(["padwarp", "--client", "--deadzone", "12"]).unwrap();
        assert_eq!(cli_dz.deadzone, 12);
        assert!(Cli::try_parse_from(["padwarp", "--client", "--deadzone", "31"]).is_err());
        assert!(Cli::try_parse_from(["padwarp", "--server", "--deadzone", "10"]).is_err());

        let cli_inspect = Cli::try_parse_from(["padwarp", "--inspect", "--deadzone", "5"]).unwrap();
        assert!(cli_inspect.inspect);
        assert_eq!(cli_inspect.deadzone, 5);
        assert!(Cli::try_parse_from(["padwarp", "--inspect", "--server"]).is_err());
        assert!(Cli::try_parse_from(["padwarp", "--inspect", "--client"]).is_err());
        assert!(Cli::try_parse_from(["padwarp", "--inspect", "--ds4"]).is_err());
    }
}

use crate::log::{UdpTxMonitor, log_info, log_verbose, maybe_log_throttled};
use crate::protocol::{
    DecodeError, EmulationMode, GamepadState, ImuState, PROTOCOL_VERSION, Packet, RumbleState,
    format_buttons, is_newer_seq,
};
use crate::virtual_pad::{PadError, VirtualPad, VirtualPadBus};
use if_addrs::IfAddr;
use std::collections::{HashMap, HashSet};
use std::io;
use std::net::{Ipv4Addr, SocketAddr, UdpSocket};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

const PAD_TIMEOUT: Duration = Duration::from_secs(5);
const NEUTRALIZE_TIMEOUT: Duration = Duration::from_millis(600);
const CLEANUP_INTERVAL: Duration = Duration::from_millis(100);
const CREATE_RETRY_COOLDOWN: Duration = Duration::from_secs(2);
const DISCONNECT_GRACE: Duration = Duration::from_millis(500);
const RUMBLE_POLL_INTERVAL: Duration = Duration::from_millis(2);
const IDLE_READ_TIMEOUT: Duration = Duration::from_millis(50);
const RUMBLE_KEEPALIVE_INTERVAL: Duration = Duration::from_secs(1);
const ACK_INTERVAL: Duration = Duration::from_secs(1);
const WARN_LOG_COOLDOWN: Duration = Duration::from_secs(5);
const MAX_PADS: usize = 64;
const MAX_CONSECUTIVE_UPDATE_ERRORS: u32 = 5;
const RELEASES_URL: &str = "https://github.com/TheBrunoRM/padwarp/releases";

struct ActivePad<P = VirtualPad> {
    pad: P,
    mode: EmulationMode,
    last_seq: u16,
    applied_state: Option<(GamepadState, ImuState)>,
    last_seen: Instant,
    last_rumble: RumbleState,
    last_rumble_sent: Instant,
    neutralized: bool,
    consecutive_errors: u32,
}

trait PadDevice {
    fn update(&mut self, state: GamepadState, imu: ImuState) -> Result<(), PadError>;
}

impl PadDevice for VirtualPad {
    #[inline]
    fn update(&mut self, state: GamepadState, imu: ImuState) -> Result<(), PadError> {
        VirtualPad::update(self, state, imu)
    }
}

fn pad_label(mode: EmulationMode, controller_id: u8) -> String {
    format!("PadWarp {} #{controller_id}", mode.label())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SlotAction {
    IgnoredStale,
    Updated,
    Unchanged,
    TransientError,
    PermanentError { reset: bool },
    HotSwapped { from: EmulationMode, to: EmulationMode },
    Created { mode: EmulationMode },
}

#[allow(clippy::too_many_arguments)]
fn apply_incoming_state<P, F>(
    pads: &mut HashMap<(SocketAddr, u8), ActivePad<P>>,
    failed_creates: &mut HashMap<(SocketAddr, u8), Instant>,
    recently_disconnected: &mut HashMap<(SocketAddr, u8), (u16, Instant)>,
    key: (SocketAddr, u8),
    mode: EmulationMode,
    seq: u16,
    state: GamepadState,
    imu: ImuState,
    now: Instant,
    create_pad: F,
) -> Result<SlotAction, PadError>
where
    P: PadDevice,
    F: FnOnce(&str, EmulationMode) -> Result<P, PadError>,
{
    let mut swapped_from: Option<EmulationMode> = None;

    if let Some(active) = pads.get_mut(&key) {
        if !is_newer_seq(seq, active.last_seq) {
            return Ok(SlotAction::IgnoredStale);
        }
        if active.mode == mode {
            active.last_seq = seq;
            active.last_seen = now;
            active.neutralized = false;
            if active.applied_state == Some((state, imu)) {
                return Ok(SlotAction::Unchanged);
            }
            return match active.pad.update(state, imu) {
                Ok(()) => {
                    active.applied_state = Some((state, imu));
                    active.consecutive_errors = 0;
                    Ok(SlotAction::Updated)
                }
                Err(e) if e.transient => Ok(SlotAction::TransientError),
                Err(e) => {
                    active.consecutive_errors += 1;
                    let errors = active.consecutive_errors;
                    let reset = errors >= MAX_CONSECUTIVE_UPDATE_ERRORS;
                    if reset {
                        pads.remove(&key);
                        failed_creates.insert(key, now);
                    }
                    if errors == 1 || reset {
                        Err(e)
                    } else {
                        Ok(SlotAction::PermanentError { reset })
                    }
                }
            };
        }
        // Mode changed (e.g. user pressed [M] on the client): cleanly unplug the previous
        // virtual pad first so the OS sees the old device disappear before creating the new one.
        swapped_from = Some(active.mode);
        pads.remove(&key);
    } else if let Some(&(last_seq, disconnected_at)) = recently_disconnected.get(&key) {
        if is_stale_post_disconnect(seq, last_seq, disconnected_at, now) {
            return Ok(SlotAction::IgnoredStale);
        }
        recently_disconnected.remove(&key);
    }

    let label = pad_label(mode, key.1);
    match create_pad(&label, mode) {
        Ok(mut pad) => {
            failed_creates.remove(&key);
            let applied_state = pad.update(state, imu).ok().map(|()| (state, imu));
            pads.insert(
                key,
                ActivePad {
                    pad,
                    mode,
                    last_seq: seq,
                    applied_state,
                    last_seen: now,
                    last_rumble: RumbleState::default(),
                    last_rumble_sent: now,
                    neutralized: false,
                    consecutive_errors: 0,
                },
            );
            Ok(match swapped_from {
                Some(from) => SlotAction::HotSwapped { from, to: mode },
                None => SlotAction::Created { mode },
            })
        }
        Err(e) => {
            failed_creates.insert(key, now);
            Err(e)
        }
    }
}

fn neutralize_if_silent<P: PadDevice>(active: &mut ActivePad<P>, now: Instant) -> bool {
    let silence = now.duration_since(active.last_seen);
    if silence <= NEUTRALIZE_TIMEOUT || active.neutralized {
        return false;
    }
    let neutral = (GamepadState::default(), ImuState::default());
    if active.applied_state != Some(neutral) {
        match active.pad.update(neutral.0, neutral.1) {
            Ok(()) => {
                active.applied_state = Some(neutral);
                active.neutralized = true;
                true
            }
            Err(e) if e.transient => false,
            Err(_) => {
                active.neutralized = true;
                false
            }
        }
    } else {
        active.neutralized = true;
        false
    }
}

fn local_lan_ipv4s() -> Vec<Ipv4Addr> {
    let Ok(ifaces) = if_addrs::get_if_addrs() else {
        return Vec::new();
    };
    let mut ips: Vec<Ipv4Addr> = ifaces
        .into_iter()
        .filter(|iface| iface.is_oper_up() && !iface.is_loopback() && !iface.is_link_local())
        .filter_map(|iface| match iface.addr {
            IfAddr::V4(v4) => Some(v4.ip),
            IfAddr::V6(_) => None,
        })
        .collect();
    ips.sort();
    ips.dedup();
    ips
}

fn format_bind_error(bind_ip: Ipv4Addr, port: u16, e: &io::Error) -> String {
    match e.kind() {
        io::ErrorKind::AddrInUse => format!(
            "UDP {bind_ip}:{port} is already in use — is another padwarp server already running? Try --port <other>."
        ),
        io::ErrorKind::AddrNotAvailable => format!(
            "Cannot bind to {bind_ip}:{port} — that IPv4 address is not assigned to any local network interface."
        ),
        io::ErrorKind::PermissionDenied => format!(
            "Permission denied binding UDP {bind_ip}:{port}. Try a port above 1024 with --port <port>."
        ),
        _ => format!("Failed to bind UDP {bind_ip}:{port}: {e}"),
    }
}

fn bind_server_socket(
    bind_ip: Ipv4Addr,
    port: u16,
) -> Result<UdpSocket, Box<dyn std::error::Error>> {
    UdpSocket::bind((bind_ip, port)).map_err(|e| format_bind_error(bind_ip, port, &e).into())
}

fn is_stale_post_disconnect(
    seq: u16,
    last_seq: u16,
    disconnected_at: Instant,
    now: Instant,
) -> bool {
    now.duration_since(disconnected_at) < DISCONNECT_GRACE && !is_newer_seq(seq, last_seq)
}

fn should_send_ack(last_ack: Option<Instant>, now: Instant) -> bool {
    last_ack.is_none_or(|t| now.duration_since(t) >= ACK_INTERVAL)
}

fn maybe_send_ack(
    socket: &UdpSocket,
    client_last_ack: &mut HashMap<SocketAddr, Instant>,
    tx_monitor: &mut UdpTxMonitor,
    src: SocketAddr,
    now: Instant,
) {
    if should_send_ack(client_last_ack.get(&src).copied(), now) {
        tx_monitor.record_result(
            socket.send_to(&Packet::encode_ack(), src),
            WARN_LOG_COOLDOWN,
            "UDP ACK send error",
        );
        client_last_ack.insert(src, now);
    }
}

/// Logs the listening address(es) and usage hints for the given bind configuration.
fn log_listen_banner(bind_ip: Ipv4Addr, bound_port: u16, host_name: &str) {
    if !bind_ip.is_unspecified() {
        log_info(&format!(
            "[SERVER] Listening on UDP {bind_ip}:{bound_port} as \"{host_name}\""
        ));
        if bind_ip.is_loopback() {
            log_info(&format!(
                "[SERVER] Note: bound to loopback — only local clients (--host {bind_ip}) can connect."
            ));
        } else {
            #[cfg(target_os = "linux")]
            log_info(&format!(
                "[SERVER] Note: binding a specific IP on Linux may prevent global broadcast auto-discovery; connect directly with --host {bind_ip} if needed."
            ));
        }
        return;
    }

    let lan_ips = local_lan_ipv4s();
    if lan_ips.is_empty() {
        log_info(&format!(
            "[SERVER] Listening on UDP 0.0.0.0:{bound_port} as \"{host_name}\""
        ));
        return;
    }
    let ip_list = lan_ips
        .iter()
        .map(ToString::to_string)
        .collect::<Vec<_>>()
        .join(", ");
    log_info(&format!(
        "[SERVER] Listening on UDP 0.0.0.0:{bound_port} as \"{host_name}\" (LAN IP: {ip_list})"
    ));
}

type PadKey = (SocketAddr, u8);

/// Forwards a host rumble update to the owning client, or refreshes a continuous non-zero
/// rumble so client safety timers don't cut it short.
fn forward_pad_rumble(
    socket: &UdpSocket,
    verbose: &AtomicBool,
    tx_monitor: &mut UdpTxMonitor,
    key: PadKey,
    active: &mut ActivePad,
    now: Instant,
) {
    let (client_addr, controller_id) = key;

    let Some(rumble) = active.pad.poll_rumble() else {
        let rumble_active = active.last_rumble.large > 0 || active.last_rumble.small > 0;
        if rumble_active && now.duration_since(active.last_rumble_sent) >= RUMBLE_KEEPALIVE_INTERVAL
        {
            active.last_rumble_sent = now;
            let pkt = Packet::encode_rumble(controller_id, active.last_rumble);
            tx_monitor.record_result(
                socket.send_to(&pkt, client_addr),
                WARN_LOG_COOLDOWN,
                "UDP rumble send error",
            );
        }
        return;
    };

    active.last_rumble = rumble;
    active.last_rumble_sent = now;
    let pkt = Packet::encode_rumble(controller_id, rumble);
    tx_monitor.record_result(
        socket.send_to(&pkt, client_addr),
        WARN_LOG_COOLDOWN,
        "UDP rumble send error",
    );
    // Double-send rumble-off packets so motors never get stuck if UDP drops a packet
    if rumble.large == 0 && rumble.small == 0 {
        tx_monitor.record_result(
            socket.send_to(&pkt, client_addr),
            WARN_LOG_COOLDOWN,
            "UDP rumble send error",
        );
    }
    log_verbose!(
        verbose,
        "[RUMBLE TX] -> {client_addr} pad#{controller_id} large={} small={}",
        rumble.large,
        rumble.small
    );
}

struct Server {
    bus: VirtualPadBus,
    socket: UdpSocket,
    verbose: Arc<AtomicBool>,
    host_name: String,
    bind_ip: Ipv4Addr,
    bound_port: u16,
    offer_packet: Vec<u8>,
    pads: HashMap<PadKey, ActivePad>,
    failed_creates: HashMap<PadKey, Instant>,
    recently_disconnected: HashMap<PadKey, (u16, Instant)>,
    client_last_ack: HashMap<SocketAddr, Instant>,
    active_clients_buf: HashSet<SocketAddr>,
    expired_buf: Vec<PadKey>,
    bus_needs_reconnect: bool,
    rx_packets: u64,
    tx_monitor: UdpTxMonitor,
    last_recv_warn: Option<Instant>,
    last_mismatch_warn: Option<Instant>,
    last_limit_warn: Option<Instant>,
}

impl Server {
    fn log_status(&self, now: Instant) {
        log_info(&format!(
            "[STATUS] Server \"{}\" on UDP {}:{} | packets_rx={} | active_pads={}",
            self.host_name,
            self.bind_ip,
            self.bound_port,
            self.rx_packets,
            self.pads.len()
        ));
        if self.pads.is_empty() {
            log_info("  (no virtual pads connected yet)");
            return;
        }
        let mut entries: Vec<_> = self.pads.iter().collect();
        entries.sort_by_key(|&(&(addr, id), _)| (addr, id));
        for (&(addr, id), active) in entries {
            let age_ms = now.duration_since(active.last_seen).as_millis();
            let (st, _) = active.applied_state.unwrap_or_default();
            let btns = format_buttons(st.buttons);
            let neut = if active.neutralized { " [NEUTRALIZED]" } else { "" };
            log_info(&format!(
                "  pad#{id} ({}) from {addr} | seen {age_ms}ms ago{neut} | btn={btns} lt={} rt={} L=({},{}) R=({},{}) rumble=({},{})",
                active.mode.label(),
                st.lt,
                st.rt,
                st.lx,
                st.ly,
                st.rx,
                st.ry,
                active.last_rumble.large,
                active.last_rumble.small
            ));
        }
    }
    fn ack(&mut self, src: SocketAddr, now: Instant) {
        maybe_send_ack(
            &self.socket,
            &mut self.client_last_ack,
            &mut self.tx_monitor,
            src,
            now,
        );
    }

    fn handle_recv(&mut self, buf: &[u8], src: SocketAddr) {
        self.rx_packets = self.rx_packets.saturating_add(1);
        match Packet::decode_checked(buf) {
            Ok(Packet::Discover) => self.handle_discover(src),
            Ok(Packet::State {
                controller_id,
                seq,
                state,
            }) => self.handle_state(
                (src, controller_id),
                EmulationMode::Xbox360,
                seq,
                state,
                ImuState::default(),
            ),
            Ok(Packet::StateDs4 {
                controller_id,
                seq,
                state,
                imu,
            }) => self.handle_state((src, controller_id), EmulationMode::DualShock4, seq, state, imu),
            Ok(Packet::Disconnect { controller_id }) => {
                self.handle_disconnect((src, controller_id));
            }
            Ok(Packet::Offer { .. } | Packet::Rumble { .. } | Packet::Ack) => {}
            Err(DecodeError::VersionMismatch { found }) => maybe_log_throttled!(
                &mut self.last_mismatch_warn,
                WARN_LOG_COOLDOWN,
                "[WARN] Client {src} uses protocol v{found}, but this server uses v{PROTOCOL_VERSION}. Update both machines from {RELEASES_URL}"
            ),
            Err(DecodeError::Invalid) => {}
        }
    }

    fn handle_recv_error(&mut self, e: &io::Error) {
        // ConnectionReset (WSAECONNRESET / os error 10054) is a normal Winsock quirk on UDP
        // sockets when a previous peer closed its port (e.g. client exited mid-rumble).
        let benign = matches!(
            e.kind(),
            io::ErrorKind::WouldBlock
                | io::ErrorKind::TimedOut
                | io::ErrorKind::ConnectionReset
                | io::ErrorKind::Interrupted
        );
        if !benign {
            maybe_log_throttled!(
                &mut self.last_recv_warn,
                WARN_LOG_COOLDOWN,
                "[WARN] UDP recv error: {e}"
            );
        }
    }

    fn handle_discover(&mut self, src: SocketAddr) {
        self.tx_monitor.record_result(
            self.socket.send_to(&self.offer_packet, src),
            WARN_LOG_COOLDOWN,
            "UDP discovery offer send error",
        );
        log_verbose!(
            &self.verbose,
            "[DISCOVER] Replied to {src} with offer \"{}\"",
            self.host_name
        );
    }

    fn handle_disconnect(&mut self, key: PadKey) {
        self.failed_creates.remove(&key);
        let Some(active) = self.pads.remove(&key) else {
            return;
        };
        self.recently_disconnected
            .insert(key, (active.last_seq, Instant::now()));
        log_info(&format!(
            "[-] Virtual pad #{} unplugged (from {}, active: {})",
            key.1,
            key.0,
            self.pads.len()
        ));
    }

    fn handle_state(
        &mut self,
        key: PadKey,
        mode: EmulationMode,
        seq: u16,
        state: GamepadState,
        imu: ImuState,
    ) {
        let (src, controller_id) = key;
        let now = Instant::now();
        let is_existing_same_mode = self.pads.get(&key).is_some_and(|a| a.mode == mode);

        if !is_existing_same_mode {
            if !self.pads.contains_key(&key) {
                if self.pads.len() >= MAX_PADS {
                    maybe_log_throttled!(
                        &mut self.last_limit_warn,
                        WARN_LOG_COOLDOWN,
                        "[WARN] Maximum virtual pad limit ({MAX_PADS}) reached; ignoring pad #{controller_id} from {src}."
                    );
                    return;
                }
                if let Some(&failed_at) = self.failed_creates.get(&key)
                    && now.duration_since(failed_at) < CREATE_RETRY_COOLDOWN
                {
                    return;
                }
            }

            if !self.ensure_bus(key, now) {
                return;
            }
        }

        let bus = &self.bus;
        match apply_incoming_state(
            &mut self.pads,
            &mut self.failed_creates,
            &mut self.recently_disconnected,
            key,
            mode,
            seq,
            state,
            imu,
            now,
            |label, pad_mode| bus.create_pad(label, pad_mode),
        ) {
            Ok(SlotAction::IgnoredStale | SlotAction::PermanentError { .. }) => {}
            Ok(SlotAction::Unchanged | SlotAction::TransientError) => {
                self.ack(src, now);
            }
            Ok(SlotAction::Updated) => {
                self.ack(src, now);
                if mode.is_ds4() {
                    log_verbose!(
                        &self.verbose,
                        "[RX DS4] {src} pad#{controller_id} seq={seq} btn=0x{:04X} lt={} rt={} L=({},{}) R=({},{}) G=({},{},{}) A=({},{},{})",
                        state.buttons,
                        state.lt,
                        state.rt,
                        state.lx,
                        state.ly,
                        state.rx,
                        state.ry,
                        imu.gyro_x,
                        imu.gyro_y,
                        imu.gyro_z,
                        imu.accel_x,
                        imu.accel_y,
                        imu.accel_z
                    );
                } else {
                    log_verbose!(
                        &self.verbose,
                        "[RX] {src} pad#{controller_id} seq={seq} btn=0x{:04X} lt={} rt={} L=({},{}) R=({},{})",
                        state.buttons,
                        state.lt,
                        state.rt,
                        state.lx,
                        state.ly,
                        state.rx,
                        state.ry
                    );
                }
            }
            Ok(SlotAction::Created { mode: created_mode }) => {
                self.ack(src, now);
                log_info(&format!(
                    "[+] Virtual {} pad #{controller_id} plugged in (from {src}, active: {})",
                    created_mode.label(),
                    self.pads.len()
                ));
            }
            Ok(SlotAction::HotSwapped { from, to }) => {
                self.ack(src, now);
                log_info(&format!(
                    "[~] Virtual pad #{controller_id} switched {} -> {} (from {src}, active: {})",
                    from.label(),
                    to.label(),
                    self.pads.len()
                ));
            }
            Err(e) => {
                if is_existing_same_mode {
                    if self.pads.contains_key(&key) {
                        log_info(&format!(
                            "[WARN] Failed to update pad #{controller_id} ({src}): {e}"
                        ));
                    } else {
                        log_info(&format!(
                            "[WARN] Resetting virtual pad #{controller_id} ({src}) after {MAX_CONSECUTIVE_UPDATE_ERRORS} consecutive errors; will recreate."
                        ));
                        self.bus_needs_reconnect = true;
                    }
                } else {
                    self.bus_needs_reconnect = true;
                    log_info(&format!(
                        "[ERR] Could not create virtual {} pad #{controller_id}: {e}",
                        mode.label()
                    ));
                }
            }
        }
    }

    /// Reconnects the virtual gamepad bus if flagged; returns `false` if the driver is
    /// still unavailable (and records the failure so creation is retried after a cooldown).
    fn ensure_bus(&mut self, key: PadKey, now: Instant) -> bool {
        if !self.bus_needs_reconnect {
            return true;
        }
        match VirtualPadBus::connect() {
            Ok(new_bus) => {
                self.bus = new_bus;
                self.bus_needs_reconnect = false;
                log_info("[SERVER] Reconnected to virtual gamepad driver.");
                true
            }
            Err(e) => {
                self.failed_creates.insert(key, now);
                log_info(&format!("[ERR] Virtual gamepad driver unavailable: {e}"));
                false
            }
        }
    }

    /// Polls at 2 ms only while at least one pad is active so idle servers sleep 25x longer.
    /// Returns the timeout mode now in effect (unchanged if the socket call fails).
    fn adjust_read_timeout(&self, fast_read_timeout: bool) -> bool {
        let want_fast = !self.pads.is_empty();
        if want_fast == fast_read_timeout {
            return fast_read_timeout;
        }
        let timeout = if want_fast {
            RUMBLE_POLL_INTERVAL
        } else {
            IDLE_READ_TIMEOUT
        };
        match self.socket.set_read_timeout(Some(timeout)) {
            Ok(()) => want_fast,
            Err(_) => fast_read_timeout,
        }
    }

    fn forward_rumble(&mut self, now: Instant) {
        for (&key, active) in &mut self.pads {
            forward_pad_rumble(
                &self.socket,
                &self.verbose,
                &mut self.tx_monitor,
                key,
                active,
                now,
            );
        }
    }

    fn cleanup(&mut self, now: Instant) {
        self.failed_creates
            .retain(|_, failed_at| now.duration_since(*failed_at) < CREATE_RETRY_COOLDOWN);
        self.recently_disconnected
            .retain(|_, (_, disconnected_at)| {
                now.duration_since(*disconnected_at) < DISCONNECT_GRACE
            });

        self.expired_buf.clear();
        for (&key, active) in &mut self.pads {
            let silence = now.duration_since(active.last_seen);
            if silence > PAD_TIMEOUT {
                self.expired_buf.push(key);
            } else if neutralize_if_silent(active, now) {
                log_verbose!(
                    &self.verbose,
                    "[FAILSAFE] Neutralized {} pad #{} from {} after {}ms silence",
                    active.mode.label(),
                    key.1,
                    key.0,
                    silence.as_millis()
                );
            }
        }

        for key in self.expired_buf.drain(..) {
            self.pads.remove(&key);
            log_info(&format!(
                "[-] Virtual pad #{} timed out (from {}, active: {})",
                key.1,
                key.0,
                self.pads.len()
            ));
        }

        self.active_clients_buf.clear();
        self.active_clients_buf
            .extend(self.pads.keys().map(|&(src, _)| src));
        let active_clients = &self.active_clients_buf;
        self.client_last_ack
            .retain(|addr, _| active_clients.contains(addr));
    }
}

pub fn run_server(
    bind_ip: Ipv4Addr,
    port: u16,
    running: Arc<AtomicBool>,
    verbose: Arc<AtomicBool>,
    status_requested: Arc<AtomicBool>,
) -> Result<(), Box<dyn std::error::Error>> {
    let bus = VirtualPadBus::connect()?;
    let socket = bind_server_socket(bind_ip, port)?;
    socket.set_read_timeout(Some(IDLE_READ_TIMEOUT))?;
    let bound_port = socket.local_addr()?.port();

    let host_name = hostname::get()
        .ok()
        .and_then(|s| s.into_string().ok())
        .unwrap_or_else(|| "padwarp-server".to_string());

    log_listen_banner(bind_ip, bound_port, &host_name);
    log_info("[SERVER] Keys: [I] status | [V] toggle verbose logs | [Q] quit");

    let offer_packet = Packet::encode_offer(&host_name);
    let mut server = Server {
        bus,
        socket,
        verbose,
        host_name,
        bind_ip,
        bound_port,
        offer_packet,
        pads: HashMap::with_capacity(8),
        failed_creates: HashMap::with_capacity(4),
        recently_disconnected: HashMap::with_capacity(4),
        client_last_ack: HashMap::with_capacity(4),
        active_clients_buf: HashSet::with_capacity(8),
        expired_buf: Vec::with_capacity(4),
        bus_needs_reconnect: false,
        rx_packets: 0,
        tx_monitor: UdpTxMonitor::default(),
        last_recv_warn: None,
        last_mismatch_warn: None,
        last_limit_warn: None,
    };
    let mut fast_read_timeout = false;
    let mut buf = [0u8; 128];
    let mut last_cleanup = Instant::now();
    let mut last_rumble_poll = Instant::now();

    while running.load(Ordering::Relaxed) {
        if status_requested.swap(false, Ordering::Relaxed) {
            server.log_status(Instant::now());
        }
        match server.socket.recv_from(&mut buf) {
            Ok((len, src)) => server.handle_recv(buf.get(..len).unwrap_or(&[]), src),
            Err(e) => server.handle_recv_error(&e),
        }

        // Forward host rumble / force-feedback updates back to the owning client.
        let now = Instant::now();
        if !server.pads.is_empty() && now.duration_since(last_rumble_poll) >= RUMBLE_POLL_INTERVAL {
            last_rumble_poll = now;
            server.forward_rumble(now);
        }

        if last_cleanup.elapsed() >= CLEANUP_INTERVAL {
            let now = Instant::now();
            last_cleanup = now;
            server.cleanup(now);
        }

        fast_read_timeout = server.adjust_read_timeout(fast_read_timeout);
    }

    if !server.pads.is_empty() {
        log_info(&format!(
            "[SERVER] Unplugging {} virtual pad(s)...",
            server.pads.len()
        ));
        server.pads.clear();
    }
    log_info("[SERVER] Stopped.");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stale_post_disconnect_filters_only_old_packets_inside_grace_window() {
        let base = Instant::now();
        let within_grace = base + Duration::from_millis(100);
        let after_grace = base + DISCONNECT_GRACE;

        assert!(is_stale_post_disconnect(10, 10, base, within_grace));
        assert!(is_stale_post_disconnect(9, 10, base, within_grace));
        assert!(!is_stale_post_disconnect(11, 10, base, within_grace));
        assert!(is_stale_post_disconnect(u16::MAX, 0, base, within_grace));
        assert!(!is_stale_post_disconnect(0, u16::MAX, base, within_grace));
        assert!(!is_stale_post_disconnect(9, 10, base, after_grace));
    }

    #[test]
    fn should_send_ack_respects_interval() {
        let base = Instant::now();
        assert!(should_send_ack(None, base));
        assert!(!should_send_ack(
            Some(base),
            base + Duration::from_millis(500)
        ));
        assert!(!should_send_ack(
            Some(base),
            base + ACK_INTERVAL - Duration::from_millis(1)
        ));
        assert!(should_send_ack(Some(base), base + ACK_INTERVAL));
    }

    struct MockPad {
        mode: EmulationMode,
        updates: Vec<(GamepadState, ImuState)>,
    }

    impl PadDevice for MockPad {
        fn update(&mut self, state: GamepadState, imu: ImuState) -> Result<(), PadError> {
            self.updates.push((state, imu));
            Ok(())
        }
    }

    #[test]
    fn hotswaps_virtual_pad_between_xbox360_and_ds4() {
        let mut pads: HashMap<(SocketAddr, u8), ActivePad<MockPad>> = HashMap::new();
        let mut failed_creates = HashMap::new();
        let mut recently_disconnected = HashMap::new();
        let key = ("127.0.0.1:50000".parse().unwrap(), 0u8);
        let t0 = Instant::now();

        let state_x = GamepadState {
            buttons: crate::protocol::BTN_A,
            ..Default::default()
        };
        let action = apply_incoming_state(
            &mut pads,
            &mut failed_creates,
            &mut recently_disconnected,
            key,
            EmulationMode::Xbox360,
            1,
            state_x,
            ImuState::default(),
            t0,
            |_label, mode| Ok(MockPad { mode, updates: Vec::new() }),
        )
        .unwrap();
        assert_eq!(
            action,
            SlotAction::Created {
                mode: EmulationMode::Xbox360
            }
        );
        assert_eq!(pads[&key].pad.mode, EmulationMode::Xbox360);

        // Switch live to DualShock 4 with non-zero gyro/accel.
        let imu = ImuState {
            gyro_x: 320,
            gyro_y: -480,
            gyro_z: 160,
            accel_x: 100,
            accel_y: 8192,
            accel_z: -50,
        };
        let state_ds4 = GamepadState {
            buttons: crate::protocol::BTN_TOUCHPAD,
            ..Default::default()
        };
        let action = apply_incoming_state(
            &mut pads,
            &mut failed_creates,
            &mut recently_disconnected,
            key,
            EmulationMode::DualShock4,
            2,
            state_ds4,
            imu,
            t0 + Duration::from_millis(10),
            |_label, mode| Ok(MockPad { mode, updates: Vec::new() }),
        )
        .unwrap();
        assert_eq!(
            action,
            SlotAction::HotSwapped {
                from: EmulationMode::Xbox360,
                to: EmulationMode::DualShock4,
            }
        );
        assert_eq!(pads[&key].mode, EmulationMode::DualShock4);
        assert_eq!(pads[&key].pad.mode, EmulationMode::DualShock4);
        assert_eq!(pads[&key].pad.updates, vec![(state_ds4, imu)]);

        // A stale out-of-order Xbox 360 packet (seq=1) must NOT revert the hot-swap.
        let stale = apply_incoming_state(
            &mut pads,
            &mut failed_creates,
            &mut recently_disconnected,
            key,
            EmulationMode::Xbox360,
            1,
            state_x,
            ImuState::default(),
            t0 + Duration::from_millis(12),
            |_label, mode| Ok(MockPad { mode, updates: Vec::new() }),
        )
        .unwrap();
        assert_eq!(stale, SlotAction::IgnoredStale);
        assert_eq!(pads[&key].mode, EmulationMode::DualShock4);

        // Fail-safe neutralization at >600 ms silence zeroes both gamepad and gyro/accel.
        assert!(!neutralize_if_silent(
            pads.get_mut(&key).unwrap(),
            t0 + Duration::from_millis(610)
        ));
        assert!(neutralize_if_silent(
            pads.get_mut(&key).unwrap(),
            t0 + Duration::from_millis(611)
        ));
        assert_eq!(
            pads[&key].pad.updates.last(),
            Some(&(GamepadState::default(), ImuState::default()))
        );

        // Switch back to Xbox 360 with newer seq=3.
        let action_back = apply_incoming_state(
            &mut pads,
            &mut failed_creates,
            &mut recently_disconnected,
            key,
            EmulationMode::Xbox360,
            3,
            state_x,
            ImuState::default(),
            t0 + Duration::from_millis(700),
            |_label, mode| Ok(MockPad { mode, updates: Vec::new() }),
        )
        .unwrap();
        assert_eq!(
            action_back,
            SlotAction::HotSwapped {
                from: EmulationMode::DualShock4,
                to: EmulationMode::Xbox360,
            }
        );
        assert_eq!(pads[&key].mode, EmulationMode::Xbox360);
        assert_eq!(pads[&key].pad.mode, EmulationMode::Xbox360);
    }
}

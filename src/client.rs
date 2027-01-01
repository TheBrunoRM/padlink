use crate::log::{UdpTxMonitor, log_info, log_verbose, maybe_log_throttled};
use crate::protocol::*;
#[cfg(not(target_os = "windows"))]
use gilrs::ev::AxisOrBtn;
#[cfg(not(target_os = "windows"))]
use gilrs::ev::filter::{Filter, axis_dpad_to_button};
#[cfg(not(target_os = "windows"))]
use gilrs::ff::{BaseEffect, BaseEffectType, Effect, EffectBuilder, Repeat, Replay, Ticks};
#[cfg(not(target_os = "windows"))]
use gilrs::{
    Axis, Button, Event, EventType, Gamepad, GamepadId, Gilrs, GilrsBuilder, MappingSource,
};
use if_addrs::IfAddr;
use std::collections::{HashMap, HashSet};
use std::io;
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket};
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

const GAMECONTROLLERDB_FILENAME: &str = "gamecontrollerdb.txt";

/// Loads a user-provided SDL `gamecontrollerdb.txt` from either the directory containing the
/// `padwarp` binary or the current working directory. Returns `(display_path, contents)`.
pub(crate) fn load_local_gamecontrollerdb() -> Option<(String, String)> {
    let mut candidates: Vec<PathBuf> = Vec::with_capacity(2);
    if let Ok(exe) = std::env::current_exe()
        && let Some(dir) = exe.parent()
    {
        candidates.push(dir.join(GAMECONTROLLERDB_FILENAME));
    }
    candidates.push(PathBuf::from(GAMECONTROLLERDB_FILENAME));

    for path in candidates {
        if let Ok(contents) = std::fs::read_to_string(&path)
            && !contents.trim().is_empty()
        {
            return Some((path.display().to_string(), contents));
        }
    }
    None
}

const KEEPALIVE_INTERVAL: Duration = Duration::from_millis(40);
const MIN_ANALOG_INTERVAL: Duration = Duration::from_millis(2);
const DISCOVERY_WINDOW: Duration = Duration::from_millis(1000);
const DISCOVERY_SEND_INTERVAL: Duration = Duration::from_millis(250);
const EVENT_WAIT_TIMEOUT: Duration = Duration::from_millis(5);
#[cfg(not(target_os = "windows"))]
const MAX_EVENTS_PER_TICK: usize = 128;
const MAX_RX_PACKETS_PER_TICK: usize = 128;
#[cfg(not(target_os = "windows"))]
const RUMBLE_SAFETY_DURATION_MS: u32 = 2500;
const SERVER_UNREACHABLE_TIMEOUT: Duration = Duration::from_secs(3);
const WARN_LOG_COOLDOWN: Duration = Duration::from_secs(5);
const RELEASES_URL: &str = "https://github.com/TheBrunoRM/padwarp/releases";

#[cfg(any(target_os = "windows", test))]
const WINDOWS_POLL_INTERVAL: Duration = Duration::from_millis(1);
#[cfg(target_os = "windows")]
const DINPUT_ENUM_INTERVAL: Duration = Duration::from_millis(1500);
#[cfg(target_os = "windows")]
const XINPUT_TAG: &str = "[XInput]";
#[cfg(target_os = "windows")]
const DINPUT_TAG: &str = "[DirectInput]";
#[cfg(not(target_os = "windows"))]
const XINPUT_TAG: &str = "";

#[derive(Debug, Clone)]
pub struct DiscoveredServer {
    pub addr: SocketAddr,
    pub hostname: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum LocalPadKey {
    #[cfg(not(target_os = "windows"))]
    Gilrs(GamepadId),
    #[cfg(target_os = "windows")]
    XInput(u8),
    #[cfg(target_os = "windows")]
    DirectInput(crate::dinput::RawGuid),
}

struct TrackedPad {
    net_id: u8,
    seq: u16,
    name: String,
    backend_tag: &'static str,
    vid_pid: Option<(u16, u16)>,
    detail: String,
    last_state: GamepadState,
    last_imu: ImuState,
    last_mode: EmulationMode,
    last_sent: Instant,
    pending_analog: bool,
    last_rumble: RumbleState,
    #[cfg(not(target_os = "windows"))]
    rumble_effect: Option<Effect>,
}

#[derive(Clone, Copy)]
struct PadPollEntry {
    key: LocalPadKey,
    net_id: u8,
    vid_pid: Option<(u16, u16)>,
}

struct PadMeta<'a> {
    name: String,
    backend_tag: &'static str,
    vid_pid: Option<(u16, u16)>,
    detail: &'a str,
    verb: &'a str,
}

struct ClientSession<'a> {
    socket: &'a UdpSocket,
    tracked: HashMap<LocalPadKey, TrackedPad>,
    last_seq_by_net_id: [u16; 256],
    first_stream_at: Option<Instant>,
    deadzone: u8,
    tx_packets: u64,
    rx_packets: u64,
    verbose: &'a AtomicBool,
    tx_monitor: UdpTxMonitor,
}

impl<'a> ClientSession<'a> {
    fn new(socket: &'a UdpSocket, verbose: &'a AtomicBool, deadzone: u8) -> Self {
        Self {
            socket,
            tracked: HashMap::with_capacity(8),
            last_seq_by_net_id: [0u16; 256],
            first_stream_at: None,
            deadzone,
            tx_packets: 0,
            rx_packets: 0,
            verbose,
            tx_monitor: UdpTxMonitor::default(),
        }
    }

    fn log_status(
        &self,
        server_addr: SocketAddr,
        heartbeat: &HeartbeatState,
        mode: EmulationMode,
        imu_count: usize,
        now: Instant,
    ) {
        let link = match heartbeat.last_server_ack {
            Some(t) if !heartbeat.server_unreachable_warned => {
                format!(
                    "CONNECTED (last reply {:.1}s ago)",
                    now.duration_since(t).as_secs_f32()
                )
            }
            Some(t) => format!(
                "UNREACHABLE (last reply {:.1}s ago)",
                now.duration_since(t).as_secs_f32()
            ),
            None if heartbeat.server_unreachable_warned => "UNREACHABLE (no reply)".to_string(),
            None => "WAITING FOR SERVER REPLY".to_string(),
        };
        let imu_part = if mode.is_ds4() {
            format!(" | imu_sensors={imu_count}")
        } else {
            String::new()
        };
        log_info(&format!(
            "[STATUS] Client -> {server_addr} ({link}) | mode={} | deadzone={}% | tx={} rx={}{imu_part}",
            mode.label(),
            self.deadzone,
            self.tx_packets,
            self.rx_packets
        ));
        if self.tracked.is_empty() {
            log_info("  (no local controllers detected)");
            return;
        }
        let mut pads: Vec<&TrackedPad> = self.tracked.values().collect();
        pads.sort_by_key(|p| p.net_id);
        for pad in pads {
            let vp = pad
                .vid_pid
                .map_or_else(|| "n/a".to_string(), |(v, p)| format!("{v:04x}:{p:04x}"));
            let tag = if pad.backend_tag.is_empty() {
                ""
            } else {
                pad.backend_tag
            };
            let st = pad.last_state;
            let btns = format_buttons(st.buttons);
            log_info(&format!(
                "  pad#{} {tag} \"{}\" [vid:pid={vp}, {}] | btn={btns} lt={} rt={} L=({},{}) R=({},{}) rumble=({},{})",
                pad.net_id,
                pad.name,
                pad.detail,
                st.lt,
                st.rt,
                st.lx,
                st.ly,
                st.rx,
                st.ry,
                pad.last_rumble.large,
                pad.last_rumble.small
            ));
        }
    }

    fn vid_pid_ordinal_for_net_id(&self, net_id: u8, vid_pid: Option<(u16, u16)>) -> usize {
        let Some(vp) = vid_pid else {
            return 0;
        };
        self.tracked
            .values()
            .filter(|p| p.vid_pid == Some(vp) && p.net_id < net_id)
            .count()
    }

    fn register_pad(
        &mut self,
        key: LocalPadKey,
        meta: PadMeta<'_>,
        state: GamepadState,
        mode: EmulationMode,
        imu: ImuState,
    ) {
        if self.tracked.contains_key(&key) {
            return;
        }
        let Some(net_id) = next_free_net_id(self.tracked.values().map(|p| p.net_id)) else {
            return;
        };
        let seq = match self.last_seq_by_net_id.get_mut(usize::from(net_id)) {
            Some(slot) => {
                *slot = slot.wrapping_add(1);
                *slot
            }
            None => 1,
        };
        let state = apply_stick_deadzone(state, self.deadzone);
        if mode.is_ds4() {
            let pkt = Packet::encode_state_ds4(net_id, seq, state, imu);
            self.tx_monitor.record_result(
                self.socket.send(&pkt),
                WARN_LOG_COOLDOWN,
                "UDP state send error",
            );
        } else {
            let pkt = Packet::encode_state(net_id, seq, state);
            self.tx_monitor.record_result(
                self.socket.send(&pkt),
                WARN_LOG_COOLDOWN,
                "UDP state send error",
            );
        }
        self.tx_packets = self.tx_packets.saturating_add(1);
        self.first_stream_at.get_or_insert_with(Instant::now);
        if meta.backend_tag.is_empty() {
            log_info(&format!(
                "[+] Local pad #{net_id} {}: \"{}\" ({})",
                meta.verb, meta.name, meta.detail
            ));
        } else {
            log_info(&format!(
                "[+] Local pad #{net_id} {} {}: \"{}\" ({})",
                meta.backend_tag, meta.verb, meta.name, meta.detail
            ));
        }
        self.tracked.insert(
            key,
            TrackedPad {
                net_id,
                seq,
                name: meta.name,
                backend_tag: meta.backend_tag,
                vid_pid: meta.vid_pid,
                detail: meta.detail.to_string(),
                last_state: state,
                last_imu: imu,
                last_mode: mode,
                last_sent: Instant::now(),
                pending_analog: false,
                last_rumble: RumbleState::default(),
                #[cfg(not(target_os = "windows"))]
                rumble_effect: None,
            },
        );
    }

    fn disconnect_pad(&mut self, key: LocalPadKey) {
        let Some(pad) = self.tracked.remove(&key) else {
            return;
        };
        #[cfg(not(target_os = "windows"))]
        if let Some(effect) = pad.rumble_effect {
            let _ = effect.stop();
        }
        let pkt = Packet::encode_disconnect(pad.net_id);
        self.tx_monitor.record_result(
            self.socket.send(&pkt),
            WARN_LOG_COOLDOWN,
            "UDP disconnect send error",
        );
        self.tx_monitor.record_result(
            self.socket.send(&pkt),
            WARN_LOG_COOLDOWN,
            "UDP disconnect send error",
        );
        if pad.backend_tag.is_empty() {
            log_info(&format!(
                "[-] Local pad #{} disconnected: \"{}\"",
                pad.net_id, pad.name
            ));
        } else {
            log_info(&format!(
                "[-] Local pad #{} {} disconnected: \"{}\"",
                pad.net_id, pad.backend_tag, pad.name
            ));
        }
    }
}

/// Evaluates rate limiting / keepalive rules and sends a state packet in place
/// without heap allocation on the hot input path.
#[allow(clippy::too_many_arguments)]
fn send_pad_state(
    socket: &UdpSocket,
    pad: &mut TrackedPad,
    last_seq_by_net_id: &mut [u16; 256],
    tx_packets: &mut u64,
    tx_monitor: &mut UdpTxMonitor,
    verbose: &AtomicBool,
    deadzone: u8,
    mode: EmulationMode,
    new_state: GamepadState,
    new_imu: ImuState,
    now: Instant,
) {
    let new_state = apply_stick_deadzone(new_state, deadzone);
    let elapsed = now.duration_since(pad.last_sent);
    let mode_changed = mode != pad.last_mode;
    let imu_changed = mode.is_ds4() && new_imu != pad.last_imu;
    let state_changed = mode_changed || new_state != pad.last_state || imu_changed;
    let buttons_changed = mode_changed || new_state.buttons != pad.last_state.buttons;

    // Button transitions, mode switches, and keepalives always send immediately; analog/IMU-only
    // jitter is rate-limited so noisy sticks/gyros cannot flood UDP or wrap the 16-bit sequence
    // number, while `pending_analog` ensures the latest value flushes promptly at MIN_ANALOG_INTERVAL.
    let (should_send, pending_analog) = decide_state_send(state_changed, buttons_changed, elapsed);
    pad.pending_analog = pending_analog;

    if !should_send {
        return;
    }

    pad.seq = pad.seq.wrapping_add(1);
    if let Some(slot) = last_seq_by_net_id.get_mut(usize::from(pad.net_id)) {
        *slot = pad.seq;
    }
    if mode.is_ds4() {
        let pkt = Packet::encode_state_ds4(pad.net_id, pad.seq, new_state, new_imu);
        tx_monitor.record_result(socket.send(&pkt), WARN_LOG_COOLDOWN, "UDP state send error");
        *tx_packets = tx_packets.saturating_add(1);
        if buttons_changed {
            tx_monitor.record_result(socket.send(&pkt), WARN_LOG_COOLDOWN, "UDP state send error");
            *tx_packets = tx_packets.saturating_add(1);
        }
    } else {
        let pkt = Packet::encode_state(pad.net_id, pad.seq, new_state);
        tx_monitor.record_result(socket.send(&pkt), WARN_LOG_COOLDOWN, "UDP state send error");
        *tx_packets = tx_packets.saturating_add(1);
        // Redundant instant send on button edges so a dropped UDP packet never leaves a button stuck
        if buttons_changed {
            tx_monitor.record_result(socket.send(&pkt), WARN_LOG_COOLDOWN, "UDP state send error");
            *tx_packets = tx_packets.saturating_add(1);
        }
    }

    pad.last_state = new_state;
    pad.last_imu = new_imu;
    pad.last_mode = mode;
    pad.last_sent = now;

    if state_changed {
        if mode.is_ds4() {
            log_verbose!(
                verbose,
                "[TX DS4] pad#{} seq={} btn=0x{:04X} lt={} rt={} L=({},{}) R=({},{}) G=({},{},{}) A=({},{},{})",
                pad.net_id,
                pad.seq,
                new_state.buttons,
                new_state.lt,
                new_state.rt,
                new_state.lx,
                new_state.ly,
                new_state.rx,
                new_state.ry,
                new_imu.gyro_x,
                new_imu.gyro_y,
                new_imu.gyro_z,
                new_imu.accel_x,
                new_imu.accel_y,
                new_imu.accel_z
            );
        } else {
            log_verbose!(
                verbose,
                "[TX] pad#{} seq={} btn=0x{:04X} lt={} rt={} L=({},{}) R=({},{})",
                pad.net_id,
                pad.seq,
                new_state.buttons,
                new_state.lt,
                new_state.rt,
                new_state.lx,
                new_state.ly,
                new_state.rx,
                new_state.ry
            );
        }
    }
}

/// Returns `255.255.255.255:port` plus directed subnet broadcast addresses for all active
/// non-loopback IPv4 interfaces. On Windows machines with multiple adapters (Wi-Fi, Ethernet,
/// WSL2, Docker, VPNs), limited broadcast (`255.255.255.255`) only leaves the single lowest-metric
/// interface, so directed subnet broadcasts ensure LAN servers are still discovered.
fn subnet_broadcast(ip: Ipv4Addr, netmask: Ipv4Addr) -> Option<Ipv4Addr> {
    let mask = u32::from(netmask);
    if mask == u32::MAX || mask == 0 {
        return None;
    }
    Some(Ipv4Addr::from(u32::from(ip) | !mask))
}

/// Returns the usable IPv4 broadcast address of an active, non-loopback interface, if any.
fn iface_broadcast_addr(iface: &if_addrs::Interface) -> Option<Ipv4Addr> {
    if !iface.is_oper_up() || iface.is_loopback() || iface.is_link_local() {
        return None;
    }
    let IfAddr::V4(v4) = &iface.addr else {
        return None;
    };
    let bcast = v4
        .broadcast
        .or_else(|| subnet_broadcast(v4.ip, v4.netmask))?;
    (!bcast.is_unspecified() && !bcast.is_loopback()).then_some(bcast)
}

fn broadcast_targets(port: u16) -> Vec<SocketAddr> {
    let ifaces = if_addrs::get_if_addrs().unwrap_or_default();
    let mut targets = HashSet::with_capacity(ifaces.len().saturating_add(1));
    targets.insert(SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::BROADCAST, port)));

    targets.extend(
        ifaces
            .iter()
            .filter_map(iface_broadcast_addr)
            .map(|ip| SocketAddr::V4(SocketAddrV4::new(ip, port))),
    );

    targets.into_iter().collect()
}

fn send_discovery(
    socket: &UdpSocket,
    targets: &[SocketAddr],
    pkt: &[u8],
    tx_monitor: &mut UdpTxMonitor,
) {
    for &addr in targets {
        tx_monitor.record_result(
            socket.send_to(pkt, addr),
            WARN_LOG_COOLDOWN,
            "UDP discovery send error",
        );
    }
}

/// Handles one datagram received during discovery: records new servers and warns once per
/// peer about protocol version mismatches.
fn process_discovery_reply(
    datagram: &[u8],
    src: SocketAddr,
    seen: &mut HashSet<SocketAddr>,
    mismatch_warned: &mut HashSet<SocketAddr>,
    found: &mut Vec<DiscoveredServer>,
) {
    match Packet::decode_checked(datagram) {
        Ok(Packet::Offer { hostname }) if seen.insert(src) => {
            found.push(DiscoveredServer {
                addr: src,
                hostname,
            });
        }
        Err(DecodeError::VersionMismatch { found: server_ver }) if mismatch_warned.insert(src) => {
            log_info(&format!(
                "[WARN] Server at {src} uses protocol v{server_ver}, but this client uses v{PROTOCOL_VERSION}. Update both machines from {RELEASES_URL}"
            ));
        }
        _ => {}
    }
}

pub fn discover_servers(port: u16) -> io::Result<Vec<DiscoveredServer>> {
    let socket = UdpSocket::bind("0.0.0.0:0")?;
    socket.set_broadcast(true)?;
    socket.set_read_timeout(Some(Duration::from_millis(100)))?;

    let targets = broadcast_targets(port);
    let discover_pkt = Packet::encode_discover();

    let mut seen = HashSet::new();
    let mut mismatch_warned = HashSet::new();
    let mut found = Vec::new();
    let start = Instant::now();
    let mut last_send: Option<Instant> = None;
    let mut tx_monitor = UdpTxMonitor::default();
    let mut buf = [0u8; 128];

    while start.elapsed() < DISCOVERY_WINDOW {
        if last_send.is_none_or(|t| t.elapsed() >= DISCOVERY_SEND_INTERVAL) {
            send_discovery(&socket, &targets, &discover_pkt, &mut tx_monitor);
            last_send = Some(Instant::now());
        }

        // Receive errors (timeouts, connection resets) are expected and simply ignored.
        let Ok((len, src)) = socket.recv_from(&mut buf) else {
            continue;
        };
        let Some(datagram) = buf.get(..len) else {
            continue;
        };
        process_discovery_reply(datagram, src, &mut seen, &mut mismatch_warned, &mut found);
    }

    if found.is_empty() {
        let target_list = targets
            .iter()
            .map(ToString::to_string)
            .collect::<Vec<_>>()
            .join(", ");
        log_info(&format!("[DISCOVER] Probed broadcast targets: {target_list}"));
        log_info(&format!(
            "[DISCOVER] Tip: verify padwarp --server is running, UDP port {port} is allowed in firewall, and both devices are on the same LAN subnet (or press [M] for manual IP)."
        ));
    }

    found.sort_by(|a, b| {
        a.hostname
            .cmp(&b.hostname)
            .then_with(|| a.addr.cmp(&b.addr))
    });
    Ok(found)
}

fn next_free_net_id(used_ids: impl IntoIterator<Item = u8>) -> Option<u8> {
    let mut used = [false; 256];
    for id in used_ids {
        if let Some(slot) = used.get_mut(usize::from(id)) {
            *slot = true;
        }
    }
    used.iter().position(|&in_use| !in_use).map(|id| id as u8)
}

/// Decides whether to send a state packet now and whether an analog-only change
/// should be deferred until `MIN_ANALOG_INTERVAL` elapses (instead of waiting
/// up to `KEEPALIVE_INTERVAL`).
#[inline]
fn decide_state_send(
    state_changed: bool,
    buttons_changed: bool,
    elapsed: Duration,
) -> (bool, bool) {
    let needs_keepalive = elapsed >= KEEPALIVE_INTERVAL;
    let should_send =
        buttons_changed || needs_keepalive || (state_changed && elapsed >= MIN_ANALOG_INTERVAL);
    let pending_analog = !should_send && state_changed;
    (should_send, pending_analog)
}

/// Bounds the loop wait timeout so deferred analog updates flush promptly at
/// `MIN_ANALOG_INTERVAL` while keeping polled devices responsive at `base_timeout`.
fn compute_event_wait_timeout(
    base_timeout: Duration,
    pending_elapsed: impl IntoIterator<Item = Duration>,
) -> Option<Duration> {
    let mut timeout = base_timeout;
    for elapsed in pending_elapsed {
        timeout = timeout.min(MIN_ANALOG_INTERVAL.saturating_sub(elapsed));
    }
    if timeout.is_zero() {
        None
    } else {
        Some(timeout)
    }
}

#[cfg(any(not(target_os = "windows"), test))]
#[inline]
fn f32_to_i16(val: f32) -> i16 {
    if !val.is_finite() {
        return 0;
    }
    let clamped = val.clamp(-1.0, 1.0);
    if clamped >= 0.0 {
        (clamped * 32767.0).round() as i16
    } else {
        (clamped * 32768.0).round() as i16
    }
}

#[cfg(any(not(target_os = "windows"), test))]
#[inline]
fn finite_or_zero(val: f32) -> f32 {
    if val.is_finite() { val } else { 0.0 }
}

/// Converts a `gilrs` analog axis value (`-1.0..=1.0`, as produced for `Axis::LeftZ` /
/// `Axis::RightZ`) into a `0.0..=1.0` trigger value. Non-finite values map to `0.0` so
/// broken drivers never bias triggers to 50%.
#[cfg(any(not(target_os = "windows"), test))]
#[inline]
fn axis_trigger_to_unit(val: f32) -> f32 {
    if !val.is_finite() {
        return 0.0;
    }
    ((val + 1.0) * 0.5).clamp(0.0, 1.0)
}

#[cfg(any(target_os = "linux", test))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FallbackEvdevBtn {
    Mask(u16),
    LeftTrigger,
    RightTrigger,
}

/// Decodes a `gilrs::ev::Code::into_u32()` value on Linux into `(evdev_type, evdev_code)`.
#[cfg(any(target_os = "linux", test))]
#[inline]
fn decode_linux_evdev_code(raw: u32) -> (u16, u16) {
    ((raw >> 16) as u16, (raw & 0xFFFF) as u16)
}

/// Generic fallback button mapping for unmapped Linux evdev controllers (`MappingSource::None`):
/// supports both standard `BTN_GAMEPAD` (`0x130..=0x13e`) and classic 12-button PS2-style USB
/// `BTN_JOYSTICK` (`0x120..=0x12c`) layouts used by DragonRise, Twin USB, and generic clones.
#[cfg(any(target_os = "linux", test))]
fn fallback_linux_evdev_button(ev_code: u16) -> Option<FallbackEvdevBtn> {
    use FallbackEvdevBtn::{LeftTrigger, Mask, RightTrigger};
    match ev_code {
        // Standard Linux BTN_GAMEPAD (0x130..=0x13e)
        0x130 => Some(Mask(BTN_A)),
        0x131 => Some(Mask(BTN_B)),
        0x133 => Some(Mask(BTN_Y)),
        0x134 => Some(Mask(BTN_X)),
        0x136 => Some(Mask(BTN_LB)),
        0x137 => Some(Mask(BTN_RB)),
        0x138 => Some(LeftTrigger),
        0x139 => Some(RightTrigger),
        0x13a => Some(Mask(BTN_BACK)),
        0x13b => Some(Mask(BTN_START)),
        0x13c => Some(Mask(BTN_GUIDE)),
        0x13d => Some(Mask(BTN_LS)),
        0x13e => Some(Mask(BTN_RS)),
        // Classic 12-button generic USB joystick (BTN_TRIGGER..BTN_BASE6, 0x120..=0x12c)
        0x120 => Some(Mask(BTN_Y)),
        0x121 => Some(Mask(BTN_B)),
        0x122 => Some(Mask(BTN_A)),
        0x123 => Some(Mask(BTN_X)),
        0x124 => Some(Mask(BTN_LB)),
        0x125 => Some(Mask(BTN_RB)),
        0x126 => Some(LeftTrigger),
        0x127 => Some(RightTrigger),
        0x128 => Some(Mask(BTN_BACK)),
        0x129 => Some(Mask(BTN_START)),
        0x12a => Some(Mask(BTN_LS)),
        0x12b => Some(Mask(BTN_RS)),
        0x12c => Some(Mask(BTN_GUIDE)),
        _ => None,
    }
}

#[cfg(not(target_os = "windows"))]
fn format_uuid_hex(uuid: [u8; 16]) -> String {
    use std::fmt::Write;
    let mut out = String::with_capacity(32);
    for b in uuid {
        let _ = write!(out, "{b:02x}");
    }
    out
}

/// Maps a pressed gilrs digital button to its protocol `BTN_*` bit (`0` if unmapped).
#[cfg(not(target_os = "windows"))]
fn gilrs_button_mask(btn: Button) -> u16 {
    match btn {
        Button::South => BTN_A,
        Button::East => BTN_B,
        Button::West => BTN_X,
        Button::North => BTN_Y,
        Button::LeftTrigger => BTN_LB,
        Button::RightTrigger => BTN_RB,
        Button::Select => BTN_BACK,
        Button::Start => BTN_START,
        Button::Mode => BTN_GUIDE,
        Button::LeftThumb => BTN_LS,
        Button::RightThumb => BTN_RS,
        Button::DPadUp => BTN_DPAD_UP,
        Button::DPadDown => BTN_DPAD_DOWN,
        Button::DPadLeft => BTN_DPAD_LEFT,
        Button::DPadRight => BTN_DPAD_RIGHT,
        _ => 0,
    }
}

#[cfg(not(target_os = "windows"))]
fn read_gamepad_state(gamepad: &Gamepad<'_>) -> GamepadState {
    let mut buttons: u16 = 0;
    let mut lt_f: f32 = 0.0;
    let mut rt_f: f32 = 0.0;
    let mut lx_f: f32 = 0.0;
    let mut ly_f: f32 = 0.0;
    let mut rx_f: f32 = 0.0;
    let mut ry_f: f32 = 0.0;
    let mut dpad_x: f32 = 0.0;
    let mut dpad_y: f32 = 0.0;

    for (code, data) in gamepad.state().buttons() {
        if let Some(AxisOrBtn::Btn(btn)) = gamepad.axis_or_btn_name(code) {
            match btn {
                Button::LeftTrigger2 => lt_f = lt_f.max(finite_or_zero(data.value())),
                Button::RightTrigger2 => rt_f = rt_f.max(finite_or_zero(data.value())),
                _ if data.is_pressed() => buttons |= gilrs_button_mask(btn),
                _ => {}
            }
            continue;
        }
        #[cfg(target_os = "linux")]
        if data.is_pressed() {
            let (kind, ev_code) = decode_linux_evdev_code(code.into_u32());
            if kind == 1
                && let Some(fb) = fallback_linux_evdev_button(ev_code)
            {
                match fb {
                    FallbackEvdevBtn::Mask(mask) => buttons |= mask,
                    FallbackEvdevBtn::LeftTrigger => lt_f = 1.0,
                    FallbackEvdevBtn::RightTrigger => rt_f = 1.0,
                }
            }
        }
    }

    // Also query D-Pad buttons via `is_pressed` so synthetic codes inserted by `axis_dpad_to_button`
    // on controllers without explicit D-Pad button mappings are still picked up.
    if gamepad.is_pressed(Button::DPadUp) {
        buttons |= BTN_DPAD_UP;
    }
    if gamepad.is_pressed(Button::DPadDown) {
        buttons |= BTN_DPAD_DOWN;
    }
    if gamepad.is_pressed(Button::DPadLeft) {
        buttons |= BTN_DPAD_LEFT;
    }
    if gamepad.is_pressed(Button::DPadRight) {
        buttons |= BTN_DPAD_RIGHT;
    }

    #[cfg(target_os = "linux")]
    let mut unmapped_has_rx_ry = false;
    #[cfg(target_os = "linux")]
    for (code, _) in gamepad.state().axes() {
        if gamepad.axis_or_btn_name(code).is_none() {
            let (kind, ev_code) = decode_linux_evdev_code(code.into_u32());
            if kind == 3 && matches!(ev_code, 3 | 4) {
                unmapped_has_rx_ry = true;
                break;
            }
        }
    }

    for (code, data) in gamepad.state().axes() {
        let v = finite_or_zero(data.value());
        if let Some(AxisOrBtn::Axis(axis)) = gamepad.axis_or_btn_name(code) {
            match axis {
                Axis::LeftStickX => lx_f = v,
                Axis::LeftStickY => ly_f = v,
                Axis::RightStickX => rx_f = v,
                Axis::RightStickY => ry_f = v,
                Axis::LeftZ => lt_f = lt_f.max(axis_trigger_to_unit(data.value())),
                Axis::RightZ => rt_f = rt_f.max(axis_trigger_to_unit(data.value())),
                Axis::DPadX => dpad_x = v,
                Axis::DPadY => dpad_y = v,
                _ => {}
            }
            continue;
        }
        #[cfg(target_os = "linux")]
        {
            let (kind, ev_code) = decode_linux_evdev_code(code.into_u32());
            if kind == 3 {
                // Linux evdev ABS_Y / ABS_RY / ABS_RZ / ABS_HAT0Y are down-positive; negate to match
                // padwarp's XInput up-positive convention.
                match ev_code {
                    0 => lx_f = v,  // ABS_X
                    1 => ly_f = -v, // ABS_Y
                    2 => {
                        // ABS_Z: right stick X on 4-axis generic pads, or LT on 6-axis pads
                        if unmapped_has_rx_ry {
                            lt_f = lt_f.max(axis_trigger_to_unit(data.value()));
                        } else {
                            rx_f = v;
                        }
                    }
                    3 => rx_f = v,  // ABS_RX
                    4 => ry_f = -v, // ABS_RY
                    5 => {
                        // ABS_RZ: right stick Y on 4-axis generic pads, or RT on 6-axis pads
                        if unmapped_has_rx_ry {
                            rt_f = rt_f.max(axis_trigger_to_unit(data.value()));
                        } else {
                            ry_f = -v;
                        }
                    }
                    16 => dpad_x = v,  // ABS_HAT0X
                    17 => dpad_y = -v, // ABS_HAT0Y
                    _ => {}
                }
            }
        }
    }

    if dpad_x < -0.5 {
        buttons |= BTN_DPAD_LEFT;
    }
    if dpad_x > 0.5 {
        buttons |= BTN_DPAD_RIGHT;
    }
    if dpad_y > 0.5 {
        buttons |= BTN_DPAD_UP;
    }
    if dpad_y < -0.5 {
        buttons |= BTN_DPAD_DOWN;
    }

    GamepadState {
        buttons,
        lt: (lt_f.clamp(0.0, 1.0) * 255.0).round() as u8,
        rt: (rt_f.clamp(0.0, 1.0) * 255.0).round() as u8,
        lx: f32_to_i16(lx_f),
        ly: f32_to_i16(ly_f),
        rx: f32_to_i16(rx_f),
        ry: f32_to_i16(ry_f),
    }
}

#[cfg(not(target_os = "windows"))]
fn apply_rumble(gilrs: &mut Gilrs, gid: GamepadId, pad: &mut TrackedPad, rumble: RumbleState) {
    // Keepalive refresh for an unchanged non-zero rumble: reset its play timer in place with zero gap.
    if rumble == pad.last_rumble
        && (rumble.large > 0 || rumble.small > 0)
        && let Some(ref effect) = pad.rumble_effect
    {
        let _ = effect.play();
        return;
    }

    if let Some(prev) = pad.rumble_effect.take() {
        let _ = prev.stop();
    }
    pad.last_rumble = rumble;

    if rumble.large == 0 && rumble.small == 0 {
        return;
    }

    if !gilrs.gamepad(gid).is_ff_supported() {
        return;
    }

    let duration = Ticks::from_ms(RUMBLE_SAFETY_DURATION_MS);
    let mut builder = EffectBuilder::new();
    builder.gamepads(&[gid]).repeat(Repeat::For(duration));

    if rumble.large > 0 {
        builder.add_effect(BaseEffect {
            kind: BaseEffectType::Strong {
                magnitude: u16::from(rumble.large) * 257,
            },
            scheduling: Replay {
                play_for: duration,
                ..Default::default()
            },
            ..Default::default()
        });
    }

    if rumble.small > 0 {
        builder.add_effect(BaseEffect {
            kind: BaseEffectType::Weak {
                magnitude: u16::from(rumble.small) * 257,
            },
            scheduling: Replay {
                play_for: duration,
                ..Default::default()
            },
            ..Default::default()
        });
    }

    if let Ok(effect) = builder.finish(gilrs) {
        let _ = effect.play();
        pad.rumble_effect = Some(effect);
    }
}

#[cfg(not(target_os = "windows"))]
fn next_event_filtered(gilrs: &mut Gilrs, mut blocking_timeout: Option<Duration>) -> Option<Event> {
    for _ in 0..MAX_EVENTS_PER_TICK {
        let raw = match blocking_timeout.take() {
            Some(timeout) => gilrs.next_event_blocking(Some(timeout)),
            None => gilrs.next_event(),
        };
        let ev = raw.filter_ev(&axis_dpad_to_button, gilrs)?;
        if ev.is_dropped() {
            continue;
        }
        gilrs.update(&ev);
        return Some(ev);
    }
    None
}

/// Returns `true` for discrete button and D-pad transitions that must be flushed
/// immediately rather than coalesced across a drained event batch, preserving fast
/// fighting-game motion inputs (e.g. quarter-circle forward).
#[cfg(not(target_os = "windows"))]
#[inline]
fn is_discrete_event(event: &EventType) -> bool {
    matches!(
        event,
        EventType::ButtonPressed(..)
            | EventType::ButtonReleased(..)
            | EventType::AxisChanged(Axis::DPadX | Axis::DPadY, ..)
    )
}

#[cfg(target_os = "linux")]
fn check_linux_input_permissions() {
    let Ok(entries) = std::fs::read_dir("/dev/input") else {
        return;
    };
    let mut found_event_nodes = 0usize;
    let mut readable = 0usize;
    let mut permission_denied = 0usize;
    for entry in entries.flatten() {
        let name = entry.file_name();
        let Some(name_str) = name.to_str() else {
            continue;
        };
        if !name_str.starts_with("event") {
            continue;
        }
        found_event_nodes += 1;
        match std::fs::File::open(entry.path()) {
            Ok(_) => readable += 1,
            Err(e) if e.kind() == io::ErrorKind::PermissionDenied => permission_denied += 1,
            Err(_) => {}
        }
    }
    if found_event_nodes > 0 && readable == 0 && permission_denied > 0 {
        log_info(
            "[WARN] Cannot read /dev/input/event* (permission denied). Add your user to the 'input' group: sudo usermod -aG input $USER (then log out and back in).",
        );
    }
}

fn log_waiting_hint() {
    #[cfg(target_os = "windows")]
    log_info(
        "[CLIENT] No controllers detected yet. Waiting for XInput or DirectInput USB/Bluetooth gamepads...",
    );
    #[cfg(target_os = "linux")]
    {
        check_linux_input_permissions();
        log_info(
            "[CLIENT] No controllers plugged in yet. Waiting for USB/Bluetooth gamepads... (Tip: ensure read access to /dev/input/event*)",
        );
    }
    #[cfg(not(any(target_os = "windows", target_os = "linux")))]
    log_info("[CLIENT] No controllers plugged in yet. Waiting for USB/Bluetooth gamepads...");
}

struct HeartbeatState {
    started_at: Instant,
    last_server_ack: Option<Instant>,
    ever_connected: bool,
    server_unreachable_warned: bool,
    last_mismatch_warn: Option<Instant>,
}

impl HeartbeatState {
    fn new() -> Self {
        Self {
            started_at: Instant::now(),
            last_server_ack: None,
            ever_connected: false,
            server_unreachable_warned: false,
            last_mismatch_warn: None,
        }
    }

    fn mark_connected(&mut self, server_addr: SocketAddr, hostname: Option<&str>, now: Instant) {
        self.last_server_ack = Some(now);
        if !self.ever_connected || self.server_unreachable_warned {
            self.ever_connected = true;
            self.server_unreachable_warned = false;
            match hostname {
                Some(name) => log_info(&format!(
                    "[CLIENT] Connected to server \"{name}\" ({server_addr})"
                )),
                None => log_info(&format!("[CLIENT] Connected to server {server_addr}")),
            }
        }
    }

    fn check_unreachable(
        &mut self,
        server_addr: SocketAddr,
        tracked_empty: bool,
        first_stream_at: Option<Instant>,
        now: Instant,
    ) {
        if self.server_unreachable_warned {
            return;
        }
        let ref_time = if tracked_empty {
            // Even before any controller is plugged in, warn if the initial startup probe
            // got no response so firewall/IP problems are caught immediately.
            if self.ever_connected {
                return;
            }
            self.started_at
        } else {
            let Some(t) = self.last_server_ack.or(first_stream_at) else {
                return;
            };
            t
        };
        if now.duration_since(ref_time) < SERVER_UNREACHABLE_TIMEOUT {
            return;
        }
        self.server_unreachable_warned = true;
        log_info(&format!(
            "[WARN] No response from server {server_addr} — verify the server is running and UDP port {} is allowed in firewall.",
            server_addr.port()
        ));
    }

    fn reset_if_idle(&mut self, session: &mut ClientSession<'_>) {
        if session.tracked.is_empty() {
            session.first_stream_at = None;
            if self.ever_connected {
                self.server_unreachable_warned = false;
            }
        }
    }
}

fn warn_protocol_mismatch(heartbeat: &mut HeartbeatState, found: u8) {
    maybe_log_throttled!(
        &mut heartbeat.last_mismatch_warn,
        WARN_LOG_COOLDOWN,
        "[WARN] Server uses protocol v{found}, but this client uses v{PROTOCOL_VERSION}. Update both machines from {RELEASES_URL}"
    );
}

fn handle_rumble_packet(
    session: &mut ClientSession<'_>,
    controller_id: u8,
    rumble: RumbleState,
    now: Instant,
    on_rumble: &mut impl FnMut(LocalPadKey, &mut TrackedPad, RumbleState, Instant),
) {
    let Some((&key, pad)) = session
        .tracked
        .iter_mut()
        .find(|(_, p)| p.net_id == controller_id)
    else {
        return;
    };
    let changed = rumble != pad.last_rumble;
    on_rumble(key, pad, rumble, now);
    if !changed {
        return;
    }
    log_verbose!(
        session.verbose,
        "[RUMBLE RX] pad#{controller_id} large={} small={}",
        rumble.large,
        rumble.small
    );
}

fn drain_server_packets(
    server_addr: SocketAddr,
    session: &mut ClientSession<'_>,
    heartbeat: &mut HeartbeatState,
    rx_buf: &mut [u8; 64],
    mut on_rumble: impl FnMut(LocalPadKey, &mut TrackedPad, RumbleState, Instant),
) {
    for _ in 0..MAX_RX_PACKETS_PER_TICK {
        // WouldBlock / TimedOut / ConnectionReset mean "nothing more to read"; any other
        // error also ends this tick's drain.
        let Ok(len) = session.socket.recv(rx_buf) else {
            break;
        };
        let Some(pkt) = rx_buf.get(..len) else {
            continue;
        };
        session.rx_packets = session.rx_packets.saturating_add(1);
        match Packet::decode_checked(pkt) {
            Ok(Packet::Offer { hostname }) => {
                heartbeat.mark_connected(server_addr, Some(&hostname), Instant::now());
            }
            Ok(Packet::Ack) => heartbeat.mark_connected(server_addr, None, Instant::now()),
            Ok(Packet::Rumble {
                controller_id,
                rumble,
            }) => {
                let now = Instant::now();
                heartbeat.mark_connected(server_addr, None, now);
                handle_rumble_packet(session, controller_id, rumble, now, &mut on_rumble);
            }
            Err(DecodeError::VersionMismatch { found }) => {
                warn_protocol_mismatch(heartbeat, found);
            }
            _ => {}
        }
    }
}

#[cfg(target_os = "windows")]
fn register_dinput_devices(
    di: &mut crate::dinput::DirectInputManager,
    imu_mgr: &mut crate::imu::ImuManager,
    session: &mut ClientSession<'_>,
    mode: EmulationMode,
    verb: &str,
) {
    let diff = di.enumerate();
    for removed_guid in diff.removed {
        session.disconnect_pad(LocalPadKey::DirectInput(removed_guid));
    }
    if !diff.added.is_empty() && mode.is_ds4() {
        imu_mgr.request_rescan();
        imu_mgr.poll(Instant::now());
    }
    for added in diff.added {
        let mut initial_state = match di.poll_device(added.guid) {
            crate::dinput::PollOutcome::State(s) => s,
            crate::dinput::PollOutcome::TransientSkip => GamepadState::default(),
            crate::dinput::PollOutcome::Disconnected => continue,
        };
        let vid_pid = Some(added.vid_pid);
        let reading = if mode.is_ds4() {
            let ordinal = session
                .tracked
                .values()
                .filter(|p| p.vid_pid == vid_pid)
                .count();
            imu_mgr.reading_for(vid_pid, ordinal)
        } else {
            crate::imu::ImuReading::default()
        };
        if reading.touchpad_click {
            initial_state.buttons |= BTN_TOUCHPAD;
        }
        let (vid, pid) = added.vid_pid;
        let detail = match added.profile {
            Some(ref p) => format!(
                "vid:pid={vid:04x}:{pid:04x}, axes={}, povs={}, rumble: no, profile: \"{p}\"",
                added.axis_count, added.pov_count
            ),
            None => format!(
                "vid:pid={vid:04x}:{pid:04x}, axes={}, povs={}, rumble: no, profile: generic, guid={}",
                added.axis_count, added.pov_count, added.sdl_guid
            ),
        };
        let is_generic = added.profile.is_none();
        session.register_pad(
            LocalPadKey::DirectInput(added.guid),
            PadMeta {
                name: added.name,
                backend_tag: DINPUT_TAG,
                vid_pid,
                detail: &detail,
                verb,
            },
            initial_state,
            mode,
            reading.imu,
        );
        if is_generic {
            log_info(
                "[INFO] Using generic PS2-style fallback mapping. If buttons are swapped, run `padwarp --inspect` and add an SDL mapping to gamecontrollerdb.txt next to padwarp.",
            );
        }
    }
}

#[cfg(target_os = "windows")]
fn send_or_register_xinput_pad(
    session: &mut ClientSession<'_>,
    key: LocalPadKey,
    slot: u8,
    mode: EmulationMode,
    state: GamepadState,
    now: Instant,
    verb: &str,
) {
    let Some(pad) = session.tracked.get_mut(&key) else {
        session.register_pad(
            key,
            PadMeta {
                name: format!("Xbox Controller #{}", slot.saturating_add(1)),
                backend_tag: XINPUT_TAG,
                vid_pid: None,
                detail: "rumble: yes",
                verb,
            },
            state,
            mode,
            ImuState::default(),
        );
        return;
    };
    send_pad_state(
        session.socket,
        pad,
        &mut session.last_seq_by_net_id,
        &mut session.tx_packets,
        &mut session.tx_monitor,
        session.verbose,
        session.deadzone,
        mode,
        state,
        ImuState::default(),
        now,
    );
}

#[cfg(target_os = "windows")]
fn poll_xinput_devices(
    xinput: &mut crate::xinput::XInputManager,
    session: &mut ClientSession<'_>,
    mode: EmulationMode,
    now: Instant,
    verb: &str,
    force_rescan: bool,
) {
    let polls = xinput.poll_slots(now, force_rescan);
    for (idx, outcome) in polls.into_iter().enumerate() {
        let slot = idx as u8;
        let key = LocalPadKey::XInput(slot);
        match outcome {
            crate::xinput::SlotPoll::Connected(state) => {
                send_or_register_xinput_pad(session, key, slot, mode, state, now, verb);
            }
            crate::xinput::SlotPoll::Disconnected => {
                session.disconnect_pad(key);
            }
            crate::xinput::SlotPoll::Skipped => {}
        }
    }
}

/// Routes a server rumble request to the XInput or DirectInput backend owning the pad.
#[cfg(target_os = "windows")]
fn apply_windows_rumble(
    key: LocalPadKey,
    pad: &mut TrackedPad,
    rumble: RumbleState,
    now: Instant,
    xinput: &mut crate::xinput::XInputManager,
    dinput: &mut Option<crate::dinput::DirectInputManager>,
) {
    pad.last_rumble = rumble;
    match key {
        LocalPadKey::XInput(slot) => xinput.set_rumble(slot, rumble, now),
        LocalPadKey::DirectInput(guid) => {
            if let Some(di) = dinput {
                di.set_rumble(guid, rumble);
            }
        }
    }
}

/// Resets the tracked rumble state of XInput pads whose safety timer just expired.
#[cfg(target_os = "windows")]
fn clear_expired_rumble(session: &mut ClientSession<'_>, expired: impl IntoIterator<Item = bool>) {
    let expired_slots = expired
        .into_iter()
        .enumerate()
        .filter_map(|(idx, is_expired)| is_expired.then_some(idx as u8));
    for slot in expired_slots {
        if let Some(pad) = session.tracked.get_mut(&LocalPadKey::XInput(slot)) {
            pad.last_rumble = RumbleState::default();
        }
    }
}

#[cfg(target_os = "windows")]
#[allow(clippy::too_many_arguments)]
fn poll_dinput_devices(
    di: &mut crate::dinput::DirectInputManager,
    imu_mgr: &crate::imu::ImuManager,
    session: &mut ClientSession<'_>,
    mode: EmulationMode,
    poll_entries: &mut Vec<PadPollEntry>,
    disconnected: &mut Vec<LocalPadKey>,
    now: Instant,
) {
    disconnected.clear();
    poll_entries.clear();
    poll_entries.extend(session.tracked.iter().filter_map(|(&key, p)| match key {
        LocalPadKey::DirectInput(_) => Some(PadPollEntry {
            key,
            net_id: p.net_id,
            vid_pid: p.vid_pid,
        }),
        LocalPadKey::XInput(_) => None,
    }));

    for entry in poll_entries.iter().copied() {
        let LocalPadKey::DirectInput(guid) = entry.key else {
            continue;
        };
        let reading = if mode.is_ds4() {
            let ordinal = session.vid_pid_ordinal_for_net_id(entry.net_id, entry.vid_pid);
            imu_mgr.reading_for(entry.vid_pid, ordinal)
        } else {
            crate::imu::ImuReading::default()
        };
        let Some(pad) = session.tracked.get_mut(&entry.key) else {
            continue;
        };
        match di.poll_device(guid) {
            crate::dinput::PollOutcome::State(mut new_state) => {
                if reading.touchpad_click {
                    new_state.buttons |= BTN_TOUCHPAD;
                }
                send_pad_state(
                    session.socket,
                    pad,
                    &mut session.last_seq_by_net_id,
                    &mut session.tx_packets,
                    &mut session.tx_monitor,
                    session.verbose,
                    session.deadzone,
                    mode,
                    new_state,
                    reading.imu,
                    now,
                );
            }
            crate::dinput::PollOutcome::Disconnected => disconnected.push(entry.key),
            crate::dinput::PollOutcome::TransientSkip => pad.pending_analog = false,
        }
    }
    for key in disconnected.drain(..) {
        session.disconnect_pad(key);
    }
}

/// Advances an absolute tick deadline and sleeps only for the remaining budget,
/// avoiding cumulative drift from relative sleeps. Resets the deadline on stalls so
/// the loop never burst-spins through missed ticks.
#[cfg(target_os = "windows")]
fn sleep_until_next_tick(next_tick: &mut Instant, session: &ClientSession<'_>) {
    let step = if session.tracked.is_empty() {
        EVENT_WAIT_TIMEOUT
    } else {
        WINDOWS_POLL_INTERVAL
    };
    *next_tick += step;
    let loop_now = Instant::now();
    if *next_tick <= loop_now {
        *next_tick = loop_now;
        return;
    }
    let remaining = next_tick.duration_since(loop_now);
    let wait_timeout = compute_event_wait_timeout(
        remaining,
        session
            .tracked
            .values()
            .filter(|p| p.pending_analog)
            .map(|p| loop_now.duration_since(p.last_sent)),
    );
    if let Some(timeout) = wait_timeout {
        thread::sleep(timeout);
    }
}

#[cfg(target_os = "windows")]
#[allow(clippy::too_many_arguments)]
fn run_client_windows(
    server_addr: SocketAddr,
    socket: &UdpSocket,
    running: &Arc<AtomicBool>,
    verbose: &Arc<AtomicBool>,
    ds4_mode: &Arc<AtomicBool>,
    status_requested: &Arc<AtomicBool>,
    deadzone: u8,
) {
    let mut xinput = crate::xinput::XInputManager::new();
    let mut dinput = match crate::dinput::DirectInputManager::new() {
        Ok(mgr) => Some(mgr),
        Err(e) => {
            log_info(&format!(
                "[WARN] DirectInput8 unavailable ({e}); continuing with XInput only."
            ));
            None
        }
    };
    let mut imu_mgr = crate::imu::ImuManager::new();

    let mut session = ClientSession::new(socket, verbose, deadzone);
    let mut heartbeat = HeartbeatState::new();
    let mut rx_buf = [0u8; 64];
    let mut disconnected_buf: Vec<LocalPadKey> = Vec::with_capacity(4);
    let mut poll_entries_buf: Vec<PadPollEntry> = Vec::with_capacity(8);
    let mut prev_mode = EmulationMode::from_ds4_flag(ds4_mode.load(Ordering::Relaxed));

    if prev_mode.is_ds4() {
        imu_mgr.poll(Instant::now());
    }

    poll_xinput_devices(
        &mut xinput,
        &mut session,
        prev_mode,
        Instant::now(),
        "detected",
        true,
    );

    let mut last_dinput_enum = Instant::now();
    if let Some(ref mut di) = dinput {
        register_dinput_devices(di, &mut imu_mgr, &mut session, prev_mode, "detected");
        last_dinput_enum = Instant::now();
    }

    if session.tracked.is_empty() {
        log_waiting_hint();
    }

    let mut next_tick = Instant::now();
    while running.load(Ordering::Relaxed) {
        let current_mode = EmulationMode::from_ds4_flag(ds4_mode.load(Ordering::Relaxed));
        if current_mode != prev_mode {
            if current_mode.is_ds4() {
                imu_mgr.request_rescan();
            } else {
                imu_mgr.clear();
            }
            prev_mode = current_mode;
        }
        if status_requested.swap(false, Ordering::Relaxed) {
            session.log_status(
                server_addr,
                &heartbeat,
                current_mode,
                imu_mgr.active_count(),
                Instant::now(),
            );
        }
        sleep_until_next_tick(&mut next_tick, &session);

        if let Some(ref mut di) = dinput
            && last_dinput_enum.elapsed() >= DINPUT_ENUM_INTERVAL
        {
            register_dinput_devices(di, &mut imu_mgr, &mut session, current_mode, "connected");
            last_dinput_enum = Instant::now();
        }

        drain_server_packets(
            server_addr,
            &mut session,
            &mut heartbeat,
            &mut rx_buf,
            |key, pad, rumble, now| {
                apply_windows_rumble(key, pad, rumble, now, &mut xinput, &mut dinput);
            },
        );

        let now = Instant::now();
        if current_mode.is_ds4() {
            imu_mgr.poll(now);
        }
        heartbeat.check_unreachable(
            server_addr,
            session.tracked.is_empty(),
            session.first_stream_at,
            now,
        );

        clear_expired_rumble(&mut session, xinput.tick_rumble_safety(now));

        poll_xinput_devices(&mut xinput, &mut session, current_mode, now, "connected", false);

        if let Some(ref mut di) = dinput {
            poll_dinput_devices(
                di,
                &imu_mgr,
                &mut session,
                current_mode,
                &mut poll_entries_buf,
                &mut disconnected_buf,
                now,
            );
        }

        heartbeat.reset_if_idle(&mut session);
    }

    xinput.stop_all_rumble();
    for pad in session.tracked.values() {
        let pkt = Packet::encode_disconnect(pad.net_id);
        session.tx_monitor.record_result(
            socket.send(&pkt),
            WARN_LOG_COOLDOWN,
            "UDP disconnect send error",
        );
        session.tx_monitor.record_result(
            socket.send(&pkt),
            WARN_LOG_COOLDOWN,
            "UDP disconnect send error",
        );
    }
}

/// Formats a concise detail string for a gilrs gamepad (VID:PID, rumble, mapping source).
#[cfg(not(target_os = "windows"))]
fn gilrs_pad_detail(gamepad: &Gamepad<'_>) -> (String, bool) {
    let rumble = if gamepad.is_ff_supported() {
        "rumble: yes"
    } else {
        "rumble: no"
    };
    let vp = match gamepad.vendor_id().zip(gamepad.product_id()) {
        Some((v, p)) => format!("vid:pid={v:04x}:{p:04x}, "),
        None => String::new(),
    };
    let (map_label, is_unmapped) = match gamepad.mapping_source() {
        MappingSource::SdlMappings => ("mapping: SDL", false),
        MappingSource::Driver => ("mapping: driver", false),
        MappingSource::None => ("mapping: generic-fallback", true),
    };
    if is_unmapped {
        let uuid = format_uuid_hex(gamepad.uuid());
        (format!("{vp}{rumble}, {map_label}, guid={uuid}"), true)
    } else {
        (format!("{vp}{rumble}, {map_label}"), false)
    }
}

#[cfg(not(target_os = "windows"))]
fn build_gilrs() -> Result<Gilrs, Box<dyn std::error::Error>> {
    // Disable gilrs's default deadzone and jitter filters so raw analog inputs reach the host PC
    // untouched; we keep only `axis_dpad_to_button`.
    let mut builder = GilrsBuilder::new()
        .with_default_filters(false)
        .set_update_state(false);
    if let Some((path_label, contents)) = load_local_gamecontrollerdb() {
        log_info(&format!(
            "[MAPPINGS] Loaded custom SDL controller mappings from {path_label}"
        ));
        builder = builder.add_mappings(&contents);
    }
    Ok(builder
        .build()
        .map_err(|e| format!("Failed to initialize gamepad input (gilrs): {e}"))?)
}

/// Registers a gilrs gamepad with the session (no-op if it is already tracked).
#[cfg(not(target_os = "windows"))]
fn register_gilrs_pad(
    gilrs: &Gilrs,
    imu_mgr: &mut crate::imu::ImuManager,
    session: &mut ClientSession<'_>,
    id: GamepadId,
    mode: EmulationMode,
    verb: &str,
) {
    let key = LocalPadKey::Gilrs(id);
    if session.tracked.contains_key(&key) {
        return;
    }
    if mode.is_ds4() {
        imu_mgr.request_rescan();
        imu_mgr.poll(Instant::now());
    }
    let gamepad = gilrs.gamepad(id);
    let mut state = read_gamepad_state(&gamepad);
    let vid_pid = gamepad.vendor_id().zip(gamepad.product_id());
    let reading = if mode.is_ds4() {
        let ordinal = session
            .tracked
            .values()
            .filter(|p| p.vid_pid == vid_pid)
            .count();
        imu_mgr.reading_for(vid_pid, ordinal)
    } else {
        crate::imu::ImuReading::default()
    };
    if reading.touchpad_click {
        state.buttons |= BTN_TOUCHPAD;
    }
    let (detail, is_unmapped) = gilrs_pad_detail(&gamepad);
    session.register_pad(
        key,
        PadMeta {
            name: gamepad.name().to_string(),
            backend_tag: XINPUT_TAG,
            vid_pid,
            detail: &detail,
            verb,
        },
        state,
        mode,
        reading.imu,
    );
    if is_unmapped {
        log_info(
            "[INFO] Controller has no SDL mapping; using generic evdev fallback. If buttons are swapped, run `padwarp --inspect` and add an SDL mapping to gamecontrollerdb.txt next to padwarp.",
        );
    }
}

/// Dispatches one gilrs event. Discrete button/D-pad transitions are sent immediately so
/// fast motion inputs are never coalesced; analog changes are batched via `dirty_ids`.
#[cfg(not(target_os = "windows"))]
#[allow(clippy::too_many_arguments)]
fn handle_gilrs_event(
    gilrs: &Gilrs,
    imu_mgr: &mut crate::imu::ImuManager,
    session: &mut ClientSession<'_>,
    dirty_ids: &mut HashSet<GamepadId>,
    id: GamepadId,
    event: EventType,
    mode: EmulationMode,
) {
    match event {
        EventType::Connected => register_gilrs_pad(gilrs, imu_mgr, session, id, mode, "connected"),
        EventType::Disconnected => session.disconnect_pad(LocalPadKey::Gilrs(id)),
        _ if !is_discrete_event(&event) => {
            dirty_ids.insert(id);
        }
        _ => {
            dirty_ids.remove(&id);
            let key = LocalPadKey::Gilrs(id);
            let Some((net_id, vid_pid)) = session.tracked.get(&key).map(|p| (p.net_id, p.vid_pid))
            else {
                return;
            };
            let reading = if mode.is_ds4() {
                let ordinal = session.vid_pid_ordinal_for_net_id(net_id, vid_pid);
                imu_mgr.reading_for(vid_pid, ordinal)
            } else {
                crate::imu::ImuReading::default()
            };
            let Some(pad) = session.tracked.get_mut(&key) else {
                return;
            };
            let mut new_state = read_gamepad_state(&gilrs.gamepad(id));
            if reading.touchpad_click {
                new_state.buttons |= BTN_TOUCHPAD;
            }
            send_pad_state(
                session.socket,
                pad,
                &mut session.last_seq_by_net_id,
                &mut session.tx_packets,
                &mut session.tx_monitor,
                session.verbose,
                session.deadzone,
                mode,
                new_state,
                reading.imu,
                Instant::now(),
            );
        }
    }
}

/// Waits up to `wait_timeout` for the first gilrs event, then drains a bounded batch so
/// defective hardware or noisy accelerometers can never starve rumble, keepalives, or quit.
#[cfg(not(target_os = "windows"))]
fn drain_gilrs_events(
    gilrs: &mut Gilrs,
    imu_mgr: &mut crate::imu::ImuManager,
    session: &mut ClientSession<'_>,
    dirty_ids: &mut HashSet<GamepadId>,
    mode: EmulationMode,
    wait_timeout: Option<Duration>,
) {
    let mut next_ev = next_event_filtered(gilrs, wait_timeout);
    let mut events_this_tick = 0usize;
    while let Some(Event { id, event, .. }) = next_ev {
        handle_gilrs_event(gilrs, imu_mgr, session, dirty_ids, id, event, mode);
        events_this_tick = events_this_tick.saturating_add(1);
        if events_this_tick >= MAX_EVENTS_PER_TICK {
            break;
        }
        next_ev = next_event_filtered(gilrs, None);
    }
}

/// Sends state for every pad that is dirty, changed mode/IMU, has a deferred analog update,
/// or is due a keepalive.
#[cfg(not(target_os = "windows"))]
#[allow(clippy::too_many_arguments)]
fn flush_gilrs_pads(
    gilrs: &Gilrs,
    imu_mgr: &crate::imu::ImuManager,
    session: &mut ClientSession<'_>,
    dirty_ids: &HashSet<GamepadId>,
    poll_entries: &mut Vec<PadPollEntry>,
    mode: EmulationMode,
    now: Instant,
) {
    poll_entries.clear();
    poll_entries.extend(session.tracked.iter().map(|(&key, p)| PadPollEntry {
        key,
        net_id: p.net_id,
        vid_pid: p.vid_pid,
    }));

    for entry in poll_entries.iter().copied() {
        let LocalPadKey::Gilrs(gid) = entry.key;
        let reading = if mode.is_ds4() {
            let ordinal = session.vid_pid_ordinal_for_net_id(entry.net_id, entry.vid_pid);
            imu_mgr.reading_for(entry.vid_pid, ordinal)
        } else {
            crate::imu::ImuReading::default()
        };
        let Some(pad) = session.tracked.get_mut(&entry.key) else {
            continue;
        };
        let mode_changed = mode != pad.last_mode;
        let imu_changed = mode.is_ds4()
            && (reading.imu != pad.last_imu
                || reading.touchpad_click != ((pad.last_state.buttons & BTN_TOUCHPAD) != 0));
        let is_dirty = dirty_ids.contains(&gid) || pad.pending_analog || mode_changed || imu_changed;
        let needs_keepalive = now.duration_since(pad.last_sent) >= KEEPALIVE_INTERVAL;
        if !is_dirty && !needs_keepalive {
            continue;
        }
        let mut new_state = read_gamepad_state(&gilrs.gamepad(gid));
        if reading.touchpad_click {
            new_state.buttons |= BTN_TOUCHPAD;
        }
        send_pad_state(
            session.socket,
            pad,
            &mut session.last_seq_by_net_id,
            &mut session.tx_packets,
            &mut session.tx_monitor,
            session.verbose,
            session.deadzone,
            mode,
            new_state,
            reading.imu,
            now,
        );
    }
}

#[cfg(not(target_os = "windows"))]
#[allow(clippy::too_many_arguments)]
fn run_client_gilrs(
    server_addr: SocketAddr,
    socket: &UdpSocket,
    running: &Arc<AtomicBool>,
    verbose: &Arc<AtomicBool>,
    ds4_mode: &Arc<AtomicBool>,
    status_requested: &Arc<AtomicBool>,
    deadzone: u8,
) -> Result<(), Box<dyn std::error::Error>> {
    let mut gilrs = build_gilrs()?;

    let mut imu_mgr = crate::imu::ImuManager::new();
    let mut session = ClientSession::new(socket, verbose, deadzone);
    let mut heartbeat = HeartbeatState::new();
    let mut rx_buf = [0u8; 64];
    let mut prev_mode = EmulationMode::from_ds4_flag(ds4_mode.load(Ordering::Relaxed));

    if prev_mode.is_ds4() {
        imu_mgr.poll(Instant::now());
    }

    let initial_ids: Vec<GamepadId> = gilrs.gamepads().map(|(gid, _)| gid).collect();
    for gid in initial_ids {
        register_gilrs_pad(&gilrs, &mut imu_mgr, &mut session, gid, prev_mode, "detected");
    }

    if session.tracked.is_empty() {
        log_waiting_hint();
    }

    let mut dirty_ids: HashSet<GamepadId> = HashSet::with_capacity(8);
    let mut silently_gone: Vec<LocalPadKey> = Vec::with_capacity(4);
    let mut poll_entries_buf: Vec<PadPollEntry> = Vec::with_capacity(8);

    while running.load(Ordering::Relaxed) {
        dirty_ids.clear();
        let current_mode = EmulationMode::from_ds4_flag(ds4_mode.load(Ordering::Relaxed));
        if current_mode != prev_mode {
            if current_mode.is_ds4() {
                imu_mgr.request_rescan();
            } else {
                imu_mgr.clear();
            }
            prev_mode = current_mode;
        }
        if status_requested.swap(false, Ordering::Relaxed) {
            session.log_status(
                server_addr,
                &heartbeat,
                current_mode,
                imu_mgr.active_count(),
                Instant::now(),
            );
        }

        // Block briefly waiting for the first input event (wakes instantly on event arrival via
        // epoll), then drain a bounded batch so defective hardware or noisy accelerometers can
        // never starve rumble, keepalives, or quit.
        let loop_now = Instant::now();
        let base_timeout = if current_mode.is_ds4() && imu_mgr.has_devices() {
            MIN_ANALOG_INTERVAL
        } else {
            EVENT_WAIT_TIMEOUT
        };
        let wait_timeout = compute_event_wait_timeout(
            base_timeout,
            session
                .tracked
                .values()
                .filter(|p| p.pending_analog)
                .map(|p| loop_now.duration_since(p.last_sent)),
        );
        drain_gilrs_events(
            &mut gilrs,
            &mut imu_mgr,
            &mut session,
            &mut dirty_ids,
            current_mode,
            wait_timeout,
        );

        drain_server_packets(
            server_addr,
            &mut session,
            &mut heartbeat,
            &mut rx_buf,
            |key, pad, rumble, _now| {
                let LocalPadKey::Gilrs(gid) = key;
                apply_rumble(&mut gilrs, gid, pad, rumble);
            },
        );

        let now = Instant::now();
        if current_mode.is_ds4() {
            imu_mgr.poll(now);
        }
        heartbeat.check_unreachable(
            server_addr,
            session.tracked.is_empty(),
            session.first_stream_at,
            now,
        );

        silently_gone.clear();
        silently_gone.extend(session.tracked.keys().copied().filter(|key| {
            let LocalPadKey::Gilrs(gid) = *key;
            !gilrs.gamepad(gid).is_connected()
        }));
        for key in silently_gone.drain(..) {
            session.disconnect_pad(key);
        }

        flush_gilrs_pads(
            &gilrs,
            &imu_mgr,
            &mut session,
            &dirty_ids,
            &mut poll_entries_buf,
            current_mode,
            now,
        );

        heartbeat.reset_if_idle(&mut session);
    }

    let mut had_rumble = false;
    for pad in session.tracked.values_mut() {
        if let Some(effect) = pad.rumble_effect.take() {
            let _ = effect.stop();
            had_rumble = true;
        }
        let pkt = Packet::encode_disconnect(pad.net_id);
        session.tx_monitor.record_result(
            socket.send(&pkt),
            WARN_LOG_COOLDOWN,
            "UDP disconnect send error",
        );
        session.tx_monitor.record_result(
            socket.send(&pkt),
            WARN_LOG_COOLDOWN,
            "UDP disconnect send error",
        );
    }
    // Give gilrs's 50 ms FF background thread one tick to send motor-off (0, 0) to hardware
    if had_rumble {
        thread::sleep(Duration::from_millis(60));
    }
    Ok(())
}

pub fn run_client(
    server_addr: SocketAddr,
    running: Arc<AtomicBool>,
    verbose: Arc<AtomicBool>,
    ds4_mode: Arc<AtomicBool>,
    status_requested: Arc<AtomicBool>,
    deadzone: u8,
) -> Result<(), Box<dyn std::error::Error>> {
    if !server_addr.is_ipv4() {
        return Err(format!(
            "IPv6 address {server_addr} is not supported yet. Please specify an IPv4 address or hostname."
        )
        .into());
    }

    let socket = UdpSocket::bind("0.0.0.0:0")?;
    socket
        .connect(server_addr)
        .map_err(|e| format!("Failed to connect UDP socket to {server_addr}: {e}"))?;
    socket.set_nonblocking(true)?;

    // Send an immediate reachability probe so `--host` / manual IP verifies the server
    // right away even if no controllers are plugged in yet.
    if let Err(e) = socket.send(&Packet::encode_discover()) {
        log_verbose!(
            &verbose,
            "[CLIENT] Initial reachability probe to {server_addr} failed: {e}"
        );
    }

    let initial_mode = EmulationMode::from_ds4_flag(ds4_mode.load(Ordering::Relaxed));
    let dz_note = if deadzone > 0 {
        format!(", deadzone: {deadzone}%")
    } else {
        String::new()
    };
    log_info(&format!(
        "[CLIENT] Streaming gamepads to {server_addr} (mode: {}{dz_note})",
        initial_mode.label()
    ));
    log_info(
        "[CLIENT] Keys: [I] status | [M] toggle Xbox 360 / DualShock 4 | [V] toggle verbose logs | [Q] quit",
    );

    #[cfg(target_os = "windows")]
    run_client_windows(
        server_addr,
        &socket,
        &running,
        &verbose,
        &ds4_mode,
        &status_requested,
        deadzone,
    );

    #[cfg(not(target_os = "windows"))]
    run_client_gilrs(
        server_addr,
        &socket,
        &running,
        &verbose,
        &ds4_mode,
        &status_requested,
        deadzone,
    )?;

    log_info("[CLIENT] Stopped.");
    Ok(())
}

/// Returns `true` when `next` differs meaningfully from `prev` for `--inspect` output,
/// suppressing tiny resting stick jitter (< 5% of full range) so button presses stay readable.
fn inspect_state_changed(prev: GamepadState, next: GamepadState) -> bool {
    const STICK_DEADBAND: i32 = 1600;
    const TRIGGER_DEADBAND: i32 = 8;
    prev.buttons != next.buttons
        || (i32::from(prev.lt) - i32::from(next.lt)).abs() >= TRIGGER_DEADBAND
        || (i32::from(prev.rt) - i32::from(next.rt)).abs() >= TRIGGER_DEADBAND
        || (i32::from(prev.lx) - i32::from(next.lx)).abs() >= STICK_DEADBAND
        || (i32::from(prev.ly) - i32::from(next.ly)).abs() >= STICK_DEADBAND
        || (i32::from(prev.rx) - i32::from(next.rx)).abs() >= STICK_DEADBAND
        || (i32::from(prev.ry) - i32::from(next.ry)).abs() >= STICK_DEADBAND
}

fn log_inspect_state(label: &str, state: GamepadState, raw_note: Option<&str>) {
    let btns = format_buttons(state.buttons);
    match raw_note {
        Some(raw) => log_info(&format!(
            "[INSPECT] {label} | btn={btns} lt={} rt={} L=({},{}) R=({},{}) | {raw}",
            state.lt, state.rt, state.lx, state.ly, state.rx, state.ry
        )),
        None => log_info(&format!(
            "[INSPECT] {label} | btn={btns} lt={} rt={} L=({},{}) R=({},{})",
            state.lt, state.rt, state.lx, state.ly, state.rx, state.ry
        )),
    }
}

/// Runs a local-only controller inspector (no server/network needed) to verify button
/// mappings, axes, VID:PID, and SDL GUIDs on generic controllers before streaming.
pub fn inspect_controllers(
    running: Arc<AtomicBool>,
    deadzone: u8,
) -> Result<(), Box<dyn std::error::Error>> {
    log_info(&format!(
        "[INSPECT] Local controller inspector (deadzone: {deadzone}%). Press buttons/move sticks to test. Press [Q] or Ctrl+C to quit."
    ));

    #[cfg(target_os = "windows")]
    {
        let mut xinput = crate::xinput::XInputManager::new();
        let mut dinput = match crate::dinput::DirectInputManager::new() {
            Ok(mgr) => Some(mgr),
            Err(e) => {
                log_info(&format!(
                    "[WARN] DirectInput8 unavailable ({e}); inspecting XInput only."
                ));
                None
            }
        };
        let mut xinput_states: HashMap<u8, GamepadState> = HashMap::new();
        let mut di_devices: HashMap<crate::dinput::RawGuid, (String, GamepadState)> =
            HashMap::new();
        let mut last_enum = Instant::now()
            .checked_sub(DINPUT_ENUM_INTERVAL)
            .unwrap_or_else(Instant::now);
        let mut announced_empty = false;
        let mut first_xinput_poll = true;

        while running.load(Ordering::Relaxed) {
            let now = Instant::now();
            if let Some(ref mut di) = dinput
                && now.duration_since(last_enum) >= DINPUT_ENUM_INTERVAL
            {
                let diff = di.enumerate();
                for removed in diff.removed {
                    if let Some((name, _)) = di_devices.remove(&removed) {
                        log_info(&format!("[-] [DirectInput] disconnected: \"{name}\""));
                    }
                }
                for added in diff.added {
                    let (vid, pid) = added.vid_pid;
                    let prof = added.profile.as_deref().unwrap_or("generic");
                    log_info(&format!(
                        "[+] [DirectInput] \"{}\" (vid:pid={vid:04x}:{pid:04x}, guid={}, axes={}, povs={}, profile={prof})",
                        added.name, added.sdl_guid, added.axis_count, added.pov_count
                    ));
                    di_devices.insert(added.guid, (added.name, GamepadState::default()));
                }
                last_enum = now;
            }

            for (idx, outcome) in xinput
                .poll_slots(now, first_xinput_poll)
                .into_iter()
                .enumerate()
            {
                let slot = idx as u8;
                match outcome {
                    crate::xinput::SlotPoll::Connected(raw) => {
                        let st = apply_stick_deadzone(raw, deadzone);
                        let is_new = !xinput_states.contains_key(&slot);
                        let prev = xinput_states.get(&slot).copied().unwrap_or_default();
                        if is_new {
                            log_info(&format!(
                                "[+] [XInput] Xbox Controller #{} (rumble: yes)",
                                slot + 1
                            ));
                        }
                        if is_new || inspect_state_changed(prev, st) {
                            xinput_states.insert(slot, st);
                            log_inspect_state(&format!("XInput#{}", slot + 1), st, None);
                        }
                    }
                    crate::xinput::SlotPoll::Disconnected => {
                        if xinput_states.remove(&slot).is_some() {
                            log_info(&format!("[-] [XInput] Xbox Controller #{} disconnected", slot + 1));
                        }
                    }
                    crate::xinput::SlotPoll::Skipped => {}
                }
            }
            first_xinput_poll = false;

            if let Some(ref mut di) = dinput {
                let guids: Vec<_> = di_devices.keys().copied().collect();
                for guid in guids {
                    match di.poll_device_inspect(guid) {
                        crate::dinput::PollInspectOutcome::State(raw, raw_str) => {
                            let st = apply_stick_deadzone(raw, deadzone);
                            if let Some((name, prev)) = di_devices.get_mut(&guid)
                                && inspect_state_changed(*prev, st)
                            {
                                *prev = st;
                                log_inspect_state(name, st, Some(&raw_str));
                            }
                        }
                        crate::dinput::PollInspectOutcome::Disconnected => {
                            if let Some((name, _)) = di_devices.remove(&guid) {
                                log_info(&format!("[-] [DirectInput] disconnected: \"{name}\""));
                            }
                        }
                        crate::dinput::PollInspectOutcome::TransientSkip => {}
                    }
                }
            }

            if !announced_empty && xinput_states.is_empty() && di_devices.is_empty() {
                announced_empty = true;
                log_waiting_hint();
            }

            thread::sleep(Duration::from_millis(8));
        }
    }

    #[cfg(not(target_os = "windows"))]
    {
        let mut gilrs = build_gilrs()?;
        let mut states: HashMap<GamepadId, GamepadState> = HashMap::new();

        let initial: Vec<GamepadId> = gilrs.gamepads().map(|(gid, _)| gid).collect();
        for gid in initial {
            let gp = gilrs.gamepad(gid);
            let (detail, _) = gilrs_pad_detail(&gp);
            let st = apply_stick_deadzone(read_gamepad_state(&gp), deadzone);
            log_info(&format!("[+] \"{}\" ({detail})", gp.name()));
            states.insert(gid, st);
        }
        if states.is_empty() {
            log_waiting_hint();
        }

        while running.load(Ordering::Relaxed) {
            if let Some(ev) = next_event_filtered(&mut gilrs, Some(Duration::from_millis(10))) {
                match ev.event {
                    EventType::Connected => {
                        let gp = gilrs.gamepad(ev.id);
                        let (detail, _) = gilrs_pad_detail(&gp);
                        log_info(&format!("[+] connected: \"{}\" ({detail})", gp.name()));
                        states.insert(
                            ev.id,
                            apply_stick_deadzone(read_gamepad_state(&gp), deadzone),
                        );
                    }
                    EventType::Disconnected => {
                        let name = gilrs.gamepad(ev.id).name().to_string();
                        states.remove(&ev.id);
                        log_info(&format!("[-] disconnected: \"{name}\""));
                    }
                    _ => {
                        let gp = gilrs.gamepad(ev.id);
                        let st = apply_stick_deadzone(read_gamepad_state(&gp), deadzone);
                        let prev = states.get(&ev.id).copied().unwrap_or_default();
                        if inspect_state_changed(prev, st) {
                            states.insert(ev.id, st);
                            log_inspect_state(gp.name(), st, None);
                        }
                    }
                }
            }
        }
    }

    log_info("[INSPECT] Stopped.");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn f32_to_i16_boundaries_and_non_finite() {
        assert_eq!(f32_to_i16(0.0), 0);
        assert_eq!(f32_to_i16(1.0), 32767);
        assert_eq!(f32_to_i16(-1.0), -32768);
        assert_eq!(f32_to_i16(2.5), 32767);
        assert_eq!(f32_to_i16(-2.5), -32768);
        assert_eq!(f32_to_i16(f32::NAN), 0);
        assert_eq!(f32_to_i16(f32::INFINITY), 0);
        assert_eq!(f32_to_i16(f32::NEG_INFINITY), 0);
    }

    #[test]
    fn finite_or_zero_handles_nan_and_inf() {
        assert_eq!(finite_or_zero(0.42), 0.42);
        assert_eq!(finite_or_zero(f32::NAN), 0.0);
        assert_eq!(finite_or_zero(f32::INFINITY), 0.0);
        assert_eq!(finite_or_zero(f32::NEG_INFINITY), 0.0);
    }

    #[test]
    fn axis_trigger_to_unit_maps_signed_range_and_non_finite() {
        assert_eq!(axis_trigger_to_unit(-1.0), 0.0);
        assert_eq!(axis_trigger_to_unit(0.0), 0.5);
        assert_eq!(axis_trigger_to_unit(1.0), 1.0);
        assert_eq!(axis_trigger_to_unit(-2.0), 0.0);
        assert_eq!(axis_trigger_to_unit(2.0), 1.0);
        assert_eq!(axis_trigger_to_unit(f32::NAN), 0.0);
        assert_eq!(axis_trigger_to_unit(f32::INFINITY), 0.0);
        assert_eq!(axis_trigger_to_unit(f32::NEG_INFINITY), 0.0);
    }

    #[test]
    fn next_free_net_id_reuses_gaps_and_handles_full() {
        assert_eq!(next_free_net_id([]), Some(0));
        assert_eq!(next_free_net_id([0, 1, 3]), Some(2));
        assert_eq!(next_free_net_id(0..=u8::MAX), None);
    }

    #[test]
    fn decide_state_send_defers_fast_analog_without_dropping_it() {
        assert_eq!(
            decide_state_send(true, false, Duration::from_micros(500)),
            (false, true)
        );
        assert_eq!(
            decide_state_send(true, false, MIN_ANALOG_INTERVAL),
            (true, false)
        );
        assert_eq!(decide_state_send(true, true, Duration::ZERO), (true, false));
        assert_eq!(
            decide_state_send(false, false, KEEPALIVE_INTERVAL),
            (true, false)
        );
        assert_eq!(
            decide_state_send(false, false, Duration::from_millis(10)),
            (false, false)
        );
    }

    #[test]
    fn compute_event_wait_timeout_caps_wait_for_pending_analog() {
        assert_eq!(
            compute_event_wait_timeout(EVENT_WAIT_TIMEOUT, []),
            Some(EVENT_WAIT_TIMEOUT)
        );
        assert_eq!(
            compute_event_wait_timeout(WINDOWS_POLL_INTERVAL, []),
            Some(WINDOWS_POLL_INTERVAL)
        );
        assert_eq!(
            compute_event_wait_timeout(EVENT_WAIT_TIMEOUT, [Duration::from_micros(500)]),
            Some(MIN_ANALOG_INTERVAL - Duration::from_micros(500))
        );
        assert_eq!(
            compute_event_wait_timeout(WINDOWS_POLL_INTERVAL, [Duration::from_micros(500)]),
            Some(WINDOWS_POLL_INTERVAL)
        );
        assert_eq!(
            compute_event_wait_timeout(EVENT_WAIT_TIMEOUT, [MIN_ANALOG_INTERVAL]),
            None
        );
        assert_eq!(
            compute_event_wait_timeout(EVENT_WAIT_TIMEOUT, [Duration::from_millis(10)]),
            None
        );
    }

    #[cfg(not(target_os = "windows"))]
    #[test]
    fn is_discrete_event_classifies_buttons_and_dpad_axes() {
        // SAFETY: gilrs::ev::Code wraps a POD evdev (kind, code) pair on Linux/non-Windows
        // and is never inspected by is_discrete_event.
        let dummy: gilrs::ev::Code = unsafe { std::mem::zeroed() };
        assert!(is_discrete_event(&EventType::ButtonPressed(
            Button::DPadDown,
            dummy
        )));
        assert!(is_discrete_event(&EventType::ButtonReleased(
            Button::DPadRight,
            dummy
        )));
        assert!(is_discrete_event(&EventType::AxisChanged(
            Axis::DPadX,
            1.0,
            dummy
        )));
        assert!(is_discrete_event(&EventType::AxisChanged(
            Axis::DPadY,
            -1.0,
            dummy
        )));
        assert!(!is_discrete_event(&EventType::AxisChanged(
            Axis::LeftStickX,
            0.5,
            dummy
        )));
        assert!(!is_discrete_event(&EventType::ButtonChanged(
            Button::RightTrigger2,
            0.5,
            dummy
        )));
    }

    #[test]
    fn fallback_linux_evdev_maps_gamepad_and_generic_joystick_buttons() {
        assert_eq!(decode_linux_evdev_code((1 << 16) | 0x122), (1, 0x122));
        assert_eq!(
            fallback_linux_evdev_button(0x130),
            Some(FallbackEvdevBtn::Mask(BTN_A))
        );
        assert_eq!(
            fallback_linux_evdev_button(0x120),
            Some(FallbackEvdevBtn::Mask(BTN_Y))
        );
        assert_eq!(
            fallback_linux_evdev_button(0x122),
            Some(FallbackEvdevBtn::Mask(BTN_A))
        );
        assert_eq!(
            fallback_linux_evdev_button(0x126),
            Some(FallbackEvdevBtn::LeftTrigger)
        );
        assert_eq!(
            fallback_linux_evdev_button(0x127),
            Some(FallbackEvdevBtn::RightTrigger)
        );
        assert_eq!(fallback_linux_evdev_button(0x001), None);
    }

    #[test]
    fn inspect_state_changed_filters_small_stick_jitter_but_keeps_buttons() {
        let base = GamepadState::default();
        let tiny_jitter = GamepadState {
            lx: 400,
            ly: -400,
            ..Default::default()
        };
        assert!(!inspect_state_changed(base, tiny_jitter));

        let real_move = GamepadState {
            lx: 4000,
            ..Default::default()
        };
        assert!(inspect_state_changed(base, real_move));

        let btn = GamepadState {
            buttons: BTN_A,
            ..Default::default()
        };
        assert!(inspect_state_changed(base, btn));
    }
}

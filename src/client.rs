use crate::log::{log_info, log_verbose};
use crate::protocol::*;
use gilrs::ev::AxisOrBtn;
use gilrs::ev::filter::{Filter, axis_dpad_to_button};
use gilrs::ff::{BaseEffect, BaseEffectType, Effect, EffectBuilder, Repeat, Replay, Ticks};
use gilrs::{Axis, Button, Event, EventType, Gamepad, GamepadId, Gilrs, GilrsBuilder};
use if_addrs::IfAddr;
use std::collections::{HashMap, HashSet};
use std::io;
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

const KEEPALIVE_INTERVAL: Duration = Duration::from_millis(40);
const MIN_ANALOG_INTERVAL: Duration = Duration::from_millis(2);
const DISCOVERY_WINDOW: Duration = Duration::from_millis(1000);
const DISCOVERY_SEND_INTERVAL: Duration = Duration::from_millis(250);
const EVENT_WAIT_TIMEOUT: Duration = Duration::from_millis(5);
const MAX_EVENTS_PER_TICK: usize = 128;
const MAX_RX_PACKETS_PER_TICK: usize = 128;
const RUMBLE_SAFETY_DURATION_MS: u32 = 2500;
const SERVER_UNREACHABLE_TIMEOUT: Duration = Duration::from_secs(3);
const WARN_LOG_COOLDOWN: Duration = Duration::from_secs(5);
const RELEASES_URL: &str = "https://github.com/TheBrunoRM/padwarp/releases";

#[cfg(any(target_os = "windows", test))]
const DINPUT_POLL_INTERVAL: Duration = Duration::from_millis(2);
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
    Gilrs(GamepadId),
    #[cfg(target_os = "windows")]
    DirectInput(crate::dinput::RawGuid),
}

struct TrackedPad {
    net_id: u8,
    seq: u16,
    name: String,
    backend_tag: &'static str,
    last_state: GamepadState,
    last_sent: Instant,
    pending_analog: bool,
    last_rumble: RumbleState,
    rumble_effect: Option<Effect>,
}

struct PadMeta<'a> {
    name: String,
    backend_tag: &'static str,
    detail: &'a str,
    verb: &'a str,
}

struct ClientSession<'a> {
    socket: &'a UdpSocket,
    tracked: HashMap<LocalPadKey, TrackedPad>,
    last_seq_by_net_id: [u16; 256],
    first_stream_at: Option<Instant>,
    verbose: &'a AtomicBool,
}

impl<'a> ClientSession<'a> {
    fn new(socket: &'a UdpSocket, verbose: &'a AtomicBool) -> Self {
        Self {
            socket,
            tracked: HashMap::new(),
            last_seq_by_net_id: [0u16; 256],
            first_stream_at: None,
            verbose,
        }
    }

    fn register_pad(&mut self, key: LocalPadKey, meta: PadMeta<'_>, state: GamepadState) {
        if self.tracked.contains_key(&key) {
            return;
        }
        let Some(net_id) = next_free_net_id(self.tracked.values().map(|p| p.net_id)) else {
            return;
        };
        let seq = self.last_seq_by_net_id[usize::from(net_id)].wrapping_add(1);
        self.last_seq_by_net_id[usize::from(net_id)] = seq;
        let pkt = Packet::encode_state(net_id, seq, state);
        let _ = self.socket.send(&pkt);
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
                last_state: state,
                last_sent: Instant::now(),
                pending_analog: false,
                last_rumble: RumbleState::default(),
                rumble_effect: None,
            },
        );
    }

    fn disconnect_pad(&mut self, key: LocalPadKey) {
        if let Some(mut pad) = self.tracked.remove(&key) {
            if let Some(effect) = pad.rumble_effect.take() {
                let _ = effect.stop();
            }
            let pkt = Packet::encode_disconnect(pad.net_id);
            let _ = self.socket.send(&pkt);
            let _ = self.socket.send(&pkt);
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
}

/// Evaluates rate limiting / keepalive rules and sends a state packet in place
/// without heap allocation on the hot input path.
fn send_pad_state(
    socket: &UdpSocket,
    pad: &mut TrackedPad,
    last_seq_by_net_id: &mut [u16; 256],
    verbose: &AtomicBool,
    new_state: GamepadState,
    now: Instant,
) {
    let elapsed = now.duration_since(pad.last_sent);
    let state_changed = new_state != pad.last_state;
    let buttons_changed = new_state.buttons != pad.last_state.buttons;

    // Button transitions and keepalives always send immediately; analog-only jitter
    // is rate-limited so noisy sticks cannot flood UDP or wrap the 16-bit sequence number,
    // while `pending_analog` ensures the latest value flushes promptly at MIN_ANALOG_INTERVAL.
    let (should_send, pending_analog) =
        decide_state_send(state_changed, buttons_changed, elapsed);
    pad.pending_analog = pending_analog;

    if should_send {
        pad.seq = pad.seq.wrapping_add(1);
        last_seq_by_net_id[usize::from(pad.net_id)] = pad.seq;
        let pkt = Packet::encode_state(pad.net_id, pad.seq, new_state);
        let _ = socket.send(&pkt);
        // Redundant instant send on button edges so a dropped UDP packet never leaves a button stuck
        if buttons_changed {
            let _ = socket.send(&pkt);
        }

        pad.last_state = new_state;
        pad.last_sent = now;

        if state_changed {
            log_verbose(
                verbose,
                &format!(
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
                ),
            );
        }
    }
}

/// Returns `255.255.255.255:port` plus directed subnet broadcast addresses for all active
/// non-loopback IPv4 interfaces. On Windows machines with multiple adapters (Wi-Fi, Ethernet,
/// WSL2, Docker, VPNs), limited broadcast (`255.255.255.255`) only leaves the single lowest-metric
/// interface, so directed subnet broadcasts ensure LAN servers are still discovered.
fn broadcast_targets(port: u16) -> Vec<SocketAddr> {
    let mut targets = HashSet::new();
    targets.insert(SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::BROADCAST, port)));

    if let Ok(ifaces) = if_addrs::get_if_addrs() {
        for iface in ifaces {
            if !iface.is_oper_up() || iface.is_loopback() || iface.is_link_local() {
                continue;
            }
            if let IfAddr::V4(v4) = iface.addr {
                let bcast = v4.broadcast.or_else(|| {
                    let mask = u32::from(v4.netmask);
                    if mask == u32::MAX || mask == 0 {
                        None
                    } else {
                        Some(Ipv4Addr::from(u32::from(v4.ip) | !mask))
                    }
                });
                if let Some(ip) = bcast
                    && !ip.is_unspecified()
                    && !ip.is_loopback()
                {
                    targets.insert(SocketAddr::V4(SocketAddrV4::new(ip, port)));
                }
            }
        }
    }

    targets.into_iter().collect()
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
    let mut buf = [0u8; 128];

    while start.elapsed() < DISCOVERY_WINDOW {
        if last_send.is_none_or(|t| t.elapsed() >= DISCOVERY_SEND_INTERVAL) {
            for &addr in &targets {
                let _ = socket.send_to(&discover_pkt, addr);
            }
            last_send = Some(Instant::now());
        }

        match socket.recv_from(&mut buf) {
            Ok((len, src)) => match Packet::decode_checked(&buf[..len]) {
                Ok(Packet::Offer { hostname }) if seen.insert(src) => {
                    found.push(DiscoveredServer {
                        addr: src,
                        hostname,
                    });
                }
                Err(DecodeError::VersionMismatch { found: server_ver })
                    if mismatch_warned.insert(src) =>
                {
                    log_info(&format!(
                        "[WARN] Server at {src} uses protocol v{server_ver}, but this client uses v{PROTOCOL_VERSION}. Update both machines from {RELEASES_URL}"
                    ));
                }
                _ => {}
            },
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock
                        | io::ErrorKind::TimedOut
                        | io::ErrorKind::ConnectionReset
                ) => {}
            Err(_) => {}
        }
    }

    found.sort_by(|a, b| a.hostname.cmp(&b.hostname).then_with(|| a.addr.cmp(&b.addr)));
    Ok(found)
}

fn next_free_net_id(used_ids: impl IntoIterator<Item = u8>) -> Option<u8> {
    let used: HashSet<u8> = used_ids.into_iter().collect();
    (0..=u8::MAX).find(|id| !used.contains(id))
}

/// Decides whether to send a state packet now and whether an analog-only change
/// should be deferred until `MIN_ANALOG_INTERVAL` elapses (instead of waiting
/// up to `KEEPALIVE_INTERVAL`).
#[inline]
fn decide_state_send(state_changed: bool, buttons_changed: bool, elapsed: Duration) -> (bool, bool) {
    let needs_keepalive = elapsed >= KEEPALIVE_INTERVAL;
    let should_send = buttons_changed
        || needs_keepalive
        || (state_changed && elapsed >= MIN_ANALOG_INTERVAL);
    let pending_analog = !should_send && state_changed;
    (should_send, pending_analog)
}

/// Bounds the event wait timeout so deferred analog updates flush promptly at
/// `MIN_ANALOG_INTERVAL` (and polled DirectInput pads stay responsive at `base_timeout`)
/// even when hardware stops emitting gilrs events.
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

#[inline]
fn finite_or_zero(val: f32) -> f32 {
    if val.is_finite() { val } else { 0.0 }
}

/// Converts a `gilrs` analog axis value (`-1.0..=1.0`, as produced for `Axis::LeftZ` /
/// `Axis::RightZ`) into a `0.0..=1.0` trigger value. Non-finite values map to `0.0` so
/// broken drivers never bias triggers to 50%.
#[inline]
fn axis_trigger_to_unit(val: f32) -> f32 {
    if !val.is_finite() {
        return 0.0;
    }
    ((val + 1.0) * 0.5).clamp(0.0, 1.0)
}

/// Reads the full gamepad state using forward `EvCode -> AxisOrBtn` lookups on the cached state.
///
/// Forward lookup avoids a `gilrs` bug on the Windows XInput backend where `Mapping::default`
/// maps both `BTN_LT2` and `AXIS_LT2` to `Button::LeftTrigger2`, causing reverse lookup
/// (`gamepad.button_data(Button::LeftTrigger2)`) to pick the unused `BTN_LT2` code depending on
/// hash order and drop analog triggers.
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
                _ if data.is_pressed() => match btn {
                    Button::South => buttons |= BTN_A,
                    Button::East => buttons |= BTN_B,
                    Button::West => buttons |= BTN_X,
                    Button::North => buttons |= BTN_Y,
                    Button::LeftTrigger => buttons |= BTN_LB,
                    Button::RightTrigger => buttons |= BTN_RB,
                    Button::Select => buttons |= BTN_BACK,
                    Button::Start => buttons |= BTN_START,
                    Button::Mode => buttons |= BTN_GUIDE,
                    Button::LeftThumb => buttons |= BTN_LS,
                    Button::RightThumb => buttons |= BTN_RS,
                    Button::DPadUp => buttons |= BTN_DPAD_UP,
                    Button::DPadDown => buttons |= BTN_DPAD_DOWN,
                    Button::DPadLeft => buttons |= BTN_DPAD_LEFT,
                    Button::DPadRight => buttons |= BTN_DPAD_RIGHT,
                    _ => {}
                },
                _ => {}
            }
        }
    }

    // Also query D-Pad buttons via `is_pressed` so synthetic codes inserted by `axis_dpad_to_button`
    // on DirectInput controllers without explicit D-Pad button mappings are still picked up.
    if gamepad.is_pressed(Button::DPadUp) { buttons |= BTN_DPAD_UP; }
    if gamepad.is_pressed(Button::DPadDown) { buttons |= BTN_DPAD_DOWN; }
    if gamepad.is_pressed(Button::DPadLeft) { buttons |= BTN_DPAD_LEFT; }
    if gamepad.is_pressed(Button::DPadRight) { buttons |= BTN_DPAD_RIGHT; }

    for (code, data) in gamepad.state().axes() {
        if let Some(AxisOrBtn::Axis(axis)) = gamepad.axis_or_btn_name(code) {
            let v = finite_or_zero(data.value());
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
        }
    }

    if dpad_x < -0.5 { buttons |= BTN_DPAD_LEFT; }
    if dpad_x > 0.5 { buttons |= BTN_DPAD_RIGHT; }
    if dpad_y > 0.5 { buttons |= BTN_DPAD_UP; }
    if dpad_y < -0.5 { buttons |= BTN_DPAD_DOWN; }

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

fn log_waiting_hint() {
    #[cfg(target_os = "windows")]
    log_info(
        "[CLIENT] No controllers detected yet. Waiting for XInput or DirectInput USB/Bluetooth gamepads...",
    );
    #[cfg(target_os = "linux")]
    log_info(
        "[CLIENT] No controllers plugged in yet. Waiting for USB/Bluetooth gamepads... (Tip: ensure read access to /dev/input/event*)",
    );
    #[cfg(not(any(target_os = "windows", target_os = "linux")))]
    log_info("[CLIENT] No controllers plugged in yet. Waiting for USB/Bluetooth gamepads...");
}

#[cfg(target_os = "windows")]
fn register_dinput_devices(
    di: &mut crate::dinput::DirectInputManager,
    session: &mut ClientSession<'_>,
    verb: &str,
) {
    let diff = di.enumerate();
    for removed_guid in diff.removed {
        session.disconnect_pad(LocalPadKey::DirectInput(removed_guid));
    }
    for added in diff.added {
        let initial_state = match di.poll_device(added.guid) {
            crate::dinput::PollOutcome::State(s) => s,
            crate::dinput::PollOutcome::TransientSkip => GamepadState::default(),
            crate::dinput::PollOutcome::Disconnected => continue,
        };
        let detail = match added.profile {
            Some(ref p) => format!("rumble: no, profile: \"{p}\""),
            None => "rumble: no, profile: generic".to_string(),
        };
        session.register_pad(
            LocalPadKey::DirectInput(added.guid),
            PadMeta {
                name: added.name,
                backend_tag: DINPUT_TAG,
                detail: &detail,
                verb,
            },
            initial_state,
        );
    }
}

pub fn run_client(
    server_addr: SocketAddr,
    running: Arc<AtomicBool>,
    verbose: Arc<AtomicBool>,
) -> Result<(), Box<dyn std::error::Error>> {
    if !server_addr.is_ipv4() {
        return Err(format!(
            "IPv6 address {server_addr} is not supported yet. Please specify an IPv4 address or hostname."
        )
        .into());
    }

    // Disable gilrs's default deadzone (~25% on XInput sticks) and jitter filters so raw analog
    // inputs reach the host PC untouched; we keep only `axis_dpad_to_button`.
    let mut gilrs = GilrsBuilder::new()
        .with_default_filters(false)
        .set_update_state(false)
        .build()
        .map_err(|e| format!("Failed to initialize gamepad input (gilrs): {e}"))?;

    #[cfg(target_os = "windows")]
    let mut dinput = match crate::dinput::DirectInputManager::new() {
        Ok(mgr) => Some(mgr),
        Err(e) => {
            log_info(&format!(
                "[WARN] DirectInput8 unavailable ({e}); continuing with XInput only."
            ));
            None
        }
    };

    let socket = UdpSocket::bind("0.0.0.0:0")?;
    socket
        .connect(server_addr)
        .map_err(|e| format!("Failed to connect UDP socket to {server_addr}: {e}"))?;
    socket.set_nonblocking(true)?;

    log_info(&format!("[CLIENT] Streaming gamepads to {server_addr}"));
    log_info("[CLIENT] Keys: [V] toggle verbose logs | [Q] quit");

    let mut session = ClientSession::new(&socket, &verbose);
    let mut last_server_ack: Option<Instant> = None;
    let mut ever_connected = false;
    let mut server_unreachable_warned = false;
    let mut last_mismatch_warn: Option<Instant> = None;
    #[cfg(target_os = "windows")]
    let mut last_dinput_enum = Instant::now();

    // Register already connected gilrs (XInput on Windows / evdev on Linux) controllers
    for (gid, gamepad) in gilrs.gamepads() {
        let state = read_gamepad_state(&gamepad);
        let detail = if gamepad.is_ff_supported() {
            "rumble: yes"
        } else {
            "rumble: no"
        };
        session.register_pad(
            LocalPadKey::Gilrs(gid),
            PadMeta {
                name: gamepad.name().to_string(),
                backend_tag: XINPUT_TAG,
                detail,
                verb: "detected",
            },
            state,
        );
    }

    // Register already connected DirectInput controllers (excluding XInput duplicates)
    #[cfg(target_os = "windows")]
    if let Some(ref mut di) = dinput {
        register_dinput_devices(di, &mut session, "detected");
        last_dinput_enum = Instant::now();
    }

    if session.tracked.is_empty() {
        log_waiting_hint();
    }

    let mut rx_buf = [0u8; 64];

    while running.load(Ordering::Relaxed) {
        let mut dirty_ids: HashSet<GamepadId> = HashSet::new();

        // Block briefly waiting for the first input event (wakes instantly on event arrival,
        // avoiding Windows' 15.6 ms thread::sleep granularity), then drain a bounded batch so
        // defective hardware or noisy accelerometers can never starve rumble, keepalives, or quit.
        let loop_now = Instant::now();
        #[cfg(target_os = "windows")]
        let base_timeout = if session
            .tracked
            .keys()
            .any(|k| matches!(k, LocalPadKey::DirectInput(_)))
        {
            DINPUT_POLL_INTERVAL
        } else {
            EVENT_WAIT_TIMEOUT
        };
        #[cfg(not(target_os = "windows"))]
        let base_timeout = EVENT_WAIT_TIMEOUT;
        let wait_timeout = compute_event_wait_timeout(
            base_timeout,
            session
                .tracked
                .values()
                .filter(|p| p.pending_analog)
                .map(|p| loop_now.duration_since(p.last_sent)),
        );
        let mut next_ev = next_event_filtered(&mut gilrs, wait_timeout);
        let mut events_this_tick = 0usize;
        while let Some(Event { id, event, .. }) = next_ev {
            match event {
                EventType::Connected => {
                    let key = LocalPadKey::Gilrs(id);
                    if !session.tracked.contains_key(&key) {
                        let gamepad = gilrs.gamepad(id);
                        let state = read_gamepad_state(&gamepad);
                        let detail = if gamepad.is_ff_supported() {
                            "rumble: yes"
                        } else {
                            "rumble: no"
                        };
                        let name = gamepad.name().to_string();
                        session.register_pad(
                            key,
                            PadMeta {
                                name,
                                backend_tag: XINPUT_TAG,
                                detail,
                                verb: "connected",
                            },
                            state,
                        );
                    }
                }
                EventType::Disconnected => {
                    session.disconnect_pad(LocalPadKey::Gilrs(id));
                }
                _ => {
                    dirty_ids.insert(id);
                }
            }
            events_this_tick += 1;
            if events_this_tick >= MAX_EVENTS_PER_TICK {
                break;
            }
            next_ev = next_event_filtered(&mut gilrs, None);
        }

        // Periodically re-enumerate DirectInput devices for hot-plugging/unplugging.
        #[cfg(target_os = "windows")]
        if let Some(ref mut di) = dinput
            && last_dinput_enum.elapsed() >= DINPUT_ENUM_INTERVAL
        {
            register_dinput_devices(di, &mut session, "connected");
            last_dinput_enum = Instant::now();
        }

        // Drain a bounded batch of incoming rumble/ack packets from the server
        for _ in 0..MAX_RX_PACKETS_PER_TICK {
            match socket.recv(&mut rx_buf) {
                Ok(len) => match Packet::decode_checked(&rx_buf[..len]) {
                    Ok(Packet::Ack) => {
                        let now = Instant::now();
                        last_server_ack = Some(now);
                        if !ever_connected || server_unreachable_warned {
                            ever_connected = true;
                            server_unreachable_warned = false;
                            log_info(&format!("[CLIENT] Connected to server {server_addr}"));
                        }
                    }
                    Ok(Packet::Rumble {
                        controller_id,
                        rumble,
                    }) => {
                        let now = Instant::now();
                        if !ever_connected || server_unreachable_warned {
                            ever_connected = true;
                            server_unreachable_warned = false;
                            log_info(&format!("[CLIENT] Connected to server {server_addr}"));
                        }
                        last_server_ack = Some(now);

                        if let Some((&key, pad)) = session
                            .tracked
                            .iter_mut()
                            .find(|(_, p)| p.net_id == controller_id)
                        {
                            let changed = rumble != pad.last_rumble;
                            match key {
                                LocalPadKey::Gilrs(gid) => {
                                    apply_rumble(&mut gilrs, gid, pad, rumble);
                                }
                                #[cfg(target_os = "windows")]
                                LocalPadKey::DirectInput(guid) => {
                                    pad.last_rumble = rumble;
                                    if let Some(ref mut di) = dinput {
                                        di.set_rumble(guid, rumble);
                                    }
                                }
                            }
                            if changed {
                                log_verbose(
                                    session.verbose,
                                    &format!(
                                        "[RUMBLE RX] pad#{controller_id} large={} small={}",
                                        rumble.large, rumble.small
                                    ),
                                );
                            }
                        }
                    }
                    Err(DecodeError::VersionMismatch { found }) => {
                        let now = Instant::now();
                        if last_mismatch_warn
                            .is_none_or(|t| now.duration_since(t) >= WARN_LOG_COOLDOWN)
                        {
                            last_mismatch_warn = Some(now);
                            log_info(&format!(
                                "[WARN] Server uses protocol v{found}, but this client uses v{PROTOCOL_VERSION}. Update both machines from {RELEASES_URL}"
                            ));
                        }
                    }
                    _ => {}
                },
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::WouldBlock
                            | io::ErrorKind::TimedOut
                            | io::ErrorKind::ConnectionReset
                    ) =>
                {
                    break;
                }
                Err(_) => break,
            }
        }

        let now = Instant::now();

        // Warn if we are actively streaming pads but haven't heard back from the server.
        if !session.tracked.is_empty() && !server_unreachable_warned {
            let reference = last_server_ack.or(session.first_stream_at);
            if let Some(ref_time) = reference
                && now.duration_since(ref_time) >= SERVER_UNREACHABLE_TIMEOUT
            {
                server_unreachable_warned = true;
                log_info(&format!(
                    "[WARN] No response from server {server_addr} — verify the server is running and UDP port {} is allowed in firewall.",
                    server_addr.port()
                ));
            }
        }

        // Remove any tracked gilrs pads that disappeared without emitting a Disconnected event.
        let silently_gone: Vec<LocalPadKey> = session
            .tracked
            .keys()
            .copied()
            .filter(|key| match *key {
                LocalPadKey::Gilrs(gid) => !gilrs.gamepad(gid).is_connected(),
                #[cfg(target_os = "windows")]
                LocalPadKey::DirectInput(_) => false,
            })
            .collect();
        for key in silently_gone {
            session.disconnect_pad(key);
        }

        // Poll tracked controllers across both backends using the shared send state machine.
        #[cfg(target_os = "windows")]
        let mut dinput_disconnected: Vec<LocalPadKey> = Vec::new();

        for (&key, pad) in session.tracked.iter_mut() {
            match key {
                LocalPadKey::Gilrs(gid) => {
                    let is_dirty = dirty_ids.contains(&gid) || pad.pending_analog;
                    let needs_keepalive = now.duration_since(pad.last_sent) >= KEEPALIVE_INTERVAL;
                    if !is_dirty && !needs_keepalive {
                        continue;
                    }
                    let new_state = read_gamepad_state(&gilrs.gamepad(gid));
                    send_pad_state(
                        session.socket,
                        pad,
                        &mut session.last_seq_by_net_id,
                        session.verbose,
                        new_state,
                        now,
                    );
                }
                #[cfg(target_os = "windows")]
                LocalPadKey::DirectInput(guid) => {
                    let Some(ref mut di) = dinput else {
                        continue;
                    };
                    match di.poll_device(guid) {
                        crate::dinput::PollOutcome::State(new_state) => {
                            send_pad_state(
                                session.socket,
                                pad,
                                &mut session.last_seq_by_net_id,
                                session.verbose,
                                new_state,
                                now,
                            );
                        }
                        crate::dinput::PollOutcome::Disconnected => {
                            dinput_disconnected.push(key);
                        }
                        crate::dinput::PollOutcome::TransientSkip => {
                            pad.pending_analog = false;
                        }
                    }
                }
            }
        }

        #[cfg(target_os = "windows")]
        for key in dinput_disconnected {
            session.disconnect_pad(key);
        }

        // Reset heartbeat timestamps while idle with zero controllers so replugging a pad
        // after >3s does not emit a false unreachable warning before the server replies.
        if session.tracked.is_empty() {
            last_server_ack = None;
            session.first_stream_at = None;
            server_unreachable_warned = false;
        }
    }

    // Stop any active rumble and cleanly unplug all remote virtual controllers on exit
    let mut had_rumble = false;
    for pad in session.tracked.values_mut() {
        if let Some(effect) = pad.rumble_effect.take() {
            let _ = effect.stop();
            had_rumble = true;
        }
        let pkt = Packet::encode_disconnect(pad.net_id);
        let _ = socket.send(&pkt);
        let _ = socket.send(&pkt);
    }
    // Give gilrs's 50 ms FF background thread one tick to send motor-off (0, 0) to XInput hardware
    if had_rumble {
        thread::sleep(Duration::from_millis(60));
    }
    log_info("[CLIENT] Stopped.");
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
            compute_event_wait_timeout(DINPUT_POLL_INTERVAL, []),
            Some(DINPUT_POLL_INTERVAL)
        );
        assert_eq!(
            compute_event_wait_timeout(EVENT_WAIT_TIMEOUT, [Duration::from_micros(500)]),
            Some(MIN_ANALOG_INTERVAL - Duration::from_micros(500))
        );
        assert_eq!(
            compute_event_wait_timeout(DINPUT_POLL_INTERVAL, [Duration::from_micros(500)]),
            Some(MIN_ANALOG_INTERVAL - Duration::from_micros(500))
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
}

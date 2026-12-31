use crate::log::{log_info, log_verbose};
use crate::protocol::{
    DecodeError, GamepadState, PROTOCOL_VERSION, Packet, RumbleState, is_newer_seq,
};
use crate::virtual_pad::{VirtualPad, VirtualPadBus};
use if_addrs::IfAddr;
use std::collections::HashMap;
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

struct ActivePad {
    pad: VirtualPad,
    last_seq: u16,
    applied_state: Option<GamepadState>,
    last_seen: Instant,
    last_rumble: RumbleState,
    last_rumble_sent: Instant,
    neutralized: bool,
    consecutive_errors: u32,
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

fn bind_server_socket(bind_ip: Ipv4Addr, port: u16) -> Result<UdpSocket, Box<dyn std::error::Error>> {
    match UdpSocket::bind((bind_ip, port)) {
        Ok(socket) => Ok(socket),
        Err(e) => {
            let msg = match e.kind() {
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
            };
            Err(msg.into())
        }
    }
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
    src: SocketAddr,
    now: Instant,
) {
    if should_send_ack(client_last_ack.get(&src).copied(), now) {
        let _ = socket.send_to(&Packet::encode_ack(), src);
        client_last_ack.insert(src, now);
    }
}

fn maybe_log_throttled(last_warn: &mut Option<Instant>, msg: &str) {
    let now = Instant::now();
    if last_warn.is_none_or(|t| now.duration_since(t) >= WARN_LOG_COOLDOWN) {
        *last_warn = Some(now);
        log_info(msg);
    }
}

pub fn run_server(
    bind_ip: Ipv4Addr,
    port: u16,
    running: Arc<AtomicBool>,
    verbose: Arc<AtomicBool>,
) -> Result<(), Box<dyn std::error::Error>> {
    let mut bus = VirtualPadBus::connect()?;
    let socket = bind_server_socket(bind_ip, port)?;
    socket.set_read_timeout(Some(IDLE_READ_TIMEOUT))?;
    let mut fast_read_timeout = false;
    let bound_port = socket.local_addr()?.port();

    let host_name = hostname::get()
        .ok()
        .and_then(|s| s.into_string().ok())
        .unwrap_or_else(|| "padwarp-server".to_string());

    if bind_ip.is_unspecified() {
        let lan_ips = local_lan_ipv4s();
        if lan_ips.is_empty() {
            log_info(&format!(
                "[SERVER] Listening on UDP 0.0.0.0:{bound_port} as \"{host_name}\""
            ));
        } else {
            let ip_list = lan_ips
                .iter()
                .map(ToString::to_string)
                .collect::<Vec<_>>()
                .join(", ");
            log_info(&format!(
                "[SERVER] Listening on UDP 0.0.0.0:{bound_port} as \"{host_name}\" (LAN IP: {ip_list})"
            ));
        }
    } else {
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
    }
    log_info("[SERVER] Keys: [V] toggle verbose logs | [Q] quit");

    let mut pads: HashMap<(SocketAddr, u8), ActivePad> = HashMap::new();
    let mut failed_creates: HashMap<(SocketAddr, u8), Instant> = HashMap::new();
    let mut recently_disconnected: HashMap<(SocketAddr, u8), (u16, Instant)> = HashMap::new();
    let mut client_last_ack: HashMap<SocketAddr, Instant> = HashMap::new();
    let mut bus_needs_reconnect = false;
    let mut last_recv_warn: Option<Instant> = None;
    let mut last_mismatch_warn: Option<Instant> = None;
    let mut last_limit_warn: Option<Instant> = None;
    let mut buf = [0u8; 128];
    let mut last_cleanup = Instant::now();
    let mut last_rumble_poll = Instant::now();

    while running.load(Ordering::Relaxed) {
        match socket.recv_from(&mut buf) {
            Ok((len, src)) => match Packet::decode_checked(&buf[..len]) {
                Ok(pkt) => match pkt {
                    Packet::Discover => {
                        let offer = Packet::encode_offer(&host_name);
                        let _ = socket.send_to(&offer, src);
                        log_verbose(
                            &verbose,
                            &format!("[DISCOVER] Replied to {src} with offer \"{host_name}\""),
                        );
                    }
                    Packet::State {
                        controller_id,
                        seq,
                        state,
                    } => {
                        let key = (src, controller_id);
                        let now = Instant::now();

                        if let Some(active) = pads.get_mut(&key) {
                            if !is_newer_seq(seq, active.last_seq) {
                                continue;
                            }
                            active.last_seq = seq;
                            active.last_seen = now;
                            active.neutralized = false;
                            if active.applied_state == Some(state) {
                                maybe_send_ack(&socket, &mut client_last_ack, src, now);
                            } else {
                                match active.pad.update(state) {
                                    Ok(()) => {
                                        active.applied_state = Some(state);
                                        active.consecutive_errors = 0;
                                        maybe_send_ack(&socket, &mut client_last_ack, src, now);
                                        log_verbose(
                                            &verbose,
                                            &format!(
                                                "[RX] {src} pad#{controller_id} seq={seq} btn=0x{:04X} lt={} rt={} L=({},{}) R=({},{})",
                                                state.buttons,
                                                state.lt,
                                                state.rt,
                                                state.lx,
                                                state.ly,
                                                state.rx,
                                                state.ry
                                            ),
                                        );
                                    }
                                    Err(e) if e.transient => {
                                        // Driver still finishing pad startup; next packet/keepalive will retry.
                                        maybe_send_ack(&socket, &mut client_last_ack, src, now);
                                    }
                                    Err(e) => {
                                        active.consecutive_errors += 1;
                                        if active.consecutive_errors == 1 {
                                            log_info(&format!(
                                                "[WARN] Failed to update pad #{controller_id} ({src}): {e}"
                                            ));
                                        }
                                        if active.consecutive_errors >= MAX_CONSECUTIVE_UPDATE_ERRORS
                                        {
                                            log_info(&format!(
                                                "[WARN] Resetting virtual pad #{controller_id} ({src}) after {} consecutive errors; will recreate.",
                                                active.consecutive_errors
                                            ));
                                            pads.remove(&key);
                                            failed_creates.insert(key, now);
                                            bus_needs_reconnect = true;
                                        }
                                    }
                                }
                            }
                        } else {
                            if let Some(&(last_seq, disconnected_at)) =
                                recently_disconnected.get(&key)
                            {
                                if is_stale_post_disconnect(seq, last_seq, disconnected_at, now) {
                                    continue;
                                }
                                recently_disconnected.remove(&key);
                            }

                            if pads.len() >= MAX_PADS {
                                maybe_log_throttled(
                                    &mut last_limit_warn,
                                    &format!(
                                        "[WARN] Maximum virtual pad limit ({MAX_PADS}) reached; ignoring pad #{controller_id} from {src}."
                                    ),
                                );
                                continue;
                            }

                            if let Some(&failed_at) = failed_creates.get(&key)
                                && now.duration_since(failed_at) < CREATE_RETRY_COOLDOWN
                            {
                                continue;
                            }

                            if bus_needs_reconnect {
                                match VirtualPadBus::connect() {
                                    Ok(new_bus) => {
                                        bus = new_bus;
                                        bus_needs_reconnect = false;
                                        log_info("[SERVER] Reconnected to virtual gamepad driver.");
                                    }
                                    Err(e) => {
                                        failed_creates.insert(key, now);
                                        log_info(&format!(
                                            "[ERR] Virtual gamepad driver unavailable: {e}"
                                        ));
                                        continue;
                                    }
                                }
                            }

                            let label = format!("PadWarp Xbox 360 #{controller_id}");
                            match bus.create_pad(&label) {
                                Ok(mut pad) => {
                                    failed_creates.remove(&key);
                                    let applied_state = pad.update(state).ok().map(|()| state);
                                    pads.insert(
                                        key,
                                        ActivePad {
                                            pad,
                                            last_seq: seq,
                                            applied_state,
                                            last_seen: now,
                                            last_rumble: RumbleState::default(),
                                            last_rumble_sent: now,
                                            neutralized: false,
                                            consecutive_errors: 0,
                                        },
                                    );
                                    maybe_send_ack(&socket, &mut client_last_ack, src, now);
                                    log_info(&format!(
                                        "[+] Virtual pad #{controller_id} plugged in (from {src}, active: {})",
                                        pads.len()
                                    ));
                                }
                                Err(e) => {
                                    failed_creates.insert(key, now);
                                    bus_needs_reconnect = true;
                                    log_info(&format!(
                                        "[ERR] Could not create virtual pad #{controller_id}: {e}"
                                    ));
                                }
                            }
                        }
                    }
                    Packet::Disconnect { controller_id } => {
                        let key = (src, controller_id);
                        failed_creates.remove(&key);
                        if let Some(active) = pads.remove(&key) {
                            recently_disconnected.insert(key, (active.last_seq, Instant::now()));
                            log_info(&format!(
                                "[-] Virtual pad #{controller_id} unplugged (from {src}, active: {})",
                                pads.len()
                            ));
                        }
                    }
                    Packet::Offer { .. } | Packet::Rumble { .. } | Packet::Ack => {}
                },
                Err(DecodeError::VersionMismatch { found }) => {
                    maybe_log_throttled(
                        &mut last_mismatch_warn,
                        &format!(
                            "[WARN] Client {src} uses protocol v{found}, but this server uses v{PROTOCOL_VERSION}. Update both machines from {RELEASES_URL}"
                        ),
                    );
                }
                Err(DecodeError::Invalid) => {}
            },
            // ConnectionReset (WSAECONNRESET / os error 10054) is a normal Winsock quirk on UDP
            // sockets when a previous peer closed its port (e.g. client exited mid-rumble).
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock
                        | io::ErrorKind::TimedOut
                        | io::ErrorKind::ConnectionReset
                        | io::ErrorKind::Interrupted
                ) => {}
            Err(e) => {
                maybe_log_throttled(
                    &mut last_recv_warn,
                    &format!("[WARN] UDP recv error: {e}"),
                );
            }
        }

        // Forward any host rumble / force-feedback updates back to the owning client,
        // and periodically refresh continuous non-zero rumble so client safety timers don't cut it short.
        let now = Instant::now();
        if !pads.is_empty() && now.duration_since(last_rumble_poll) >= RUMBLE_POLL_INTERVAL {
            last_rumble_poll = now;
            for (&(client_addr, controller_id), active) in pads.iter_mut() {
                if let Some(rumble) = active.pad.poll_rumble() {
                    active.last_rumble = rumble;
                    active.last_rumble_sent = now;
                    let pkt = Packet::encode_rumble(controller_id, rumble);
                    let _ = socket.send_to(&pkt, client_addr);
                    // Double-send rumble-off packets so motors never get stuck if UDP drops a packet
                    if rumble.large == 0 && rumble.small == 0 {
                        let _ = socket.send_to(&pkt, client_addr);
                    }
                    log_verbose(
                        &verbose,
                        &format!(
                            "[RUMBLE TX] -> {client_addr} pad#{controller_id} large={} small={}",
                            rumble.large, rumble.small
                        ),
                    );
                } else if (active.last_rumble.large > 0 || active.last_rumble.small > 0)
                    && now.duration_since(active.last_rumble_sent) >= RUMBLE_KEEPALIVE_INTERVAL
                {
                    active.last_rumble_sent = now;
                    let pkt = Packet::encode_rumble(controller_id, active.last_rumble);
                    let _ = socket.send_to(&pkt, client_addr);
                }
            }
        }

        if last_cleanup.elapsed() >= CLEANUP_INTERVAL {
            let now = Instant::now();
            last_cleanup = now;
            failed_creates.retain(|_, failed_at| now.duration_since(*failed_at) < CREATE_RETRY_COOLDOWN);
            recently_disconnected
                .retain(|_, (_, disconnected_at)| now.duration_since(*disconnected_at) < DISCONNECT_GRACE);

            let mut expired: Vec<(SocketAddr, u8)> = Vec::new();
            for (&key, active) in pads.iter_mut() {
                let silence = now.duration_since(active.last_seen);
                if silence > PAD_TIMEOUT {
                    expired.push(key);
                } else if silence > NEUTRALIZE_TIMEOUT && !active.neutralized {
                    // Fail-safe on brief Wi-Fi drops: release buttons and center sticks while
                    // keeping the virtual Xbox 360 slot alive until PAD_TIMEOUT.
                    let neutral = GamepadState::default();
                    if active.applied_state != Some(neutral) {
                        match active.pad.update(neutral) {
                            Ok(()) => {
                                active.applied_state = Some(neutral);
                                active.neutralized = true;
                                log_verbose(
                                    &verbose,
                                    &format!(
                                        "[FAILSAFE] Neutralized pad #{} from {} after {}ms silence",
                                        key.1,
                                        key.0,
                                        silence.as_millis()
                                    ),
                                );
                            }
                            Err(e) if e.transient => {}
                            Err(_) => {
                                active.neutralized = true;
                            }
                        }
                    } else {
                        active.neutralized = true;
                    }
                }
            }

            for key in expired {
                pads.remove(&key);
                log_info(&format!(
                    "[-] Virtual pad #{} timed out (from {}, active: {})",
                    key.1,
                    key.0,
                    pads.len()
                ));
            }

            client_last_ack.retain(|addr, _| pads.keys().any(|(src, _)| src == addr));
        }

        // Poll at 2 ms only while at least one pad is active so idle servers sleep 25x longer.
        let want_fast_timeout = !pads.is_empty();
        if want_fast_timeout != fast_read_timeout {
            let timeout = if want_fast_timeout {
                RUMBLE_POLL_INTERVAL
            } else {
                IDLE_READ_TIMEOUT
            };
            if socket.set_read_timeout(Some(timeout)).is_ok() {
                fast_read_timeout = want_fast_timeout;
            }
        }
    }

    if !pads.is_empty() {
        log_info(&format!(
            "[SERVER] Unplugging {} virtual pad(s)...",
            pads.len()
        ));
        pads.clear();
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
}

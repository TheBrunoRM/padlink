use crate::log::{log_info, log_verbose};
use crate::protocol::{GamepadState, Packet, RumbleState, is_newer_seq};
use crate::virtual_pad::{VirtualPad, VirtualPadBus};
use if_addrs::IfAddr;
use std::collections::HashMap;
use std::io;
use std::net::{Ipv4Addr, SocketAddr, UdpSocket};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

const PAD_TIMEOUT: Duration = Duration::from_secs(5);
const CREATE_RETRY_COOLDOWN: Duration = Duration::from_secs(2);
const RUMBLE_KEEPALIVE_INTERVAL: Duration = Duration::from_secs(1);

struct ActivePad {
    pad: VirtualPad,
    last_seq: u16,
    applied_state: Option<GamepadState>,
    last_seen: Instant,
    last_rumble: RumbleState,
    last_rumble_sent: Instant,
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

pub fn run_server(
    port: u16,
    running: Arc<AtomicBool>,
    verbose: Arc<AtomicBool>,
) -> Result<(), Box<dyn std::error::Error>> {
    let bus = VirtualPadBus::connect()?;
    let socket = UdpSocket::bind(("0.0.0.0", port))?;
    socket.set_read_timeout(Some(Duration::from_millis(5)))?;

    let host_name = hostname::get()
        .ok()
        .and_then(|s| s.into_string().ok())
        .unwrap_or_else(|| "padlink-server".to_string());

    let lan_ips = local_lan_ipv4s();
    if lan_ips.is_empty() {
        log_info(&format!(
            "[SERVER] Listening on UDP 0.0.0.0:{port} as \"{host_name}\""
        ));
    } else {
        let ip_list = lan_ips
            .iter()
            .map(ToString::to_string)
            .collect::<Vec<_>>()
            .join(", ");
        log_info(&format!(
            "[SERVER] Listening on UDP 0.0.0.0:{port} as \"{host_name}\" (LAN IP: {ip_list})"
        ));
    }
    log_info("[SERVER] Keys: [V] toggle verbose logs | [Q] quit");

    let mut pads: HashMap<(SocketAddr, u8), ActivePad> = HashMap::new();
    let mut failed_creates: HashMap<(SocketAddr, u8), Instant> = HashMap::new();
    let mut buf = [0u8; 128];
    let mut last_cleanup = Instant::now();

    while running.load(Ordering::Relaxed) {
        match socket.recv_from(&mut buf) {
            Ok((len, src)) => {
                if let Some(pkt) = Packet::decode(&buf[..len]) {
                    match pkt {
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
                                if active.applied_state != Some(state) {
                                    match active.pad.update(state) {
                                        Ok(()) => {
                                            active.applied_state = Some(state);
                                            log_verbose(
                                                &verbose,
                                                &format!(
                                                    "[RX] {src} pad#{controller_id} seq={seq} btn=0x{:04X} lt={} rt={} L=({},{}) R=({},{})",
                                                    state.buttons, state.lt, state.rt, state.lx, state.ly, state.rx, state.ry
                                                ),
                                            );
                                        }
                                        Err(e) if e.transient => {
                                            // Driver still finishing pad startup; next packet/keepalive will retry.
                                        }
                                        Err(e) => {
                                            log_info(&format!(
                                                "[WARN] Failed to update pad #{controller_id} ({src}): {e}"
                                            ));
                                        }
                                    }
                                }
                            } else {
                                if let Some(&failed_at) = failed_creates.get(&key)
                                    && now.duration_since(failed_at) < CREATE_RETRY_COOLDOWN
                                {
                                    continue;
                                }

                                let label = format!("PadLink Xbox 360 #{controller_id}");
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
                                            },
                                        );
                                        log_info(&format!(
                                            "[+] Virtual pad #{controller_id} plugged in (from {src}, active: {})",
                                            pads.len()
                                        ));
                                    }
                                    Err(e) => {
                                        failed_creates.insert(key, now);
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
                            if pads.remove(&key).is_some() {
                                log_info(&format!(
                                    "[-] Virtual pad #{controller_id} unplugged (from {src}, active: {})",
                                    pads.len()
                                ));
                            }
                        }
                        Packet::Offer { .. } | Packet::Rumble { .. } => {}
                    }
                }
            }
            // ConnectionReset (WSAECONNRESET / os error 10054) is a normal Winsock quirk on UDP
            // sockets when a previous peer closed its port (e.g. client exited mid-rumble).
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock
                        | io::ErrorKind::TimedOut
                        | io::ErrorKind::ConnectionReset
                ) => {}
            Err(e) => {
                log_info(&format!("[WARN] UDP recv error: {e}"));
            }
        }

        // Forward any host rumble / force-feedback updates back to the owning client,
        // and periodically refresh continuous non-zero rumble so client safety timers don't cut it short.
        let now = Instant::now();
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

        if last_cleanup.elapsed() >= Duration::from_secs(1) {
            last_cleanup = Instant::now();
            failed_creates.retain(|_, failed_at| failed_at.elapsed() < CREATE_RETRY_COOLDOWN);
            let expired: Vec<(SocketAddr, u8)> = pads
                .iter()
                .filter(|(_, p)| p.last_seen.elapsed() > PAD_TIMEOUT)
                .map(|(k, _)| *k)
                .collect();
            for key in expired {
                pads.remove(&key);
                log_info(&format!(
                    "[-] Virtual pad #{} timed out (from {}, active: {})",
                    key.1,
                    key.0,
                    pads.len()
                ));
            }
        }
    }

    if !pads.is_empty() {
        log_info(&format!("[SERVER] Unplugging {} virtual pad(s)...", pads.len()));
        pads.clear();
    }
    log_info("[SERVER] Stopped.");
    Ok(())
}

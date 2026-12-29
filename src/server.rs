use crate::log::{log_info, log_verbose};
use crate::protocol::{GamepadState, Packet, is_newer_seq};
use crate::virtual_pad::{VirtualPad, VirtualPadBus};
use std::collections::HashMap;
use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

const PAD_TIMEOUT: Duration = Duration::from_secs(5);

struct ActivePad {
    pad: VirtualPad,
    last_seq: u16,
    last_state: GamepadState,
    last_seen: Instant,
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

    log_info(&format!(
        "[SERVER] Listening on UDP 0.0.0.0:{port} as \"{host_name}\""
    ));
    log_info("[SERVER] Keys: [V] toggle verbose logs | [Q] quit");

    let mut pads: HashMap<(SocketAddr, u8), ActivePad> = HashMap::new();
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
                                if state != active.last_state {
                                    active.last_state = state;
                                    if let Err(e) = active.pad.update(state) {
                                        log_info(&format!(
                                            "[WARN] Failed to update pad #{controller_id} ({src}): {e}"
                                        ));
                                    } else {
                                        log_verbose(
                                            &verbose,
                                            &format!(
                                                "[RX] {src} pad#{controller_id} seq={seq} btn=0x{:04X} lt={} rt={} L=({},{}) R=({},{})",
                                                state.buttons, state.lt, state.rt, state.lx, state.ly, state.rx, state.ry
                                            ),
                                        );
                                    }
                                }
                            } else {
                                let label = format!("PadLink Xbox 360 #{controller_id}");
                                match bus.create_pad(&label) {
                                    Ok(mut pad) => {
                                        let _ = pad.update(state);
                                        pads.insert(
                                            key,
                                            ActivePad {
                                                pad,
                                                last_seq: seq,
                                                last_state: state,
                                                last_seen: now,
                                            },
                                        );
                                        log_info(&format!(
                                            "[+] Virtual pad #{controller_id} plugged in (from {src}, active: {})",
                                            pads.len()
                                        ));
                                    }
                                    Err(e) => {
                                        log_info(&format!(
                                            "[ERR] Could not create virtual pad #{controller_id}: {e}"
                                        ));
                                    }
                                }
                            }
                        }
                        Packet::Disconnect { controller_id } => {
                            if pads.remove(&(src, controller_id)).is_some() {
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
            Err(e) if e.kind() == io::ErrorKind::WouldBlock || e.kind() == io::ErrorKind::TimedOut => {}
            Err(e) => {
                log_info(&format!("[WARN] UDP recv error: {e}"));
            }
        }

        // Forward any host rumble / force-feedback updates back to the owning client
        for (&(client_addr, controller_id), active) in pads.iter_mut() {
            if let Some(rumble) = active.pad.poll_rumble() {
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
            }
        }

        if last_cleanup.elapsed() >= Duration::from_secs(1) {
            last_cleanup = Instant::now();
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

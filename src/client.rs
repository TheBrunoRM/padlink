use crate::log::{log_info, log_verbose};
use crate::protocol::*;
use gilrs::ff::{BaseEffect, BaseEffectType, Effect, EffectBuilder, Repeat, Replay, Ticks};
use gilrs::{Axis, Button, Event, EventType, Gamepad, GamepadId, Gilrs};
use std::collections::{HashMap, HashSet};
use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

const KEEPALIVE_INTERVAL: Duration = Duration::from_millis(40);
const DISCOVERY_WINDOW: Duration = Duration::from_millis(600);
const RUMBLE_SAFETY_DURATION_MS: u32 = 2500;

#[derive(Debug, Clone)]
pub struct DiscoveredServer {
    pub addr: SocketAddr,
    pub hostname: String,
}

struct TrackedPad {
    net_id: u8,
    seq: u16,
    last_state: GamepadState,
    last_sent: Instant,
    rumble_effect: Option<Effect>,
}

pub fn discover_servers(port: u16) -> io::Result<Vec<DiscoveredServer>> {
    let socket = UdpSocket::bind("0.0.0.0:0")?;
    socket.set_broadcast(true)?;
    socket.set_read_timeout(Some(Duration::from_millis(100)))?;

    let broadcast_addr: SocketAddr = format!("255.255.255.255:{port}").parse().unwrap();
    let discover_pkt = Packet::encode_discover();

    let mut seen = HashSet::new();
    let mut found = Vec::new();
    let start = Instant::now();
    let mut last_send = Instant::now() - Duration::from_secs(1);
    let mut buf = [0u8; 128];

    while start.elapsed() < DISCOVERY_WINDOW {
        if last_send.elapsed() >= Duration::from_millis(200) {
            let _ = socket.send_to(&discover_pkt, broadcast_addr);
            last_send = Instant::now();
        }

        match socket.recv_from(&mut buf) {
            Ok((len, src)) => {
                if let Some(Packet::Offer { hostname }) = Packet::decode(&buf[..len]) {
                    if seen.insert(src) {
                        found.push(DiscoveredServer {
                            addr: src,
                            hostname,
                        });
                    }
                }
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock || e.kind() == io::ErrorKind::TimedOut => {}
            Err(_) => {}
        }
    }

    Ok(found)
}

fn next_free_net_id(tracked: &HashMap<GamepadId, TrackedPad>) -> Option<u8> {
    let used: HashSet<u8> = tracked.values().map(|p| p.net_id).collect();
    (0..=u8::MAX).find(|id| !used.contains(id))
}

#[inline]
fn f32_to_i16(val: f32) -> i16 {
    let clamped = val.clamp(-1.0, 1.0);
    if clamped >= 0.0 {
        (clamped * 32767.0).round() as i16
    } else {
        (clamped * 32768.0).round() as i16
    }
}

#[inline]
fn trigger_to_u8(gamepad: &Gamepad<'_>, button: Button, axis: Axis) -> u8 {
    let btn_val = gamepad
        .button_data(button)
        .map(|d| d.value())
        .unwrap_or(0.0);
    let axis_val = gamepad.value(axis);
    let raw = if btn_val > 0.0 {
        btn_val
    } else if axis_val > 0.0 {
        axis_val
    } else {
        0.0
    };
    (raw.clamp(0.0, 1.0) * 255.0).round() as u8
}

fn read_gamepad_state(gamepad: &Gamepad<'_>) -> GamepadState {
    let mut buttons: u16 = 0;

    if gamepad.is_pressed(Button::South) { buttons |= BTN_A; }
    if gamepad.is_pressed(Button::East) { buttons |= BTN_B; }
    if gamepad.is_pressed(Button::West) { buttons |= BTN_X; }
    if gamepad.is_pressed(Button::North) { buttons |= BTN_Y; }
    if gamepad.is_pressed(Button::LeftTrigger) { buttons |= BTN_LB; }
    if gamepad.is_pressed(Button::RightTrigger) { buttons |= BTN_RB; }
    if gamepad.is_pressed(Button::Select) { buttons |= BTN_BACK; }
    if gamepad.is_pressed(Button::Start) { buttons |= BTN_START; }
    if gamepad.is_pressed(Button::Mode) { buttons |= BTN_GUIDE; }
    if gamepad.is_pressed(Button::LeftThumb) { buttons |= BTN_LS; }
    if gamepad.is_pressed(Button::RightThumb) { buttons |= BTN_RS; }
    if gamepad.is_pressed(Button::DPadUp) { buttons |= BTN_DPAD_UP; }
    if gamepad.is_pressed(Button::DPadDown) { buttons |= BTN_DPAD_DOWN; }
    if gamepad.is_pressed(Button::DPadLeft) { buttons |= BTN_DPAD_LEFT; }
    if gamepad.is_pressed(Button::DPadRight) { buttons |= BTN_DPAD_RIGHT; }

    // Fallback: some generic DirectInput pads expose D-Pad as axes instead of buttons
    let dpad_x = gamepad.value(Axis::DPadX);
    let dpad_y = gamepad.value(Axis::DPadY);
    if dpad_x < -0.5 { buttons |= BTN_DPAD_LEFT; }
    if dpad_x > 0.5 { buttons |= BTN_DPAD_RIGHT; }
    if dpad_y > 0.5 { buttons |= BTN_DPAD_UP; }
    if dpad_y < -0.5 { buttons |= BTN_DPAD_DOWN; }

    let lt = trigger_to_u8(gamepad, Button::LeftTrigger2, Axis::LeftZ);
    let rt = trigger_to_u8(gamepad, Button::RightTrigger2, Axis::RightZ);

    let lx = f32_to_i16(gamepad.value(Axis::LeftStickX));
    let ly = f32_to_i16(gamepad.value(Axis::LeftStickY));
    let rx = f32_to_i16(gamepad.value(Axis::RightStickX));
    let ry = f32_to_i16(gamepad.value(Axis::RightStickY));

    GamepadState {
        buttons,
        lt,
        rt,
        lx,
        ly,
        rx,
        ry,
    }
}

fn apply_rumble(gilrs: &mut Gilrs, gid: GamepadId, pad: &mut TrackedPad, rumble: RumbleState) {
    if let Some(prev) = pad.rumble_effect.take() {
        let _ = prev.stop();
    }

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

pub fn run_client(
    server_addr: SocketAddr,
    running: Arc<AtomicBool>,
    verbose: Arc<AtomicBool>,
) -> Result<(), Box<dyn std::error::Error>> {
    let mut gilrs = Gilrs::new().map_err(|e| format!("Failed to initialize gamepad input (gilrs): {e}"))?;
    let socket = UdpSocket::bind("0.0.0.0:0")?;
    socket.connect(server_addr)?;
    socket.set_nonblocking(true)?;

    log_info(&format!("[CLIENT] Streaming gamepads to {server_addr}"));
    log_info("[CLIENT] Keys: [V] toggle verbose logs | [Q] quit");

    let mut tracked: HashMap<GamepadId, TrackedPad> = HashMap::new();

    // Register already connected controllers
    for (gid, gamepad) in gilrs.gamepads() {
        if let Some(net_id) = next_free_net_id(&tracked) {
            let state = read_gamepad_state(&gamepad);
            let pkt = Packet::encode_state(net_id, 1, state);
            let _ = socket.send(&pkt);
            log_info(&format!(
                "[+] Local pad #{net_id} detected: \"{}\" (rumble: {})",
                gamepad.name(),
                if gamepad.is_ff_supported() { "yes" } else { "no" }
            ));
            tracked.insert(
                gid,
                TrackedPad {
                    net_id,
                    seq: 1,
                    last_state: state,
                    last_sent: Instant::now(),
                    rumble_effect: None,
                },
            );
        }
    }

    if tracked.is_empty() {
        log_info("[CLIENT] No controllers plugged in yet. Waiting for USB/Bluetooth gamepads...");
    }

    let mut rx_buf = [0u8; 64];

    while running.load(Ordering::Relaxed) {
        let mut dirty_ids: HashSet<GamepadId> = HashSet::new();

        // Drain all pending input events immediately (event-driven)
        while let Some(Event { id, event, .. }) = gilrs.next_event() {
            match event {
                EventType::Connected => {
                    if !tracked.contains_key(&id) {
                        if let Some(net_id) = next_free_net_id(&tracked) {
                            let gamepad = gilrs.gamepad(id);
                            let state = read_gamepad_state(&gamepad);
                            let pkt = Packet::encode_state(net_id, 1, state);
                            let _ = socket.send(&pkt);
                            log_info(&format!(
                                "[+] Local pad #{net_id} connected: \"{}\" (rumble: {})",
                                gamepad.name(),
                                if gamepad.is_ff_supported() { "yes" } else { "no" }
                            ));
                            tracked.insert(
                                id,
                                TrackedPad {
                                    net_id,
                                    seq: 1,
                                    last_state: state,
                                    last_sent: Instant::now(),
                                    rumble_effect: None,
                                },
                            );
                        }
                    }
                }
                EventType::Disconnected => {
                    if let Some(pad) = tracked.remove(&id) {
                        let pkt = Packet::encode_disconnect(pad.net_id);
                        let _ = socket.send(&pkt);
                        let _ = socket.send(&pkt);
                        log_info(&format!("[-] Local pad #{} disconnected", pad.net_id));
                    }
                }
                _ => {
                    dirty_ids.insert(id);
                }
            }
        }

        // Drain any incoming rumble packets from the server
        loop {
            match socket.recv(&mut rx_buf) {
                Ok(len) => {
                    if let Some(Packet::Rumble {
                        controller_id,
                        rumble,
                    }) = Packet::decode(&rx_buf[..len])
                    {
                        if let Some((&gid, pad)) = tracked.iter_mut().find(|(_, p)| p.net_id == controller_id) {
                            apply_rumble(&mut gilrs, gid, pad, rumble);
                            log_verbose(
                                &verbose,
                                &format!(
                                    "[RUMBLE RX] pad#{controller_id} large={} small={}",
                                    rumble.large, rumble.small
                                ),
                            );
                        }
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(_) => break,
            }
        }

        let now = Instant::now();

        for (&gid, pad) in tracked.iter_mut() {
            let gamepad = gilrs.gamepad(gid);
            let is_dirty = dirty_ids.contains(&gid);
            let needs_keepalive = now.duration_since(pad.last_sent) >= KEEPALIVE_INTERVAL;

            if !is_dirty && !needs_keepalive {
                continue;
            }

            let new_state = read_gamepad_state(&gamepad);
            let state_changed = new_state != pad.last_state;

            if state_changed || needs_keepalive {
                let buttons_changed = new_state.buttons != pad.last_state.buttons;
                pad.seq = pad.seq.wrapping_add(1);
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
                        &verbose,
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

        thread::sleep(Duration::from_millis(1));
    }

    // Stop any active rumble and cleanly unplug all remote virtual controllers on exit
    for pad in tracked.values_mut() {
        if let Some(effect) = pad.rumble_effect.take() {
            let _ = effect.stop();
        }
        let pkt = Packet::encode_disconnect(pad.net_id);
        let _ = socket.send(&pkt);
        let _ = socket.send(&pkt);
    }
    log_info("[CLIENT] Stopped.");
    Ok(())
}

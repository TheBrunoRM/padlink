use crate::protocol::*;
use std::fmt;

#[derive(Debug)]
pub struct PadError {
    pub message: String,
    pub transient: bool,
}

impl PadError {
    pub fn new(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            transient: false,
        }
    }

    #[cfg(target_os = "windows")]
    pub fn transient(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            transient: true,
        }
    }
}

impl fmt::Display for PadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.message)
    }
}

impl std::error::Error for PadError {}

// ---------------------------------------------------------------------------
// Linux Force-Feedback state tracker (shared by backend and unit tests)
// ---------------------------------------------------------------------------
#[cfg(any(target_os = "linux", test))]
mod ff_state {
    use crate::protocol::RumbleState;
    use std::collections::HashMap;
    use std::time::{Duration, Instant};

    pub const FF_GAIN_CODE: u16 = 0x60;
    pub const FF_AUTOCENTER_CODE: u16 = 0x61;

    #[derive(Debug, Clone, Copy)]
    struct FfEffectSpec {
        strong: u16,
        weak: u16,
        length_ms: u16,
        delay_ms: u16,
    }

    #[derive(Debug, Clone, Copy)]
    struct ActiveEffect {
        start_at: Instant,
        end_at: Option<Instant>,
        repeats: u64,
    }

    /// Scales a 16-bit Linux FF magnitude by a 16-bit gain into 0..=255 while keeping
    /// non-zero rumble values at least 1 so subtle motor effects are not truncated to 0.
    pub fn scale_ff_magnitude(mag: u16, gain: u16) -> u8 {
        if mag == 0 || gain == 0 {
            return 0;
        }
        let scaled = (u64::from(mag) * u64::from(gain) + 32767) / 65535;
        let byte = ((scaled * 255 + 32767) / 65535) as u8;
        byte.max(1)
    }

    pub struct LinuxFfState {
        effects: HashMap<i16, FfEffectSpec>,
        active: HashMap<i16, ActiveEffect>,
        gain: u16,
        last_rumble: RumbleState,
    }

    impl Default for LinuxFfState {
        fn default() -> Self {
            Self {
                effects: HashMap::with_capacity(16),
                active: HashMap::with_capacity(16),
                gain: u16::MAX,
                last_rumble: RumbleState::default(),
            }
        }
    }

    impl LinuxFfState {
        pub fn on_upload(
            &mut self,
            id: i16,
            strong: u16,
            weak: u16,
            length_ms: u16,
            delay_ms: u16,
            now: Instant,
        ) -> Option<RumbleState> {
            self.effects.insert(
                id,
                FfEffectSpec {
                    strong,
                    weak,
                    length_ms,
                    delay_ms,
                },
            );
            let act = self.active.get_mut(&id)?;
            act.end_at = if length_ms == 0 {
                None
            } else {
                let total_ms = u64::from(length_ms).saturating_mul(act.repeats);
                act.start_at
                    .max(now)
                    .checked_add(Duration::from_millis(total_ms))
            };
            self.recompute(now)
        }

        pub fn on_erase(&mut self, id: i16, now: Instant) -> Option<RumbleState> {
            self.effects.remove(&id);
            self.active.remove(&id)?;
            self.recompute(now)
        }

        pub fn on_ff_event(&mut self, code: u16, value: i32, now: Instant) -> Option<RumbleState> {
            match code {
                FF_GAIN_CODE => {
                    self.gain = value.clamp(0, i32::from(u16::MAX)) as u16;
                    self.recompute(now)
                }
                FF_AUTOCENTER_CODE => None,
                _ => {
                    let id = code as i16;
                    if value > 0 {
                        self.start_effect(id, value as u64, now);
                    } else {
                        self.active.remove(&id);
                    }
                    self.recompute(now)
                }
            }
        }

        /// Schedules an uploaded effect to play `repeats` times starting after its delay.
        /// Unknown effect ids are ignored.
        fn start_effect(&mut self, id: i16, repeats: u64, now: Instant) {
            let Some(&spec) = self.effects.get(&id) else {
                return;
            };
            let start_at = now
                .checked_add(Duration::from_millis(u64::from(spec.delay_ms)))
                .unwrap_or(now);
            let end_at = if spec.length_ms == 0 {
                None
            } else {
                let total_ms = u64::from(spec.length_ms).saturating_mul(repeats);
                start_at.checked_add(Duration::from_millis(total_ms))
            };
            self.active.insert(
                id,
                ActiveEffect {
                    start_at,
                    end_at,
                    repeats,
                },
            );
        }

        /// Advances time-based effect windows so finite effects stop and delayed effects start
        /// even when no new kernel FF events arrive.
        pub fn tick(&mut self, now: Instant) -> Option<RumbleState> {
            self.recompute(now)
        }

        fn recompute(&mut self, now: Instant) -> Option<RumbleState> {
            self.active
                .retain(|_, act| act.end_at.is_none_or(|end| now < end));

            let mut max_strong = 0u16;
            let mut max_weak = 0u16;
            for (id, act) in &self.active {
                if now >= act.start_at
                    && let Some(spec) = self.effects.get(id)
                {
                    max_strong = max_strong.max(spec.strong);
                    max_weak = max_weak.max(spec.weak);
                }
            }
            let rumble = RumbleState {
                large: scale_ff_magnitude(max_strong, self.gain),
                small: scale_ff_magnitude(max_weak, self.gain),
            };
            if rumble != self.last_rumble {
                self.last_rumble = rumble;
                Some(rumble)
            } else {
                None
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Linux backend (native kernel uinput via evdev — Xbox 360 + Force Feedback)
// ---------------------------------------------------------------------------
#[cfg(target_os = "linux")]
mod backend {
    use super::ff_state::LinuxFfState;
    use super::*;
    use evdev::uinput::{VirtualDevice, VirtualDeviceBuilder};
    use evdev::{
        AbsInfo, AbsoluteAxisType, AttributeSet, BusType, EventType, FFEffectKind, FFEffectType,
        InputEvent, InputEventKind, InputId, Key, UInputEventType, UinputAbsSetup,
    };
    use std::io;
    use std::os::unix::io::AsRawFd;
    use std::time::Instant;

    pub struct VirtualPadBus;

    impl VirtualPadBus {
        pub fn connect() -> Result<Self, PadError> {
            // Probe /dev/uinput upfront (read+write, matching evdev::VirtualDeviceBuilder::new)
            // so permission or missing-module issues fail immediately with actionable instructions
            // instead of repeating on every incoming client packet.
            std::fs::OpenOptions::new()
                .read(true)
                .write(true)
                .open("/dev/uinput")
                .map_err(|e| match e.kind() {
                    io::ErrorKind::NotFound => PadError::new(
                        "/dev/uinput not found. Load the kernel module with: sudo modprobe uinput",
                    ),
                    io::ErrorKind::PermissionDenied => PadError::new(
                        "Permission denied opening /dev/uinput. Add your user to the 'input' group (sudo usermod -aG input $USER, then re-login) and ensure a udev rule grants group write access (e.g. KERNEL==\"uinput\", MODE=\"0660\", GROUP=\"input\").",
                    ),
                    _ => PadError::new(format!("Could not open /dev/uinput: {e}")),
                })?;
            Ok(Self)
        }

        pub fn create_pad(&self, label: &str) -> Result<VirtualPad, PadError> {
            let mut keys = AttributeSet::<Key>::new();
            for key in [
                Key::BTN_SOUTH,  // A
                Key::BTN_EAST,   // B
                Key::BTN_WEST,   // X
                Key::BTN_NORTH,  // Y
                Key::BTN_TL,     // LB
                Key::BTN_TR,     // RB
                Key::BTN_SELECT, // Back
                Key::BTN_START,  // Start
                Key::BTN_MODE,   // Guide
                Key::BTN_THUMBL, // LS
                Key::BTN_THUMBR, // RS
            ] {
                keys.insert(key);
            }

            let mut ff = AttributeSet::<FFEffectType>::new();
            ff.insert(FFEffectType::FF_RUMBLE);
            ff.insert(FFEffectType::FF_GAIN);

            let stick_info = AbsInfo::new(0, -32768, 32767, 16, 128, 0);
            let trigger_info = AbsInfo::new(0, 0, 255, 0, 0, 0);
            let hat_info = AbsInfo::new(0, -1, 1, 0, 0, 0);

            let device = VirtualDeviceBuilder::new()
                .map_err(|e| {
                    PadError::new(format!(
                        "Could not open /dev/uinput ({e}). Make sure your user has write access to /dev/uinput."
                    ))
                })?
                .name(label)
                .input_id(InputId::new(BusType::BUS_USB, 0x045e, 0x028e, 0x0110))
                .with_keys(&keys)
                .map_err(|e| PadError::new(format!("uinput keys setup failed: {e}")))?
                .with_ff(&ff)
                .map_err(|e| PadError::new(format!("uinput ff setup failed: {e}")))?
                .with_ff_effects_max(16)
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_X, stick_info))
                .map_err(|e| PadError::new(format!("uinput ABS_X failed: {e}")))?
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_Y, stick_info))
                .map_err(|e| PadError::new(format!("uinput ABS_Y failed: {e}")))?
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_RX, stick_info))
                .map_err(|e| PadError::new(format!("uinput ABS_RX failed: {e}")))?
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_RY, stick_info))
                .map_err(|e| PadError::new(format!("uinput ABS_RY failed: {e}")))?
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_Z, trigger_info))
                .map_err(|e| PadError::new(format!("uinput ABS_Z failed: {e}")))?
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_RZ, trigger_info))
                .map_err(|e| PadError::new(format!("uinput ABS_RZ failed: {e}")))?
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_HAT0X, hat_info))
                .map_err(|e| PadError::new(format!("uinput ABS_HAT0X failed: {e}")))?
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_HAT0Y, hat_info))
                .map_err(|e| PadError::new(format!("uinput ABS_HAT0Y failed: {e}")))?
                .build()
                .map_err(|e| PadError::new(format!("uinput build failed: {e}")))?;

            // Set non-blocking so we can poll force-feedback events without blocking the UDP loop.
            let fd = device.as_raw_fd();
            unsafe {
                let flags = libc::fcntl(fd, libc::F_GETFL);
                if flags >= 0 {
                    libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK);
                }
            }

            Ok(VirtualPad {
                device,
                ff: LinuxFfState::default(),
                ff_events_buf: Vec::with_capacity(16),
            })
        }
    }

    pub struct VirtualPad {
        device: VirtualDevice,
        ff: LinuxFfState,
        ff_events_buf: Vec<evdev::uinput::UInputEvent>,
    }

    impl VirtualPad {
        pub fn update(&mut self, s: GamepadState) -> Result<(), PadError> {
            let b = s.buttons;
            let btn = |mask: u16| -> i32 { i32::from((b & mask) != 0) };

            let hat_x = btn(BTN_DPAD_RIGHT) - btn(BTN_DPAD_LEFT);
            let hat_y = btn(BTN_DPAD_DOWN) - btn(BTN_DPAD_UP);

            // Linux xpad uses negative Y for UP, whereas protocol/XInput uses positive Y for UP.
            let ly_linux = -(s.ly as i32);
            let ry_linux = -(s.ry as i32);

            let events = [
                InputEvent::new(EventType::KEY, Key::BTN_SOUTH.code(), btn(BTN_A)),
                InputEvent::new(EventType::KEY, Key::BTN_EAST.code(), btn(BTN_B)),
                InputEvent::new(EventType::KEY, Key::BTN_WEST.code(), btn(BTN_X)),
                InputEvent::new(EventType::KEY, Key::BTN_NORTH.code(), btn(BTN_Y)),
                InputEvent::new(EventType::KEY, Key::BTN_TL.code(), btn(BTN_LB)),
                InputEvent::new(EventType::KEY, Key::BTN_TR.code(), btn(BTN_RB)),
                InputEvent::new(EventType::KEY, Key::BTN_SELECT.code(), btn(BTN_BACK)),
                InputEvent::new(EventType::KEY, Key::BTN_START.code(), btn(BTN_START)),
                InputEvent::new(EventType::KEY, Key::BTN_MODE.code(), btn(BTN_GUIDE)),
                InputEvent::new(EventType::KEY, Key::BTN_THUMBL.code(), btn(BTN_LS)),
                InputEvent::new(EventType::KEY, Key::BTN_THUMBR.code(), btn(BTN_RS)),
                InputEvent::new(EventType::ABSOLUTE, AbsoluteAxisType::ABS_X.0, s.lx as i32),
                InputEvent::new(
                    EventType::ABSOLUTE,
                    AbsoluteAxisType::ABS_Y.0,
                    ly_linux.clamp(-32768, 32767),
                ),
                InputEvent::new(EventType::ABSOLUTE, AbsoluteAxisType::ABS_RX.0, s.rx as i32),
                InputEvent::new(
                    EventType::ABSOLUTE,
                    AbsoluteAxisType::ABS_RY.0,
                    ry_linux.clamp(-32768, 32767),
                ),
                InputEvent::new(EventType::ABSOLUTE, AbsoluteAxisType::ABS_Z.0, s.lt as i32),
                InputEvent::new(EventType::ABSOLUTE, AbsoluteAxisType::ABS_RZ.0, s.rt as i32),
                InputEvent::new(EventType::ABSOLUTE, AbsoluteAxisType::ABS_HAT0X.0, hat_x),
                InputEvent::new(EventType::ABSOLUTE, AbsoluteAxisType::ABS_HAT0Y.0, hat_y),
            ];

            self.device
                .emit(&events)
                .map_err(|e| PadError::new(format!("uinput emit failed: {e}")))
        }

        /// Polls non-blocking kernel force-feedback events and advances active effect timers,
        /// returning the latest rumble update if changed.
        pub fn poll_rumble(&mut self) -> Option<RumbleState> {
            let now = Instant::now();
            let mut latest: Option<RumbleState> = None;

            for _ in 0..8 {
                let Some(batch_latest) = self.poll_ff_batch(now) else {
                    break;
                };
                latest = batch_latest.or(latest);
            }

            self.ff.tick(now).or(latest)
        }

        /// Reads and applies one batch of pending kernel FF events. Returns `None` when no
        /// events were available (or reading failed), otherwise the newest rumble change in
        /// the batch, if any.
        fn poll_ff_batch(&mut self, now: Instant) -> Option<Option<RumbleState>> {
            // WouldBlock (no more events) and real errors both end the poll cycle.
            // Move the reusable buffer out briefly so `self.handle_ff_event` can borrow
            // `self` mutably without reallocating a `Vec` on every poll.
            let mut buf = std::mem::take(&mut self.ff_events_buf);
            buf.clear();
            let Ok(events) = self.device.fetch_events() else {
                self.ff_events_buf = buf;
                return None;
            };
            buf.extend(events);
            if buf.is_empty() {
                self.ff_events_buf = buf;
                return None;
            }
            let mut latest = None;
            for ev in buf.drain(..) {
                latest = self.handle_ff_event(ev, now).or(latest);
            }
            self.ff_events_buf = buf;
            Some(latest)
        }

        /// Applies a single kernel force-feedback event (upload, erase, or play/gain),
        /// returning the new rumble state if it changed.
        fn handle_ff_event(
            &mut self,
            ev: evdev::uinput::UInputEvent,
            now: Instant,
        ) -> Option<RumbleState> {
            match ev.kind() {
                InputEventKind::UInput(code) if code == UInputEventType::UI_FF_UPLOAD.0 => {
                    let upload = self.device.process_ff_upload(ev).ok()?;
                    let eff = upload.effect();
                    let FFEffectKind::Rumble {
                        strong_magnitude,
                        weak_magnitude,
                    } = eff.kind
                    else {
                        return None;
                    };
                    self.ff.on_upload(
                        upload.effect_id(),
                        strong_magnitude,
                        weak_magnitude,
                        eff.replay.length,
                        eff.replay.delay,
                        now,
                    )
                }
                InputEventKind::UInput(code) if code == UInputEventType::UI_FF_ERASE.0 => {
                    let erase = self.device.process_ff_erase(ev).ok()?;
                    self.ff.on_erase(erase.effect_id() as i16, now)
                }
                _ if ev.event_type() == EventType::FORCEFEEDBACK => {
                    self.ff.on_ff_event(ev.code(), ev.value(), now)
                }
                _ => None,
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Windows backend (ViGEmBus via vigem-rust — same driver as Sunshine + Rumble)
// ---------------------------------------------------------------------------
#[cfg(target_os = "windows")]
mod backend {
    use super::*;
    use std::time::Duration;
    use vigem_rust::{
        BusError, Client, ClientError, NotificationReceiver, Ready, TargetHandle, X360Button,
        X360Notification, X360Report, Xbox360,
    };

    const READY_WAIT_TIMEOUT: Duration = Duration::from_millis(150);

    pub struct VirtualPadBus {
        client: Client,
    }

    impl VirtualPadBus {
        pub fn connect() -> Result<Self, PadError> {
            let client = Client::builder()
                .max_targets(64)
                .connect()
                .map_err(|e| {
                    PadError::new(format!(
                        "Could not connect to ViGEmBus ({e}). Install ViGEmBus from https://github.com/nefarius/ViGEmBus/releases (or install Sunshine, which includes it)."
                    ))
                })?;
            Ok(Self { client })
        }

        pub fn create_pad(&self, _label: &str) -> Result<VirtualPad, PadError> {
            let pending = self
                .client
                .new_x360_target()
                .plug()
                .map_err(|e| PadError::new(format!("ViGEmBus plug failed: {e}")))?;

            // Wait briefly for Windows to assign an XInput slot. Pads beyond the 4th XInput slot
            // may never receive a user index and time out; fall back to assume_ready() so >4 pads
            // still work and we never stall the UDP loop for long.
            let target = match pending.wait_for_ready_timeout(READY_WAIT_TIMEOUT) {
                Ok(ready) => ready,
                Err(ClientError::ReadyTimeout { .. }) => pending.assume_ready(),
                Err(e) => {
                    return Err(PadError::new(format!(
                        "ViGEmBus wait_for_ready failed: {e}"
                    )));
                }
            };

            let notifications = target.register_notification().ok();

            Ok(VirtualPad {
                target,
                notifications,
                last_rumble: RumbleState::default(),
            })
        }
    }

    pub struct VirtualPad {
        target: TargetHandle<Xbox360, Ready>,
        notifications: Option<NotificationReceiver<X360Notification>>,
        last_rumble: RumbleState,
    }

    impl VirtualPad {
        pub fn update(&mut self, s: GamepadState) -> Result<(), PadError> {
            let mut buttons = X360Button::empty();
            let b = s.buttons;
            if b & BTN_DPAD_UP != 0 {
                buttons |= X360Button::DPAD_UP;
            }
            if b & BTN_DPAD_DOWN != 0 {
                buttons |= X360Button::DPAD_DOWN;
            }
            if b & BTN_DPAD_LEFT != 0 {
                buttons |= X360Button::DPAD_LEFT;
            }
            if b & BTN_DPAD_RIGHT != 0 {
                buttons |= X360Button::DPAD_RIGHT;
            }
            if b & BTN_START != 0 {
                buttons |= X360Button::START;
            }
            if b & BTN_BACK != 0 {
                buttons |= X360Button::BACK;
            }
            if b & BTN_LS != 0 {
                buttons |= X360Button::LEFT_THUMB;
            }
            if b & BTN_RS != 0 {
                buttons |= X360Button::RIGHT_THUMB;
            }
            if b & BTN_LB != 0 {
                buttons |= X360Button::LEFT_SHOULDER;
            }
            if b & BTN_RB != 0 {
                buttons |= X360Button::RIGHT_SHOULDER;
            }
            if b & BTN_GUIDE != 0 {
                buttons |= X360Button::GUIDE;
            }
            if b & BTN_A != 0 {
                buttons |= X360Button::A;
            }
            if b & BTN_B != 0 {
                buttons |= X360Button::B;
            }
            if b & BTN_X != 0 {
                buttons |= X360Button::X;
            }
            if b & BTN_Y != 0 {
                buttons |= X360Button::Y;
            }

            let report = X360Report {
                buttons,
                left_trigger: s.lt,
                right_trigger: s.rt,
                thumb_lx: s.lx,
                thumb_ly: s.ly,
                thumb_rx: s.rx,
                thumb_ry: s.ry,
            };

            self.target.update(&report).map_err(|e| match e {
                ClientError::Bus(BusError::TargetNotReady { .. }) => {
                    PadError::transient(format!("ViGEmBus target not ready yet: {e}"))
                }
                other => PadError::new(format!("ViGEmBus update failed: {other}")),
            })
        }

        pub fn poll_rumble(&mut self) -> Option<RumbleState> {
            let rx = self.notifications.as_ref()?;
            let mut latest = None;
            while let Ok(n) = rx.try_recv() {
                let rumble = RumbleState {
                    large: n.large_motor,
                    small: n.small_motor,
                };
                if rumble != self.last_rumble {
                    self.last_rumble = rumble;
                    latest = Some(rumble);
                }
            }
            latest
        }
    }
}

pub use backend::{VirtualPad, VirtualPadBus};

#[cfg(test)]
mod tests {
    use super::RumbleState;
    use super::ff_state::{FF_AUTOCENTER_CODE, FF_GAIN_CODE, LinuxFfState, scale_ff_magnitude};
    use std::time::{Duration, Instant};

    #[test]
    fn scale_ff_magnitude_preserves_light_rumble_and_applies_gain() {
        assert_eq!(scale_ff_magnitude(0, u16::MAX), 0);
        assert_eq!(scale_ff_magnitude(u16::MAX, 0), 0);
        assert_eq!(scale_ff_magnitude(1, u16::MAX), 1);
        assert_eq!(scale_ff_magnitude(255, u16::MAX), 1);
        assert_eq!(scale_ff_magnitude(u16::MAX, u16::MAX), 255);
        assert_eq!(scale_ff_magnitude(u16::MAX, 0x8000), 128);
    }

    #[test]
    fn linux_ff_gain_scales_instead_of_killing_rumble() {
        let now = Instant::now();
        let mut ff = LinuxFfState::default();
        assert_eq!(ff.on_upload(1, u16::MAX, 0x8000, 0, 0, now), None);
        assert_eq!(
            ff.on_ff_event(1, 1, now),
            Some(RumbleState {
                large: 255,
                small: 128,
            })
        );
        assert_eq!(
            ff.on_ff_event(FF_GAIN_CODE, 0x8000, now),
            Some(RumbleState {
                large: 128,
                small: 64,
            })
        );
        assert_eq!(
            ff.on_ff_event(FF_GAIN_CODE, 0, now),
            Some(RumbleState { large: 0, small: 0 })
        );
    }

    #[test]
    fn linux_ff_autocenter_is_ignored() {
        let now = Instant::now();
        let mut ff = LinuxFfState::default();
        ff.on_upload(1, u16::MAX, 0, 0, 0, now);
        assert_eq!(
            ff.on_ff_event(1, 1, now),
            Some(RumbleState {
                large: 255,
                small: 0,
            })
        );
        assert_eq!(ff.on_ff_event(FF_AUTOCENTER_CODE, 0, now), None);
        assert_eq!(
            ff.on_ff_event(FF_AUTOCENTER_CODE, u16::MAX as i32, now),
            None
        );
    }

    #[test]
    fn linux_ff_tracks_multiple_concurrent_effects() {
        let now = Instant::now();
        let mut ff = LinuxFfState::default();
        ff.on_upload(0, 0x8000, 0x4000, 0, 0, now);
        ff.on_upload(1, 0x4000, 0xC000, 0, 0, now);

        assert_eq!(
            ff.on_ff_event(0, 1, now),
            Some(RumbleState {
                large: 128,
                small: 64,
            })
        );
        assert_eq!(
            ff.on_ff_event(1, 1, now),
            Some(RumbleState {
                large: 128,
                small: 191,
            })
        );
        assert_eq!(
            ff.on_ff_event(0, 0, now),
            Some(RumbleState {
                large: 64,
                small: 191,
            })
        );
        assert_eq!(
            ff.on_ff_event(1, 0, now),
            Some(RumbleState { large: 0, small: 0 })
        );
    }

    #[test]
    fn linux_ff_live_upload_and_erase_update_active_rumble() {
        let now = Instant::now();
        let mut ff = LinuxFfState::default();
        ff.on_upload(2, 0x4000, 0, 0, 0, now);
        assert_eq!(
            ff.on_ff_event(2, 1, now),
            Some(RumbleState {
                large: 64,
                small: 0,
            })
        );
        assert_eq!(
            ff.on_upload(2, u16::MAX, 0, 0, 0, now),
            Some(RumbleState {
                large: 255,
                small: 0,
            })
        );
        assert_eq!(
            ff.on_erase(2, now),
            Some(RumbleState { large: 0, small: 0 })
        );
        assert_eq!(ff.on_ff_event(2, 1, now), None);
    }

    #[test]
    fn linux_ff_finite_duration_expires_on_tick() {
        let t0 = Instant::now();
        let mut ff = LinuxFfState::default();
        ff.on_upload(0, u16::MAX, 0x4000, 150, 0, t0);
        assert_eq!(
            ff.on_ff_event(0, 1, t0),
            Some(RumbleState {
                large: 255,
                small: 64,
            })
        );
        assert_eq!(ff.tick(t0 + Duration::from_millis(149)), None);
        assert_eq!(
            ff.tick(t0 + Duration::from_millis(150)),
            Some(RumbleState { large: 0, small: 0 })
        );
        assert_eq!(ff.tick(t0 + Duration::from_millis(300)), None);
    }

    #[test]
    fn linux_ff_repeat_count_multiplies_duration() {
        let t0 = Instant::now();
        let mut ff = LinuxFfState::default();
        ff.on_upload(0, 0x8000, 0, 100, 0, t0);
        assert_eq!(
            ff.on_ff_event(0, 3, t0),
            Some(RumbleState {
                large: 128,
                small: 0,
            })
        );
        assert_eq!(ff.tick(t0 + Duration::from_millis(299)), None);
        assert_eq!(
            ff.tick(t0 + Duration::from_millis(300)),
            Some(RumbleState { large: 0, small: 0 })
        );
    }

    #[test]
    fn linux_ff_delay_starts_and_expires_on_tick() {
        let t0 = Instant::now();
        let mut ff = LinuxFfState::default();
        ff.on_upload(0, 0, u16::MAX, 120, 50, t0);
        assert_eq!(ff.on_ff_event(0, 1, t0), None);
        assert_eq!(ff.tick(t0 + Duration::from_millis(49)), None);
        assert_eq!(
            ff.tick(t0 + Duration::from_millis(50)),
            Some(RumbleState {
                large: 0,
                small: 255,
            })
        );
        assert_eq!(ff.tick(t0 + Duration::from_millis(169)), None);
        assert_eq!(
            ff.tick(t0 + Duration::from_millis(170)),
            Some(RumbleState { large: 0, small: 0 })
        );
    }

    #[test]
    fn linux_ff_live_upload_updates_active_duration_and_handles_max_repeats() {
        let t0 = Instant::now();
        let mut ff = LinuxFfState::default();
        ff.on_upload(0, u16::MAX, 0, 0, 0, t0);
        assert_eq!(
            ff.on_ff_event(0, 1, t0),
            Some(RumbleState {
                large: 255,
                small: 0,
            })
        );
        // Live-update active infinite effect to finite 100 ms duration at t0 + 50 ms.
        assert_eq!(
            ff.on_upload(0, u16::MAX, 0, 100, 0, t0 + Duration::from_millis(50)),
            None
        );
        assert_eq!(ff.tick(t0 + Duration::from_millis(149)), None);
        assert_eq!(
            ff.tick(t0 + Duration::from_millis(150)),
            Some(RumbleState { large: 0, small: 0 })
        );

        // Max repeat count with max duration must not panic on Instant addition.
        ff.on_upload(1, 0, u16::MAX, u16::MAX, 0, t0);
        assert_eq!(
            ff.on_ff_event(1, i32::MAX, t0),
            Some(RumbleState {
                large: 0,
                small: 255,
            })
        );
    }
}

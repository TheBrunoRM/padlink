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
// Linux backend (native kernel uinput via evdev — Xbox 360 + Force Feedback)
// ---------------------------------------------------------------------------
#[cfg(target_os = "linux")]
mod backend {
    use super::*;
    use evdev::uinput::{VirtualDevice, VirtualDeviceBuilder};
    use evdev::{
        AbsInfo, AbsoluteAxisType, AttributeSet, BusType, EventType, FFEffectKind, FFEffectType,
        InputEvent, InputEventKind, InputId, Key, UInputEventType, UinputAbsSetup,
    };
    use std::collections::HashMap;
    use std::io;
    use std::os::unix::io::AsRawFd;

    pub struct VirtualPadBus;

    impl VirtualPadBus {
        pub fn connect() -> Result<Self, PadError> {
            // Probe /dev/uinput upfront so permission or missing-module issues fail immediately
            // with actionable instructions instead of repeating on every incoming client packet.
            std::fs::OpenOptions::new()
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
                effects: HashMap::new(),
                last_rumble: RumbleState::default(),
            })
        }
    }

    pub struct VirtualPad {
        device: VirtualDevice,
        effects: HashMap<i16, RumbleState>,
        last_rumble: RumbleState,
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

        /// Polls non-blocking kernel force-feedback events and returns the latest rumble update.
        pub fn poll_rumble(&mut self) -> Option<RumbleState> {
            let mut latest: Option<RumbleState> = None;

            let pending: Vec<_> = match self.device.fetch_events() {
                Ok(iter) => iter.collect(),
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => return None,
                Err(_) => return None,
            };

            for ev in pending {
                match ev.kind() {
                    InputEventKind::UInput(code) if code == UInputEventType::UI_FF_UPLOAD.0 => {
                        if let Ok(upload) = self.device.process_ff_upload(ev) {
                            let id = upload.effect_id();
                            if let FFEffectKind::Rumble {
                                strong_magnitude,
                                weak_magnitude,
                            } = upload.effect().kind
                            {
                                self.effects.insert(
                                    id,
                                    RumbleState {
                                        large: (strong_magnitude >> 8) as u8,
                                        small: (weak_magnitude >> 8) as u8,
                                    },
                                );
                            }
                        }
                    }
                    InputEventKind::UInput(code) if code == UInputEventType::UI_FF_ERASE.0 => {
                        if let Ok(erase) = self.device.process_ff_erase(ev) {
                            self.effects.remove(&(erase.effect_id() as i16));
                        }
                    }
                    _ if ev.event_type() == EventType::FORCEFEEDBACK => {
                        let effect_id = ev.code() as i16;
                        let rumble = if ev.value() > 0 {
                            self.effects.get(&effect_id).copied().unwrap_or_default()
                        } else {
                            RumbleState::default()
                        };
                        if rumble != self.last_rumble {
                            self.last_rumble = rumble;
                            latest = Some(rumble);
                        }
                    }
                    _ => {}
                }
            }

            latest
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
                Err(e) => return Err(PadError::new(format!("ViGEmBus wait_for_ready failed: {e}"))),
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
            if b & BTN_DPAD_UP != 0 { buttons |= X360Button::DPAD_UP; }
            if b & BTN_DPAD_DOWN != 0 { buttons |= X360Button::DPAD_DOWN; }
            if b & BTN_DPAD_LEFT != 0 { buttons |= X360Button::DPAD_LEFT; }
            if b & BTN_DPAD_RIGHT != 0 { buttons |= X360Button::DPAD_RIGHT; }
            if b & BTN_START != 0 { buttons |= X360Button::START; }
            if b & BTN_BACK != 0 { buttons |= X360Button::BACK; }
            if b & BTN_LS != 0 { buttons |= X360Button::LEFT_THUMB; }
            if b & BTN_RS != 0 { buttons |= X360Button::RIGHT_THUMB; }
            if b & BTN_LB != 0 { buttons |= X360Button::LEFT_SHOULDER; }
            if b & BTN_RB != 0 { buttons |= X360Button::RIGHT_SHOULDER; }
            if b & BTN_GUIDE != 0 { buttons |= X360Button::GUIDE; }
            if b & BTN_A != 0 { buttons |= X360Button::A; }
            if b & BTN_B != 0 { buttons |= X360Button::B; }
            if b & BTN_X != 0 { buttons |= X360Button::X; }
            if b & BTN_Y != 0 { buttons |= X360Button::Y; }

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

use crate::protocol::*;
use std::fmt;

#[derive(Debug)]
pub struct PadError(pub String);

impl fmt::Display for PadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)
    }
}

impl std::error::Error for PadError {}

// ---------------------------------------------------------------------------
// Linux backend (native kernel uinput via evdev — Xbox 360 compatible)
// ---------------------------------------------------------------------------
#[cfg(target_os = "linux")]
mod backend {
    use super::*;
    use evdev::uinput::{VirtualDevice, VirtualDeviceBuilder};
    use evdev::{AbsInfo, AttributeSet, BusType, EventType, InputEvent, InputId, Key, UinputAbsSetup, AbsoluteAxisType};

    pub struct VirtualPadBus;

    impl VirtualPadBus {
        pub fn connect() -> Result<Self, PadError> {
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

            let stick_info = AbsInfo::new(0, -32768, 32767, 16, 128, 0);
            let trigger_info = AbsInfo::new(0, 0, 255, 0, 0, 0);
            let hat_info = AbsInfo::new(0, -1, 1, 0, 0, 0);

            let device = VirtualDeviceBuilder::new()
                .map_err(|e| {
                    PadError(format!(
                        "Could not open /dev/uinput ({e}). Make sure your user has write access to /dev/uinput."
                    ))
                })?
                .name(label)
                .input_id(InputId::new(BusType::BUS_USB, 0x045e, 0x028e, 0x0110))
                .with_keys(&keys)
                .map_err(|e| PadError(format!("uinput keys setup failed: {e}")))?
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_X, stick_info))
                .map_err(|e| PadError(format!("uinput ABS_X failed: {e}")))?
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_Y, stick_info))
                .map_err(|e| PadError(format!("uinput ABS_Y failed: {e}")))?
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_RX, stick_info))
                .map_err(|e| PadError(format!("uinput ABS_RX failed: {e}")))?
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_RY, stick_info))
                .map_err(|e| PadError(format!("uinput ABS_RY failed: {e}")))?
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_Z, trigger_info))
                .map_err(|e| PadError(format!("uinput ABS_Z failed: {e}")))?
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_RZ, trigger_info))
                .map_err(|e| PadError(format!("uinput ABS_RZ failed: {e}")))?
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_HAT0X, hat_info))
                .map_err(|e| PadError(format!("uinput ABS_HAT0X failed: {e}")))?
                .with_absolute_axis(&UinputAbsSetup::new(AbsoluteAxisType::ABS_HAT0Y, hat_info))
                .map_err(|e| PadError(format!("uinput ABS_HAT0Y failed: {e}")))?
                .build()
                .map_err(|e| PadError(format!("uinput build failed: {e}")))?;

            Ok(VirtualPad { device })
        }
    }

    pub struct VirtualPad {
        device: VirtualDevice,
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
                .map_err(|e| PadError(format!("uinput emit failed: {e}")))
        }
    }
}

// ---------------------------------------------------------------------------
// Windows backend (ViGEmBus via vigem-client — same driver as Sunshine)
// ---------------------------------------------------------------------------
#[cfg(target_os = "windows")]
mod backend {
    use super::*;
    use std::sync::Arc;
    use vigem_client::{Client, TargetId, XButtons, XGamepad, Xbox360Wired};

    pub struct VirtualPadBus {
        client: Arc<Client>,
    }

    impl VirtualPadBus {
        pub fn connect() -> Result<Self, PadError> {
            let client = Client::connect().map_err(|e| {
                PadError(format!(
                    "Could not connect to ViGEmBus ({e:?}). Make sure ViGEmBus driver is installed."
                ))
            })?;
            Ok(Self {
                client: Arc::new(client),
            })
        }

        pub fn create_pad(&self, _label: &str) -> Result<VirtualPad, PadError> {
            let mut target = Xbox360Wired::new(Arc::clone(&self.client), TargetId::XBOX360_WIRED);
            target
                .plugin()
                .map_err(|e| PadError(format!("ViGEmBus plugin failed: {e:?}")))?;
            target
                .wait_ready()
                .map_err(|e| PadError(format!("ViGEmBus wait_ready failed: {e:?}")))?;
            Ok(VirtualPad { target })
        }
    }

    pub struct VirtualPad {
        target: Xbox360Wired<Arc<Client>>,
    }

    impl VirtualPad {
        pub fn update(&mut self, s: GamepadState) -> Result<(), PadError> {
            let mut raw: u16 = 0;
            let b = s.buttons;
            if b & BTN_DPAD_UP != 0 { raw |= XButtons::UP; }
            if b & BTN_DPAD_DOWN != 0 { raw |= XButtons::DOWN; }
            if b & BTN_DPAD_LEFT != 0 { raw |= XButtons::LEFT; }
            if b & BTN_DPAD_RIGHT != 0 { raw |= XButtons::RIGHT; }
            if b & BTN_START != 0 { raw |= XButtons::START; }
            if b & BTN_BACK != 0 { raw |= XButtons::BACK; }
            if b & BTN_LS != 0 { raw |= XButtons::LTHUMB; }
            if b & BTN_RS != 0 { raw |= XButtons::RTHUMB; }
            if b & BTN_LB != 0 { raw |= XButtons::LB; }
            if b & BTN_RB != 0 { raw |= XButtons::RB; }
            if b & BTN_GUIDE != 0 { raw |= XButtons::GUIDE; }
            if b & BTN_A != 0 { raw |= XButtons::A; }
            if b & BTN_B != 0 { raw |= XButtons::B; }
            if b & BTN_X != 0 { raw |= XButtons::X; }
            if b & BTN_Y != 0 { raw |= XButtons::Y; }

            let gamepad = XGamepad {
                buttons: XButtons { raw },
                left_trigger: s.lt,
                right_trigger: s.rt,
                thumb_lx: s.lx,
                thumb_ly: s.ly,
                thumb_rx: s.rx,
                thumb_ry: s.ry,
            };

            self.target
                .update(&gamepad)
                .map_err(|e| PadError(format!("ViGEmBus update failed: {e:?}")))
        }
    }

    impl Drop for VirtualPad {
        fn drop(&mut self) {
            let _ = self.target.unplug();
        }
    }
}

pub use backend::{VirtualPad, VirtualPadBus};

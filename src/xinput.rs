//! Native Windows XInput backend with dynamic `XInputGetStateEx` (ordinal 100) support
//! for Guide button capture, zero-overhead 1000 Hz active polling, instant `XInputSetState`
//! rumble, and bit-exact analog passthrough.
//!
//! Pure-Rust mapping and rumble safety timer logic is compiled under
//! `#[cfg(any(target_os = "windows", test))]` so unit tests run on both Linux and Windows.

use crate::protocol::{
    BTN_A, BTN_B, BTN_BACK, BTN_DPAD_DOWN, BTN_DPAD_LEFT, BTN_DPAD_RIGHT, BTN_DPAD_UP, BTN_GUIDE,
    BTN_LB, BTN_LS, BTN_RB, BTN_RS, BTN_START, BTN_X, BTN_Y, GamepadState, RumbleState,
};
use std::time::{Duration, Instant};

#[cfg_attr(not(target_os = "windows"), allow(dead_code))]
pub const XINPUT_MAX_SLOTS: usize = 4;
pub const RUMBLE_SAFETY_DURATION: Duration = Duration::from_millis(2500);

pub const XINPUT_DPAD_UP: u16 = 0x0001;
pub const XINPUT_DPAD_DOWN: u16 = 0x0002;
pub const XINPUT_DPAD_LEFT: u16 = 0x0004;
pub const XINPUT_DPAD_RIGHT: u16 = 0x0008;
pub const XINPUT_START: u16 = 0x0010;
pub const XINPUT_BACK: u16 = 0x0020;
pub const XINPUT_LS: u16 = 0x0040;
pub const XINPUT_RS: u16 = 0x0080;
pub const XINPUT_LB: u16 = 0x0100;
pub const XINPUT_RB: u16 = 0x0200;
pub const XINPUT_GUIDE: u16 = 0x0400;
pub const XINPUT_A: u16 = 0x1000;
pub const XINPUT_B: u16 = 0x2000;
pub const XINPUT_X: u16 = 0x4000;
pub const XINPUT_Y: u16 = 0x8000;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RawXInputGamepad {
    pub buttons: u16,
    pub left_trigger: u8,
    pub right_trigger: u8,
    pub thumb_lx: i16,
    pub thumb_ly: i16,
    pub thumb_rx: i16,
    pub thumb_ry: i16,
}

/// Bit-exact conversion from a raw `XINPUT_GAMEPAD` report to `padwarp`'s `GamepadState`,
/// including the Guide button exposed by `XInputGetStateEx`.
#[inline]
pub fn map_xinput_gamepad(g: RawXInputGamepad) -> GamepadState {
    let wb = g.buttons;
    let mut buttons = 0u16;
    if wb & XINPUT_DPAD_UP != 0 {
        buttons |= BTN_DPAD_UP;
    }
    if wb & XINPUT_DPAD_DOWN != 0 {
        buttons |= BTN_DPAD_DOWN;
    }
    if wb & XINPUT_DPAD_LEFT != 0 {
        buttons |= BTN_DPAD_LEFT;
    }
    if wb & XINPUT_DPAD_RIGHT != 0 {
        buttons |= BTN_DPAD_RIGHT;
    }
    if wb & XINPUT_START != 0 {
        buttons |= BTN_START;
    }
    if wb & XINPUT_BACK != 0 {
        buttons |= BTN_BACK;
    }
    if wb & XINPUT_LS != 0 {
        buttons |= BTN_LS;
    }
    if wb & XINPUT_RS != 0 {
        buttons |= BTN_RS;
    }
    if wb & XINPUT_LB != 0 {
        buttons |= BTN_LB;
    }
    if wb & XINPUT_RB != 0 {
        buttons |= BTN_RB;
    }
    if wb & XINPUT_GUIDE != 0 {
        buttons |= BTN_GUIDE;
    }
    if wb & XINPUT_A != 0 {
        buttons |= BTN_A;
    }
    if wb & XINPUT_B != 0 {
        buttons |= BTN_B;
    }
    if wb & XINPUT_X != 0 {
        buttons |= BTN_X;
    }
    if wb & XINPUT_Y != 0 {
        buttons |= BTN_Y;
    }

    GamepadState {
        buttons,
        lt: g.left_trigger,
        rt: g.right_trigger,
        lx: g.thumb_lx,
        ly: g.thumb_ly,
        rx: g.thumb_rx,
        ry: g.thumb_ry,
    }
}

/// Scales 8-bit protocol motor intensities (`0..=255`) into 16-bit XInput motor speeds (`0..=65535`).
#[inline]
pub fn rumble_to_xinput_motors(rumble: RumbleState) -> (u16, u16) {
    (
        u16::from(rumble.large).saturating_mul(257),
        u16::from(rumble.small).saturating_mul(257),
    )
}

/// Tracks the safety timeout for continuous non-zero rumble so motors never get stuck on
/// if the server disappears without sending a stop packet.
#[derive(Debug, Default, Clone, Copy)]
pub struct RumbleSafetyTimer {
    expires_at: Option<Instant>,
}

impl RumbleSafetyTimer {
    pub fn set(&mut self, rumble: RumbleState, now: Instant) {
        if rumble.large == 0 && rumble.small == 0 {
            self.expires_at = None;
        } else {
            self.expires_at = now.checked_add(RUMBLE_SAFETY_DURATION);
        }
    }

    pub fn clear(&mut self) {
        self.expires_at = None;
    }

    pub fn take_expired(&mut self, now: Instant) -> bool {
        if self.expires_at.is_some_and(|t| now >= t) {
            self.expires_at = None;
            true
        } else {
            false
        }
    }

    pub fn is_active(&self) -> bool {
        self.expires_at.is_some()
    }
}

// ---------------------------------------------------------------------------
// Windows native XInput backend
// ---------------------------------------------------------------------------
#[cfg(target_os = "windows")]
mod win {
    use super::*;
    use windows::Win32::Foundation::{ERROR_SUCCESS, FreeLibrary, HMODULE};
    use windows::Win32::System::LibraryLoader::{GetProcAddress, LoadLibraryW};
    use windows::Win32::UI::Input::XboxController::{
        XINPUT_STATE, XINPUT_VIBRATION, XInputGetState, XInputSetState,
    };
    use windows::core::{PCSTR, w};

    const XINPUT_RESCAN_INTERVAL: Duration = Duration::from_millis(500);

    type XInputGetStateExFn = unsafe extern "system" fn(u32, *mut XINPUT_STATE) -> u32;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum SlotPoll {
        Connected(GamepadState),
        Disconnected,
        Skipped,
    }

    pub struct XInputManager {
        xinput_dll: Option<HMODULE>,
        get_state_ex: Option<XInputGetStateExFn>,
        connected: [bool; XINPUT_MAX_SLOTS],
        last_packet_number: [Option<u32>; XINPUT_MAX_SLOTS],
        last_state: [GamepadState; XINPUT_MAX_SLOTS],
        rumble_timers: [RumbleSafetyTimer; XINPUT_MAX_SLOTS],
        last_rescan: Option<Instant>,
    }

    impl Default for XInputManager {
        fn default() -> Self {
            Self::new()
        }
    }

    /// Tries loading undocumented `XInputGetStateEx` (ordinal 100) from `xinput1_4.dll`
    /// so the Guide/Xbox button is forwarded alongside all standard XInput controls.
    fn load_xinput_get_state_ex() -> (Option<HMODULE>, Option<XInputGetStateExFn>) {
        let Ok(hmod) = (unsafe { LoadLibraryW(w!("xinput1_4.dll")) }) else {
            return (None, None);
        };
        if hmod.is_invalid() {
            return (None, None);
        }
        let Some(proc) =
            (unsafe { GetProcAddress(hmod, PCSTR(core::ptr::without_provenance(100))) })
        else {
            let _ = unsafe { FreeLibrary(hmod) };
            return (None, None);
        };
        let func = unsafe {
            core::mem::transmute::<unsafe extern "system" fn() -> isize, XInputGetStateExFn>(proc)
        };
        (Some(hmod), Some(func))
    }

    impl XInputManager {
        pub fn new() -> Self {
            let (xinput_dll, get_state_ex) = load_xinput_get_state_ex();

            Self {
                xinput_dll,
                get_state_ex,
                connected: [false; XINPUT_MAX_SLOTS],
                last_packet_number: [None; XINPUT_MAX_SLOTS],
                last_state: [GamepadState::default(); XINPUT_MAX_SLOTS],
                rumble_timers: [RumbleSafetyTimer::default(); XINPUT_MAX_SLOTS],
                last_rescan: None,
            }
        }

        pub fn poll_slots(
            &mut self,
            now: Instant,
            force_rescan: bool,
        ) -> [SlotPoll; XINPUT_MAX_SLOTS] {
            let rescan_disconnected = force_rescan
                || self
                    .last_rescan
                    .is_none_or(|t| now.duration_since(t) >= XINPUT_RESCAN_INTERVAL);
            if rescan_disconnected {
                self.last_rescan = Some(now);
            }

            let mut out = [SlotPoll::Skipped; XINPUT_MAX_SLOTS];
            for (slot, result) in out.iter_mut().enumerate() {
                let was_connected = self.connected.get(slot).copied().unwrap_or(false);
                if !was_connected && !rescan_disconnected {
                    continue;
                }

                let (res, state) = self.query_slot(slot);
                if res == ERROR_SUCCESS.0 {
                    *result = self.on_slot_connected(slot, &state);
                } else if was_connected {
                    *result = self.on_slot_disconnected(slot);
                }
            }

            out
        }

        fn query_slot(&self, slot: usize) -> (u32, XINPUT_STATE) {
            let mut state = XINPUT_STATE::default();
            let res = unsafe {
                match self.get_state_ex {
                    Some(f) => f(slot as u32, &mut state),
                    None => XInputGetState(slot as u32, &mut state),
                }
            };
            (res, state)
        }

        fn on_slot_connected(&mut self, slot: usize, state: &XINPUT_STATE) -> SlotPoll {
            let (Some(conn), Some(last_pkt), Some(last_st)) = (
                self.connected.get_mut(slot),
                self.last_packet_number.get_mut(slot),
                self.last_state.get_mut(slot),
            ) else {
                return SlotPoll::Skipped;
            };
            *conn = true;
            if *last_pkt != Some(state.dwPacketNumber) {
                let g = state.Gamepad;
                *last_st = map_xinput_gamepad(RawXInputGamepad {
                    buttons: g.wButtons.0,
                    left_trigger: g.bLeftTrigger,
                    right_trigger: g.bRightTrigger,
                    thumb_lx: g.sThumbLX,
                    thumb_ly: g.sThumbLY,
                    thumb_rx: g.sThumbRX,
                    thumb_ry: g.sThumbRY,
                });
                *last_pkt = Some(state.dwPacketNumber);
            }
            SlotPoll::Connected(*last_st)
        }

        fn on_slot_disconnected(&mut self, slot: usize) -> SlotPoll {
            if let Some(conn) = self.connected.get_mut(slot) {
                *conn = false;
            }
            if let Some(last_pkt) = self.last_packet_number.get_mut(slot) {
                *last_pkt = None;
            }
            if let Some(last_st) = self.last_state.get_mut(slot) {
                *last_st = GamepadState::default();
            }
            if let Some(timer) = self.rumble_timers.get_mut(slot) {
                timer.clear();
            }
            SlotPoll::Disconnected
        }

        pub fn set_rumble(&mut self, slot: u8, rumble: RumbleState, now: Instant) {
            let Some(timer) = self.rumble_timers.get_mut(usize::from(slot)) else {
                return;
            };
            timer.set(rumble, now);
            let (left, right) = rumble_to_xinput_motors(rumble);
            let vib = XINPUT_VIBRATION {
                wLeftMotorSpeed: left,
                wRightMotorSpeed: right,
            };
            let _ = unsafe { XInputSetState(u32::from(slot), &vib) };
        }

        pub fn tick_rumble_safety(&mut self, now: Instant) -> [bool; XINPUT_MAX_SLOTS] {
            let mut expired = [false; XINPUT_MAX_SLOTS];
            for (slot, (flag, timer)) in expired
                .iter_mut()
                .zip(self.rumble_timers.iter_mut())
                .enumerate()
            {
                if timer.take_expired(now) {
                    let vib = XINPUT_VIBRATION::default();
                    let _ = unsafe { XInputSetState(slot as u32, &vib) };
                    *flag = true;
                }
            }
            expired
        }

        pub fn stop_all_rumble(&mut self) {
            let vib = XINPUT_VIBRATION::default();
            for (slot, timer) in self.rumble_timers.iter_mut().enumerate() {
                if timer.is_active() {
                    timer.clear();
                    let _ = unsafe { XInputSetState(slot as u32, &vib) };
                }
            }
        }
    }

    impl Drop for XInputManager {
        fn drop(&mut self) {
            self.stop_all_rumble();
            if let Some(hmod) = self.xinput_dll.take() {
                let _ = unsafe { FreeLibrary(hmod) };
            }
        }
    }
}

#[cfg(target_os = "windows")]
pub use win::{SlotPoll, XInputManager};

// ---------------------------------------------------------------------------
// Cross-platform unit tests (run on both Linux and Windows)
// ---------------------------------------------------------------------------
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn map_xinput_gamepad_maps_all_buttons_including_guide_and_raw_axes() {
        let all_buttons = XINPUT_DPAD_UP
            | XINPUT_DPAD_DOWN
            | XINPUT_DPAD_LEFT
            | XINPUT_DPAD_RIGHT
            | XINPUT_START
            | XINPUT_BACK
            | XINPUT_LS
            | XINPUT_RS
            | XINPUT_LB
            | XINPUT_RB
            | XINPUT_GUIDE
            | XINPUT_A
            | XINPUT_B
            | XINPUT_X
            | XINPUT_Y;
        let state = map_xinput_gamepad(RawXInputGamepad {
            buttons: all_buttons,
            left_trigger: 127,
            right_trigger: 255,
            thumb_lx: -32768,
            thumb_ly: 32767,
            thumb_rx: 1234,
            thumb_ry: -5678,
        });
        let expected_buttons = BTN_DPAD_UP
            | BTN_DPAD_DOWN
            | BTN_DPAD_LEFT
            | BTN_DPAD_RIGHT
            | BTN_START
            | BTN_BACK
            | BTN_LS
            | BTN_RS
            | BTN_LB
            | BTN_RB
            | BTN_GUIDE
            | BTN_A
            | BTN_B
            | BTN_X
            | BTN_Y;
        assert_eq!(state.buttons, expected_buttons);
        assert_eq!(state.lt, 127);
        assert_eq!(state.rt, 255);
        assert_eq!(state.lx, -32768);
        assert_eq!(state.ly, 32767);
        assert_eq!(state.rx, 1234);
        assert_eq!(state.ry, -5678);
    }

    #[test]
    fn rumble_to_xinput_motors_scales_full_range() {
        assert_eq!(
            rumble_to_xinput_motors(RumbleState { large: 0, small: 0 }),
            (0, 0)
        );
        assert_eq!(
            rumble_to_xinput_motors(RumbleState {
                large: 1,
                small: 128
            }),
            (257, 32896)
        );
        assert_eq!(
            rumble_to_xinput_motors(RumbleState {
                large: 255,
                small: 255
            }),
            (u16::MAX, u16::MAX)
        );
    }

    #[test]
    fn rumble_safety_timer_expires_refreshes_and_clears() {
        let t0 = Instant::now();
        let mut timer = RumbleSafetyTimer::default();
        assert!(!timer.is_active());
        assert!(!timer.take_expired(t0));

        timer.set(
            RumbleState {
                large: 200,
                small: 0,
            },
            t0,
        );
        assert!(timer.is_active());
        assert!(!timer.take_expired(t0 + RUMBLE_SAFETY_DURATION - Duration::from_millis(1)));

        // Refreshing extends the deadline.
        let t1 = t0 + Duration::from_secs(1);
        timer.set(
            RumbleState {
                large: 200,
                small: 0,
            },
            t1,
        );
        assert!(!timer.take_expired(t0 + RUMBLE_SAFETY_DURATION));
        assert!(timer.take_expired(t1 + RUMBLE_SAFETY_DURATION));
        assert!(!timer.is_active());

        // Setting zero or clearing cancels the timer.
        timer.set(RumbleState { large: 0, small: 1 }, t0);
        assert!(timer.is_active());
        timer.set(RumbleState::default(), t0);
        assert!(!timer.is_active());

        timer.set(RumbleState { large: 1, small: 1 }, t0);
        timer.clear();
        assert!(!timer.is_active());
    }
}

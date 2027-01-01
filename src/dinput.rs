//! Native Windows DirectInput8 backend with `IsXInputDevice` deduplication, SDL2
//! `gamecontrollerdb.txt` mapping support, built-in profiles for common non-XInput
//! controllers, and a generic USB 12-button fallback mapper.
//!
//! Pure-Rust mapping, normalization, POV conversion, and XInput-path matching logic
//! is compiled under `#[cfg(any(target_os = "windows", test))]` so all unit tests run
//! on both Linux and Windows.

use crate::protocol::{
    BTN_A, BTN_B, BTN_BACK, BTN_DPAD_DOWN, BTN_DPAD_LEFT, BTN_DPAD_RIGHT, BTN_DPAD_UP, BTN_GUIDE,
    BTN_LB, BTN_LS, BTN_RB, BTN_RS, BTN_START, BTN_X, BTN_Y, GamepadState,
};
use std::collections::HashSet;

pub const AXIS_X: usize = 0;
pub const AXIS_Y: usize = 1;
pub const AXIS_Z: usize = 2;
pub const AXIS_RX: usize = 3;
pub const AXIS_RY: usize = 4;
pub const AXIS_RZ: usize = 5;
#[cfg(target_os = "windows")]
pub const AXIS_SLIDER0: usize = 6;
#[cfg(target_os = "windows")]
pub const AXIS_SLIDER1: usize = 7;

/// Platform-independent representation of a Win32 `GUID` (used for both
/// `guidInstance` to distinguish identical twin USB pads and `guidProduct`
/// to extract VID/PID and match controller profiles).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub struct RawGuid {
    pub data1: u32,
    pub data2: u16,
    pub data3: u16,
    pub data4: [u8; 8],
}

impl RawGuid {
    /// Extracts `(vid, pid)` from a DirectInput `guidProduct` GUID.
    /// Windows encodes USB HID product GUIDs as `data1 = (pid << 16) | vid`.
    #[inline]
    pub fn vid_pid(self) -> (u16, u16) {
        let vid = (self.data1 & 0xFFFF) as u16;
        let pid = ((self.data1 >> 16) & 0xFFFF) as u16;
        (vid, pid)
    }

    /// Lowercase 32-char hex string of the 16 little-endian GUID bytes.
    pub fn raw_hex(self) -> String {
        let mut bytes = [0u8; 16];
        bytes[0..4].copy_from_slice(&self.data1.to_le_bytes());
        bytes[4..6].copy_from_slice(&self.data2.to_le_bytes());
        bytes[6..8].copy_from_slice(&self.data3.to_le_bytes());
        bytes[8..16].copy_from_slice(&self.data4);
        let mut out = String::with_capacity(32);
        for b in bytes {
            use std::fmt::Write;
            let _ = write!(out, "{b:02x}");
        }
        out
    }

    /// Classic SDL2 Windows USB controller GUID derived from `(vid, pid)`.
    pub fn sdl_usb_hex(self) -> String {
        let (vid, pid) = self.vid_pid();
        format!(
            "03000000{:02x}{:02x}0000{:02x}{:02x}000000000000",
            vid & 0xFF,
            vid >> 8,
            pid & 0xFF,
            pid >> 8
        )
    }
}

// ---------------------------------------------------------------------------
// IsXInputDevice HID path helpers (zero WMI / COM overhead)
// ---------------------------------------------------------------------------

/// Returns `true` if a Windows Raw Input / HID device path belongs to an XInput
/// interface (contains `"IG_"`, case-insensitive).
#[inline]
pub fn is_xinput_device_path(path: &str) -> bool {
    path.as_bytes()
        .windows(3)
        .any(|w| w.eq_ignore_ascii_case(b"IG_"))
}

fn parse_hex_tag_u16(path: &str, tag: &[u8]) -> Option<u16> {
    path.as_bytes().windows(tag.len() + 4).find_map(|window| {
        let (head, hex) = window.split_at(tag.len());
        if !head.eq_ignore_ascii_case(tag) {
            return None;
        }
        u16::from_str_radix(std::str::from_utf8(hex).ok()?, 16).ok()
    })
}

/// Parses `VID_xxxx` and `PID_xxxx` (4 ASCII hex digits each, case-insensitive)
/// from a Windows HID device path.
pub fn parse_hid_vid_pid_from_device_path(path: &str) -> Option<(u16, u16)> {
    let vid = parse_hex_tag_u16(path, b"VID_")?;
    let pid = parse_hex_tag_u16(path, b"PID_")?;
    Some((vid, pid))
}

/// Returns `Some((vid, pid))` if `path` identifies an XInput-capable HID device.
pub fn extract_xinput_vid_pid(path: &str) -> Option<(u16, u16)> {
    if is_xinput_device_path(path) {
        parse_hid_vid_pid_from_device_path(path)
    } else {
        None
    }
}

/// Returns `true` if a DirectInput device's `guidProduct` matches any known
/// XInput `(vid, pid)` discovered via Raw Input.
#[inline]
pub fn is_xinput_guid(guid_product: RawGuid, xinput_vid_pids: &HashSet<(u16, u16)>) -> bool {
    xinput_vid_pids.contains(&guid_product.vid_pid())
}

// ---------------------------------------------------------------------------
// Axis ranges, normalization, and POV hat conversion
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DiAxisRange {
    pub min: i32,
    pub max: i32,
}

impl DiAxisRange {
    pub const DEFAULT: Self = Self {
        min: -32768,
        max: 32767,
    };
}

impl Default for DiAxisRange {
    fn default() -> Self {
        Self::DEFAULT
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct DiAxisCaps {
    pub present: [bool; 8],
    pub ranges: [DiAxisRange; 8],
}

/// Stack-allocated list of present axis slot indices (`0..8`), avoiding heap allocations
/// on the 1000 Hz DirectInput poll hot path.
struct AxisSlots {
    slots: [usize; 8],
    len: usize,
}

impl AxisSlots {
    #[inline]
    fn as_slice(&self) -> &[usize] {
        self.slots.get(..self.len).unwrap_or_default()
    }
}

impl DiAxisCaps {
    /// Returns the sorted slot indices (`0..8`) of all present axes in `DIJOYSTATE`
    /// order (`lX, lY, lZ, lRx, lRy, lRz, slider0, slider1`), matching SDL2's DirectInput
    /// `a0, a1, ...` numbering without heap allocation.
    fn sdl_axis_slots(&self) -> AxisSlots {
        let mut slots = [0usize; 8];
        let mut len = 0usize;
        for (idx, &is_present) in self.present.iter().enumerate() {
            if is_present && let Some(dst) = slots.get_mut(len) {
                *dst = idx;
                len += 1;
            }
        }
        AxisSlots { slots, len }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DiRawState {
    pub axes: [i32; 8],
    pub povs: [u32; 4],
    pub buttons: [u8; 32],
}

impl Default for DiRawState {
    fn default() -> Self {
        Self {
            axes: [0; 8],
            povs: [u32::MAX; 4],
            buttons: [0; 32],
        }
    }
}

/// Normalizes a raw DirectInput axis reading into `-32768..=32767` with no artificial
/// deadzone. Handles `-32768..=32767` directly, symmetric ranges (e.g., `-1000..=1000`)
/// preserving exact `0`, and unsigned ranges (e.g., `0..=65535`, `0..=255`).
#[inline]
pub fn normalize_axis_signed(raw: i32, range: DiAxisRange) -> i16 {
    if range.min >= range.max {
        return 0;
    }
    if range.min == -32768 && range.max == 32767 {
        return raw.clamp(-32768, 32767) as i16;
    }
    let clamped = raw.clamp(range.min, range.max);
    if i64::from(range.min) == -i64::from(range.max) {
        let norm = f64::from(clamped) / f64::from(range.max);
        let scaled = if norm >= 0.0 {
            norm * 32767.0
        } else {
            norm * 32768.0
        };
        scaled.round().clamp(-32768.0, 32767.0) as i16
    } else {
        let span = f64::from(range.max) - f64::from(range.min);
        let t = (f64::from(clamped) - f64::from(range.min)) / span;
        (t * 65535.0 - 32768.0).round().clamp(-32768.0, 32767.0) as i16
    }
}

/// Inverts a signed 16-bit axis without overflowing `i16::MIN` (`-32768 -> 32767`).
/// Matches `padwarp`'s XInput up-positive Y-axis convention (same transform as `virtual_pad.rs`).
#[inline]
pub fn invert_i16_axis(v: i16) -> i16 {
    (-(i32::from(v))).clamp(-32768, 32767) as i16
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HalfAxis {
    Positive,
    Negative,
}

/// Normalizes a DirectInput trigger axis reading into `0..=255` with no artificial deadzone.
pub fn normalize_axis_trigger(
    raw: i32,
    range: DiAxisRange,
    half: Option<HalfAxis>,
    inverted: bool,
) -> u8 {
    if range.min >= range.max {
        return 0;
    }
    match half {
        None => {
            let clamped = raw.clamp(range.min, range.max);
            let span = f64::from(range.max) - f64::from(range.min);
            let t = (f64::from(clamped) - f64::from(range.min)) / span;
            let val = (t * 255.0).round().clamp(0.0, 255.0) as u8;
            if inverted { 255 - val } else { val }
        }
        Some(HalfAxis::Positive) => {
            let mut s = normalize_axis_signed(raw, range);
            if inverted {
                s = invert_i16_axis(s);
            }
            if s > 0 {
                ((f64::from(s) / 32767.0) * 255.0).round().clamp(0.0, 255.0) as u8
            } else {
                0
            }
        }
        Some(HalfAxis::Negative) => {
            let mut s = normalize_axis_signed(raw, range);
            if inverted {
                s = invert_i16_axis(s);
            }
            if s < 0 {
                ((f64::from(-(i32::from(s))) / 32768.0) * 255.0)
                    .round()
                    .clamp(0.0, 255.0) as u8
            } else {
                0
            }
        }
    }
}

/// Converts a DirectInput POV hat value (hundredths of a degree, clockwise from North)
/// into `BTN_DPAD_*` flags. Handles both `0xFFFF` and `0xFFFFFFFF` centered sentinels.
#[inline]
pub fn pov_to_dpad_buttons(pov: u32) -> u16 {
    if (pov & 0xFFFF) == 0xFFFF || pov >= 36000 {
        return 0;
    }
    match pov {
        0..=2249 | 33750..=35999 => BTN_DPAD_UP,
        2250..=6749 => BTN_DPAD_UP | BTN_DPAD_RIGHT,
        6750..=11249 => BTN_DPAD_RIGHT,
        11250..=15749 => BTN_DPAD_DOWN | BTN_DPAD_RIGHT,
        15750..=20249 => BTN_DPAD_DOWN,
        20250..=24749 => BTN_DPAD_DOWN | BTN_DPAD_LEFT,
        24750..=29249 => BTN_DPAD_LEFT,
        29250..=33749 => BTN_DPAD_UP | BTN_DPAD_LEFT,
        _ => 0,
    }
}

/// Returns `true` if `pov` includes any direction bit in an SDL2 hat mask
/// (`1` = Up, `2` = Right, `4` = Down, `8` = Left).
#[inline]
pub fn pov_matches_sdl_mask(pov: u32, sdl_mask: u8) -> bool {
    let bits = pov_to_dpad_buttons(pov);
    (sdl_mask & 1 != 0 && bits & BTN_DPAD_UP != 0)
        || (sdl_mask & 2 != 0 && bits & BTN_DPAD_RIGHT != 0)
        || (sdl_mask & 4 != 0 && bits & BTN_DPAD_DOWN != 0)
        || (sdl_mask & 8 != 0 && bits & BTN_DPAD_LEFT != 0)
}

// ---------------------------------------------------------------------------
// SDL2 gamecontrollerdb.txt mapping parser, built-in profiles & fallback
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InputSource {
    Button(u8),
    Axis {
        index: u8,
        half: Option<HalfAxis>,
        inverted: bool,
    },
    Hat {
        hat: u8,
        mask: u8,
    },
}

fn parse_input_source(raw: &str) -> Option<InputSource> {
    let mut s = raw.trim();
    if s.is_empty() {
        return None;
    }

    let mut inverted = false;
    if let Some(stripped) = s.strip_suffix('~') {
        inverted = true;
        s = stripped;
    }

    let mut half = None;
    if let Some(stripped) = s.strip_prefix('+') {
        half = Some(HalfAxis::Positive);
        s = stripped;
    } else if let Some(stripped) = s.strip_prefix('-') {
        half = Some(HalfAxis::Negative);
        s = stripped;
    }

    if let Some(rest) = s.strip_prefix('b') {
        let index = rest.parse::<u8>().ok()?;
        return Some(InputSource::Button(index));
    }
    if let Some(rest) = s.strip_prefix('a') {
        let index = rest.parse::<u8>().ok()?;
        return Some(InputSource::Axis {
            index,
            half,
            inverted,
        });
    }
    if let Some(rest) = s.strip_prefix('h') {
        let (hat_s, mask_s) = rest.split_once('.')?;
        let hat = hat_s.parse::<u8>().ok()?;
        let mask = mask_s.parse::<u8>().ok()?;
        return Some(InputSource::Hat { hat, mask });
    }
    None
}

/// Extracts `(vid, pid)` from a 32-char lowercase SDL2 USB or Bluetooth controller GUID
/// (`0300xxxx<vid_le>0000<pid_le>0000...` or `0500xxxx<vid_le>0000<pid_le>0000...`,
/// supporting both classic and SDL 2.26+ CRC-prefixed entries).
fn parse_sdl_vid_pid(guid_hex: &str) -> Option<(u16, u16)> {
    if guid_hex.len() != 32
        || !guid_hex.is_ascii()
        || !(guid_hex.starts_with("0300") || guid_hex.starts_with("0500"))
    {
        return None;
    }
    if guid_hex.get(12..16) != Some("0000") || guid_hex.get(20..24) != Some("0000") {
        return None;
    }
    let vid = u16::from_str_radix(guid_hex.get(8..12)?, 16)
        .ok()?
        .swap_bytes();
    let pid = u16::from_str_radix(guid_hex.get(16..20)?, 16)
        .ok()?
        .swap_bytes();
    Some((vid, pid))
}

#[derive(Debug, Clone)]
pub struct ControllerMapping {
    pub guid: String,
    pub vid_pid: Option<(u16, u16)>,
    #[cfg_attr(not(target_os = "windows"), allow(dead_code))]
    pub name: String,
    buttons: Vec<(InputSource, u16)>,
    left_trigger: Option<InputSource>,
    right_trigger: Option<InputSource>,
    left_x: Option<InputSource>,
    left_y: Option<InputSource>,
    right_x: Option<InputSource>,
    right_y: Option<InputSource>,
}

impl ControllerMapping {
    /// Parses a single SDL2 `gamecontrollerdb.txt` line for Windows.
    /// Returns `None` for comments, empty lines, malformed entries, or non-Windows platforms.
    pub fn parse_sdl_line(line: &str) -> Option<Self> {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            return None;
        }
        let mut parts = trimmed.split(',');
        let guid = parts.next()?.trim().to_ascii_lowercase();
        let name = parts.next()?.trim().to_string();
        if guid.len() != 32 || !guid.bytes().all(|b| b.is_ascii_hexdigit()) {
            return None;
        }

        let mut mapping = Self {
            vid_pid: parse_sdl_vid_pid(&guid),
            guid,
            name,
            buttons: Vec::with_capacity(16),
            left_trigger: None,
            right_trigger: None,
            left_x: None,
            left_y: None,
            right_x: None,
            right_y: None,
        };

        let mut has_any_binding = false;
        for field in parts {
            let field = field.trim();
            if field.is_empty() {
                continue;
            }
            let Some((key, val)) = field.split_once(':') else {
                continue;
            };
            let key = key.trim();
            let val = val.trim();

            let is_platform = key.eq_ignore_ascii_case("platform");
            if is_platform && !val.eq_ignore_ascii_case("windows") {
                return None;
            }
            if is_platform {
                continue;
            }

            let Some(src) = parse_input_source(val) else {
                continue;
            };

            has_any_binding |= mapping.apply_binding(key, src);
        }

        has_any_binding.then_some(mapping)
    }

    /// Binds `src` to the SDL2 mapping key (`a`, `dpup`, `leftx`, ...).
    /// Returns `false` for unrecognised keys.
    fn apply_binding(&mut self, key: &str, src: InputSource) -> bool {
        match key {
            "a" => {
                self.buttons.push((src, BTN_A));
                true
            }
            "b" => {
                self.buttons.push((src, BTN_B));
                true
            }
            "x" => {
                self.buttons.push((src, BTN_X));
                true
            }
            "y" => {
                self.buttons.push((src, BTN_Y));
                true
            }
            "leftshoulder" => {
                self.buttons.push((src, BTN_LB));
                true
            }
            "rightshoulder" => {
                self.buttons.push((src, BTN_RB));
                true
            }
            "back" => {
                self.buttons.push((src, BTN_BACK));
                true
            }
            "start" => {
                self.buttons.push((src, BTN_START));
                true
            }
            "guide" => {
                self.buttons.push((src, BTN_GUIDE));
                true
            }
            "leftstick" => {
                self.buttons.push((src, BTN_LS));
                true
            }
            "rightstick" => {
                self.buttons.push((src, BTN_RS));
                true
            }
            "dpup" => {
                self.buttons.push((src, BTN_DPAD_UP));
                true
            }
            "dpdown" => {
                self.buttons.push((src, BTN_DPAD_DOWN));
                true
            }
            "dpleft" => {
                self.buttons.push((src, BTN_DPAD_LEFT));
                true
            }
            "dpright" => {
                self.buttons.push((src, BTN_DPAD_RIGHT));
                true
            }
            "lefttrigger" => {
                self.left_trigger = Some(src);
                true
            }
            "righttrigger" => {
                self.right_trigger = Some(src);
                true
            }
            "leftx" => {
                self.left_x = Some(src);
                true
            }
            "lefty" => {
                self.left_y = Some(src);
                true
            }
            "rightx" => {
                self.right_x = Some(src);
                true
            }
            "righty" => {
                self.right_y = Some(src);
                true
            }
            _ => false,
        }
    }

    fn resolve_axis(
        raw: &DiRawState,
        caps: &DiAxisCaps,
        slots: &[usize],
        index: u8,
    ) -> Option<(i32, DiAxisRange)> {
        let slot = *slots.get(usize::from(index))?;
        Some((*raw.axes.get(slot)?, *caps.ranges.get(slot)?))
    }

    fn eval_axis_button(
        raw: &DiRawState,
        caps: &DiAxisCaps,
        slots: &[usize],
        index: u8,
        half: Option<HalfAxis>,
        inverted: bool,
    ) -> bool {
        let Some((val, range)) = Self::resolve_axis(raw, caps, slots, index) else {
            return false;
        };
        let mut s = normalize_axis_signed(val, range);
        if inverted {
            s = invert_i16_axis(s);
        }
        match half {
            Some(HalfAxis::Negative) => s < -16384,
            _ => s > 16384,
        }
    }

    fn eval_button(src: InputSource, raw: &DiRawState, caps: &DiAxisCaps, slots: &[usize]) -> bool {
        match src {
            InputSource::Button(idx) => raw
                .buttons
                .get(usize::from(idx))
                .is_some_and(|&v| (v & 0x80) != 0),
            InputSource::Hat { hat, mask } => raw
                .povs
                .get(usize::from(hat))
                .is_some_and(|&pov| pov_matches_sdl_mask(pov, mask)),
            InputSource::Axis {
                index,
                half,
                inverted,
            } => Self::eval_axis_button(raw, caps, slots, index, half, inverted),
        }
    }

    fn eval_trigger(src: InputSource, raw: &DiRawState, caps: &DiAxisCaps, slots: &[usize]) -> u8 {
        match src {
            InputSource::Button(idx) => {
                if raw
                    .buttons
                    .get(usize::from(idx))
                    .is_some_and(|&v| (v & 0x80) != 0)
                {
                    255
                } else {
                    0
                }
            }
            InputSource::Hat { hat, mask } => {
                if raw
                    .povs
                    .get(usize::from(hat))
                    .is_some_and(|&pov| pov_matches_sdl_mask(pov, mask))
                {
                    255
                } else {
                    0
                }
            }
            InputSource::Axis {
                index,
                half,
                inverted,
            } => {
                let Some((val, range)) = Self::resolve_axis(raw, caps, slots, index) else {
                    return 0;
                };
                normalize_axis_trigger(val, range, half, inverted)
            }
        }
    }

    fn eval_stick(
        src: InputSource,
        raw: &DiRawState,
        caps: &DiAxisCaps,
        slots: &[usize],
        invert_default: bool,
    ) -> i16 {
        let InputSource::Axis {
            index,
            half,
            inverted,
        } = src
        else {
            return 0;
        };
        let Some((val, range)) = Self::resolve_axis(raw, caps, slots, index) else {
            return 0;
        };
        let mut s = match half {
            None => normalize_axis_signed(val, range),
            Some(h) => {
                let mag = normalize_axis_trigger(val, range, Some(h), false);
                ((f64::from(mag) / 255.0) * 32767.0).round() as i16
            }
        };
        if invert_default ^ inverted {
            s = invert_i16_axis(s);
        }
        s
    }

    /// Maps a raw DirectInput state into `padwarp`'s XInput-convention `GamepadState`.
    /// DirectInput and SDL Y-axes are down-positive, so `left_y`/`right_y` are inverted
    /// unless overridden with a trailing `~` in the binding.
    pub fn apply(&self, raw: &DiRawState, caps: &DiAxisCaps) -> GamepadState {
        let slots_buf = caps.sdl_axis_slots();
        let slots = slots_buf.as_slice();
        let mut buttons = 0u16;
        for &(src, mask) in &self.buttons {
            if Self::eval_button(src, raw, caps, slots) {
                buttons |= mask;
            }
        }

        let lt = self
            .left_trigger
            .map_or(0, |s| Self::eval_trigger(s, raw, caps, slots));
        let rt = self
            .right_trigger
            .map_or(0, |s| Self::eval_trigger(s, raw, caps, slots));
        let lx = self
            .left_x
            .map_or(0, |s| Self::eval_stick(s, raw, caps, slots, false));
        let ly = self
            .left_y
            .map_or(0, |s| Self::eval_stick(s, raw, caps, slots, true));
        let rx = self
            .right_x
            .map_or(0, |s| Self::eval_stick(s, raw, caps, slots, false));
        let ry = self
            .right_y
            .map_or(0, |s| Self::eval_stick(s, raw, caps, slots, true));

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
}

/// Generic fallback mapper for unknown DirectInput USB gamepads.
///
/// Follows the standard 12-button PS2-style USB DirectInput layout:
/// - Face buttons: `b0` = Y (Triangle), `b1` = B (Circle), `b2` = A (Cross), `b3` = X (Square)
/// - Shoulders/triggers: `b4` = LB, `b5` = RB, `b6` = LT (255), `b7` = RT (255)
/// - System/sticks: `b8` = Back/Select, `b9` = Start, `b10` = LS, `b11` = RS, `b12` = Guide
/// - POV hat 0 (`rgdwPOV[0]`) -> D-Pad bitmask
/// - Left stick: `lX` / `lY` (Y inverted to match XInput up-positive)
/// - Right stick: prefers `lZ`/`lRz` (most 4-axis USB pads), falls back to `lRx`/`lRy`,
///   then `lZ`/`lRx` or `lRx`/`lRz` (Y inverted to match XInput up-positive).
/// - Unused analog axes are never blindly bound to triggers to prevent stuck 50% triggers.
pub fn map_generic_fallback(raw: &DiRawState, caps: &DiAxisCaps) -> GamepadState {
    let pressed = |idx: usize| -> bool { raw.buttons.get(idx).is_some_and(|&v| (v & 0x80) != 0) };
    let has_axis = |slot: usize| -> bool { caps.present.get(slot).copied().unwrap_or(false) };
    let read_axis = |slot: usize| -> i16 {
        let (Some(&val), Some(&range)) = (raw.axes.get(slot), caps.ranges.get(slot)) else {
            return 0;
        };
        normalize_axis_signed(val, range)
    };

    let mut buttons = pov_to_dpad_buttons(raw.povs.first().copied().unwrap_or(u32::MAX));
    if pressed(0) {
        buttons |= BTN_Y;
    }
    if pressed(1) {
        buttons |= BTN_B;
    }
    if pressed(2) {
        buttons |= BTN_A;
    }
    if pressed(3) {
        buttons |= BTN_X;
    }
    if pressed(4) {
        buttons |= BTN_LB;
    }
    if pressed(5) {
        buttons |= BTN_RB;
    }
    if pressed(8) {
        buttons |= BTN_BACK;
    }
    if pressed(9) {
        buttons |= BTN_START;
    }
    if pressed(10) {
        buttons |= BTN_LS;
    }
    if pressed(11) {
        buttons |= BTN_RS;
    }
    if pressed(12) {
        buttons |= BTN_GUIDE;
    }

    let lt = if pressed(6) { 255 } else { 0 };
    let rt = if pressed(7) { 255 } else { 0 };

    let any_axis = caps.present.iter().any(|&p| p);
    let lx = if !any_axis || has_axis(AXIS_X) {
        read_axis(AXIS_X)
    } else {
        0
    };
    let ly = if !any_axis || has_axis(AXIS_Y) {
        invert_i16_axis(read_axis(AXIS_Y))
    } else {
        0
    };

    let right_pair = if has_axis(AXIS_Z) && has_axis(AXIS_RZ) {
        Some((AXIS_Z, AXIS_RZ))
    } else if has_axis(AXIS_RX) && has_axis(AXIS_RY) {
        Some((AXIS_RX, AXIS_RY))
    } else if has_axis(AXIS_Z) && has_axis(AXIS_RX) {
        Some((AXIS_Z, AXIS_RX))
    } else if has_axis(AXIS_RX) && has_axis(AXIS_RZ) {
        Some((AXIS_RX, AXIS_RZ))
    } else if !any_axis {
        Some((AXIS_Z, AXIS_RZ))
    } else {
        None
    };

    let (rx, ry) = right_pair.map_or((0, 0), |(rx_slot, ry_slot)| {
        (read_axis(rx_slot), invert_i16_axis(read_axis(ry_slot)))
    });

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

/// Formats raw DirectInput buttons, POV hat, and present normalized axes into a compact
/// string for `--inspect` diagnostics (e.g. `"btns=[b2,b4] pov0=0 axes=[a0=0,a1=0]"`).
pub fn format_raw_di_state(raw: &DiRawState, caps: &DiAxisCaps) -> String {
    use std::fmt::Write;
    let mut out = String::from("raw btns=[");
    let mut first_btn = true;
    for (idx, &v) in raw.buttons.iter().enumerate() {
        if (v & 0x80) != 0 {
            if !first_btn {
                out.push(',');
            }
            first_btn = false;
            let _ = write!(out, "b{idx}");
        }
    }
    out.push(']');
    if let Some(&pov0) = raw.povs.first()
        && (pov0 & 0xFFFF) != 0xFFFF
        && pov0 < 36000
    {
        let _ = write!(out, " pov0={pov0}");
    }
    let slots_buf = caps.sdl_axis_slots();
    let slots = slots_buf.as_slice();
    if !slots.is_empty() {
        out.push_str(" axes=[");
        for (a_idx, &slot) in slots.iter().enumerate() {
            let (Some(&raw_val), Some(&range)) = (raw.axes.get(slot), caps.ranges.get(slot)) else {
                continue;
            };
            if a_idx > 0 {
                out.push(',');
            }
            let val = normalize_axis_signed(raw_val, range);
            let _ = write!(out, "a{a_idx}={val}");
        }
        out.push(']');
    }
    out
}

/// Embedded Windows DirectInput SDL2 controller mappings for popular non-XInput gamepads.
const BUILTIN_SDL_MAPPINGS: &[&str] = &[
    // Sony DualShock 4 v1
    "030000004c050000c405000000000000,PS4 Controller,a:b1,b:b2,x:b0,y:b3,back:b8,guide:b12,start:b9,leftstick:b10,rightstick:b11,leftshoulder:b4,rightshoulder:b5,dpup:h0.1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,leftx:a0,lefty:a1,rightx:a2,righty:a5,lefttrigger:a3,righttrigger:a4,platform:Windows",
    // Sony DualShock 4 v2
    "030000004c050000cc09000000000000,PS4 Controller,a:b1,b:b2,x:b0,y:b3,back:b8,guide:b12,start:b9,leftstick:b10,rightstick:b11,leftshoulder:b4,rightshoulder:b5,dpup:h0.1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,leftx:a0,lefty:a1,rightx:a2,righty:a5,lefttrigger:a3,righttrigger:a4,platform:Windows",
    // Sony DualShock 4 Wireless Adapter
    "030000004c050000a00b000000000000,PS4 Wireless Adapter,a:b1,b:b2,x:b0,y:b3,back:b8,guide:b12,start:b9,leftstick:b10,rightstick:b11,leftshoulder:b4,rightshoulder:b5,dpup:h0.1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,leftx:a0,lefty:a1,rightx:a2,righty:a5,lefttrigger:a3,righttrigger:a4,platform:Windows",
    // Sony DualSense
    "030000004c050000e60c000000000000,PS5 Controller,a:b1,b:b2,x:b0,y:b3,back:b8,guide:b12,start:b9,leftstick:b10,rightstick:b11,leftshoulder:b4,rightshoulder:b5,dpup:h0.1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,leftx:a0,lefty:a1,rightx:a2,righty:a5,lefttrigger:a3,righttrigger:a4,platform:Windows",
    // Sony DualSense Edge
    "030000004c050000f20d000000000000,PS5 DualSense Edge,a:b1,b:b2,x:b0,y:b3,back:b8,guide:b12,start:b9,leftstick:b10,rightstick:b11,leftshoulder:b4,rightshoulder:b5,dpup:h0.1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,leftx:a0,lefty:a1,rightx:a2,righty:a5,lefttrigger:a3,righttrigger:a4,platform:Windows",
    // Nintendo Switch Pro Controller
    "030000007e0500000920000000000000,Nintendo Switch Pro Controller,a:b0,b:b1,x:b2,y:b3,back:b8,guide:b12,start:b9,leftstick:b10,rightstick:b11,leftshoulder:b4,rightshoulder:b5,lefttrigger:b6,righttrigger:b7,dpup:h0.1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,leftx:a0,lefty:a1,rightx:a2,righty:a3,platform:Windows",
    // Logitech Dual Action / F310 (DirectInput mode)
    "030000006d04000016c2000000000000,Logitech Dual Action,a:b1,b:b2,x:b0,y:b3,back:b8,start:b9,leftstick:b10,rightstick:b11,leftshoulder:b4,rightshoulder:b5,lefttrigger:b6,righttrigger:b7,dpup:h0.1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,leftx:a0,lefty:a1,rightx:a2,righty:a3,platform:Windows",
    // Logitech RumblePad 2 / F510 (DirectInput mode)
    "030000006d04000018c2000000000000,Logitech RumblePad 2,a:b1,b:b2,x:b0,y:b3,back:b8,start:b9,leftstick:b10,rightstick:b11,leftshoulder:b4,rightshoulder:b5,lefttrigger:b6,righttrigger:b7,dpup:h0.1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,leftx:a0,lefty:a1,rightx:a2,righty:a3,platform:Windows",
    // Logitech Cordless RumblePad 2 / F710 (DirectInput mode)
    "030000006d04000019c2000000000000,Logitech Cordless RumblePad 2,a:b1,b:b2,x:b0,y:b3,back:b8,start:b9,leftstick:b10,rightstick:b11,leftshoulder:b4,rightshoulder:b5,lefttrigger:b6,righttrigger:b7,dpup:h0.1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,leftx:a0,lefty:a1,rightx:a2,righty:a3,platform:Windows",
    // DragonRise Generic USB Joystick
    "03000000790000000600000000000000,DragonRise Generic USB Joystick,a:b2,b:b1,x:b3,y:b0,back:b8,start:b9,leftstick:b10,rightstick:b11,leftshoulder:b4,rightshoulder:b5,lefttrigger:b6,righttrigger:b7,dpup:h0.1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,leftx:a0,lefty:a1,rightx:a2,righty:a3,platform:Windows",
    // Twin USB Network Gamepad (0810:0001)
    "03000000100800000100000000000000,Twin USB Gamepad,a:b2,b:b1,x:b3,y:b0,back:b8,start:b9,leftstick:b10,rightstick:b11,leftshoulder:b6,rightshoulder:b7,lefttrigger:b4,righttrigger:b5,dpup:h0.1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,leftx:a0,lefty:a1,rightx:a2,righty:a3,platform:Windows",
    // Twin USB Network Gamepad (0810:0003)
    "03000000100800000300000000000000,Twin USB Gamepad,a:b2,b:b1,x:b3,y:b0,back:b8,start:b9,leftstick:b10,rightstick:b11,leftshoulder:b6,rightshoulder:b7,lefttrigger:b4,righttrigger:b5,dpup:h0.1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,leftx:a0,lefty:a1,rightx:a2,righty:a3,platform:Windows",
    // ShanWan PS3/PC Gamepad
    "03000000632500002605000000000000,ShanWan PS3/PC Gamepad,a:b2,b:b1,x:b3,y:b0,back:b8,start:b9,leftstick:b10,rightstick:b11,leftshoulder:b4,rightshoulder:b5,lefttrigger:b6,righttrigger:b7,dpup:h0.1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,leftx:a0,lefty:a1,rightx:a2,righty:a3,platform:Windows",
];

#[cfg(target_os = "windows")]
#[derive(Debug, Clone, Copy)]
enum MappingRef {
    User(usize),
    Builtin(usize),
}

pub struct MappingDb {
    user_mappings: Vec<ControllerMapping>,
    builtin_mappings: Vec<ControllerMapping>,
}

impl MappingDb {
    pub fn from_builtin_and_custom(extra_config: Option<&str>) -> Self {
        let user_mappings = extra_config
            .into_iter()
            .flat_map(str::lines)
            .filter_map(ControllerMapping::parse_sdl_line)
            .collect();
        let mut builtin_mappings = Vec::with_capacity(BUILTIN_SDL_MAPPINGS.len());
        builtin_mappings.extend(
            BUILTIN_SDL_MAPPINGS
                .iter()
                .filter_map(|line| ControllerMapping::parse_sdl_line(line)),
        );
        Self {
            user_mappings,
            builtin_mappings,
        }
    }

    fn find_index_in(
        list: &[ControllerMapping],
        raw_hex: &str,
        sdl_hex: &str,
        vid_pid: (u16, u16),
    ) -> Option<usize> {
        if let Some(exact) = list
            .iter()
            .rposition(|m| m.guid == raw_hex || m.guid == sdl_hex)
        {
            return Some(exact);
        }
        if vid_pid != (0, 0) {
            return list.iter().rposition(|m| m.vid_pid == Some(vid_pid));
        }
        None
    }

    #[cfg(target_os = "windows")]
    fn find_ref(&self, product_guid: RawGuid) -> Option<MappingRef> {
        let raw_hex = product_guid.raw_hex();
        let sdl_hex = product_guid.sdl_usb_hex();
        let vid_pid = product_guid.vid_pid();
        if let Some(idx) = Self::find_index_in(&self.user_mappings, &raw_hex, &sdl_hex, vid_pid) {
            return Some(MappingRef::User(idx));
        }
        Self::find_index_in(&self.builtin_mappings, &raw_hex, &sdl_hex, vid_pid)
            .map(MappingRef::Builtin)
    }

    #[cfg(target_os = "windows")]
    fn get(&self, id: MappingRef) -> Option<&ControllerMapping> {
        match id {
            MappingRef::User(idx) => self.user_mappings.get(idx),
            MappingRef::Builtin(idx) => self.builtin_mappings.get(idx),
        }
    }

    /// Looks up a controller mapping by exact GUID (raw or SDL USB GUID) or `(vid, pid)`,
    /// prioritizing user overrides from `SDL_GAMECONTROLLERCONFIG` over built-in profiles.
    #[cfg(test)]
    pub fn find(&self, product_guid: RawGuid) -> Option<&ControllerMapping> {
        let raw_hex = product_guid.raw_hex();
        let sdl_hex = product_guid.sdl_usb_hex();
        let vid_pid = product_guid.vid_pid();
        Self::find_index_in(&self.user_mappings, &raw_hex, &sdl_hex, vid_pid)
            .and_then(|i| self.user_mappings.get(i))
            .or_else(|| {
                Self::find_index_in(&self.builtin_mappings, &raw_hex, &sdl_hex, vid_pid)
                    .and_then(|i| self.builtin_mappings.get(i))
            })
    }

    #[cfg(test)]
    pub fn map_state(
        &self,
        product_guid: RawGuid,
        raw: &DiRawState,
        caps: &DiAxisCaps,
    ) -> GamepadState {
        if let Some(mapping) = self.find(product_guid) {
            mapping.apply(raw, caps)
        } else {
            map_generic_fallback(raw, caps)
        }
    }
}

// ---------------------------------------------------------------------------
// Windows DirectInput8 backend (background-capable, zero external DLLs)
// ---------------------------------------------------------------------------
#[cfg(target_os = "windows")]
mod win {
    use super::*;
    use crate::protocol::RumbleState;
    use std::collections::HashMap;
    use std::ffi::c_void;
    use std::mem::{offset_of, size_of};
    use windows::Win32::Devices::HumanInterfaceDevice::{
        DI8DEVCLASS_GAMECTRL, DIDATAFORMAT, DIDEVICEINSTANCEW, DIDEVICEOBJECTINSTANCEW,
        DIDF_ABSAXIS, DIDFT_ABSAXIS, DIDFT_ANYINSTANCE, DIDFT_AXIS, DIDFT_BUTTON, DIDFT_POV,
        DIEDFL_ATTACHEDONLY, DIENUM_CONTINUE, DIERR_INPUTLOST, DIERR_NOTACQUIRED, DIERR_UNPLUGGED,
        DIJOYSTATE, DIOBJECTDATAFORMAT, DIPH_BYID, DIPH_DEVICE, DIPROPAXISMODE_ABS, DIPROPDWORD,
        DIPROPHEADER, DIPROPRANGE, DIRECTINPUT_VERSION, DISCL_BACKGROUND, DISCL_NONEXCLUSIVE,
        DirectInput8Create, GUID_POV, GUID_RxAxis, GUID_RyAxis, GUID_RzAxis, GUID_Slider,
        GUID_XAxis, GUID_YAxis, GUID_ZAxis, IDirectInput8W, IDirectInputDevice8W,
    };
    use windows::Win32::Foundation::{
        ERROR_INSUFFICIENT_BUFFER, GetLastError, HANDLE, HINSTANCE, HWND,
    };
    use windows::Win32::System::LibraryLoader::GetModuleHandleW;
    use windows::Win32::UI::Input::{
        GetRawInputDeviceInfoW, GetRawInputDeviceList, RAWINPUTDEVICELIST, RID_DEVICE_INFO,
        RIDI_DEVICEINFO, RIDI_DEVICENAME, RIM_TYPEHID,
    };
    use windows::Win32::UI::WindowsAndMessaging::{
        CreateWindowExW, DestroyWindow, WINDOW_EX_STYLE, WS_OVERLAPPED,
    };
    use windows::core::{BOOL, GUID, HRESULT, IUnknown, Interface, PCWSTR, w};

    const DIDFT_OPTIONAL: u32 = 0x8000_0000;

    // DirectInput MAKEDIPROP(n) passes small integer values as pointer-sized IDs rather than
    // pointers to 16-byte GUID structs.
    const DIPROP_AXISMODE_PTR: *const GUID = core::ptr::without_provenance(2);
    const DIPROP_RANGE_PTR: *const GUID = core::ptr::without_provenance(4);
    const DIPROP_DEADZONE_PTR: *const GUID = core::ptr::without_provenance(5);
    const DIPROP_SATURATION_PTR: *const GUID = core::ptr::without_provenance(6);

    const DIJOY_NUM_OBJS: usize = 8 + 4 + 32;

    fn guid_to_raw(g: GUID) -> RawGuid {
        RawGuid {
            data1: g.data1,
            data2: g.data2,
            data3: g.data3,
            data4: g.data4,
        }
    }

    fn raw_to_guid(r: RawGuid) -> GUID {
        GUID {
            data1: r.data1,
            data2: r.data2,
            data3: r.data3,
            data4: r.data4,
        }
    }

    fn utf16_to_string(buf: &[u16]) -> String {
        let len = buf.iter().position(|&c| c == 0).unwrap_or(buf.len());
        String::from_utf16_lossy(&buf[..len]).trim().to_string()
    }

    fn build_joystick_objects() -> [DIOBJECTDATAFORMAT; DIJOY_NUM_OBJS] {
        let mut objs = [DIOBJECTDATAFORMAT::default(); DIJOY_NUM_OBJS];
        let axis_defs: [(&GUID, usize); 8] = [
            (&GUID_XAxis, offset_of!(DIJOYSTATE, lX)),
            (&GUID_YAxis, offset_of!(DIJOYSTATE, lY)),
            (&GUID_ZAxis, offset_of!(DIJOYSTATE, lZ)),
            (&GUID_RxAxis, offset_of!(DIJOYSTATE, lRx)),
            (&GUID_RyAxis, offset_of!(DIJOYSTATE, lRy)),
            (&GUID_RzAxis, offset_of!(DIJOYSTATE, lRz)),
            (&GUID_Slider, offset_of!(DIJOYSTATE, rglSlider)),
            (
                &GUID_Slider,
                offset_of!(DIJOYSTATE, rglSlider) + size_of::<i32>(),
            ),
        ];

        for (dst, (guid, ofs)) in objs.iter_mut().zip(axis_defs) {
            *dst = DIOBJECTDATAFORMAT {
                pguid: guid,
                dwOfs: ofs as u32,
                dwType: DIDFT_AXIS | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL,
                dwFlags: 0,
            };
        }

        let pov_base = offset_of!(DIJOYSTATE, rgdwPOV);
        if let Some(pov_objs) = objs.get_mut(8..12) {
            for (i, dst) in pov_objs.iter_mut().enumerate() {
                *dst = DIOBJECTDATAFORMAT {
                    pguid: &GUID_POV,
                    dwOfs: (pov_base + i * size_of::<u32>()) as u32,
                    dwType: DIDFT_POV | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL,
                    dwFlags: 0,
                };
            }
        }

        let btn_base = offset_of!(DIJOYSTATE, rgbButtons);
        if let Some(btn_objs) = objs.get_mut(12..44) {
            for (i, dst) in btn_objs.iter_mut().enumerate() {
                *dst = DIOBJECTDATAFORMAT {
                    pguid: core::ptr::null(),
                    dwOfs: (btn_base + i) as u32,
                    dwType: DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL,
                    dwFlags: 0,
                };
            }
        }

        objs
    }

    /// Reads the device interface path of a Raw Input device, or `None` on failure.
    fn raw_input_device_path(device: HANDLE) -> Option<String> {
        let handle = Some(device);
        let mut name_len = 0u32;
        let probe = unsafe { GetRawInputDeviceInfoW(handle, RIDI_DEVICENAME, None, &mut name_len) };
        if probe == u32::MAX || name_len == 0 {
            return None;
        }

        let mut name_buf = vec![0u16; name_len as usize];
        let read = unsafe {
            GetRawInputDeviceInfoW(
                handle,
                RIDI_DEVICENAME,
                Some(name_buf.as_mut_ptr().cast::<c_void>()),
                &mut name_len,
            )
        };
        (read != u32::MAX).then(|| utf16_to_string(&name_buf))
    }

    /// Reads the HID `(vid, pid)` of a Raw Input device, ignoring zeroed or non-HID entries.
    fn raw_input_hid_vid_pid(device: HANDLE) -> Option<(u16, u16)> {
        let mut info = RID_DEVICE_INFO {
            cbSize: size_of::<RID_DEVICE_INFO>() as u32,
            ..Default::default()
        };
        let mut info_size = size_of::<RID_DEVICE_INFO>() as u32;
        let read = unsafe {
            GetRawInputDeviceInfoW(
                Some(device),
                RIDI_DEVICEINFO,
                Some((&mut info as *mut RID_DEVICE_INFO).cast::<c_void>()),
                &mut info_size,
            )
        };
        if read == u32::MAX || info.dwType != RIM_TYPEHID {
            return None;
        }
        let hid = unsafe { info.Anonymous.hid };
        let vid_pid = (hid.dwVendorId as u16, hid.dwProductId as u16);
        (vid_pid != (0, 0)).then_some(vid_pid)
    }

    /// Queries the Windows Raw Input device list for HID devices containing `"IG_"`
    /// and returns their `(vid, pid)` pairs for fast XInput deduplication without WMI.
    /// Returns `None` if enumeration fails (e.g. repeated hotplug races) so callers can
    /// skip this cycle instead of duplicating XInput devices as DirectInput.
    fn query_xinput_vid_pids() -> Option<HashSet<(u16, u16)>> {
        let mut xinput_ids = HashSet::new();
        let entry_size = size_of::<RAWINPUTDEVICELIST>() as u32;
        let mut count = 0u32;

        let res = unsafe { GetRawInputDeviceList(None, &mut count, entry_size) };
        if res == u32::MAX {
            return None;
        }
        if count == 0 {
            return Some(xinput_ids);
        }

        let mut list = Vec::new();
        let mut fetched = false;
        for _ in 0..3 {
            list.resize(count as usize, RAWINPUTDEVICELIST::default());
            let filled =
                unsafe { GetRawInputDeviceList(Some(list.as_mut_ptr()), &mut count, entry_size) };
            if filled != u32::MAX {
                list.truncate(filled as usize);
                fetched = true;
                break;
            }
            if unsafe { GetLastError() } != ERROR_INSUFFICIENT_BUFFER {
                return None;
            }
            count = 0;
            if unsafe { GetRawInputDeviceList(None, &mut count, entry_size) } == u32::MAX {
                return None;
            }
            if count == 0 {
                return Some(xinput_ids);
            }
        }
        if !fetched {
            return None;
        }

        for item in list {
            if item.dwType != RIM_TYPEHID {
                continue;
            }
            let Some(path) = raw_input_device_path(item.hDevice) else {
                continue;
            };
            if !is_xinput_device_path(&path) {
                continue;
            }
            xinput_ids.extend(extract_xinput_vid_pid(&path));
            xinput_ids.extend(raw_input_hid_vid_pid(item.hDevice));
        }

        Some(xinput_ids)
    }

    struct EnumeratedDevice {
        instance_guid: RawGuid,
        product_guid: RawGuid,
        name: String,
    }

    unsafe extern "system" fn enum_devices_callback(
        lpddi: *mut DIDEVICEINSTANCEW,
        pvref: *mut c_void,
    ) -> BOOL {
        if lpddi.is_null() || pvref.is_null() {
            return BOOL(DIENUM_CONTINUE as i32);
        }
        unsafe {
            let inst = &*lpddi;
            let list = &mut *(pvref.cast::<Vec<EnumeratedDevice>>());
            let mut name = utf16_to_string(&inst.tszInstanceName);
            if name.is_empty() {
                name = utf16_to_string(&inst.tszProductName);
            }
            if name.is_empty() {
                name = "DirectInput Gamepad".to_string();
            }
            list.push(EnumeratedDevice {
                instance_guid: guid_to_raw(inst.guidInstance),
                product_guid: guid_to_raw(inst.guidProduct),
                name,
            });
        }
        BOOL(DIENUM_CONTINUE as i32)
    }

    struct AxisEnumContext<'a> {
        device: &'a IDirectInputDevice8W,
        caps: &'a mut DiAxisCaps,
        slider_seen: usize,
        pov_count: usize,
    }

    fn axis_slot_for_object(guid_type: GUID, slider_seen: &mut usize) -> Option<usize> {
        if guid_type == GUID_XAxis {
            Some(AXIS_X)
        } else if guid_type == GUID_YAxis {
            Some(AXIS_Y)
        } else if guid_type == GUID_ZAxis {
            Some(AXIS_Z)
        } else if guid_type == GUID_RxAxis {
            Some(AXIS_RX)
        } else if guid_type == GUID_RyAxis {
            Some(AXIS_RY)
        } else if guid_type == GUID_RzAxis {
            Some(AXIS_RZ)
        } else if guid_type == GUID_Slider {
            let slot = AXIS_SLIDER0.saturating_add(*slider_seen);
            *slider_seen = slider_seen.saturating_add(1);
            (slot <= AXIS_SLIDER1).then_some(slot)
        } else {
            None
        }
    }

    unsafe extern "system" fn enum_objects_callback(
        lpddoi: *mut DIDEVICEOBJECTINSTANCEW,
        pvref: *mut c_void,
    ) -> BOOL {
        if lpddoi.is_null() || pvref.is_null() {
            return BOOL(DIENUM_CONTINUE as i32);
        }
        unsafe {
            let obj = &*lpddoi;
            let ctx = &mut *(pvref.cast::<AxisEnumContext<'_>>());
            if (obj.dwType & DIDFT_POV) != 0 || obj.guidType == GUID_POV {
                ctx.pov_count = ctx.pov_count.saturating_add(1).min(4);
                return BOOL(DIENUM_CONTINUE as i32);
            }
            let Some(slot) = axis_slot_for_object(obj.guidType, &mut ctx.slider_seen) else {
                return BOOL(DIENUM_CONTINUE as i32);
            };
            let (Some(present_slot), Some(range_slot)) = (
                ctx.caps.present.get_mut(slot),
                ctx.caps.ranges.get_mut(slot),
            ) else {
                return BOOL(DIENUM_CONTINUE as i32);
            };
            *present_slot = true;

            let mut range = DIPROPRANGE {
                diph: DIPROPHEADER {
                    dwSize: size_of::<DIPROPRANGE>() as u32,
                    dwHeaderSize: size_of::<DIPROPHEADER>() as u32,
                    dwObj: obj.dwType,
                    dwHow: DIPH_BYID,
                },
                lMin: -32768,
                lMax: 32767,
            };

            if ctx
                .device
                .SetProperty(DIPROP_RANGE_PTR, &mut range.diph)
                .is_ok()
            {
                *range_slot = DiAxisRange {
                    min: -32768,
                    max: 32767,
                };
            } else if ctx
                .device
                .GetProperty(DIPROP_RANGE_PTR, &mut range.diph)
                .is_ok()
            {
                *range_slot = DiAxisRange {
                    min: range.lMin,
                    max: range.lMax,
                };
            } else {
                *range_slot = DiAxisRange::DEFAULT;
            }
        }
        BOOL(DIENUM_CONTINUE as i32)
    }

    fn set_device_dword_prop(device: &IDirectInputDevice8W, prop: *const GUID, value: u32) {
        let mut dw = DIPROPDWORD {
            diph: DIPROPHEADER {
                dwSize: size_of::<DIPROPDWORD>() as u32,
                dwHeaderSize: size_of::<DIPROPHEADER>() as u32,
                dwObj: 0,
                dwHow: DIPH_DEVICE,
            },
            dwData: value,
        };
        let _ = unsafe { device.SetProperty(prop, &mut dw.diph) };
    }

    fn joystate_to_raw(js: &DIJOYSTATE, pov_count: usize) -> DiRawState {
        let mut povs = js.rgdwPOV;
        if let Some(tail) = povs.get_mut(pov_count.min(4)..) {
            tail.fill(u32::MAX);
        }
        DiRawState {
            axes: [
                js.lX,
                js.lY,
                js.lZ,
                js.lRx,
                js.lRy,
                js.lRz,
                js.rglSlider[0],
                js.rglSlider[1],
            ],
            povs,
            buttons: js.rgbButtons,
        }
    }

    const MAX_CONSECUTIVE_TRANSIENT_ERRORS: u32 = 200;

    struct DiDevice {
        device: IDirectInputDevice8W,
        caps: DiAxisCaps,
        pov_count: usize,
        mapping: Option<MappingRef>,
        consecutive_errors: u32,
    }

    impl Drop for DiDevice {
        fn drop(&mut self) {
            let _ = unsafe { self.device.Unacquire() };
        }
    }

    pub struct DiAddedDevice {
        pub guid: RawGuid,
        pub vid_pid: (u16, u16),
        pub sdl_guid: String,
        pub axis_count: usize,
        pub pov_count: usize,
        pub name: String,
        pub profile: Option<String>,
    }

    pub struct DiEnumDiff {
        pub added: Vec<DiAddedDevice>,
        pub removed: Vec<RawGuid>,
    }

    pub enum PollOutcome {
        State(GamepadState),
        TransientSkip,
        Disconnected,
    }

    pub enum PollInspectOutcome {
        State(GamepadState, String),
        TransientSkip,
        Disconnected,
    }

    pub struct DirectInputManager {
        di: IDirectInput8W,
        hwnd: HWND,
        mappings: MappingDb,
        devices: HashMap<RawGuid, DiDevice>,
    }

    impl Drop for DirectInputManager {
        fn drop(&mut self) {
            self.devices.clear();
            if !self.hwnd.is_invalid() {
                let _ = unsafe { DestroyWindow(self.hwnd) };
            }
        }
    }

    impl DirectInputManager {
        pub fn new() -> Result<Self, String> {
            let hmodule = unsafe { GetModuleHandleW(PCWSTR::null()) }
                .map_err(|e| format!("GetModuleHandleW failed: {e}"))?;
            let hinstance = HINSTANCE::from(hmodule);

            // Use a hidden process-owned window for `SetCooperativeLevel` so DirectInput8
            // works reliably even inside Windows Terminal / ConPTY where `GetConsoleWindow()`
            // may return a pseudo-window handle and `NULL` fails with `E_HANDLE`.
            let hwnd = unsafe {
                CreateWindowExW(
                    WINDOW_EX_STYLE(0),
                    w!("STATIC"),
                    w!("padwarp_dinput"),
                    WS_OVERLAPPED,
                    0,
                    0,
                    0,
                    0,
                    None,
                    None,
                    Some(hinstance),
                    None,
                )
            }
            .map_err(|e| format!("CreateWindowExW failed: {e}"))?;
            if hwnd.is_invalid() {
                return Err("CreateWindowExW returned an invalid window handle".to_string());
            }

            let mut raw_di: *mut c_void = core::ptr::null_mut();
            let create_res = unsafe {
                DirectInput8Create(
                    hinstance,
                    DIRECTINPUT_VERSION,
                    &IDirectInput8W::IID,
                    &mut raw_di,
                    Option::<&IUnknown>::None,
                )
            };
            if let Err(e) = create_res {
                let _ = unsafe { DestroyWindow(hwnd) };
                return Err(format!("DirectInput8Create failed: {e}"));
            }
            if raw_di.is_null() {
                let _ = unsafe { DestroyWindow(hwnd) };
                return Err("DirectInput8Create returned a null interface pointer".to_string());
            }

            let di = unsafe { IDirectInput8W::from_raw(raw_di) };
            let mut combined_cfg = String::new();
            if let Some((path_label, contents)) = crate::client::load_local_gamecontrollerdb() {
                crate::log::log_info(&format!(
                    "[MAPPINGS] Loaded custom SDL controller mappings from {path_label}"
                ));
                combined_cfg.push_str(&contents);
                combined_cfg.push('\n');
            }
            if let Ok(env_cfg) = std::env::var("SDL_GAMECONTROLLERCONFIG") {
                combined_cfg.push_str(&env_cfg);
            }
            let extra = (!combined_cfg.trim().is_empty()).then_some(combined_cfg.as_str());
            let mappings = MappingDb::from_builtin_and_custom(extra);

            Ok(Self {
                di,
                hwnd,
                mappings,
                devices: HashMap::new(),
            })
        }

        fn open_device(&self, info: &EnumeratedDevice) -> Option<DiDevice> {
            let guid = raw_to_guid(info.instance_guid);
            let mut dev_opt: Option<IDirectInputDevice8W> = None;
            unsafe {
                self.di
                    .CreateDevice(&guid, &mut dev_opt, Option::<&IUnknown>::None)
                    .ok()?;
            }
            let device = dev_opt?;

            let mut objs = build_joystick_objects();
            let mut data_format = DIDATAFORMAT {
                dwSize: size_of::<DIDATAFORMAT>() as u32,
                dwObjSize: size_of::<DIOBJECTDATAFORMAT>() as u32,
                dwFlags: DIDF_ABSAXIS,
                dwDataSize: size_of::<DIJOYSTATE>() as u32,
                dwNumObjs: objs.len() as u32,
                rgodf: objs.as_mut_ptr(),
            };
            unsafe {
                device.SetDataFormat(&mut data_format).ok()?;
                device
                    .SetCooperativeLevel(self.hwnd, DISCL_BACKGROUND | DISCL_NONEXCLUSIVE)
                    .ok()?;
            }

            // Force absolute axes and remove driver-level deadzone/saturation so raw analog
            // values reach the host PC untouched.
            set_device_dword_prop(&device, DIPROP_AXISMODE_PTR, DIPROPAXISMODE_ABS);
            set_device_dword_prop(&device, DIPROP_DEADZONE_PTR, 0);
            set_device_dword_prop(&device, DIPROP_SATURATION_PTR, 10000);

            let mut caps = DiAxisCaps::default();
            let mut ctx = AxisEnumContext {
                device: &device,
                caps: &mut caps,
                slider_seen: 0,
                pov_count: 0,
            };
            let _ = unsafe {
                device.EnumObjects(
                    Some(enum_objects_callback),
                    (&mut ctx as *mut AxisEnumContext<'_>).cast::<c_void>(),
                    DIDFT_ABSAXIS | DIDFT_POV,
                )
            };
            let pov_count = ctx.pov_count;

            let _ = unsafe { device.Acquire() };
            let mapping = self.mappings.find_ref(info.product_guid);

            Some(DiDevice {
                device,
                caps,
                pov_count,
                mapping,
                consecutive_errors: 0,
            })
        }

        pub fn enumerate(&mut self) -> DiEnumDiff {
            let Some(xinput_vid_pids) = query_xinput_vid_pids() else {
                return DiEnumDiff {
                    added: Vec::new(),
                    removed: Vec::new(),
                };
            };
            let mut discovered: Vec<EnumeratedDevice> = Vec::new();
            let _ = unsafe {
                self.di.EnumDevices(
                    DI8DEVCLASS_GAMECTRL,
                    Some(enum_devices_callback),
                    (&mut discovered as *mut Vec<EnumeratedDevice>).cast::<c_void>(),
                    DIEDFL_ATTACHEDONLY,
                )
            };

            discovered.retain(|d| !is_xinput_guid(d.product_guid, &xinput_vid_pids));
            let mut present_guids = HashSet::with_capacity(discovered.len());
            present_guids.extend(discovered.iter().map(|d| d.instance_guid));

            let removed: Vec<RawGuid> = self
                .devices
                .keys()
                .copied()
                .filter(|g| !present_guids.contains(g))
                .collect();
            for guid in &removed {
                self.devices.remove(guid);
            }

            let mut added = Vec::with_capacity(discovered.len());
            for info in discovered {
                if self.devices.contains_key(&info.instance_guid) {
                    continue;
                }
                if let Some(dev) = self.open_device(&info) {
                    let profile = dev
                        .mapping
                        .and_then(|mref| self.mappings.get(mref))
                        .map(|m| m.name.clone());
                    let axis_count = dev.caps.present.iter().filter(|&&p| p).count();
                    let pov_count = dev.pov_count;
                    self.devices.insert(info.instance_guid, dev);
                    added.push(DiAddedDevice {
                        guid: info.instance_guid,
                        vid_pid: info.product_guid.vid_pid(),
                        sdl_guid: info.product_guid.sdl_usb_hex(),
                        axis_count,
                        pov_count,
                        name: info.name,
                        profile,
                    });
                }
            }

            DiEnumDiff { added, removed }
        }

        fn read_di_state_once(
            device: &IDirectInputDevice8W,
            js: &mut DIJOYSTATE,
        ) -> windows::core::Result<()> {
            if let Err(e) = unsafe { device.Poll() }
                && (e.code() == DIERR_INPUTLOST || e.code() == DIERR_NOTACQUIRED)
            {
                unsafe { device.Acquire()? };
                let _ = unsafe { device.Poll() };
            }
            let state_size = size_of::<DIJOYSTATE>() as u32;
            unsafe { device.GetDeviceState(state_size, (js as *mut DIJOYSTATE).cast::<c_void>()) }
        }

        fn read_di_state(
            device: &IDirectInputDevice8W,
            js: &mut DIJOYSTATE,
        ) -> windows::core::Result<()> {
            let Err(e) = Self::read_di_state_once(device, js) else {
                return Ok(());
            };
            if e.code() != DIERR_INPUTLOST && e.code() != DIERR_NOTACQUIRED {
                return Err(e);
            }
            unsafe { device.Acquire()? };
            Self::read_di_state_once(device, js)
        }

        fn map_di_state(mappings: &MappingDb, dev: &DiDevice, js: &DIJOYSTATE) -> GamepadState {
            let raw = joystate_to_raw(js, dev.pov_count);
            dev.mapping.and_then(|mref| mappings.get(mref)).map_or_else(
                || map_generic_fallback(&raw, &dev.caps),
                |mapping| mapping.apply(&raw, &dev.caps),
            )
        }

        pub fn poll_device(&mut self, guid: RawGuid) -> PollOutcome {
            let Some(dev) = self.devices.get_mut(&guid) else {
                return PollOutcome::Disconnected;
            };
            let mut js = DIJOYSTATE {
                rgdwPOV: [u32::MAX; 4],
                ..Default::default()
            };
            let outcome = match Self::read_di_state(&dev.device, &mut js) {
                Ok(()) => {
                    dev.consecutive_errors = 0;
                    PollOutcome::State(Self::map_di_state(&self.mappings, dev, &js))
                }
                Err(e) if e.code() == HRESULT(DIERR_UNPLUGGED) => PollOutcome::Disconnected,
                Err(_) => {
                    dev.consecutive_errors = dev.consecutive_errors.saturating_add(1);
                    if dev.consecutive_errors >= MAX_CONSECUTIVE_TRANSIENT_ERRORS {
                        PollOutcome::Disconnected
                    } else {
                        PollOutcome::TransientSkip
                    }
                }
            };
            if matches!(outcome, PollOutcome::Disconnected) {
                self.devices.remove(&guid);
            }
            outcome
        }

        pub fn poll_device_inspect(&mut self, guid: RawGuid) -> PollInspectOutcome {
            let Some(dev) = self.devices.get_mut(&guid) else {
                return PollInspectOutcome::Disconnected;
            };
            let mut js = DIJOYSTATE {
                rgdwPOV: [u32::MAX; 4],
                ..Default::default()
            };
            let outcome = match Self::read_di_state(&dev.device, &mut js) {
                Ok(()) => {
                    dev.consecutive_errors = 0;
                    let raw = joystate_to_raw(&js, dev.pov_count);
                    let mapped = dev.mapping.and_then(|mref| self.mappings.get(mref)).map_or_else(
                        || map_generic_fallback(&raw, &dev.caps),
                        |mapping| mapping.apply(&raw, &dev.caps),
                    );
                    PollInspectOutcome::State(mapped, format_raw_di_state(&raw, &dev.caps))
                }
                Err(e) if e.code() == HRESULT(DIERR_UNPLUGGED) => PollInspectOutcome::Disconnected,
                Err(_) => {
                    dev.consecutive_errors = dev.consecutive_errors.saturating_add(1);
                    if dev.consecutive_errors >= MAX_CONSECUTIVE_TRANSIENT_ERRORS {
                        PollInspectOutcome::Disconnected
                    } else {
                        PollInspectOutcome::TransientSkip
                    }
                }
            };
            if matches!(outcome, PollInspectOutcome::Disconnected) {
                self.devices.remove(&guid);
            }
            outcome
        }

        /// DirectInput Force Feedback requires `DISCL_EXCLUSIVE | DISCL_FOREGROUND`, whereas
        /// `padwarp` intentionally acquires pads with `DISCL_NONEXCLUSIVE | DISCL_BACKGROUND`
        /// so input keeps streaming when unfocused or minimized. Rumble requests on DirectInput
        /// devices are safely ignored here without error; this hook keeps the API uniform with
        /// XInput if opt-in FF support is added later.
        pub fn set_rumble(&mut self, _guid: RawGuid, _rumble: RumbleState) {}
    }
}

#[cfg(target_os = "windows")]
pub use win::{DirectInputManager, PollInspectOutcome, PollOutcome};

// ---------------------------------------------------------------------------
// Cross-platform unit tests (run on both Linux and Windows)
// ---------------------------------------------------------------------------
#[cfg(test)]
mod tests {
    use super::*;

    fn guid_from_vid_pid(vid: u16, pid: u16) -> RawGuid {
        RawGuid {
            data1: (u32::from(pid) << 16) | u32::from(vid),
            data2: 0,
            data3: 0,
            data4: [0, 0, 0x50, 0x49, 0x44, 0x56, 0x49, 0x44],
        }
    }

    #[test]
    fn normalize_axis_signed_ranges_and_passthrough() {
        assert_eq!(normalize_axis_signed(-32768, DiAxisRange::DEFAULT), -32768);
        assert_eq!(normalize_axis_signed(0, DiAxisRange::DEFAULT), 0);
        assert_eq!(normalize_axis_signed(32767, DiAxisRange::DEFAULT), 32767);
        assert_eq!(normalize_axis_signed(-50000, DiAxisRange::DEFAULT), -32768);
        assert_eq!(normalize_axis_signed(50000, DiAxisRange::DEFAULT), 32767);

        let u16_range = DiAxisRange { min: 0, max: 65535 };
        assert_eq!(normalize_axis_signed(0, u16_range), -32768);
        assert_eq!(normalize_axis_signed(32768, u16_range), 0);
        assert_eq!(normalize_axis_signed(65535, u16_range), 32767);

        let u8_range = DiAxisRange { min: 0, max: 255 };
        assert_eq!(normalize_axis_signed(0, u8_range), -32768);
        assert_eq!(normalize_axis_signed(255, u8_range), 32767);

        let sym_range = DiAxisRange {
            min: -1000,
            max: 1000,
        };
        assert_eq!(normalize_axis_signed(-1000, sym_range), -32768);
        assert_eq!(normalize_axis_signed(0, sym_range), 0);
        assert_eq!(normalize_axis_signed(1000, sym_range), 32767);

        assert_eq!(
            normalize_axis_signed(100, DiAxisRange { min: 10, max: 10 }),
            0
        );
        assert_eq!(
            normalize_axis_signed(100, DiAxisRange { min: 100, max: 0 }),
            0
        );
    }

    #[test]
    fn invert_i16_axis_avoids_overflow() {
        assert_eq!(invert_i16_axis(0), 0);
        assert_eq!(invert_i16_axis(-32768), 32767);
        assert_eq!(invert_i16_axis(32767), -32767);
        assert_eq!(invert_i16_axis(1234), -1234);
    }

    #[test]
    fn normalize_axis_trigger_full_half_and_inverted() {
        let u16_range = DiAxisRange { min: 0, max: 65535 };
        assert_eq!(normalize_axis_trigger(0, u16_range, None, false), 0);
        assert_eq!(normalize_axis_trigger(32768, u16_range, None, false), 128);
        assert_eq!(normalize_axis_trigger(65535, u16_range, None, false), 255);
        assert_eq!(normalize_axis_trigger(0, u16_range, None, true), 255);
        assert_eq!(normalize_axis_trigger(65535, u16_range, None, true), 0);

        let s16 = DiAxisRange::DEFAULT;
        assert_eq!(normalize_axis_trigger(-32768, s16, None, false), 0);
        assert_eq!(normalize_axis_trigger(32767, s16, None, false), 255);

        assert_eq!(
            normalize_axis_trigger(0, s16, Some(HalfAxis::Positive), false),
            0
        );
        assert_eq!(
            normalize_axis_trigger(32767, s16, Some(HalfAxis::Positive), false),
            255
        );
        assert_eq!(
            normalize_axis_trigger(-32768, s16, Some(HalfAxis::Negative), false),
            255
        );
        assert_eq!(
            normalize_axis_trigger(16000, s16, Some(HalfAxis::Negative), false),
            0
        );
        assert_eq!(
            normalize_axis_trigger(-32768, s16, Some(HalfAxis::Positive), true),
            255
        );
    }

    #[test]
    fn pov_to_dpad_all_directions_boundaries_and_centered() {
        assert_eq!(pov_to_dpad_buttons(0xFFFF), 0);
        assert_eq!(pov_to_dpad_buttons(0xFFFF_FFFF), 0);
        assert_eq!(pov_to_dpad_buttons(0x0001_FFFF), 0);
        assert_eq!(pov_to_dpad_buttons(36000), 0);

        assert_eq!(pov_to_dpad_buttons(0), BTN_DPAD_UP);
        assert_eq!(pov_to_dpad_buttons(2249), BTN_DPAD_UP);
        assert_eq!(pov_to_dpad_buttons(2250), BTN_DPAD_UP | BTN_DPAD_RIGHT);
        assert_eq!(pov_to_dpad_buttons(4500), BTN_DPAD_UP | BTN_DPAD_RIGHT);
        assert_eq!(pov_to_dpad_buttons(9000), BTN_DPAD_RIGHT);
        assert_eq!(pov_to_dpad_buttons(13500), BTN_DPAD_DOWN | BTN_DPAD_RIGHT);
        assert_eq!(pov_to_dpad_buttons(18000), BTN_DPAD_DOWN);
        assert_eq!(pov_to_dpad_buttons(22500), BTN_DPAD_DOWN | BTN_DPAD_LEFT);
        assert_eq!(pov_to_dpad_buttons(27000), BTN_DPAD_LEFT);
        assert_eq!(pov_to_dpad_buttons(31500), BTN_DPAD_UP | BTN_DPAD_LEFT);
        assert_eq!(pov_to_dpad_buttons(33749), BTN_DPAD_UP | BTN_DPAD_LEFT);
        assert_eq!(pov_to_dpad_buttons(33750), BTN_DPAD_UP);

        assert!(pov_matches_sdl_mask(4500, 1)); // Up
        assert!(pov_matches_sdl_mask(4500, 2)); // Right
        assert!(!pov_matches_sdl_mask(4500, 4)); // Down
        assert!(!pov_matches_sdl_mask(4500, 8)); // Left
    }

    #[test]
    fn generic_fallback_maps_buttons_pov_and_stick_variants() {
        let mut raw = DiRawState::default();
        for idx in [0usize, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12] {
            raw.buttons[idx] = 0x80;
        }
        raw.povs[0] = 18000; // Down
        raw.axes[AXIS_X] = 12345;
        raw.axes[AXIS_Y] = -32768; // Up in DirectInput -> +32767 in XInput
        raw.axes[AXIS_Z] = -5000;
        raw.axes[AXIS_RZ] = 20000; // Down in DirectInput -> -20000 in XInput

        let mut caps = DiAxisCaps::default();
        caps.present[AXIS_X] = true;
        caps.present[AXIS_Y] = true;
        caps.present[AXIS_Z] = true;
        caps.present[AXIS_RZ] = true;
        caps.ranges = [DiAxisRange::DEFAULT; 8];

        let state = map_generic_fallback(&raw, &caps);
        let expected_btns = BTN_Y
            | BTN_B
            | BTN_A
            | BTN_X
            | BTN_LB
            | BTN_RB
            | BTN_BACK
            | BTN_START
            | BTN_LS
            | BTN_RS
            | BTN_GUIDE
            | BTN_DPAD_DOWN;
        assert_eq!(state.buttons, expected_btns);
        assert_eq!(state.lt, 255);
        assert_eq!(state.rt, 255);
        assert_eq!(state.lx, 12345);
        assert_eq!(state.ly, 32767);
        assert_eq!(state.rx, -5000);
        assert_eq!(state.ry, -20000);

        // When lZ/lRz are absent, fall back to lRx/lRy and leave triggers at 0 (no resting bias).
        let mut raw_rxry = DiRawState::default();
        raw_rxry.axes[AXIS_RX] = 10000;
        raw_rxry.axes[AXIS_RY] = -10000;
        let mut caps_rxry = DiAxisCaps::default();
        caps_rxry.present[AXIS_X] = true;
        caps_rxry.present[AXIS_Y] = true;
        caps_rxry.present[AXIS_RX] = true;
        caps_rxry.present[AXIS_RY] = true;
        caps_rxry.ranges = [DiAxisRange::DEFAULT; 8];

        let state_rxry = map_generic_fallback(&raw_rxry, &caps_rxry);
        assert_eq!(state_rxry.rx, 10000);
        assert_eq!(state_rxry.ry, 10000);
        assert_eq!(state_rxry.lt, 0);
        assert_eq!(state_rxry.rt, 0);
    }

    #[test]
    fn sdl_parser_filters_platform_and_comments() {
        assert!(ControllerMapping::parse_sdl_line("").is_none());
        assert!(ControllerMapping::parse_sdl_line("# comment line").is_none());
        assert!(
            ControllerMapping::parse_sdl_line(
                "030000004c050000cc09000000000000,PS4,a:b1,platform:Linux"
            )
            .is_none()
        );
        assert!(
            ControllerMapping::parse_sdl_line(
                "030000004c050000cc09000000000000,PS4,a:b1,platform:Mac OS X"
            )
            .is_none()
        );
        let parsed = ControllerMapping::parse_sdl_line(
            "0300a1b24c050000cc09000000000000,PS4 CRC,a:b1,b:b2,lefty:a1~,lefttrigger:+a2,righttrigger:-a2,platform:Windows",
        )
        .expect("valid windows SDL line");
        assert_eq!(parsed.vid_pid, Some((0x054c, 0x09cc)));
    }

    #[test]
    fn builtin_ds4_and_dualsense_profiles_match_and_map_correctly() {
        let db = MappingDb::from_builtin_and_custom(None);
        for pid in [0x09ccu16, 0x0ce6u16] {
            let guid = guid_from_vid_pid(0x054c, pid);
            let mut caps = DiAxisCaps::default();
            for slot in [AXIS_X, AXIS_Y, AXIS_Z, AXIS_RX, AXIS_RY, AXIS_RZ] {
                caps.present[slot] = true;
                caps.ranges[slot] = DiAxisRange::DEFAULT;
            }
            let mut raw = DiRawState::default();
            raw.buttons[0] = 0x80; // X
            raw.buttons[1] = 0x80; // A
            raw.buttons[2] = 0x80; // B
            raw.buttons[3] = 0x80; // Y
            raw.povs[0] = 9000; // Right
            raw.axes[AXIS_X] = -12000;
            raw.axes[AXIS_Y] = -32768; // Up -> +32767
            raw.axes[AXIS_Z] = 15000; // a2 -> rightx
            raw.axes[AXIS_RX] = 32767; // a3 -> lefttrigger (full)
            raw.axes[AXIS_RY] = -32768; // a4 -> righttrigger (released)
            raw.axes[AXIS_RZ] = 32767; // a5 -> righty (down -> -32767)

            let state = db.map_state(guid, &raw, &caps);
            assert_eq!(
                state.buttons,
                BTN_X | BTN_A | BTN_B | BTN_Y | BTN_DPAD_RIGHT
            );
            assert_eq!(state.lx, -12000);
            assert_eq!(state.ly, 32767);
            assert_eq!(state.rx, 15000);
            assert_eq!(state.ry, -32767);
            assert_eq!(state.lt, 255);
            assert_eq!(state.rt, 0);
        }
    }

    #[test]
    fn user_override_and_inverted_half_axis_triggers() {
        let custom = "0300a1b24c050000cc09000000000000,Custom PS4,a:b0,lefty:a1~,lefttrigger:+a2,righttrigger:-a2,platform:Windows";
        let db = MappingDb::from_builtin_and_custom(Some(custom));
        let guid = guid_from_vid_pid(0x054c, 0x09cc);

        let mut caps = DiAxisCaps::default();
        for slot in [AXIS_X, AXIS_Y, AXIS_Z] {
            caps.present[slot] = true;
            caps.ranges[slot] = DiAxisRange::DEFAULT;
        }
        let mut raw = DiRawState::default();
        raw.buttons[0] = 0x80;
        raw.axes[AXIS_Y] = 12345; // '~' cancels default Y inversion
        raw.axes[AXIS_Z] = 32767;

        let state = db.map_state(guid, &raw, &caps);
        assert_eq!(state.buttons, BTN_A);
        assert_eq!(state.ly, 12345);
        assert_eq!(state.lt, 255);
        assert_eq!(state.rt, 0);

        raw.axes[AXIS_Z] = -32768;
        let state2 = db.map_state(guid, &raw, &caps);
        assert_eq!(state2.lt, 0);
        assert_eq!(state2.rt, 255);
    }

    #[test]
    fn is_xinput_device_path_and_guid_deduplication() {
        let x360 = r"\\?\HID#VID_045E&PID_028E&IG_00#7&123456&0&0000#{4d1e55b2-f16f-11cf-88cb-001111000030}";
        let xone = r"\\?\hid#vid_045e&pid_02ea&ig_01#8&abcdef&0&0000#{4d1e55b2-f16f-11cf-88cb-001111000030}";
        let ds4 =
            r"\\?\HID#VID_054C&PID_09CC#6&11223344&0&0000#{4d1e55b2-f16f-11cf-88cb-001111000030}";
        let generic =
            r"\\?\HID#VID_0079&PID_0006#6&deadbeef&0&0000#{4d1e55b2-f16f-11cf-88cb-001111000030}";

        assert!(is_xinput_device_path(x360));
        assert!(is_xinput_device_path(xone));
        assert!(!is_xinput_device_path(ds4));
        assert!(!is_xinput_device_path(generic));

        assert_eq!(extract_xinput_vid_pid(x360), Some((0x045e, 0x028e)));
        assert_eq!(extract_xinput_vid_pid(xone), Some((0x045e, 0x02ea)));
        assert_eq!(extract_xinput_vid_pid(ds4), None);
        assert_eq!(extract_xinput_vid_pid(generic), None);

        let mut set = HashSet::new();
        set.insert((0x045e, 0x028e));
        assert!(is_xinput_guid(guid_from_vid_pid(0x045e, 0x028e), &set));
        assert!(!is_xinput_guid(guid_from_vid_pid(0x054c, 0x09cc), &set));
        assert!(!is_xinput_guid(guid_from_vid_pid(0x0079, 0x0006), &set));
    }

    #[test]
    fn missing_axes_do_not_bias_triggers_or_alias_other_axes() {
        let mut caps = DiAxisCaps::default();
        for slot in [AXIS_X, AXIS_Y, AXIS_RX, AXIS_RY] {
            caps.present[slot] = true;
            caps.ranges[slot] = DiAxisRange::DEFAULT;
        }
        // slots = [0, 1, 3, 4]; a4 and a5 are absent.
        let mut raw = DiRawState::default();
        raw.axes[AXIS_RY] = 32767;

        let mapping = ControllerMapping::parse_sdl_line(
            "03000000112200003344000000000000,4-Axis Pad,lefttrigger:a4,righttrigger:a5,dpup:+a4,rightx:a2,righty:a3,platform:Windows",
        )
        .expect("valid mapping");
        let state = mapping.apply(&raw, &caps);
        assert_eq!(state.lt, 0);
        assert_eq!(state.rt, 0);
        assert_eq!(state.buttons & BTN_DPAD_UP, 0);
        assert_eq!(state.ry, -32767);

        let empty_caps = DiAxisCaps::default();
        let empty_mapping = ControllerMapping::parse_sdl_line(
            "03000000112200003344000000000000,No-Axis Pad,lefttrigger:a3,leftx:a0,platform:Windows",
        )
        .expect("valid mapping");
        let empty_state = empty_mapping.apply(&DiRawState::default(), &empty_caps);
        assert_eq!(empty_state.lt, 0);
        assert_eq!(empty_state.lx, 0);
    }

    #[test]
    fn bluetooth_sdl_guid_and_last_override_precedence() {
        let bt_line = "050000004c050000cc09000000000000,BT DS4 First,a:b0,platform:Windows";
        let parsed = ControllerMapping::parse_sdl_line(bt_line).expect("valid BT SDL line");
        assert_eq!(parsed.vid_pid, Some((0x054c, 0x09cc)));

        let overrides = format!(
            "{bt_line}\n050000004c050000cc09000000000000,BT DS4 Second,a:b2,platform:Windows"
        );
        let db = MappingDb::from_builtin_and_custom(Some(&overrides));
        let guid = guid_from_vid_pid(0x054c, 0x09cc);
        let mut raw = DiRawState::default();
        raw.buttons[2] = 0x80;
        let state = db.map_state(guid, &raw, &DiAxisCaps::default());
        assert_eq!(state.buttons, BTN_A);
    }

    #[test]
    fn resolve_axis_guards_out_of_bounds_slots_without_panicking() {
        let mut raw = DiRawState::default();
        raw.axes[0] = 4321;
        let caps = DiAxisCaps::default();

        assert_eq!(
            ControllerMapping::resolve_axis(&raw, &caps, &[0, 8, usize::MAX], 0),
            Some((4321, DiAxisRange::DEFAULT))
        );
        assert_eq!(
            ControllerMapping::resolve_axis(&raw, &caps, &[0, 8, usize::MAX], 1),
            None
        );
        assert_eq!(
            ControllerMapping::resolve_axis(&raw, &caps, &[0, 8, usize::MAX], 2),
            None
        );
        assert_eq!(
            ControllerMapping::resolve_axis(&raw, &caps, &[8, 99], 0),
            None
        );
        assert_eq!(ControllerMapping::resolve_axis(&raw, &caps, &[0], 5), None);
    }

    #[test]
    fn format_raw_di_state_reports_buttons_pov_and_axes() {
        let mut raw = DiRawState::default();
        raw.buttons[2] = 0x80;
        raw.buttons[7] = 0x80;
        raw.povs[0] = 9000;
        raw.axes[AXIS_X] = 16000;
        raw.axes[AXIS_Y] = -16000;

        let mut caps = DiAxisCaps::default();
        caps.present[AXIS_X] = true;
        caps.present[AXIS_Y] = true;

        let s = format_raw_di_state(&raw, &caps);
        assert_eq!(s, "raw btns=[b2,b7] pov0=9000 axes=[a0=16000,a1=-16000]");
    }
}

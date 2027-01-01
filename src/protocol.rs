pub const MAGIC: [u8; 4] = *b"PWRP";
pub const PROTOCOL_VERSION: u8 = 1;
pub const DEFAULT_PORT: u16 = 42069;

pub const MSG_DISCOVER: u8 = 0x01;
pub const MSG_OFFER: u8 = 0x02;
pub const MSG_STATE: u8 = 0x03;
pub const MSG_DISCONNECT: u8 = 0x04;
pub const MSG_RUMBLE: u8 = 0x05;
pub const MSG_ACK: u8 = 0x06;
pub const MSG_STATE_DS4: u8 = 0x07;

pub const STATE_PACKET_LEN: usize = 20;
pub const STATE_DS4_PACKET_LEN: usize = 32;
pub const RUMBLE_PACKET_LEN: usize = 8;
pub const ACK_PACKET_LEN: usize = 6;

// Standard Xbox 360 button bitmask
pub const BTN_A: u16 = 1 << 0;
pub const BTN_B: u16 = 1 << 1;
pub const BTN_X: u16 = 1 << 2;
pub const BTN_Y: u16 = 1 << 3;
pub const BTN_LB: u16 = 1 << 4;
pub const BTN_RB: u16 = 1 << 5;
pub const BTN_BACK: u16 = 1 << 6;
pub const BTN_START: u16 = 1 << 7;
pub const BTN_GUIDE: u16 = 1 << 8;
pub const BTN_LS: u16 = 1 << 9;
pub const BTN_RS: u16 = 1 << 10;
pub const BTN_DPAD_UP: u16 = 1 << 11;
pub const BTN_DPAD_DOWN: u16 = 1 << 12;
pub const BTN_DPAD_LEFT: u16 = 1 << 13;
pub const BTN_DPAD_RIGHT: u16 = 1 << 14;
/// Extra DualShock 4 touchpad click bit (ignored in Xbox 360 mode).
pub const BTN_TOUCHPAD: u16 = 1 << 15;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum EmulationMode {
    #[default]
    Xbox360,
    DualShock4,
}

impl EmulationMode {
    #[inline]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Xbox360 => "Xbox 360",
            Self::DualShock4 => "DualShock 4",
        }
    }

    #[inline]
    pub const fn toggle(self) -> Self {
        match self {
            Self::Xbox360 => Self::DualShock4,
            Self::DualShock4 => Self::Xbox360,
        }
    }

    #[inline]
    pub const fn from_ds4_flag(ds4: bool) -> Self {
        if ds4 {
            Self::DualShock4
        } else {
            Self::Xbox360
        }
    }

    #[inline]
    pub const fn is_ds4(self) -> bool {
        matches!(self, Self::DualShock4)
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ImuState {
    pub gyro_x: i16,
    pub gyro_y: i16,
    pub gyro_z: i16,
    pub accel_x: i16,
    pub accel_y: i16,
    pub accel_z: i16,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct GamepadState {
    pub buttons: u16,
    pub lt: u8,
    pub rt: u8,
    pub lx: i16,
    pub ly: i16,
    pub rx: i16,
    pub ry: i16,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RumbleState {
    /// Low-frequency / heavy motor intensity (0..=255).
    pub large: u8,
    /// High-frequency / light motor intensity (0..=255).
    pub small: u8,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Packet {
    Discover,
    Offer {
        hostname: String,
    },
    State {
        controller_id: u8,
        seq: u16,
        state: GamepadState,
    },
    StateDs4 {
        controller_id: u8,
        seq: u16,
        state: GamepadState,
        imu: ImuState,
    },
    Disconnect {
        controller_id: u8,
    },
    Rumble {
        controller_id: u8,
        rumble: RumbleState,
    },
    Ack,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DecodeError {
    Invalid,
    VersionMismatch { found: u8 },
}

/// Returns `true` if `incoming` is strictly newer than `last` in 16-bit modular sequence space.
/// Rejects exact duplicates (`incoming == last`) and stale out-of-order packets while cleanly
/// handling wraparound from `65535` back to `0`.
#[inline]
pub fn is_newer_seq(incoming: u16, last: u16) -> bool {
    let diff = incoming.wrapping_sub(last);
    diff != 0 && diff < (1u16 << 15)
}

fn truncate_utf8(s: &str, max_bytes: usize) -> &[u8] {
    if s.len() <= max_bytes {
        return s.as_bytes();
    }
    let mut end = max_bytes;
    while end > 0 && !s.is_char_boundary(end) {
        end -= 1;
    }
    s.as_bytes().get(..end).unwrap_or_default()
}

impl Packet {
    pub fn encode_discover() -> [u8; 6] {
        [
            MAGIC[0],
            MAGIC[1],
            MAGIC[2],
            MAGIC[3],
            MSG_DISCOVER,
            PROTOCOL_VERSION,
        ]
    }

    pub fn encode_offer(hostname: &str) -> Vec<u8> {
        let name_bytes = truncate_utf8(hostname, 64);
        let len = name_bytes.len();
        let mut buf = Vec::with_capacity(7 + len);
        buf.extend_from_slice(&MAGIC);
        buf.push(MSG_OFFER);
        buf.push(PROTOCOL_VERSION);
        buf.push(len as u8);
        buf.extend_from_slice(name_bytes);
        buf
    }

    /// Zero-allocation 20-byte encoding for the hot input path (Xbox 360 mode).
    #[inline]
    pub fn encode_state(
        controller_id: u8,
        seq: u16,
        state: GamepadState,
    ) -> [u8; STATE_PACKET_LEN] {
        let mut buf = [0u8; STATE_PACKET_LEN];
        buf[0..4].copy_from_slice(&MAGIC);
        buf[4] = MSG_STATE;
        buf[5] = controller_id;
        buf[6..8].copy_from_slice(&seq.to_le_bytes());
        buf[8..10].copy_from_slice(&state.buttons.to_le_bytes());
        buf[10] = state.lt;
        buf[11] = state.rt;
        buf[12..14].copy_from_slice(&state.lx.to_le_bytes());
        buf[14..16].copy_from_slice(&state.ly.to_le_bytes());
        buf[16..18].copy_from_slice(&state.rx.to_le_bytes());
        buf[18..20].copy_from_slice(&state.ry.to_le_bytes());
        buf
    }

    /// Zero-allocation 32-byte encoding for DualShock 4 mode (gamepad + 6-axis IMU).
    #[inline]
    pub fn encode_state_ds4(
        controller_id: u8,
        seq: u16,
        state: GamepadState,
        imu: ImuState,
    ) -> [u8; STATE_DS4_PACKET_LEN] {
        let mut buf = [0u8; STATE_DS4_PACKET_LEN];
        buf[0..4].copy_from_slice(&MAGIC);
        buf[4] = MSG_STATE_DS4;
        buf[5] = controller_id;
        buf[6..8].copy_from_slice(&seq.to_le_bytes());
        buf[8..10].copy_from_slice(&state.buttons.to_le_bytes());
        buf[10] = state.lt;
        buf[11] = state.rt;
        buf[12..14].copy_from_slice(&state.lx.to_le_bytes());
        buf[14..16].copy_from_slice(&state.ly.to_le_bytes());
        buf[16..18].copy_from_slice(&state.rx.to_le_bytes());
        buf[18..20].copy_from_slice(&state.ry.to_le_bytes());
        buf[20..22].copy_from_slice(&imu.gyro_x.to_le_bytes());
        buf[22..24].copy_from_slice(&imu.gyro_y.to_le_bytes());
        buf[24..26].copy_from_slice(&imu.gyro_z.to_le_bytes());
        buf[26..28].copy_from_slice(&imu.accel_x.to_le_bytes());
        buf[28..30].copy_from_slice(&imu.accel_y.to_le_bytes());
        buf[30..32].copy_from_slice(&imu.accel_z.to_le_bytes());
        buf
    }

    pub fn encode_disconnect(controller_id: u8) -> [u8; 6] {
        [
            MAGIC[0],
            MAGIC[1],
            MAGIC[2],
            MAGIC[3],
            MSG_DISCONNECT,
            controller_id,
        ]
    }

    #[inline]
    pub fn encode_rumble(controller_id: u8, rumble: RumbleState) -> [u8; RUMBLE_PACKET_LEN] {
        [
            MAGIC[0],
            MAGIC[1],
            MAGIC[2],
            MAGIC[3],
            MSG_RUMBLE,
            controller_id,
            rumble.large,
            rumble.small,
        ]
    }

    #[inline]
    pub fn encode_ack() -> [u8; ACK_PACKET_LEN] {
        [
            MAGIC[0],
            MAGIC[1],
            MAGIC[2],
            MAGIC[3],
            MSG_ACK,
            PROTOCOL_VERSION,
        ]
    }

    fn check_version(found: u8) -> Result<(), DecodeError> {
        if found == PROTOCOL_VERSION {
            Ok(())
        } else {
            Err(DecodeError::VersionMismatch { found })
        }
    }

    fn decode_offer(buf: &[u8]) -> Result<Self, DecodeError> {
        let Some(&ver) = buf.get(5) else {
            return Err(DecodeError::Invalid);
        };
        let Some(&raw_len) = buf.get(6) else {
            return Err(DecodeError::Invalid);
        };
        Self::check_version(ver)?;
        let end = 7usize
            .checked_add(usize::from(raw_len))
            .ok_or(DecodeError::Invalid)?;
        let name_bytes = buf.get(7..end).ok_or(DecodeError::Invalid)?;
        let hostname = String::from_utf8_lossy(name_bytes).into_owned();
        Ok(Self::Offer { hostname })
    }

    fn decode_state(buf: &[u8]) -> Result<Self, DecodeError> {
        let slice = buf.get(..STATE_PACKET_LEN).ok_or(DecodeError::Invalid)?;
        let Ok(pkt) = <&[u8; STATE_PACKET_LEN]>::try_from(slice) else {
            return Err(DecodeError::Invalid);
        };
        Ok(Self::State {
            controller_id: pkt[5],
            seq: u16::from_le_bytes([pkt[6], pkt[7]]),
            state: GamepadState {
                buttons: u16::from_le_bytes([pkt[8], pkt[9]]),
                lt: pkt[10],
                rt: pkt[11],
                lx: i16::from_le_bytes([pkt[12], pkt[13]]),
                ly: i16::from_le_bytes([pkt[14], pkt[15]]),
                rx: i16::from_le_bytes([pkt[16], pkt[17]]),
                ry: i16::from_le_bytes([pkt[18], pkt[19]]),
            },
        })
    }

    fn decode_rumble(buf: &[u8]) -> Result<Self, DecodeError> {
        let slice = buf.get(..RUMBLE_PACKET_LEN).ok_or(DecodeError::Invalid)?;
        let Ok(pkt) = <&[u8; RUMBLE_PACKET_LEN]>::try_from(slice) else {
            return Err(DecodeError::Invalid);
        };
        Ok(Self::Rumble {
            controller_id: pkt[5],
            rumble: RumbleState {
                large: pkt[6],
                small: pkt[7],
            },
        })
    }

    fn decode_state_ds4(buf: &[u8]) -> Result<Self, DecodeError> {
        let slice = buf.get(..STATE_DS4_PACKET_LEN).ok_or(DecodeError::Invalid)?;
        let Ok(pkt) = <&[u8; STATE_DS4_PACKET_LEN]>::try_from(slice) else {
            return Err(DecodeError::Invalid);
        };
        Ok(Self::StateDs4 {
            controller_id: pkt[5],
            seq: u16::from_le_bytes([pkt[6], pkt[7]]),
            state: GamepadState {
                buttons: u16::from_le_bytes([pkt[8], pkt[9]]),
                lt: pkt[10],
                rt: pkt[11],
                lx: i16::from_le_bytes([pkt[12], pkt[13]]),
                ly: i16::from_le_bytes([pkt[14], pkt[15]]),
                rx: i16::from_le_bytes([pkt[16], pkt[17]]),
                ry: i16::from_le_bytes([pkt[18], pkt[19]]),
            },
            imu: ImuState {
                gyro_x: i16::from_le_bytes([pkt[20], pkt[21]]),
                gyro_y: i16::from_le_bytes([pkt[22], pkt[23]]),
                gyro_z: i16::from_le_bytes([pkt[24], pkt[25]]),
                accel_x: i16::from_le_bytes([pkt[26], pkt[27]]),
                accel_y: i16::from_le_bytes([pkt[28], pkt[29]]),
                accel_z: i16::from_le_bytes([pkt[30], pkt[31]]),
            },
        })
    }

    pub fn decode_checked(buf: &[u8]) -> Result<Self, DecodeError> {
        let header_slice = buf.get(..6).ok_or(DecodeError::Invalid)?;
        let Ok(header) = <&[u8; 6]>::try_from(header_slice) else {
            return Err(DecodeError::Invalid);
        };
        if header[0..4] != MAGIC {
            return Err(DecodeError::Invalid);
        }
        match header[4] {
            MSG_DISCOVER => Self::check_version(header[5]).map(|()| Self::Discover),
            MSG_OFFER => Self::decode_offer(buf),
            MSG_STATE => Self::decode_state(buf),
            MSG_STATE_DS4 => Self::decode_state_ds4(buf),
            MSG_DISCONNECT => Ok(Self::Disconnect {
                controller_id: header[5],
            }),
            MSG_RUMBLE => Self::decode_rumble(buf),
            MSG_ACK => Self::check_version(header[5]).map(|()| Self::Ack),
            _ => Err(DecodeError::Invalid),
        }
    }

    #[cfg(test)]
    pub fn decode(buf: &[u8]) -> Option<Self> {
        Self::decode_checked(buf).ok()
    }
}

/// Formats a `GamepadState::buttons` bitmask into a compact human-readable list
/// (e.g. `"A+RB+UP"` or `"none"`). Intended for status snapshots and `--inspect`, not hot paths.
pub fn format_buttons(buttons: u16) -> String {
    if buttons == 0 {
        return "none".to_string();
    }
    const LABELS: [(u16, &str); 16] = [
        (BTN_A, "A"),
        (BTN_B, "B"),
        (BTN_X, "X"),
        (BTN_Y, "Y"),
        (BTN_LB, "LB"),
        (BTN_RB, "RB"),
        (BTN_BACK, "BACK"),
        (BTN_START, "START"),
        (BTN_GUIDE, "GUIDE"),
        (BTN_LS, "LS"),
        (BTN_RS, "RS"),
        (BTN_DPAD_UP, "UP"),
        (BTN_DPAD_DOWN, "DOWN"),
        (BTN_DPAD_LEFT, "LEFT"),
        (BTN_DPAD_RIGHT, "RIGHT"),
        (BTN_TOUCHPAD, "TOUCH"),
    ];
    let mut out = String::new();
    for (mask, name) in LABELS {
        if (buttons & mask) != 0 {
            if !out.is_empty() {
                out.push('+');
            }
            out.push_str(name);
        }
    }
    out
}

fn apply_radial_deadzone_pair(x: i16, y: i16, deadzone_pct: u8) -> (i16, i16) {
    if deadzone_pct == 0 || (x == 0 && y == 0) {
        return (x, y);
    }
    let threshold = (f64::from(deadzone_pct.min(90)) / 100.0).clamp(0.0, 0.9);
    let nx = if x >= 0 {
        f64::from(x) / 32767.0
    } else {
        f64::from(x) / 32768.0
    };
    let ny = if y >= 0 {
        f64::from(y) / 32767.0
    } else {
        f64::from(y) / 32768.0
    };
    let mag = (nx * nx + ny * ny).sqrt();
    if mag <= threshold {
        return (0, 0);
    }
    let clamped_mag = mag.min(1.0);
    let rescaled = ((clamped_mag - threshold) / (1.0 - threshold)).clamp(0.0, 1.0);
    let scale = rescaled / mag;
    let to_i16 = |v: f64| -> i16 {
        let c = v.clamp(-1.0, 1.0);
        if c >= 0.0 {
            (c * 32767.0).round() as i16
        } else {
            (c * 32768.0).round() as i16
        }
    };
    (to_i16(nx * scale), to_i16(ny * scale))
}

/// Applies an optional radial stick deadzone (`0..=90` percent) with smooth range rescaling.
/// When `deadzone_pct == 0`, returns `state` bit-for-bit untouched.
#[inline]
pub fn apply_stick_deadzone(mut state: GamepadState, deadzone_pct: u8) -> GamepadState {
    if deadzone_pct == 0 {
        return state;
    }
    let (lx, ly) = apply_radial_deadzone_pair(state.lx, state.ly, deadzone_pct);
    let (rx, ry) = apply_radial_deadzone_pair(state.rx, state.ry, deadzone_pct);
    state.lx = lx;
    state.ly = ly;
    state.rx = rx;
    state.ry = ry;
    state
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_state_packet() {
        let state = GamepadState {
            buttons: BTN_A | BTN_RB | BTN_DPAD_UP,
            lt: 120,
            rt: 255,
            lx: -32768,
            ly: 32767,
            rx: 1234,
            ry: -5678,
        };
        let bytes = Packet::encode_state(7, 42000, state);
        assert_eq!(bytes.len(), STATE_PACKET_LEN);
        assert_eq!(
            Packet::decode(&bytes),
            Some(Packet::State {
                controller_id: 7,
                seq: 42000,
                state,
            })
        );
    }

    #[test]
    fn roundtrip_control_rumble_and_ack_packets() {
        assert_eq!(
            Packet::decode(&Packet::encode_discover()),
            Some(Packet::Discover)
        );
        assert_eq!(
            Packet::decode(&Packet::encode_offer("desktop-5700x")),
            Some(Packet::Offer {
                hostname: "desktop-5700x".to_string()
            })
        );
        assert_eq!(
            Packet::decode(&Packet::encode_disconnect(3)),
            Some(Packet::Disconnect { controller_id: 3 })
        );
        let rumble = RumbleState {
            large: 200,
            small: 95,
        };
        let rbytes = Packet::encode_rumble(2, rumble);
        assert_eq!(rbytes.len(), RUMBLE_PACKET_LEN);
        assert_eq!(
            Packet::decode(&rbytes),
            Some(Packet::Rumble {
                controller_id: 2,
                rumble,
            })
        );
        let abytes = Packet::encode_ack();
        assert_eq!(abytes.len(), ACK_PACKET_LEN);
        assert_eq!(Packet::decode(&abytes), Some(Packet::Ack));
    }

    #[test]
    fn detects_version_mismatch() {
        let bad_discover = [MAGIC[0], MAGIC[1], MAGIC[2], MAGIC[3], MSG_DISCOVER, 99];
        assert_eq!(
            Packet::decode_checked(&bad_discover),
            Err(DecodeError::VersionMismatch { found: 99 })
        );

        let bad_offer = [MAGIC[0], MAGIC[1], MAGIC[2], MAGIC[3], MSG_OFFER, 2, 0];
        assert_eq!(
            Packet::decode_checked(&bad_offer),
            Err(DecodeError::VersionMismatch { found: 2 })
        );

        let bad_ack = [MAGIC[0], MAGIC[1], MAGIC[2], MAGIC[3], MSG_ACK, 3];
        assert_eq!(
            Packet::decode_checked(&bad_ack),
            Err(DecodeError::VersionMismatch { found: 3 })
        );
    }

    #[test]
    fn truncates_offer_hostname_on_utf8_boundary() {
        // 30 x 'é' (2 bytes each = 60 bytes) + 1 x 'é' = 62, plus "🎮" (4 bytes) = 66 bytes.
        let mut long_name = "é".repeat(31);
        long_name.push('🎮');
        let encoded = Packet::encode_offer(&long_name);
        let decoded = Packet::decode(&encoded).expect("valid offer packet");
        let Packet::Offer { hostname } = decoded else {
            panic!("expected offer");
        };
        assert_eq!(hostname, "é".repeat(31));
        assert!(hostname.len() <= 64);
    }

    #[test]
    fn seq_wraparound_and_dedup() {
        assert!(is_newer_seq(1, 0));
        assert!(!is_newer_seq(0, 0));
        assert!(!is_newer_seq(0, 1));
        assert!(is_newer_seq(0, u16::MAX));
        assert!(is_newer_seq(5, u16::MAX - 2));
        assert!(!is_newer_seq(u16::MAX, 0));
        assert!(is_newer_seq(32767, 0));
        assert!(!is_newer_seq(32768, 0));
    }

    #[test]
    fn roundtrip_state_ds4_packet() {
        let state = GamepadState {
            buttons: BTN_A | BTN_GUIDE | BTN_TOUCHPAD | BTN_DPAD_LEFT,
            lt: 64,
            rt: 240,
            lx: -12345,
            ly: 23456,
            rx: i16::MIN,
            ry: i16::MAX,
        };
        let imu = ImuState {
            gyro_x: -1024,
            gyro_y: 2048,
            gyro_z: -32768,
            accel_x: 120,
            accel_y: 8192,
            accel_z: -4096,
        };
        let bytes = Packet::encode_state_ds4(3, 65530, state, imu);
        assert_eq!(bytes.len(), STATE_DS4_PACKET_LEN);
        assert_eq!(
            Packet::decode(&bytes),
            Some(Packet::StateDs4 {
                controller_id: 3,
                seq: 65530,
                state,
                imu,
            })
        );
    }

    #[test]
    fn rejects_invalid_packets() {
        assert_eq!(
            Packet::decode_checked(b"NOPE\x01\x01"),
            Err(DecodeError::Invalid)
        );
        assert_eq!(
            Packet::decode_checked(b"PLNK\x01\x01"),
            Err(DecodeError::Invalid)
        );
        assert_eq!(
            Packet::decode_checked(b"PWRP\x03\x00"),
            Err(DecodeError::Invalid)
        );
        assert_eq!(
            Packet::decode_checked(b"PWRP\x05\x00"),
            Err(DecodeError::Invalid)
        );
        assert_eq!(
            Packet::decode_checked(b"PWRP\x06"),
            Err(DecodeError::Invalid)
        );
        assert_eq!(
            Packet::decode_checked(b"PWRP\x07\x00\x01\x00"),
            Err(DecodeError::Invalid)
        );
        // 31 bytes is 1 byte short of STATE_DS4_PACKET_LEN (32)
        let mut short_ds4 = [0u8; STATE_DS4_PACKET_LEN - 1];
        short_ds4[0..4].copy_from_slice(&MAGIC);
        short_ds4[4] = MSG_STATE_DS4;
        assert_eq!(
            Packet::decode_checked(&short_ds4),
            Err(DecodeError::Invalid)
        );
    }

    #[test]
    fn format_buttons_lists_pressed_flags() {
        assert_eq!(format_buttons(0), "none");
        assert_eq!(format_buttons(BTN_A), "A");
        assert_eq!(
            format_buttons(BTN_A | BTN_RB | BTN_DPAD_UP | BTN_TOUCHPAD),
            "A+RB+UP+TOUCH"
        );
    }

    #[test]
    fn apply_stick_deadzone_preserves_zero_and_rescales_smoothly() {
        let raw = GamepadState {
            buttons: BTN_A,
            lt: 100,
            rt: 200,
            lx: 1500,
            ly: -1500,
            rx: 32767,
            ry: 0,
        };
        assert_eq!(apply_stick_deadzone(raw, 0), raw);

        // ~6.5% radial magnitude on left stick is zeroed by a 10% deadzone,
        // while full deflection on right stick stays at 32767.
        let filtered = apply_stick_deadzone(raw, 10);
        assert_eq!(filtered.buttons, BTN_A);
        assert_eq!(filtered.lt, 100);
        assert_eq!(filtered.rt, 200);
        assert_eq!((filtered.lx, filtered.ly), (0, 0));
        assert_eq!((filtered.rx, filtered.ry), (32767, 0));

        // Negative full deflection preserves -32768.
        let neg = apply_stick_deadzone(
            GamepadState {
                lx: i16::MIN,
                ..Default::default()
            },
            15,
        );
        assert_eq!(neg.lx, i16::MIN);

        // Extreme diagonal (-32768, -32768) clamps cleanly onto the unit circle (~23170) without overflow/NaN.
        let diag = apply_stick_deadzone(
            GamepadState {
                lx: i16::MIN,
                ly: i16::MIN,
                rx: i16::MAX,
                ry: i16::MAX,
                ..Default::default()
            },
            30,
        );
        assert_eq!((diag.lx, diag.ly), (-23170, -23170));
        assert_eq!((diag.rx, diag.ry), (23170, 23170));

        // Deadzone values above 90% are safely clamped instead of dividing by zero or inverting.
        let clamped = apply_stick_deadzone(raw, 100);
        assert_eq!((clamped.lx, clamped.ly), (0, 0));
        assert_eq!((clamped.rx, clamped.ry), (32767, 0));
    }
}

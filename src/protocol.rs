pub const MAGIC: [u8; 4] = *b"PLNK";
pub const PROTOCOL_VERSION: u8 = 1;
pub const DEFAULT_PORT: u16 = 42069;

pub const MSG_DISCOVER: u8 = 0x01;
pub const MSG_OFFER: u8 = 0x02;
pub const MSG_STATE: u8 = 0x03;
pub const MSG_DISCONNECT: u8 = 0x04;
pub const MSG_RUMBLE: u8 = 0x05;

pub const STATE_PACKET_LEN: usize = 20;
pub const RUMBLE_PACKET_LEN: usize = 8;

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
    Disconnect {
        controller_id: u8,
    },
    Rumble {
        controller_id: u8,
        rumble: RumbleState,
    },
}

/// Returns `true` if `incoming` is strictly newer than `last` in 16-bit modular sequence space.
/// Rejects exact duplicates (`incoming == last`) and stale out-of-order packets while cleanly
/// handling wraparound from `65535` back to `0`.
#[inline]
pub fn is_newer_seq(incoming: u16, last: u16) -> bool {
    let diff = incoming.wrapping_sub(last);
    diff != 0 && diff < (u16::MAX / 2)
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
        let name_bytes = hostname.as_bytes();
        let len = name_bytes.len().min(64);
        let mut buf = Vec::with_capacity(7 + len);
        buf.extend_from_slice(&MAGIC);
        buf.push(MSG_OFFER);
        buf.push(PROTOCOL_VERSION);
        buf.push(len as u8);
        buf.extend_from_slice(&name_bytes[..len]);
        buf
    }

    /// Zero-allocation 20-byte encoding for the hot input path.
    #[inline]
    pub fn encode_state(controller_id: u8, seq: u16, state: GamepadState) -> [u8; STATE_PACKET_LEN] {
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

    pub fn decode(buf: &[u8]) -> Option<Self> {
        if buf.len() < 6 || buf[0..4] != MAGIC {
            return None;
        }
        match buf[4] {
            MSG_DISCOVER => {
                if buf[5] == PROTOCOL_VERSION {
                    Some(Self::Discover)
                } else {
                    None
                }
            }
            MSG_OFFER => {
                if buf.len() < 7 || buf[5] != PROTOCOL_VERSION {
                    return None;
                }
                let len = buf[6] as usize;
                if buf.len() < 7 + len {
                    return None;
                }
                let hostname = String::from_utf8_lossy(&buf[7..7 + len]).into_owned();
                Some(Self::Offer { hostname })
            }
            MSG_STATE => {
                if buf.len() < STATE_PACKET_LEN {
                    return None;
                }
                let controller_id = buf[5];
                let seq = u16::from_le_bytes([buf[6], buf[7]]);
                let buttons = u16::from_le_bytes([buf[8], buf[9]]);
                let lt = buf[10];
                let rt = buf[11];
                let lx = i16::from_le_bytes([buf[12], buf[13]]);
                let ly = i16::from_le_bytes([buf[14], buf[15]]);
                let rx = i16::from_le_bytes([buf[16], buf[17]]);
                let ry = i16::from_le_bytes([buf[18], buf[19]]);
                Some(Self::State {
                    controller_id,
                    seq,
                    state: GamepadState {
                        buttons,
                        lt,
                        rt,
                        lx,
                        ly,
                        rx,
                        ry,
                    },
                })
            }
            MSG_DISCONNECT => Some(Self::Disconnect {
                controller_id: buf[5],
            }),
            MSG_RUMBLE => {
                if buf.len() < RUMBLE_PACKET_LEN {
                    return None;
                }
                Some(Self::Rumble {
                    controller_id: buf[5],
                    rumble: RumbleState {
                        large: buf[6],
                        small: buf[7],
                    },
                })
            }
            _ => None,
        }
    }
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
    fn roundtrip_control_and_rumble_packets() {
        assert_eq!(Packet::decode(&Packet::encode_discover()), Some(Packet::Discover));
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
    }

    #[test]
    fn seq_wraparound_and_dedup() {
        assert!(is_newer_seq(1, 0));
        assert!(!is_newer_seq(0, 0));
        assert!(!is_newer_seq(0, 1));
        assert!(is_newer_seq(0, u16::MAX));
        assert!(is_newer_seq(5, u16::MAX - 2));
        assert!(!is_newer_seq(u16::MAX, 0));
    }

    #[test]
    fn rejects_invalid_packets() {
        assert_eq!(Packet::decode(b"NOPE\x01\x01"), None);
        assert_eq!(Packet::decode(b"PLNK\x03\x00"), None);
        assert_eq!(Packet::decode(b"PLNK\x05\x00"), None); // truncated rumble
    }
}

//! Non-blocking synchronous HID IMU (gyroscope + accelerometer) reader for
//! DualShock 4, DualSense / DualSense Edge, and Nintendo Switch Pro Controllers
//! over USB and Bluetooth.
//!
//! Uses `hidapi` in user-space read mode (no extra kernel drivers) without interfering
//! with standard button/axis polling (`XInput`/`DirectInput` on Windows or `gilrs` on Linux).

use crate::log::log_info;
use crate::protocol::ImuState;
use hidapi::{HidApi, HidDevice};
use std::collections::HashSet;
use std::ffi::CString;
use std::time::{Duration, Instant};

pub const VID_SONY: u16 = 0x054C;
pub const PID_DS4_V1: u16 = 0x05C4;
pub const PID_DS4_V2: u16 = 0x09CC;
pub const PID_DS4_DONGLE: u16 = 0x0BA0;
pub const PID_DUALSENSE: u16 = 0x0CE6;
pub const PID_DUALSENSE_EDGE: u16 = 0x0DF2;

pub const VID_NINTENDO: u16 = 0x057E;
pub const PID_SWITCH_PRO: u16 = 0x2009;

const RESCAN_INTERVAL: Duration = Duration::from_millis(1500);
const MAX_REPORTS_PER_POLL: usize = 16;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImuDeviceKind {
    DualShock4,
    DualSense,
    SwitchPro,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ImuReading {
    pub imu: ImuState,
    pub touchpad_click: bool,
}

/// Identifies whether a USB/Bluetooth `(vendor_id, product_id)` pair corresponds
/// to a supported IMU-equipped controller.
#[inline]
pub const fn detect_imu_kind(vid: u16, pid: u16) -> Option<ImuDeviceKind> {
    match (vid, pid) {
        (VID_SONY, PID_DS4_V1 | PID_DS4_V2 | PID_DS4_DONGLE) => Some(ImuDeviceKind::DualShock4),
        (VID_SONY, PID_DUALSENSE | PID_DUALSENSE_EDGE) => Some(ImuDeviceKind::DualSense),
        (VID_NINTENDO, PID_SWITCH_PRO) => Some(ImuDeviceKind::SwitchPro),
        _ => None,
    }
}

#[inline]
fn read_i16_le(buf: &[u8], offset: usize) -> Option<i16> {
    let end = offset.checked_add(2)?;
    let pair: [u8; 2] = buf.get(offset..end)?.try_into().ok()?;
    Some(i16::from_le_bytes(pair))
}

/// Parses a raw HID input report from a DualShock 4, DualSense, or Switch Pro Controller.
///
/// Output values are normalized to the DualShock 4 coordinate convention and scale:
/// - Gyroscope: ~16 LSB per deg/s (X = pitch, Y = yaw, Z = roll)
/// - Accelerometer: ~8192 LSB per g (X = right, Y = up, Z = toward user)
pub fn parse_hid_report(kind: ImuDeviceKind, buf: &[u8]) -> Option<ImuReading> {
    let &report_id = buf.first()?;
    match kind {
        ImuDeviceKind::DualShock4 => parse_ds4_report(report_id, buf),
        ImuDeviceKind::DualSense => parse_dualsense_report(report_id, buf),
        ImuDeviceKind::SwitchPro => parse_switch_pro_report(report_id, buf),
    }
}

fn parse_ds4_report(report_id: u8, buf: &[u8]) -> Option<ImuReading> {
    // USB report 0x01: gyro at 13..19, accel at 19..25, special buttons (PS/Touchpad) at byte 7.
    // Bluetooth extended report 0x11: same payload shifted +2 bytes (starts at offset 3 vs 1).
    let offset = match report_id {
        0x01 if buf.len() >= 25 => 0usize,
        0x11 if buf.len() >= 27 => 2usize,
        _ => return None,
    };

    let touchpad_click = (*buf.get(7 + offset)? & 0x02) != 0;
    let imu = ImuState {
        gyro_x: read_i16_le(buf, 13 + offset)?,
        gyro_y: read_i16_le(buf, 15 + offset)?,
        gyro_z: read_i16_le(buf, 17 + offset)?,
        accel_x: read_i16_le(buf, 19 + offset)?,
        accel_y: read_i16_le(buf, 21 + offset)?,
        accel_z: read_i16_le(buf, 23 + offset)?,
    };
    Some(ImuReading {
        imu,
        touchpad_click,
    })
}

fn parse_dualsense_report(report_id: u8, buf: &[u8]) -> Option<ImuReading> {
    // USB report 0x01: gyro at 16..22, accel at 22..28, special buttons (PS/Touchpad) at byte 10.
    // Bluetooth extended report 0x31: same payload shifted +1 byte.
    let offset = match report_id {
        0x01 if buf.len() >= 28 => 0usize,
        0x31 if buf.len() >= 29 => 1usize,
        _ => return None,
    };

    let touchpad_click = (*buf.get(10 + offset)? & 0x02) != 0;
    let imu = ImuState {
        gyro_x: read_i16_le(buf, 16 + offset)?,
        gyro_y: read_i16_le(buf, 18 + offset)?,
        gyro_z: read_i16_le(buf, 20 + offset)?,
        accel_x: read_i16_le(buf, 22 + offset)?,
        accel_y: read_i16_le(buf, 24 + offset)?,
        accel_z: read_i16_le(buf, 26 + offset)?,
    };
    Some(ImuReading {
        imu,
        touchpad_click,
    })
}

fn parse_switch_pro_report(report_id: u8, buf: &[u8]) -> Option<ImuReading> {
    // Standard full input report 0x30 carries 3 IMU frames of 12 bytes each at offsets
    // 13..25, 25..37, and 37..49. Prefer the latest sample (frame 2) when present.
    if report_id != 0x30 || buf.len() < 25 {
        return None;
    }
    let frame_offset = if buf.len() >= 49 { 37 } else { 13 };

    let sw_ax = read_i16_le(buf, frame_offset)?;
    let sw_ay = read_i16_le(buf, frame_offset + 2)?;
    let sw_az = read_i16_le(buf, frame_offset + 4)?;
    let sw_gx = read_i16_le(buf, frame_offset + 6)?;
    let sw_gy = read_i16_le(buf, frame_offset + 8)?;
    let sw_gz = read_i16_le(buf, frame_offset + 10)?;

    // Remap Switch Pro axes (X forward, Y left, Z up; accel 4096 LSB/g) to DS4 axes
    // (X right, Y up, Z toward user; accel 8192 LSB/g).
    let imu = ImuState {
        gyro_x: sw_gy,
        gyro_y: sw_gz,
        gyro_z: sw_gx.saturating_neg(),
        accel_x: sw_ay.saturating_neg().saturating_mul(2),
        accel_y: sw_az.saturating_mul(2),
        accel_z: sw_ax.saturating_mul(2),
    };
    Some(ImuReading {
        imu,
        touchpad_click: false,
    })
}

struct OpenImuDevice {
    path: CString,
    vid: u16,
    pid: u16,
    kind: ImuDeviceKind,
    device: HidDevice,
    latest: ImuReading,
}

fn enable_imu_reporting(device: &HidDevice, kind: ImuDeviceKind) {
    match kind {
        ImuDeviceKind::DualShock4 => {
            // Reading feature report 0x02 switches Bluetooth DS4 controllers into extended
            // 0x11 input reports that include 6-axis IMU data; harmless no-op over USB.
            let mut feat = [0u8; 37];
            feat[0] = 0x02;
            let _ = device.get_feature_report(&mut feat);
        }
        ImuDeviceKind::DualSense => {
            // Reading feature report 0x05 switches Bluetooth DualSense controllers into
            // extended 0x31 input reports that include 6-axis IMU data.
            let mut feat = [0u8; 41];
            feat[0] = 0x05;
            let _ = device.get_feature_report(&mut feat);
        }
        ImuDeviceKind::SwitchPro => {
            // Enable IMU (subcommand 0x40 = 0x01) and standard full report mode (0x03 = 0x30).
            let enable_imu: [u8; 12] = [
                0x01, 0x00, 0x00, 0x01, 0x40, 0x40, 0x00, 0x01, 0x40, 0x40, 0x40, 0x01,
            ];
            let full_report: [u8; 12] = [
                0x01, 0x01, 0x00, 0x01, 0x40, 0x40, 0x00, 0x01, 0x40, 0x40, 0x03, 0x30,
            ];
            let _ = device.write(&enable_imu);
            let _ = device.write(&full_report);
        }
    }
}

pub struct ImuManager {
    api: Option<HidApi>,
    api_init_attempted: bool,
    devices: Vec<OpenImuDevice>,
    open_warned: HashSet<CString>,
    last_scan: Option<Instant>,
}

impl ImuManager {
    pub fn new() -> Self {
        Self {
            api: None,
            api_init_attempted: false,
            devices: Vec::new(),
            open_warned: HashSet::new(),
            last_scan: None,
        }
    }

    #[cfg(not(target_os = "windows"))]
    pub fn has_devices(&self) -> bool {
        !self.devices.is_empty()
    }

    pub fn active_count(&self) -> usize {
        self.devices.len()
    }

    pub fn clear(&mut self) {
        self.devices.clear();
        self.open_warned.clear();
        self.last_scan = None;
    }

    pub fn request_rescan(&mut self) {
        self.last_scan = None;
    }

    fn ensure_api(&mut self) -> Option<&mut HidApi> {
        if !self.api_init_attempted {
            self.api_init_attempted = true;
            match HidApi::new() {
                Ok(api) => self.api = Some(api),
                Err(e) => {
                    log_info(&format!(
                        "[WARN] HID IMU reader unavailable ({e}); DS4 buttons/sticks will still work without gyro/accel."
                    ));
                }
            }
        }
        self.api.as_mut()
    }

    /// Refreshes HID IMU devices periodically and drains pending raw reports without blocking.
    pub fn poll(&mut self, now: Instant) {
        let needs_scan = self
            .last_scan
            .is_none_or(|t| now.duration_since(t) >= RESCAN_INTERVAL);
        if needs_scan {
            self.scan_devices();
            self.last_scan = Some(now);
        }

        let mut buf = [0u8; 128];
        let mut idx = 0;
        while let Some(dev) = self.devices.get_mut(idx) {
            let mut disconnected = false;
            for _ in 0..MAX_REPORTS_PER_POLL {
                match dev.device.read(&mut buf) {
                    Ok(0) => break,
                    Ok(n) => {
                        if let Some(slice) = buf.get(..n)
                            && let Some(reading) = parse_hid_report(dev.kind, slice)
                        {
                            dev.latest = reading;
                        }
                    }
                    Err(_) => {
                        disconnected = true;
                        break;
                    }
                }
            }
            if disconnected {
                self.devices.swap_remove(idx);
            } else {
                idx += 1;
            }
        }
    }

    fn scan_devices(&mut self) {
        if self.ensure_api().is_none() {
            return;
        }
        let Some(ref mut api) = self.api else {
            return;
        };
        if api.refresh_devices().is_err() {
            return;
        }

        let mut candidates: Vec<(CString, u16, u16, ImuDeviceKind)> = Vec::new();
        for info in api.device_list() {
            let vid = info.vendor_id();
            let pid = info.product_id();
            let Some(kind) = detect_imu_kind(vid, pid) else {
                continue;
            };
            // On Windows, controllers expose multiple HID collections; keep only the gamepad
            // usage page (Generic Desktop 0x01, Gamepad 0x05 / Joystick 0x04) when reported.
            let usage_page = info.usage_page();
            let usage = info.usage();
            if usage_page != 0 && !(usage_page == 0x01 && matches!(usage, 0x04 | 0x05)) {
                continue;
            }
            let path = info.path().to_owned();
            if self.devices.iter().any(|d| d.path == path) {
                continue;
            }
            candidates.push((path, vid, pid, kind));
        }

        for (path, vid, pid, kind) in candidates {
            match api.open_path(&path) {
                Ok(device) => {
                    enable_imu_reporting(&device, kind);
                    if device.set_blocking_mode(false).is_ok() {
                        self.open_warned.remove(&path);
                        log_info(&format!(
                            "[IMU] Attached {kind:?} gyro/accel sensor ({vid:04x}:{pid:04x})"
                        ));
                        self.devices.push(OpenImuDevice {
                            path,
                            vid,
                            pid,
                            kind,
                            device,
                            latest: ImuReading::default(),
                        });
                    }
                }
                Err(e) => {
                    if self.open_warned.insert(path) {
                        #[cfg(target_os = "linux")]
                        log_info(&format!(
                            "[WARN] Found {kind:?} ({vid:04x}:{pid:04x}) but could not open HID IMU ({e}). Ensure read/write access to /dev/hidraw*."
                        ));
                        #[cfg(not(target_os = "linux"))]
                        log_info(&format!(
                            "[WARN] Found {kind:?} ({vid:04x}:{pid:04x}) but could not open HID IMU ({e}). Close exclusive HID tools (e.g. DS4Windows) if gyro is missing."
                        ));
                    }
                }
            }
        }
    }

    /// Returns the latest IMU reading for the active controller matching `(vid, pid)` and
    /// `ordinal` (0-based among active pads sharing the same VID/PID), or all zeros if the
    /// controller has no supported IMU (e.g. Xbox controller).
    pub fn reading_for(&self, vid_pid: Option<(u16, u16)>, ordinal: usize) -> ImuReading {
        let Some((vid, pid)) = vid_pid else {
            return ImuReading::default();
        };
        if detect_imu_kind(vid, pid).is_none() {
            return ImuReading::default();
        }
        self.devices
            .iter()
            .filter(|d| d.vid == vid && d.pid == pid)
            .nth(ordinal)
            .map(|d| d.latest)
            .unwrap_or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn put_i16_le(buf: &mut [u8], offset: usize, val: i16) {
        buf[offset..offset + 2].copy_from_slice(&val.to_le_bytes());
    }

    #[test]
    fn detects_supported_imu_controllers_and_ignores_xbox() {
        assert_eq!(
            detect_imu_kind(VID_SONY, PID_DS4_V1),
            Some(ImuDeviceKind::DualShock4)
        );
        assert_eq!(
            detect_imu_kind(VID_SONY, PID_DS4_V2),
            Some(ImuDeviceKind::DualShock4)
        );
        assert_eq!(
            detect_imu_kind(VID_SONY, PID_DS4_DONGLE),
            Some(ImuDeviceKind::DualShock4)
        );
        assert_eq!(
            detect_imu_kind(VID_SONY, PID_DUALSENSE),
            Some(ImuDeviceKind::DualSense)
        );
        assert_eq!(
            detect_imu_kind(VID_SONY, PID_DUALSENSE_EDGE),
            Some(ImuDeviceKind::DualSense)
        );
        assert_eq!(
            detect_imu_kind(VID_NINTENDO, PID_SWITCH_PRO),
            Some(ImuDeviceKind::SwitchPro)
        );
        // Xbox 360 / Xbox One controllers do not expose HID IMU sensors
        assert_eq!(detect_imu_kind(0x045E, 0x028E), None);
        assert_eq!(detect_imu_kind(0x045E, 0x02EA), None);
    }

    #[test]
    fn parses_ds4_usb_and_bluetooth_reports() {
        let mut usb = [0u8; 64];
        usb[0] = 0x01;
        usb[7] = 0x02; // touchpad click
        put_i16_le(&mut usb, 13, -120);
        put_i16_le(&mut usb, 15, 340);
        put_i16_le(&mut usb, 17, -560);
        put_i16_le(&mut usb, 19, 100);
        put_i16_le(&mut usb, 21, 8192);
        put_i16_le(&mut usb, 23, -400);

        let parsed_usb = parse_hid_report(ImuDeviceKind::DualShock4, &usb).unwrap();
        assert_eq!(
            parsed_usb,
            ImuReading {
                imu: ImuState {
                    gyro_x: -120,
                    gyro_y: 340,
                    gyro_z: -560,
                    accel_x: 100,
                    accel_y: 8192,
                    accel_z: -400,
                },
                touchpad_click: true,
            }
        );

        let mut bt = [0u8; 78];
        bt[0] = 0x11;
        bt[9] = 0x00; // touchpad released
        put_i16_le(&mut bt, 15, 111);
        put_i16_le(&mut bt, 17, -222);
        put_i16_le(&mut bt, 19, 333);
        put_i16_le(&mut bt, 21, -1000);
        put_i16_le(&mut bt, 23, 8000);
        put_i16_le(&mut bt, 25, 250);

        let parsed_bt = parse_hid_report(ImuDeviceKind::DualShock4, &bt).unwrap();
        assert_eq!(
            parsed_bt,
            ImuReading {
                imu: ImuState {
                    gyro_x: 111,
                    gyro_y: -222,
                    gyro_z: 333,
                    accel_x: -1000,
                    accel_y: 8000,
                    accel_z: 250,
                },
                touchpad_click: false,
            }
        );
    }

    #[test]
    fn parses_dualsense_usb_and_bluetooth_reports() {
        let mut usb = [0u8; 64];
        usb[0] = 0x01;
        usb[10] = 0x02; // touchpad click
        put_i16_le(&mut usb, 16, 42);
        put_i16_le(&mut usb, 18, -84);
        put_i16_le(&mut usb, 20, 168);
        put_i16_le(&mut usb, 22, 512);
        put_i16_le(&mut usb, 24, 8192);
        put_i16_le(&mut usb, 26, -256);

        let parsed_usb = parse_hid_report(ImuDeviceKind::DualSense, &usb).unwrap();
        assert_eq!(
            parsed_usb,
            ImuReading {
                imu: ImuState {
                    gyro_x: 42,
                    gyro_y: -84,
                    gyro_z: 168,
                    accel_x: 512,
                    accel_y: 8192,
                    accel_z: -256,
                },
                touchpad_click: true,
            }
        );

        let mut bt = [0u8; 78];
        bt[0] = 0x31;
        bt[11] = 0x02;
        put_i16_le(&mut bt, 17, -500);
        put_i16_le(&mut bt, 19, 600);
        put_i16_le(&mut bt, 21, -700);
        put_i16_le(&mut bt, 23, 0);
        put_i16_le(&mut bt, 25, 8100);
        put_i16_le(&mut bt, 27, 100);

        let parsed_bt = parse_hid_report(ImuDeviceKind::DualSense, &bt).unwrap();
        assert_eq!(
            parsed_bt,
            ImuReading {
                imu: ImuState {
                    gyro_x: -500,
                    gyro_y: 600,
                    gyro_z: -700,
                    accel_x: 0,
                    accel_y: 8100,
                    accel_z: 100,
                },
                touchpad_click: true,
            }
        );
    }

    #[test]
    fn parses_switch_pro_latest_imu_frame_and_remaps_axes() {
        let mut pkt = [0u8; 49];
        pkt[0] = 0x30;
        // Frame 0 (older, ignored when 3 frames are present)
        put_i16_le(&mut pkt, 13, 999);
        // Frame 2 (newest, offset 37..49)
        put_i16_le(&mut pkt, 37, 100); // sw_ax -> accel_z = 200
        put_i16_le(&mut pkt, 39, -250); // sw_ay -> accel_x = +500
        put_i16_le(&mut pkt, 41, 4096); // sw_az -> accel_y = 8192
        put_i16_le(&mut pkt, 43, 300); // sw_gx -> gyro_z = -300
        put_i16_le(&mut pkt, 45, -150); // sw_gy -> gyro_x = -150
        put_i16_le(&mut pkt, 47, 450); // sw_gz -> gyro_y = 450

        let parsed = parse_hid_report(ImuDeviceKind::SwitchPro, &pkt).unwrap();
        assert_eq!(
            parsed,
            ImuReading {
                imu: ImuState {
                    gyro_x: -150,
                    gyro_y: 450,
                    gyro_z: -300,
                    accel_x: 500,
                    accel_y: 8192,
                    accel_z: 200,
                },
                touchpad_click: false,
            }
        );

        // Single-frame 25-byte packet falls back to frame 0
        let mut short_pkt = [0u8; 25];
        short_pkt[0] = 0x30;
        put_i16_le(&mut short_pkt, 13, 50);
        put_i16_le(&mut short_pkt, 15, 60);
        put_i16_le(&mut short_pkt, 17, 2000);
        put_i16_le(&mut short_pkt, 19, i16::MIN); // saturating_neg -> i16::MAX
        put_i16_le(&mut short_pkt, 21, 10);
        put_i16_le(&mut short_pkt, 23, 20);
        let parsed_short = parse_hid_report(ImuDeviceKind::SwitchPro, &short_pkt).unwrap();
        assert_eq!(
            parsed_short.imu,
            ImuState {
                gyro_x: 10,
                gyro_y: 20,
                gyro_z: i16::MAX,
                accel_x: -120,
                accel_y: 4000,
                accel_z: 100,
            }
        );
    }

    #[test]
    fn rejects_invalid_or_truncated_hid_reports() {
        assert_eq!(parse_hid_report(ImuDeviceKind::DualShock4, &[]), None);
        assert_eq!(parse_hid_report(ImuDeviceKind::DualShock4, &[0x01; 24]), None);
        assert_eq!(parse_hid_report(ImuDeviceKind::DualShock4, &[0x11; 26]), None);
        assert_eq!(parse_hid_report(ImuDeviceKind::DualShock4, &[0x99; 64]), None);
        assert_eq!(parse_hid_report(ImuDeviceKind::DualSense, &[0x01; 27]), None);
        assert_eq!(parse_hid_report(ImuDeviceKind::DualSense, &[0x31; 28]), None);
        assert_eq!(parse_hid_report(ImuDeviceKind::SwitchPro, &[0x30; 24]), None);
        assert_eq!(parse_hid_report(ImuDeviceKind::SwitchPro, &[0x21; 49]), None);
    }

    #[test]
    fn read_i16_le_handles_bounds_and_overflow_safely() {
        let buf = [0x00, 0x80, 0xFF, 0x7F];
        assert_eq!(read_i16_le(&buf, 0), Some(i16::MIN));
        assert_eq!(read_i16_le(&buf, 2), Some(i16::MAX));
        assert_eq!(read_i16_le(&buf, 3), None);
        assert_eq!(read_i16_le(&buf, 4), None);
        assert_eq!(read_i16_le(&buf, usize::MAX), None);
        assert_eq!(read_i16_le(&[], 0), None);
    }

    #[test]
    fn parses_exact_minimum_length_reports_and_switch_pro_saturation() {
        assert!(parse_hid_report(ImuDeviceKind::DualShock4, &[0x01; 25]).is_some());
        assert!(parse_hid_report(ImuDeviceKind::DualShock4, &[0x11; 27]).is_some());
        assert!(parse_hid_report(ImuDeviceKind::DualSense, &[0x01; 28]).is_some());
        assert!(parse_hid_report(ImuDeviceKind::DualSense, &[0x31; 29]).is_some());

        // 37-byte Switch Pro packet (2 frames, < 49) falls back to frame 0 cleanly
        // and saturates extreme i16 values without overflowing.
        let mut two_frame = [0u8; 37];
        two_frame[0] = 0x30;
        put_i16_le(&mut two_frame, 13, i16::MAX); // sw_ax * 2 -> i16::MAX
        put_i16_le(&mut two_frame, 15, i16::MIN); // (-sw_ay) * 2 -> i16::MAX
        put_i16_le(&mut two_frame, 17, i16::MIN); // sw_az * 2 -> i16::MIN
        put_i16_le(&mut two_frame, 19, i16::MIN); // -sw_gx -> i16::MAX
        put_i16_le(&mut two_frame, 21, i16::MIN);
        put_i16_le(&mut two_frame, 23, i16::MAX);

        let parsed = parse_hid_report(ImuDeviceKind::SwitchPro, &two_frame).unwrap();
        assert_eq!(
            parsed.imu,
            ImuState {
                gyro_x: i16::MIN,
                gyro_y: i16::MAX,
                gyro_z: i16::MAX,
                accel_x: i16::MAX,
                accel_y: i16::MIN,
                accel_z: i16::MAX,
            }
        );
    }
}

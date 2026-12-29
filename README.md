# padlink

Lightweight, low-latency **single-binary** gamepad forwarder over LAN built in Rust.

Plug USB/Bluetooth controllers into a client PC (e.g. a living-room laptop) and stream their inputs over UDP to your host PC, where they appear as native virtual Xbox 360 controllers via **ViGEmBus** (Windows) or **uinput** (Linux).

## Features

- **Single executable** for both Server and Client (double-click interactive keypress selector or CLI flags).
- **Zero-config LAN auto-discovery** via multi-interface UDP broadcast (auto-connects if 1 server is found; interactive picker if multiple servers respond; manual IP or hostname fallback).
- **Event-driven UDP protocol** with 20-byte fixed state snapshots, `u16` wraparound sequence numbers, instant button-change redundancy, raw analog passthrough (no double deadzone), and automatic keepalive/timeout cleanup.
- **Bidirectional rumble (Force Feedback)** from host games back to client controllers (Windows `ViGEmBus` / Linux `uinput` FF → `gilrs` FF), with continuous rumble keepalive and safety timeout.
- **Background-friendly Windows client:** uses XInput so inputs keep streaming even when `padlink.exe` is minimized or behind another app (e.g. Moonlight/Parsec/browser).
- **Live `[V]` verbose toggle** in the terminal to inspect packets/inputs on the fly without restarting.
- **Cross-platform virtual gamepad backend:**
  - **Windows:** `ViGEmBus` (same driver used by Sunshine, up to 64 virtual Xbox 360 targets across connected clients).
  - **Linux:** native kernel `uinput` (`evdev`).

## Requirements

- **Windows (Server):** [ViGEmBus](https://github.com/nefarius/ViGEmBus/releases) installed (already included if you use Sunshine).
- **Windows (Client):** XInput controllers work out of the box (up to 4 per Windows client, including in the background). For PlayStation/DirectInput controllers on Windows, expose them via DS4Windows/Steam/XOutput.
- **Linux (Server):** write access to `/dev/uinput` (typically member of the `input` group, or a udev rule for `uinput`).
- **LAN Firewall:** allow UDP port `42069` (default) on your private network (Windows Defender Firewall will prompt on first run — allow **Private networks**).

## Build

```bash
cargo build --release
```

The release binary will be at `target/release/padlink.exe` on Windows (or `target/release/padlink` on Linux). Pre-built binaries are also produced by GitHub Actions on every push and `v*` tag release.

## Usage

### Interactive mode (just run or double-click `padlink.exe`)

```bash
./padlink
```

Press **`S`** for Server or **`C`** for Client. While running:
- **`V`** toggles verbose packet logging
- **`Q`** (or `Ctrl+C`) exits cleanly and unplugs virtual controllers

### CLI flags

```bash
# Start directly as server
padlink.exe --server

# Start directly as client (auto-discovers server on LAN)
padlink.exe --client

# Start directly as client pointing to a specific IP or hostname, with verbose logging
padlink.exe --client --host 192.168.1.50 --port 42069 --verbose
```

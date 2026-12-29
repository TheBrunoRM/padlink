# padlink

Lightweight, low-latency **single-binary** gamepad forwarder over LAN built in Rust.

Plug any number of USB/Bluetooth controllers (XInput or DirectInput) into a client machine (e.g. a living-room laptop) and stream their inputs over UDP to your host PC, where they appear as native virtual Xbox 360 controllers — without an artificial 4-controller cap.

## Features

- **Single executable** for both Server and Client (interactive keypress selector or CLI flags).
- **Zero-config LAN auto-discovery** via UDP broadcast (auto-connects if 1 server is found; interactive picker if multiple servers respond).
- **Event-driven UDP protocol** with 20-byte fixed state snapshots, `u16` wraparound sequence numbers, instant button-change redundancy, and automatic keepalive/timeout cleanup.
- **Bidirectional rumble (Force Feedback)** from host games back to client controllers (Linux `uinput` FF & Windows `ViGEmBus` notifications → `gilrs` FF).
- **Live `[V]` verbose toggle** in the terminal to inspect packets/inputs on the fly without restarting.
- **Cross-platform virtual gamepad backend:**
  - **Linux:** native kernel `uinput` (`evdev`).
  - **Windows:** `ViGEmBus` (same driver used by Sunshine).

## Requirements

- **Linux (Server):** write access to `/dev/uinput` (typically member of the `input` group, or a udev rule for `uinput`).
- **Windows (Server):** [ViGEmBus](https://github.com/nefarius/ViGEmBus/releases) installed (already included if you use Sunshine).
- **LAN Firewall:** allow UDP port `42069` (default) on your private network.

## Build

```bash
cargo build --release
```

The release binary will be at `target/release/padlink` (or `target/release/padlink.exe` on Windows).

## Usage

### Interactive mode (just run it)

```bash
./padlink
```

Press **`S`** for Server or **`C`** for Client. While running:
- **`V`** toggles verbose packet logging
- **`Q`** (or `Ctrl+C`) exits cleanly and unplugs virtual controllers

### CLI flags

```bash
# Start directly as server
./padlink --server

# Start directly as client (auto-discovers server on LAN)
./padlink --client

# Start directly as client pointing to a specific IP, with verbose logging
./padlink --client --host 192.168.1.50 --port 42069 --verbose
```

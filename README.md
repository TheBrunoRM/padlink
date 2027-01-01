<p align="center">
  <img src="assets/logo.svg" width="96" height="96" alt="padwarp logo">
</p>

<h1 align="center">padwarp</h1>

<p align="center">
  <strong>Zero-config, low-latency single-binary UDP gamepad forwarder for LAN.</strong><br>
  Plug USB or Bluetooth controllers into a laptop, mini-PC, or Steam Deck — use them as native Xbox 360 or DualShock 4 (with real gyro/accel IMU) controllers on your gaming PC.<br>
  <em>No subscriptions, no drivers to install on the client, no cloud, zero internet calls.</em>
</p>

<p align="center">
  <a href="https://github.com/TheBrunoRM/padwarp/releases/latest"><img src="https://img.shields.io/github/v/release/TheBrunoRM/padwarp?style=flat-square&color=38BDF8" alt="Latest release"></a>
  <a href="https://github.com/TheBrunoRM/padwarp/actions/workflows/build.yml"><img src="https://img.shields.io/github/actions/workflow/status/TheBrunoRM/padwarp/build.yml?branch=main&style=flat-square" alt="CI build"></a>
  <img src="https://img.shields.io/badge/platform-Windows%20%7C%20Linux-818CF8?style=flat-square" alt="Platform">
  <img src="https://img.shields.io/badge/license-GPLv3-10B981?style=flat-square" alt="GPLv3 License">
</p>

```text
[USB / Bluetooth Pads] ──► [Client PC: Laptop / Steam Deck] ══ 20B / 32B UDP (LAN) ══► [Gaming PC: Host]
                                  ▲                                                      ViGEmBus (Windows)
                                  └───────────── bidirectional rumble ─────────────────── uinput  (Linux)
```

---

## Download

### Windows (Winget)

```powershell
winget install TheBrunoRM.PadWarp
```

### Direct archives (GitHub Releases)

Grab the portable release archive from **[GitHub Releases](https://github.com/TheBrunoRM/padwarp/releases/latest)** — the **same binary** works as both Server and Client:

- **Windows:** `padwarp-windows-x86_64.zip` — extract and run `padwarp.exe`
- **Linux:** `padwarp-linux-x86_64.tar.gz` — `tar -xzf padwarp-linux-x86_64.tar.gz && ./padwarp` *(executable bit preserved)*
- **Checksums:** `SHA256SUMS.txt` (generated automatically on every release)

> **Windows SmartScreen note:** Pre-built binaries are unsigned hobby builds compiled directly from this source code by GitHub Actions. If SmartScreen prompts, click **More info → Run anyway** (or verify against `SHA256SUMS.txt` / build from source below).

*(Arch Linux AUR package `padwarp-bin` is coming soon — until live, use the `.tar.gz` archive above or build from source.)*

---

## Why padwarp?

A common couch-gaming headache: your gaming PC is in another room streaming via **Sunshine / Moonlight** to a **Google TV Streamer** or smart TV. Bluetooth controllers pair fine to the TV box, **but USB or extra controllers are awkward** (you need a powered hub/dongle, and unplugging breaks the setup). Putting a laptop next to the couch works great — until you hit **VirtualHere's US\$49 per-device paywall** or heavy USB-over-IP kernel drivers.

**padwarp** solves that exact problem in one tiny Rust binary:

- **Free & GPLv3 open-source** — unlimited controllers, no hardware-locked licenses.
- **USB & Bluetooth equally** — works with any controller your client OS exposes, unlike raw USB-over-IP tools.
- **Cross-platform both ways** — Windows ↔ Linux in any combination (e.g. Steam Deck / Linux laptop → Windows PC, or Windows laptop → Bazzite/Linux PC).
- **100% offline LAN** — zero telemetry, zero external requests, zero auto-updater.

### Comparison

| Feature | **padwarp** | VirtualHere | USB/IP (`usbipd-win`) | Moonlight / Steam Link (input-only) |
| :--- | :---: | :---: | :---: | :---: |
| Price | **Free (GPLv3)** | Paid (1 free device) | Free | Free |
| Single portable binary | **Yes** | No | No | No |
| Cross-platform (Win ↔ Linux) | **Yes** | Paid / limited | Partial | Yes |
| Bluetooth controllers | **Yes** | No (USB only) | No (USB only) | Yes |
| Bidirectional rumble | **Yes** | Yes | Yes | Partial |
| Zero-config LAN discovery | **Yes** | Yes | No | Yes |
| Input-only (no video setup) | **Yes** | Yes | Yes | Workaround |
| Built-in stick/button fail-safe | **Yes** | No | No | Partial |

---

## Features

- **Single executable** for Server, Client, and local diagnostics (`--inspect`) — double-click interactive key selector (`[S]` / `[C]`) or CLI flags.
- **Xbox 360 & DualShock 4 emulation with live hot-swap (`[M]` / `--ds4`):** emulates native Xbox 360 controllers by default, or switches on the fly to **DualShock 4** with real **6-axis IMU** (gyroscope + accelerometer) and touchpad click forwarded from DualShock 4, DualSense / DualSense Edge, and Nintendo Switch Pro controllers (USB & Bluetooth).
- **Zero-config LAN auto-discovery** via multi-interface UDP broadcast (handles Windows machines with Wi-Fi + Ethernet + WSL2 + Docker + VPNs). Auto-connects when 1 server is found; interactive picker if multiple respond; manual IPv4/hostname fallback.
- **Low-latency 20-byte / 32-byte UDP protocol** (`20B` Xbox 360, `32B` DS4 + IMU) with `u16` wraparound sequence numbers, instant double-sent button transitions, raw analog passthrough (no double deadzone — plus optional `--deadzone 0..=30` for drifting generic sticks), and bounded event draining so defective/noisy hardware cannot stall the loop.
- **Bidirectional rumble (Force Feedback)** from host games back to client controllers (`ViGEmBus` / `uinput` FF → native `XInputSetState` on Windows, `gilrs` FF on Linux), with keepalive refresh and safety timeout so motors never get stuck.
- **Production fail-safes:**
  - Server **neutralizes sticks & buttons after 600 ms** of silence so Wi-Fi hiccups never leave your character running off a cliff, while keeping the virtual controller slot alive for 5 s.
  - Client detects server unreachability via periodic ACKs and warns if firewall/IP is blocking traffic.
  - Auto-recovers broken virtual pads and checks `PROTOCOL_VERSION` compatibility offline with a clear warning.
  - Clean shutdown on `[Q]`, `Ctrl+C`, `SIGTERM`, and Windows console `[X]` close (stops rumble and unplugs virtual pads).
  - Panic hook restores terminal state and pauses in interactive mode so errors stay readable on Windows double-click.
- **Low-latency native Windows client:** uses native Win32 XInput (`XInputGetStateEx` with Guide button support, instant rumble, and up to 1000 Hz polling) alongside DirectInput8 (`DISCL_BACKGROUND | DISCL_NONEXCLUSIVE`) with zero external DLLs, so controllers keep streaming even when `padwarp.exe` is minimized or behind another window. Linux uses event-driven `evdev`/`gilrs`.
- **Built-in diagnostics & live controls:** `--inspect` shows VID:PID, SDL GUID, matched profile, and live inputs without needing a server; while streaming, press **`[I]`** for live status, **`[M]`** to hot-swap Xbox 360 ↔ DS4, and **`[V]`** to toggle verbose packet logs.

---

## Requirements

- **Windows (Server):** [ViGEmBus](https://github.com/nefarius/ViGEmBus/releases) installed (already included if you use Sunshine).
- **Windows (Client):** works out of the box with XInput **and** native DirectInput8 controllers — including PlayStation (DualShock 4 / DualSense), Nintendo Switch Pro, Logitech DirectInput, and generic USB gamepads — with zero external DLLs and no DS4Windows / XOutput / Steam required. Custom DirectInput layouts can optionally be overridden via the `SDL_GAMECONTROLLERCONFIG` environment variable. *(Note: rumble is supported on XInput controllers; DirectInput devices run in non-exclusive background mode without Force Feedback.)*
- **Linux (Server):** write access to `/dev/uinput`. Load with `sudo modprobe uinput` if missing, add your user to `input` (`sudo usermod -aG input $USER`, then re-login), and ensure a udev rule such as `KERNEL=="uinput", MODE="0660", GROUP="input"`.
- **Linux (Client):** read access to `/dev/input/event*` (usually automatic for desktop sessions or members of the `input` group).
- **LAN Firewall:** allow **UDP port `42069`** (default) on your private network (Windows Defender Firewall will prompt on first run — allow **Private networks**).

---

## Usage

### Interactive mode (just run or double-click)

```bash
./padwarp
```

Press **`S`** for Server (gaming PC) or **`C`** for Client (PC with controllers plugged in). While running:
- **`M`** hot-swaps emulation mode between **Xbox 360** and **DualShock 4 (+ IMU)** (Client)
- **`I`** prints live connected controller status & mode (Client)
- **`V`** toggles verbose packet logging
- **`Q`** (or `Ctrl+C` / closing the window) exits cleanly, stops rumble, and unplugs virtual controllers

### CLI flags

```bash
# Start directly as server (listens on all IPv4 interfaces, 0.0.0.0)
padwarp --server

# Bind server to a specific local interface or VPN IP (implies --server)
padwarp --bind 192.168.1.50

# Start directly as client (auto-discovers server on LAN)
padwarp --client

# Start client in DualShock 4 mode (with real gyro/accel IMU) and 8% radial deadzone
padwarp --client --ds4 --deadzone 8

# Connect directly to a specific IPv4 or hostname (implies --client)
padwarp --host 192.168.1.50 --port 42069 --verbose

# Inspect local controllers (VID:PID, GUID, profile & live raw/mapped inputs) without a server
padwarp --inspect
```

---

## Troubleshooting

| Symptom | Fix |
| :--- | :--- |
| `No servers found` during discovery | Make sure the server is running, both PCs are on the same LAN/subnet, and **UDP `42069`** is allowed on Private networks. You can also press **`M`** to type the server IP shown in the server window. |
| `No response from server ...` on client | Usually Windows Firewall blocking inbound UDP `42069` on the host PC, or the server was closed/changed IP. |
| PS4/PS5 or generic USB pad not detected or mis-mapped on Windows | Native DirectInput8 support is built in (zero extra drivers/DLLs). Run `padwarp --inspect` to check VID:PID, GUID, and live inputs. If a rare generic USB pad has swapped buttons or axes, pass an SDL2 Windows mapping line in `SDL_GAMECONTROLLERCONFIG` or place a `gamecontrollerdb.txt` next to `padwarp.exe`. |
| Stick drift on older/generic controllers | Pass `--deadzone <1-30>` (e.g. `--deadzone 8`) on the client to apply a smooth radial deadzone before streaming. |
| `Could not connect to ViGEmBus` | Install [ViGEmBus](https://github.com/nefarius/ViGEmBus/releases) on the Windows host PC (or install Sunshine, which bundles it). |
| `Permission denied opening /dev/uinput` | Add your user to `input` (`sudo usermod -aG input $USER`), add a udev rule (`KERNEL=="uinput", MODE="0660", GROUP="input"`), and re-login. |
| `UDP port 42069 is already in use` | Another `padwarp` server is running, or another app uses that port. Pass `--port <port>` on both server and client. |
| Protocol version mismatch warning | Both machines must run compatible versions of `padwarp`. Download the latest release on both PCs. |

---

## Build from source

Requires [Rust](https://rustup.rs/) (edition 2024). On Linux, install `libudev-dev` and `pkg-config` (or `systemd-libs` / `pkgconf` on Arch).

```bash
cargo build --locked --release
```

The compiled binary will be at `target/release/padwarp.exe` (Windows) or `target/release/padwarp` (Linux).

## License

[GPL-3.0](LICENSE) — © TheBrunoRM

# Thermview

A fast, minimal viewer for Meridian SenXor thermal cameras (MI0801/MI0802 80×62,
MI1602 160×120, MI0502 50×50) over USB or Wi-Fi, including Waveshare's ESP32-S3
thermal modules. It replaces `SenXorEvkViewer`.

![Live thermal view of a person waving](docs/thermview.gif)

A recording from the Waveshare module with the rebuilt firmware: 29 fps, Filter Low, Inferno,
at the sensor's own 80×62 pixels.

```
thermview           normal start, auto-connects to a SenXor
thermview --demo    built-in simulated sensor
```

## Setup

What this was built and tested with: Waveshare's ESP32-S3 thermal camera module (SenXor MI0802,
80×62) on Windows 11 and macOS 27 (Apple silicon), over USB.

1. Get Thermview: `thermview.exe` from
   [Releases](https://github.com/exie1122/thermview/releases) (Windows x64, unsigned, so
   SmartScreen may ask once), or build it (below). On macOS, build it.
2. For the Waveshare module, flash the faster firmware and switch the module to USB mode:
   follow the install steps in
   [thermview-firmware](https://github.com/exie1122/thermview-firmware#install). It takes a few
   minutes and keeps a full backup. The module goes from 7.7 to 29.4 fps and from 145 to 21 ms of
   delay. Thermview also works with the stock firmware over USB, just slower. Wi-Fi is
   implemented but has only been tested against a simulated camera.
3. Plug the module in and start Thermview. It finds the camera by its USB ID and connects.
   Filter Low or High for less noise; Smooth off shows the real pixels.

Other SenXor boards (Meridian's EVKs) should connect the same way, but only the Waveshare module
has been tested. Linux builds should work with `cargo build --release` but are untested.

## What it does

- Finds SenXor ports by USB ID and connects on its own, including after a replug.
- Network cameras: pick a saved address in the port list or type the camera's IP
  (port 3333 is assumed). Reconnects on its own if the link drops.
- Live image with palette, auto or manual range, hot and cold markers, centre and
  cursor temperatures, °C / °F / K, rotate and flip, smooth upscaling.
- Sensor settings: emissivity, offset, frame rate, gain. Raw register read and write.
- Denoising runs in Thermview, not on the camera (Filter: Off / Low / High). On connect it turns the
  module's own filters off: they cost about 17 ms of delay per frame and average over time whether or
  not anything moved, which leaves trails. Each pixel averages its recent frames (up to 24 on Low, 96
  on High) and restarts the moment its neighbourhood changes by more than the noise explains, so
  moving things leave no trail; an edge-preserving blur scaled to each pixel's remaining noise covers
  what just moved. On the MI0801 at 29 fps this takes raw noise of 3.4 K per frame to about 0.15 K
  (Low) or 0.09 K (High) frame to frame, in under 1 ms per frame. Recordings keep the raw frames.
- Snapshot (`S`): PNG of the image plus CSV of temperatures in °C.
- Record (`R`): raw frames to a `.tvraw` file. `P` cycles palettes, `Ctrl+C` (`Cmd+C` on macOS) copies the image.
- Files go to `Pictures\Thermview` in your user folder (`~/Pictures/Thermview` on macOS and Linux).

## Why it is faster than the vendor viewer

| | SenXorEvkViewer | Thermview |
|---|---|---|
| Parsing | one byte at a time, each byte appended to two Qt containers | each USB read parsed as one slice |
| Connect | writes INI defaults over the sensor's settings | reads the sensor's settings in one RRSE |
| Size | 23 MB | 7 MB |

Serial I/O runs on its own thread and reads return as soon as data arrives. The UI
repaints exactly once per sensor frame and only draws the newest one. Dragging a
setting sends only the latest value to the sensor.

Measured with the simulated sensor at 25.5 fps: about 1 ms of CPU per frame for UI and
render, about 7 % of one core in total. The connection handshake takes about 1 ms
against the simulator; on real hardware it is 4 to 5 USB round trips.

## Waveshare ESP32-S3 thermal module

The module runs Meridian's SenXorTCP bridge firmware, which has two modes, kept in the
setting `BFI_OP_MODE` (NVS namespace `meridian`):

| Mode | `BFI_OP_MODE` | How to connect |
|---|---|---|
| Wi-Fi (factory) | missing or `0` | Join the module's hotspot `WSThermal` (password `12345678`), or put it on your network with Waveshare's BluFi app, then pick `192.168.4.1:3333` or type its IP |
| USB | `1` | Plug it in. It shows up as a SenXor EVK and Thermview connects by itself |

Measured on an MI0802-M6S module over USB: 34 ms to connect, register writes
acknowledged in about 12 ms. Waveshare's firmware gives 6 fps at its default divider and
7.5 fps at full rate, capped by the averaging and filtering it runs on the ESP32. The
rebuilt firmware ([thermview-firmware](https://github.com/exie1122/thermview-firmware)) gives
29.4 fps, the sensor's readout limit, with about 21 ms from the end of a capture to the frame
on the PC.

To switch modes, set `op_mode` in Waveshare's BluFi app, or write the setting with esptool as
in the firmware's [install steps](https://github.com/exie1122/thermview-firmware#install)
(`tools/nvs_set_str.py` there adds the key to a backup of the settings partition).

## Not ported

Life detection, TCP remote control, multiple sensors side by side, dead-pixel mode,
product calibration and INI loading.

## .tvraw format

```
8 bytes   "TVRAW001"
u16       width
u16       height
4 bytes   reserved
then per frame:
u64       microseconds since recording started
u16       sensor frame counter
2 bytes   reserved
u16[w*h]  pixels in deci-Kelvin, row-major
```

All little-endian. Reading it in Python:

```python
import numpy as np
raw = open("thermview_….tvraw", "rb").read()
w, h = map(int, np.frombuffer(raw, "<u2", 2, 8))
rec = np.dtype([("t_us", "<u8"), ("counter", "<u2"), ("pad", "<u2"), ("dk", "<u2", (h, w))])
frames = np.frombuffer(raw, rec, offset=16)
celsius = frames["dk"] / 10 - 273.15
```

## Build

Needs Rust (stable, edition 2024).

```
cargo build --release          # target/release/thermview (thermview.exe on Windows)
cargo install --path .         # or: build and copy it to ~/.cargo/bin, which is on your PATH
cargo test
```

`cargo test --release -- --ignored` adds two tests that need inputs: `real_camera` talks to a
connected module (`THERMVIEW_PORT=COM3`, or `/dev/cu.usbmodem…` on macOS), `recorded_frames` runs the denoiser over a file of raw
80×62 frames (`THERMVIEW_DN_BIN`, u16 little-endian deci-Kelvin, frame after frame).

Protocol notes are in [PROTOCOL.md](PROTOCOL.md). Palettes: Inferno and Magma from
matplotlib (CC0), Turbo from Google (Apache-2.0); see `tools/gen_palettes.py`.

## License

MIT, see [LICENSE](LICENSE). SenXor is Meridian Innovation's trademark; this project isn't
affiliated with Meridian or Waveshare.

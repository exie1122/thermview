# SenXor USB protocol notes

Recovered from `SenXorEvkViewer_2024.06.06.exe` (SHA-256 `d5eae17b…627b69e`, a
statically linked Qt 5 + OpenCV C++ app, `libsenxorqt5`) with Ghidra 12.1.4. Cross-checked
against Meridian's own Apache-2.0 driver `pysenxor-lite` 3.1.7. Addresses refer to that exe.

## Transport

USB CDC serial. VID `0x0416`, PID `0xB002` (EVK), `0xB020` (XPRO), `0x9393` (XCAM).
115200 8N1, no flow control (the baud rate is ignored by CDC).

## Framing

Both directions use the same frame:

```
"   #"  LLLL  CMD  data  CCCC
```

- `LLLL`: 4 hex digits, length of `CMD + data + CCCC`.
- `CMD`: 4 ASCII letters.
- `CCCC`: 4 hex digits, byte sum of `LLLL + CMD + data`, truncated to 16 bits.
  Host commands may send `XXXX` instead. The vendor app sends real checksums for some
  commands, e.g. `#000ARREGB20275`.

| Command | Host sends | Device replies |
|---|---|---|
| RREG | `RREG{addr:02X}` | `RREG{value:02X}` |
| WREG | `WREG{addr:02X}{value:02X}` | `WREG` (always `   #0008WREG01FD`) |
| RRSE | `RRSE{addr}{addr}…FF` | `RRSE{addr}{value}{addr}{value}…` |
| WRSE | `WRSE{addr}{value}…FF` | `WRSE` |
| GFRA | (pushed while streaming) | frame payload, see below |
| SERR | | camera module not detected |

The vendor's command list string (`WREG,RREG,WRSE,…`) also names RRAL, WEEP, REEP,
WFLA, RFLA, GFAV, GFRC, WCAL, SFMO, SCMO, CCAP, DACA, TEST, FTES, OVEN, HOST. The viewer
does not need them.

## GFRA payload

Little-endian `u16` words. Pixels are deci-Kelvin: `°C = v / 10 - 273.15`.

| Sensor | Payload bytes | Header at | Pixels at | Size |
|---|---|---|---|---|
| MI08xx | 10240 (`#2808GFRA`) | 160 | 320 | 80 × 62 |
| MI08xx, no header | 10080 | | 160 | 80 × 62 |
| MI16xx | 39680 | 960 | 1280 | 160 × 120 |
| MI16xx, no header | 39360 | | 960 | 160 × 120 |
| MI05xx | 5200 | 100 | 200 | 50 × 50 |

Header words: `[0]` frame counter, `[1]` VDD × 10⁴ V, `[2]` die temperature in 0.01 K,
`[3..4]` timestamp (low, high), `[5]` max dK, `[6]` min dK, `[7]` CRC.

## Registers used

| Addr | Name | Notes |
|---|---|---|
| B1 | FRAME_MODE | bit0 single frame, bit1 continuous, bit5 no header, bit7 raw ADC. Vendor starts with `03`, stops with `00`. |
| B2/B3 | FW version | `major.minor` nibbles in B2, build in B3 |
| B4 | FRAME_RATE | divider, 0 or 1 = full rate |
| B9 | GAIN | 0 = 1.0, 1 = auto, 2 = 0.25, 3 = 0.5 |
| BA / BB | SENXOR_TYPE / MODULE_TYPE | model lookup |
| C2 | SENSITIVITY_FACTOR | |
| CA | EMISSIVITY | percent |
| CB | OFFSET_CORR | signed, 0.1 K steps |
| D0 | temporal filter | bit0 enable, bit1 init |
| 20 | STARK filter | firmware ≥ 4.4.8 |
| 25 | min/max stabilisation | firmware ≥ 4.4.8 |
| E0–E5 | serial number | `YYWWLLSSSSSS` as hex |

## Vendor behaviour worth knowing

- Filter presets (moc slots 0x32/0x33/0x34 in `FUN_14006e4d0`, bodies at `0x1400338f0`,
  `0x140033830`, `0x140033770`; firmware check against `"4.4.8"` in `FUN_140032720`):
  - None: `25=00`, `20=00` (new firmware), `D0=00`
  - Low: `20=03`, `25=01` (new firmware), then `D0=02`, `D0=03`
  - High: `25=03`, `20=03`, `D0=00` on new firmware; `D0=02`, `D0=03` on old firmware.
    High also turns on host-side processing in the viewer, which is not ported.
- After connecting, the vendor app writes INI defaults to the sensor with one WRSE
  (`B4`, `CA`, `C2`, `CB`; "setDefaultSenXorValue" in `FUN_14003bde0`, which the Connect
  handler `FUN_140031000` hooks up as a slot), overwriting the sensor's frame rate,
  emissivity, sensitivity and offset. Thermview reads them instead.
- The receive parser (`FUN_14005f1c0`) is a byte-at-a-time state machine: every payload
  byte is appended separately to a `QByteArray` and a `QVector<int>`, and each frame passes
  through a debug log call. Thermview parses each USB read as one slice and validates the checksum.

## Meridian ESP32 bridge firmware (Waveshare thermal modules)

Read from a module running `senxorESP32S3` 2.24 ("SenXorTCP Ver. 2.24 SenXorLib 4.4.26")
and from Waveshare's published source (`waveshareteam/Thermal-ESP32-Demo`).

- Same framing and commands as the EVK, over TCP port 3333 in Wi-Fi mode or over a
  TinyUSB CDC port with the EVK's IDs (`0416:B002`) in USB mode.
- GFRA checksums are wrong. The firmware sums from the length field to the end of the
  packet, which includes the checksum field itself, after the frame copy has spilled
  two pixel words into it. Viewers must not reject frames on checksum.
  Replies to RREG, WREG and RRSE have correct checksums.
- WREG and RREG replies are followed by a NUL byte (the C string terminator).
- The TCP server parses one command per `read()` of at most 49 bytes and resets its
  parser afterwards. Send one command at a time with TCP_NODELAY.
- Streaming follows `B1` as on the EVK, and stops when the client disconnects.
- `B2`/`B3` report the bridge firmware (2.8.0 here), not SenXorLib, so viewers that gate
  features on 4.4.8 treat it as old firmware. In `RRSE`, registers `0x20`, `0x25` and `0x30`
  read `FF`, but the firmware does run STARK and min/max stabilisation, and single `RREG`
  reads of `0x20` and `0x25` return their real values (03 and 01 at boot).
- Mode switch: NVS string `BFI_OP_MODE` in namespace `meridian`, `0` or missing for
  Wi-Fi, anything else for USB. Written by the BluFi app's custom data field `op_mode`.
- Factory Wi-Fi defaults: hotspot `WSThermal` / `12345678` at `192.168.4.1`, station
  network `WSTEST` / `waveshare0755`. The REST server on port 80 serves `/info`.
- Waveshare's firmware tops out near 7.5 fps over USB on an MI0802-M6S: it averages
  frames and its USB path loses time to a race between cores. The rebuilt firmware
  ([thermview-firmware](https://github.com/exie1122/thermview-firmware)) reaches 29.4 fps.

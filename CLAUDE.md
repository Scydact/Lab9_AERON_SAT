# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this repo is

A single Arduino sketch (`Lab6_satellite_integration_program.ino`) for the **HEPTA-SAT** educational
CubeSat/CanSat kit, built against the on-board **HEPTA-SAT-Library** (`src/`), which is a **git
submodule** (`.gitmodules` → `https://github.com/HEPTA-SAT-TRAINING/HEPTA-SAT-Library.git`, checked
out at a detached HEAD). Do not treat `src/` as ordinary project code: it's a separate repo. If you
need to change library behavior, be aware you're editing inside the submodule checkout and changes
there won't be tracked by commits to this repo's history in the normal way — check `git -C src
status` before assuming edits are "just part of the sketch".

Target hardware: RP2350 (`rp2040:rp2040:generic_rp2350` via the arduino-pico core), configured in
`.vscode/arduino.json` (gitignored locally but present in this checkout). Board is the **full**
HEPTA-SAT board (V4.1.1 EPS mapping), not the Lite variant.

## Build / upload

This is an Arduino IDE / `arduino-cli` sketch, not a hosted toolchain project — there's no
package.json/Makefile. To build or upload:

```bash
arduino-cli compile --fqbn rp2040:rp2040:generic_rp2350 .
arduino-cli upload -p <PORT> --fqbn rp2040:rp2040:generic_rp2350 .
```

(Equivalently, open `Lab6_satellite_integration_program.ino` in the Arduino IDE with the RP2040
board package installed, select the matching board/flash/PSRAM options from `.vscode/arduino.json`,
and Upload.) There is no automated test suite in this repo — verification is done on real hardware
via the serial/XBee monitor described below.

Before building, make sure the `src` submodule is checked out:

```bash
git submodule update --init --recursive
```

## Runtime interaction (no unit tests — this is how you "verify" behavior)

The sketch talks over two channels at once: **USB Serial** (`cdh.*`, human-readable logs) and an
**XBee radio link** (`com.*`, the actual downlink protocol). Both mirror the same `print`/`println`/
`printf`/`is_cmd_received`/`get_command` API (see [src/docs/modules/cdh.md](src/docs/modules/cdh.md)
and [src/docs/modules/com.md](src/docs/modules/com.md)) — using the wrong one for downlink data vs.
debug logging is an easy bug to introduce.

Interactive testing is via the browser-based Web Serial monitor at 38400 baud (Chrome/Edge only):
https://hepta-sat-training.github.io/HEPTA-SAT-Serial_Monitor/ — see [README.md](README.md).

Single-character commands the sketch currently dispatches in `loop()`
([Lab6_satellite_integration_program.ino](Lab6_satellite_integration_program.ino)):
- `a` — prints "Hello HEPTA-SAT" x10
- `b` — writes battery voltages to `test.txt` on SD, reads it back
- `c` — downlinks 10 accelerometer samples
- `d` — downlinks 10 gyroscope samples
- `e` — camera snapshot + image downlink (uses `HeptaCom::downlink_image_file` / `send_image_error`)

## Library architecture (`src/`, from HEPTA-SAT-Library)

Three layers, so the full board and the Lite board share one implementation while keeping pins and
conversion formulas separate (full detail: [src/docs/architecture.md](src/docs/architecture.md)):

```
entry header   HeptaSat.h (full board)   /   HeptaSatLite.h (Lite board)
                    │  fixes pins              │  fixes pins
board layer    src/hepta_sat/            /   src/hepta_sat_lite/
               HeptaCdh/Com/Eps/Sensor        HeptaLiteCdh/Com/Eps/Sensor
                    │  both call into
base layer                   src/common/
               HeptaCdhBase · HeptaComBase · HeptaEpsBase · HeptaSensorBase · HeptaStorage
                    │  compose
driver layer                 src/drv/
               AdcMcp3208 · CameraArducam2mp · Gps1818mk (Bno055 IMU) · Xbee · UnitRoller · …
```

- **Entry headers** (`src/HeptaSat.h` / `src/HeptaSatLite.h`) are the only headers a sketch should
  include, and only one of them — mixing full/Lite classes is unsupported (pins differ). This
  sketch includes `src/HeptaSat.h` and uses `HeptaCdh`/`HeptaCom`/`HeptaEps`/`HeptaSensor`.
- **Board layer** only fixes hardware config (pins) in each class's constructor and adds
  board-specific conversions; it has no real logic of its own.
- **Base layer** (`src/common/`) has the actual subsystem logic, parameterized by what the board
  layer passes in. Base-class constructors are protected — sketches can't instantiate them
  directly, only through a board subclass.
- **Driver layer** (`src/drv/`) is hardware-only (SPI/I2C/UART chip drivers), with no knowledge of
  HEPTA-SAT; base/board classes compose drivers (e.g. `HeptaSensor` owns `CameraArducam2mp` +
  `Gps1818mk`; `HeptaComBase` owns `Xbee`).

When changing subsystem behavior, the fix almost always belongs in `src/common/` (shared by both
boards) — only touch `src/hepta_sat/` or `src/hepta_sat_lite/` for pin/wiring changes.

### Subsystems, at a glance

| Subsystem | Full board class | Lite class | Notes |
|-----------|------------------|------------|-------|
| CDH | `HeptaCdh` | `HeptaLiteCdh` | USB Serial + SD card + command byte interface |
| COM | `HeptaCom` | `HeptaLiteCom` | XBee over `SoftwareSerial` (RX 15 / TX 14 on both boards), fixed 38400 baud, AT/Transparent mode only (no API-mode framing) |
| EPS | `HeptaEps` | `HeptaLiteEps` | Bus voltage always on GP26/`VBAT_DIVIDER`; full board also has 5V/3V3/SAP rails + solar/charge current via an external MCP3208 SPI ADC, bus current on MCU ADC GP28, and a switchable 3V3 rail (pin 20, **active-high**: HIGH = ON) |
| Sensor | `HeptaSensor` | `HeptaLiteSensor` | BNO055 IMU + temperature on both; GPS (GP-1818MK) and camera (Arducam Mini 2MP Plus, JPEG via ArduChip FIFO over shared SPI + OV2640 over I2C) only on the full board |

Full pin maps: [src/docs/boards/hepta-sat.md](src/docs/boards/hepta-sat.md) (this sketch's board) and
[src/docs/boards/hepta-sat-lite.md](src/docs/boards/hepta-sat-lite.md). Per-subsystem API reference:
[src/docs/modules/](src/docs/modules/). Per-driver notes: [src/docs/drivers/](src/docs/drivers/README.md).

### Image downlink: v1 vs v2

Two parallel, independent image-transfer implementations exist under `src/common/`:
`hepta_image_tx.{h,cpp}` (v1, `com.downlink_image_file()`) and `hepta_image_tx_v2.{h,cpp}`
(v2, `com.downlink_image_file_v2()`). v2 exists specifically to harden the transfer against
**RF channel contention** (many co-located XBee pairs, not weak signal) — grouped XOR parity
instead of one whole-image parity packet, tunable payload size, and a tunable inter-packet delay.
Counterintuitively, the defaults use a *larger* payload than v1 (80 B vs. v1's fixed 64 B) with no
jitter: an earlier smaller-payload/jittered-delay config was measured sending ~2.2x v1's packet
count and taking ~4.5x as long for the same image, because per-packet RF overhead is roughly fixed
regardless of payload size — packet count, not frame duration, dominates collision exposure. See
[src/docs/protocols/image-tx-v2.md](src/docs/protocols/image-tx-v2.md#tuning-heptaimagetxv2config)
for the measured numbers before changing these defaults again, the full wire format, and
receiver-side notes (progress bar / ETA / live preview are designed for but **not implemented**
anywhere yet — that doc has the intended approach).
[Lab6_satellite_integration_program.ino](Lab6_satellite_integration_program.ino) splits
capture and downlink into three commands: `'p'` captures/overwrites the saved picture (reports its
size, doesn't downlink); `'1'`/`'2'` downlink the saved picture over v1/v2 respectively, capturing
one first via `ensure_picture_saved()` only if none is saved yet (`cdh.file_exists(PICTURE_FILENAME)`).
This lets one capture be re-downlinked repeatedly (compare v1 vs v2, retry a lossy transfer) without
retriggering the camera. `'h'` lists all commands (keep it in sync when adding more). `'t'`
(temperature) is a reserved letter for a future command — not implemented, kept free intentionally;
check the sketch's reserved-letters comment before claiming a new one. v1 and v2 share the CRC16
implementation
(`HeptaImageTx::crc16_ccitt_false_update`, an incremental variant v2 calls into) and the ERROR
packet path (`HeptaImageTxV2::send_error()` delegates to `HeptaImageTx::send_error()`) — don't
duplicate either if extending further. The companion [HEPTA-SAT-Serial_Monitor](../HEPTA-SAT-Serial_Monitor)
viewer (sibling repo, not a submodule of this one) decodes both wire formats and auto-detects which
one it's looking at from the START packet's payload length; its `ImageAssembler` recovers one lost
DATA packet per parity group for v2 (vs. one lost packet total for v1).

### GPS: non-blocking by necessity

`sensor.gps_get_all()` (the GP-1818MK driver, [src/drv/gps_gp1818mk.cpp](src/drv/gps_gp1818mk.cpp))
blocks ~1 s per call even with a fix already available — it's waiting for the right NMEA sentence to
cycle back around at the module's 1 Hz output rate — and with no fix yet, it doesn't wait for one, it
just returns `false` for that attempt. There's no "block until fix" mode in the driver; a cold-start
fix can take ~2 minutes, and *any* retry loop that waits for one blocks whatever calls it. Calling it
from inside a command handler would therefore stall `loop()` — HK telemetry, the bus-voltage safety
switch, and command dispatch itself — for up to that whole window with no way to intervene.

So GPS is a small non-blocking state machine instead: `'g'`/`'G'` just flip a `gps_tracking` bool and
return instantly; `poll_gps()` (called once per `loop()` iteration, see the sketch) does one
`gps_get_all()` attempt when tracking is on and caches the result; `'f'` only ever reads that cache,
never touches the GPS driver itself. `loop()`'s trailing `delay(1000)` is skipped while tracking is
on, since `poll_gps()`'s own ~1 s cost roughly substitutes for it — without that, HK cadence would
silently halve for as long as tracking stays on. Follow this same shape (flip a flag, poll from
`loop()`, cache the result) for the reserved `'t'` command or anything else that might block.

### Things easy to get wrong here

- **3V3 switch polarity** is active-high (HIGH = ON) on V4.1.1 hardware — this flipped from earlier
  board revisions; don't assume the opposite when touching EPS power-cycling logic.
- **XBee is Transparent-mode only.** `set_api_mode()` only flips `AP=1` on the radio; the library
  does not implement API frame parsing, so `send()`/`receive()` will not work correctly afterward.
- **`send()`/`write()` do not append newlines** — callers must add `\r\n`/`\n` explicitly (see how
  `com.printf(...)` in the sketch always includes `\r\n`).
- **XBee transmit power** is set via `Xbee::set_power_level(XbeePowerLevel, bool save=false)`
  (`ATPL0`-`ATPL4`, `XbeePowerLevel` in [src/drv/xbee.h](src/drv/xbee.h)), exposed on `HeptaComBase`
  as `com.set_power_level(...)`. It goes through the same command-mode / optional-`ATWR` flow as the
  mode setters — see [src/docs/drivers/xbee.md](src/docs/drivers/xbee.md#transmit-power-level). The
  kit's radio is a **Digi XBee S2C (non-PRO)**; on that module `PL0`-`PL4` spans roughly -8 dBm to
  +8 dBm (`PL4` is the power-on-reset default) — a PRO module would go higher and adds a separate
  `PM` boost parameter this driver doesn't touch.
- **XBee mode changes are slow**: `set_transparent_mode()`/`set_api_mode()` need `+++` guard times,
  taking several seconds; pass `save=true` only when the setting must survive a power cycle (`ATWR`
  wears nonvolatile memory — don't call it often).
- Camera CS (GP0) shares the SPI bus with the SD card and MCP3208; `HeptaCdh::begin()` drives it
  high to keep the camera deselected until `CameraArducam2mp` explicitly selects it.

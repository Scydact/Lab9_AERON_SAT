# Lab6_satellite_integration_program

## Web Serial Monitor

Open in **Chrome or Edge**, then **Add Port** → **Connect** (38400 baud):

[https://hepta-sat-training.github.io/HEPTA-SAT-Serial_Monitor/](https://hepta-sat-training.github.io/HEPTA-SAT-Serial_Monitor/)

- HK lines appear every second in the output pane.
- `a` — prints `Hello HEPTA-SAT` ten times (1 s apart).
- `b` — saves battery voltages to `test.txt` on the SD card, then reads the file back over COM.
- `c` — downlinks 10 accelerometer samples (1 s apart).
- `d` — downlinks 10 gyroscope samples (1 s apart).
- `p` — captures a camera snapshot to SD (overwriting any previous one) and reports its file size.
  Does not downlink it.
- `1` — downlinks the saved picture as JPEG over image protocol v1. Captures one first via `p`'s
  logic if none is saved yet.
- `2` — same as `1`, but over image protocol v2, hardened for a noisy/contended RF room (grouped
  parity, shorter packets, jittered timing). See [src/docs/protocols/image-tx-v2.md](src/docs/protocols/image-tx-v2.md).
- `g` — starts GPS tracking. Non-blocking: returns immediately, polls for a fix once per second in
  the background. A cold-start fix can take ~2 minutes; poll `f` periodically until it reports one.
- `G` — stops GPS tracking. The last fix stays cached and is still reported by `f` until `g` starts
  tracking again.
- `f` — reports the currently cached GPS fix (lat/lon/alt/velocity/heading + its age), or "no fix
  yet" / "tracking is off" as appropriate. Never blocks.
- `h` — lists available commands.

Typical flow: `p` once to capture, then `1` and/or `2` as many times as you like against the same
saved picture (e.g. to compare v1 vs v2, or retry a lossy transfer) without retriggering the camera.

`t` (temperature) is reserved for an upcoming command — not implemented yet.



## Firmware

Open `Lab6_satellite_integration_program.ino` in the Arduino IDE and upload to your board. For library and submodule setup, see [src/README.md](src/README.md).

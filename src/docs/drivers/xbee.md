# XBee driver

Files: [drv/xbee.h](../../drv/xbee.h),
[drv/xbee.cpp](../../drv/xbee.cpp)

`Xbee` owns the SoftwareSerial connection and implements device-specific XBee
behavior:

- raw byte transmission and reception
- command-mode guard times and the `+++` sequence
- AT command transmission and response handling
- `AP=0` / `AP=1` mode changes
- transmit power level (`PL`) changes
- optional `ATWR` nonvolatile storage

The driver does not depend on HEPTA-SAT board classes. RX/TX pins are supplied
to its constructor by `HeptaComBase`. The UART baud rate is fixed at 38400 and
must match the XBee `BD=5` setting configured in XCTU.

The initial version supports AT / Transparent mode communication. It can change
the radio to API mode, but API frame construction and parsing are not yet
implemented.

## Transmit power level

`bool set_power_level(XbeePowerLevel level, bool save = false)` sends `ATPL<n>`
(via the same command-mode / optional-`ATWR` flow as `set_transparent_mode()` /
`set_api_mode()`) to change the module's transmit power. `XbeePowerLevel` is
declared at file scope in [drv/xbee.h](../../drv/xbee.h):

| Value | AT command | Non-PRO XBee S2C¹ | Meaning |
|-------|-----------:|-------------------:|---------|
| `XBEE_POWER_LEVEL_LOWEST`  | `ATPL0` | -8 dBm | Lowest transmit power |
| `XBEE_POWER_LEVEL_LOW`     | `ATPL1` | -4 dBm | |
| `XBEE_POWER_LEVEL_MEDIUM`  | `ATPL2` |  0 dBm | |
| `XBEE_POWER_LEVEL_HIGH`    | `ATPL3` |  2 dBm | |
| `XBEE_POWER_LEVEL_HIGHEST` | `ATPL4` |  8 dBm | Highest transmit power, POR default |

¹ The HEPTA-SAT kit ships a **Digi XBee S2C** (Zigbee, non-PRO — module
markings e.g. "S2C ... 94V-0" per the PCB silkscreen's UL flammability
rating). Per Digi's *XBee/XBee-PRO S2C RF Module* manual, `PL` on the
non-PRO S2C spans roughly -8 dBm to +8 dBm as above; the PRO variant goes
significantly higher and also gains a separate `PM` (power boost mode)
parameter that this driver does not set. Confirm against the exact
datasheet/XCTU before relying on these figures for range planning — dBm
mappings have changed across firmware revisions.

As with the mode setters, `save=true` is needed only if the power level must
survive a power cycle (`ATWR` wears nonvolatile memory, so avoid calling it
often).

# DCBswitch

Firmware for the **DCBswitch** MIPS module (Teensy 4.0), built with PlatformIO.
Ported from the Arduino IDE. Current version: **1.3** (Dec 19, 2026). Release builds are in
[firmware/](firmware/).

The module can run inside a MIPS system (over the TWI/I2C bus) or standalone
(commands over USB serial).

## Features

- 4 DC bias outputs, ±250 V, with voltage readback, supply on/off and readback-error trip protection
- 4 digital inputs (Q–T) and 4 digital outputs (A–D)
- 2 high-speed FET switches, optionally following a digital input
- 2 pulse generators: arm/trigger inputs, delay, skip count, width, period, pulse count, re-trigger,
  and trigger output on a digital output, FET switch or DC bias channel
- 2-channel ramp generator: up to 10 (time, voltage) points per channel, period, cycle count, external trigger
- Settings and calibration saved to on-board flash (LittleFS)
- MIPS bus interface with EEPROM emulation and serial-over-TWI

## Build and upload

Requires [PlatformIO](https://platformio.org/).

```sh
pio run                 # build
pio run -t upload       # build and flash the Teensy
pio device monitor      # USB serial console
```

Dependencies are fetched from GitHub by `platformio.ini`:
[GAACE_Core](https://github.com/GordonAnderson/GAACE_Core) and
[ArduinoThread](https://github.com/GordonAnderson/ArduinoThread) and
[GAACE_Script](https://github.com/GordonAnderson/GAACE_Script). They are not pinned to a
revision, so pin them (`repo.git#<tag-or-commit>`) before a release.

## Layout

| Path | Purpose |
|------|---------|
| `src/DCBswitch.cpp` | Application: setup/loop, command table and handlers, pulse and ramp generators, TWI handling |
| `include/DCBswitch.h` | Pin map, TWI command codes, settings structures, handler prototypes |
| `src/DIN.cpp`, `include/DIN.h` | Digital input class: one pin interrupt fanning out to several callbacks |
| `src/Hardware.cpp`, `include/Hardware.h` | DAC/ADC update helpers for the AD5592 |
| `src/TWIext.cpp`, `include/TWIext.h` | Helpers to read/write multi-byte values on the TWI interface |
| `firmware/` | Release firmware, `DCBswitch_V<version>.hex` |
| `panel/` | MIPS host app control panels with help files: `DCBswitch.cfg` (standalone, USB) and `DCBswitch_MIPS.cfg` (module in a MIPS system) |
| `TEST_PLAN.md` | Bare Teensy 4.0 hardware test plan |

## Release firmware

`firmware/` holds one `.hex` per release, named with its version (`DCBswitch_V1.3.hex`). Flash one
without PlatformIO using the [Teensy Loader](https://www.pjrc.com/teensy/loader.html): File > Open
HEX File, turn on Automatic Mode, then send `BLOAD` over USB (or press the button on the Teensy).
`BLOAD` turns the HV supply off, stops the generators and reboots into the Teensy bootloader; the
Teensy Loader then programs the module. It is refused from scripts and over TWI. To make a release, update `Version` and the version
history in `src/DCBswitch.cpp`, build with `pio run`, and copy `.pio/build/teensy40/firmware.hex`
to `firmware/DCBswitch_V<version>.hex`.

## MIPS control panel (standalone)

`panel/DCBswitch.cfg` is a control panel for the MIPS host app when the module is used standalone
over USB. Connect to the DCBswitch in the MIPS app, then Tools > Load configuration... and pick the
file; keep `DCBswitch_help.txt` beside it. Tabs cover the DC bias outputs and HV supply, both pulse
generators, the ramp generator, digital IO and the script slots, with an HV status light and an
"All off" button. The HV supply, generators and scripts are started only with buttons, which are not
stored in method files, so loading a method never turns anything on. The module must be named
`DCBswitch` (its default); otherwise edit the `Define,SYS` line.

## MIPS control panel (MIPS system)

`panel/DCBswitch_MIPS.cfg` is the panel for a DCBswitch installed in a MIPS system. The host app
talks to the MIPS controller, which relays the MIPS `DCBS`/`PG` commands to the module over TWI.
Connect to the MIPS system, load the file and keep `DCBswitch_MIPS_help.txt` beside it. It covers the
HV supply, DC bias outputs, FET switches, both pulse generators and digital IO for module 1, with
the same HV light, "All off" button and button-only start design as the standalone panel. The
system must be named `MIPS` (the default); otherwise edit the `Define,SYS` line. The help file
explains how to make a module 2 panel (channels 5-8, switches and generators 3-4).

MIPS has no commands for the ramp generator, scripts, calibration or saving to the module's flash,
so those are left out; use USB and the standalone panel. Two MIPS controller firmware faults keep
controls off this panel: `PDCBSSW` passes its arguments as numbers to a text handler and sends a
0-based switch number, and `GDCBSRBTST` uses the TWI code the module answers with the readback
voltages, so it does not return TRUE/FALSE.

## Hardware (Teensy 4.0 pins)

| Function | Pins |
|----------|------|
| Digital outputs A–D | 23, 22, 21, 20 |
| Digital inputs Q–T | 17, 16, 15, 14 |
| AD5592 chip select | 10 |
| FET switches 1, 2 | 9, 8 |
| HV supply off | 5 |

AD5592 channels 0–3 are the DC bias DAC outputs and 4–7 the readback ADCs.

## Host commands

Send ASCII commands over USB serial (or over TWI after the serial command). Channel-indexed commands take the channel as
the first argument. Use the built-in help for the full list with descriptions. Main groups:

| Group | Commands |
|-------|----------|
| System | `GVER`, `?NAME`, `SAVE`, `RESTORE`, `FORMAT`, `BLOAD` (bootloader for firmware update), `RESET` (restart the firmware: HV supply off and generators stopped first, settings and scripts reloaded; refused from scripts), `GRSTCAUSE` (why the module last restarted: `POWER`, `RESET`, `WATCHDOG` or `OTHER`, then the raw reset status), `STWIADD`/`GTWIADD` (hex, valid 0x08–0x77, applied after `SAVE` and reset) |
| DC bias | `SDCBS`/`GDCBS`, `GDCBSV` (readback), `SDCPWR`/`GDCPWR`, `?RBTST`, `GTRIP` (why the supply was turned off: `NONE`, `READBACK,ch,volts`, `ADC`, `WATCHDOG`; cleared by turning the supply on), `CALCH`, `GCAL,ch`/`SCAL,ch,DAC m,DAC b,ADC m,ADC b` (read and set a channel's calibration; `SAVE` to keep) |
| Digital IO and FETs | `SDIO`/`GDIO`, `SSW`/`GSW`, `PSW`, `STRGSW`/`GTRGSW` |
| Pulse generator | `SPG*` / `GPG*`: `ENA`, `RET`, `ARMT`, `ARML`, `TRG`, `TRGL`, `SKIP`, `DLY`, `WDTH`, `TRGO`, `TRGF`, `OUTCH`, `PV`, `NUM`, `PER` |
| Ramp generator | `SRPENA`/`GRPENA`, `SRPTRG`, `SRPTRGL`, `SRPDCBC`, `SRPCHENA`, `SRAMP`/`GRAMP`, `SRPPER`, `SRPCYC` (and `G` forms) |
| Threads and scripts | `TLIST`, `?TENA`, `?TINT` (GAACE_Core), `SCRIPTLOAD`, `SCRIPTAPPEND`, `SCRIPTCOMMIT`, `GSCRIPTST`, `GSCRIPTVAR`, `GSCRIPTLIMITS`, `SCRIPTSAVE`, `SCRIPTRESTORE`, `SCRIPTERASE`, `GSCRIPTSAVED` |

Example: pulse generator 1, 5 µs wide, on DC bias channel 2 at 100 V:

```
SPGWDTH,1,5
SPGOUTCH,1,2
SPGPV,1,100
SPGENA,1,TRUE
```

## Device scripting

[GAACE_Script](https://github.com/GordonAnderson/GAACE_Script) adds 4 script slots. Scripts are
written in a small C-like language, compiled on the PC by `gsc.py` and downloaded over the command
interface. A script calls this module's commands with `cmd()` (integer reply) or `cmdf()` (float
reply), for example `v = cmdf("GDCBSV", 1);` or `cmd("SDCBS", 2, 50.0);`.

```sh
python3 tools/gsc.py myscript.gsc --upload <port> --slot 0   # from the GAACE_Script repo
```

Then start it and set its rate with the thread commands: `STENA,Script0,TRUE`, `STINT,Script0,100`
(interval in ms). `GSCRIPTST,0` reports its status, `TLIST` lists all threads.

- `SCRIPTSAVE,<slot>` keeps a loaded script and its interval in flash. Saved scripts are reloaded at
  boot **stopped**; start one with `STENA,Script<N>,TRUE`. `SCRIPTSAVE,<slot>,AUTORUN` makes it start
  on its own at boot instead, so only use it for scripts that are safe to run unattended.
  `SCRIPTRESTORE,<slot>` reloads a saved copy (stopped), `SCRIPTERASE,<slot>` deletes it,
  `GSCRIPTSAVED,<slot>` reports `NONE`, `BAD`, or `OK|STALE,<autorun>,<interval>,<bytes>`. A
  saved script compiled against a different syscall table (`STALE`) or a damaged file (`BAD`) is not
  loaded. `FORMAT` deletes saved scripts too.
- `CALCH`, `SCAL`, `SAVE`, `FORMAT`, `PSW`, `BLOAD`, `RESET`, `SCRIPTSAVE`, `SCRIPTRESTORE` and `SCRIPTERASE` are refused (NAK)
  when called from a script.
- Scripts can set DC bias voltages and turn the HV supply on. The readback trip still applies.
- The `Update` thread writes the DACs and runs the readback trip. It is protected from `TSTOPALL`
  and `TREM`, but `?TENA,Update,FALSE` still stops it. Leave it enabled.
- Scripts run from `loop()`, so a long script adds jitter to the ramp generator. Pulse generators
  run from interrupts and are not affected.
- Over MIPS `TWITALK`, send `SDCBEE,<brd>,FALSE` first (EEPROM emulation off) and `SDCBEE,<brd>,TRUE`
  afterwards. `gsc.py --upload` does not handle `TWITALK` itself.

### Syscalls

Faster than `cmd()`/`cmdf()` because nothing is formatted or parsed. `gsc.py --upload` reads the
table from the device (`GSYSCALLS`), so scripts need no declarations. Numbering matches the host
commands.

| Syscall | Returns | Purpose |
|---------|---------|---------|
| `now_ms()` | int | Milliseconds since reset (wraps after 24.8 days, compare differences) |
| `din(n)` | int | Digital input n, 1–4 = Q,R,S,T: 0 or 1, -1 for a bad n |
| `dout(n, state)` | int | Set digital output n, 1–4 = A,B,C,D, to 0 or 1 |
| `fet(sw, on)` | int | Turn FET switch 1 or 2 on (1) or off (0) |
| `readback(ch)` | float | Filtered voltage readback, DC bias channel 1–4 |
| `set_dcb(ch, volts)` | int | Set DC bias channel 1–4 setpoint, -250.0 to 250.0 (like `SDCBS`) |
| `get_dcb(ch)` | float | DC bias channel 1–4 setpoint |

Setters return 1 when done and 0 for a bad argument. Float readers return 0.0 for a bad channel.
Syscall arguments are untyped, so write voltages as floats: `set_dcb(1, 50.0)`. `set_dcb(1, 50)` is
refused. The table is append-only: inserting or reordering entries changes its hash, and the device
then refuses scripts compiled against the old table.

## TWI (MIPS bus) interface

The module is an I2C slave (default address 0x54). Because MIPS expects a serial EEPROM, one address emulates it:

- A first byte with MSB clear is a one-byte EEPROM address; a lone address returns 32 bytes of the settings structure, extra bytes are written.
- `0x80` followed by a 16-bit address selects an extended address.
- A first byte with MSB set and non-zero low bits is a command (see `include/DCBswitch.h`), e.g. `0x27` switches to serial command mode (ESC leaves it).

## Safety notes

- The HV supply, pulse generators and ramp generator are off at boot, even if settings were saved with them on. `RESTORE` leaves the supply as it is and stops the pulse generators and the ramp generator, including a ramp waiting for its trigger input. Only an explicit command (`SDCPWR,ON`, `SPGENA`, `SRPENA` or the MIPS equivalent) starts them.
- Readback protection (`?RBTST`, on by default): 5 s after any change, if a readback differs from its setpoint by more than `TRIPVOLTAGE` (5 V), or the readbacks cannot be read for 3 updates in a row (AD5592 fault), the supply is switched off and `GTRIP` records why (also over TWI, `GET_DCBS_TRIP` 0x47). On a bare Teensy there is no AD5592, so the supply trips with `ADC` unless readback testing is off.
- The ramp generator writes the DACs itself and never changes the DC bias setpoints; when it ends or is stopped the channels return to their setpoints and the 5 s holdoff restarts. While it runs, a ramped channel's readback is checked against the range of its setpoint and ramp points.
- While a pulse generator drives a DC bias channel the readbacks are not updated (the AD5592 bus is used from the pulse interrupts), so the readback check is paused and setpoint changes wait until the generator stops.
- A hardware watchdog restarts the processor if `loop()` stops for 2 s; the module starts with the supply off and `GTRIP`/`GRSTCAUSE` report `WATCHDOG`. `CALCH` keeps the watchdog fed while it waits for input and gives up after 5 minutes, or when the `TWITALK` session it came from ends. Nothing else runs while `CALCH` waits, including the readback check.
- `SAVE` writes each file to a temporary file with a checksum and renames it over the old one, so a power loss leaves the old or the new settings; it NAKs if the write fails. Files saved by older firmware (no checksum) are still read.
- MIPS EEPROM-emulation writes are checked against the same ranges as the commands; a write that would make any setting invalid is dropped.
- Pulse generator and ramp settings are applied immediately; keep outputs disconnected when experimenting.

## Known issues / to review

Found during the PlatformIO port review and left unchanged because they need hardware or MIPS host knowledge:

- `myfs.begin(0x1024 * 64)` in `setup()`: 0x1024 looks like a typo for 1024. Changing it alters the flash file system size, so saved settings would be lost.
- `GET_DCBS_VRB` (0x42) is defined but unused; the voltage readbacks are returned for `GET_DCBS_RBTST` (0x46). Confirm which code MIPS uses.
- Several ISR-shared fields (`dcbs.PG[].enable`, DIN callback tables) are not `volatile`.
- A pulse generator with width 0 or pulse count 0 never finishes its sequence, so it is not re-armed or disabled.
- `SET_DCBS_FETPULSE` (TWI) waits for the pulse width (up to 10 ms) inside the I2C interrupt.
- `SRAMP` does not check that time points increase, and leaves a partly updated table if an argument is bad.
- No automated tests; `test/` is empty. Command parsing could be covered with the GAACE_Core test setup.

## License

Not yet specified.

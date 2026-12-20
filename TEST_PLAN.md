# DCBswitch bare Teensy 4.0 test plan

Hardware test plan for branch `refactor-and-fixes` (the commit that adds script persistence, or later). Written so Claude
Code on a test machine can run it step by step over USB serial, with a person only needed to plug in
the board and fit two jumper wires.

## Scope

The branch changes:

1. Refactor of `src/DCBswitch.cpp` plus bug fixes (pulse generator disable, zero-delay trigger
   release, width setting, ramp trigger, FET follow input check, `CALCH` divide by zero).
2. Serial-over-TWI race fix.
3. GAACE_Script device scripting, thread commands, script syscalls.
4. `Restore()` no longer turns on the HV supply, pulse generators or ramp generator.
5. Saving device scripts to flash (`SCRIPTSAVE`, `SCRIPTRESTORE`, `SCRIPTERASE`, `GSCRIPTSAVED`),
   restored stopped at boot unless saved with `AUTORUN`.

A bare Teensy 4.0 has no AD5592 converter, HV supply or MIPS bus. This plan therefore tests command
handling, flash save/restore, digital IO, slow-speed pulse and ramp logic, and scripting.
**Not covered** (needs the DCBswitch board or MIPS): anything over TWI (race fix, EEPROM emulation,
`TWITALK`, `SET_DCBS_SWFOL` input check), microsecond pulse timing, real voltages, readbacks and
calibration results. Two script persistence cases cannot be produced on-device either: a damaged
file (`BAD`) and a script saved by firmware with a different syscall table (`STALE`).

## Safety

- Use a **bare Teensy 4.0 only**, not one fitted to a DCBswitch board. If the Teensy is on a
  DCBswitch or connected to MIPS, stop and ask the user.
- Never connect two output pins together. Only the two jumpers below are needed.
- All pins are 3.3 V logic; nothing here drives anything external.

## Setup

1. Clone and build. PlatformIO must be installed (`pio --version`).

   ```sh
   git clone https://github.com/GordonAnderson/DCBswitch.git
   cd DCBswitch
   git checkout refactor-and-fixes      # if this branch no longer exists, it was merged: use main
   pio run
   ```

2. Clone GAACE_Script next to it for the script compiler, and install pyserial:

   ```sh
   git clone https://github.com/GordonAnderson/GAACE_Script.git ../GAACE_Script
   python3 -m pip install pyserial
   ```

3. Ask the user to fit two jumper wires on the Teensy, then confirm before continuing:

   | Jumper | From (output) | To (input) |
   |--------|---------------|------------|
   | J1 | pin 22 (output **B**) | pin 17 (input **Q**) |
   | J2 | pin 21 (output **C**) | pin 16 (input **R**) |

4. Connect the Teensy by USB and flash it: `pio run -t upload`. Find its port with
   `pio device list` (macOS `/dev/cu.usbmodem*`, Linux `/dev/ttyACM*`).

## Talking to the board

- Send ASCII lines: `COMMAND,arg1,arg2\n`. `;` also ends a command.
- Success: ACK byte `0x06`, optionally followed by a value, then `\r\n`. A set command returns only
  `0x06\r\n`, a get returns e.g. `0x06` `12.50\r\n`.
- Failure: NAK `0x15` then `?\r\n`.
- `RESET` reboots the Teensy. USB disconnects; wait about 3 s and reopen the port.
- Only one program can hold the port. Close your serial connection before running `gsc.py --upload`
  and reopen it afterwards.
- `DIN,<pin>` (debug command) reads any pin as `HIGH`/`LOW`, including outputs. Pin 5 is the HV
  supply off line (HIGH = supply off), pin 9 is FET switch 1 (LOW = on), pin 8 is FET switch 2
  (HIGH = on).
- `DEBUG` prints `Generating` while the ramp generator is running, otherwise `not`.

A minimal helper, kept outside the repo:

```python
import serial, time
PORT = "/dev/cu.usbmodemXXXX"          # set this
ser = serial.Serial(PORT, 115200, timeout=1)

def send(cmd, wait=0.3):
    """Send one command, return (ok, text) where ok is True on ACK, False on NAK."""
    ser.reset_input_buffer()
    ser.write((cmd + "\n").encode())
    time.sleep(wait)
    raw = ser.read(ser.in_waiting or 1).decode(errors="replace")
    ok = raw.startswith("\x06")
    if not ok and not raw.startswith("\x15"):
        raise RuntimeError(f"{cmd}: unexpected reply {raw!r}")
    return ok, raw.lstrip("\x06\x15").strip()

def reopen():
    global ser
    ser.close(); time.sleep(3)
    ser = serial.Serial(PORT, 115200, timeout=1)
```

## Recording results

Record every test ID as PASS, FAIL or NOTE (observed, no fixed expectation) in `TEST_RESULTS.md`
in the repo root, with the actual replies for any FAIL or NOTE. On a FAIL, keep going with the
other tests unless the board stops responding. Do not change firmware code to make a test pass:
report it. Ask the user before committing or pushing `TEST_RESULTS.md`, and only to
`refactor-and-fixes`. Do not merge to `main`; the user does that after reviewing the results.

## T0 Baseline

Start from default settings.

| ID | Steps | Expected |
|----|-------|----------|
| T0.1 | `FORMAT`, then `RESET`, reopen | ACK for `FORMAT` |
| T0.2 | `GVER` | `DCBswitch, version 1.3 Dec 19, 2026` |
| T0.3 | `GDCPWR`; `DIN,5` | `OFF`; `HIGH` |
| T0.4 | `GPGENA,1`; `GPGENA,2`; `GRPENA`; `DEBUG` | `FALSE`; `FALSE`; `FALSE`; `not` |

## T1 Commands and argument checks

| ID | Steps | Expected |
|----|-------|----------|
| T1.1 | `SDCBS,1,12.5` then `GDCBS,1` | ACK; `12.50` |
| T1.2 | `SDCBS,5,0`; `SDCBS,1,300`; `GDCBS,0` | NAK each |
| T1.3 | `SPGWDTH,2,250` then `GPGWDTH,2` | ACK; `250` |
| T1.4 | `SPGTRGO,1,E`; `SPGARML,1,UP`; `SPGENA,3,TRUE` | NAK each |
| T1.5 | `SPGARML,1,FALLING` then `GPGARML,1` | ACK; `FALLING` |
| T1.6 | `SPGTRG,2,R`; `GPGTRG,2`; `SPGTRG,2,0`; `GPGTRG,2` | ACK; `R`; ACK; `0` |
| T1.7 | `SRPTRG,Q`; `GRPTRG`; `SRPTRGL,CHANGE`; `GRPTRGL`; `SRPTRG,0` | ACK; `Q`; ACK; `CHANGE`; ACK |
| T1.8 | `SRAMP,1,0,0,500,10,1000,0` then `GRAMP,1` | ACK; `0.00,0.00,500.00,10.00,1000.00,0.00` |
| T1.9 | `STWIADD,7`; `STWIADD,78`; `STWIADD,52`; `GTWIADD` | NAK; NAK; ACK; `52` |
| T1.10 | `HELP,SRPTRG` | Help text without a channel argument (`0\|Q\|R\|S\|T`) |
| T1.11 | `SDCBS,1,0` | ACK (cleanup) |

## T2 Restore leaves outputs off

Disable readback testing first, otherwise the supply trips during these steps (no AD5592 means
readbacks never match a non-zero setpoint).

| ID | Steps | Expected |
|----|-------|----------|
| T2.1 | `SRBTST,FALSE`; `SDCBS,2,42`; `SPGWDTH,1,12345`; `SPGTRGF,1,0` | ACK each |
| T2.2 | `SDCPWR,ON`; `GDCPWR`; `DIN,5` | ACK; `ON`; `LOW` |
| T2.3 | `SPGENA,1,TRUE`; `GPGENA,1` | ACK; `TRUE` (no trigger arrives, so nothing pulses) |
| T2.4 | `SRAMP,1,0,0,9000,0`; `SRPDCBC,1,3`; `SRPCHENA,1,TRUE`; `SRPCYC,1000`; `SRPPER,10000`; `SRPENA,TRUE`; `DEBUG` | ACK each; `Generating` |
| T2.5 | `SAVE` while the above is active | ACK |
| T2.6 | `RESET`, reopen | Board responds to `GVER` |
| T2.7 | `GDCPWR`; `DIN,5` | `OFF`; `HIGH` (supply not restored) |
| T2.8 | `GPGENA,1`; `DEBUG`; `GRPENA` | `FALSE`; `not`; `FALSE` (generators not restored) |
| T2.9 | `GDCBS,2`; `GPGWDTH,1`; `GRBTST`; `GRPPER` | `42.00`; `12345`; `FALSE`; `10000.00` (other settings restored) |
| T2.10 | `SDCPWR,ON`; `RESTORE`; `GDCPWR` | ACK; ACK; `ON` (`RESTORE` leaves the supply state alone) |
| T2.11 | `SPGENA,1,TRUE`; `RESTORE`; `GPGENA,1` | ACK; ACK; `FALSE` (`RESTORE` stops pulse generators) |
| T2.11a | T5 common setup, then `SPGWDTH,1,5000000` and `SPGTRGO,1,D` (the saved settings use output A). `SPGENA,1,TRUE`, trigger (`SDIO,B,0`, `SDIO,B,1`), at 1 s `GDIO,D` = 1, then `RESTORE`; at +0.3 s `GDIO,D`, `GDIO,A`, `GPGENA,1`, `GPGTRGO,1` | `0`, `0` (stopped mid-pulse, the output it was driving is back to idle even though the restored settings name a different one); `FALSE`; `A`. Then `SDIO,B,0` |
| T2.11b | `SRAMP,1,0,0,9000,0`; `SRPPER,10000`; `SRPCYC,1000`; `SRPTRG,0`; `SRPENA,TRUE`; `DEBUG`; `RESTORE`; `DEBUG`; `GRPENA` | ...; `Generating`; ACK; `not`; `FALSE` (`RESTORE` stops a running ramp) |
| T2.11c | `SRPTRG,Q`; `SRPTRGL,RISING`; `SRPENA,TRUE`; `RESTORE`; trigger on Q (`SDIO,B,0`, `SDIO,B,1`); `DEBUG` within 1 s; `SDIO,B,0` | ...; ACK; `not` (the ramp's trigger input was released) |
| T2.12 | `SDCPWR,OFF`; `SPGENA,1,FALSE`; `FORMAT`; `RESET`, reopen | Back to defaults |

## T3 Readback trip (observational)

Without an AD5592 the readbacks cannot be read. The firmware rejects bad conversions, so readbacks
stay at 0, and with readback testing on it trips the supply with an ADC fault once the 5 s holdoff
ends. The READBACK trip itself needs a real module (T16).

| ID | Steps | Expected |
|----|-------|----------|
| T3.1 | `GDCBSV,1` to `GDCBSV,4`; `GRBTST` | NOTE the values (expected `0.00`); `TRUE` |
| T3.2 | All setpoints 0 (defaults). `SDCPWR,ON`, wait 7 s, `GDCPWR`; `GTRIP` | `OFF`; `ADC` (readbacks cannot be read, see T15.3) |
| T3.3 | `SRBTST,FALSE`; `SDCPWR,ON`, wait 7 s, `GDCPWR` | `ON` (no check with testing off) |
| T3.4 | `SDCPWR,OFF`; `SRBTST,TRUE` | Cleanup |

## T4 Digital IO and FET switches

| ID | Steps | Expected |
|----|-------|----------|
| T4.1 | `SDIO,B,1`; `GDIO,B`; `GDIO,Q` | ACK; `1`; `1` (J1 works) |
| T4.2 | `SDIO,B,0`; `GDIO,Q` | ACK; `0` |
| T4.3 | `SDIO,C,1`; `GDIO,R`; `SDIO,C,0`; `GDIO,R` | ACK; `1`; ACK; `0` (J2 works) |
| T4.4 | `SDIO,E,1`; `GDIO,X` | NAK; NAK |
| T4.5 | `SSW,1,1`; `GSW,1`; `DIN,9` | ACK; `1`; `LOW` (switch 1 is active low) |
| T4.6 | `SSW,1,0`; `GSW,1`; `SSW,2,1`; `GSW,2`; `DIN,8`; `SSW,2,0` | ACK; `0`; ACK; `1`; `HIGH`; ACK |
| T4.7 | `PSW,1,5000`; `GSW,1` | ACK; `0` (restored after the pulse) |
| T4.8 | `STRGSW,1,Q`; `GTRGSW,1`; `SDIO,B,1`; `GSW,1`; `SDIO,B,0`; `GSW,1` | ACK; `Q`; ACK; `1`; ACK; `0` (switch follows Q) |
| T4.9 | `STRGSW,1,0`; `SDIO,B,1`; `GSW,1`; `SDIO,B,0` | ACK; ACK; `0` (no longer follows) |
| T4.10 | `STRGSW,1,U`; `STRGSW,3,Q` | NAK; NAK |

## T5 Pulse generator logic (slow speed)

Pulse widths and periods are set in seconds so the output can be seen by polling `GDIO,A`. Output
A is the pulse output, triggers come from output B through J1 into input Q, and the arm input from
output C through J2 into input R. "Trigger" means `SDIO,B,0` then `SDIO,B,1` (rising edge on Q).

Common setup (run before each test unless the test says otherwise):

```
SPGENA,1,FALSE
SDIO,B,0
SDIO,C,0
SPGARMT,1,0
SPGTRG,1,Q
SPGTRGL,1,RISING
SPGSKIP,1,0
SPGDLY,1,0
SPGWDTH,1,2000000
SPGTRGO,1,A
SPGTRGF,1,0
SPGOUTCH,1,0
SPGNUM,1,1
SPGPER,1,100
SPGRET,1,FALSE
```

| ID | Steps | Expected |
|----|-------|----------|
| T5.1 Basic pulse | Setup. `SPGENA,1,TRUE`, `GDIO,A` = 0. Trigger. Poll `GDIO,A` at 0.5 s and 3 s, then `GPGENA,1` | `1` at 0.5 s, `0` at 3 s; `FALSE` (not re-triggerable) |
| T5.2 Delay | Setup, `SPGDLY,1,1500000`. Enable, trigger. Poll at 0.5 s, 2.5 s, 4.5 s | `0`, `1`, `0` |
| T5.3 Disable while waiting (fix) | Setup. Enable. `SPGENA,1,FALSE`. Trigger. Poll `GDIO,A` every 0.5 s for 3 s | Always `0`. Old firmware pulsed here |
| T5.4 Disable mid-pulse (fix) | Setup, `SPGWDTH,1,5000000`. Enable, trigger. At 1 s `GDIO,A` = 1, then `SPGENA,1,FALSE`, poll at +0.3 s | `0` (outputs returned to idle) |
| T5.5 Zero-delay trigger released (fix) | Setup, `SPGWDTH,1,1000000`, `SPGNUM,1,3`, `SPGPER,1,4000000`. Enable, trigger at t=0. At t≈1.5 s trigger again. Poll `GDIO,A` at t≈1.8 s, 4.5 s, 6 s, 8.5 s, then at 10 s `GPGENA,1` | `0` at 1.8 s (second trigger ignored; old firmware pulsed), `1` at 4.5 s, `0` at 6 s, `1` at 8.5 s; `FALSE` |
| T5.6 Width setting kept (fix) | Setup, `SPGWDTH,1,1`. Enable, trigger, wait 0.5 s. `GPGWDTH,1` | `1` (old firmware changed it to 3) |
| T5.7 Skip count | Setup, `SPGSKIP,1,2`. Enable. Trigger, poll A at 0.3 s; repeat twice more | `0`, `0`, then `1` on the third trigger |
| T5.8 Arm input | Setup, `SPGARMT,1,R`, `SPGARML,1,RISING`. Enable. Trigger, poll A at 0.3 s. Then `SDIO,C,1` (arm), trigger, poll A at 0.3 s | `0` before arming, `1` after |
| T5.9 Re-trigger | Setup, `SPGRET,1,TRUE`, `SPGWDTH,1,1000000`. Enable. Trigger, wait 2 s, `GPGENA,1`. Trigger again, poll A at 0.3 s | `TRUE`; `1` (re-armed) |
| T5.10 FET output | Setup, `SPGTRGO,1,0`, `SPGTRGF,1,1`. Enable, trigger, poll `GSW,1` at 0.5 s and 3 s | `1` then `0` |
| T5.11 Generator 2 | Repeat T5.1 with generator 2 (`...,2,...` in every command) and `SPGTRGO,2,D`, polling `GDIO,D` | Same as T5.1 |
| T5.12 Cleanup | `SPGENA,1,FALSE`; `SPGENA,2,FALSE`; `SDIO,B,0`; `SDIO,C,0` | ACK each |

## T6 Ramp generator

Ramps write the DAC (absent here) and update the setpoint, so `GDCBS` shows the ramp. Keep the
supply off.

| ID | Steps | Expected |
|----|-------|----------|
| T6.1 Setup | `SDCBS,1,0`; `SRAMP,1,0,0,1000,100,3000,100,4000,0`; `SRPDCBC,1,1`; `SRPCHENA,1,TRUE`; `SRPCHENA,2,FALSE`; `SRPPER,5000`; `SRPCYC,1`; `SRPTRG,0` | ACK each |
| T6.2 Run | `SRPENA,TRUE`, then `GDCBS,1` every 250 ms for 6 s | Rises from about 0 to 100 over the first second, holds about 100 until 3 s, falls to about 0 at 4 s. NOTE the samples. `DEBUG` = `not` after 5 s |
| T6.3 Trigger input | `SDCBS,1,0`; `SRPTRG,Q`; `SRPTRGL,RISING`; `SRPENA,TRUE`; `DEBUG`; trigger on Q; `DEBUG` within 1 s | ACK...; `not`; `Generating` |
| T6.4 Changed trigger (fix) | Wait for the ramp to end. `SRPTRG,Q`; `SRPENA,TRUE`; `SRPTRG,R`; `SRPENA,TRUE`. Trigger on Q (B), `DEBUG` within 1 s. Then `SDIO,C,0`, `SDIO,C,1` (R), `DEBUG` within 1 s | `not` after Q (old firmware also started on Q); `Generating` after R |
| T6.5 Disable | `SRPENA,FALSE`; `DEBUG` | ACK; `not` |
| T6.6 Cleanup | `SRPTRG,0`; `SDCBS,1,0`; `SDIO,B,0`; `SDIO,C,0` | ACK each |

## T7 Calibration guard

`CALCH` is interactive: it prints `Enter measured voltage: ` twice and reads a line each time. The
values are meaningless without the board; this only checks the new guard. Do not `SAVE` afterwards.

| ID | Steps | Expected |
|----|-------|----------|
| T7.1 | `CALCH,1`, answer `10` and `10` | `Measured voltages are too close, calibration not changed` |
| T7.2 | `CALCH,1`, answer `1` and `126` | Prints DAC and ADC `m`/`b` values (ADC values may be odd without a converter) |
| T7.3 | `RESET`, reopen | Discards the calibration from T7.2 |

## T8 Device scripting

Compile and upload scripts with `python3 ../GAACE_Script/tools/gsc.py <file> --upload <PORT>
--slot <n>` (close your serial connection first). Script files go in a scratch folder, not the
repo. Thread commands: `STENA,Script0,TRUE` starts slot 0, `STINT,Script0,<ms>` sets its interval.

| ID | Steps | Expected |
|----|-------|----------|
| T8.1 | `GSYSCALLS` | First line `7,6118C7C4` (hash case may differ), then `now_ms`, `din`, `dout`, `fet`, `readback`, `set_dcb`, `get_dcb` with argc `0,1,2,2,1,2,1` and `readback`/`get_dcb` as float |
| T8.2 | `GSCRIPTLIMITS` | `4,1024,32,16,32` |
| T8.3 | `TLIST`; `GTPROT` | Lists `Update` and `Script0`..`Script3`; `GTPROT` includes `Update` |
| T8.4 | `GSCRIPTST,0` | `FALSE,...` (nothing loaded) |

Script `io.gsc`, mirrors input Q onto output C (so input R follows too):

```
s = din(1);
dout(3, s);
```

| ID | Steps | Expected |
|----|-------|----------|
| T8.5 | Upload `io.gsc` to slot 0. `STINT,Script0,100`; `STENA,Script0,TRUE`; `GSCRIPTST,0` | Upload succeeds; ACK; ACK; `TRUE,1` (1 = halted normally) |
| T8.6 | `SDIO,B,1`, wait 0.5 s, `GDIO,C`; `SDIO,B,0`, wait 0.5 s, `GDIO,C` | `1`; `0` |
| T8.7 | `STENA,Script0,FALSE`; `SDIO,B,1`, wait 0.5 s, `GDIO,C`; `SDIO,B,0` | ACK; `0` (stopped script no longer mirrors) |

Script `dcb.gsc`, checks the DC bias syscalls, the int-argument check, `cmd()`/`cmdf()` and `fet`:

```
set_dcb(3, 12.5);
if (set_dcb(4, 50) == 0) { set_dcb(2, 7.0); }
cmd("SDCBS", 1, 33.0);
v = cmdf("GDCBS", 1);
if (v > 32.0) { dout(4, 1); }
if (get_dcb(3) > 12.0) { fet(2, 1); }
t = now_ms();
```

| ID | Steps | Expected |
|----|-------|----------|
| T8.8 | Upload `dcb.gsc` to slot 1. `STINT,Script1,500`; `STENA,Script1,TRUE`; wait 1 s; `STENA,Script1,FALSE` | ACK each |
| T8.9 | `GDCBS,3`; `GDCBS,4`; `GDCBS,2`; `GDCBS,1` | `12.50`; `0.00` (int voltage refused); `7.00`; `33.00` |
| T8.10 | `GDIO,D`; `GSW,2` | `1`; `1` |
| T8.11 | Find `t`'s variable number with `gsc.py dcb.gsc --disasm` (the `STORE` after the `now_ms` call). `GSCRIPTVAR,1,<n>`, restart the slot for 1 s, read it again | First value of the pair is milliseconds since reset; the second reading is larger |
| T8.12 | Cleanup: `SDIO,D,0`; `SSW,2,0`; `SDCBS,1,0`; `SDCBS,2,0`; `SDCBS,3,0` | ACK each |

Script `blocked.gsc`, checks that unsafe commands are refused from scripts:

```
a = cmd("SAVE");
b = cmd("CALCH", 1);
c = cmd("PSW", 1, 100);
d = cmd("FORMAT");
if (a == 0) { if (b == 0) { if (c == 0) { if (d == 0) { set_dcb(1, 3.0); } } } }
```

| ID | Steps | Expected |
|----|-------|----------|
| T8.13 | Upload to slot 2. `STENA,Script2,TRUE`; wait 1 s; `STENA,Script2,FALSE` | ACK each |
| T8.14 | `GVER` | Normal reply (the board did not hang in `CALCH`) |
| T8.15 | `GDCBS,1` | `3.00` (all four were NAKed) |
| T8.16 | From USB: `SAVE` | ACK (still allowed outside scripts) |

Load and stability:

| ID | Steps | Expected |
|----|-------|----------|
| T8.17 | Re-enable slot 0 (`io.gsc`) at `STINT,Script0,10`. Send `GVER` 200 times in a row | All 200 replies correct, none mixed up |
| T8.18 | `TSTOPALL`; `GTENA,Update`; `TSTARTALL` | ACK with a count; `TRUE` (Update is protected); ACK with a count. Each count is the number of threads whose state changed (NOTE them; in this sequence they were `2` and `4`). Note `TSTARTALL` also starts every loaded script slot; T8.19 clears them |
| T8.19 | `RESET`, reopen; `GSCRIPTST,0` | `FALSE,...` (scripts are RAM only) |

## T9 Pulse generators and ramp together

The firmware originally needed five `IntervalTimer`s (two per pulse generator plus a ramp timer)
but the Teensy 4.0 has four, so one of them silently failed to start. The ramp generator now runs
without a timer. This checks that both pulse generators and the ramp all work at the same time.

| ID | Steps | Expected |
|----|-------|----------|
| T9.1 | Ramp: T6.1 settings with `SRPPER,2000`, `SRPCYC,3`, `SRPTRG,0`. `SRPENA,TRUE`; `DEBUG` at 1 s, 5 s and 7 s | `Generating`, `Generating`, `not` (3 cycles of 2 s, then stops) |
| T9.2 | Configure both pulse generators with the T5 common setup (and the same commands for generator 2), then `SPGNUM,n,5`, `SPGPER,n,1000000`, `SPGWDTH,n,300000` for n = 1 and 2, `SPGTRGO,1,A`, `SPGTRGO,2,D`. Ramp: `SRPCYC,1000`, `SRPENA,TRUE`. Enable both generators and trigger | Prepared |
| T9.3 | Poll `GDIO,A`, `GDIO,D` and `DEBUG` every 0.1 s for 6 s | A and D each go high five times (about 0.3 s high, 1 s apart); `DEBUG` stays `Generating` |
| T9.4 | Cleanup: `SRPENA,FALSE`; `SPGENA,1,FALSE`; `SPGENA,2,FALSE`; `FORMAT`; `RESET` | Defaults restored |

## T10 Saving scripts

Uses `io.gsc` from T8 (mirrors input Q onto output C). Start from a clean board.

| ID | Steps | Expected |
|----|-------|----------|
| T10.1 | `FORMAT`; `RESET`, reopen; `GSCRIPTSAVED,0` | ACK; `NONE` |
| T10.2 | `SCRIPTSAVE,0` (nothing loaded); `SCRIPTSAVE,4`; `SCRIPTSAVE,0,FOO` | NAK each |
| T10.3 | Upload `io.gsc` to slot 0. `STINT,Script0,250`; `SCRIPTSAVE,0`; `GSCRIPTSAVED,0` | ACK; ACK; `OK,FALSE,250,<bytes>` |
| T10.4 | `RESET`, reopen. `GSCRIPTST,0`; `GTENA,Script0`; `GTINT,Script0` | `TRUE,0`; `FALSE` (restored stopped); `250` |
| T10.5 | `SDIO,B,1`, wait 0.5 s, `GDIO,C`; `SDIO,B,0` | `0` (not running) |
| T10.6 | `STENA,Script0,TRUE`; `SDIO,B,1`, wait 0.5 s, `GDIO,C`; `SDIO,B,0`, wait 0.5 s, `GDIO,C` | ACK; `1`; `0` (the restored script works) |
| T10.7 | `SCRIPTSAVE,0,AUTORUN`; `GSCRIPTSAVED,0` | ACK; `OK,TRUE,250,<bytes>` |
| T10.8 | `RESET`, reopen. `GTENA,Script0`; `SDIO,B,1`, wait 0.5 s, `GDIO,C`; `SDIO,B,0` | `TRUE` (autorun); `1` |
| T10.9 | `SCRIPTRESTORE,0`; `GTENA,Script0` | ACK; `FALSE` (`SCRIPTRESTORE` always leaves it stopped) |
| T10.10 | Upload `persist.gsc` (below) to slot 2. `STENA,Script2,TRUE`; wait 1 s; `STENA,Script2,FALSE`; `GDCBS,1`; `GSCRIPTSAVED,0` | ACK; ACK; `4.00` (all three NAKed); still `OK,TRUE,250,<bytes>` |
| T10.11 | `SCRIPTERASE,0`; `GSCRIPTSAVED,0`; `GSCRIPTST,0` | ACK; `NONE`; `TRUE,...` (RAM copy kept) |
| T10.12 | `SCRIPTRESTORE,0`; `RESET`, reopen; `GSCRIPTST,0` | NAK (nothing saved); `FALSE,...` |
| T10.13 | Upload `io.gsc` to slot 1, `SCRIPTSAVE,1`; `FORMAT`; `GSCRIPTSAVED,1` | ACK; ACK; `NONE` (`FORMAT` deletes saved scripts) |
| T10.14 | Cleanup: `SDCBS,1,0`; `RESET` | Defaults, no saved scripts |

Script `persist.gsc`, checks that the persistence commands are refused from scripts:

```
a = cmd("SCRIPTSAVE", 0);
b = cmd("SCRIPTERASE", 0);
c = cmd("SCRIPTRESTORE", 0);
if (a == 0) { if (b == 0) { if (c == 0) { set_dcb(1, 4.0); } } }
```

## T11 Control panel (manual, needs the MIPS host app)

Claude cannot drive the MIPS host app. Give these steps to the user and record what they report.
Use the bare Teensy with the jumpers from Setup.

| ID | Steps | Expected |
|----|-------|----------|
| T11.1 | `FORMAT`, `RESET`. In the MIPS app connect to the Teensy over USB, Tools > Load configuration... > `panel/DCBswitch.cfg` | Panel loads with five tabs and no error. Setpoint fields fill with the module's values; nothing changes on the module (`GPGTRG,1` still `Q`, `GDCPWR` still `OFF`) |
| T11.2 | Press Supply ON, then Supply OFF | HV light turns red and the message says `HV supply ON`, then green and `HV supply off` |
| T11.3 | Type 25 in CH1 and press Return | `GDCBS,1` = `25.00` |
| T11.4 | Supply ON, Start on Generator 1, Start on the ramp, then Save method. Press All off. Load method | After All off: supply off, generators and ramp stopped. After Load method: CH1 is 25 again, but the supply, generators and ramp stay off |
| T11.5 | Digital IO tab: check Output B | Input Q shows 1 (jumper J1) |
| T11.6 | Ramp tab: the tables were filled from the module when the panel loaded (T11.4 left defaults). In the Ramp 1 table enter rows 0,0 / 1000,100 / 3000,100 / 4000,0 (time, voltage), set Period 5000 and press Return, press Send to module, then Plot ramp. Check `GRAMP,1` in MIPS comms. Then enter 500 as the time in row 3 and press Send to module | Status starts with `Ramp 1 sent (4 points)`; `GRAMP,1` = `0.00,0.00,1000.00,100.00,3000.00,100.00,4000.00,0.00`; the plot shows a trapezoid rising to 100 V at 1 s and back to 0 at 4 s. After the bad edit the status says `Ramp 1 row 3: times must increase` and `GRAMP,1` is unchanged |
| T11.6a | Clear the Ramp 1 table, press Read from module | The table shows the four points again |
| T11.7 | Right-click the panel > This control panel help | Help text opens |
| T11.8 | Selectors are combo boxes. In MIPS comms send `SPGTRG,1,R`, `SPGTRGL,1,FALLING`, `SPGTRGO,1,C`, `SRPTRG,S`, then reload `panel/DCBswitch.cfg`. Check the module, then the boxes. Pick Trig in = T on Generator 1, then pick `-` | After the reload the module still has `R`, `FALLING`, `C`, `S` (`GPGTRG,1`, `GPGTRGL,1`, `GPGTRGO,1`, `GRPTRG`), and the boxes show them. Picking T: `GPGTRG,1` = `T`. Picking `-`: `GPGTRG,1` still `T` |

## T12 MIPS system panel (manual, optional, needs a MIPS controller)

Run only if the user has a MIPS controller with the DCBswitch on its TWI bus (MIPS detects it at
power up). Claude cannot drive the MIPS host app: give these steps to the user and record what they
report. Mark T12 SKIPPED if there is no MIPS controller.

| ID | Steps | Expected |
|----|-------|----------|
| T12.1 | In the MIPS app connect to the MIPS system, Tools > Load configuration... > `panel/DCBswitch_MIPS.cfg` | Panel loads with three tabs and no error. Setpoints and readbacks fill in; the supply stays off |
| T12.2 | Press Supply ON, then Supply OFF | HV light turns red, then green. `GDCBSPWR,1` in MIPS comms gives `TRUE`, then `FALSE` |
| T12.3 | Type 25 in CH1 and press Return | `GDCBS,1` = `25.00`; the CH1 readback follows on a powered module |
| T12.4 | Check Switch 1 on, then uncheck it | `GDCBSSW,1` gives `1`, then `0` |
| T12.5 | Digital IO tab: check Output B (jumper J1 fitted) | Input Q shows 1 |
| T12.6 | Supply ON, Start on Generator 1, Save method, All off, Load method | After All off the supply is off and generator 1 is stopped. After Load method CH1 is 25 again and the supply and generator stay off |
| T12.7 | In MIPS comms send `SPGTRG,1,R` and `SPGTRGL,1,FALLING`, then reload `panel/DCBswitch_MIPS.cfg`. Pick Trig in = T on Generator 1, then `-` | After the reload `GPGTRG,1` = `R`, `GPGTRGL,1` = `FALLING` and the boxes show them. After T: `GPGTRG,1` = `T`; after `-` still `T` |

## T13 Bootloader (BLOAD)

Run last: it reflashes the board. `BLOAD` reboots into the Teensy bootloader, which has no serial
port; `pio run -t upload` then programs it without the button.

| ID | Steps | Expected |
|----|-------|----------|
| T13.1 | Upload a script containing `a = cmd("BLOAD");` to slot 0, `STENA,Script0,TRUE`, wait 2 s, `STENA,Script0,FALSE`; `GVER`; `GSCRIPTVAR,0,0` | ACK; normal reply (board did not reboot); first value `0` (BLOAD NAKed from a script) |
| T13.2 | `SRBTST,FALSE`; `SDCPWR,ON`; `T5 common setup` then `SPGENA,1,TRUE`; `BLOAD` | ACK each; ACK for `BLOAD`, then the serial port disappears within 1 s and a Teensy in bootloader mode appears on USB (vendor 16C0, product 0478) |
| T13.3 | `pio run -t upload` (no button press), reopen the port; `GVER`; `GDCPWR`; `GPGENA,1` | Upload succeeds; version reply; `OFF`; `FALSE` |
| T13.4 | `BLOAD,1` | NAK (no arguments allowed), board keeps running |

## T14 Restart (RESET)

`RESET` restarts the firmware without removing power, as a power cycle would. The serial port
disappears briefly and comes back under the same name; reopen it. T14.5 needs a MIPS controller.

| ID | Steps | Expected |
|----|-------|----------|
| T14.1 | Upload a script containing `a = cmd("RESET");` to slot 0, `STENA,Script0,TRUE`, wait 2 s, `STENA,Script0,FALSE`; `UPTIME`; `GSCRIPTVAR,0,0` | ACK; uptime unchanged, not near 0 (board did not restart); first value `0` (RESET NAKed from a script) |
| T14.2 | `SDCBS,1,5`; `SAVE`; `SDCBS,1,2`; `SRBTST,FALSE`; `SDCPWR,ON`; `T5 common setup` then `SPGENA,1,TRUE`; `RESET` | ACK each; ACK for `RESET`, then the port disappears and comes back within 5 s |
| T14.3 | Reopen the port; `GVER`; `UPTIME`; `GDCPWR`; `GPGENA,1`; `GDCBS,1` | Version reply; under 0.1 minutes; `OFF`; `FALSE`; `5.00` (saved settings loaded, the unsaved 2 is gone) |
| T14.4 | `RESET,1` | NAK (no arguments allowed), board keeps running |
| T14.5 | (MIPS controller, optional) `TWITALK,<board>,84`; `GVER`; `RESET`; wait 2 s; ESC; `TWITALK,<board>,84`; `UPTIME`; ESC | Version reply; ACK; MIPS prompt after ESC; uptime under 0.1 minutes |

## T15 Protection, watchdog, calibration and saving

New in this firmware. T15.10 and T15.11 need a test build, `PLATFORMIO_BUILD_FLAGS="-DTEST_BUILD"
pio run` (adds `WDTHANG` and `TFETPULSE`); flash the release build again afterwards.

| ID | Steps | Expected |
|----|-------|----------|
| T15.1 | After `pio run -t upload`: `GRSTCAUSE`; `GTRIP` | `POWER,0x1`; `NONE` |
| T15.2 | `RESET`, reopen; `GRSTCAUSE`; `GTRIP` | `RESET,0x2` (bits from earlier restarts cleared); `NONE` |
| T15.3 | `SRBTST,TRUE`; `SDCBS,1,0`; `SDCPWR,ON`; `GDCPWR`; `GTRIP`; wait 4 s, `GDCPWR`; wait 2.5 s, `GDCPWR`; `GTRIP`; `DIN,5` | ACK, ACK, ACK; `ON`; `NONE`; `ON` (holdoff); `OFF`; `ADC`; `HIGH` |
| T15.4 | `SDCPWR,ON`; `GTRIP`; `SDCPWR,OFF`; `GTRIP` | ACK; `NONE` (turning on clears it); ACK; `NONE` |
| T15.5 | `SRBTST,FALSE`; `SDCBS,1,3`; `SRAMP,1,0,0,2,10,4,-5`; `SRPDCBC,1,1`; `SRPCHENA,1,TRUE`; `SRPCHENA,2,FALSE`; `SRPTRG,0`; `SRPPER,10`; `SRPCYC,50`; `SRPENA,TRUE`; after 0.2 s `GRPENA`; `GDCBS,1`; after 1 s `GDCBS,1` | ACK each; `TRUE`; `3.00` (ramp does not change the setpoint); `3.00` |
| T15.6 | `SRPCYC,100000`; `SRPENA,TRUE`; `SDCBS,1,4`; `GDCBS,1`; `SRPENA,FALSE`; `GDCBS,1` | ACK, ACK, ACK; `4.00`; ACK; `4.00` (a setpoint changed during a ramp is kept) |
| T15.7 | `GCAL,1`; `SCAL,1,121.5,32000.25,119.75,32100.5`; `GCAL,1`; `SCAL,1,0,1,1,1`; `SCAL,5,1,1,1,1`; `SCAL,1,1,1,1`; `GCAL,5`; `SAVE`; `RESET`, reopen; `GCAL,1` | `120.0000,32668.0000,120.0000,32668.0000`; ACK; `121.5000,32000.2500,119.7500,32100.5000`; NAK (m = 0); NAK; NAK; NAK; ACK; same values. Cleanup: `SCAL,1,120,32668,120,32668`; `SAVE` |
| T15.8 | `CALCH,1`; wait 3.5 s; `0`; wait 3.5 s; `125`; `UPTIME`; `GCAL,1` | Prompts; no restart while waiting (uptime keeps counting, the watchdog is fed); `Readback could not be read, calibration not changed`; calibration unchanged |
| T15.8a | `CALCH,1`; send nothing for 5 minutes 10 s | `Calibration cancelled, not changed`; the board answers `GVER` |
| T15.9 | Flash the previous release hex, `SDCBS,2,7.5`; `SAVE`. Flash this build: `GDCBS,2`. `SDCBS,2,8`; `SAVE`; `SDCBS,2,1`; `RESET`; `GDCBS,2`. Flash the previous hex: `GDCBS,2`. Flash this build. Cleanup `SDCBS,2,0`; `SAVE` | `7.50` (reads files without a checksum); `8.00`; `8.00` (older firmware reads the new files) |
| T15.10 | Test build: `SRBTST,FALSE`; `SDCPWR,ON`; `WDTHANG` | ACK; the port disappears about 2 s later and comes back; `GRSTCAUSE` = `WATCHDOG,0x10`; `GTRIP` = `WATCHDOG`; `GDCPWR` = `OFF`; `DIN,5` = `HIGH`. `SDCPWR,ON`; `GTRIP` = `NONE` |
| T15.11 | Test build: send `TFETPULSE,<sw>,<width>` and `GVER` together and time the `GVER` reply, for each switch with widths 1 and 10000; then `PSW,<sw>,10000` the same way. `GSW,1`; `GSW,2`. `SSW,1,1`; `SSW,2,1`; `TFETPULSE,1,5000`; `TFETPULSE,2,5000`; `GSW,1`; `GSW,2`. `TFETPULSE,3,10`; `TFETPULSE,1,0`; `TFETPULSE,1,10001` | ACK first; `GVER` after about 0.3 ms for width 1 and about 10.4 ms for 10000, the same as `PSW` (the TWI pulse is made by the main loop); `0`, `0`; switches back to `1`, `1` after the pulses; NAK ×3 |

## T16 Protection on a real module (hardware)

Needs a DCBswitch module with its HV supply, a voltmeter or scope, and for T16.7-T16.9 a MIPS
controller. Start with all outputs unloaded and readback testing on (`SRBTST,TRUE`).

| ID | Steps | Expected |
|----|-------|----------|
| T16.1 | `SDCPWR,ON`, wait 7 s; `GDCPWR`; `GTRIP`; `GDCBSV,1` to `4` | `ON`; `NONE`; readbacks within 5 V of the setpoints (no ADC trip on real hardware) |
| T16.2 | `SDCBS,1,50`, wait 7 s; load channel 1 or short it to ground through a suitable resistor so its readback falls more than 5 V | Supply trips: `GDCPWR` = `OFF`, `GTRIP` = `READBACK,1,<volts>`, panel light yellow with `TRIPPED READBACK,1,...` |
| T16.3 | Ramp tab example (0-10 V ramp on channel 1, 0-5-1 V on channel 2, 25 mS, 1000 cycles), `SDCPWR,ON`, wait 7 s, Start; watch for 30 s | Supply stays `ON` (no false trip); outputs on the scope follow the ramps |
| T16.4 | After T16.3 ends (or Stop) | Channels 1 and 2 return to their DC bias setpoints, `GDCBS` unchanged; no trip in the 5 s that follow |
| T16.5 | Ramp with a channel shorted as in T16.2 | Trips `READBACK` (a ramped channel is still checked against the ramp's range) |
| T16.6 | Pulse generator driving channel 1 (`SPGOUTCH,1,1`), running; change `SDCBS,2` by 50 V | No trip while it runs (readback check paused, documented); the new channel 2 setpoint is applied when the generator stops, then the 5 s holdoff runs |
| T16.7 | MIPS: `TWITALK,<board>,84`; `CALCH,1`; ESC | MIPS prompt; reconnect with `TWITALK` and `GVER` answers (CALCH cancelled when the session ended) |
| T16.8 | MIPS: `SDCBS,1,300` (out of range) | NAK from MIPS; module setpoint unchanged |
| T16.9 | MIPS: trip as in T16.2 | MIPS `GDCBSPWR` = `OFF`. Reading the trip cause over TWI (`GET_DCBS_TRIP`, 0x47) needs a MIPS firmware update |
| T16.10 | `CALCH,1` with a voltmeter, complete both points; `GCAL,1`; `SAVE` | Calibration as before; `GCAL` values match the printed m and b. Record them for the module |
| T16.11 | MIPS: `PDCBSSW,1,5000` with a scope on FET switch 1, while a pulse generator runs | A 5 mS pulse; the pulse generator output is not disturbed. Note: `PDCBSSW` has a known MIPS firmware issue and may need a MIPS fix first |

## Finish

Write `TEST_RESULTS.md` with: date, Teensy port, firmware commit (`git rev-parse --short HEAD`),
jumpers fitted, a PASS/FAIL/NOTE line per test ID, and full replies for every FAIL and NOTE. Then
summarise failures for the user and ask before committing the results.

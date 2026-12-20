# DCBswitch bare Teensy 4.0 test results

- Date: 2026-12-19
- Board: bare Teensy 4.0, port `/dev/cu.usbmodem169373601` (macOS)
- Firmware: branch `refactor-and-fixes`, commit `c50dbf0`, built and flashed with `pio run -t upload`
- Version reply: `DCBswitch, version 1.3 Dec 19, 2026`
- Jumpers: J1 pin 22 (B) to pin 17 (Q), J2 pin 21 (C) to pin 16 (R), checked by T4.1 and T4.3
- Script compiler: `../GAACE_Script` commit `5a6a110`

**Summary:** T0 to T10 have no firmware failures. T8.18 is a NOTE because the test plan's expected
reply is wrong (see below). T11 (manual, reported by the user) all PASS after panel fixes found
during testing: the HV status message (T11.2) and the ramp plot (T11.6). At the user's request
the ramp points moved to tables and the selectors to combo boxes (T11.6, T11.6a, T11.8). T12 was
skipped (no MIPS controller).

## T0 Baseline
- T0.1 PASS
- T0.2 PASS
- T0.3 PASS
- T0.4 PASS (`DEBUG` = `not`)

## T1 Commands and argument checks
- T1.1 to T1.9 PASS
- T1.10 PASS, reply `SRPTRG,Set Ramp Generator trigger input,0|Q|R|S|T`
- T1.11 PASS

## T2 Restore leaves outputs off
- T2.1 to T2.10 PASS
- T2.11 PASS
- T2.11a PASS (`GDIO,D` = 1 at 1 s; after `RESTORE`: D `0`, A `0`, `FALSE`, `A`)
- T2.11b PASS
- T2.11c PASS
- T2.12 PASS

## T3 Readback trip
- T3.1 NOTE: `GDCBSV,1..4` = `0.00`, `0.00`, `0.00`, `0.00`; `GRBTST` = `TRUE`
- T3.2 NOTE: `GDCPWR` = `ON` after 7 s
- T3.3 PASS (`OFF`, `HIGH`)
- T3.4 PASS

## T4 Digital IO and FET switches
- T4.1 to T4.10 PASS

## T5 Pulse generator logic
- T5.1 PASS (`0`, `1` at 0.5 s, `0` at 3 s, `FALSE`)
- T5.2 PASS
- T5.3 PASS (always `0`)
- T5.4 PASS
- T5.5 PASS (`0`, `1`, `0`, `1`, `FALSE`)
- T5.6 PASS (`1`)
- T5.7 PASS (`0`, `0`, `1`)
- T5.8 PASS
- T5.9 PASS
- T5.10 PASS
- T5.11 PASS
- T5.12 PASS

## T6 Ramp generator
- T6.1 PASS
- T6.2 NOTE, matches the expected trapezoid. `GDCBS,1` samples (s, V): 0.25 27.81, 0.51 52.96,
  0.75 77.64, 1.01 100.00, 1.26 to 2.76 100.00, 3.01 97.04, 3.25 72.27, 3.51 47.04, 3.75 22.39,
  4.01 to 6.01 0.00. `DEBUG` = `not` at 6 s
- T6.3 PASS
- T6.4 PASS (`not` after Q, `Generating` after R)
- T6.5 PASS
- T6.6 PASS

## T7 Calibration guard
- T7.1 PASS: `Measured voltages are too close, calibration not changed`
- T7.2 PASS: DAC `m = 120.00`, `b = 32548.00`; ADC `m = 0.00`, `b = -1.00` (no converter)
- T7.3 PASS

## T8 Device scripting
- T8.1 PASS: `7,6118C7C4`, then `now_ms,0,int`, `din,1,int`, `dout,2,int`, `fet,2,int`,
  `readback,1,float`, `set_dcb,2,int`, `get_dcb,1,float`
- T8.2 PASS (`4,1024,32,16,32`)
- T8.3 PASS (`Script0`..`Script3`, `Update`; `GTPROT` = `Update`)
- T8.4 PASS (`FALSE,0`)
- T8.5 PASS (upload OK, 24 bytes; `TRUE,1`)
- T8.6 PASS (`1`, `0`)
- T8.7 PASS (`0`)
- T8.8 PASS (upload OK, 163 bytes)
- T8.9 PASS (`12.50`, `0.00`, `7.00`, `33.00`)
- T8.10 PASS
- T8.11 PASS: `t` is variable 1. `GSCRIPTVAR,1,1` = `34283,4.804072e-41`, then `216582,3.03496e-40`
  after restarting
- T8.12 PASS
- T8.13 PASS (upload OK, 134 bytes)
- T8.14 PASS
- T8.15 PASS (`3.00`)
- T8.16 PASS
- T8.17 PASS (200 of 200 `GVER` replies correct with `Script0` running every 10 ms)
- T8.18 NOTE: replies `TSTOPALL` = ACK `2`, `GTENA,Update` = `TRUE`, `TSTARTALL` = ACK `4`. The plan
  expects a bare ACK, but GAACE_Core (`threadCommands.cpp`, `setAll`) deliberately replies with the
  number of threads whose state changed, so this is expected. The test plan should be updated.
  Protection works: `Update` stayed enabled.
- T8.19 PASS (`FALSE,0`)

## T9 Pulse generators and ramp together
- T9.1 PASS (`Generating`, `Generating`, `not`)
- T9.2 PASS
- T9.3 PASS: A and D each rose 5 times about 1 s apart (high samples at 0.1 to 0.25 s, 1.06 to
  1.3 s, 2.1 to 2.25 s, 3.05 to 3.3 s, 4.1 to 4.2 s); `DEBUG` was `Generating` throughout. Sampled
  about every 0.13 s
- T9.4 PASS

## T10 Saving scripts
- T10.1 PASS
- T10.2 PASS
- T10.3 PASS (`OK,FALSE,250,24`)
- T10.4 PASS (`TRUE,0`, `FALSE`, `250`)
- T10.5 PASS (`0`)
- T10.6 PASS (`1`, `0`)
- T10.7 PASS (`OK,TRUE,250,24`)
- T10.8 PASS (`TRUE`, `1`)
- T10.9 PASS
- T10.10 PASS (`4.00`, `OK,TRUE,250,24`)
- T10.11 PASS (`NONE`, `TRUE,0`)
- T10.12 PASS (NAK, `FALSE,0`)
- T10.13 PASS (`NONE`)
- T10.14 PASS

## T11 Control panel (manual)
- T11.1 PASS (reported by the user)
- T11.2 FAIL (reported by the user): the HV light did not change. Cause, a panel bug rather than
  firmware: `StatusLight::ProcessCommand` in the MIPS app accepts any command that starts with its
  title, and status lights are offered commands before text messages. The light `HV` therefore
  took the Housekeeping script's `HV supply=...` command meant for the `HV supply` text message,
  turned all its lamps off, and the message never updated. Fixed by renaming the text message to
  `Supply status` in `panel/DCBswitch.cfg` and `panel/DCBswitch_MIPS.cfg`.
- T11.2 retest PASS (reported by the user, with the renamed message control)
- T11.6 FAIL (reported by the user): Plot ramp showed nothing. Cause, a panel script bug: in the
  MIPS app `PlotPoint` is ignored while the plot holds no data buffer (`plot.cpp`, PLOTPOINT), and
  the script's `Clear` empties the buffers while `CreatePlot` adds none. The second line is also
  drawn only when two buffers exist, and the axes were never ranged. Fixed in the `PlotRamp`
  script of `panel/DCBswitch.cfg`: it now sends `NewGraph,1,1` twice, then `XRange,0,<period>`
  and a `YRange` fitted to the points, before plotting.
- T11.6 retest PASS (reported by the user). The user asked for the ramp points to be entered in a
  table. The Ramp tab now has a 10-row table per ramp plus Read from module, Send to module and a
  status message; T11.6 was rewritten and T11.6a added.
- T11.6 / T11.6a (table version) PASS as far as can be checked without DCBswitch hardware
  (reported by the user)
- At the user's request, the fixed-option selectors in both panels became combo boxes (16 in
  `DCBswitch.cfg`, 14 in `DCBswitch_MIPS.cfg`). The MIPS app sends a combo box's first entry when
  the panel loads (`Ccontrol::SetList` selects item 0 and `comboBoxChanged` sends it), so each list
  starts with `-`. Both the DCBswitch firmware and the MIPS controller firmware NAK `-` for every
  selector command (checked in the source; an empty first entry would be accepted by MIPS, so it
  must stay `-`). T11.8 and T12.7 added.
- T11.8 PASS (reported by the user): combo boxes work, and reloading the panel left the module's
  selector settings unchanged
- T11.3 PASS (reported by the user)
- T11.4 PASS (reported by the user)
- T11.5 PASS (reported by the user)
- T11.7 PASS (reported by the user)

## T12 MIPS system panel (manual, optional)
- T12 SKIPPED (no MIPS controller available). The MIPS panel's HV message rename and combo
  boxes were checked against the MIPS controller source only.

## T13 Bootloader (BLOAD)
- T13.1 PASS: a script calling `cmd("BLOAD")` was refused (result 0); the board kept running
- T13.2 PASS: with the supply ON and pulse generator 1 enabled, `BLOAD` replied ACK; the USB serial
  port disappeared and the Teensy bootloader (16C0:0478) appeared
- T13.3 PASS: `pio run -t upload` programmed the board without pressing the button; afterwards
  GVER normal, GDCPWR = OFF, GPGENA,1 = FALSE
- T13.4 PASS: `BLOAD,1` was NAKed; the board kept running

## T14 Restart (RESET)
- T14.1 PASS: a script calling `cmd("RESET")` was refused (result 0); uptime kept counting (0.29 then
  0.34 minutes), so the board did not restart
- T14.2 PASS: with `SDCBS,1,5` saved, `SDCBS,1,2` unsaved, the supply ON and pulse generator 1
  enabled, `RESET` replied ACK (read 40 ms after sending); the port disappeared at once and came back
  after 0.7 s
- T14.3 PASS: GVER normal, uptime 0.04 minutes, GDCPWR = OFF, GPGENA,1 = FALSE, GDCBS,1 = 5.00
  (saved settings loaded, the unsaved 2 gone)
- T14.4 PASS: `RESET,1` was NAKed; the board kept running
- T14.5 SKIPPED (needs a MIPS controller for TWITALK)

## Protection and robustness changes (firmware 1.3, Dec 20, 2026 build), bare Teensy 4.0

### T15 Protection, watchdog, calibration and saving
- T15.1 PASS: after upload `GRSTCAUSE` = `POWER,0x1`, `GTRIP` = `NONE`
- T15.2 PASS: after `RESET` `GRSTCAUSE` = `RESET,0x2` (earlier bits cleared), `GTRIP` = `NONE`
- T15.3 PASS: with readback testing on and the supply on, still `ON` at 4 s (holdoff), `OFF` at
  6.5 s; `GTRIP` = `ADC`; `DIN,5` = `HIGH`
- T15.4 PASS: `SDCPWR,ON` clears `GTRIP` to `NONE`
- T15.5 PASS: `GDCBS,1` stays `3.00` during and after a ramp on channel 1
- T15.6 PASS: a setpoint changed during a ramp (`4.00`) is kept after `SRPENA,FALSE`
- T15.7 PASS: `GCAL,1` default `120.0000,32668.0000,120.0000,32668.0000`; `SCAL` set, read back,
  kept over `SAVE` and `RESET`; m = 0, channel 5, 3 values and `GCAL,5` NAKed; defaults restored
- T15.8 PASS: `CALCH,1` waited 3.5 s at each prompt without a watchdog restart (uptime kept
  counting); `Readback could not be read, calibration not changed`; calibration unchanged
- T15.8a PASS: `CALCH,1` with no input replied `Calibration cancelled, not changed` after 300 s;
  no restart (uptime 5.27 minutes, `GRSTCAUSE` = `POWER,0x1`), calibration unchanged
- T15.9 PASS: files saved by the previous build (no checksum) read by this build (`GDCBS,2` =
  `7.50`); this build's files reload after `RESET` (`8.00`) and are read by the previous build
  (`8.00`)
- T15.10 PASS (test build with `-DWDT_TEST`): with the supply on, `WDTHANG` replied ACK; the port
  dropped 1.9 s later and was back at 2.6 s; `GRSTCAUSE` = `WATCHDOG,0x10`, `GTRIP` = `WATCHDOG`,
  `GDCPWR` = `OFF`, `DIN,5` = `HIGH`; `SDCPWR,ON` cleared it. The release build has no `WDTHANG`
  and is byte-identical to the build tested here

- T15.11 PASS (test build with `-DTEST_BUILD`): `GVER` sent with the pulse request answered
  after 0.3 ms for width 1 and 10.4 ms for width 10000 on both switches, the same as
  `PSW,<sw>,10000` (10.4 ms), so the TWI pulse is made by the main loop; ACK came first; switches
  restored to off and to on; bad switch and widths NAKed. Release build has no `TFETPULSE`, T4
  rerun PASS
- T16 (real module and MIPS) not run: needs hardware

### Regression of T0-T14 on this build
- T0, T1, T2.1-T2.10, T2.11b-T2.12, T3.1, T7, T8, T10, T13.1, T13.4, T14: PASS. Expected
  differences only: the version date (scripts updated), `CALCH` now reports
  `Readback could not be read, calibration not changed` (T7.1/T7.2), and T3.2 now trips with `ADC`
  (T3 rewritten in the test plan)
- T2.11a, T4.1, T4.3, T4.8, T5, T6.3, T6.4, T9.3 failed in the first run because the J1/J2
  loopback jumpers were not fitted (the previous build failed T4.1, T4.3 and T4.8 the same way).
  Rerun with the jumpers fitted: all PASS (T9.3: A and D each rose 5 times about 1 s apart)
- T8 rerun in order: T8.1-T8.17 PASS (T8.6 `1`, `0`; 200 `GVER` replies during a 10 mS script all
  correct); T8.18 NOTE as before (`TSTOPALL`/`TSTARTALL` reply with the number of threads)

// DCBswitch application
//
//  This firmware runs on the Teensy 4.0 that is located on the DCBswitch MIPS module. This module
//  can be integrated into a MIPS system or operated in a standalone mode where commands are sent
//  to this processor using the USB interface.
//
//  This module has the following features:
//    - 4 DC bias output channels, +/- 250V range
//      - voltage readbacks
//      - power supply ON/OFF
//      - voltage error protection
//    - 4 Digital inputs (Q,R,S,T)
//    - 4 Digital outputs (A,B,C,D)
//    - 2 high speed FET switches
//        - Switch 1 uses DCbias channels 1 and 2
//        - Switch 2 uses DCbias channels 3 and 4
//    - 2 channel pulse generator capability
//        - Use DCbias channel switching
//        - Use FET fast switching between DCbias voltages
//    - 2 channel ramp generator
//
//  Pulse generation features:
//    - Two independent pulse generators
//    - Can be armed with an external trigger
//    - Can be started with an external trigger
//    - Supports delay from trigger to first pulse
//    - Allows skipping triggers
//    - Support multiple pulses with user defined period
//    - User defined pulse width
//    - Pulse voltage
//    - Trigger output on pulse
//    - Control FET fast switch
//    - re-triggerable
//
// To do:
//  - Add counter function
//  - Add dual command string
//    - if-then-else
//    - increment/decrement
//
// MIPS interface using one TWI address. Need to emulate the serial EEPROM that uses two TWI
// addresses. This requires MIPS updates to support extended addressing of the EEPROM
// emulation. The normal access requires first sending a one byte address then read or write data.
// Two TWI addresses are supported for addresses over 256. The emulation works as follows:
//    - If the address byte == 0x80 then the address word follows.
//    - If the MSB of the address byte is set and the remaining 7 bits are not 0
//         then a command is sent and processed accordingly
//
// Execution model:
//  - loop() polls the command processor, runs the 100 mS Update thread, steps the ramp
//    generator and services flags set by interrupt code.
//  - Pulse generators run from digital input interrupts (DIN callbacks) and IntervalTimers.
//  - TWI (I2C slave) receive/request callbacks run in interrupt context. EEPROM emulation
//    writes are queued in 'db' and applied from loop() by processDatagrams().
//
// Version history:
//  V1.0, Dec 29, 2023
//    - Initial release
//  V1.1, Feb 4, 2024
//    - Two ramp channels
//    - Define DCB channel
//    - Define ramp with a string of voltage,time points
//    - External trigger start of ramp
//    - Number of cycles
//    - Period, common for both channels
//    - Enable/disable
//    - Implementation details
//      - in a tight loop calculate the voltages and apply
//      - use interval timer for period
//      - when no change process serial
//      - start interval with command or external trigger
//      - ramp structure
//        - DC bias channel
//        - time,value array
//  V1.2, Sept 2, 2024
//    - Added MIPS bus interface
//    - Added TWI interface and commands
//    - Added EEPROM emulation and commands using one TWI address
//    - Added TWI talk support
//    - Added commands to change TWI address
//  V1.3, Dec 19, 2026
//    - Ported from the Arduino IDE to PlatformIO, refactored and commented
//    - Fixed: disabling a pulse generator now stops it and returns its outputs to idle,
//      previously an armed generator still fired on the next trigger
//    - Fixed: pulse trigger input is released when the trigger delay is 0
//    - Fixed: pulse width timing correction no longer changes the width setting
//    - Fixed: re-enabling the ramp generator left it attached to an old trigger input
//    - Fixed: TWI SET_DCBS_SWFOL accepted 'U', indexing past the input table
//    - Fixed: CALCH refuses two equal measured voltages instead of dividing by zero
//    - Fixed: serial-over-TWI bytes could be lost while a command ran through executeLine()
//    - Fixed: five IntervalTimers were needed but the Teensy 4.0 has four; the ramp
//      generator now runs without one
//    - Restore (boot and RESTORE) never turns on the HV supply and stops the pulse and
//      ramp generators, so outputs only start on an explicit command
//    - Added GAACE_Script device scripting (4 script slots) and GAACE_Core thread commands
//    - Added script syscalls: now_ms, din, dout, fet, readback, set_dcb, get_dcb
//    - Added saving scripts to flash (SCRIPTSAVE, SCRIPTRESTORE, SCRIPTERASE,
//      GSCRIPTSAVED), reloaded stopped at boot unless saved with AUTORUN
//    - CALCH, SAVE, FORMAT, PSW, BLOAD, RESET and the script save commands are refused from scripts
//    - Added BLOAD: reboots into the Teensy bootloader for firmware updates over USB without
//      pressing the program button. Turns the HV supply off and stops the generators first
//    - Added RESET: restarts the firmware after turning the HV supply off and stopping the
//      generators. Replaces the GAACE_Core debug RESET. Refused from scripts, works over TWI
//    - Ramp generator no longer changes the DC bias setpoints: it drives the DACs directly and
//      the setpoints are restored when it ends or is stopped. While it runs a ramped channel's
//      readback is checked against the ramp's voltage range, so ramps no longer trip the supply
//    - Readback check paused while a pulse generator drives a DC bias channel (the readbacks are
//      not updated then); before, changing another setpoint could trip the supply falsely
//    - Supply trips off if the readbacks cannot be read (ADC fault) with readback testing on
//    - GTRIP reports why the supply was turned off (READBACK,ch,volts / ADC / WATCHDOG), cleared
//      when the supply is turned on; also over TWI (GET_DCBS_TRIP)
//    - TWI FET pulse (SET_DCBS_FETPULSE) is made by loop(), not by busy-waiting in the TWI ISR
//    - Hardware watchdog (2 S) restarts a hung firmware with the supply off; GRSTCAUSE reports
//      why the module last restarted
//    - CALCH keeps the watchdog fed and cancels after 5 minutes without input, or when the
//      TWITALK session it came from ends
//    - SAVE writes to a temporary file and renames it, adds a checksum and NAKs on a write error;
//      files saved by older firmware are still read
//    - GCAL and SCAL read and set a channel's calibration
//    - TWI EEPROM-emulation writes are range checked like the host commands, bad writes dropped
//    - Readback holdoff is kept while readback testing is off
//
// Gordon Anderson
//

#include "Arduino.h"
#include "Hardware.h"
#include "DCBswitch.h"
#include <SPI.h>
#include <Wire.h>
#include <LittleFS.h>
#include <Thread.h>
#include <ThreadController.h>

#include <RingBuffer.h>
#include <commandProcessor.h>
#include <charAllocate.h>
#include <debug.h>
#include <Errors.h>
#include <Devices.h>
#include <SerialBuffer.h>
#include <threadCommands.h>
#include <GAACEScriptRuntime.h>
#include "DIN.h"
#include "TWIext.h"

const char *Version = "DCBswitch, version 1.3 Dec 20, 2026";

// ============================================================================================
// Settings and runtime state
// ============================================================================================

// Default settings. Overwritten at boot by Restore() if a valid "config" file exists.
// The layout of this structure is saved to flash and exposed byte-for-byte over the MIPS
// EEPROM emulation, so do not reorder or resize its fields.
DCBswitch dcbs = {
    sizeof(DCBswitch),"DCBswitch",1,    // Size, Name, Rev
    0x54,                               // TWI address
    false,true,                         // pwrEnable, rbTest
    0,0,0,0,                            // DCBV[4] setpoints
    {
                    // Pulse generator 1
      false,true,                       // enable, reTrig
      0,RISING,                         // armTrig, armLevel
      'Q',RISING,                       // trig, trigLevel
      0,5,15,                           // skip, delay, width
      'A','1',0,-100,                   // trigOut, trigFET, outputCh, pulseV
      1,100,                            // numPulse, period
                    // Pulse generator 2
      false,true,
      0,RISING,
      0,RISING,
      0,0,10,
      0,0,0,0,
      1,100
    },
    {               // Ramp generator
      0,RISING,                         // trig, trigLevel
      false,0,0,                        // generating, ctime, stime
      1000,25,                          // cycles, period (mS)
      false,1,6,{0,2,3,5,7,9},{0,0,10,10,0,0},   // ramp 1: enable, chan, numTP, tp[], val[]
      false,2,6,{0,2,3,5,7,9},{0,0,10,10,0,0},   // ramp 2
    },
    {               // DAC output channels: AD5592 channel, m, b
      CH1_CTRL,120,32668,
      CH2_CTRL,120,32668,
      CH3_CTRL,120,32668,
      CH4_CTRL,120,32668,
    },
    {               // ADC readback channels: AD5592 channel, m, b
      CH1_MON,120,32668,
      CH2_MON,120,32668,
      CH3_MON,120,32668,
      CH4_MON,120,32668,
    },
    SIGNATURE
};

// Byte view of the settings used by the TWI EEPROM emulation.
uint8_t *dataPtr = (uint8_t *)&dcbs;

// Last values written to the hardware, used by Update() to detect changes.
State state;

float DCBrb[4] = {0,0,0,0};                          // Filtered DC bias channel readbacks, volts

// Digital IO pin assignments
int   Douts[4]  = {DIOA,DIOB,DIOC,DIOD};             // A thru D digital outputs
int   Dins[4]   = {DIOQ,DIOR,DIOS,DIOT};             // Q thru T digital inputs
DIN  *din[4];                                        // Interrupt dispatchers for Q thru T

// FET switch parameters. The two switches have opposite drive polarity.
int   FETs[2]       = {SW1,SW2};
int   FETon[2]      = {LOW,HIGH};
int   FEToff[2]     = {HIGH,LOW};
char  FETfollow[2]  = {0,0};                         // Input the switch follows: 0 or 'Q'..'T'
// FET pulse requested over TWI, width in uS or 0. The TWI ISR only records the request and
// loop() makes the pulse, so the ISR does not busy-wait for the pulse width.
volatile int16_t FETpulseReq[2] = {0,0};

// TWI interface state
SerialBuffer sb;                                     // Replies queued for the TWI master
SerialBuffer db;                                     // EEPROM emulation writes, see TWIdataWrite()
bool  ReturnAvailable = false;                       // Next TWI read returns sb byte count
bool  EEPROMenable    = true;                        // TWI EEPROM emulation enabled
// Serial-over-TWI mode. The TWI ISR owns this flag and never touches the command processor's
// rb/serial pointers, because those are swapped temporarily while a command runs through
// commandProcessor::executeLine(). loop() applies the flag to the output stream, see
// syncCommandStream(). cmdRb is the command processor's real input buffer.
volatile bool twiSerialActive = false;
ringBuffer   *cmdRb = NULL;

bool  enableRG = false;                              // Ramp generator enabled (SRPENA)
static bool rampEnded = false;                       // Set when a ramp stops, Update() restarts the holdoff

// Why the HV supply was last turned off by the firmware, see GTRIP. Kept until the supply is
// turned on again. TRIP_WATCHDOG is set at boot after a watchdog restart.
enum TripCause { TRIP_NONE = 0, TRIP_READBACK = 1, TRIP_ADC = 2, TRIP_WATCHDOG = 3 };
static volatile uint8_t tripCause = TRIP_NONE;
static volatile uint8_t tripChan  = 0;               // DC bias channel 1-4, for TRIP_READBACK
static float    tripReadback      = 0;               // Readback that caused TRIP_READBACK, volts
static uint32_t resetCause        = 0;               // SRC_SRSR at boot, see GRSTCAUSE

// ============================================================================================
// Host command table
// ============================================================================================

Command dbsCmds[] =
{
  // Main application commands
  {"GVER",CMDstr,0,(void *)Version,NULL,                 "Firmware version"},
  {"?NAME",CMDstr,-1,(void *)dcbs.Name,NULL,             "Name of this device"},
  {"SAVE",CMDfunction,0,(void *)SaveSettings,NULL,       "Save system setting to flash"},
  {"RESTORE",CMDfunction,0,(void *)RestoreSettings,NULL, "Restore system setting from flash"},
  {"FORMAT",CMDfunction,0,(void *)formatFlashDrive,NULL, "Formats the flash storage, all data will be lost"},
  {"BLOAD",CMDfunction,0,(void *)bootloader,NULL,        "Jump to bootloader for firmware update over USB"},
  {"RESET",CMDfunction,0,(void *)softwareReset,NULL,     "Restart the firmware, HV supply off and generators stopped first"},
  {"GRSTCAUSE",CMDfunction,0,(void *)getResetCause,NULL, "Returns why the module last restarted"},
  {"GTRIP",CMDfunction,0,(void *)getTrip,NULL,           "Returns why the HV supply was turned off: NONE,READBACK,ADC,WATCHDOG"},
  {"STWIADD",CMDfunction,1,(void *)setTWIaddress,NULL,   "Sets the TWI address, hex"},
  {"GTWIADD",CMDfunction,0,(void *)getTWIaddress,NULL,   "Returns the TWI address, hex"},
  // DC bias voltage commands
  {"SDCBS",CMDfunction,2,(void *)setDCBvoltage,NULL,     "Set DCbias voltage, channel, voltage"},
  {"GDCBS",CMDfunction,1,(void *)getDCBvoltage,NULL,     "Get DCbias voltage setpoint, channel"},
  {"GDCBSV",CMDfunction,1,(void *)getDCBreadback,NULL,   "Get DCbias voltage readback, channel"},
  {"SDCPWR",CMDfunction,1,(void *)setDCBpwr,NULL,        "Set DC power supply, ON or OFF"},
  {"GDCPWR",CMDfunction,0,(void *)getDCBpwr,NULL,        "Return DC power supply status, ON or OFF"},
  {"SDIO",CMDfunction,2,(void *)setDOUT,NULL,            "Set digital output,A|B|C|D,0|1"},
  {"GDIO",CMDfunction,1,(void *)getDIN,NULL,             "Return digital input states,A|B|C|D|Q|R|S|T"},
  {"SSW",CMDfunction,2,(void *)setSW,NULL,               "Set FET state,switch#,0|1"},
  {"GSW",CMDfunction,1,(void *)getSW,NULL,               "Return FET state,switch#"},
  {"PSW",CMDfunction,2,(void *)pulseSW,NULL,             "Pulse FET switch,switch#,width in uS"},
  {"STRGSW",CMDfunction,2,(void *)setSwitchTrigger,NULL, "Set FET switch follow input,switch#,0|Q|R|S|T"},
  {"GTRGSW",CMDfunction,1,(void *)getSwitchTrigger,NULL, "Return FET switch follow input,switch#"},
  {"?RBTST",CMDbool,-1,(void *)&dcbs.rbTest,NULL,        "Enable read back testing if TRUE"},
  {"CALCH",CMDfunction,1,(void *)calibrate,NULL,         "Calibrate DCbias channel,channel#"},
  {"GCAL",CMDfunction,1,(void *)getCal,NULL,             "Returns channel calibration,ch: DAC m,DAC b,ADC m,ADC b"},
  {"SCAL",CMDfunction,5,(void *)setCal,NULL,             "Sets channel calibration,ch,DAC m,DAC b,ADC m,ADC b"},
  // Pulse generator command
  {"SPGENA",CMDfunction,2,(void *)setPGena,NULL,         "Set Pulse Generator enable,Ch,TRUE|FALSE"},
  {"GPGENA",CMDfunction,1,(void *)getPGena,NULL,         "Return Pulse Generator enable,Ch"},
  {"SPGRET",CMDfunction,2,(void *)setPGretrig,NULL,      "Set Pulse Generator re-trigger,Ch,TRUE|FALSE"},
  {"GPGRET",CMDfunction,1,(void *)getPGretrig,NULL,      "Return Pulse Generator re-trigger,Ch"},
  {"SPGARMT",CMDfunction,2,(void *)setPGarmT,NULL,       "Set Pulse Generator arm input,Ch,0|Q|R|S|T"},
  {"GPGARMT",CMDfunction,1,(void *)getPGarmT,NULL,       "Return Pulse Generator arm input,Ch"},
  {"SPGARML",CMDfunction,2,(void *)setPGarmL,NULL,       "Set Pulse Generator arm level,Ch,CHANGE|RISING|FALLING"},
  {"GPGARML",CMDfunction,1,(void *)getPGarmL,NULL,       "Return Pulse Generator arm level,Ch"},
  {"SPGTRG",CMDfunction,2,(void *)setPGtrig,NULL,        "Set Pulse Generator trigger input,Ch,0|Q|R|S|T"},
  {"GPGTRG",CMDfunction,1,(void *)getPGtrig,NULL,        "Return Pulse Generator trigger input,Ch"},
  {"SPGTRGL",CMDfunction,2,(void *)setPGtrigL,NULL,      "Set Pulse Generator trigger level,Ch,CHANGE|RISING|FALLING"},
  {"GPGTRGL",CMDfunction,1,(void *)getPGtrigL,NULL,      "Return Pulse Generator trigger level,Ch"},
  {"SPGSKIP",CMDfunction,2,(void *)setPGskip,NULL,       "Set Pulse Generator trigger skip count,Ch,Count"},
  {"GPGSKIP",CMDfunction,1,(void *)getPGskip,NULL,       "Return Pulse Generator trigger skip count,Ch"},
  {"SPGDLY",CMDfunction,2,(void *)setPGdly,NULL,         "Set Pulse Generator trigger delay in uS,Ch,Delay"},
  {"GPGDLY",CMDfunction,1,(void *)getPGdly,NULL,         "Return Pulse Generator trigger delay in uS,Ch"},
  {"SPGWDTH",CMDfunction,2,(void *)setPGwdth,NULL,       "Set Pulse Generator pulse width in uS,Ch,Width"},
  {"GPGWDTH",CMDfunction,1,(void *)getPGwdth,NULL,       "Return Pulse Generator pulse width in uS,Ch"},
  {"SPGTRGO",CMDfunction,2,(void *)setPGtrgOut,NULL,     "Set Pulse Generator trigger output,Ch,0|A|B|C|D"},
  {"GPGTRGO",CMDfunction,1,(void *)getPGtrgOut,NULL,     "Return Pulse Generator trigger output,Ch"},
  {"SPGTRGF",CMDfunction,2,(void *)setPGtrhFET,NULL,     "Set Pulse Generator FET switch output,Ch,0|1|2"},
  {"GPGTRGF",CMDfunction,1,(void *)getPGtrhFET,NULL,     "Return Pulse Generator FET switch output,Ch"},
  {"SPGOUTCH",CMDfunction,2,(void *)setPGoutCh,NULL,     "Set Pulse Generator DC bias output,Ch,0|1|2|3|4"},
  {"GPGOUTCH",CMDfunction,1,(void *)getPGoutCh,NULL,     "Return Pulse Generator DC bias output,Ch"},
  {"SPGPV",CMDfunction,2,(void *)setPGvoltage,NULL,      "Set Pulse Generator pulse voltage,Ch,Voltage"},
  {"GPGPV",CMDfunction,1,(void *)getPGvoltage,NULL,      "Return Pulse Generator pulse voltage,Ch"},
  {"SPGNUM",CMDfunction,2,(void *)setPGnum,NULL,         "Set Pulse Generator number of pulses,Ch,Count"},
  {"GPGNUM",CMDfunction,1,(void *)getPGnum,NULL,         "Return Pulse Generator number of pulses,Ch"},
  {"SPGPER",CMDfunction,2,(void *)setPGperiod,NULL,      "Set Pulse Generator period in uS,Ch,Value"},
  {"GPGPER",CMDfunction,1,(void *)getPGperiod,NULL,      "Return Pulse Generator period in uS,Ch"},
  // Ramp commands
  {"SRPENA",CMDfunction,1,(void *)setRPena,NULL,         "Set ramp generator enable, TRUE or FALSE"},
  {"GRPENA",CMDfunction,0,(void *)getRPena,NULL,         "Return ramp generator enable, TRUE or FALSE"},
  {"SRPTRG",CMDfunction,1,(void *)setRPtrig,NULL,        "Set Ramp Generator trigger input,0|Q|R|S|T"},
  {"GRPTRG",CMDfunction,0,(void *)getRPtrig,NULL,        "Return Ramp Generator trigger input"},
  {"SRPTRGL",CMDfunction,1,(void *)setRPtrigL,NULL,      "Set Ramp Generator trigger level,CHANGE|RISING|FALLING"},
  {"GRPTRGL",CMDfunction,0,(void *)getRPtrigL,NULL,      "Return Ramp Generator trigger level"},
  {"SRPDCBC",CMDfunction,2,(void *)setRPDCBchan,NULL,    "Set ramp channel DC bias output number,ramp ch, DCB ch"},
  {"GRPDCBC",CMDfunction,1,(void *)getRPDCBchan,NULL,    "Return ramp channel DC bias output number,ramp ch"},
  {"SRPCHENA",CMDfunction,2,(void *)setRPchENA,NULL,     "Set ramp channel enable, ramp ch, TRUE|FALSE"},
  {"GRPCHENA",CMDfunction,1,(void *)getRPchENA,NULL,     "Return ramp channel enable, ramp ch"},
  {"SRAMP",CMDfunction,-1,(void *)setRPramp,NULL,        "Set ramp channel data, ramp ch, time, value...."},
  {"GRAMP",CMDfunction,-1,(void *)getRPramp,NULL,        "Return ramp channel data, ramp ch, time, value...."},
  {"SRPPER",CMDfunction,1,(void *)setRPperiod,NULL,      "Set ramp period"},
  {"GRPPER",CMDfunction,0,(void *)getRPperiod,NULL,      "Return ramp period"},
  {"SRPCYC",CMDfunction,1,(void *)setRPcycl,NULL,        "Set ramp number of cycles"},
  {"GRPCYC",CMDfunction,0,(void *)getRPcycl,NULL,        "Return ramp number of cycles"},
  // Script persistence commands
  {"SCRIPTSAVE",CMDfunction,-1,(void *)saveScript,NULL,  "Save script slot to flash, slot[,AUTORUN]"},
  {"SCRIPTRESTORE",CMDfunction,1,(void *)restoreScript,NULL,"Reload script slot from flash (stopped), slot"},
  {"SCRIPTERASE",CMDfunction,1,(void *)eraseScript,NULL, "Delete script slot's saved copy, slot"},
  {"GSCRIPTSAVED",CMDfunction,1,(void *)getScriptSaved,NULL,"Return saved copy state, slot"},
  //
  {NULL}
};
static CommandList dbsList = {dbsCmds, NULL};

ThreadController control = ThreadController();       // Runs all cooperative threads
Thread SystemThread = Thread();                      // 100 mS Update() thread

commandProcessor cp;
debug dbg(&cp);

// Device scripting (GAACE_Script). Each script slot is a Thread named Script0..Script3 in
// 'control', so scripts are started, stopped and timed with the thread commands
// (?TENA,Script0,TRUE / ?TINT,Script0,100). Scripts reach this module's commands through
// cmd()/cmdf() (see scriptBlocked() for the commands they may not use) and through the
// syscalls in scriptSyscalls[]. SCRIPTSAVE keeps a slot in flash; saved scripts are reloaded
// at boot stopped, unless saved with AUTORUN. Must be declared after cp and control.
threadCommands tcmds(&cp, &control);
GAACEScript::ScriptRuntime scripts(&cp, &control);

LittleFS_Program myfs;
File systemData;

// True when the current command was issued by a script's cmd()/cmdf(). These run through
// commandProcessor::executeLine(), which temporarily replaces cp.rb with its own buffer.
static bool calledFromScript(void) { return (cmdRb != NULL) && (cp.rb != cmdRb); }

// Commands that must not run from a script call this first. Returns true, after sending a
// NAK, when called from a script: CALCH waits for typed input and would hang, SAVE and FORMAT
// write flash (stalling interrupts and pulse timing) and PSW blocks for up to 10 mS.
static bool scriptBlocked(void)
{
  if(!calledFromScript()) return false;
  cp.sendNAK(ERR_BADCMD);
  return true;
}

// Returns v, or lo if v is smaller. Used to clamp timer intervals.
static inline int atLeast(int v, int lo) { return v < lo ? lo : v; }

// ============================================================================================
// Digital IO and FET switch helpers
// ============================================================================================

// Returns the DIN dispatcher for a digital input letter 'Q'..'T'.
static inline DIN *dinFor(char input) { return din[input - 'Q']; }

// Reads a digital output (A..D) or input (Q..T). Returns -1 for an invalid port.
static int readDIO(char port)
{
  if((port >= 'A') && (port <= 'D')) return digitalRead(Douts[port - 'A']);
  if((port >= 'Q') && (port <= 'T')) return digitalRead(Dins[port - 'Q']);
  return -1;
}

// Turns FET switch sw (0 or 1) on or off, accounting for its drive polarity.
static inline void setFET(int sw, bool on) { digitalWrite(FETs[sw], on ? FETon[sw] : FEToff[sw]); }

// Returns true if FET switch sw (0 or 1) is on.
static inline bool isFETon(int sw) { return digitalRead(FETs[sw]) == FETon[sw]; }

// Inverts FET switch sw (0 or 1) for width uS, then restores it. Blocks for the pulse width.
static void pulseFET(int sw, int width)
{
  int level = digitalRead(FETs[sw]);
  digitalWrite(FETs[sw], !level);
  delayMicroseconds(width);
  digitalWrite(FETs[sw], level);
}

// Called from loop(). Makes the FET pulses requested over TWI (SET_DCBS_FETPULSE), the same way
// PSW does: the main loop waits for the pulse width with interrupts enabled, so the pulse
// generators, inputs and TWI keep running. The pulse starts at the next pass of loop().
static void serviceFETpulses(void)
{
  for(int i = 0; i < 2; i++)
  {
    noInterrupts();
    int width = FETpulseReq[i];
    FETpulseReq[i] = 0;
    interrupts();
    if(width > 0) pulseFET(i, width);
  }
}

// ISR body for a FET switch that follows a digital input (STRGSW command).
void switchFollowISR(int sw)
{
  if(FETfollow[sw] == 0) return;
  setFET(sw, digitalRead(Dins[FETfollow[sw] - 'Q']) != 0);
}
void  followISR1(void) {switchFollowISR(0);}
void  followISR2(void) {switchFollowISR(1);}
void  (*switchFollowISRs[2])(void) = {followISR1,followISR2};

// Makes FET switch sw (0 or 1) follow a digital input. input is 'Q'..'T', or 0 to stop following.
static void setFETfollow(int sw, char input)
{
  if(FETfollow[sw] != 0) dinFor(FETfollow[sw])->detach(switchFollowISRs[sw]);
  FETfollow[sw] = input;
  if(input != 0) dinFor(input)->attach(CHANGE, switchFollowISRs[sw]);
}

// ============================================================================================
// Ramp generator
//
// rampTrigISR() starts the first cycle (from SRPENA or the trigger input). loop() calls
// processRamps(), which interpolates each enabled ramp table, writes the DAC, and starts each
// following cycle exactly one period after the previous one until 'cycles' have run.
// No IntervalTimer is used: the Teensy 4.0 has four and the pulse generators need all of them.
// ============================================================================================

static volatile int rampCycle;                       // Cycles completed since the trigger

// Finds the ramp voltage at time t (mS) by linear interpolation between table points.
// After the last point the last value is held. Returns false before the first point.
static bool rampValueAt(const Ramp &r, float t, float *v)
{
  for(int j = r.numTP - 1; j >= 0; j--)
  {
    if(t <= r.tp[j]) continue;
    // Here with j the last time point before t
    if((j == r.numTP - 1) || (r.val[j] == r.val[j+1])) *v = r.val[j];
    else *v = ((t - r.tp[j]) / (r.tp[j+1] - r.tp[j]) * (r.val[j+1] - r.val[j])) + r.val[j];
    return true;
  }
  return false;
}

// Called from loop() to generate a voltage ramp on up to two DC bias outputs. Does not block.
// Returns true while a ramp cycle is in progress.
bool processRamps(Ramps *ramps)
{
  if(!ramps->generating) return false;
  uint32_t periodUs = (uint32_t)(ramps->period * 1000.0f);
  // The trigger ISR can restart the ramp, so read and advance the cycle state atomically
  noInterrupts();
  uint32_t elapsed = micros() - ramps->stime;
  if(elapsed >= periodUs)
  {
    // End of a cycle. Start the next one on schedule, counting any whole periods that passed
    // while loop() was busy, or stop after the last cycle.
    uint32_t done = (periodUs == 0) ? 0 : elapsed / periodUs;
    rampCycle += done;
    if((periodUs == 0) || (rampCycle >= ramps->cycles))
    {
      ramps->generating = false;
      rampEnded = true;             // Update() returns the outputs to their setpoints
      interrupts();
      return false;
    }
    ramps->stime += done * periodUs;
    elapsed      -= done * periodUs;
  }
  interrupts();
  ramps->ctime = (float)elapsed / 1000.0;
  for(int i = 0; i < 2; i++)
  {
    Ramp &r = ramps->ramp[i];
    if(!r.enable) continue;
    float v;
    if(!rampValueAt(r, ramps->ctime, &v)) continue;
    // The ramp drives the DAC directly and leaves the channel's setpoint alone, so the
    // setpoint is restored when the ramp ends and a SAVE never stores a ramp value
    int ch = r.chan - 1;
    UpdateDACvalue(devAD5592, CS, &dcbs.DCBctrl[ch], &v, &state.DCBV[ch], state.update);
  }
  return true;
}

// True while the ramp generator is driving DC bias channel ch (0-3).
static bool rampDrives(int ch)
{
  if(!dcbs.ramps.generating) return false;
  for(int i = 0; i < 2; i++)
    if(dcbs.ramps.ramp[i].enable && (dcbs.ramps.ramp[i].chan == ch + 1)) return true;
  return false;
}

// Voltage range a ramped channel can be at: its setpoint (held before a ramp's first point)
// and every point of the enabled ramps that drive it. The readback trip uses this range while
// the ramp runs, because the filtered readback cannot follow the ramp.
static void rampRange(int ch, float *lo, float *hi)
{
  *lo = *hi = dcbs.DCBV[ch];
  for(int i = 0; i < 2; i++)
  {
    const Ramp &r = dcbs.ramps.ramp[i];
    if(!r.enable || (r.chan != ch + 1)) continue;
    for(int j = 0; j < r.numTP; j++)
    {
      if(r.val[j] < *lo) *lo = r.val[j];
      if(r.val[j] > *hi) *hi = r.val[j];
    }
  }
}

void rampTrigISR(void);

// Stops the ramp generator: releases its trigger input, ends the current cycle and clears
// its enable. Used by SRPENA,FALSE and Restore().
static void rampStop(void)
{
  for(int i = 0; i < 4; i++) din[i]->detach(rampTrigISR);
  if(dcbs.ramps.generating) rampEnded = true;   // Update() returns the outputs to their setpoints
  dcbs.ramps.generating = false;
  enableRG = false;
}

// Starts ramp generation, called directly or from the trigger input. A trigger during a ramp
// restarts it from the first cycle.
void rampTrigISR(void)
{
  rampCycle = 0;
  dcbs.ramps.stime = micros();
  dcbs.ramps.generating = true;
}

// ============================================================================================
// Pulse generators
//
// Each generator is a small state machine driven by interrupts:
//   pulseGenEnable()  stop everything, precompute DAC counts, then wait for the arm input
//   pulseGenArm()     armed: wait for the trigger input (or trigger immediately if none)
//   pulseGenTrig()    count skipped triggers, then start the delay timer or pulse now
//   pulseGenPulse()   drive outputs active, start the width timer, run the period timer
//   pulseGenWidth()   drive outputs inactive. After the last pulse it disables the
//                     generator (unless re-triggerable) and asks loop() to re-arm it.
//
// Timing: interval timers are shortened by delayCorrection to account for ISR latency,
// about 2 uS, plus 5 uS AD5592 conversion time when a DC bias channel is pulsed.
// ============================================================================================

void armISR1(void)      {pulseGenArm(0);}
void triggerISR1(void)  {pulseGenTrig(0);}
void pulseISR1(void)    {pulseGenPulse(0);}
void widthISR1(void)    {pulseGenWidth(0);}
void armISR2(void)      {pulseGenArm(1);}
void triggerISR2(void)  {pulseGenTrig(1);}
void pulseISR2(void)    {pulseGenPulse(1);}
void widthISR2(void)    {pulseGenWidth(1);}
void (*armISRs[2])(void)      = {armISR1,armISR2};
void (*triggerISRs[2])(void)  = {triggerISR1,triggerISR2};
void (*pulseISRs[2])(void)    = {pulseISR1,pulseISR2};
void (*widthISRs[2])(void)    = {widthISR1,widthISR2};

// These four use all of the Teensy 4.0's IntervalTimers (PIT channels). Do not add another.
IntervalTimer pulseTimer[2];                         // Delay, then pulse period
IntervalTimer pulseWidth[2];                         // Pulse width
static int  skipCounter[2]      = {0,0};             // Triggers seen since armed
static int  pulseCounter[2]     = {0,0};             // Pulses generated since triggered
static int  DACrawLow[2]        = {0,0};             // DAC counts for the DC bias setpoint
static int  DACrawHigh[2]       = {0,0};             // DAC counts for the pulse voltage
static int  delayCorrection[2]  = {0,0};             // Timer shortening in uS, see above
static volatile bool pulseGenStart[2] = {false,false};   // Set by width ISR, serviced in loop()

// Drives the outputs selected for pulse generator ch to their active or inactive state.
static void pulseOutputs(int ch, bool active)
{
  PulseGen &pg = dcbs.PG[ch];
  if(pg.outputCh != 0) AD5592writeDAC(CS, dcbs.DCBctrl[pg.outputCh-1].Chan, active ? DACrawHigh[ch] : DACrawLow[ch]);
  if(pg.trigOut != 0)  digitalWrite(Douts[pg.trigOut - 'A'], active ? HIGH : LOW);
  if(pg.trigFET != 0)  setFET(pg.trigFET - '1', active);
}

// Stops pulse generator ch: detaches its arm and trigger callbacks and stops its timers.
static void pulseGenStop(int ch)
{
  for(int i = 0; i < 4; i++)
  {
    din[i]->detach(armISRs[ch]);
    din[i]->detach(triggerISRs[ch]);
  }
  pulseTimer[ch].end();
  pulseWidth[ch].end();
}

// Width timer ISR, ends the current pulse.
void pulseGenWidth(int ch)
{
  pulseOutputs(ch, false);
  pulseWidth[ch].end();
  if(pulseCounter[ch] >= dcbs.PG[ch].numPulse)
  {
    // Sequence complete
    if(!dcbs.PG[ch].reTrig) dcbs.PG[ch].enable = false;
    pulseGenStart[ch] = true;
  }
}

// Starts one pulse. Called from the trigger/delay path for the first pulse and from the period
// timer for the rest. Schedules the width ISR to end the pulse. A width of 0 outputs no pulse.
void pulseGenPulse(int ch)
{
  PulseGen &pg = dcbs.PG[ch];

  if(pulseCounter[ch] >= pg.numPulse)
  {
    pulseTimer[ch].end();
    return;
  }
  if(pg.width > 0)
  {
    pulseOutputs(ch, true);
    pulseWidth[ch].begin(widthISRs[ch], atLeast(pg.width - delayCorrection[ch], 1));
  }
  // On the first pulse, switch the pulse timer from the trigger delay to the pulse period
  if(pulseCounter[ch] == 0)
  {
    if(pg.numPulse <= 1) pulseTimer[ch].end();
    else pulseTimer[ch].begin(pulseISRs[ch], atLeast(pg.period - delayCorrection[ch], 1));
  }
  pulseCounter[ch]++;
}

// Trigger input ISR (or direct call when no trigger input is set). Ignores the first
// 'skip' triggers, then starts the pulse sequence after the programmed delay. The trigger
// input is released until the generator is re-armed.
void pulseGenTrig(int ch)
{
  PulseGen &pg = dcbs.PG[ch];

  if(skipCounter[ch]++ < pg.skip) return;
  int delay = atLeast(pg.delay - delayCorrection[ch], 0);
  if(delay == 0) pulseGenPulse(ch);
  else pulseTimer[ch].begin(pulseISRs[ch], delay);
  if(pg.trig != 0) dinFor(pg.trig)->detach(triggerISRs[ch]);
}

// Arm input ISR (or direct call when no arm input is set). Releases the arm input and
// waits for the trigger input, or triggers immediately if no trigger input is set.
void pulseGenArm(int ch)
{
  PulseGen &pg = dcbs.PG[ch];

  for(int i = 0; i < 4; i++) din[i]->detach(armISRs[ch]);
  if(pg.trig == 0)
  {
    skipCounter[ch] = pg.skip;     // No trigger input, so nothing to skip
    pulseGenTrig(ch);
    return;
  }
  skipCounter[ch] = 0;
  dinFor(pg.trig)->attach(pg.trigLevel, triggerISRs[ch]);
}

// (Re)starts pulse generator ch with the current settings. Called from loop() when the
// generator is enabled and when a sequence completes. Stops timers, releases inputs, clears
// counters and precomputes the DAC counts so the ISRs only write raw values. If the generator
// is enabled it then waits for the arm input, or arms immediately if no arm input is set.
// Settings should not be changed while the generator is running.
void pulseGenEnable(int ch)
{
  PulseGen &pg = dcbs.PG[ch];

  delayCorrection[ch] = 2;
  pulseGenStop(ch);
  skipCounter[ch] = 0;
  pulseCounter[ch] = 0;
  if(pg.outputCh != 0)
  {
    delayCorrection[ch] = 7;       // DAC update adds about 5 uS
    DACrawHigh[ch] = Value2Counts(pg.pulseV, &dcbs.DCBctrl[pg.outputCh-1]);
    DACrawLow[ch]  = Value2Counts(dcbs.DCBV[pg.outputCh-1], &dcbs.DCBctrl[pg.outputCh-1]);
  }
  if(!pg.enable) return;
  if(pg.armTrig == 0)
  {
    pulseGenArm(ch);
    return;
  }
  dinFor(pg.armTrig)->attach(pg.armLevel, armISRs[ch]);
}

// Stops pulse generator ch and returns its outputs to the inactive state, in case it was
// stopped in the middle of a pulse. Called from loop() when a generator is disabled, and from
// Restore(). The DC bias output is set to its current setpoint, and every DAC is rewritten by
// the next Update() in case the output channel was changed while the generator ran.
static void pulseGenDisable(int ch)
{
  PulseGen &pg = dcbs.PG[ch];

  pulseGenStop(ch);
  if(pg.outputCh != 0) DACrawLow[ch] = Value2Counts(dcbs.DCBV[pg.outputCh-1], &dcbs.DCBctrl[pg.outputCh-1]);
  pulseOutputs(ch, false);
  state.update = true;
}

// True when pulse generator ch is enabled and drives a DC bias channel directly.
static inline bool pulseGenOwnsDAC(int ch) { return dcbs.PG[ch].enable && (dcbs.PG[ch].outputCh != 0); }

// ============================================================================================
// DC bias update and readback protection
// ============================================================================================

// Debug command hook, reports whether the ramp generator is running.
void Debug(void)
{
  if(dcbs.ramps.generating) cp.println("Generating");
  else cp.println("not");
}

// Readback protection gate. Returns true when the DC bias readbacks should be
// compared to their setpoints. Calling with setHoldoff > 0 restarts the settling
// holdoff (counted in Update() calls) and returns false. Also returns false when
// testing is disabled or the supply is off.
bool checkEnabled(int setHoldoff = 0)
{
  static int holdoff = HOLDOFF;

  // Record a holdoff even while testing is off, so turning testing on after a change
  // still waits for the outputs to settle
  if(setHoldoff > 0)
  {
    holdoff = setHoldoff;
    return false;
  }
  if(!dcbs.rbTest) return false;
  if(holdoff > 0)
  {
    holdoff--;
    return false;
  }
  return dcbs.pwrEnable;
}

// Turns the HV supply off at once and records why, see GTRIP. ch is the DC bias channel 0-3
// for TRIP_READBACK.
static void tripSupply(uint8_t cause, int ch = 0)
{
  dcbs.pwrEnable  = false;
  state.pwrEnable = false;
  digitalWrite(PWROFF, HIGH);
  tripCause    = cause;
  tripChan     = (cause == TRIP_READBACK) ? ch + 1 : 0;
  tripReadback = (cause == TRIP_READBACK) ? DCBrb[ch] : 0;
}

// Periodic (100mS) thread. Writes changed DC bias setpoints to the DACs, filters the ADC
// readbacks, drives the power supply enable and trips the supply off if any readback differs
// from its setpoint by more than TRIPVOLTAGE, or if the readbacks cannot be read.
// While the ramp generator drives a channel its setpoint is not written (the ramp writes the
// DAC) and its readback is checked against the ramp's voltage range instead. When the ramp
// ends the setpoint is written again and the holdoff restarts.
// DAC/ADC access and the readback check are skipped while a pulse generator is driving a DC
// bias channel, because the AD5592 SPI bus is then used from interrupt code: the readbacks
// are not updated, so they cannot be checked. Setpoint changes are applied when it stops.
void Update()
{
  static int adcFailures = 0;
  bool pgOwnsDAC = pulseGenOwnsDAC(0) || pulseGenOwnsDAC(1);
  bool adcOK     = true;

  if(rampEnded)
  {
    rampEnded = false;
    checkEnabled(HOLDOFF);
  }
  if(!pgOwnsDAC)
  {
    for(int i = 0; i < 4; i++)
    {
      if(rampDrives(i)) continue;
      if(dcbs.DCBV[i] != state.DCBV[i]) checkEnabled(HOLDOFF);
      UpdateDACvalue(devAD5592, CS, &dcbs.DCBctrl[i], &dcbs.DCBV[i], &state.DCBV[i], state.update);
    }
    for(int i = 0; i < 4; i++)
      if(!UpdateADCvalue(devAD5592, CS, &dcbs.DCBmon[i], &DCBrb[i], FILTER)) adcOK = false;
  }
  if((state.pwrEnable != dcbs.pwrEnable) || state.update)
  {
    // Turning the supply on clears the record of the last trip
    if(dcbs.pwrEnable && !state.pwrEnable) { tripCause = TRIP_NONE; tripChan = 0; }
    digitalWrite(PWROFF, dcbs.pwrEnable ? LOW : HIGH);
    state.pwrEnable = dcbs.pwrEnable;
    checkEnabled(HOLDOFF);
  }
  state.update = false;
  // Look for readback errors and turn off supply if there is an error
  if(!checkEnabled() || pgOwnsDAC)
  {
    adcFailures = 0;
    return;
  }
  if(!adcOK)
  {
    // Readbacks that cannot be read cannot be checked: trip if it persists
    if(++adcFailures >= ADCFAILLIMIT) tripSupply(TRIP_ADC);
    return;
  }
  adcFailures = 0;
  for(int i = 0; i < 4; i++)
  {
    float lo = dcbs.DCBV[i], hi = dcbs.DCBV[i];
    if(rampDrives(i)) rampRange(i, &lo, &hi);
    if((DCBrb[i] < lo - TRIPVOLTAGE) || (DCBrb[i] > hi + TRIPVOLTAGE))
    {
      tripSupply(TRIP_READBACK, i);
      return;
    }
  }
}

// Init the AD5592 (Analog and digital IO chip). Channels 0-3 are DAC outputs,
// 4-7 are ADC inputs. addr is the chip select pin.
void AD5592init(int8_t addr)
{
  pinMode(addr, OUTPUT);
  digitalWrite(addr, HIGH);
  AD5592write(addr, 3, 0x0100);     // General purpose configuration
  AD5592write(addr, 11, 0x0200);    // Set internal reference
  AD5592write(addr, 7, 0x0000);     // Set LDAC mode
  AD5592write(addr, 8, 0x0000);     // Set DO outputs channels
  AD5592write(addr, 5, 0x000F);     // Set DAC outputs channels
  AD5592write(addr, 4, 0x00F0);     // Set ADC input channels
  AD5592write(addr, 6, 0x0000);     // Turn off all pulldowns
  // Init DAC channels to mid range
  for(int i = 0; i < 4; i++) AD5592writeDAC(addr, i, 32768);
}

// ============================================================================================
// TWI (MIPS bus) interface. These functions run in interrupt context.
// ============================================================================================

// Processes a TWI (MIPS bus) command byte and its arguments. When the serial
// stream over TWI is active, bytes are instead forwarded to the command processor
// until ESC is received. Replies are queued in 'sb' and returned by requestEvent().
void receiveEventProcessor(int cmd)
{
  int8_t  b,c;
  int16_t w;

  if(twiSerialActive)
  {
    // Forward bytes to the command input buffer, ESC leaves serial mode
    while(true)
    {
      if(cmd == ESC) twiSerialActive = false;
      else cmdRb->put(cmd);
      if(Wire.available() <= 0) break;
      cmd = Wire.read();
    }
    return;
  }
  switch(cmd & 0x7F)
  {
    case TWI_DCBS_SERIAL:
      // Enter serial mode, loop() switches the command output to sb
      sb.clear();
      twiSerialActive = true;
      break;
    case GET_DCBS_AVALIBLE:
      // Return the number of bytes available on the next read from TWI
      ReturnAvailable = true;
      break;
    case TWI_DCBS_EEPROM:
      // Set the EEPROM enable flag, true by default
      if(!ReadByte(&b)) break;
      EEPROMenable = b;
      break;
    case GET_DCBS_RBTST:
      // Note: returns the four voltage readbacks, see GET_DCBS_VRB in DCBswitch.h
      SendBuffer((uint8_t *)&DCBrb[0], sizeof(float)*4);
      break;
    case SET_DCBS_SDOUT:
      if(!ReadByte(&b)) break;      // Read the port, A thru D
      if(!ReadByte(&c)) break;      // Read the state 0, or 1
      b = b - 'A';
      if((b >= 0) && (b <= 3) && ((c == 0) || (c == 1))) digitalWrite(Douts[b], c);
      break;
    case GET_DCBS_SDIN:
      if(!ReadByte(&b)) break;      // Read the port, A|B|C|D|Q|R|S|T
      if((c = readDIO(b)) >= 0) SendByte(c);
      break;
    case SET_DCBS_PWR:
      if(!ReadByte(&b)) break;
      dcbs.pwrEnable = (b != 0);
      break;
    case GET_DCBS_TRIP:
      SendByte(tripCause);
      SendByte(tripChan);
      break;
    case GET_DCBS_PWR:
      SendByte(dcbs.pwrEnable);
      break;
    case SET_DCBS_FETSW:
      if(!ReadByte(&b)) break;      // Read the FET switch number, 1|2
      if(!ReadByte(&c)) break;      // Read the state 0|1
      if(((b != 1) && (b != 2)) || ((c != 0) && (c != 1))) break;
      setFET(b-1, c == 1);
      break;
    case GET_DCBS_FETSW:
      if(!ReadByte(&b)) break;      // Read the FET switch number, 1|2
      if((b != 1) && (b != 2)) break;
      SendByte(isFETon(b-1) ? 1 : 0);
      break;
    case SET_DCBS_FETPULSE:
      if(!ReadByte(&b)) break;      // Read the FET switch number, 1|2
      if(!Read16bitInt(&w)) break;  // Read width 1 to 10000 uS
      if(((b != 1) && (b != 2)) || (w < 1) || (w > 10000)) break;
      FETpulseReq[b-1] = w;         // loop() makes the pulse, see serviceFETpulses()
      break;
    case SET_DCBS_SWFOL:
      if(!ReadByte(&b)) break;      // Read the FET switch number, 1|2
      if(!ReadByte(&c)) break;      // Read input to follow, '0'|'Q'|'R'|'S'|'T'
      if((b != 1) && (b != 2)) break;
      if(c == '0') setFETfollow(b-1, 0);
      else if((c >= 'Q') && (c <= 'T')) setFETfollow(b-1, c);
      break;
    case GET_DCBS_SWFOL:
      if(!ReadByte(&b)) break;      // Read the FET switch number, 1|2
      if((b != 1) && (b != 2)) break;
      SendByte(FETfollow[b-1]);     // 0 or 'Q'..'T'
      break;
    case SET_DCBS_RBTST:
      if(!ReadByte(&b)) break;
      dcbs.rbTest = (b != 0);
      break;
    default:
      break;
  }
}

// EEPROM emulation read. Queues 32 bytes of the settings structure starting at
// address in 'sb' for the next master read.
void TWIdataRead(int address)
{
  if(dataPtr == NULL) return;
  // Reject reads that would run past the end of the data structure
  if((address < 0) || (address + 32 > (int)sizeof(DCBswitch))) return;
  for(int i = 0; i < 32; i++) sb.write(dataPtr[address + i]);
}

// EEPROM emulation write. The write is queued in 'db' and applied later from loop() by
// processDatagrams(). Record format: address (2 bytes, LSB first), byte count, the data
// bytes, then a status byte that is true if all bytes were received.
void TWIdataWrite(int address, int num)
{
  bool status = true;

  db.write(address & 0xFF);
  db.write((address >> 8) & 0xFF);
  db.write(num);
  for(int i = 0; i < num; i++)
  {
    if(Wire.available()) db.write(Wire.read());
    else
    {
      db.write(0);
      status = false;
    }
  }
  db.write(status);
}

// TWI receive callback, registered in setup(). With EEPROM emulation enabled the first byte
// selects an EEPROM address (MSB clear), an extended address (0x80 + 16 bit address) or a
// command (MSB set). With it disabled every byte is a command.
void receiveEvent(int howMany)
{
  uint16_t twiAddress;

  if(howMany == 0) return;
  uint8_t twiByte = Wire.read();
  if(!EEPROMenable)
  {
    receiveEventProcessor(twiByte);
    return;
  }
  if((twiByte & 0x80) == 0)
  {
    // The byte is the address for the next read or write. If more data follows it is
    // written at the address, otherwise 32 bytes are queued for reading.
    twiAddress = twiByte;
    if(Wire.available() <= 0) TWIdataRead(twiAddress);
    else TWIdataWrite(twiAddress, Wire.available());
    return;
  }
  if(twiByte == 0x80)
  {
    // Extended address: a 16 bit address follows, LSB first
    if(Wire.available() < 2)
    {
      // Error, flush the interface and exit
      while(Wire.available()) Wire.read();
      return;
    }
    twiAddress  = Wire.read();
    twiAddress |= Wire.read() << 8;
    if(Wire.available() > 0) TWIdataWrite(twiAddress, Wire.available());
    else TWIdataRead(twiAddress);
    return;
  }
  receiveEventProcessor(twiByte & 0x7F);
}

// TWI request callback: the master is reading. Sends the 16 bit byte count if it was
// requested, otherwise up to 32 queued bytes (always 32 in serial-over-TWI mode).
void requestEvent(void)
{
  int num = sb.available();
  if(ReturnAvailable)
  {
    ReturnAvailable = false;
    Wire.write(num & 0x0FF);
    Wire.write((num >> 8) & 0x0FF);
    return;
  }
  if(num > 32) num = 32;
  if(twiSerialActive) num = 32;
  for(int i = 0; i < num; i++) Wire.write(sb.read());
}

// Range checks for the settings, the same ranges the host commands accept. Used for the TWI
// EEPROM-emulation writes, which put raw bytes into the settings.
static bool isBool(const bool &b)    { uint8_t v; memcpy(&v, &b, 1); return v <= 1; }
static bool isLevel(int l)           { return (l == RISING) || (l == FALLING) || (l == CHANGE); }
static bool isInput(char c)          { return (c == 0) || ((c >= 'Q') && (c <= 'T')); }
static bool inRangeF(float v, float lo, float hi) { return isfinite(v) && (v >= lo) && (v <= hi); }
static bool inRangeI(int v, int lo, int hi)       { return (v >= lo) && (v <= hi); }
static bool validCal(float m, float b) { return isfinite(m) && isfinite(b) && (m != 0); }

static bool validSettings(const DCBswitch &d)
{
  if(d.Signature != SIGNATURE) return false;
  if(!inRangeI(d.TWIadd, 0x08, 0x77)) return false;
  if(!isBool(d.pwrEnable) || !isBool(d.rbTest)) return false;
  for(int i = 0; i < 4; i++)
  {
    if(!inRangeF(d.DCBV[i], -250, 250)) return false;
    if(!inRangeI(d.DCBctrl[i].Chan, 0, 7) || !validCal(d.DCBctrl[i].m, d.DCBctrl[i].b)) return false;
    if(!inRangeI(d.DCBmon[i].Chan, 0, 7)  || !validCal(d.DCBmon[i].m, d.DCBmon[i].b)) return false;
  }
  for(int i = 0; i < 2; i++)
  {
    const PulseGen &p = d.PG[i];
    if(!isBool(p.enable) || !isBool(p.reTrig)) return false;
    if(!isInput(p.armTrig) || !isInput(p.trig)) return false;
    if(!isLevel(p.armLevel) || !isLevel(p.trigLevel)) return false;
    if(!inRangeI(p.skip, 0, 10000) || !inRangeI(p.delay, 0, 10000000)) return false;
    if(!inRangeI(p.width, 0, 10000000) || !inRangeI(p.period, 0, 10000000)) return false;
    if(!inRangeI(p.numPulse, 0, 1000000) || !inRangeI(p.outputCh, 0, 4)) return false;
    if((p.trigOut != 0) && ((p.trigOut < 'A') || (p.trigOut > 'D'))) return false;
    if((p.trigFET != 0) && (p.trigFET != '1') && (p.trigFET != '2')) return false;
    if(!inRangeF(p.pulseV, -250, 250)) return false;
  }
  const Ramps &r = d.ramps;
  if(!isInput(r.trig) || !isLevel(r.trigLevel)) return false;
  if(!inRangeI(r.cycles, 1, 1000000) || !inRangeF(r.period, 0, 10000)) return false;
  for(int i = 0; i < 2; i++)
  {
    const Ramp &rp = r.ramp[i];
    if(!isBool(rp.enable) || !inRangeI(rp.chan, 1, 4) || !inRangeI(rp.numTP, 0, MAXRAMPPOINTS)) return false;
    for(int j = 0; j < rp.numTP; j++)
      if(!inRangeF(rp.tp[j], 0, 10000) || !inRangeF(rp.val[j], -250, 250)) return false;
  }
  return true;
}

// Called from loop(). Applies one queued TWI EEPROM-emulation write (see
// TWIdataWrite) to the settings structure, outside of interrupt context.
// The write is tried on a copy first and dropped if any setting would be out of range.
// The ramp generator's run state (generating, ctime, stime) is never written over TWI.
void processDatagrams(void)
{
  int     address, num;
  uint8_t buf[32];
  static DCBswitch trial;
  const int runFirst = offsetof(DCBswitch, ramps) + offsetof(Ramps, generating);
  const int runLast  = offsetof(DCBswitch, ramps) + offsetof(Ramps, stime) + sizeof(uint32_t);

  if(!db.available()) return;
  address  =  db.read();
  address |= (db.read() << 8) & 0xFF00;
  num      =  db.read();
  if(num > 32)
  {
    db.clear();
    return;
  }
  for(int i = 0; i < num; i++) buf[i] = db.read();
  // Only write if the transfer was clean and stays inside the data structure
  if(!db.read() || (address + num > (int)sizeof(DCBswitch))) return;
  trial = dcbs;
  uint8_t *t = (uint8_t *)&trial;
  for(int i = 0; i < num; i++)
    if((address + i < runFirst) || (address + i >= runLast)) t[address + i] = buf[i];
  if(!validSettings(trial)) return;
  for(int i = 0; i < num; i++)
    if((address + i < runFirst) || (address + i >= runLast)) dataPtr[address + i] = buf[i];
}

// ============================================================================================
// Script syscalls
//
// Direct functions for scripts, faster than cmd()/cmdf() because nothing is formatted or
// parsed. gsc.py reads this table from the device (GSYSCALLS) so scripts need no declarations.
// A syscall's id is its index: only ever append to scriptSyscalls[], inserting or reordering
// changes the table hash and the device then refuses scripts compiled against the old table.
//
// Numbering matches the host commands: DC bias channel 1-4, FET switch 1-2, digital input
// 1-4 = Q,R,S,T and digital output 1-4 = A,B,C,D. Bad arguments are ignored and return 0
// (din returns -1). Arguments are untyped: a float argument must be written as a float in
// the script (50.0, not 50).
// ============================================================================================

static inline int32_t floatBits(float f) { int32_t b; memcpy(&b, &f, sizeof(b)); return b; }
static inline float   bitsFloat(int32_t b) { float f; memcpy(&f, &b, sizeof(f)); return f; }

// Reads a float argument. Rejects values that are not finite or are tiny but not zero, which
// is what an int looks like when read as a float (set_dcb(1, 50) instead of set_dcb(1, 50.0)).
static bool floatArg(int32_t bits, float *v)
{
  float f = bitsFloat(bits);
  if(!isfinite(f)) return false;
  if((f != 0) && (fabsf(f) < 1e-30f)) return false;
  *v = f;
  return true;
}

static inline bool inRange(int32_t v, int32_t lo, int32_t hi) { return (v >= lo) && (v <= hi); }

// now_ms(): milliseconds since reset. Wraps after 24.8 days, so compare differences.
static int32_t sys_now_ms(int32_t *args, uint8_t argc)
{
  (void)args; (void)argc;
  return (int32_t)millis();
}

// din(n): digital input n (1-4 = Q,R,S,T) state 0|1, or -1 for a bad n.
static int32_t sys_din(int32_t *args, uint8_t argc)
{
  (void)argc;
  if(!inRange(args[0], 1, 4)) return -1;
  return digitalRead(Dins[args[0] - 1]);
}

// dout(n, state): sets digital output n (1-4 = A,B,C,D) to 0|1. Returns 1 if done.
static int32_t sys_dout(int32_t *args, uint8_t argc)
{
  (void)argc;
  if(!inRange(args[0], 1, 4) || !inRange(args[1], 0, 1)) return 0;
  digitalWrite(Douts[args[0] - 1], args[1]);
  return 1;
}

// fet(sw, on): turns FET switch sw (1-2) on (1) or off (0). Returns 1 if done.
static int32_t sys_fet(int32_t *args, uint8_t argc)
{
  (void)argc;
  if(!inRange(args[0], 1, 2) || !inRange(args[1], 0, 1)) return 0;
  setFET(args[0] - 1, args[1] == 1);
  return 1;
}

// readback(ch): filtered voltage readback of DC bias channel ch (1-4), float. 0.0 for a bad ch.
static int32_t sys_readback(int32_t *args, uint8_t argc)
{
  (void)argc;
  if(!inRange(args[0], 1, 4)) return floatBits(0.0f);
  return floatBits(DCBrb[args[0] - 1]);
}

// set_dcb(ch, volts): sets the DC bias channel ch (1-4) setpoint, -250.0 to 250.0, like SDCBS.
// The Update thread writes it to the DAC within 100 mS. Returns 1 if done.
static int32_t sys_set_dcb(int32_t *args, uint8_t argc)
{
  float v;
  (void)argc;
  if(!inRange(args[0], 1, 4) || !floatArg(args[1], &v)) return 0;
  if((v < -250.0f) || (v > 250.0f)) return 0;
  dcbs.DCBV[args[0] - 1] = v;
  return 1;
}

// get_dcb(ch): DC bias channel ch (1-4) setpoint, float. 0.0 for a bad ch.
static int32_t sys_get_dcb(int32_t *args, uint8_t argc)
{
  (void)argc;
  if(!inRange(args[0], 1, 4)) return floatBits(0.0f);
  return floatBits(dcbs.DCBV[args[0] - 1]);
}

// Append only, see above.
static const GAACEScript::SyscallDesc scriptSyscalls[] = {
  // name        function      argc  returns float
  {"now_ms",     sys_now_ms,   0,    false},   // id 0
  {"din",        sys_din,      1,    false},   // id 1
  {"dout",       sys_dout,     2,    false},   // id 2
  {"fet",        sys_fet,      2,    false},   // id 3
  {"readback",   sys_readback, 1,    true },   // id 4
  {"set_dcb",    sys_set_dcb,  2,    false},   // id 5
  {"get_dcb",    sys_get_dcb,  1,    true },   // id 6
};

// ============================================================================================
// Script persistence
//
// SCRIPTSAVE writes a loaded slot to the flash file "script<N>". At boot every saved slot is
// reloaded stopped (start it with STENA,Script<N>,TRUE) unless it was saved with AUTORUN.
// A file is refused, and the slot left empty, if it is damaged or was compiled against a
// different syscall table. FORMAT deletes saved scripts with the rest of the flash.
//
// File layout, little-endian:
//   [0]       version, SCRIPT_FILE_VERSION
//   [1]       flags, bit 0 = autorun
//   [2..5]    thread interval in mS
//   [6..9]    syscall table hash the script was compiled against, 0 = unchecked
//   [10..11]  payload length
//   [12..15]  FNV-1a hash of the payload, detects a damaged file
//   [16..]    payload: [codeLen:u16][code][pool], the SCRIPTLOAD format
// ============================================================================================

#define SCRIPT_FILE_VERSION   1
#define SCRIPT_FLAG_AUTORUN   0x01
#define SCRIPT_HEADER_LEN     16
#define SCRIPT_MIN_INTERVAL   5UL             // Interval bounds applied on restore, mS
#define SCRIPT_MAX_INTERVAL   3600000UL

enum ScriptFileStatus { SCRIPT_FILE_OK, SCRIPT_FILE_NONE, SCRIPT_FILE_BAD, SCRIPT_FILE_STALE };

typedef struct
{
  uint8_t   flags;
  uint32_t  interval;
  uint32_t  hash;
  uint16_t  len;                              // Payload length
} ScriptFileInfo;

// File buffer, header plus the largest payload. Used from loop() only.
static uint8_t scriptFileBuf[SCRIPT_HEADER_LEN + GAACEScript::SCRIPT_MAX_CODE_LEN];

static void scriptPath(int slot, char *buf, size_t size) { snprintf(buf, size, "script%d", slot); }

static uint32_t fnv1a(const uint8_t *p, size_t n)
{
  uint32_t h = 2166136261u;
  while(n--) { h ^= *p++; h *= 16777619u; }
  return h;
}

static void     putU16(uint8_t *b, uint16_t v) { b[0] = v; b[1] = v >> 8; }
static void     putU32(uint8_t *b, uint32_t v) { for(int i = 0; i < 4; i++) b[i] = v >> (8 * i); }
static uint16_t getU16(const uint8_t *b) { return b[0] | (b[1] << 8); }
static uint32_t getU32(const uint8_t *b) { return b[0] | (b[1] << 8) | (b[2] << 16) | ((uint32_t)b[3] << 24); }

// Writes a loaded slot to flash. Returns false if the slot is not loaded or the write failed.
static bool saveScriptSlot(int slot, bool autorun)
{
  GAACEScript::ScriptSlot &s = scripts.slots[slot];
  if(!s.loaded) return false;
  // Rebuild the payload from the VM's own code and pool pointers
  uint16_t codeLen = s.vm.codeLen;
  uint16_t poolLen = s.vm.poolLen;
  uint16_t len = 2 + codeLen + poolLen;
  if(len > GAACEScript::SCRIPT_MAX_CODE_LEN) return false;
  uint8_t *payload = scriptFileBuf + SCRIPT_HEADER_LEN;
  putU16(payload, codeLen);
  memcpy(payload + 2, s.vm.code, codeLen);
  if(poolLen > 0) memcpy(payload + 2 + codeLen, s.vm.pool, poolLen);
  scriptFileBuf[0] = SCRIPT_FILE_VERSION;
  scriptFileBuf[1] = autorun ? SCRIPT_FLAG_AUTORUN : 0;
  putU32(scriptFileBuf + 2, s.getInterval());
  putU32(scriptFileBuf + 6, s.syscallHash);
  putU16(scriptFileBuf + 10, len);
  putU32(scriptFileBuf + 12, fnv1a(payload, len));

  char path[20];
  scriptPath(slot, path, sizeof(path));
  myfs.remove(path);
  File f = myfs.open(path, FILE_WRITE);
  if(!f) return false;
  size_t n = f.write(scriptFileBuf, SCRIPT_HEADER_LEN + len);
  f.close();
  if(n != (size_t)(SCRIPT_HEADER_LEN + len))
  {
    myfs.remove(path);              // Never leave a partial file behind
    return false;
  }
  return true;
}

// Reads and checks a slot's saved file. On SCRIPT_FILE_OK or SCRIPT_FILE_STALE, info is filled
// and the payload is in scriptFileBuf + SCRIPT_HEADER_LEN.
static ScriptFileStatus readScriptFile(int slot, ScriptFileInfo *info)
{
  char path[20];
  scriptPath(slot, path, sizeof(path));
  File f = myfs.open(path, FILE_READ);
  if(!f) return SCRIPT_FILE_NONE;
  uint8_t *h = scriptFileBuf;
  uint8_t *payload = scriptFileBuf + SCRIPT_HEADER_LEN;
  bool ok = (f.read(h, SCRIPT_HEADER_LEN) == SCRIPT_HEADER_LEN) && (h[0] == SCRIPT_FILE_VERSION);
  if(ok)
  {
    info->flags    = h[1];
    info->interval = getU32(h + 2);
    info->hash     = getU32(h + 6);
    info->len      = getU16(h + 10);
    ok = (info->len >= 2) && (info->len <= GAACEScript::SCRIPT_MAX_CODE_LEN);
  }
  if(ok) ok = (f.read(payload, info->len) == (int)info->len) && (fnv1a(payload, info->len) == getU32(h + 12));
  if(ok) ok = (getU16(payload) <= info->len - 2);
  f.close();
  if(!ok) return SCRIPT_FILE_BAD;
  if((info->hash != 0) && (info->hash != scripts.syscallHash())) return SCRIPT_FILE_STALE;
  return SCRIPT_FILE_OK;
}

// Loads a slot from its saved file, stopped. Sets *autorun from the file when it is OK.
static ScriptFileStatus restoreScriptSlot(int slot, bool *autorun)
{
  ScriptFileInfo info;
  ScriptFileStatus status = readScriptFile(slot, &info);
  if(status != SCRIPT_FILE_OK) return status;

  GAACEScript::ScriptSlot &s = scripts.slots[slot];
  s.enabled = false;
  s.loaded  = false;
  memcpy(s.code, scriptFileBuf + SCRIPT_HEADER_LEN, info.len);
  uint16_t codeLen = getU16(s.code);
  s.codeLen = codeLen;
  GAACEScript::vmInit(s.vm, s.code + 2, codeLen);
  GAACEScript::vmSetPool(s.vm, s.code + 2 + codeLen, info.len - 2 - codeLen);
  s.syscallHash = info.hash;
  s.setInterval(constrain(info.interval, SCRIPT_MIN_INTERVAL, SCRIPT_MAX_INTERVAL));
  s.lastStatus = GAACEScript::VM_OK;
  s.loaded = true;
  if(autorun != NULL) *autorun = (info.flags & SCRIPT_FLAG_AUTORUN) != 0;
  return SCRIPT_FILE_OK;
}

// Reloads every saved slot at boot. Slots start stopped unless saved with AUTORUN.
static void restoreSavedScripts(void)
{
  for(int i = 0; i < GAACE_SCRIPT_SLOTS; i++)
  {
    bool autorun = false;
    if(restoreScriptSlot(i, &autorun) == SCRIPT_FILE_OK) scripts.slots[i].enabled = autorun;
  }
}

// Points the command processor's output at sb while serial-over-TWI mode is active and back
// at USB Serial when it ends. Called from loop(), never while a command is executing, so it
// cannot be undone by executeLine() restoring the stream it saved.
static void syncCommandStream(void)
{
  Stream *want = twiSerialActive ? (Stream *)&sb : (Stream *)&Serial;
  if(cp.selectedStream() != want) cp.selectStream(want);
}

// ============================================================================================
// Arduino entry points
// ============================================================================================

// Powers down the HV supply, configures digital IO, mounts the flash file system, restores
// saved settings, registers the command tables and starts the TWI slave and AD5592.
// ============================================================================================
// Watchdog. WDOG1 restarts the processor if loop() stops running for WDT_TIMEOUT seconds, so a
// hung firmware does not leave the HV supply on. The module then starts as at power up, supply
// off, and GTRIP reports WATCHDOG. Once enabled the watchdog cannot be turned off (until reset).
// ============================================================================================

static void watchdogStart(void)
{
  CCM_CCGR3 |= CCM_CCGR3_WDOG1(3);    // Clock the watchdog
  WDOG1_WMCR = 0;                     // Disable the 16 S power-down counter
  // WT: timeout = (WT + 1) * 0.5 S. SRS and WDA kept at 1 (no software reset, no WDOG_B)
  WDOG1_WCR = WDOG_WCR_WT(WDT_TIMEOUT * 2 - 1) | WDOG_WCR_SRS | WDOG_WCR_WDA | WDOG_WCR_WDE;
}

static inline void watchdogFeed(void)
{
  WDOG1_WSR = 0x5555;
  WDOG1_WSR = 0xAAAA;
}

#ifdef TEST_BUILD
// Test builds only (build flag -DTEST_BUILD), for paths a bare Teensy cannot reach otherwise.
// WDTHANG stops loop() so the watchdog restart can be tested.
static void watchdogHang(void)
{
  cp.sendACK();
  Serial.flush();
  while(true);
}
// TFETPULSE,switch,width. Makes the same FET pulse request as the TWI SET_DCBS_FETPULSE command.
static void testFETpulse(void)
{
  int sw, width;
  if(!cp.checkExpectedArgs(2)) return;
  if(!cp.getValue(&sw, 1, 2) || !cp.getValue(&width, 1, 10000)) {cp.sendNAK(ERR_BADARG); return;}
  FETpulseReq[sw - 1] = width;
  cp.sendACK();
}
static Command testCmds[] = {
  {"WDTHANG",CMDfunction,0,(void *)watchdogHang,NULL,    "Test build: hang to test the watchdog"},
  {"TFETPULSE",CMDfunction,2,(void *)testFETpulse,NULL,  "Test build: TWI FET pulse request,switch,width"},
  {NULL}
};
static CommandList testList = {testCmds, NULL};
#endif

void setup()
{
  // Why the processor restarted. The SRC_SRSR bits stay set until written back as 1s.
  resetCause = SRC_SRSR;
  SRC_SRSR = resetCause;
  if(resetCause & (SRC_SRSR_WDOG_RST_B | SRC_SRSR_WDOG3_RST_B)) tripCause = TRIP_WATCHDOG;

  // Turn off the HV power supply
  pinMode(PWROFF, OUTPUT); digitalWrite(PWROFF, HIGH);
  // Digital inputs Q..T, the DIN constructor sets the pin mode
  for(int i = 0; i < 4; i++) din[i] = new DIN(Dins[i]);
  // Digital outputs A..D, low
  for(int i = 0; i < 4; i++) { pinMode(Douts[i], OUTPUT); digitalWrite(Douts[i], LOW); }
  // FET switches, off
  for(int i = 0; i < 2; i++) { pinMode(FETs[i], OUTPUT); setFET(i, false); }

  myfs.begin(0x1024 * 64);
  Restore();

  sb.begin();
  Serial.begin(0);
  cp.registerStream(&Serial);
  cp.registerStream(&sb);
  cp.setStreamActive(&sb, false);
  cp.selectStream(&Serial);
  cmdRb = cp.rb;                  // The real input buffer, for the TWI ISR
  cp.registerCommands(&dbsList);
  cp.registerCommands(dbg.debugCommands());
  cp.registerCommands(tcmds.threadCmdList());       // TLIST, ?TENA, ?TINT...
  cp.registerCommands(scripts.scriptCmdList());     // SCRIPTLOAD, GSCRIPTST...
#ifdef TEST_BUILD
  cp.registerCommands(&testList);
#endif
  scripts.registerSyscalls(scriptSyscalls, sizeof(scriptSyscalls) / sizeof(scriptSyscalls[0]));
  restoreSavedScripts();          // Needs the syscall table hash, so after registerSyscalls()
  dbg.registerDebugFunction(Debug);

  SystemThread.setName((char *)"Update");
  SystemThread.onRun(Update);
  SystemThread.setInterval(100);
  control.add(&SystemThread);
  tcmds.protect(&SystemThread);   // TSTOPALL and TREM leave Update (DACs, readback trip) running

  SPI.begin();
  SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE2));

  // Setup TWI as slave to communicate with MIPS.
  Wire.begin(dcbs.TWIadd);
  Wire.onReceive(receiveEvent);
  Wire.onRequest(requestEvent);

  AD5592init(CS);
  state.update = true;            // Force Update() to write all outputs
  watchdogStart();
}

// Services commands, the update thread, ramp generation and pulse generator (re)arming.
// ISRs only set flags, the heavy work happens here.
void loop()
{
  static bool PGenable[2] = {false,false};

  watchdogFeed();
  syncCommandStream();
  cp.processStreams();
  cp.processCommands();
  control.run();

  processRamps(&dcbs.ramps);
  // Re-arm pulse generators that finished a sequence
  for(int i = 0; i < 2; i++)
  {
    if(pulseGenStart[i])
    {
      pulseGenStart[i] = false;
      pulseGenEnable(i);
    }
  }
  processDatagrams();
  serviceFETpulses();
  // Start or stop pulse generators whose enable changed (command, TWI write or Restore)
  for(int i = 0; i < 2; i++)
  {
    if(!PGenable[i] && dcbs.PG[i].enable) pulseGenEnable(i);
    else if(PGenable[i] && !dcbs.PG[i].enable) pulseGenDisable(i);
    PGenable[i] = dcbs.PG[i].enable;
  }
}

// ============================================================================================
// Host commands: system
// ============================================================================================

// Calibration file layout, the same bytes older firmware wrote one channel at a time.
typedef struct
{
  DACchan ctrl[4];
  ADCchan mon[4];
} CalData;

// Writes data and its FNV-1a checksum to name.tmp, then renames it over name. LittleFS renames
// atomically, so a power loss leaves either the old file or the new one. Returns false on any
// write error, the old file is then kept.
static bool writeFileSafe(const char *name, const void *data, size_t len)
{
  char tmp[20];
  snprintf(tmp, sizeof(tmp), "%s.tmp", name);
  myfs.remove(tmp);
  File f = myfs.open(tmp, FILE_WRITE);
  if(!f) return false;
  uint32_t sum = fnv1a((const uint8_t *)data, len);
  bool ok = (f.write((const uint8_t *)data, len) == len) &&
            (f.write((const uint8_t *)&sum, sizeof(sum)) == sizeof(sum));
  f.close();
  if(ok) ok = myfs.rename(tmp, name);
  if(!ok) myfs.remove(tmp);
  return ok;
}

// Reads a file written by writeFileSafe(). A file of exactly len bytes, saved by firmware
// before version 1.3 without a checksum, is also accepted. Returns false if the file is
// missing, the wrong size or the checksum does not match.
static bool readFileSafe(const char *name, void *data, size_t len)
{
  File f = myfs.open(name, FILE_READ);
  if(!f) return false;
  size_t size = f.size();
  bool   ok   = false;
  if(size == len) ok = (f.read(data, len) == len);
  else if(size == len + sizeof(uint32_t))
  {
    uint32_t sum;
    ok = (f.read(data, len) == len) && (f.read(&sum, sizeof(sum)) == sizeof(sum)) &&
         (sum == fnv1a((const uint8_t *)data, len));
  }
  f.close();
  return ok;
}

// SAVE command. Writes the settings and, separately, the calibration data to flash.
// The separate "cal" file lets calibration survive a settings structure change.
// NAK if either file could not be written.
void SaveSettings(void)
{
  static CalData cal;

  if(scriptBlocked()) return;
  if(!cp.checkExpectedArgs(0)) return;
  dcbs.Signature = SIGNATURE;
  memcpy(cal.ctrl, dcbs.DCBctrl, sizeof(cal.ctrl));
  memcpy(cal.mon,  dcbs.DCBmon,  sizeof(cal.mon));
  if(!writeFileSafe("config", &dcbs, sizeof(DCBswitch)) || !writeFileSafe("cal", &cal, sizeof(CalData)))
  {
    cp.sendNAK(ERR_EEPROMWRITE);
    return;
  }
  cp.sendACK();
}

// Loads calibration data and settings from flash. Returns true if a valid settings
// record (matching SIGNATURE) was found and applied. Nothing that drives the outputs is
// started: the HV supply keeps its current state (off at boot), and the pulse generators and
// ramp generator are stopped and left disabled, so a running generator stops (loop() returns
// pulse outputs to idle). They only start again on an explicit command.
bool Restore(void)
{
  static DCBswitch dcb;
  static CalData   cal;

  if(readFileSafe("cal", &cal, sizeof(CalData)))
  {
    memcpy(dcbs.DCBctrl, cal.ctrl, sizeof(cal.ctrl));
    memcpy(dcbs.DCBmon,  cal.mon,  sizeof(cal.mon));
  }
  dcb.Signature = 0;
  if(!readFileSafe("config", &dcb, sizeof(DCBswitch))) return false;
  if(dcb.Signature != SIGNATURE) return false;
  dcb.pwrEnable = dcbs.pwrEnable;   // Never enable the supply from saved settings
  rampStop();                       // Stop the ramp generator and release its trigger
  dcb.ramps.generating = false;
  for(int i = 0; i < 2; i++)
  {
    // Stop running pulse generators with their current settings, which say which outputs
    // they are driving, before the saved settings replace them
    if(dcbs.PG[i].enable) pulseGenDisable(i);
    dcb.PG[i].enable = false;
  }
  dcbs = dcb;
  return true;
}

// RESTORE command wrapper around Restore().
void RestoreSettings(void)
{
  if(!cp.checkExpectedArgs(0)) return;
  if(Restore()) cp.sendACK();
  else cp.sendNAK(ERR_EEPROMWRITE);
}

static void stopForRestart(void);

// BLOAD command. Reboots into the Teensy bootloader so new firmware can be loaded over USB
// with the Teensy Loader without pressing the Teensy's program button. The HV supply is turned
// off and the pulse and ramp generators are stopped first. Refused from a script, and over TWI
// (TWITALK), because the bootloader can only be reached through the module's own USB port.
void bootloader(void)
{
  if(scriptBlocked()) return;
  if(!cp.checkExpectedArgs(0)) return;
  if(twiSerialActive) {cp.sendNAK(ERR_BADCMD); return;}
  stopForRestart();
  cp.sendACK();
  Serial.flush();
  delay(100);
  _reboot_Teensyduino_();
}

// RESET command. Restarts the firmware, as a power cycle would but without removing power:
// the module starts with the HV supply off and the generators stopped, then loads its saved
// settings and scripts. The HV supply is turned off and the generators are stopped before the
// restart. Refused from a script, so an AUTORUN script cannot keep the module restarting.
// Works over TWI (TWITALK): the delay gives the MIPS controller time to read the ACK; the module
// then restarts outside TWI serial mode, so press ESC in MIPS comms to leave TWITALK.
// Replaces GAACE_Core's debug RESET, which restarts without turning anything off.
void softwareReset(void)
{
  if(scriptBlocked()) return;
  if(!cp.checkExpectedArgs(0)) return;
  stopForRestart();
  cp.sendACK();
  Serial.flush();
  delay(twiSerialActive ? 250 : 100);
  SCB_AIRCR = 0x05FA0004;         // VECTKEY | SYSRESETREQ: restart the processor
  while(true);
}

// Turns the HV supply off and stops the ramp and pulse generators, before BLOAD or RESET
static void stopForRestart(void)
{
  dcbs.pwrEnable = false;
  digitalWrite(PWROFF, HIGH);
  rampStop();
  enableRG = false;
  for(int i = 0; i < 2; i++)
  {
    if(dcbs.PG[i].enable) pulseGenDisable(i);
    dcbs.PG[i].enable = false;
  }
}

// GRSTCAUSE command. Returns why the processor last restarted: POWER (power up), RESET (RESET
// command, firmware update or CPU lockup), WATCHDOG, or OTHER, then the raw SRC_SRSR value.
void getResetCause(void)
{
  if(!cp.checkExpectedArgs(0)) return;
  cp.sendACK(false);
  if(resetCause & (SRC_SRSR_WDOG_RST_B | SRC_SRSR_WDOG3_RST_B)) cp.print("WATCHDOG");
  else if(resetCause & SRC_SRSR_LOCKUP_SYSRESETREQ) cp.print("RESET");
  else if(resetCause & SRC_SRSR_IPP_RESET_B) cp.print("POWER");
  else cp.print("OTHER");
  char hex[16];
  snprintf(hex, sizeof(hex), ",0x%lX", (unsigned long)resetCause);
  cp.println(hex);
}

// GTRIP command. Returns why the firmware last turned the HV supply off: NONE, READBACK,ch,volts
// (a readback was outside its limits), ADC (the readbacks could not be read) or WATCHDOG (the
// firmware stopped and the watchdog restarted it). Cleared when the supply is turned on.
void getTrip(void)
{
  if(!cp.checkExpectedArgs(0)) return;
  cp.sendACK(false);
  switch(tripCause)
  {
    case TRIP_READBACK:
      cp.print("READBACK,"); cp.print((int)tripChan); cp.print(","); cp.println(tripReadback);
      break;
    case TRIP_ADC:      cp.println("ADC");      break;
    case TRIP_WATCHDOG: cp.println("WATCHDOG"); break;
    default:            cp.println("NONE");     break;
  }
}

static int readDCBchannel(void);

// GCAL,ch. Returns the channel's calibration: DAC m, DAC b, ADC m, ADC b, as used by
// counts = value * m + b. Record these to restore a module's calibration with SCAL.
void getCal(void)
{
  int ch;

  if(!cp.checkExpectedArgs(1)) return;
  if((ch = readDCBchannel()) < 0) return;
  cp.sendACK(false);
  cp.print(dcbs.DCBctrl[ch].m, 4); cp.print(",");
  cp.print(dcbs.DCBctrl[ch].b, 4); cp.print(",");
  cp.print(dcbs.DCBmon[ch].m, 4);  cp.print(",");
  cp.println(dcbs.DCBmon[ch].b, 4);
}

// SCAL,ch,DAC m,DAC b,ADC m,ADC b. Sets the channel's calibration, for example to restore
// values recorded with GCAL. Use SAVE to keep it. Refused from scripts.
void setCal(void)
{
  int   ch;
  float v[4];

  if(scriptBlocked()) return;
  if(!cp.checkExpectedArgs(5)) return;
  if((ch = readDCBchannel()) < 0) return;
  for(int i = 0; i < 4; i++)
    if(!cp.getValue(&v[i], -1.0e7, 1.0e7)) {cp.sendNAK(ERR_BADARG); return;}
  if(!validCal(v[0], v[1]) || !validCal(v[2], v[3])) {cp.sendNAK(ERR_BADARG); return;}
  dcbs.DCBctrl[ch].m = v[0];
  dcbs.DCBctrl[ch].b = v[1];
  dcbs.DCBmon[ch].m  = v[2];
  dcbs.DCBmon[ch].b  = v[3];
  state.update = true;              // Rewrite the DACs with the new calibration
  cp.sendACK();
}


// FORMAT command. Erases the flash file system.
void formatFlashDrive(void)
{
  if(scriptBlocked()) return;
  if(!cp.checkExpectedArgs(0)) return;
  myfs.quickFormat();
  cp.sendACK();
}

// STWIADD command. Sets the TWI address (hex), effective after SAVE and reset.
void setTWIaddress(void)
{
  char *twi;

  if(!cp.checkExpectedArgs(1)) return;
  if(cp.getValue(&twi))
  {
    unsigned int add;
    // Valid 7 bit I2C addresses are 0x08 to 0x77
    if((sscanf(twi, "%x", &add) == 1) && (add >= 0x08) && (add <= 0x77))
    {
      dcbs.TWIadd = add;
      cp.sendACK();
      return;
    }
  }
  cp.sendNAK(ERR_BADARG);
}

// GTWIADD command.
void getTWIaddress(void)
{
  if(!cp.checkExpectedArgs(0)) return;
  cp.sendACK(false);
  cp.println(dcbs.TWIadd, HEX);
}

// ============================================================================================
// Host commands: DC bias
// ============================================================================================

// Reads a DC bias channel number argument (1-4). Returns the zero based channel or -1
// after sending a NAK.
static int readDCBchannel(void)
{
  int chan;
  if(!cp.getValue(&chan, 1, 4)) {cp.sendNAK(ERR_BADARG); return -1;}
  return chan - 1;
}

// SDCBS,channel,voltage
void setDCBvoltage(void)
{
  int   ch;
  float val;

  if(!cp.checkExpectedArgs(2)) return;
  if((ch = readDCBchannel()) < 0) return;
  if(!cp.getValue(&val, -250, 250)) {cp.sendNAK(ERR_BADARG); return;}
  dcbs.DCBV[ch] = val;
  cp.sendACK();
}

// GDCBS,channel
void getDCBvoltage(void)
{
  int ch;

  if(!cp.checkExpectedArgs(1)) return;
  if((ch = readDCBchannel()) < 0) return;
  cp.sendACK(false);
  cp.println(dcbs.DCBV[ch]);
}

// GDCBSV,channel
void getDCBreadback(void)
{
  int ch;

  if(!cp.checkExpectedArgs(1)) return;
  if((ch = readDCBchannel()) < 0) return;
  cp.sendACK(false);
  cp.println(DCBrb[ch]);
}

// SDCPWR,ON|OFF
void setDCBpwr(void)
{
  char *res;

  if(!cp.checkExpectedArgs(1)) return;
  if(!cp.getValue(&res, "ON,OFF")) {cp.sendNAK(ERR_BADARG); return;}
  dcbs.pwrEnable = (strcmp(res, "ON") == 0);
  cp.sendACK();
}

// GDCPWR
void getDCBpwr(void)
{
  if(!cp.checkExpectedArgs(0)) return;
  cp.sendACK(false);
  cp.println(dcbs.pwrEnable ? "ON" : "OFF");
}

// CALCH input wait. Called repeatedly while CALCH waits for a typed value: keeps the watchdog
// fed, and cancels the calibration (by ending the input line) after CALTIMEOUT without input,
// or when CALCH came over TWI and the TWITALK session has ended.
static uint32_t calStart;
static bool     calViaTWI, calCancel;
static void calibrateWait(void)
{
  watchdogFeed();
  if(calCancel) return;
  if(((millis() - calStart) > CALTIMEOUT) || (calViaTWI && !twiSerialActive))
  {
    calCancel = true;
    cp.rb->put('\n');
  }
}

// Asks for a measured voltage for CALCH. Returns false if the calibration was cancelled.
static bool calibrateInput(float *v)
{
  calStart = millis();
  *v = cp.userInputFloat("Enter measured voltage: ", calibrateWait);
  return !calCancel;
}

// CALCH,channel. Interactive two point calibration of a DC bias channel's DAC and
// readback ADC. The user measures the output at 0 V and 125 V setpoints.
// While CALCH waits for input nothing else runs, including the readback protection.
void calibrate(void)
{
  int   ch,DAC0,DAC1,ADC0,ADC1;
  float V0,V1;

  if(scriptBlocked()) return;
  if(!cp.checkExpectedArgs(1)) return;
  if((ch = readDCBchannel()) < 0) return;
  cp.sendACK(false);
  cp.print("Calibrate DCbias channel: "); cp.println(ch + 1);
  calViaTWI = twiSerialActive;
  calCancel = false;
  // Set voltage to 0 and read the actual voltage and the readback ADC counts
  AD5592writeDAC(CS, dcbs.DCBctrl[ch].Chan, DAC0 = Value2Counts(0, &dcbs.DCBctrl[ch]));
  bool ok = calibrateInput(&V0);
  ADC0 = AD5592readADC(CS, dcbs.DCBmon[ch].Chan, 10);
  // Set voltage to 125 and read the actual voltage and the readback ADC counts
  if(ok)
  {
    AD5592writeDAC(CS, dcbs.DCBctrl[ch].Chan, DAC1 = Value2Counts(125.0, &dcbs.DCBctrl[ch]));
    ok = calibrateInput(&V1);
    ADC1 = AD5592readADC(CS, dcbs.DCBmon[ch].Chan, 10);
  }
  if(!ok)
  {
    cp.println("Calibration cancelled, not changed");
  }
  else if((ADC0 < 0) || (ADC1 < 0))
  {
    cp.println("Readback could not be read, calibration not changed");
  }
  else if(fabsf(V0 - V1) < 1.0)
  {
    // The two points must differ to fit a line, keep the existing calibration
    cp.println("Measured voltages are too close, calibration not changed");
  }
  else
  {
    // Fit counts = value * m + b through the two points:
    //   m = (counts0 - counts1) / (V0 - V1),  b = counts0 - V0 * m
    dcbs.DCBctrl[ch].m = (float)(DAC0 - DAC1) / (V0 - V1);
    dcbs.DCBctrl[ch].b = (float)DAC0 - V0 * dcbs.DCBctrl[ch].m;
    cp.println("DAC calibration parameters:");
    cp.print  ("  m = "); cp.println(dcbs.DCBctrl[ch].m);
    cp.print  ("  b = "); cp.println(dcbs.DCBctrl[ch].b);
    dcbs.DCBmon[ch].m = (float)(ADC0 - ADC1) / (V0 - V1);
    dcbs.DCBmon[ch].b = (float)ADC0 - V0 * dcbs.DCBmon[ch].m;
    cp.println("ADC calibration parameters:");
    cp.print  ("  m = "); cp.println(dcbs.DCBmon[ch].m);
    cp.print  ("  b = "); cp.println(dcbs.DCBmon[ch].b);
  }
  // Restore voltage to setpoint
  AD5592writeDAC(CS, dcbs.DCBctrl[ch].Chan, Value2Counts(dcbs.DCBV[ch], &dcbs.DCBctrl[ch]));
}

// ============================================================================================
// Host commands: digital IO and FET switches
// ============================================================================================

// Prints a selector character, or 0 when it is unset (0).
static void printSelector(char c)
{
  char res[2] = {c, 0};
  if(c == 0) cp.println(0);
  else cp.println(res);
}

// Reads a FET switch number argument (1 or 2). Returns the zero based switch or -1
// after sending a NAK.
static int readFETswitch(void)
{
  int sw;
  if(!cp.getValue(&sw, 1, 2)) {cp.sendNAK(ERR_BADARG); return -1;}
  return sw - 1;
}

// SDIO,A|B|C|D,0|1
void setDOUT(void)
{
  char *res;
  int  val;

  if(!cp.checkExpectedArgs(2)) return;
  if(!cp.getValue(&res, (char *)"A,B,C,D")) {cp.sendNAK(ERR_BADARG); return;}
  if(!cp.getValue(&val, 0, 1)) {cp.sendNAK(ERR_BADARG); return;}
  cp.sendACK();
  digitalWrite(Douts[res[0] - 'A'], val);
}

// GDIO,A|B|C|D|Q|R|S|T
void getDIN(void)
{
  char *res;

  if(!cp.checkExpectedArgs(1)) return;
  if(!cp.getValue(&res, (char *)"A,B,C,D,Q,R,S,T")) {cp.sendNAK(ERR_BADARG); return;}
  cp.sendACK(false);
  cp.println(readDIO(res[0]));
}

// SSW,switch,0|1
void setSW(void)
{
  int sw,i;

  if(!cp.checkExpectedArgs(2)) return;
  if((sw = readFETswitch()) < 0) return;
  if(!cp.getValue(&i, 0, 1)) {cp.sendNAK(ERR_BADARG); return;}
  cp.sendACK();
  setFET(sw, i == 1);
}

// GSW,switch
void getSW(void)
{
  int sw;

  if(!cp.checkExpectedArgs(1)) return;
  if((sw = readFETswitch()) < 0) return;
  cp.sendACK(false);
  cp.println(isFETon(sw) ? 1 : 0);
}

// PSW,switch,width. Inverts the switch for width uS (blocking).
void pulseSW(void)
{
  int sw,width;

  if(scriptBlocked()) return;
  if(!cp.checkExpectedArgs(2)) return;
  if((sw = readFETswitch()) < 0) return;
  if(!cp.getValue(&width, 1, 10000)) {cp.sendNAK(ERR_BADARG); return;}
  cp.sendACK();
  pulseFET(sw, width);
}

// STRGSW,switch,0|Q|R|S|T
void setSwitchTrigger(void)
{
  int  sw;
  char *res;

  if(!cp.checkExpectedArgs(2)) return;
  if((sw = readFETswitch()) < 0) return;
  if(!cp.getValue(&res, (char *)"0,Q,R,S,T")) {cp.sendNAK(ERR_BADARG); return;}
  setFETfollow(sw, res[0] == '0' ? 0 : res[0]);
  cp.sendACK();
}

// GTRGSW,switch
void getSwitchTrigger(void)
{
  int sw;

  if(!cp.checkExpectedArgs(1)) return;
  if((sw = readFETswitch()) < 0) return;
  cp.sendACK(false);
  printSelector(FETfollow[sw]);
}

// ============================================================================================
// Parameter helpers shared by the pulse and ramp generator commands
//
// The setPV* functions parse '[channel,]value', range check it and store it in val1 or val2
// depending on the channel (1 or 2). Set readCh false for single channel parameters, val1 is
// then used. The getPV* functions print the value for the requested channel. All return the
// zero based channel, or -1 after sending a NAK.
// ============================================================================================

// Checks the argument count and reads the channel (1 or 2) when readCh is true.
// nArgs is the expected number of arguments including the channel.
static int readPVchannel(int nArgs, bool readCh)
{
  if(!readCh) return cp.checkExpectedArgs(nArgs - 1) ? 0 : -1;
  if(!cp.checkExpectedArgs(nArgs)) return -1;
  int ch;
  if(!cp.getValue(&ch, 1, 2)) {cp.sendNAK(ERR_BADARG); return -1;}
  return ch - 1;
}

// Converts an interrupt level name to its Arduino constant and back.
static int levelFromName(const char *name)
{
  if(strcmp(name, "CHANGE") == 0) return CHANGE;
  if(strcmp(name, "RISING") == 0) return RISING;
  return FALLING;
}
static const char *levelName(int level)
{
  if(level == CHANGE) return "CHANGE";
  if(level == RISING) return "RISING";
  return "FALLING";
}

static int setPVvalue(int *val1, int *val2, int ll, int ul, bool readCh = true)
{
  int ch = readPVchannel(2, readCh);
  if(ch < 0) return -1;
  if(!cp.getValue(ch == 0 ? val1 : val2, ll, ul)) {cp.sendNAK(ERR_BADARG); return -1;}
  cp.sendACK();
  return ch;
}

static int setPVvalue(float *val1, float *val2, float ll, float ul, bool readCh = true)
{
  int ch = readPVchannel(2, readCh);
  if(ch < 0) return -1;
  if(!cp.getValue(ch == 0 ? val1 : val2, ll, ul)) {cp.sendNAK(ERR_BADARG); return -1;}
  cp.sendACK();
  return ch;
}

// Selector parameter, one of the comma separated single character options. "0" is stored as 0.
static int setPVvalue(char *val1, char *val2, const char *options, bool readCh = true)
{
  char *res;
  int ch = readPVchannel(2, readCh);
  if(ch < 0) return -1;
  if(!cp.getValue(&res, options)) {cp.sendNAK(ERR_BADARG); return -1;}
  *(ch == 0 ? val1 : val2) = (res[0] == '0') ? 0 : res[0];
  cp.sendACK();
  return ch;
}

static int setPVvalue(bool *val1, bool *val2, bool readCh = true)
{
  char *res;
  int ch = readPVchannel(2, readCh);
  if(ch < 0) return -1;
  if(!cp.getValue(&res, "TRUE,FALSE")) {cp.sendNAK(ERR_BADARG); return -1;}
  *(ch == 0 ? val1 : val2) = (strcmp(res, "TRUE") == 0);
  cp.sendACK();
  return ch;
}

// Interrupt level parameter, CHANGE|RISING|FALLING.
static int setPVlevel(int *val1, int *val2, bool readCh = true)
{
  char *res;
  int ch = readPVchannel(2, readCh);
  if(ch < 0) return -1;
  if(!cp.getValue(&res, "CHANGE,RISING,FALLING")) {cp.sendNAK(ERR_BADARG); return -1;}
  *(ch == 0 ? val1 : val2) = levelFromName(res);
  cp.sendACK();
  return ch;
}

static int getPVvalue(int val1, int val2, bool readCh = true)
{
  int ch = readPVchannel(1, readCh);
  if(ch < 0) return -1;
  cp.sendACK(false);
  cp.println(ch == 0 ? val1 : val2);
  return ch;
}

static int getPVvalue(float val1, float val2, bool readCh = true)
{
  int ch = readPVchannel(1, readCh);
  if(ch < 0) return -1;
  cp.sendACK(false);
  cp.println(ch == 0 ? val1 : val2);
  return ch;
}

static int getPVvalue(char val1, char val2, bool readCh = true)
{
  int ch = readPVchannel(1, readCh);
  if(ch < 0) return -1;
  cp.sendACK(false);
  printSelector(ch == 0 ? val1 : val2);
  return ch;
}

static int getPVvalue(bool val1, bool val2, bool readCh = true)
{
  int ch = readPVchannel(1, readCh);
  if(ch < 0) return -1;
  cp.sendACK(false);
  cp.println((ch == 0 ? val1 : val2) ? "TRUE" : "FALSE");
  return ch;
}

static int getPVlevel(int val1, int val2, bool readCh = true)
{
  int ch = readPVchannel(1, readCh);
  if(ch < 0) return -1;
  cp.sendACK(false);
  cp.println(levelName(ch == 0 ? val1 : val2));
  return ch;
}

// ============================================================================================
// Host commands: pulse generators. First argument is the generator, 1 or 2.
// ============================================================================================

void setPGena(void)     {setPVvalue(&dcbs.PG[0].enable, &dcbs.PG[1].enable);}
void getPGena(void)     {getPVvalue(dcbs.PG[0].enable, dcbs.PG[1].enable);}
void setPGretrig(void)  {setPVvalue(&dcbs.PG[0].reTrig, &dcbs.PG[1].reTrig);}
void getPGretrig(void)  {getPVvalue(dcbs.PG[0].reTrig, dcbs.PG[1].reTrig);}
void setPGarmT(void)    {setPVvalue(&dcbs.PG[0].armTrig, &dcbs.PG[1].armTrig, "0,Q,R,S,T");}
void getPGarmT(void)    {getPVvalue(dcbs.PG[0].armTrig, dcbs.PG[1].armTrig);}
void setPGarmL(void)    {setPVlevel(&dcbs.PG[0].armLevel, &dcbs.PG[1].armLevel);}
void getPGarmL(void)    {getPVlevel(dcbs.PG[0].armLevel, dcbs.PG[1].armLevel);}
void setPGtrig(void)    {setPVvalue(&dcbs.PG[0].trig, &dcbs.PG[1].trig, "0,Q,R,S,T");}
void getPGtrig(void)    {getPVvalue(dcbs.PG[0].trig, dcbs.PG[1].trig);}
void setPGtrigL(void)   {setPVlevel(&dcbs.PG[0].trigLevel, &dcbs.PG[1].trigLevel);}
void getPGtrigL(void)   {getPVlevel(dcbs.PG[0].trigLevel, dcbs.PG[1].trigLevel);}
void setPGskip(void)    {setPVvalue(&dcbs.PG[0].skip, &dcbs.PG[1].skip, 0, 10000);}
void getPGskip(void)    {getPVvalue(dcbs.PG[0].skip, dcbs.PG[1].skip);}
void setPGdly(void)     {setPVvalue(&dcbs.PG[0].delay, &dcbs.PG[1].delay, 0, 10000000);}
void getPGdly(void)     {getPVvalue(dcbs.PG[0].delay, dcbs.PG[1].delay);}
void setPGwdth(void)    {setPVvalue(&dcbs.PG[0].width, &dcbs.PG[1].width, 0, 10000000);}
void getPGwdth(void)    {getPVvalue(dcbs.PG[0].width, dcbs.PG[1].width);}
void setPGtrgOut(void)  {setPVvalue(&dcbs.PG[0].trigOut, &dcbs.PG[1].trigOut, "0,A,B,C,D");}
void getPGtrgOut(void)  {getPVvalue(dcbs.PG[0].trigOut, dcbs.PG[1].trigOut);}
void setPGtrhFET(void)  {setPVvalue(&dcbs.PG[0].trigFET, &dcbs.PG[1].trigFET, "0,1,2");}
void getPGtrhFET(void)  {getPVvalue(dcbs.PG[0].trigFET, dcbs.PG[1].trigFET);}
void setPGoutCh(void)   {setPVvalue(&dcbs.PG[0].outputCh, &dcbs.PG[1].outputCh, 0, 4);}
void getPGoutCh(void)   {getPVvalue(dcbs.PG[0].outputCh, dcbs.PG[1].outputCh);}
void setPGvoltage(void) {setPVvalue(&dcbs.PG[0].pulseV, &dcbs.PG[1].pulseV, -250.0, 250.0);}
void getPGvoltage(void) {getPVvalue(dcbs.PG[0].pulseV, dcbs.PG[1].pulseV);}
void setPGnum(void)     {setPVvalue(&dcbs.PG[0].numPulse, &dcbs.PG[1].numPulse, 0, 1000000);}
void getPGnum(void)     {getPVvalue(dcbs.PG[0].numPulse, dcbs.PG[1].numPulse);}
void setPGperiod(void)  {setPVvalue(&dcbs.PG[0].period, &dcbs.PG[1].period, 0, 10000000);}
void getPGperiod(void)  {getPVvalue(dcbs.PG[0].period, dcbs.PG[1].period);}

// ============================================================================================
// Host commands: ramp generator
// ============================================================================================

// SRAMP,ch,time,value[,time,value...]. Times in mS (0-10000), values in volts.
void setRPramp(void)
{
  int ch;
  int args = cp.getNumArgs();

  if((args < 3) || (!cp.getValue(&ch, 1, 2))) {cp.sendNAK(ERR_BADARG); return;}
  if((args - 1) / 2 > MAXRAMPPOINTS) {cp.sendNAK(ERR_BADARG); return;}
  Ramp &r = dcbs.ramps.ramp[ch-1];
  r.numTP = 0;
  for(int i = 0; i < (args - 1) / 2; i++)
  {
    if(!cp.getValue(&r.tp[i], 0, 10000)) {cp.sendNAK(ERR_BADARG); return;}
    if(!cp.getValue(&r.val[i], -250, 250)) {cp.sendNAK(ERR_BADARG); return;}
    r.numTP++;
  }
  cp.sendACK();
}

// GRAMP,ch. Prints time,value pairs.
void getRPramp(void)
{
  int ch;

  if(!cp.checkExpectedArgs(1)) return;
  if(!cp.getValue(&ch, 1, 2)) {cp.sendNAK(ERR_BADARG); return;}
  const Ramp &r = dcbs.ramps.ramp[ch-1];
  cp.sendACK(false);
  for(int i = 0; i < r.numTP; i++)
  {
    if(i > 0) cp.print(",");
    cp.print(r.tp[i]);
    cp.print(",");
    cp.print(r.val[i]);
  }
  cp.println("");
}

// Single channel parameters pass readCh = false, val2 is then unused.
void setRPtrig(void)    {setPVvalue(&dcbs.ramps.trig, NULL, "0,Q,R,S,T", false);}
void getRPtrig(void)    {getPVvalue(dcbs.ramps.trig, dcbs.ramps.trig, false);}
void setRPtrigL(void)   {setPVlevel(&dcbs.ramps.trigLevel, NULL, false);}
void getRPtrigL(void)   {getPVlevel(dcbs.ramps.trigLevel, dcbs.ramps.trigLevel, false);}
void setRPDCBchan(void) {setPVvalue(&dcbs.ramps.ramp[0].chan, &dcbs.ramps.ramp[1].chan, 1, 4);}
void getRPDCBchan(void) {getPVvalue(dcbs.ramps.ramp[0].chan, dcbs.ramps.ramp[1].chan);}
void setRPchENA(void)   {setPVvalue(&dcbs.ramps.ramp[0].enable, &dcbs.ramps.ramp[1].enable);}
void getRPchENA(void)   {getPVvalue(dcbs.ramps.ramp[0].enable, dcbs.ramps.ramp[1].enable);}
void setRPperiod(void)  {setPVvalue(&dcbs.ramps.period, NULL, 0, 10000, false);}
void getRPperiod(void)  {getPVvalue(dcbs.ramps.period, dcbs.ramps.period, false);}
void setRPcycl(void)    {setPVvalue(&dcbs.ramps.cycles, NULL, 1, 1000000, false);}
void getRPcycl(void)    {getPVvalue(dcbs.ramps.cycles, dcbs.ramps.cycles, false);}

// SRPENA,TRUE|FALSE. Enabling starts the ramp now, or arms the trigger input if one is set.
void setRPena(void)
{
  if(setPVvalue(&enableRG, NULL, false) == -1) return;
  if(!enableRG)
  {
    rampStop();
    return;
  }
  // Release any earlier trigger, the trigger input may have changed since
  for(int i = 0; i < 4; i++) din[i]->detach(rampTrigISR);
  if(dcbs.ramps.trig == 0) rampTrigISR();
  else dinFor(dcbs.ramps.trig)->attach(dcbs.ramps.trigLevel, rampTrigISR);
}

// GRPENA
void getRPena(void)     {getPVvalue(enableRG, enableRG, false);}

// ============================================================================================
// Host commands: script persistence. Slots are numbered 0-3, like SCRIPTLOAD.
// ============================================================================================

// Reads a script slot argument. Returns the slot or -1 after sending a NAK.
static int readScriptSlot(void)
{
  int slot;
  if(!cp.getValue(&slot, 0, GAACE_SCRIPT_SLOTS - 1)) {cp.sendNAK(ERR_BADARG); return -1;}
  return slot;
}

// SCRIPTSAVE,slot[,AUTORUN]. Saves a loaded slot and its interval. With AUTORUN the script
// starts on its own at boot, otherwise it is reloaded stopped.
void saveScript(void)
{
  int  slot;
  bool autorun = false;
  char *res;

  if(scriptBlocked()) return;
  int args = cp.getNumArgs();
  if((args < 1) || (args > 2)) {cp.sendNAK(ERR_BADARG); return;}
  if((slot = readScriptSlot()) < 0) return;
  if(args == 2)
  {
    if(!cp.getValue(&res, "AUTORUN")) {cp.sendNAK(ERR_BADARG); return;}
    autorun = true;
  }
  if(!saveScriptSlot(slot, autorun)) {cp.sendNAK(ERR_EEPROMWRITE); return;}
  cp.sendACK();
}

// SCRIPTRESTORE,slot. Reloads a slot from flash, stopped.
void restoreScript(void)
{
  int slot;

  if(scriptBlocked()) return;
  if(!cp.checkExpectedArgs(1)) return;
  if((slot = readScriptSlot()) < 0) return;
  if(restoreScriptSlot(slot, NULL) != SCRIPT_FILE_OK) {cp.sendNAK(ERR_BADARG); return;}
  cp.sendACK();
}

// SCRIPTERASE,slot. Deletes a slot's saved copy, the loaded script is not affected.
void eraseScript(void)
{
  int  slot;
  char path[20];

  if(scriptBlocked()) return;
  if(!cp.checkExpectedArgs(1)) return;
  if((slot = readScriptSlot()) < 0) return;
  scriptPath(slot, path, sizeof(path));
  myfs.remove(path);
  cp.sendACK();
}

// GSCRIPTSAVED,slot. Returns NONE, BAD (damaged file), or OK|STALE,autorun TRUE|FALSE,
// interval mS,payload bytes. STALE means compiled against a different syscall table.
void getScriptSaved(void)
{
  int slot;
  ScriptFileInfo info;

  if(!cp.checkExpectedArgs(1)) return;
  if((slot = readScriptSlot()) < 0) return;
  ScriptFileStatus status = readScriptFile(slot, &info);
  cp.sendACK(false);
  if(status == SCRIPT_FILE_NONE) { cp.println("NONE"); return; }
  if(status == SCRIPT_FILE_BAD)  { cp.println("BAD");  return; }
  cp.print(status == SCRIPT_FILE_OK ? "OK," : "STALE,");
  cp.print((info.flags & SCRIPT_FLAG_AUTORUN) ? "TRUE," : "FALSE,");
  cp.print((int)info.interval); cp.print(",");
  cp.println((int)info.len);
}

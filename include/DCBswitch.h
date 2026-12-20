#ifndef DCBSWITCH_H_
#define DCBSWITCH_H_

// DCBswitch definitions: TWI command codes, pin map and the settings structures.
//
// The DCBswitch structure is saved to flash and read/written byte-for-byte by MIPS
// through the TWI EEPROM emulation. Changing its layout invalidates saved settings
// and breaks MIPS compatibility.

// TWI (MIPS bus) command codes. Sent as the first byte with the MSB set.
// Set parameter commands
#define TWI_DCBS_SERIAL     0x27        // This command enables the TWI port to process serial commands
#define TWI_DCBS_EEPROM     0x01        // This command enables the EEPROM interface, true or false
#define SET_DCBS_SDOUT      0x02        // Set digital output,A|B|C|D,0|1
#define SET_DCBS_PWR        0x03        // Set the DCB power supply on|off, true or false
#define SET_DCBS_FETSW      0x04        // Set FET switch state, on|off, true or false
#define SET_DCBS_FETPULSE   0x05        // FET switch output, switch number, width in uS
#define SET_DCBS_SWFOL      0x06        // Set FET switch to follow input, switch number, 0|Q|R|S|T
#define SET_DCBS_RBTST      0x07        // Set voltage readback testing, true or false
// Return status commands
#define GET_DCBS_AVALIBLE   0x82        // Returns the number of bytes available in output buffer, 16 bit unsigned int
#define GET_DCBS_SDIN       0x41        // Returns digital input,A|B|C|D|Q|R|S|T
#define GET_DCBS_VRB        0x42        // Returns the DCBS channels voltage readbacks (unused, see GET_DCBS_RBTST)
#define GET_DCBS_PWR        0x43        // Returns the DCB power supply on|off, true or false
#define GET_DCBS_FETSW      0x44        // Returns FET switch state, on|off, true or false
#define GET_DCBS_SWFOL      0x45        // Returns FET switch follow input state, switch number
#define GET_DCBS_RBTST      0x46        // Note: currently returns the 4 voltage readbacks as floats
#define GET_DCBS_TRIP       0x47        // Returns 2 bytes: trip cause (0 none, 1 readback, 2 ADC, 3 watchdog), channel 1-4

#define ESC   27                        // Ends serial-over-TWI mode
#define ENQ   5

#define FILTER        0.1               // Readback low pass filter coefficient, 0 to 1

// Readback voltage protection
#define TRIPVOLTAGE   5                 // Supply trips off if |readback - setpoint| exceeds this, volts
#define HOLDOFF       50                // Settling time after a change, in 100 mS Update() calls
#define ADCFAILLIMIT  3                 // Supply trips off after this many Update() calls with ADC read errors
#define WDT_TIMEOUT   2                 // Watchdog timeout, seconds (0.5 S steps, 0.5 to 128)
#define CALTIMEOUT    300000            // CALCH gives up after this long without input, mS

#define SIGNATURE     0xAA55A5A5        // Marks a valid saved settings record

// Teensy 4.0 pin assignments
// Digital outputs
#define   DIOA    23
#define   DIOB    22
#define   DIOC    21
#define   DIOD    20
// Digital inputs
#define   DIOQ    17
#define   DIOR    16
#define   DIOS    15
#define   DIOT    14

#define   CS      10                  // AD5592 chip select
#define   SW1     9                   // FET switch 1, active low
#define   SW2     8                   // FET switch 2, active high
#define   PWROFF  5                   // HV supply off when high

// AD5592 channel assignment
#define   CH1_CTRL  0
#define   CH2_CTRL  1
#define   CH3_CTRL  2
#define   CH4_CTRL  3
#define   CH1_MON   4
#define   CH2_MON   5
#define   CH3_MON   6
#define   CH4_MON   7

#define   SW1ON     digitalWrite(SW1,LOW)
#define   SW1OFF    digitalWrite(SW1,HIGH)
#define   SW2ON     digitalWrite(SW2,HIGH)
#define   SW2OFF    digitalWrite(SW2,LOW)

#define MAXRAMPPOINTS 10

// One ramp channel: a table of (time, voltage) points applied to a DC bias output.
// Voltages are linearly interpolated between points; the last value is held.
typedef struct
{
  bool  enable;                 // Channel enable
  int   chan;                   // DC bias channel 1 thru 4
  int   numTP;                  // Number of time points
  float tp[MAXRAMPPOINTS];      // Ramp time point, in mS
  float val[MAXRAMPPOINTS];     // Ramp time point voltage in volts
} Ramp;

typedef struct
{
  char      trig;                   // Ramp generator trigger, Q,R,S,T,or 0 to disable
  int       trigLevel;              // Ramp generator trigger level
  bool      generating;             // True when a cycle is in process
  float     ctime;                  // Cycle time in mS
  uint32_t  stime;                  // Start time in uS
  int       cycles;                 // Number of cycles
  float     period;                 // Period in mS
  Ramp      ramp[2];                // Channel 1 and 2 ramps
} Ramps;

// Values last written to the hardware, used to detect changes.
typedef struct
{
  bool          update;                 // Force all outputs to be rewritten
  bool          pwrEnable;              // Power supply state last applied
  float         DCBV[4];                // DC bias setpoints last written to the DACs
} State;

// Pulse generator settings. Selector fields hold a character ('Q', 'A', '1'...) or 0 for none.
typedef struct
{
  bool          enable;                 // Running when true, cleared after the sequence unless reTrig
  bool          reTrig;                 // Re-arm automatically after each sequence
  char          armTrig;                // Arm the pulse generator, Q,R,S,T,or 0 to disable
  int           armLevel;               // Arm trigger level
  char          trig;                   // Pulse generator trigger, Q,R,S,T,or 0 to disable
  int           trigLevel;              // Pulse generator trigger level
  int           skip;                   // Number of trigger to skip
  int           delay;                  // Delay in uS from trigger to pulse
  int           width;                  // Pulse width in uS
  char          trigOut;                // Output signal for pulse, A,B,C,D,or 0 to disable
  char          trigFET;                // FET switch to toggle, 1,2,or 0 to disable
  int           outputCh;               // Output voltage channel, 1,2,3,4, or 0 to disable
  float         pulseV;                 // Pulse active voltage, used when outputCh is set
  int           numPulse;               // Pulses per trigger
  int           period;                 // Pulse period in uS
} PulseGen;

// Complete module settings, saved to flash by SAVE.
typedef struct
{
  int16_t       Size;                   // This data structures size in bytes
  char          Name[20];               // Holds the module name
  int8_t        Rev;                    // Holds the board revision number
  int           TWIadd;                 // TWI address
  // DCBswitch general parameters
  bool          pwrEnable;              // If true turns on power supply
  bool          rbTest;                 // If true enable readback testing
  float         DCBV[4];                // DC bias channel setpoints
  PulseGen      PG[2];                  // Pulse generator data structures
  Ramps         ramps;                  // Ramp generators
  // Calibration parameters
  DACchan       DCBctrl[4];             // DAC control for DC bias channels
  ADCchan       DCBmon[4];              // ADC monitor channels for readbacks
  // Data structure signature
  unsigned int  Signature;              // Must be 0xAA55A5A5 for valid data
} DCBswitch;

// Pulse generator internals (ISR driven)
void pulseGenArm(int ch);
void pulseGenTrig(int ch);
void pulseGenPulse(int ch);
void pulseGenWidth(int ch);
bool Restore(void);

// Host command handlers
void SaveSettings(void);
void RestoreSettings(void);
void formatFlashDrive(void);
void bootloader(void);
void softwareReset(void);
void getResetCause(void);
void getTrip(void);
void getCal(void);
void setCal(void);

void setDCBvoltage(void);
void getDCBvoltage(void);
void getDCBreadback(void);
void setDCBpwr(void);
void getDCBpwr(void);

void setPGena(void);
void getPGena(void);
void setPGretrig(void);
void getPGretrig(void);
void setPGarmT(void);
void getPGarmT(void);
void setPGarmL(void);
void getPGarmL(void);
void setPGtrig(void);
void getPGtrig(void);
void setPGtrigL(void);
void getPGtrigL(void);
void setPGskip(void);
void getPGskip(void);
void setPGdly(void);
void getPGdly(void);
void setPGwdth(void);
void getPGwdth(void);
void setPGtrgOut(void);
void getPGtrgOut(void);
void setPGtrhFET(void);
void getPGtrhFET(void);
void setPGoutCh(void);
void getPGoutCh(void);
void setPGvoltage(void);
void getPGvoltage(void);
void setPGnum(void);
void getPGnum(void);
void setPGperiod(void);
void getPGperiod(void);

void setDOUT(void);
void getDIN(void);

void setSW(void);
void getSW(void);
void pulseSW(void);

void setSwitchTrigger(void);
void getSwitchTrigger(void);

void calibrate(void);

void setTWIaddress(void);
void getTWIaddress(void);
void setRPena(void);
void getRPena(void);
void setRPtrig(void);
void getRPtrig(void);
void setRPtrigL(void);
void getRPtrigL(void);
void setRPDCBchan(void);
void getRPDCBchan(void);
void setRPchENA(void);
void getRPchENA(void);
void setRPramp(void);
void getRPramp(void);
void setRPperiod(void);
void getRPperiod(void);
void setRPcycl(void);
void getRPcycl(void);

// Script persistence commands
void saveScript(void);
void restoreScript(void);
void eraseScript(void);
void getScriptSaved(void);
#endif

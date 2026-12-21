#ifndef CONFIG_H
#define CONFIG_H

/*
 * config.h - pin definitions, hardware calibration constants and hard
 * safety clamps for the Arduino Mega 2560 (ATmega2560) fuel-and-spark
 * piggyback ECU (Honda CBR150R K45A, single cylinder, 4-stroke PGM-FI).
 *
 * Target: ATmega2560, 5 V logic, 16 MHz.
 * No auto-blipper, no throttle actuator.
 */

#include <Arduino.h>

// ---------------------------------------------------------------------
// 1. Pin map
// ---------------------------------------------------------------------

// Stock ECU trigger inputs (isolated via PC817 optocouplers, see
// docs/WIRING.md).  On ATmega2560: D2 = INT4, D3 = INT5.
#define PIN_INT0 2          // D2 (INT4 on Mega 2560) fuel injector ground trigger (active LOW)
#define PIN_INT1 3          // D3 (INT5 on Mega 2560) ignition coil trigger

// Driver outputs (active HIGH to MOSFET/IGBT gate, with 10k pull-down to GND).
#define PIN_FUEL_OUT 4      // D4 fuel injector low-side driver (IRLZ44N)
#define PIN_IGN_OUT  5      // D5 ignition coil low-side driver (ISL9V3040P3 IGBT)

// Tuning buttons (active LOW to GND with INPUT_PULLUP).
#define PIN_BTN_UP   6      // D6 UP
#define PIN_BTN_DOWN 7      // D7 DOWN
#define PIN_BTN_MODE 8      // D8 MODE/SAVE

// Left handlebar 22 mm momentary ride mode switch (2-wire to GND, active LOW).
#define PIN_MODE_SWITCH 9   // D9

// microSD SPI (hardware SPI on ATmega2560): CS=D53, MOSI=D51, MISO=D50, SCK=D52
// Overridable via build_flags if using a different SPI pin map.
#ifndef PIN_SD_CS
#define PIN_SD_CS   53
#define PIN_SD_MOSI 51
#define PIN_SD_MISO 50
#define PIN_SD_SCK  52
#endif

// K45A stock sensor taps.
#define PIN_TPS (A0)        // 0-5 V via 1k series + 100 nF to GND
#define PIN_O2  (A2)        // 0-1 V via 10k series + 100 nF to GND
#define PIN_ECT (A3)        // 0-5 V via 10k series + 100 nF to GND

// Battery voltage divider input: 100k top / 22k bottom.
#define PIN_VBAT (A6)

// DIY upshift quickshifter sensor input (switch to GND, external 10k
// pull-up to 5 V, 100 nF noise filter cap).  Read with threshold < 512.
#define PIN_QS (A7)

// Cockpit 16x2 I2C LCD (PCF8574 backpack on hardware I2C: SDA=D20, SCL=D21).
// Overridable via build_flags if using a different board.
#ifndef PIN_LCD_SDA
#define PIN_LCD_SDA 20
#define PIN_LCD_SCL 21
#endif

// Arduino Mega 2560 (ATmega2560) provides full analog + digital I/O on A0..A15
// (defined in Arduino.h as 54..69).

// ---------------------------------------------------------------------
// 2. Hardware calibration constants
// ---------------------------------------------------------------------

// Battery divider: Vout = Vin * Rbot/(Rtop+Rbot)
#define VBAT_R_TOP   100000.0f
#define VBAT_R_BOT    22000.0f
#define VBAT_DIV_FACTOR ((VBAT_R_TOP + VBAT_R_BOT) / VBAT_R_BOT)  // ~5.545

// Quickshifter sensor pull-up (external 10k to 5 V) and filter cap.
#define QS_PULLUP     10000
#define QS_FILTER_CAP 100   // nF

// Quickshifter threshold: active while the analog reading is < 512.
#define QS_THRESHOLD 512

// Sensor divider series resistors (with 100 nF filter caps).
#define SENSOR_SERIES_O2   10000
#define SENSOR_SERIES_VBAT 100000

// Fuel injector driver: IRLZ44N logic-level MOSFET.
#define FUEL_GATE_R    220      // gate series resistor, ohms
#define FUEL_PULLDOWN  10000    // gate pull-down to GND, ohms
#define FUEL_FLYBACK   "1N4007" // flyback/clamp diode across injector (>= 100 V rating)

// Ignition coil driver: ISL9V3040P3 automotive IGBT.
#define IGN_GATE_R     330      // gate series resistor, ohms
#define IGN_PULLDOWN   10000    // gate pull-down to GND, ohms

// Inductive ignition coil dwell limits (microseconds).
#define IGN_DWELL_US           3000UL  // 3.0 ms nominal coil charge dwell
#define IGN_DWELL_LOW_VBAT_US  3600UL  // 3.6 ms dwell when battery < 11.0 V
#define IGN_DWELL_MIN_US       1500UL
#define IGN_DWELL_MAX_US       4500UL
#define IGN_DWELL_HARD_MAX_US  8000UL  // hardware Timer3 safety cutoff during passthrough

// Ignition cycle geometry & anti-kickback / EMI glitch protection.
// Set IGN_DEG_PER_PULSE to 360 for wasted-spark (1 pulse/rev) or 720 for 1 pulse/2 rev.
#define IGN_DEG_PER_PULSE         360UL
#define IGN_PASSTHROUGH_ENTER_RPM 1400U   // enter direct passthrough below 1400 RPM
#define IGN_PASSTHROUGH_EXIT_RPM  1600U   // exit passthrough above 1600 RPM (hysteresis)
#define IGN_MIN_PERIOD_US         4400UL  // reject EMI glitches above ~13,600 RPM

// Injector pulse sanity bounds (microseconds) to reject noise glitches & hydrolock.
// Timer1 prescaler /8 = 0.5 us/tick -> max 32,767 us one-shot.
#define INJ_PULSE_MIN_US         50UL
#define INJ_PULSE_MAX_US      30000UL  // hard safety cutoff if D2 sticks LOW
#define INJ_EXTRA_MAX_US      20000UL  // max tail extension scheduled on Timer1

// Engine stall timeout: zero RPM and turn coil OFF if no ignition pulse for 0.5 s.
#define ENGINE_STALL_TIMEOUT_US 500000UL

// ADC reference: default AVCC = 5.0 V across all analog channels (including 0-1 V O2).
#define ADC_VOLTAGE (5.0f / 1023.0f)

// ---------------------------------------------------------------------
// 3. Ride modes, defaults and hard safety clamps
// ---------------------------------------------------------------------

enum RideMode : uint8_t {
    RIDE_ECO = 0,
    RIDE_STREET,
    RIDE_SPORT,
    RIDE_RACE,
    RIDE_MODE_COUNT
};

struct ModeProfile {
    const char* id;        // "ECO"
    const char* lcdName;   // "ECO" / "STR" / "SPT" / "RCE"
    int8_t fuelPct;        // ECO 0, STREET +6, SPORT +10, RACE +13
    int8_t sparkOffset;    // ECO -2, STREET 0, SPORT +1, RACE +2
    bool qsEnabled;        // Quickshifter cut allowed (false for ECO)
};

static const ModeProfile MODES[RIDE_MODE_COUNT] = {
    { "ECO",   "ECO",   0,  -2,  false },
    { "STR",   "STR",   6,   0,  true  },
    { "SPT",   "SPT",  10,   1,  true  },
    { "RCE",   "RCE",  13,   2,  true  }
};

// Default RPM scaling breakpoints per ride mode
// (Honda CBR150R K45A: ~1400 idle, 11500 redline, 12000 stock limiter).
// Overridden at boot by editable SD_RPM_MAP_PATH ("rpm_map.csv") on the microSD card.
// Each of the 4 ride modes (ECO/STR/SPT/RCE) has its own independent RPM curve (0..100 % scale).
#define RPM_BIN_MAX           16
#define DEFAULT_RPM_BIN_COUNT 7
static const uint16_t DEFAULT_RPM_BINS[DEFAULT_RPM_BIN_COUNT] = {
    2000, 4000, 6000, 8000, 10000, 11500, 12000
};
static const uint8_t DEFAULT_RPM_FUEL_SCALE[RIDE_MODE_COUNT][DEFAULT_RPM_BIN_COUNT] = {
    {  0, 20, 40,  60,  80,  80,  80 },  // ECO: conservative
    {  0, 35, 65,  85, 100, 100, 100 },  // STR: smooth street
    {  0, 50, 80,  95, 100, 100, 100 },  // SPT: brisk mid-range
    { 10, 65, 90, 100, 100, 100, 100 }   // RCE: aggressive ramp
};
static const uint8_t DEFAULT_RPM_SPARK_SCALE[RIDE_MODE_COUNT][DEFAULT_RPM_BIN_COUNT] = {
    { 0, 30, 60,  85, 100,  80,  50 },   // ECO
    { 0, 20, 55,  85, 100,  50,   0 },   // STR (taper to stock at 12000 limiter)
    { 0, 35, 75,  95, 100,  60,   0 },   // SPT
    { 0, 50, 85, 100, 100,  70,   0 }    // RCE
};

// Hard safety clamps.
#define FUEL_MIN_PCT 0
#define FUEL_MAX_PCT 35
#define SPARK_MIN_DEG (-4)
#define SPARK_MAX_DEG 3
#define QS_CUT_MIN_MS 40
#define QS_CUT_MAX_MS 100
#define QS_CUT_DEFAULT_MS 65
#define QS_POST_LOCKOUT_MS 350UL

// Quickshifter cut conditions.
#define QS_RPM_MIN      3500
#define QS_TPS_MIN_PCT  15

// Mode switch safety lock: only switch when lightly loaded.
#define MODE_LOCK_TPS_MAX 10
#define MODE_LOCK_RPM_MAX 2500

// Timing constants.
#define QS_DEBOUNCE_US  20000UL  // 20 ms switch debounce
#define BTN_DEBOUNCE_MS 20UL     // 20 ms button debounce
#define LONG_PRESS_MS   2000UL   // 2 s long press threshold
#define WDT_TIMEOUT     WDTO_500MS

// EEPROM validation header.
#define EE_MAGIC   0xA5
#define EE_VERSION 1

// LCD geometry.
#define LCD_COLS 16
#define LCD_ROWS 2
#define LCD_I2C_ADDR 0x27   // PCF8574 address (0x3F also possible)

// microSD file paths and CSV header.
#define SD_LOG_PATH     "piggyback.csv"
#define SD_CSV_HEADER   "ms,mode,rpm,tps,o2_v,ect_v,vbatt,fuel_pct,spark_deg,qs_active,inj_in_us,inj_out_us,fault"
#define SD_RPM_MAP_PATH "rpm_map.csv"

// Serial CLI baud rate.
#define CLI_BAUD 115200

#endif // CONFIG_H

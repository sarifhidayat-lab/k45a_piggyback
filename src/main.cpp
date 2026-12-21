/*
 * main.cpp - Arduino Mega 2560 (ATmega2560) fuel-and-spark piggyback ECU
 *             with a clutchless upshift quickshifter.
 *
 * Target: Arduino Mega 2560 (ATmega2560, 5 V logic, 16 MHz).
 * Single cylinder, 4-stroke PGM-FI, 12 V inductive coil,
 * high impedance injector (Honda CBR150R K45A).
 *
 * Features:
 *   - Non-blocking interrupt fuel / spark / quickshifter cut handling
 *   - 4 ride modes (ECO/STREET/SPORT/RACE) persisted in EEPROM with checksum
 *   - Flicker-free cockpit 16x2 I2C LCD menu (no clear() in loop())
 *   - microSD CSV logger (10 Hz, flush every 2000 ms, auto CSV header)
 *   - USB Serial CLI (115200 baud): DUMP / SET / SETQS / SAVE / HELP
 *   - ATmega2560 hardware watchdog (500 ms)
 *   - No auto-blipper, no throttle actuator.
 */

#include <Arduino.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <EEPROM.h>
#include <LiquidCrystal_I2C.h>
#include <SdFat.h>
#include "config.h"
#include <string.h>
#include <stdio.h>

// Cockpit 16x2 I2C LCD (PCF8574, address 0x27 / 0x3F).
LiquidCrystal_I2C lcd(LCD_I2C_ADDR, LCD_COLS, LCD_ROWS);

// ---------------------------------------------------------------------
// EEPROM layout (header + 4 ride mode profiles + qsCutMs + checksum)
//   0        : magic (EE_MAGIC)
//   1        : version (EE_VERSION)
//   2        : mode index (0..3)
//   3..6     : fuelPct per mode (int8_t x4)
//   7..10    : sparkOffset per mode (int8_t x4)
//   11..12   : qsCutMs (uint16_t, little-endian)
//   13       : XOR checksum of bytes 0..12
// ---------------------------------------------------------------------
#define EE_MAGIC_OFF   0
#define EE_VER_OFF     1
#define EE_MODE_OFF    2
#define EE_FUEL_OFF    3
#define EE_SPARK_OFF   7
#define EE_QS_OFF     11
#define EE_CSUM_OFF   13

// ---------------------------------------------------------------------
// Runtime configuration (per mode, editable at runtime)
// ---------------------------------------------------------------------
static uint8_t  g_modeIdx = RIDE_STREET;
static int8_t   g_modeFuel[RIDE_MODE_COUNT];
static int8_t   g_modeSpark[RIDE_MODE_COUNT];
static uint16_t g_modeQsCut = QS_CUT_DEFAULT_MS;

// Runtime per-mode RPM scaling tables (loaded from microSD "rpm_map.csv")
static uint8_t  g_rpmBinCount[RIDE_MODE_COUNT];
static uint16_t g_rpmBins[RIDE_MODE_COUNT][RPM_BIN_MAX];
static uint8_t  g_rpmFuelScale[RIDE_MODE_COUNT][RPM_BIN_MAX];
static uint8_t  g_rpmSparkScale[RIDE_MODE_COUNT][RPM_BIN_MAX];
static bool     g_rpmMapFromSd[RIDE_MODE_COUNT];

// LCD edit mode (cycled by D8 MODE/SAVE)
static bool    g_editMode = false;
static uint8_t g_editParam = 0;   // 0 = Fuel %, 1 = Spark deg, 2 = QS Cut ms

// ---------------------------------------------------------------------
// Live sensor cache (updated in loop)
// ---------------------------------------------------------------------
static uint16_t g_rpm = 0;
static uint8_t  g_tps = 0;      // percent (0..100)
static float    g_o2V = 0.0f;   // volts (0..1)
static float    g_ectV = 0.0f;  // volts (0..5)
static float    g_vbat = 0.0f;  // volts (6..15)
static bool     g_ectFault = false;
static bool     g_lowBatt = false;

// ---------------------------------------------------------------------
// ISR shared state (volatile; read/written atomically across loop & ISRs)
// ---------------------------------------------------------------------
static volatile bool     g_fuelEdgeCame        = false;
static volatile uint32_t g_fuelEdgeUs          = 0;
static volatile uint32_t g_lastInjInUs         = 0;
static volatile uint32_t g_lastInjOutUs        = 0;

static volatile uint32_t g_lastIgnUs           = 0;
static volatile uint32_t g_lastPeriodUs        = 0;

// Pre-computed live trim & safety cache (written in loop, read in ISRs)
static volatile uint16_t g_liveFuelExtraX10000 = 0;      // 0..3500 (0.00..35.00%)
static volatile int16_t  g_liveSparkDegX100    = 0;      // -400..+300 (-4.00..+3.00 deg)
static volatile uint16_t g_liveDwellUs         = IGN_DWELL_US;
static volatile bool     g_ignPassthrough      = true;   // true below IGN_PASSTHROUGH_RPM

// Quickshifter cut state (g_qsCutActive is read by Timer3 / INT5 ISRs)
static volatile bool g_qsCutActive    = false;
static uint32_t      g_qsCutEndMs     = 0;
static uint32_t      g_qsLockoutUntil = 0;
static bool          g_qsArmed        = true;

// Quickshifter switch debounce state
static bool     g_qsRawLow      = false;
static uint32_t g_qsRawChangeMs = 0;

// microSD logger state
static SdFat    gSdVolume;
static File     gLogFile;
static bool     g_sdReady     = false;
static bool     g_logFileOpen = false;
static uint32_t g_lastLogMs   = 0;
static uint32_t g_lastFlushMs = 0;
static uint32_t g_logRows     = 0;

// USB Serial CLI buffer
static char    gCmdBuf[64];
static uint8_t gCmdLen = 0;

// Debounced button helper (all buttons are active LOW with INPUT_PULLUP)
struct DebouncedBtn {
    bool     raw;
    bool     stable;
    uint32_t changedMs;
    bool     pressedEdge;
    bool     releasedEdge;
    uint32_t pressStartMs;
    bool     longFired;
};

static DebouncedBtn g_btnUp   = { false, false, 0, false, false, 0, false };
static DebouncedBtn g_btnDown = { false, false, 0, false, false, 0, false };
static DebouncedBtn g_btnMode = { false, false, 0, false, false, 0, false };
static DebouncedBtn g_btnSw   = { false, false, 0, false, false, 0, false };

// ---------------------------------------------------------------------
// Rollover-safe time helpers
// ---------------------------------------------------------------------
static inline bool timeReached(uint32_t now, uint32_t target) {
    return (int32_t)(now - target) >= 0;
}

// ---------------------------------------------------------------------
// Accessors, RPM scaling and hard safety clamps
// ---------------------------------------------------------------------
static int8_t curFuelPct()     { return g_modeFuel[g_modeIdx]; }
static int8_t curSparkOffset() { return g_modeSpark[g_modeIdx]; }

static int8_t clampFuel(int32_t v) {
    if (v < FUEL_MIN_PCT) return (int8_t)FUEL_MIN_PCT;
    if (v > FUEL_MAX_PCT) return (int8_t)FUEL_MAX_PCT;
    return (int8_t)v;
}

static int8_t clampSparkOffset(int32_t v) {
    if (v < SPARK_MIN_DEG) return (int8_t)SPARK_MIN_DEG;
    if (v > SPARK_MAX_DEG) return (int8_t)SPARK_MAX_DEG;
    return (int8_t)v;
}

static uint16_t clampQsCutMs(int32_t v) {
    if (v < QS_CUT_MIN_MS) return (uint16_t)QS_CUT_MIN_MS;
    if (v > QS_CUT_MAX_MS) return (uint16_t)QS_CUT_MAX_MS;
    return (uint16_t)v;
}

static void loadDefaultRpmMapForMode(uint8_t mode) {
    if (mode >= RIDE_MODE_COUNT) return;
    g_rpmBinCount[mode] = DEFAULT_RPM_BIN_COUNT;
    for (uint8_t i = 0; i < DEFAULT_RPM_BIN_COUNT; i++) {
        g_rpmBins[mode][i]       = DEFAULT_RPM_BINS[i];
        g_rpmFuelScale[mode][i]  = DEFAULT_RPM_FUEL_SCALE[mode][i];
        g_rpmSparkScale[mode][i] = DEFAULT_RPM_SPARK_SCALE[mode][i];
    }
    g_rpmMapFromSd[mode] = false;
}

static void loadDefaultRpmMap() {
    for (uint8_t m = 0; m < RIDE_MODE_COUNT; m++) {
        loadDefaultRpmMapForMode(m);
    }
}

// Linearly interpolate a 0..100 % scale factor from the active mode's RPM table.
static uint8_t rpmScalePct(uint8_t mode, uint16_t rpm, const uint8_t* scaleTable) {
    uint8_t count = g_rpmBinCount[mode];
    if (count == 0) return 0;
    const uint16_t* bins = g_rpmBins[mode];
    if (rpm <= bins[0]) return scaleTable[0];
    uint8_t last = (uint8_t)(count - 1);
    if (rpm >= bins[last]) return scaleTable[last];
    for (uint8_t i = 0; i < last; i++) {
        if (rpm < bins[i + 1]) {
            int32_t span = (int32_t)bins[i + 1] - (int32_t)bins[i];
            if (span <= 0) return scaleTable[i];
            int32_t pos  = (int32_t)rpm - (int32_t)bins[i];
            int32_t ds   = (int32_t)scaleTable[i + 1] - (int32_t)scaleTable[i];
            int32_t num  = ds * pos + (ds >= 0 ? (span / 2) : -(span / 2));
            return (uint8_t)((int32_t)scaleTable[i] + num / span);
        }
    }
    return scaleTable[last];
}

static int8_t effectiveFuelPct(uint16_t rpm) {
    int32_t base  = (int32_t)curFuelPct();
    int32_t scale = (int32_t)rpmScalePct(g_modeIdx, rpm, g_rpmFuelScale[g_modeIdx]);
    int32_t prod  = base * scale;
    int32_t val   = (prod >= 0) ? ((prod + 50) / 100) : ((prod - 50) / 100);
    return clampFuel(val);
}

static int8_t effectiveSparkOffset(uint16_t rpm) {
    int32_t base  = (int32_t)curSparkOffset();
    int32_t scale = (int32_t)rpmScalePct(g_modeIdx, rpm, g_rpmSparkScale[g_modeIdx]);
    int32_t prod  = base * scale;
    int32_t val   = (prod >= 0) ? ((prod + 50) / 100) : ((prod - 50) / 100);
    if (g_ectFault && val > 0) val = 0;  // safety: no spark advance on ECT fault
    return clampSparkOffset(val);
}

// Mode switch safety lock: only apply a mode switch when
// TPS < 10% OR RPM < 2500.
static bool modeSwitchAllowed() {
    return (g_tps < MODE_LOCK_TPS_MAX) || (g_rpm < MODE_LOCK_RPM_MAX);
}

// Enforce all hard safety clamps across all modes.
static void enforceHardSafety() {
    if (g_modeIdx >= RIDE_MODE_COUNT) g_modeIdx = RIDE_STREET;
    for (uint8_t i = 0; i < RIDE_MODE_COUNT; i++) {
        g_modeFuel[i]  = clampFuel(g_modeFuel[i]);
        g_modeSpark[i] = clampSparkOffset(g_modeSpark[i]);
    }
    g_modeQsCut = clampQsCutMs(g_modeQsCut);
}

static void loadDefaults() {
    g_modeIdx = RIDE_STREET;
    for (uint8_t i = 0; i < RIDE_MODE_COUNT; i++) {
        g_modeFuel[i]  = MODES[i].fuelPct;
        g_modeSpark[i] = MODES[i].sparkOffset;
    }
    g_modeQsCut = QS_CUT_DEFAULT_MS;
}

static void cycleMode() {
    if (!modeSwitchAllowed()) return;
    g_modeIdx = (uint8_t)((g_modeIdx + 1) % RIDE_MODE_COUNT);
}

static void emergencyModeSwitch() {
    if (!modeSwitchAllowed()) return;
    g_modeIdx = RIDE_STREET;
}

// ---------------------------------------------------------------------
// EEPROM persistence with magic, version, and XOR checksum
// ---------------------------------------------------------------------
static uint8_t computeEepromChecksum(const uint8_t* buf, uint8_t len) {
    uint8_t csum = 0x5A;
    for (uint8_t i = 0; i < len; i++) csum ^= buf[i];
    return csum;
}

static void saveEeprom() {
    uint8_t raw[EE_CSUM_OFF];
    raw[EE_MAGIC_OFF] = EE_MAGIC;
    raw[EE_VER_OFF]   = EE_VERSION;
    raw[EE_MODE_OFF]  = g_modeIdx;
    for (uint8_t i = 0; i < RIDE_MODE_COUNT; i++) {
        raw[EE_FUEL_OFF + i]  = (uint8_t)g_modeFuel[i];
        raw[EE_SPARK_OFF + i] = (uint8_t)g_modeSpark[i];
    }
    raw[EE_QS_OFF]     = (uint8_t)(g_modeQsCut & 0xFF);
    raw[EE_QS_OFF + 1] = (uint8_t)((g_modeQsCut >> 8) & 0xFF);

    uint8_t csum = computeEepromChecksum(raw, EE_CSUM_OFF);
    for (uint8_t i = 0; i < EE_CSUM_OFF; i++) {
        EEPROM.update(i, raw[i]);
        wdt_reset();
    }
    EEPROM.update(EE_CSUM_OFF, csum);
    wdt_reset();
}

static void loadEeprom() {
    uint8_t raw[EE_CSUM_OFF];
    for (uint8_t i = 0; i < EE_CSUM_OFF; i++) {
        raw[i] = EEPROM.read(i);
    }
    uint8_t storedCsum = EEPROM.read(EE_CSUM_OFF);
    uint8_t calcCsum   = computeEepromChecksum(raw, EE_CSUM_OFF);

    if (raw[EE_MAGIC_OFF] != EE_MAGIC ||
        raw[EE_VER_OFF]   != EE_VERSION ||
        storedCsum        != calcCsum) {
        loadDefaults();
        return;
    }

    g_modeIdx = (raw[EE_MODE_OFF] < RIDE_MODE_COUNT) ? raw[EE_MODE_OFF] : RIDE_STREET;
    for (uint8_t i = 0; i < RIDE_MODE_COUNT; i++) {
        g_modeFuel[i]  = clampFuel((int8_t)raw[EE_FUEL_OFF + i]);
        g_modeSpark[i] = clampSparkOffset((int8_t)raw[EE_SPARK_OFF + i]);
    }
    uint16_t q = (uint16_t)raw[EE_QS_OFF] | ((uint16_t)raw[EE_QS_OFF + 1] << 8);
    g_modeQsCut = clampQsCutMs((int32_t)q);
}

// ---------------------------------------------------------------------
// Sensor sampling
// ---------------------------------------------------------------------
static void updateSensors() {
    int tpsRaw = analogRead(PIN_TPS);
    g_tps = (uint8_t)(((uint32_t)tpsRaw * 100UL) / 1023UL);  // 0..100 %

    int o2Raw = analogRead(PIN_O2);
    g_o2V = (float)o2Raw * ADC_VOLTAGE;                      // 0..1 V on 5 V ADC ref
    if (g_o2V > 1.2f) g_o2V = 1.2f;

    int ectRaw = analogRead(PIN_ECT);
    g_ectV = (float)ectRaw * ADC_VOLTAGE;                    // 0..5 V tap
    g_ectFault = (ectRaw <= 1 || ectRaw >= 1022);            // open/short sensor fault
    if (g_ectV > 5.0f) g_ectV = 5.0f;

    int vbRaw = analogRead(PIN_VBAT);
    g_vbat = (float)vbRaw * ADC_VOLTAGE * VBAT_DIV_FACTOR;   // battery voltage
    g_lowBatt = (g_vbat < 11.0f);
}

// O2 status characters for the LCD: L = lean, S = stoichiometric, R = rich.
static char o2Status() {
    if (g_o2V < 0.45f) return 'L';
    if (g_o2V > 0.60f) return 'R';
    return 'S';
}

// ---------------------------------------------------------------------
// Fast direct port helpers & Hardware Timer1 / Timer3 (ATmega2560)
//   Timer1 (/8, 0.5 us/tick): D4 fuel injector tail-extension & safety cutoff
//   Timer3 (/64, 4.0 us/tick): D5 ignition dwell start (COMPA) & spark fire (COMPB)
// Because cutoffs execute in hardware timer ISRs, LCD/SD/EEPROM I/O in
// loop() can NEVER stretch dwell or flood the injector.
// ---------------------------------------------------------------------
static inline void fuelOutHigh() {
#if defined(__AVR_ATmega2560__)
    PORTG |= _BV(PG5);   // D4 = PG5
#else
    digitalWrite(PIN_FUEL_OUT, HIGH);
#endif
}

static inline void fuelOutLow() {
#if defined(__AVR_ATmega2560__)
    PORTG &= ~_BV(PG5);  // D4 = PG5
#else
    digitalWrite(PIN_FUEL_OUT, LOW);
#endif
}

static inline void ignOutHigh() {
#if defined(__AVR_ATmega2560__)
    PORTE |= _BV(PE3);   // D5 = PE3
#else
    digitalWrite(PIN_IGN_OUT, HIGH);
#endif
}

static inline void ignOutLow() {
#if defined(__AVR_ATmega2560__)
    PORTE &= ~_BV(PE3);  // D5 = PE3
#else
    digitalWrite(PIN_IGN_OUT, LOW);
#endif
}

static void initHardwareTimers() {
    noInterrupts();
    // Timer1: Normal mode, prescaler /8 (0.5 us/tick, max 32.7 ms one-shot).
    TCCR1A = 0;
    TCCR1B = _BV(CS11);
    TCNT1  = 0;
    TIMSK1 = 0;
    TIFR1  = _BV(OCF1A);

    // Timer3: Normal mode, prescaler /64 (4.0 us/tick, max 262.1 ms one-shot).
    TCCR3A = 0;
    TCCR3B = _BV(CS31) | _BV(CS30);
    TCNT3  = 0;
    TIMSK3 = 0;
    TIFR3  = _BV(OCF3A) | _BV(OCF3B);
    interrupts();
}

// Timer1 Compare A: exact hardware cutoff for D4 fuel injector.
ISR(TIMER1_COMPA_vect) {
    TIMSK1 &= ~_BV(OCIE1A);
    fuelOutLow();
}

// Timer3 Compare A: exact hardware dwell start for D5 ignition coil.
ISR(TIMER3_COMPA_vect) {
    TIMSK3 &= ~_BV(OCIE3A);
    if (!g_qsCutActive) {
        ignOutHigh();
    }
}

// Timer3 Compare B: exact hardware spark fire (coil OFF) for D5.
ISR(TIMER3_COMPB_vect) {
    TIMSK3 &= ~_BV(OCIE3B);
    ignOutLow();
}

// ---------------------------------------------------------------------
// External Interrupts:
//   D2 (INT4) = stock ECU fuel injector ground trigger (PC817 #1, active LOW)
//   D3 (INT5) = stock ECU ignition coil trigger (PC817 #2, active LOW dwell)
// ---------------------------------------------------------------------

// Instant passthrough + tail extension for fuel injector (0 us phase lag).
void isrFuelChange() {
    uint32_t now = micros();
#if defined(__AVR_ATmega2560__)
    bool active = !(PINE & _BV(PE4));  // D2 = PE4 on ATmega2560
#else
    bool active = (digitalRead(PIN_INT0) == LOW);
#endif
    if (active) {
        // Stock ECU started injection -> open D4 immediately (0 phase lag).
        TIMSK1 &= ~_BV(OCIE1A);
        fuelOutHigh();
        g_fuelEdgeUs   = now;
        g_fuelEdgeCame = true;
        // Hardware safety cutoff if D2 sticks LOW (prevents hydrolock).
        OCR1A  = TCNT1 + (uint16_t)(INJ_PULSE_MAX_US * 2UL);
        TIFR1  = _BV(OCF1A);
        TIMSK1 |= _BV(OCIE1A);
    } else if (g_fuelEdgeCame) {
        uint32_t t_in = now - g_fuelEdgeUs;
        g_fuelEdgeCame = false;
        TIMSK1 &= ~_BV(OCIE1A);

        if (t_in < INJ_PULSE_MIN_US || t_in > INJ_PULSE_MAX_US) {
            fuelOutLow();
            return;
        }

        uint16_t extraX10000 = g_liveFuelExtraX10000;
        uint32_t t_extra = (uint32_t)(((uint64_t)t_in * (uint64_t)extraX10000 + 5000ULL) / 10000ULL);
        if (t_extra > INJ_EXTRA_MAX_US) t_extra = INJ_EXTRA_MAX_US;

        g_lastInjInUs  = t_in;
        g_lastInjOutUs = t_in + t_extra;

        if (t_extra < 15UL) {
            // ECO (0%) or idle (0% scale): close immediately with stock ECU.
            fuelOutLow();
        } else {
            // Schedule exact hardware tail extension on Timer1 (0.5 us/tick).
            OCR1A  = TCNT1 + (uint16_t)(t_extra * 2UL);
            TIFR1  = _BV(OCF1A);
            TIMSK1 |= _BV(OCIE1A);
        }
    } else {
        // Defensive: ensure D4 is closed on an unpaired RISING edge.
        TIMSK1 &= ~_BV(OCIE1A);
        fuelOutLow();
    }
}

// Ignition ISR:
//   - Below passthrough RPM (cranking/idle) OR when sparkOffset <= 0 (0 deg / retard):
//     mirrors stock dwell directly on FALLING (with 8 ms Timer3 safety cutoff), and on
//     RISING either fires immediately (0 deg / passthrough) or delays fire by |deltaUs|
//     via Timer3 COMPB (retard).  Zero prediction error and zero next-cycle overlap!
//   - Above passthrough RPM when sparkOffset > 0 (advance):
//     fireDelayUs = period - |deltaUs| < period, so Timer3 COMPA (dwell start) and
//     COMPB (spark fire) always complete cleanly before the next stock RISING edge.
void isrIgnChange() {
    uint32_t now = micros();
#if defined(__AVR_ATmega2560__)
    bool dwellActive = !(PINE & _BV(PE5));  // D3 = PE5 on ATmega2560
#else
    bool dwellActive = (digitalRead(PIN_INT1) == LOW);
#endif

    int16_t sparkDegX100 = g_liveSparkDegX100;
    bool directOrRetard  = g_ignPassthrough || (sparkDegX100 <= 0);

    if (dwellActive) {
        // FALLING edge on D3 = stock ECU started coil dwell.
        if (directOrRetard && !g_qsCutActive) {
            TIMSK3 &= ~(_BV(OCIE3A) | _BV(OCIE3B));
            ignOutHigh();
            // Hardware safety cutoff in case engine stalls while D3 is LOW.
            OCR3B  = TCNT3 + (uint16_t)(IGN_DWELL_HARD_MAX_US >> 2);
            TIFR3  = _BV(OCF3B);
            TIMSK3 |= _BV(OCIE3B);
        }
        return;
    }

    // RISING edge on D3 = stock ECU spark fire instant.
    uint32_t period = 0;
    bool validPeriod = false;
    if (g_lastIgnUs != 0) {
        period = now - g_lastIgnUs;
        if (period < IGN_MIN_PERIOD_US) {
            // Reject EMI noise glitches above ~13,600 RPM.
            return;
        }
        g_lastPeriodUs = period;
        validPeriod    = true;
    }
    g_lastIgnUs = now;

    if (g_qsCutActive) {
        TIMSK3 &= ~(_BV(OCIE3A) | _BV(OCIE3B));
        ignOutLow();
        return;
    }

    if (directOrRetard) {
        // Passthrough (cranking/0 deg) or Retard (sparkDegX100 < 0).
        if (g_ignPassthrough || sparkDegX100 == 0 || !validPeriod) {
            TIMSK3 &= ~(_BV(OCIE3A) | _BV(OCIE3B));
            ignOutLow();
            return;
        }
        // Retard: delay coil turn-off by retardUs (always << period, max ~4 deg).
        uint32_t retardUs = (uint32_t)(((uint64_t)(-(int32_t)sparkDegX100) * (uint64_t)period) /
                                        ((uint64_t)IGN_DEG_PER_PULSE * 100ULL));
        if (retardUs < 16UL) {
            TIMSK3 &= ~(_BV(OCIE3A) | _BV(OCIE3B));
            ignOutLow();
        } else {
            if (retardUs > 2000UL) retardUs = 2000UL;  // cap max retard delay for coil safety
            TIMSK3 &= ~_BV(OCIE3A);
            OCR3B  = TCNT3 + (uint16_t)(retardUs >> 2);
            TIFR3  = _BV(OCF3B);
            TIMSK3 |= _BV(OCIE3B);
        }
        return;
    }

    // Advance mode (sparkDegX100 > 0, above passthrough RPM):
    // Defensive: ensure coil is OFF before scheduling the next cycle.
    TIMSK3 &= ~(_BV(OCIE3A) | _BV(OCIE3B));
    ignOutLow();

    if (!validPeriod) return;

    uint32_t advanceUs = (uint32_t)(((uint64_t)sparkDegX100 * (uint64_t)period) /
                                     ((uint64_t)IGN_DEG_PER_PULSE * 100ULL));

    uint32_t dwellUs = (uint32_t)g_liveDwellUs;
    uint32_t maxDutyDwell = period / 3UL;
    if (dwellUs > maxDutyDwell)     dwellUs = maxDutyDwell;
    if (dwellUs > IGN_DWELL_MAX_US) dwellUs = IGN_DWELL_MAX_US;
    if (dwellUs < IGN_DWELL_MIN_US && maxDutyDwell >= IGN_DWELL_MIN_US) {
        dwellUs = IGN_DWELL_MIN_US;
    }

    if (period <= advanceUs + dwellUs + 200UL) return;
    uint32_t fireDelayUs  = period - advanceUs;
    if (fireDelayUs > 250000UL) return;
    uint32_t dwellDelayUs = fireDelayUs - dwellUs;

    uint16_t t0 = TCNT3;
    OCR3A = t0 + (uint16_t)(dwellDelayUs >> 2);
    OCR3B = t0 + (uint16_t)(fireDelayUs >> 2);
    TIFR3 = _BV(OCF3A) | _BV(OCF3B);
    TIMSK3 |= _BV(OCIE3A) | _BV(OCIE3B);
}

// ---------------------------------------------------------------------
// Loop-side engine telemetry, stall guard, and atomic ISR trim cache
// ---------------------------------------------------------------------
static void updateEngineTimingCache() {
    uint32_t lastIgnUs = 0;
    uint32_t periodUs  = 0;

    noInterrupts();
    lastIgnUs = g_lastIgnUs;
    periodUs  = g_lastPeriodUs;
    interrupts();

    uint32_t now = micros();

    // Zero RPM & force both outputs OFF if the engine has stalled / stopped.
    if (lastIgnUs == 0 || (now - lastIgnUs) > ENGINE_STALL_TIMEOUT_US) {
        g_rpm = 0;
        noInterrupts();
        TIMSK1 &= ~_BV(OCIE1A);
        fuelOutLow();
        TIMSK3 &= ~(_BV(OCIE3A) | _BV(OCIE3B));
        ignOutLow();
        g_lastPeriodUs        = 0;
        g_lastInjInUs         = 0;
        g_lastInjOutUs        = 0;
        g_ignPassthrough      = true;
        g_liveFuelExtraX10000 = 0;
        g_liveSparkDegX100    = 0;
        interrupts();
        return;
    }

    if (periodUs > 0) {
        // RPM = (60,000,000 * (IGN_DEG_PER_PULSE / 360)) / periodUs
        uint32_t rpmCalc = (60000000UL * (IGN_DEG_PER_PULSE / 360UL)) / periodUs;
        g_rpm = (rpmCalc > 65535UL) ? 65535U : (uint16_t)rpmCalc;
    }

    int32_t fBase = (int32_t)curFuelPct();
    if (fBase < 0) fBase = 0;
    uint16_t fuelExtra = (uint16_t)(fBase * (int32_t)rpmScalePct(g_modeIdx, g_rpm, g_rpmFuelScale[g_modeIdx]));

    int32_t sBase = (int32_t)curSparkOffset();
    int16_t sparkDegX100 = (int16_t)(sBase * (int32_t)rpmScalePct(g_modeIdx, g_rpm, g_rpmSparkScale[g_modeIdx]));
    // Safety: disable spark advance if ECT sensor reports a fault.
    if (g_ectFault && sparkDegX100 > 0) {
        sparkDegX100 = 0;
    }

    uint16_t dwellUs = g_lowBatt ? (uint16_t)IGN_DWELL_LOW_VBAT_US : (uint16_t)IGN_DWELL_US;

    // Hysteresis around passthrough RPM to avoid chatter near idle.
    bool passthrough = g_ignPassthrough;
    if (passthrough && g_rpm >= IGN_PASSTHROUGH_EXIT_RPM) {
        passthrough = false;
    } else if (!passthrough && g_rpm <= IGN_PASSTHROUGH_ENTER_RPM) {
        passthrough = true;
    }

    noInterrupts();
    g_liveFuelExtraX10000 = fuelExtra;
    g_liveSparkDegX100    = sparkDegX100;
    g_liveDwellUs         = dwellUs;
    g_ignPassthrough      = passthrough;
    interrupts();
}

// ---------------------------------------------------------------------
// Quickshifter (A7) handling
// ---------------------------------------------------------------------
static bool qsRead() {
    int raw = analogRead(PIN_QS);
    return (raw < QS_THRESHOLD);
}

static bool qsCutAllowed() {
    if (g_modeIdx == RIDE_ECO) return false;      // quickshifter disabled in ECO
    if (!MODES[g_modeIdx].qsEnabled) return false;
    if (g_rpm <= QS_RPM_MIN) return false;
    if (g_tps <= QS_TPS_MIN_PCT) return false;
    return true;
}

static void startQsCut(uint32_t nowMs) {
    noInterrupts();
    g_qsCutActive = true;
    TIMSK3 &= ~(_BV(OCIE3A) | _BV(OCIE3B));
    ignOutLow();
    interrupts();

    g_qsCutEndMs     = nowMs + (uint32_t)g_modeQsCut;
    g_qsArmed        = false;
    g_qsLockoutUntil = g_qsCutEndMs + QS_POST_LOCKOUT_MS;
}

static void updateQsSwitch(uint32_t nowMs) {
    bool low = qsRead();
    if (low != g_qsRawLow) {
        g_qsRawLow      = low;
        g_qsRawChangeMs = nowMs;
    }
    bool stableLow  = g_qsRawLow && ((nowMs - g_qsRawChangeMs) >= (QS_DEBOUNCE_US / 1000UL));
    bool stableHigh = !g_qsRawLow && ((nowMs - g_qsRawChangeMs) >= (QS_DEBOUNCE_US / 1000UL));

    // Re-arm only after the switch has stably released AND the lockout elapsed.
    if (stableHigh && !g_qsArmed && !g_qsCutActive) {
        if (timeReached(nowMs, g_qsLockoutUntil)) g_qsArmed = true;
    }
    // Cut only on a stable (debounced) down transition while armed.
    if (stableLow && g_qsArmed && !g_qsCutActive) {
        if (qsCutAllowed()) startQsCut(nowMs);
    }
    if (g_qsCutActive) {
        if (timeReached(nowMs, g_qsCutEndMs)) {
            g_qsCutActive    = false;
            g_qsLockoutUntil = nowMs + QS_POST_LOCKOUT_MS;
            g_qsArmed        = false;
        }
    }
}

// ---------------------------------------------------------------------
// LCD rendering (flicker-free: setCursor + padded spaces, never clear())
// ---------------------------------------------------------------------
static char* appendStr(char* p, const char* s) {
    while (*s) *p++ = *s++;
    return p;
}

static char* appendU32(char* p, uint32_t v) {
    char tmp[10];
    uint8_t n = 0;
    do { tmp[n++] = (char)('0' + (v % 10)); v /= 10; } while (v);
    while (n) *p++ = tmp[--n];
    return p;
}

static char* appendSigned(char* p, int32_t v) {
    if (v < 0) {
        *p++ = '-';
        return appendU32(p, (uint32_t)(-v));
    }
    *p++ = '+';
    return appendU32(p, (uint32_t)v);
}

static void lcdLine(uint8_t row, const char* text) {
    lcd.setCursor(0, row);
    bool ended = false;
    for (uint8_t i = 0; i < LCD_COLS; i++) {
        char c = ' ';
        if (!ended) {
            if (text[i] == '\0') ended = true;
            else c = text[i];
        }
        lcd.print(c);
    }
}

// Line 1 (<=16 cols): "STR 10500 T100%" (max 15 chars)
static void buildLine1(char* buf) {
    char* p = buf;
    p = appendStr(p, MODES[g_modeIdx].lcdName);
    *p++ = ' ';
    p = appendU32(p, g_rpm);
    p = appendStr(p, " T");
    p = appendU32(p, g_tps);
    *p++ = '%';
    *p = '\0';
}

// Line 2 (<=16 cols):
//   Normal: "F:+6% S:+0 O:S" (plus '!' if ECT fault or low battery)
//   Edit:   ">FUEL: +6%" / ">SPARK: +0d" / ">QSCUT: 65ms"
static void buildLine2(char* buf) {
    char* p = buf;
    if (g_editMode) {
        if (g_editParam == 0) {
            p = appendStr(p, ">FUEL: ");
            p = appendSigned(p, curFuelPct());
            *p++ = '%';
        } else if (g_editParam == 1) {
            p = appendStr(p, ">SPARK: ");
            p = appendSigned(p, curSparkOffset());
            *p++ = 'd';
        } else {
            p = appendStr(p, ">QSCUT: ");
            p = appendU32(p, g_modeQsCut);
            p = appendStr(p, "ms");
        }
    } else {
        p = appendStr(p, "F:");
        p = appendSigned(p, effectiveFuelPct(g_rpm));
        p = appendStr(p, "% S:");
        p = appendSigned(p, effectiveSparkOffset(g_rpm));
        p = appendStr(p, " O:");
        *p++ = o2Status();
        if (g_ectFault || g_lowBatt) {
            *p++ = '!';
        }
    }
    *p = '\0';
}

static void updateLcd() {
    char line1[24];
    char line2[24];
    buildLine1(line1);
    buildLine2(line2);
    lcdLine(0, line1);
    lcdLine(1, line2);
}

// ---------------------------------------------------------------------
// Edit mode adjustments (D6 UP / D7 DOWN in edit mode)
// D8 MODE/SAVE short press cycles: Normal -> Fuel -> Spark -> QS -> Normal
// ---------------------------------------------------------------------
static void editParamUp() {
    if (g_editParam == 0) {
        g_modeFuel[g_modeIdx] = clampFuel((int32_t)g_modeFuel[g_modeIdx] + 1);
    } else if (g_editParam == 1) {
        g_modeSpark[g_modeIdx] = clampSparkOffset((int32_t)g_modeSpark[g_modeIdx] + 1);
    } else {
        g_modeQsCut = clampQsCutMs((int32_t)g_modeQsCut + 5);
    }
}

static void editParamDown() {
    if (g_editParam == 0) {
        g_modeFuel[g_modeIdx] = clampFuel((int32_t)g_modeFuel[g_modeIdx] - 1);
    } else if (g_editParam == 1) {
        g_modeSpark[g_modeIdx] = clampSparkOffset((int32_t)g_modeSpark[g_modeIdx] - 1);
    } else {
        g_modeQsCut = clampQsCutMs((int32_t)g_modeQsCut - 5);
    }
}

// ---------------------------------------------------------------------
// Button handling (active LOW with 20 ms software debounce)
// D6 UP, D7 DOWN, D8 MODE/SAVE, D9 handlebar ride mode switch
// ---------------------------------------------------------------------
static void pollButton(DebouncedBtn& b, uint8_t pin, uint32_t nowMs) {
    bool reading = (digitalRead(pin) == LOW);
    b.pressedEdge  = false;
    b.releasedEdge = false;

    if (reading != b.raw) {
        b.raw       = reading;
        b.changedMs = nowMs;
    }

    if ((nowMs - b.changedMs) >= BTN_DEBOUNCE_MS && reading != b.stable) {
        b.stable = reading;
        if (b.stable) {
            b.pressedEdge  = true;
            b.pressStartMs = nowMs;
            b.longFired    = false;
        } else {
            b.releasedEdge = true;
        }
    }
}

static void updateButtons(uint32_t nowMs) {
    pollButton(g_btnUp,   PIN_BTN_UP,      nowMs);
    pollButton(g_btnDown, PIN_BTN_DOWN,    nowMs);
    pollButton(g_btnMode, PIN_BTN_MODE,    nowMs);
    pollButton(g_btnSw,   PIN_MODE_SWITCH, nowMs);

    // D8 MODE/SAVE: short press cycles edit parameter; long press (>= 2 s) saves EEPROM.
    if (g_btnMode.stable && !g_btnMode.longFired &&
        (nowMs - g_btnMode.pressStartMs) >= LONG_PRESS_MS) {
        g_btnMode.longFired = true;
        saveEeprom();
        g_editMode = false;
    }
    if (g_btnMode.releasedEdge && !g_btnMode.longFired) {
        if (!g_editMode) {
            g_editMode  = true;
            g_editParam = 0;
        } else if (g_editParam < 2) {
            g_editParam++;
        } else {
            g_editMode  = false;
            g_editParam = 0;
        }
    }

    // D9 left handlebar 22 mm momentary ride mode switch.
    // Short press cycles mode; long press (>= 2 s) switches once to STREET.
    if (g_btnSw.stable && !g_btnSw.longFired &&
        (nowMs - g_btnSw.pressStartMs) >= LONG_PRESS_MS) {
        g_btnSw.longFired = true;
        emergencyModeSwitch();
    }
    if (g_btnSw.releasedEdge && !g_btnSw.longFired) {
        cycleMode();
    }

    // Edit adjustments (D6/D7) only in edit mode.
    if (g_editMode) {
        if (g_btnUp.pressedEdge)   editParamUp();
        if (g_btnDown.pressedEdge) editParamDown();
    }
}

// ---------------------------------------------------------------------
// microSD per-mode RPM scaling table loader ("rpm_map.csv") & CSV logger
// Format: mode,rpm,fuel_scale,spark_scale (0..100 %, up to 16 rows per mode)
// ---------------------------------------------------------------------
static uint8_t clampScalePct(int32_t v) {
    if (v < 0)   return 0;
    if (v > 100) return 100;
    return (uint8_t)v;
}

static int8_t parseModeToken(const char* tok) {
    if (tok[0] >= '0' && tok[0] <= '3' && tok[1] == '\0') {
        return (int8_t)(tok[0] - '0');
    }
    for (uint8_t m = 0; m < RIDE_MODE_COUNT; m++) {
        if (strcasecmp(tok, MODES[m].id) == 0) return (int8_t)m;
    }
    return -1;
}

static void writeDefaultRpmMapFile() {
    File f;
    if (!f.open(SD_RPM_MAP_PATH, O_CREAT | O_WRONLY | O_TRUNC)) return;
    f.println(F("# Editable per-mode RPM map: mode,rpm,fuel_scale,spark_scale (0..100%)"));
    f.println(F("mode,rpm,fuel_scale,spark_scale"));
    for (uint8_t m = 0; m < RIDE_MODE_COUNT; m++) {
        for (uint8_t i = 0; i < DEFAULT_RPM_BIN_COUNT; i++) {
            f.print(MODES[m].id);                     f.print(',');
            f.print(DEFAULT_RPM_BINS[i]);             f.print(',');
            f.print(DEFAULT_RPM_FUEL_SCALE[m][i]);    f.print(',');
            f.println(DEFAULT_RPM_SPARK_SCALE[m][i]);
        }
        wdt_reset();
    }
    f.flush();
    f.close();
}

static bool loadRpmMapFromSd() {
    if (!g_sdReady) {
        loadDefaultRpmMap();
        return false;
    }

    File f;
    if (!f.open(SD_RPM_MAP_PATH, O_RDONLY)) {
        // First time on this SD card: create an editable template file.
        writeDefaultRpmMapFile();
        loadDefaultRpmMap();
        return false;
    }

    uint16_t tmpBins[RIDE_MODE_COUNT][RPM_BIN_MAX];
    uint8_t  tmpFuel[RIDE_MODE_COUNT][RPM_BIN_MAX];
    uint8_t  tmpSpark[RIDE_MODE_COUNT][RPM_BIN_MAX];
    uint8_t  counts[RIDE_MODE_COUNT] = { 0, 0, 0, 0 };

    char line[64];
    uint8_t len = 0;

    for (;;) {
        int ch = f.read();
        bool eof = (ch < 0);
        if (!eof && ch != '\n' && ch != '\r') {
            if (len < sizeof(line) - 1) line[len++] = (char)ch;
            continue;
        }
        if (len > 0) {
            line[len] = '\0';
            len = 0;
            const char* p = line;
            while (*p == ' ' || *p == '\t') p++;
            if (*p != '\0' && *p != '#') {
                char modeTok[8];
                long rpm = 0, fuelS = 0, sparkS = 0;
                if (sscanf(p, "%7[^,],%ld,%ld,%ld", modeTok, &rpm, &fuelS, &sparkS) == 4) {
                    int8_t m = parseModeToken(modeTok);
                    if (m >= 0 && counts[m] < RPM_BIN_MAX) {
                        uint8_t c = counts[m];
                        if (rpm > 0 && rpm <= 30000L &&
                            (c == 0 || (uint16_t)rpm > tmpBins[m][c - 1])) {
                            tmpBins[m][c]  = (uint16_t)rpm;
                            tmpFuel[m][c]  = clampScalePct((int32_t)fuelS);
                            tmpSpark[m][c] = clampScalePct((int32_t)sparkS);
                            counts[m]++;
                        }
                    }
                }
            }
        }
        wdt_reset();
        if (eof) break;
    }
    f.close();

    bool anyLoaded = false;
    for (uint8_t m = 0; m < RIDE_MODE_COUNT; m++) {
        if (counts[m] >= 2) {
            g_rpmBinCount[m] = counts[m];
            for (uint8_t i = 0; i < counts[m]; i++) {
                g_rpmBins[m][i]       = tmpBins[m][i];
                g_rpmFuelScale[m][i]  = tmpFuel[m][i];
                g_rpmSparkScale[m][i] = tmpSpark[m][i];
            }
            g_rpmMapFromSd[m] = true;
            anyLoaded = true;
        } else {
            loadDefaultRpmMapForMode(m);
        }
    }
    return anyLoaded;
}

static void initSd() {
    if (!gSdVolume.begin(PIN_SD_CS, SD_SCK_MHZ(4))) {
        g_sdReady = false;
        return;    // no card inserted: fail gracefully, do not block engine timing
    }
    g_sdReady = true;

    // Load editable RPM scaling table from microSD (falls back to defaults).
    loadRpmMapFromSd();

    if (!gLogFile.open(SD_LOG_PATH, O_CREAT | O_WRONLY | O_APPEND)) {
        g_logFileOpen = false;
        return;
    }
    g_logFileOpen = true;
    if (gLogFile.fileSize() == 0) {
        gLogFile.println(F(SD_CSV_HEADER));
        gLogFile.flush();
    }
}

static bool qsActiveNow() {
    return g_qsCutActive;
}

// Log one row (10 Hz).
// Columns: ms,mode,rpm,tps,o2_v,ect_v,vbatt,fuel_pct,spark_deg,qs_active,inj_in_us,inj_out_us,fault
// fault bitmask: bit 0 (1) = ECT fault, bit 1 (2) = low battery (< 11.0 V)
static void logSample(uint32_t nowMs) {
    if (!g_sdReady || !g_logFileOpen) return;
    const ModeProfile& mp = MODES[g_modeIdx];
    uint8_t faultFlags = (uint8_t)((g_ectFault ? 1U : 0U) | (g_lowBatt ? 2U : 0U));

    uint32_t injIn = 0, injOut = 0;
    noInterrupts();
    injIn  = g_lastInjInUs;
    injOut = g_lastInjOutUs;
    interrupts();

    gLogFile.print(nowMs);                            gLogFile.print(',');
    gLogFile.print(mp.id);                            gLogFile.print(',');
    gLogFile.print((uint32_t)g_rpm);                  gLogFile.print(',');
    gLogFile.print((int)g_tps);                       gLogFile.print(',');
    gLogFile.print(g_o2V, 2);                         gLogFile.print(',');
    gLogFile.print(g_ectV, 2);                        gLogFile.print(',');
    gLogFile.print(g_vbat, 1);                        gLogFile.print(',');
    gLogFile.print((int)effectiveFuelPct(g_rpm));     gLogFile.print(',');
    gLogFile.print((int)effectiveSparkOffset(g_rpm)); gLogFile.print(',');
    gLogFile.print(qsActiveNow() ? 1 : 0);            gLogFile.print(',');
    gLogFile.print(injIn);                            gLogFile.print(',');
    gLogFile.print(injOut);                           gLogFile.print(',');
    gLogFile.println((int)faultFlags);
    g_logRows++;
}

static void flushLog() {
    if (g_logFileOpen) {
        wdt_reset();
        gLogFile.flush();
        wdt_reset();
    }
}

// ---------------------------------------------------------------------
// USB Serial CLI (115200 baud)
//   DUMP                      - print all 4 modes, qsCutMs and live sensors
//   SET <mode> <fuel> <spark> - update mode profile (and switch if safe)
//   SETQS <cutMs>             - set quickshifter cut window (40..100 ms)
//   SAVE                      - write settings to EEPROM
//   HELP                      - list commands
// ---------------------------------------------------------------------
static void cmdDump() {
    Serial.println(F("=== Modes ==="));
    for (uint8_t i = 0; i < RIDE_MODE_COUNT; i++) {
        Serial.print(F(" "));
        Serial.print(MODES[i].id);
        Serial.print(F(" fuel="));
        Serial.print((int)g_modeFuel[i]);
        Serial.print(F(" spark="));
        Serial.print((int)g_modeSpark[i]);
    }
    Serial.print(F(" qsCutMs="));
    Serial.println((int)g_modeQsCut);
    Serial.print(F(" active mode="));
    Serial.print(MODES[g_modeIdx].id);
    Serial.print(F(" effFuel="));
    Serial.print((int)effectiveFuelPct(g_rpm));
    Serial.print(F("% effSpark="));
    Serial.println((int)effectiveSparkOffset(g_rpm));
    Serial.print(F(" RPM="));
    Serial.print((uint32_t)g_rpm);
    Serial.print(F(" TPS="));
    Serial.print((int)g_tps);
    Serial.print(F(" O2="));
    Serial.print(g_o2V, 2);
    Serial.print(F(" ECT="));
    Serial.print(g_ectV, 2);
    uint32_t injIn = 0, injOut = 0;
    noInterrupts();
    injIn  = g_lastInjInUs;
    injOut = g_lastInjOutUs;
    interrupts();

    Serial.print(F(" Vbat="));
    Serial.print(g_vbat, 1);
    Serial.print(F(" injIn="));
    Serial.print(injIn);
    Serial.print(F("us injOut="));
    Serial.print(injOut);
    Serial.print(F("us sdLog="));
    Serial.print(g_logFileOpen ? F("ON") : F("OFF"));
    Serial.print(F(" rows="));
    Serial.println(g_logRows);
    Serial.println(F("=== RPM Maps ==="));
    for (uint8_t m = 0; m < RIDE_MODE_COUNT; m++) {
        Serial.print(F(" "));
        Serial.print(MODES[m].id);
        Serial.print(g_rpmMapFromSd[m] ? F(" [SD] ") : F(" [def] "));
        for (uint8_t i = 0; i < g_rpmBinCount[m]; i++) {
            Serial.print(g_rpmBins[m][i]);
            Serial.print(':');
            Serial.print(g_rpmFuelScale[m][i]);
            Serial.print('/');
            Serial.print(g_rpmSparkScale[m][i]);
            if (i + 1 < g_rpmBinCount[m]) Serial.print(' ');
        }
        Serial.println();
        wdt_reset();
    }
}

static void processCommand(const char* cmd) {
    if (strcmp(cmd, "DUMP") == 0) {
        cmdDump();
    } else if (strcmp(cmd, "SAVE") == 0) {
        saveEeprom();
        Serial.println(F("Saved to EEPROM"));
    } else if (strcmp(cmd, "RELOAD") == 0) {
        if (!modeSwitchAllowed()) {
            Serial.println(F("Reload locked (RPM/TPS high)"));
        } else if (loadRpmMapFromSd()) {
            Serial.println(F("Reloaded rpm_map.csv"));
        } else {
            Serial.println(F("Using default RPM map (rpm_map.csv missing/invalid)"));
        }
    } else if (strcmp(cmd, "HELP") == 0) {
        Serial.println(F("Commands: DUMP, SET <mode> <fuelPct> <sparkDeg>, SETQS <cutMs>, RELOAD, SAVE"));
    } else if (strncmp(cmd, "SET ", 4) == 0) {
        int mode = -1, fuel = 0, spark = 0;
        if (sscanf(cmd, "SET %d %d %d", &mode, &fuel, &spark) == 3) {
            if (mode < 0 || mode >= RIDE_MODE_COUNT) {
                Serial.println(F("Bad mode"));
                return;
            }
            g_modeFuel[mode]  = clampFuel((int32_t)fuel);
            g_modeSpark[mode] = clampSparkOffset((int32_t)spark);
            if ((uint8_t)mode != g_modeIdx) {
                if (modeSwitchAllowed()) {
                    g_modeIdx = (uint8_t)mode;
                    Serial.println(F("Mode, fuel and spark set"));
                } else {
                    Serial.println(F("Profile updated; mode switch locked (RPM/TPS high)"));
                }
            } else {
                Serial.println(F("Fuel and spark set"));
            }
            enforceHardSafety();
        } else {
            Serial.println(F("Bad SET"));
        }
    } else if (strncmp(cmd, "SETQS ", 6) == 0) {
        int cut = -1;
        if (sscanf(cmd, "SETQS %d", &cut) == 1) {
            g_modeQsCut = clampQsCutMs((int32_t)cut);
            Serial.println(F("qsCutMs set"));
        } else {
            Serial.println(F("Bad SETQS"));
        }
    } else {
        Serial.println(F("Unknown command"));
    }
}

static void serialHandle() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (gCmdLen > 0) {
                gCmdBuf[gCmdLen] = '\0';
                processCommand(gCmdBuf);
                gCmdLen = 0;
            }
            return;
        }
        if (gCmdLen < sizeof(gCmdBuf) - 1) gCmdBuf[gCmdLen++] = c;
    }
}

// ---------------------------------------------------------------------
// setup()
// ---------------------------------------------------------------------
void setup() {
    // Clear any prior WDT reset state before initializing peripherals.
    MCUSR = 0;
    wdt_disable();

    // D4 / D5 default LOW on boot/reset so the ignition coil can never
    // stay energized.
    pinMode(PIN_FUEL_OUT, OUTPUT);
    pinMode(PIN_IGN_OUT, OUTPUT);
    digitalWrite(PIN_FUEL_OUT, LOW);
    digitalWrite(PIN_IGN_OUT, LOW);

    pinMode(PIN_INT0, INPUT_PULLUP);
    pinMode(PIN_INT1, INPUT_PULLUP);
    pinMode(PIN_BTN_UP, INPUT_PULLUP);
    pinMode(PIN_BTN_DOWN, INPUT_PULLUP);
    pinMode(PIN_BTN_MODE, INPUT_PULLUP);
    pinMode(PIN_MODE_SWITCH, INPUT_PULLUP);
    pinMode(PIN_SD_CS, OUTPUT);
    digitalWrite(PIN_SD_CS, HIGH);
    pinMode(PIN_SD_MOSI, OUTPUT);
    pinMode(PIN_SD_MISO, INPUT);
    pinMode(PIN_SD_SCK, OUTPUT);
    pinMode(PIN_TPS, INPUT);
    pinMode(PIN_O2, INPUT);
    pinMode(PIN_ECT, INPUT);
    pinMode(PIN_VBAT, INPUT);
    pinMode(PIN_QS, INPUT);

    lcd.init();
    lcd.backlight();

    loadDefaultRpmMap();
    loadEeprom();
    enforceHardSafety();

    // microSD (fails gracefully if no card; runs before WDT is enabled)
    initSd();

    Serial.begin(CLI_BAUD);
    updateLcd();

    // Initialize hardware Timer1 (D4 fuel cutoff) & Timer3 (D5 dwell/spark).
    initHardwareTimers();

    // Interrupts: D2 (fuel trigger, active LOW), D3 (ignition trigger, active LOW dwell).
    attachInterrupt(digitalPinToInterrupt(PIN_INT0), isrFuelChange, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_INT1), isrIgnChange, CHANGE);

    // Enable the ATmega2560 hardware watchdog (500 ms).
    wdt_enable(WDT_TIMEOUT);
}

// ---------------------------------------------------------------------
// loop()
// ---------------------------------------------------------------------
void loop() {
    wdt_reset();

    uint32_t now = millis();

    updateSensors();
    updateButtons(now);
    updateQsSwitch(now);

    // Update RPM, stall guard, and atomic live trim/dwell cache for Timer1/Timer3 ISRs
    updateEngineTimingCache();

    // LCD refresh at ~5 Hz (flicker-free, no clear())
    static uint32_t lastLcdUpdate = 0;
    if (now - lastLcdUpdate >= 200UL) {
        lastLcdUpdate = now;
        updateLcd();
    }

    // microSD log at 10 Hz (100 ms) with flush every 2000 ms
    if (g_sdReady) {
        if (now - g_lastLogMs >= 100UL) {
            g_lastLogMs = now;
            logSample(now);
        }
        if (now - g_lastFlushMs >= 2000UL) {
            g_lastFlushMs = now;
            flushLog();
        }
    }

    serialHandle();
}

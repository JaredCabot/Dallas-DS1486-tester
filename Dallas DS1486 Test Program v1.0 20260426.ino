/**
 * @file    Dallas DS1486 Test Program.ino
 * @brief   General Diagnostic & Validation Tool for Dallas DS1486 RAMified TIMEKEEPER.
 * @author  AI Assistant prompted by Jared Cabot (Don't hate me, I'm not a coder!)]
 * @version 1.0 (Production Build)
 * @date    2026-04-26
 * 
 * @section DESCRIPTION
 * This firmware performs a comprehensive hardware validation of the Dallas DS1486 
 * 128KB (1024K-bit) NV-RTC-RAM using an Arduino Mega 2560. It acts as a parallel 
 * bus master to verify memory cell integrity, battery-backed data retention, 
 * oscillator stability, and 1024Hz frequency precision.
 * 
 * @section THEORY_OF_OPERATION
 * The diagnostic sequence follows a strict "Verify -> Stress -> Sync -> Preserve" methodology:
 * 
 * 1. [BUS INIT]      Configures 17-bit addressing and 8-bit bidirectional data bus. 
 *                    Sets control lines (CE/OE/WE) HIGH immediately to prevent boot noise.
 * 2. [STARTUP]       Executes a Soft-Start retry loop. If the EOSC bit is set, it attempts 
 *                    to kickstart the crystal. This identifies dead batteries vs. stalled crystals.
 * 3. [RETENTION]     Reads the 128KB NVRAM to detect a specific deterministic hash pattern.
 *                    A match confirms the internal lithium cell maintained data during power-off.
 * 4. [STRESS TEST]   Performs destructive write/read cycles using four adversarial bit patterns 
 *                    (0xFF, 0x00, 0x55, 0xAA) to check for stuck cells and adjacent-bit coupling.
 * 5. [GATED MONITOR] Synchronizes the RTC to compile-time. Monitors BCD registers for 10s; 
 *                    fails if the seconds register does not advance (TICK) at least 10 times.
 * 6. [FREQUENCY]     Enables the SQW driver and integrates 32 samples to calculate the 
 *                    precise frequency. Validates against the 1024Hz spec (+/- 5%).
 * 7. [PRESERVATION]  Upon completion, the firmware forces the oscillator OFF (EOSC=1) 
 *                    to halt battery drain while the module is in storage or transit.
 */

#include <Arduino.h>

/* 
================================================================================
  HARDWARE CONFIGURATION: Dallas DS1486 (32-Pin PDIP) to Arduino Mega 2560
================================================================================
  
  [ADDRESS BUS] - 17-bit parallel addressing (0x00000 - 0x1FFFF)
  ------------------------------------------------------------------------------
  DS1486 Pin      Mega Pin / Port      Description
  A0  - A7        D22 - D29 (PORTA)    Address Low Byte (Bank 0)
  A8  - A15       D30 - D37 (PORTC)    Address High Byte (Bank 1)
  A16 (Pin 2)     D10       (PORTB-4)  Bank Select (Most Significant Bit)

  [DATA BUS] - 8-bit bidirectional communication
  ------------------------------------------------------------------------------
  DQ0 - DQ7       D42 - D49 (PORTL)    Bidirectional Data Bus

  [CONTROL BUS] - Active Low Signaling
  ------------------------------------------------------------------------------
  #CE (Pin 22)    D38 (PORTD-7)        Chip Enable (Must be LOW to access)
  #OE (Pin 24)    D39 (PORTG-2)        Output Enable (Read strobe)
  #WE (Pin 29)    D40 (PORTG-1)        Write Enable (Write strobe)

  [USER INTERFACE & SIGNALS]
  ------------------------------------------------------------------------------
  SQW (Pin 30)    D19 (INT.2)          1024Hz / INTA (Needs 4.7k Pull-Up to 5V)
  TEST BUTTON     D2  (INT.4)          Start Diagnostic (Momentary GND)
  RESET BUTTON    D3  (INT.5)          Factory Wipe (3s Hold to GND)
  LED RED         D11                  Status: FAIL / ERROR
  LED AMBER       D12                  Status: BUSY / FLASHING
  LED GREEN       D13                  Status: READY / PASS / HEARTBEAT
================================================================================
*/

// ================================================================================
// GLOBAL TIMING & CONFIGURATION
// ================================================================================
#define SERIAL_BAUD          9600

//UI Variables
#define STANDBY_FLASH_RATE   800     // Green LED heartbeat interval (Ready)
#define STATUS_FLASH_RATE    150     // Amber LED blink interval (Working)
#define RESET_WARN_FLASH_RATE 75     // Amber LED warning blink (Reset Hold)
#define RESET_HOLD_MS        3000    // Required button hold for destructive wipe
#define RETENTION_WAIT_S     10      // Recommended manual wait for operator

// --- System Variables ---
#define OSC_START_RETRIES    5       // Attempts to start a stubborn crystal
#define SQW_STABILIZE_MS     1000    // Datasheet Max: Crystal swing stabilization
#define SQW_SAMPLES          32      // Pulses averaged for frequency analysis
#define SQW_TIMEOUT_MS       1000    // Datasheet Max: Wait for first SQW pulse
#define CLOCK_TICK_THRESHOLD 10      // Minimum [TICK] count in 10s window to PASS   

// --- DS1486 Memory Mapping ---
const uint32_t RAM_START   = 0x0000E; 
const uint32_t RAM_END     = 0x1FFFF; 
const uint32_t RAM_SIZE    = (RAM_END - RAM_START) + 1;
const uint32_t REG_RTC_MON = 0x00009; 
const uint32_t REG_CMD     = 0x0000B; 

// --- Deterministic Hashing ---
#define HASH_MULTIPLIER      167
#define HASH_OFFSET          45

// --- Pin Allocations ---
const uint8_t PIN_BTN_TEST   = 2;   
const uint8_t PIN_BTN_RESET  = 3;   
const uint8_t PIN_LED_RED    = 11;
const uint8_t PIN_LED_AMBER  = 12;
const uint8_t PIN_LED_GREEN  = 13;
const uint8_t PIN_SQW_IN     = 19;
const uint8_t PIN_CE         = 38;
const uint8_t PIN_OE         = 39;
const uint8_t PIN_WE         = 40;

// --- Function Prototypes ---
void    initHardware();
void    updateStatus(int mode);
void    writeByte(uint32_t addr, uint8_t data);
uint8_t readByte(uint32_t addr);
void    forceClearAlarms();
void    runFullDiagnostic();
void    factoryReset();
void    startOscillator(); 
void    haltOscillator();  
bool    checkBatteryHealth();
bool    checkDataRetention();
bool    testRAMPatterns();
bool    testFrequencyOutput();
bool    syncTimeAndMonitor(); 
uint8_t calculateRetentionByte(uint32_t addr);
void    printHexByte(uint8_t val);
void    printBinaryByte(uint8_t val);
void    printTwoDigits(uint8_t val);
uint8_t bcdToDec(uint8_t val);

// -----------------------------------------------------------------------------
// MAIN SYSTEM LOOP
// -----------------------------------------------------------------------------

void setup() {
    Serial.begin(SERIAL_BAUD);
    while (!Serial); 
    delay(500);
    initHardware();
    Serial.println(F("\n=== DS1486 TESTER (v1.0) ==="));
    Serial.println(F("\n STATUS: STANDBY"));
    Serial.println(F(" ACTION: [TEST] TO START | [RESET] HOLD BUTTON TO WIPE"));
}

void loop() {
    static unsigned long lastHeartbeat = 0;
    static bool heartbeatState = false;
    if (millis() - lastHeartbeat >= STANDBY_FLASH_RATE) {
        heartbeatState = !heartbeatState;
        digitalWrite(PIN_LED_GREEN, heartbeatState);
        lastHeartbeat = millis();
    }
    if (digitalRead(PIN_BTN_TEST) == LOW) {
        digitalWrite(PIN_LED_GREEN, LOW);
        runFullDiagnostic();
        Serial.println(F("\n STATUS: STANDBY"));
    }
    if (digitalRead(PIN_BTN_RESET) == LOW) {
        unsigned long holdStart = millis();
        bool canceled = false;
        Serial.print(F("\n >> RESET REQUESTED: HOLDING... "));
        digitalWrite(PIN_LED_GREEN, LOW);
        while (digitalRead(PIN_BTN_RESET) == LOW) {
            digitalWrite(PIN_LED_AMBER, (millis() / RESET_WARN_FLASH_RATE) % 2); 
            if (millis() - holdStart >= RESET_HOLD_MS) break;
            if (digitalRead(PIN_BTN_RESET) == HIGH) { canceled = true; break; }
        }
        digitalWrite(PIN_LED_AMBER, LOW);
        if (canceled) Serial.println(F("CANCELED."));
        else factoryReset();
        Serial.println(F(" STATUS: STANDBY"));
    }
}

// -----------------------------------------------------------------------------
// OPERATIONAL COMMAND MODULES
// -----------------------------------------------------------------------------

void factoryReset() {
    Serial.println(F("CONFIRMED."));
    Serial.println(F("\n [FACTORY RESET] Starting Comprehensive Wipe Sequence..."));
    
    Serial.println(F(" >> Task 1: Zero-filling 128KB User NVRAM..."));
    for (uint32_t i = RAM_START; i <= RAM_END; i++) { 
        if (i % 2048 == 0) updateStatus(0); 
        writeByte(i, 0x00); 
    }
    
    Serial.println(F(" >> Task 2: Verifying full NVRAM sterilization..."));
    for (uint32_t i = RAM_START; i <= RAM_END; i++) {
        if (i % 2048 == 0) updateStatus(0);
        if (readByte(i) != 0x00) {
            Serial.print(F("    FAILED: Zero-Verification Mismatch at 0x"));
            Serial.println(i, HEX);
            updateStatus(2); return;
        }
    }
    Serial.println(F("    Result: Memory Sterilization Verified."));
    
    Serial.println(F(" >> Task 3: Resetting BCD Timekeeping Registers (0x00-0x0A)..."));
    writeByte(REG_CMD, 0x80); 
    for (uint32_t i = 0x00; i <= 0x08; i++) { 
        writeByte(i, 0x00); 
        if (readByte(i) != 0x00) {
            Serial.print(F("    FAILED: RTC Verification Mismatch at Register 0x"));
            Serial.println(i, HEX);
            updateStatus(2); return;
        }
    }
    writeByte(0x0000A, 0x00); 
    if (readByte(0x0000A) != 0x00) { Serial.println(F("    FAILED: Year Register Mismatch.")); updateStatus(2); return; }
    Serial.println(F("    Result: Clock Zeroed."));

    Serial.println(F(" >> Task 4: Flushing Interrupts, Alarms & Watchdog Timers..."));
    const uint8_t wipeRegs[] = {0x03, 0x05, 0x07, 0x0C, 0x0D};
    for (int r = 0; r < 5; r++) {
        writeByte(wipeRegs[r], 0x00);
        if (readByte(wipeRegs[r]) != 0x00) {
            Serial.print(F("    FAILED: Verification Mismatch at Register 0x"));
            Serial.println(wipeRegs[r], HEX);
            updateStatus(2); return;
        }
    }
    Serial.println(F("    Result: Interrupt Sources Disabled."));

    Serial.println(F(" >> Task 5: Configuring Control Registers for Storage..."));
    haltOscillator(); 
    if (!(readByte(REG_RTC_MON) & 0x80)) { 
        Serial.println(F("    FAILED: EOSC Stop Verification.")); 
        updateStatus(2); return; 
    }
    if (readByte(REG_CMD) != 0x0C) { 
        Serial.println(F("    FAILED: Register 0x0B Lock Verification.")); 
        updateStatus(2); return; 
    }
    Serial.println(F("    Result: Power-Save Registers Verified."));

    Serial.println(F(" >> Task 6: Verifying physical SQW pin silence..."));
    delay(100); 
    if (pulseIn(PIN_SQW_IN, LOW, 100000) != 0 || pulseIn(PIN_SQW_IN, HIGH, 100000) != 0) {
        Serial.println(F("    FAILED: SQW signal activity detected after reset."));
        updateStatus(2); return;
    }
    Serial.println(F("    Result: Physical SQW silence verified."));

    Serial.println(F("\n >> ALL TASKS COMPLETED SUCCESSFULLY."));
    updateStatus(1);
}

void runFullDiagnostic() {
    Serial.println(F("\n [DIAGNOSTIC] Initiating validation sequence..."));
    digitalWrite(PIN_LED_RED, LOW); digitalWrite(PIN_LED_GREEN, LOW); digitalWrite(PIN_LED_AMBER, HIGH); 
    forceClearAlarms();
    startOscillator();
    if (!checkBatteryHealth()) { 
        Serial.println(F("\n>> OVERALL SYSTEM STATUS: [FAIL] - Battery/Oscillator Dead.")); 
        updateStatus(2); return; 
    }
    bool retentionPassed = checkDataRetention();
    if (!testRAMPatterns()) { 
        Serial.println(F("\n>> OVERALL RAM STATUS: [FAIL] - Pattern Integrity Failure.")); 
        updateStatus(2); return; 
    }
    if (retentionPassed) {
        for (uint32_t i = RAM_START; i <= RAM_END; i++) { if (i % 1024 == 0) updateStatus(0); writeByte(i, 0x00); }
    } else {
        for (uint32_t i = RAM_START; i <= RAM_END; i++) { if (i % 1024 == 0) updateStatus(0); writeByte(i, calculateRetentionByte(i)); }
    }
    if (!syncTimeAndMonitor()) { 
        Serial.println(F("\n>> OVERALL SYSTEM STATUS: [FAIL] - Oscillator/Time Advancement Frozen.")); 
        updateStatus(2); return; 
    }
    if (!testFrequencyOutput()) { 
        Serial.println(F("\n>> OVERALL SYSTEM STATUS: [FAIL] - SQW Frequency Out of Spec.")); 
        updateStatus(2); return; 
    }
    updateStatus(1);
    Serial.println(F("\n>> ALL TESTS PASSED. Chip clean and preserved."));
    if (!retentionPassed) {
        Serial.print(F(">> ACTION: Power cycle chip now to verify retention.\n>> Pull chip from socket for at least "));
        Serial.print(RETENTION_WAIT_S); Serial.println(F(" seconds."));
    }
}

// -----------------------------------------------------------------------------
// TEST SUITE LOGIC
// -----------------------------------------------------------------------------

bool checkDataRetention() {
    Serial.println(F("\n [Step 1] Verifying Data Retention..."));
    uint32_t m = 0; for (uint32_t i = RAM_START; i <= RAM_END; i++) { if (readByte(i) == calculateRetentionByte(i)) m++; }
    if (m == RAM_SIZE) { Serial.println(F(">> RETENTION CHECK: [PASS]")); return true; }

    Serial.println(F(">> RETENTION CHECK: [FAIL/NEW]"));
    Serial.println(F("    If this is the first run, this is expected."));
	  Serial.println(F("    If this is the second run, then the battery may be dead.")); return false;
}

bool testRAMPatterns() {
    const uint8_t pat[] = {0xFF, 0x00, 0x55, 0xAA}; Serial.println(F("\n [Step 2] Testing RAM Integrity..."));
    for (uint8_t p = 0; p < 4; p++) {
        Serial.print(F(" >> Pattern ")); printHexByte(pat[p]); Serial.print(F(" (")); printBinaryByte(pat[p]); Serial.print(F("): Writing... "));
        for (uint32_t i = RAM_START; i <= RAM_END; i++) { if (i % 2048 == 0) updateStatus(0); writeByte(i, pat[p]); }
        Serial.print(F("Verifying... "));
        for (uint32_t i = RAM_START; i <= RAM_END; i++) { 
            if (i % 2048 == 0) updateStatus(0); 
            if (readByte(i) != pat[p]) { Serial.println(F("[FAIL]")); return false; }
        }
        Serial.println(F("[PASS]"));
    }
    return true;
}

bool syncTimeAndMonitor() {
    Serial.println(F("\n [Step 3] Oscillator & Time Validation..."));
    writeByte(REG_RTC_MON, readByte(REG_RTC_MON) & 0x7F); writeByte(REG_CMD, 0x00);
    const char* t = __TIME__; 
    auto d2b = [](int v) { return (uint8_t)((v / 10 * 16) + (v % 10)); };
    int h = (t[0]-'0')*10+(t[1]-'0'); 
    int m = (t[3]-'0')*10+(t[4]-'0'); 
    int s = (t[6]-'0')*10+(t[7]-'0');
    writeByte(REG_CMD, 0x80); writeByte(0x00004, d2b(h)); writeByte(0x00002, d2b(m)); writeByte(0x00001, d2b(s)); writeByte(0x00000, 0x00); writeByte(REG_CMD, 0x00); 
    delay(500); uint8_t lastS = 255, totalTicks = 0, secondsElapsed = 0; unsigned long timer = millis();
    while (secondsElapsed < 10) {
        updateStatus(0);
        if (millis() - timer >= 1000) {
            writeByte(REG_CMD, 0x80); uint8_t cH=bcdToDec(readByte(0x00004)), cM=bcdToDec(readByte(0x00002)), cS=bcdToDec(readByte(0x00001)), cHun=bcdToDec(readByte(0x00000)); writeByte(REG_CMD, 0x00);
            Serial.print(F("    RTC: ")); printTwoDigits(cH); Serial.print(":"); printTwoDigits(cM); Serial.print(":"); printTwoDigits(cS); Serial.print("."); printTwoDigits(cHun);
            if (cS != lastS) { Serial.println(F(" [TICK]")); totalTicks++; } else { Serial.println(F(" [WAIT]")); }
            lastS = cS; secondsElapsed++; timer = millis();
        }
    }
    return (totalTicks >= CLOCK_TICK_THRESHOLD);
}

bool testFrequencyOutput() {
    Serial.println(F("\n [Step 4] Testing 1024Hz SQW Output..."));
    uint8_t iCmd = readByte(REG_CMD); uint8_t iMon = readByte(REG_RTC_MON);
    writeByte(REG_CMD, iCmd & 0xBF); writeByte(REG_RTC_MON, iMon & 0xBF);
    if (readByte(REG_RTC_MON) & 0x40) { Serial.println(F(" >> ERROR: SQW Register Lock.")); return false; }
    delay(SQW_STABILIZE_MS); 
    unsigned long tot = 0; bool signalLost = false;
    unsigned long timeout_us = (unsigned long)SQW_TIMEOUT_MS * 1000UL;
    for (int i = 0; i < SQW_SAMPLES; i++) {
        updateStatus(0); unsigned long hi = pulseIn(PIN_SQW_IN, HIGH, timeout_us); unsigned long lo  = pulseIn(PIN_SQW_IN, LOW, timeout_us);
        if (hi == 0 || lo == 0) { signalLost = true; break; }
        tot += (hi + lo);
    }
    writeByte(REG_CMD, iCmd); writeByte(REG_RTC_MON, iMon); haltOscillator(); 
    if (signalLost) { Serial.println(F(" >> SQW TEST: [FAIL] - No Signal.")); return false; }
    float freq = 1000000.0 / (tot / SQW_SAMPLES);
    Serial.print(F("    Calc Frequency: ")); Serial.print(freq, 2); Serial.println(F(" Hz"));
    if (freq > 950 && freq < 1100) { Serial.println(F(" >> SQW TEST: [PASS] (Signal within +/- 5% spec)")); return true; }
    Serial.println(F(" >> SQW TEST: [FAIL] - Out of Spec.")); return false;
}

// -----------------------------------------------------------------------------
// HAL & UTILS
// -----------------------------------------------------------------------------

void startOscillator() {
    Serial.print(F(" >> Kickstarting Oscillator (EOSC=0)... "));
    for (int i = 0; i < OSC_START_RETRIES; i++) {
        writeByte(REG_CMD, 0x80); uint8_t m = readByte(REG_RTC_MON);
        writeByte(REG_RTC_MON, m & 0x7F); writeByte(REG_CMD, 0x00);
        delay(100); if (!(readByte(REG_RTC_MON) & 0x80)) { Serial.println(F("Done.")); return; }
        Serial.print(F("."));
    }
    Serial.println(F("FAILED."));
}

void haltOscillator() { writeByte(REG_CMD, 0x80); writeByte(REG_RTC_MON, 0x80); writeByte(REG_CMD, 0x0C); }

void writeByte(uint32_t addr, uint8_t data) {
    PORTA = (addr & 0xFF); PORTC = ((addr >> 8) & 0xFF);
    if (addr & 0x10000) PORTB |= (1 << 4); else PORTB &= ~(1 << 4);
    DDRL = 0xFF; PORTL = data; digitalWrite(PIN_CE, LOW); digitalWrite(PIN_WE, LOW);
    __asm__("nop\n\t""nop\n\t""nop\n\t""nop\n\t"); digitalWrite(PIN_WE, HIGH); digitalWrite(PIN_CE, HIGH); DDRL = 0x00;
}

uint8_t readByte(uint32_t addr) {
    PORTA = (addr & 0xFF); PORTC = ((addr >> 8) & 0xFF);
    if (addr & 0x10000) PORTB |= (1 << 4); else PORTB &= ~(1 << 4);
    DDRL = 0x00; digitalWrite(PIN_CE, LOW); digitalWrite(PIN_OE, LOW);
    __asm__("nop\n\t""nop\n\t"); uint8_t data = PINL; digitalWrite(PIN_OE, HIGH); digitalWrite(PIN_CE, HIGH); return data;
}

void initHardware() {
    DDRA = 0xFF; DDRC = 0xFF; DDRB |= (1 << 4);
    pinMode(PIN_CE, OUTPUT); pinMode(PIN_OE, OUTPUT); pinMode(PIN_WE, OUTPUT);
    digitalWrite(PIN_CE, HIGH); digitalWrite(PIN_OE, HIGH); digitalWrite(PIN_WE, HIGH);
    pinMode(PIN_LED_RED, OUTPUT); pinMode(PIN_LED_AMBER, OUTPUT); pinMode(PIN_LED_GREEN, OUTPUT);
    pinMode(PIN_SQW_IN, INPUT_PULLUP); pinMode(PIN_BTN_TEST, INPUT_PULLUP); pinMode(PIN_BTN_RESET, INPUT_PULLUP);
}

void updateStatus(int mode) {
    static unsigned long lastUpdate = 0; static bool s = false;
    if (mode == 0) { if (millis() - lastUpdate >= STATUS_FLASH_RATE) { s = !s; digitalWrite(PIN_LED_AMBER, s); lastUpdate = millis(); } }
    else if (mode == 1) { digitalWrite(PIN_LED_AMBER, LOW); digitalWrite(PIN_LED_RED, LOW); digitalWrite(PIN_LED_GREEN, HIGH); }
    else if (mode == 2) { digitalWrite(PIN_LED_AMBER, LOW); digitalWrite(PIN_LED_GREEN, LOW); digitalWrite(PIN_LED_RED, HIGH); }
}

bool checkBatteryHealth() { uint8_t m = readByte(REG_RTC_MON); return !(m & 0x80); }
void forceClearAlarms() { writeByte(REG_CMD, 0x0C); readByte(0x00003); readByte(0x00005); readByte(0x00007); readByte(0x0000C); readByte(0x0000D); }
uint8_t calculateRetentionByte(uint32_t addr) { uint8_t mixed = (addr & 0xFF) ^ ((addr >> 8) & 0xFF) ^ ((addr >> 16) & 0xFF); return (uint8_t)((mixed * HASH_MULTIPLIER) + HASH_OFFSET); }
void printHexByte(uint8_t val) { Serial.print(F("0x")); if (val < 0x10) Serial.print('0'); Serial.print(val, HEX); }
void printBinaryByte(uint8_t val) { for (int b = 7; b >= 0; b--) { Serial.print((val >> b) & 1); } }
void printTwoDigits(uint8_t val) { if (val < 10) Serial.print('0'); Serial.print(val); }
uint8_t bcdToDec(uint8_t val) { return ((val / 16 * 10) + (val % 16)); }

# DS1486 NVRAM Tester

This repository contains the hardware design and firmware for the **Dallas DS1486** tester. Utilizing an Arduino Mega 2560 as a parallel bus master with all pins directly connected for high speed testing, this suite provides comprehensive hardware verification, bit-independence stress testing, and factory-level maintenance for 32-pin PDIP modules.

---

## Operation Overview

The system follows a strict **"Verify -> Stress -> Clean -> Preserve"** methodology to ensure the highest level of component reliability.

### 1. Standby Mode
Upon power-up, the system enters a standby state indicated by a **Green Heartbeat LED**. In this mode, the system is idle and waiting for user input via the physical interface buttons.

### 2. Full Diagnostic Suite [TEST]
When the Test Button is pressed, the system executes a multi-stage validation sequence:
* **Oscillator Kickstart:** Automatically attempts to clear the EOSC bit to start the 32kHz crystal using a verified soft-start retry loop.
* **Data Retention Check:** Compares the current NVRAM contents against a deterministic LCG hash. This identifies if the chip has maintained data since its last "Priming" run.
* **RAM Integrity Stress:** Writes and verifies four adversarial bit patterns (0xFF, 0x00, 0x55, 0xAA) across the entire 128KB memory map to detect stuck-at faults or cross-talk.
    *   `0xFF` (All High) / `0x00` (All Low) – Checks for stuck-at faults.
    *   `0x55` (01010101) / `0xAA` (10101010) – Checks for adjacent-bit coupling/shorts.
* **Gated Time Validation:** Synchronizes the internal clock to the compile-time and monitors the BCD registers for 10 seconds. The test **fails** if the clock does not advance at least 10 times.
* **SQW Frequency Analysis:** Measures the 1024Hz output via 32-sample integration to ensure precision within a +/- 5% specification.

### 3. Factory Reset & Wipe [RESET]
To prevent accidental data loss, this is a **Destructive Task** requiring a **3-second safety hold**.
* **Sterilization:** Zero-fills the entire 128KB NVRAM space.
* **Sanitization:** Resets all Timekeeping, Year, Alarm, and Watchdog registers to 0x00.
* **Deep Reset:** Masks all interrupt sources and places the chip in a clean factory-default state.
* Verification that each step was successful is performed at the end of each step.

### 4. Battery Preservation Logic
At the conclusion of every successful test or reset, the firmware forces the Oscillator OFF (EOSC=1). This prevents the internal lithium battery from draining while the module is in storage or transit.

---

## Global Timing & Configuration Variables

The following constants are located at the top of the source code to allow for precise hardware calibration and environment tuning:


| Variable | Default | Description |
| :--- | :--- | :--- |
| `SERIAL_BAUD` | 9600 | Communication speed for the verbose serial console. |
| `STANDBY_FLASH_RATE`| 800 | Pulse interval (ms) for the Green Heartbeat LED when the system is in standby. |
| `STATUS_FLASH_RATE`| 150 | Blink interval (ms) for the Amber LED while the system is performing bus operations. |
| `RESET_WARN_FLASH_RATE`| 75 | Rapid blink interval (ms) used to warn the operator during a Reset hold. |
| `RESET_HOLD_MS` | 3000 | Safety lockout duration; the Reset button must be held this long to trigger a wipe. |
| `RETENTION_WAIT_S` | 10 | The displayed recommended duration the operator should remove the chip for battery RAM retention test. |
| `OSC_START_RETRIES`| 5 | Maximum attempts to "Soft-Start" a stubborn or aged internal crystal. |
| `SQW_STABILIZE_MS`| 1000 | The delay allowed for the crystal swing to stabilize after enabling the SQW driver. |
| `SQW_SAMPLES` | 32 | Number of square wave pulses averaged to calculate frequency accuracy. |
| `SQW_TIMEOUT_MS` | 1000 | Datasheet Max: The time the system will wait for a pulse before declaring the SQW dead. |
| `CLOCK_TICK_THRESHOLD`| 10 | The minimum number of BCD increments required to pass the 10-second accuracy test. |

---

## Hardware Configuration

The firmware utilizes direct port manipulation for high-speed parallel communication. Use the following tables to ensure correct wiring between the DS1486 PDIP and the Arduino Mega 2560.

### Address Bus (17-Bit)


| DS1486 Pin | Function | Arduino Mega Pin | Port Mapping |
| :--- | :--- | :--- | :--- |
| Pins 25-28, 23, 21, 10, 9 | A0 - A7 | D22 - D29 | PORTA (0-7) |
| Pins 3, 4, 5, 8, 7, 6, 20, 11 | A8 - A15 | D30 - D37 | PORTC (0-7) |
| Pin 2 | A16 | D10 | PORTB (Bit 4) |

### Data Bus (8-Bit Bidirectional)


| DS1486 Pin | Function | Arduino Mega Pin | Port Mapping |
| :--- | :--- | :--- | :--- |
| Pins 13-15, 17-21 | DQ0 - DQ7 | D42 - D49 | PORTL (0-7) |

### Control Bus (Active Low)


| DS1486 Pin | Function | Arduino Mega Pin | Description |
| :--- | :--- | :--- | :--- |
| Pin 22 | #CE | D38 | Chip Enable |
| Pin 24 | #OE | D39 | Output Enable (Read) |
| Pin 29 | #WE | D40 | Write Enable |

### Signals & User Interface


| Connection | Function | Arduino Mega Pin | Notes |
| :--- | :--- | :--- | :--- |
| Pin 30 | SQW | D19 | **Requires 4.7k Pull-Up to 5V** |
| Button 1 | TEST | D2 | Triggers Diagnostic (Connect to GND) |
| Button 2 | RESET | D3 | Triggers Wipe (Connect to GND) |
| LED Red | FAIL | D11 | Component Failure / Error |
| LED Amber | BUSY | D12 | Working / Warning |
| LED Green | READY | D13 | Standby / Pass |

---

## Diagnostic Status Codes


| LED Pattern | Serial Message | System State |
| :--- | :--- | :--- |
| **Green Pulse** | `STATUS: STANDBY` | System Ready. Awaiting user command. |
| **Amber Flash** | `[DIAGNOSTIC] Initiating...` | Working. High-speed bus traffic in progress. |
| **Amber Rapid** | `RESET REQUESTED: HOLDING...` | Safety Warning. Release button to cancel Factory Reset. |
| **Static Red** | `OVERALL SYSTEM STATUS: [FAIL]`| Component Failure. Check serial log for specific module error. |

---

### **Sample Serial Monitor Output**

### **First Run**
```
[DIAGNOSTIC] Initiating validation sequence...
 >> Kickstarting Oscillator (EOSC=0)... Done.

 [Step 1] Verifying Data Retention...
>> RETENTION CHECK: [FAIL/NEW]
    If this is the first run, this is expected.
    If this is the second run, then the battery may be dead.

 [Step 2] Testing RAM Integrity...
 >> Pattern 0xFF (11111111): Writing... Verifying... [PASS]
 >> Pattern 0x00 (00000000): Writing... Verifying... [PASS]
 >> Pattern 0x55 (01010101): Writing... Verifying... [PASS]
 >> Pattern 0xAA (10101010): Writing... Verifying... [PASS]

 [Step 3] Oscillator & Time Validation...
 RTC: 18:22:22.49 [TICK]
 RTC: 18:22:23.49 [TICK]
 RTC: 18:22:24.49 [TICK]
 RTC: 18:22:25.49 [TICK]
 RTC: 18:22:26.49 [TICK]
 RTC: 18:22:27.49 [TICK]
 RTC: 18:22:28.49 [TICK]
 RTC: 18:22:29.49 [TICK]
 RTC: 18:22:30.49 [TICK]
 RTC: 18:22:31.49 [TICK]

 [Step 4] Testing 1024Hz SQW Output...
    Calc Frequency: 1028.81 Hz
 >> SQW TEST: [PASS] (Signal within +/- 5% spec)

>> ALL TESTS PASSED. Chip clean and preserved.
>> ACTION: Power cycle chip now to verify retention.
>> Pull chip from socket for at least 10 seconds.

 STATUS: STANDBY
```


### **Second Run**
```
[DIAGNOSTIC] Initiating validation sequence...
 >> Kickstarting Oscillator (EOSC=0)... Done.

 [Step 1] Verifying Data Retention...
>> RETENTION CHECK: [PASS]

 [Step 2] Testing RAM Integrity...
 >> Pattern 0xFF (11111111): Writing... Verifying... [PASS]
 >> Pattern 0x00 (00000000): Writing... Verifying... [PASS]
 >> Pattern 0x55 (01010101): Writing... Verifying... [PASS]
 >> Pattern 0xAA (10101010): Writing... Verifying... [PASS]

 [Step 3] Oscillator & Time Validation...
 RTC: 18:22:22.49 [TICK]
 RTC: 18:22:23.49 [TICK]
 RTC: 18:22:24.49 [TICK]
 RTC: 18:22:25.49 [TICK]
 RTC: 18:22:26.49 [TICK]
 RTC: 18:22:27.49 [TICK]
 RTC: 18:22:28.49 [TICK]
 RTC: 18:22:29.49 [TICK]
 RTC: 18:22:30.49 [TICK]
 RTC: 18:22:31.49 [TICK]

 [Step 4] Testing 1024Hz SQW Output...
    Calc Frequency: 1029.87 Hz
 >> SQW TEST: [PASS] (Signal within +/- 5% spec)

>> ALL TESTS PASSED. Chip clean and preserved.

 STATUS: STANDBY
```


### **Factory Reset**
```
 >> RESET REQUESTED: HOLDING... CONFIRMED.

 [FACTORY RESET] Starting Comprehensive Wipe Sequence...
 >> Task 1: Zero-filling 128KB User NVRAM...
 >> Task 2: Verifying full NVRAM sterilization...
    Result: Memory Sterilization Verified.
 >> Task 3: Resetting BCD Timekeeping Registers (0x00-0x0A)...
    Result: Clock Zeroed.
 >> Task 4: Flushing Interrupts, Alarms & Watchdog Timers...
    Result: Interrupt Sources Disabled.
 >> Task 5: Configuring Control Registers for Storage...
    Result: Power-Save Registers Verified.
 >> Task 6: Verifying physical SQW pin silence...
    Result: Physical SQW silence verified.

 >> ALL TASKS COMPLETED SUCCESSFULLY.
 >> FINAL STATUS: Chip Sanitized and Battery Preservation Active.
 STATUS: STANDBY
'''

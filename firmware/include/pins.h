#pragma once

#include <Arduino.h>

// ============================================================================
// Arduino MKR Zero Pin Map (Verified vs https://esp32.co.uk/arduino-mkr-zero-pinout/)
// Logic voltage: 3.3 V ONLY. Max current per GPIO: 7 mA.
// ============================================================================

// --- User Push-Buttons (Active LOW, INPUT_PULLUP, External Interrupt capable) ---
constexpr uint8_t PIN_BTN_START   = 0;   // D0 (PA22): START / Next phase
constexpr uint8_t PIN_BTN_ACK     = 1;   // D1 (PA23): ACK / Meds given / Silence alarm

// --- Audible Alarm Output ---
constexpr uint8_t PIN_BUZZER      = 2;   // D2 (PA10): PT-2040PO piezo via 100 ohm to GND

// --- Visual Status & Alarm LEDs (330 ohm series resistor to GND, ~3.6-4.2 mA) ---
constexpr uint8_t PIN_LED_GREEN   = 3;   // D3 (PA11): Green LED (Ready / Active OK)
constexpr uint8_t PIN_LED_YELLOW  = 4;   // D4 (PB10): Yellow LED (Waiting / Caution)
constexpr uint8_t PIN_LED_RED     = 5;   // D5 (PB11): Red LED (Urgent Alarm / Error)

// --- 4-Bit DIP Switch (Active LOW, INPUT_PULLUP) ---
constexpr uint8_t PIN_DIP_0       = 6;   // D6 (PA20): ON = Fast 15 s post-med demo timer
constexpr uint8_t PIN_DIP_1       = 7;   // D7 (PA21): ON = Log all 3 formats (CSV+BIN+JSL)
constexpr uint8_t PIN_DIP_2       = A3;  // A3/D18 (PA04): ON = 5 s logging interval override
constexpr uint8_t PIN_DIP_3       = A4;  // A4/D19 (PA05): ON = Raw 100 Hz PPG stream ($RAW)

// --- Analog PPG Front-End Inputs (0 - 3.3 V MAX! Scale +/-9V TL084 out!) ---
constexpr uint8_t PIN_PPG_IR      = A1;  // A1/D16 (PB02): IR channel (TL084 Pin 1)
constexpr uint8_t PIN_PPG_RED     = A2;  // A2/D17 (PB03): Red channel (TL084 Pin 7)

// --- Analog Front-End Power Enable (Optional transistor/MOSFET gate) ---
constexpr uint8_t PIN_AFE_EN      = A5;  // A5/D20 (PA06): HIGH during CHECK/MEASURE

// --- Built-in / Hardware Serial / Storage / Battery ---
// Serial  -> Native USB CDC (115200 baud)
// Serial1 -> Hardware UART on D13 (RX, PB23) and D14 (TX, PB22) for CH340
// microSD -> Dedicated internal SPI1 via SDCARD_SS_PIN
// LED_BUILTIN -> Internal pin 32 (PB08)
// ADC_BATTERY -> Internal LiPo voltage divider

// --- ADC Parameters ---
constexpr uint8_t  ADC_BITS       = 12;
constexpr uint16_t ADC_MAX        = 4095;
constexpr float    ADC_VREF       = 3.3f;
constexpr uint16_t PPG_SAMPLE_HZ  = 100;
constexpr uint16_t PPG_SAMPLE_MS  = 10;

#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

// ========== COMPILATION ==========
// 0: run the CS20 machine
// 1: run the AUnit tests
#ifndef RUN_TESTS
#define RUN_TESTS 0
#endif
// Require RUN_TESTS 1
// Sweep every operation x every A,B on the real breadboard (3072 cases, ~15-20 s)
#ifndef RUN_HARDWARE_TESTS
#define RUN_HARDWARE_TESTS 0
#endif

// ========== TIMING / SERIAL ==========
#define SERIAL_BAUD   9600
#define DEBOUNCE_MS   30
#define SETTLE_MS     5          // delay before reading C

// ========== PIN ASSIGNMENT ==========
const uint8_t AB_PIN     = 2;
const uint8_t OP_PIN     = 3;
const uint8_t CLK_PIN    = 4;
const uint8_t C_PINS[4]  = {8, 9, 10, 11};   // index 0 = least significant bit
const uint8_t BUTTON_PIN = 12;

// ========== OTHER CONSTANTS ==========
// const uint8_t NUM_DATA         = 16;
const uint8_t NUM_INSTRUCTIONS = 16;

#endif

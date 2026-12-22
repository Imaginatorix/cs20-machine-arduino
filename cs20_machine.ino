// ===================================================
// ========== CS20 Machine (Arduino Uno R3) ==========
// ===================================================
// config.h        - settings and constants
// machine.[h/cpp] - all logic
// io.[h/cpp]      - breadboard communication + Serial logging
// tests.cpp       - AUnit tests

#include <Arduino.h>
#include "config.h"
#include "machine.h"
#include "io.h"

#if RUN_TESTS
// ========== Run Tests ==========
#include <AUnit.h>

void setup() {
  Serial.begin(SERIAL_BAUD);
  // Serial.begin(115200);
  delay(1000);
  aunit::TestRunner::setTimeout(120); // seconds for the whole run; 0 = no limit
#if RUN_HARDWARE_TESTS
  breadboard_begin(&ARDUINO_API);
#endif
}

void loop() {
  aunit::TestRunner::run();
}

#else
// ========== Run CS20 Machine ==========
static Machine machine;
static Debouncer button;

static uint8_t hardware_compute(uint8_t opcode, uint8_t a, uint8_t b) {
  return breadboard_compute(&ARDUINO_API, opcode, a, b);
}

static void reset_all() {
  machine_reset(&machine);
  breadboard_load(&ARDUINO_API, 0, 0, 0);
}

void setup() {
  Serial.begin(SERIAL_BAUD);

  breadboard_begin(&ARDUINO_API);
  ARDUINO_API.pin_mode(BUTTON_PIN, HARDWARE_INPUT);
  debouncer_init(&button);

  machine_init(&machine, DMU_INIT, PROGRAM);
  reset_all();
  Serial.println(F("\n*** CS20 machine has been reset. DMU restored. ***"));

  print_machine_instructions();
  print_imu(&machine.imu);
  print_dmu(&machine.dmu);
}

void loop() {
  // See into memory
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'd') {
      print_dmu(&machine.dmu);
    } else if (c == 'i') {
      print_imu(&machine.imu);
    } else if (c == 'r') {
      reset_all();
      print_dmu(&machine.dmu);
    }
  }

  bool reading = ARDUINO_API.read_pin(BUTTON_PIN) == 1;
  if (debouncer_update(&button, reading, millis(), DEBOUNCE_MS)) {
    Step step = machine_step(&machine, hardware_compute);
    print_step(step, &machine.dmu);
  }
}
#endif

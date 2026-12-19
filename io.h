#ifndef IO_H
#define IO_H

#include <stdint.h>
#include "machine.h"

// ========== Pin Interface ==========
#define HARDWARE_INPUT  0
#define HARDWARE_OUTPUT 1

struct HardwareApi {
  void (*pin_mode)(uint8_t pin, uint8_t mode);
  void (*write_pin)(uint8_t pin, uint8_t level);
  uint8_t (*read_pin)(uint8_t pin);
  void (*delay_ms)(unsigned long ms);
};

extern const HardwareApi ARDUINO_API;

// ========== Breadboard CPU ==========
void breadboard_begin(const HardwareApi* hal);
void breadboard_load(const HardwareApi* hal, uint8_t opcode, uint8_t a, uint8_t b);
uint8_t breadboard_read_c(const HardwareApi* hal);
uint8_t breadboard_compute(const HardwareApi* hal, uint8_t opcode, uint8_t a, uint8_t b);

// ========== Serial logging ==========
void print_machine_instructions();
void print_dmu(const DMU* dmu);
void print_imu(const IMU* imu);
void print_step(const Step& s, const DMU* dmu);

#endif

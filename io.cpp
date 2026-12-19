#include <Arduino.h>
#include "io.h"

// ========== Arduino Hardware API ==========
static void h_pin_mode(uint8_t pin, uint8_t mode) {
  pinMode(pin, mode == HARDWARE_OUTPUT ? OUTPUT : INPUT);
}

static void h_write(uint8_t pin, uint8_t level) {
  digitalWrite(pin, level ? HIGH : LOW);
}

static uint8_t h_read(uint8_t pin) {
  return digitalRead(pin) == HIGH ? 1 : 0;
}

static void h_delay(unsigned long ms){
  delay(ms);
}

const HardwareApi ARDUINO_API = {h_pin_mode, h_write, h_read, h_delay};

// ========== Breadboard CPU ==========
void breadboard_begin(const HardwareApi* hal) {
  // Set-up pin modes
  hal->pin_mode(AB_PIN, HARDWARE_OUTPUT);
  hal->pin_mode(OP_PIN, HARDWARE_OUTPUT);
  hal->pin_mode(CLK_PIN, HARDWARE_OUTPUT);
  for (uint8_t i=0; i<4; i++) {
    hal->pin_mode(C_PINS[i], HARDWARE_INPUT);
  }

  // Make clock/enable initially 0
  hal->write_pin(CLK_PIN, 0);
}
static String p_bin(uint16_t v, uint8_t bits);
void breadboard_load(const HardwareApi* hal, uint8_t opcode, uint8_t a, uint8_t b) {
  uint8_t a_rev = 0;
  for (uint8_t i=0; i<4; i++) {
    a_rev |= ((a >> i) & 1) << (3 - i);
  }
  uint8_t ab = (b << 4) | a_rev;

  uint8_t op_rev = 0;
  for (uint8_t i=0; i<4; i++) {
    op_rev |= ((opcode >> i) & 1) << (3 - i);
  }

  for (uint8_t bit=0; bit<8; bit++) {
    hal->write_pin(AB_PIN, (ab >> bit) & 1);
    hal->write_pin(OP_PIN, (op_rev >> bit) & 1);
    hal->write_pin(CLK_PIN, 1);
    hal->write_pin(CLK_PIN, 0);
  }
}

uint8_t breadboard_read_c(const HardwareApi* hal) {
  uint8_t c = 0;
  for (uint8_t i=0; i<4; i++) {
    c |= hal->read_pin(C_PINS[i]) << i;
  }
  return c & 0b00001111;
}

uint8_t breadboard_compute(const HardwareApi* hal, uint8_t opcode, uint8_t a, uint8_t b) {
  breadboard_load(hal, opcode, a, b);
  hal->delay_ms(SETTLE_MS);
  return breadboard_read_c(hal);
}

// ========== Serial Logging ==========
// Utils for printing binary stuff
static String p_bin(uint16_t v, uint8_t bits) {
  char buf[17];
  format_bin(buf, v, bits);
  return String(buf);
}

static String p_bin16(uint16_t w) {
  char buf[20];
  format_bin_grouped16(buf, w);
  return String(buf);
}

static String p_val(uint8_t v) {
  // "0101 (5)"
  return p_bin(v, 4) + " (" + String(v) + ")";
}

void print_machine_instructions() {
  Serial.println(F("Press the button to execute the next instruction."));
  Serial.println(F("Serial commands: 'd' = read DMU, 'i' = read IMU, 'r' = reset."));
}

void print_dmu(const DMU* dmu) {
  Serial.println(F("========== DMU contents =========="));
  for (uint8_t i=0; i<16; i++) {
    Serial.println("DMU[" + p_bin(i, 4) + "] = " + p_val(dmu_read(dmu, i)));
  }
  Serial.println(F("=================================="));
}

void print_imu(const IMU* imu) {
  Serial.println(F("========== IMU contents =========="));
  for (uint8_t i=0; i<16; i++) {
    Serial.println("DMU[" + p_bin(i, 4) + "] = " + p_val(imu_read(imu, i)));
  }
  Serial.println(F("=================================="));
}

void print_step(const Step& step, const DMU* dmu) {
  // Result of executing the current instruction
  const Result &results = step.results;

  if (step.restarted) {
    Serial.println(F("\n*** Restarting program from instruction 0. ***"));
  }

  Serial.println();
  Serial.println("Executing IMU[" + p_bin(step.pc, 4) + "] = " + p_bin16(results.iw));
  Serial.println("Operation: " + p_bin(results.iw_data.opcode, 4) + " (" + op_name(results.iw_data.opcode_) + (results.iw_data.vmode ? ", VALUE MODE)" : ", ADDRESS MODE)"));
  Serial.println();

  if (results.iw_data.opcode_ == OP_NOP) {
    Serial.println(F("  NOP: nothing executed, DMU unchanged."));
  } else if (results.iw_data.opcode_ == OP_UND) {
    Serial.println(F("  Undefined opcode: instruction skipped, DMU unchanged."));
  } else {
    if (results.iw_data.vmode) {
      Serial.println("  DMU[" + p_val(results.iw_data.dest) + "] <- DMU[" + p_val(results.iw_data.op1) + "] " + op_name(results.iw_data.opcode_) + p_val(results.b));
      Serial.println(                           "                <- "     + p_val(results.a)           + " "  + op_name(results.iw_data.opcode_) + " " + p_val(results.b));
      Serial.println(                           "                <- "     + p_val(results.cpu_expected));
    } else {
      Serial.println("  DMU[" + p_val(results.iw_data.dest) + "] <- DMU[" + p_val(results.iw_data.op1) + "] " + op_name(results.iw_data.opcode_) + " DMU[" + p_val(results.iw_data.op2) + "]");
      Serial.println(                           "                <- "     + p_val(results.a)           + " "  + op_name(results.iw_data.opcode_) + " " + p_val(results.b));
      Serial.println(                           "                <- "     + p_val(results.cpu_expected));
    }
    Serial.println();
    Serial.println("  [CPU READ] C=" + p_val(results.c));

    if (results.c == results.cpu_expected) {
      Serial.println(F("  [ASSERTION] PASS: Breadboard output matches expected result."));
    } else {
      Serial.println("  [ASSERTION] MISMATCH! expected " + p_bin(results.cpu_expected, 4) + " but breadboard gave " + p_bin(results.c, 4) + ".");
    }
  }

  if (step.machine_ended) {
    Serial.println(F("\n*** End of program (last instruction executed). ***"));
    print_dmu(dmu);
  }
  Serial.print(F("Next instruction: "));
  Serial.println(step.next_pc);
}

#ifndef MACHINE_H
#define MACHINE_H

#include <stdint.h>
#include "config.h"

// ========== OPCODES ==========
#define OP_NOP 0b0000
#define OP_NOT 0b0001
#define OP_OR  0b0010
#define OP_AND 0b0011
#define OP_ADD 0b0100
#define OP_NEG 0b0101
#define OP_SUB 0b0110
#define OP_UND 0b0111
#define VMODE  0b1000    // OR with an opcode to indicate value mode

// Build an instruction word: IW(opcode, dest, operand1, operand2)
#define IW(op, d, a, b) ((uint16_t)(((uint16_t)(op) << 12) | ((uint16_t)(d) << 8) | ((uint16_t)(a) << 4)  | ((uint16_t)(b))))

struct IW_data {
  uint8_t opcode;   // IW[15:12]
  uint8_t opcode_;  // '0'+IW[14:12]
  uint8_t dest;     // IW[11:8]
  uint8_t op1;      // IW[7:4]
  uint8_t op2;      // IW[3:0]
  bool vmode;       // IW[15]
};

IW_data decode(uint16_t iw);
const char* op_name(uint8_t opcode_);

// ========== Memory Units ==========
struct DMU {
  uint8_t w[16]; // 16 words * 4 bits
};

struct IMU {
  uint16_t w[NUM_INSTRUCTIONS]; // 16 words * 16 bits
};

void dmu_load(DMU* dmu, const uint8_t dmu_init[16]);
uint8_t dmu_read(const DMU* dmu, uint8_t idx);
void dmu_write(DMU* dmu, uint8_t idx, uint8_t value);
void imu_load(IMU* imu, const uint16_t program[NUM_INSTRUCTIONS]);
uint16_t imu_read(const IMU* imu, uint8_t idx);

// Initial Values
extern const uint8_t DMU_INIT[16];
extern const uint16_t PROGRAM[NUM_INSTRUCTIONS];

// ========== CPU Assertion ==========
uint8_t cpu_expected(uint8_t opcode_, uint8_t a, uint8_t b);

// ========== The Whole CS20 Machine Arduino Part ==========
struct Machine {
  DMU dmu;
  IMU imu;
  uint8_t pc; // program counter
  bool ended;
  const uint8_t* dmu_init;
};

// CPU is injected: Hardware -> Breadboard, Tests -> Simulated
typedef uint8_t (*CpuComputeFn)(uint8_t opcode, uint8_t a, uint8_t b);

// All things required to describe execution result
struct Result {
  uint16_t iw;
  IW_data iw_data;
  uint8_t a, b, c;
  uint8_t cpu_expected;
  bool dest_updated;
};

struct Step {
  uint8_t pc;
  Result results;
  bool restarted;
  bool machine_ended;
  uint8_t next_pc;
};

void machine_init(Machine* m, const uint8_t dmu_init[16], const uint16_t program[NUM_INSTRUCTIONS]);
void machine_reset(Machine* m);
Result execute_instruction(Machine* m, uint8_t pc, CpuComputeFn hardware_compute);
Step machine_step(Machine* m, CpuComputeFn hardware_compute);

// ========== Button ==========
struct Debouncer {
  bool last_stable;
  bool last_read;
  unsigned long last_change;
};

void debouncer_init(Debouncer* d);
bool debouncer_update(Debouncer* d, bool reading, unsigned long now_ms, unsigned long debounce_ms);

// ========== Bit Formatting ==========
void format_bin(char* out, uint16_t v, uint8_t bits);
void format_bin_grouped16(char* out, uint16_t w); // "0001 1110 0001 0010"

#endif

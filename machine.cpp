#include "machine.h"

// ========== Instruction Words ==========
IW_data decode(uint16_t iw) {
  IW_data iw_data;
  iw_data.opcode = (iw >> 12) & 0b00001111;
  iw_data.opcode_ = iw_data.opcode & 0b00000111;
  iw_data.dest = (iw >> 8) & 0b00001111;
  iw_data.op1 = (iw >> 4) & 0b00001111;
  iw_data.op2 = iw & 0b00001111;
  iw_data.vmode = (iw_data.opcode & VMODE) != 0;
  return iw_data;
}

const char* op_name(uint8_t opcode_) {
  switch (opcode_ & 0b00000111) {
    case OP_NOP:
      return "NOP";
    case OP_NOT:
      return "NOT";
    case OP_OR:
      return "OR";
    case OP_AND:
      return "AND";
    case OP_ADD:
      return "ADD";
    case OP_NEG:
      return "NEG";
    case OP_SUB:
      return "SUB";
    default:
      return "UNDEFINED";
  }
}

// ========== Memory Units ==========
void dmu_load(DMU* dmu, const uint8_t dmu_init[16]) {
  for (uint8_t i=0; i<16; i++) {
    dmu->w[i] = dmu_init[i] & 0b00001111;
  }
}
uint8_t dmu_read(const DMU* dmu, uint8_t idx) {
  return dmu->w[idx & 0b00001111] & 0b00001111;
}
void dmu_write(DMU* dmu, uint8_t idx, uint8_t value) {
  dmu->w[idx & 0b00001111] = value & 0b00001111;
}

void imu_load(IMU* imu, const uint16_t program[NUM_INSTRUCTIONS]) {
  for (uint8_t i=0; i<NUM_INSTRUCTIONS; i++) {
    imu->w[i] = program[i];
  }
}
uint16_t imu_read(const IMU* imu, uint8_t idx) {
  return imu->w[idx & 0b00001111];
}

// Initial DMU
const uint8_t DMU_INIT[16] = {
  0b0000, 0b0001, 0b0010, 0b0011,
  0b0100, 0b0101, 0b0110, 0b0111,
  0b1000, 0b1001, 0b1010, 0b1010,
  0b1100, 0b1101, 0b1110, 0b1111,
};

// Test program
// const uint16_t PROGRAM[16] = {
//   IW(OP_NOP,         0b0000, 0b0000, 0b0000),
//   IW(OP_NOT,         0b0001, 0b0001, 0b0001),
//   IW(OP_OR ,         0b0010, 0b0010, 0b0010),
//   IW(OP_AND,         0b0011, 0b0011, 0b0011),
//   IW(OP_ADD,         0b0100, 0b0100, 0b0100),
//   IW(OP_NEG,         0b0101, 0b0101, 0b0101),
//   IW(OP_SUB,         0b0110, 0b0110, 0b0110),
//   IW(OP_UND,         0b0111, 0b0111, 0b0111),
//   IW(OP_NOP | VMODE, 0b1000, 0b1000, 0b1000),
//   IW(OP_NOT | VMODE, 0b1001, 0b1001, 0b1001),
//   IW(OP_OR  | VMODE, 0b1010, 0b1010, 0b1010),
//   IW(OP_AND | VMODE, 0b1011, 0b1011, 0b1011),
//   IW(OP_ADD | VMODE, 0b1100, 0b1100, 0b1100),
//   IW(OP_NEG | VMODE, 0b1101, 0b1101, 0b1101),
//   IW(OP_SUB | VMODE, 0b1110, 0b1110, 0b1110),
//   IW(OP_UND | VMODE, 0b1111, 0b1111, 0b1111),
// };
// const uint16_t PROGRAM[16] = {
//   IW(OP_NOT,         14, 1, 2),        // 0:  DMU[14] <- NOT DMU[2]
//   IW(OP_ADD,          7, 1, 5),        // 1:  DMU[7]  <- DMU[1] + DMU[5]
//   IW(OP_AND | VMODE,  8, 5, 0b1110),   // 2:  DMU[8]  <- DMU[5] & 1110
//   IW(OP_OR,           9, 1, 2),        // 3:  DMU[9]  <- DMU[1] | DMU[2]
//   IW(OP_SUB,         10, 5, 1),        // 4:  DMU[10] <- DMU[5] - DMU[1]
//   IW(OP_NEG,         11, 0, 2),        // 5:  DMU[11] <- -DMU[2]
//   IW(OP_ADD | VMODE, 12, 5, 0b1111),   // 6:  DMU[12] <- DMU[5] + 15   (overflow)
//   IW(OP_SUB | VMODE, 13, 1, 0b0010),   // 7:  DMU[13] <- DMU[1] - 2    (underflow)
//   IW(OP_NOT | VMODE, 15, 0, 0b0101),   // 8:  DMU[15] <- NOT 0101
//   IW(OP_NEG | VMODE,  3, 0, 0b0011),   // 9:  DMU[3]  <- -0011
//   IW(OP_OR  | VMODE,  4, 1, 0b1100),   // 10: DMU[4]  <- DMU[1] | 1100
//   IW(OP_NOP,          0, 0, 0),        // 11: no operation
//   IW(OP_ADD,          2, 3, 4),        // 12: DMU[2]  <- DMU[3] + DMU[4]
//   IW(OP_UND,          1, 1, 1),        // 13: undefined opcode (skipped)
//   IW(OP_AND,          1, 5, 6),        // 14: DMU[1]  <- DMU[5] & DMU[6]
//   IW(OP_SUB,          0, 6, 5)         // 15: DMU[0]  <- DMU[6] - DMU[5]
// };
const uint16_t PROGRAM[16] = {
  IW(OP_NOP            ,  0,  3,      5),   // 0: skipped
  IW(OP_NOT            ,  1,  3,      5),   // 1: NOT 5 = 10        (uses B only; A is 3)
  IW(OP_OR             ,  2,  5,      3),   // 2: 5 | 3 = 7
  IW(OP_AND            ,  3, 13,      7),   // 3: 13 & 7 = 5
  IW(OP_ADD            ,  4,  7,      5),   // 4: 7 + 5 = 12
  IW(OP_NEG            ,  5,  2,      3),   // 5: -DMU[3] = -5 = 11  (uses results of instr 2 and 3)
  IW(OP_SUB            ,  6,  1,     13),   // 6: 10 - 13 = 13       (underflow)
  IW(OP_UND            ,  7,  1,      2),   // 7: skipped
  IW(OP_NOP  | VMODE   ,  8,  1, 0b0011),   // 8: skipped
  IW(OP_NOT  | VMODE   ,  9, 14, 0b0101),   // 9: NOT 0101 = 1010
  IW(OP_OR   | VMODE   , 10, 12, 0b0110),   // 10: 12 | 6 = 14
  IW(OP_AND  | VMODE   , 11,  9, 0b1101),   // 11: 10 & 13 = 8
  IW(OP_ADD  | VMODE   , 12, 10, 0b1111),   // 12: 14 + 15 = 13      (overflow)
  IW(OP_NEG  | VMODE   , 13,  2, 0b1000),   // 13: -8 = 8            (edge case)
  IW(OP_SUB  | VMODE   , 14,  3, 0b1001),   // 14: 5 - 9 = 12        (underflow)
  IW(OP_UND  | VMODE   , 15,  3, 0b0100),   // 15: skipped
};

// ========== CPU Assertion ==========
uint8_t cpu_expected(uint8_t op3, uint8_t a, uint8_t b) {
  switch (op3) {
    case OP_NOT:
      return (~b) & 0b00001111;
    case OP_OR:
      return (a | b) & 0b00001111;
    case OP_AND:
      return (a & b) & 0b00001111;
    case OP_ADD:
      return (a + b) & 0b00001111;
    case OP_NEG:
      return (uint8_t)(-b) & 0b00001111;
    case OP_SUB:
      return (a - b) & 0b00001111;
    default:
      return 0;
  }
}

// ========== The Whole CS20 Machine Arduino Part ==========
void machine_init(Machine* m, const uint8_t dmu_init[16], const uint16_t program[NUM_INSTRUCTIONS]) {
  m->dmu_init = dmu_init;
  imu_load(&m->imu, program);
  machine_reset(m);
}

void machine_reset(Machine* m) {
  dmu_load(&m->dmu, m->dmu_init);
  m->pc = 0;
  m->ended = false;
}

Result execute_instruction(Machine* m, uint8_t pc, CpuComputeFn hardware_compute) {
  Result results = {};

  results.iw = imu_read(&m->imu, pc);
  results.iw_data = decode(results.iw);

  if (results.iw_data.opcode_ == OP_NOP || results.iw_data.opcode_ == OP_UND) {
    results.dest_updated = false;
    return results;
  }

  // Get a, b, c, dest_updated
  results.a = dmu_read(&m->dmu, results.iw_data.op1);
  if (results.iw_data.vmode) {
    results.b = results.iw_data.op2;
  } else {
    results.b = dmu_read(&m->dmu, results.iw_data.op2);
  }

  results.c = hardware_compute(results.iw_data.opcode, results.a, results.b) & 0b00001111;
  results.cpu_expected = cpu_expected(results.iw_data.opcode_, results.a, results.b);

  dmu_write(&m->dmu, results.iw_data.dest, results.c);
  results.dest_updated = true;
  return results;
}

Step machine_step(Machine* m, CpuComputeFn hardware_compute) {
  Step step = {};

  if (m->ended) {
    machine_reset(m);
    step.restarted = true;
  }

  step.pc = m->pc;
  step.results = execute_instruction(m, m->pc, hardware_compute);

  if (m->pc == NUM_INSTRUCTIONS-1) {
    m->ended = true;
    step.machine_ended = true;
  } else {
    m->pc++;
  }
  step.next_pc = m->ended ? 0 : m->pc;

  return step;
}

// ========== Button ==========
void debouncer_init(Debouncer* d) {
  d->last_stable = false;
  d->last_read = false;
  d->last_change = 0;
}

bool debouncer_update(Debouncer* d, bool reading, unsigned long now_ms, unsigned long debounce_ms) {
  if (reading != d->last_read) {
    d->last_change = now_ms;
    d->last_read = reading;
  }

  if ((now_ms - d->last_change) > debounce_ms && reading != d->last_stable) {
    d->last_stable = reading;
    if (d->last_stable) {
      return true;
    }
  }
  return false;
}

// ========== Bit Formatting ==========
void format_bin(char* out, uint16_t v, uint8_t bits) {
  for (uint8_t i=0; i<bits; i++) {
    out[i] = ((v >> (bits - 1 - i)) & 1) ? '1' : '0';
  }
  out[bits] = '\0';
}

void format_bin_grouped16(char* out, uint16_t w) {
  uint8_t k = 0;
  for (int8_t g=3; g >= 0; g--) {
    format_bin(out + k, (w >> (g * 4)) & 0xF, 4);
    k += 4;
    if (g) out[k++] = ' ';
  }
  out[k] = '\0';
}

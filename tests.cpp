// ===================================================
// ========== AUnit tests for the CS20 machine =======
// ===================================================
// Compiled only when RUN_TESTS is 1 in config.h. Needs the AUnit library.
// Open the Serial Monitor at 115200 baud.
//
// The tests never trust the code under test to grade itself: every expected
// ALU result comes from `oracle()` below, an independent reference written
// differently from cpu_expected().
//
// The Uno only has 2 KB of RAM and every test() uses some of it. If the IDE
// reports that the sketch uses too much dynamic memory, set some groups to 0
// (here, or with -D flags) and run the groups in several uploads.

#include <Arduino.h>
#include "config.h"

#if RUN_TESTS

#include <AUnit.h>
#include <string.h>
#include <limits.h>
#include "machine.h"
#include "io.h"

// Which tests to build. 0 = all groups; 1..5 = only that group (saves RAM/flash):
//   1 bits + decode   2 cpu_expected (ALU)   3 memory + program
//   4 executor + machine   5 config, debouncer, breadboard on fake pins
// Change it here, or add `#define TEST_GROUP 3` to config.h.
#ifndef TEST_GROUP
#define TEST_GROUP 0
#endif
#ifndef TESTS_BITS_DECODE
#define TESTS_BITS_DECODE (TEST_GROUP == 0 || TEST_GROUP == 1)
#endif
#ifndef TESTS_ALU
#define TESTS_ALU         (TEST_GROUP == 0 || TEST_GROUP == 2)
#endif
#ifndef TESTS_MEMORY
#define TESTS_MEMORY      (TEST_GROUP == 0 || TEST_GROUP == 3)
#endif
#ifndef TESTS_MACHINE
#define TESTS_MACHINE     (TEST_GROUP == 0 || TEST_GROUP == 4)
#endif
#ifndef TESTS_IO
#define TESTS_IO          (TEST_GROUP == 0 || TEST_GROUP == 5)
#endif

#define UNUSED __attribute__((unused))

// ---------------------------------------------------
// How checks work (this keeps the sketch small enough for an Uno)
//   * Every check is EQ()/EQS(): it only COUNTS a failure and prints the line,
//     the value it got and the value it wanted (first few per test).
//   * Each test then makes ONE AUnit assertion at the end ("no failures").
//   * All tests share ONE class (FnTest) that holds a function pointer. With
//     AUnit's test() macro every test gets its own class and vtable, which on
//     AVR costs 22 bytes of RAM per test instead of 12 here.
// Write a test as:   unit(my_test_name) { ...EQ(a, b)...; }
// ---------------------------------------------------
#define MAX_NOTES 5
static uint16_t g_fail;                              // failures in the running test

UNUSED static void expect_eq(int actual, int expected, int line) {
  if (actual == expected) return;
  if (g_fail < MAX_NOTES) {
    Serial.print(F("  line "));  Serial.print(line);
    Serial.print(F(": got "));   Serial.print((unsigned int)actual);
    Serial.print(F(" want "));   Serial.println((unsigned int)expected);
  }
  g_fail++;
}
#define EQ(actual, expected) expect_eq((int)(actual), (int)(expected), __LINE__)

UNUSED static void expect_str(const char* actual, const __FlashStringHelper* expected, int line) {
  if (strcmp_P(actual, (const char*)expected) == 0) return;
  if (g_fail < MAX_NOTES) {
    Serial.print(F("  line "));  Serial.print(line);
    Serial.print(F(": got \"")); Serial.print(actual);
    Serial.print(F("\" want \"")); Serial.print(expected); Serial.println('"');
  }
  g_fail++;
}
#define EQS(actual, expected) expect_str((actual), (expected), __LINE__)

class FnTest : public aunit::TestOnce {
 public:
  FnTest(const __FlashStringHelper* name, void (*fn)()) : mFn(fn) { init(name); }
  void once() override {
    g_fail = 0;
    mFn();
    assertEqual((long)g_fail, 0L);                   // the one AUnit assertion per test
  }
 private:
  void (*mFn)();
};

#define unit(name)                                                              \
  static void name##_body();                                                    \
  static const char name##_nm[] PROGMEM = #name;                                \
  static FnTest name##_test((const __FlashStringHelper*)name##_nm, name##_body); \
  static void name##_body()

// ===================================================
// ================== shared helpers =================
// ===================================================

// Distinct value in every DMU cell (7 is coprime with 16), so a mix-up of
// addresses cannot go unnoticed.
UNUSED static const uint8_t T[16] = {3, 10, 1, 8, 15, 6, 13, 4, 11, 2, 9, 0, 7, 14, 5, 12};

// Independent reference ALU (4-bit). op3 = operation without the value-mode bit.
UNUSED static uint8_t bitwise(uint8_t a, uint8_t b, bool is_or) {
  uint8_t r = 0;
  for (uint8_t i = 0; i < 4; i++) {
    bool x = (a >> i) & 1;
    bool y = (b >> i) & 1;
    if (is_or ? (x || y) : (x && y)) r |= (1 << i);
  }
  return r;
}

UNUSED static uint8_t oracle(uint8_t op3, uint8_t a, uint8_t b) {
  switch (op3) {
    case OP_NOT: return 15 - b;              // NOT acts on B only
    case OP_OR:  return bitwise(a, b, true);
    case OP_AND: return bitwise(a, b, false);
    case OP_ADD: return (a + b) % 16;
    case OP_NEG: return (16 - b) % 16;       // NEG acts on B only
    case OP_SUB: return (a + 16 - b) % 16;
    default:     return 0;                   // NOP / undefined
  }
}

// Prints the first few mismatches of a sweep so a failure says which inputs.
UNUSED static void note(const __FlashStringHelper* what, long x, long y, long got, long want) {
  Serial.print(F("  MISMATCH "));  Serial.print(what);
  Serial.print(F(" ("));           Serial.print(x);
  Serial.print(F(", "));           Serial.print(y);
  Serial.print(F(") got="));       Serial.print(got);
  Serial.print(F(" want="));       Serial.println(want);
}

// ----- CPUs that can be injected into the executor -----
UNUSED static uint8_t good_cpu(uint8_t op, uint8_t a, uint8_t b) { return oracle(op & 7, a, b); }
UNUSED static uint8_t zero_cpu(uint8_t, uint8_t, uint8_t)         { return 0; }
UNUSED static uint8_t ones_cpu(uint8_t, uint8_t, uint8_t)         { return 0xFF; }

static uint8_t g_calls, g_op, g_a, g_b;                           // what the CPU was asked
UNUSED static uint8_t spy_cpu(uint8_t op, uint8_t a, uint8_t b) {
  g_calls++; g_op = op; g_a = a; g_b = b;
  return oracle(op & 7, a, b);
}

UNUSED static void blank_program(uint16_t p[NUM_INSTRUCTIONS]) {
  for (uint8_t i = 0; i < NUM_INSTRUCTIONS; i++) p[i] = IW(OP_NOP, 0, 0, 0);
}

// Machine whose IMU[0] = iw (rest NOP) and DMU = init; runs just instruction 0.
UNUSED static Result exec_one(Machine* m, uint16_t iw, CpuComputeFn cpu, const uint8_t* init) {
  uint16_t prog[NUM_INSTRUCTIONS];
  blank_program(prog);
  prog[0] = iw;
  machine_init(m, init, prog);
  return execute_instruction(m, 0, cpu);
}

// Independent reference run of PROGRAM from DMU_INIT. It is written without decode(),
// dmu_*() or cpu_expected(), so these tests keep working whatever data and program you
// put in machine.cpp.
//   final_dmu[] = memory after all instructions,  c[n] = value instruction n wrote,
//   ran[n] = instruction n executed (false for NOP and undefined opcodes)
UNUSED static void ref_run(uint8_t final_dmu[16], uint8_t c[16], bool ran[16]) {
  for (uint8_t i = 0; i < 16; i++) final_dmu[i] = DMU_INIT[i] & 15;
  for (uint8_t n = 0; n < NUM_INSTRUCTIONS; n++) {
    uint16_t iw = PROGRAM[n];
    uint8_t opcode = (iw >> 12) & 15, dest = (iw >> 8) & 15, op1 = (iw >> 4) & 15, op2 = iw & 15;
    uint8_t op3 = opcode & 7;
    ran[n] = (op3 != 0 && op3 != 7);
    c[n] = 0;
    if (!ran[n]) continue;
    uint8_t a = final_dmu[op1];
    uint8_t b = (opcode & 8) ? op2 : final_dmu[op2];
    c[n] = oracle(op3, a, b);
    final_dmu[dest] = c[n];
  }
}

// ===================================================
// ============ group 1: bits + decode ===============
// ===================================================
#if TESTS_BITS_DECODE

unit(bits_format_bin_every_nibble) {
  char buf[8];
  for (uint8_t v = 0; v < 16; v++) {
    format_bin(buf, v, 4);
    for (uint8_t i = 0; i < 4; i++) EQ(buf[i], ((v >> (3 - i)) & 1) ? '1' : '0');
    EQ(buf[4], 0);                                   // NUL-terminated
  }
}

unit(bits_format_bin_widths_and_masking) {
  char buf[20];
  format_bin(buf, 0b1, 1);       EQS(buf, F("1"));
  format_bin(buf, 0b10, 2);      EQS(buf, F("10"));
  format_bin(buf, 0b101, 3);     EQS(buf, F("101"));
  format_bin(buf, 0x1F, 4);      EQS(buf, F("1111"));                    // high bits ignored
  format_bin(buf, 0xA5C3, 16);   EQS(buf, F("1010010111000011"));
  format_bin(buf, 0, 16);        EQS(buf, F("0000000000000000"));
  format_bin(buf, 0xFFFF, 16);   EQS(buf, F("1111111111111111"));
  format_bin(buf, 5, 0);         EQS(buf, F(""));
}

static void grouped_case(uint16_t w, const __FlashStringHelper* want, int line) {
  char buf[22];
  memset(buf, 'X', sizeof buf);
  format_bin_grouped16(buf, w);
  expect_str(buf, want, line);
  expect_eq(buf[20], 'X', line);                     // wrote at most 20 bytes (19 + NUL)
}

unit(bits_grouped16_format_and_no_overrun) {
  grouped_case(0b0001111000010010, F("0001 1110 0001 0010"), __LINE__);
  grouped_case(0xFFFF,             F("1111 1111 1111 1111"), __LINE__);
  grouped_case(0x8001,             F("1000 0000 0000 0001"), __LINE__);
  grouped_case(0x0000,             F("0000 0000 0000 0000"), __LINE__);
  grouped_case(0xA5C3,             F("1010 0101 1100 0011"), __LINE__);
}

unit(decode_spec_examples) {
  IW_data d = decode(0b0001111000010010);            // NOT
  EQ(d.opcode, 0b0001); EQ(d.opcode_, OP_NOT); EQ(d.dest, 14); EQ(d.op1, 1); EQ(d.op2, 2); EQ(d.vmode, 0);
  d = decode(0b0100011100010101);                    // ADD
  EQ(d.opcode, 0b0100); EQ(d.opcode_, OP_ADD); EQ(d.dest, 7);  EQ(d.op1, 1); EQ(d.op2, 5); EQ(d.vmode, 0);
  d = decode(0b1011100001011110);                    // AND, value mode
  EQ(d.opcode, 0b1011); EQ(d.opcode_, OP_AND); EQ(d.dest, 8);  EQ(d.op1, 5); EQ(d.op2, 14); EQ(d.vmode, 1);
}

unit(decode_every_opcode) {
  for (uint8_t opcode = 0; opcode < 16; opcode++) {
    IW_data d = decode(((uint16_t)opcode << 12) | 0x0123);
    EQ(d.opcode, opcode);
    EQ(d.opcode_, opcode & 7);                       // opcode_ = IW[14:12]
    EQ(d.vmode, opcode >= 8);                        // vmode   = IW[15]
    EQ(d.dest, 1); EQ(d.op1, 2); EQ(d.op2, 3);
  }
}

unit(decode_fields_do_not_bleed) {
  IW_data d = decode(0x0F00);
  EQ(d.opcode, 0); EQ(d.dest, 15); EQ(d.op1, 0);  EQ(d.op2, 0);  EQ(d.vmode, 0);
  d = decode(0x00F0);
  EQ(d.opcode, 0); EQ(d.dest, 0);  EQ(d.op1, 15); EQ(d.op2, 0);
  d = decode(0x000F);
  EQ(d.opcode, 0); EQ(d.dest, 0);  EQ(d.op1, 0);  EQ(d.op2, 15);
  d = decode(0xF000);
  EQ(d.opcode, 15); EQ(d.opcode_, 7); EQ(d.vmode, 1); EQ(d.dest, 0); EQ(d.op1, 0); EQ(d.op2, 0);
  d = decode(0x7000);
  EQ(d.opcode, 7);  EQ(d.opcode_, 7); EQ(d.vmode, 0);
  d = decode(0x8000);
  EQ(d.opcode, 8);  EQ(d.opcode_, 0); EQ(d.vmode, 1);
}

unit(iw_macro_roundtrips_through_decode) {
  uint16_t fails = 0;
  for (uint8_t op = 0; op < 16; op++)
    for (uint8_t d = 0; d < 16; d += 5)
      for (uint8_t a = 0; a < 16; a += 5)
        for (uint8_t b = 0; b < 16; b += 5) {
          IW_data x = decode(IW(op, d, a, b));
          if (x.opcode != op || x.dest != d || x.op1 != a || x.op2 != b ||
              x.opcode_ != (op & 7) || x.vmode != (op >= 8)) {
            if (fails < MAX_NOTES) note(F("IW/decode op,dest"), op, d, x.opcode, op);
            fails++;
          }
        }
  EQ(fails, 0);
  EQ(IW(OP_ADD, 7, 1, 5), 0b0100011100010101);
  EQ(IW(OP_AND | VMODE, 8, 5, 0b1110), 0b1011100001011110);
}

unit(op_name_every_value) {
  EQS(op_name(OP_NOP), F("NOP"));
  EQS(op_name(OP_NOT), F("NOT"));
  EQS(op_name(OP_OR),  F("OR"));
  EQS(op_name(OP_AND), F("AND"));
  EQS(op_name(OP_ADD), F("ADD"));
  EQS(op_name(OP_NEG), F("NEG"));
  EQS(op_name(OP_SUB), F("SUB"));
  EQS(op_name(OP_UND), F("UNDEFINED"));
  for (uint8_t o = 0; o < 8; o++) {                  // value-mode opcodes share the same name
    EQ(strcmp(op_name(o | VMODE), op_name(o)), 0);
  }
}

#endif  // TESTS_BITS_DECODE

// ===================================================
// ============ group 2: cpu_expected (ALU) ==========
// ===================================================
#if TESTS_ALU

// Every A and B against the independent oracle. Returns number of mismatches.
static uint16_t alu_sweep(uint8_t op3) {
  uint16_t fails = 0;
  for (uint8_t a = 0; a < 16; a++) {
    for (uint8_t b = 0; b < 16; b++) {
      uint8_t got  = cpu_expected(op3, a, b);
      uint8_t want = oracle(op3, a, b);
      if (got != want) {
        if (fails < MAX_NOTES) note(F("cpu_expected op3, a*16+b"), op3, a * 16 + b, got, want);
        fails++;
      }
    }
  }
  return fails;
}

unit(cpu_expected_NOT) { EQ(alu_sweep(OP_NOT), 0); }
unit(cpu_expected_OR)  { EQ(alu_sweep(OP_OR),  0); }
unit(cpu_expected_AND) { EQ(alu_sweep(OP_AND), 0); }
unit(cpu_expected_ADD) { EQ(alu_sweep(OP_ADD), 0); }
unit(cpu_expected_NEG) { EQ(alu_sweep(OP_NEG), 0); }
unit(cpu_expected_SUB) { EQ(alu_sweep(OP_SUB), 0); }

unit(cpu_expected_nop_and_undefined_give_zero) {
  EQ(alu_sweep(OP_NOP), 0);
  EQ(alu_sweep(OP_UND), 0);
}

unit(cpu_expected_results_fit_in_4_bits) {
  uint16_t fails = 0;
  for (uint8_t op3 = 0; op3 < 8; op3++)
    for (uint8_t a = 0; a < 16; a++)
      for (uint8_t b = 0; b < 16; b++)
        if (cpu_expected(op3, a, b) > 15) {
          if (fails < MAX_NOTES) note(F("result > 15, op3, a*16+b"), op3, a * 16 + b, cpu_expected(op3, a, b), 15);
          fails++;
        }
  EQ(fails, 0);
}

unit(cpu_expected_unary_ops_ignore_a) {
  uint16_t fails = 0;
  for (uint8_t b = 0; b < 16; b++)
    for (uint8_t a = 1; a < 16; a++)
      if (cpu_expected(OP_NOT, a, b) != cpu_expected(OP_NOT, 0, b) ||
          cpu_expected(OP_NEG, a, b) != cpu_expected(OP_NEG, 0, b)) fails++;
  EQ(fails, 0);
}

unit(cpu_expected_known_values) {
  EQ(cpu_expected(OP_NOT, 0, 0b0010), 0b1101);       // spec example
  EQ(cpu_expected(OP_NOT, 0, 0), 15);
  EQ(cpu_expected(OP_OR,  1, 2), 3);
  EQ(cpu_expected(OP_AND, 9, 14), 8);                // spec example
  EQ(cpu_expected(OP_ADD, 1, 9), 10);                // spec example
  EQ(cpu_expected(OP_ADD, 15, 1), 0);                // overflow
  EQ(cpu_expected(OP_ADD, 9, 15), 8);                // overflow
  EQ(cpu_expected(OP_SUB, 5, 1), 4);
  EQ(cpu_expected(OP_SUB, 1, 2), 15);                // underflow
  EQ(cpu_expected(OP_SUB, 0, 1), 15);                // underflow
  EQ(cpu_expected(OP_SUB, 6, 9), 13);
  EQ(cpu_expected(OP_NEG, 0, 2), 14);
  EQ(cpu_expected(OP_NEG, 0, 1), 15);
  EQ(cpu_expected(OP_NEG, 0, 0), 0);
  EQ(cpu_expected(OP_NEG, 0, 8), 8);                 // -8 == 8 in 4-bit two's complement
}

#endif  // TESTS_ALU

// ===================================================
// ============ group 3: memory + program ============
// ===================================================
#if TESTS_MEMORY

unit(dmu_load_copies_and_masks_to_4_bits) {
  uint8_t init[16];
  for (uint8_t i = 0; i < 16; i++) init[i] = 0xF0 | T[i];   // junk in the high nibble
  DMU d;
  dmu_load(&d, init);
  for (uint8_t i = 0; i < 16; i++) { EQ(dmu_read(&d, i), T[i]); EQ(d.w[i], T[i]); }
}

unit(dmu_every_address_is_independent) {
  DMU d;
  uint16_t fails = 0;
  for (uint8_t addr = 0; addr < 16; addr++) {
    dmu_load(&d, T);
    dmu_write(&d, addr, T[addr] ^ 0x0F);             // change exactly one cell
    for (uint8_t i = 0; i < 16; i++) {
      uint8_t want = (i == addr) ? (T[i] ^ 0x0F) : T[i];
      if (dmu_read(&d, i) != want) fails++;
    }
  }
  EQ(fails, 0);
}

unit(dmu_masks_value_and_address) {
  DMU d;
  dmu_load(&d, T);
  dmu_write(&d, 3, 0x1F);   EQ(dmu_read(&d, 3), 15);       // value masked to 4 bits
  dmu_write(&d, 0x13, 7);   EQ(dmu_read(&d, 3), 7);        // address 0x13 -> 3
  EQ(dmu_read(&d, 0x1F), dmu_read(&d, 15));                // address 0x1F -> 15
  dmu_write(&d, 0, 0x10);   EQ(dmu_read(&d, 0), 0);        // 0x10 masks to 0
}

unit(imu_load_and_read_every_word) {
  uint16_t prog[NUM_INSTRUCTIONS];
  for (uint8_t i = 0; i < NUM_INSTRUCTIONS; i++) prog[i] = 0x1111 * (i & 7) + i;
  prog[0] = 0xFFFF; prog[1] = 0x8001; prog[15] = 0x0000;
  IMU imu;
  imu_load(&imu, prog);
  for (uint8_t i = 0; i < NUM_INSTRUCTIONS; i++) EQ(imu_read(&imu, i), prog[i]);
  EQ(imu_read(&imu, 0x10), prog[0]);                 // address masked to 4 bits
  EQ(imu_read(&imu, 0x1F), prog[15]);
  prog[2] = 0xBEEF;                                  // load must copy, not reference
  EQ(imu_read(&imu, 2) == 0xBEEF, 0);
}

unit(builtin_dmu_and_program_are_well_formed) {
  for (uint8_t i = 0; i < 16; i++) EQ(DMU_INIT[i] <= 15, 1);          // 4-bit data words
  uint8_t seen[8] = {0};
  for (uint8_t i = 0; i < NUM_INSTRUCTIONS; i++) seen[(PROGRAM[i] >> 12) & 7]++;
  for (uint8_t o = 1; o <= 6; o++) EQ(seen[o] > 0, 1);                // every real operation is exercised
}

#endif  // TESTS_MEMORY

// ===================================================
// ============ group 4: executor + machine ==========
// ===================================================
#if TESTS_MACHINE

// One operation, both modes, every op1 and op2: checks operands, result,
// CPU arguments, destination write and that nothing else in the DMU changed.
static uint16_t exec_sweep(uint8_t op3) {
  uint16_t fails = 0;
  for (uint8_t vm = 0; vm < 2; vm++) {
    uint8_t opcode = op3 | (vm ? VMODE : 0);
    for (uint8_t op1 = 0; op1 < 16; op1++) {
      for (uint8_t op2 = 0; op2 < 16; op2++) {
        uint8_t dest = (op1 * 5 + op2 * 3 + 1) & 15;
        Machine m;
        g_calls = 0;
        Result r = exec_one(&m, IW(opcode, dest, op1, op2), spy_cpu, T);

        uint8_t a    = T[op1];
        uint8_t b    = vm ? op2 : T[op2];
        uint8_t want = oracle(op3, a, b);
        bool ok = r.a == a && r.b == b && r.c == want && r.cpu_expected == want &&
                  r.dest_updated && g_calls == 1 && g_op == opcode && g_a == a && g_b == b &&
                  dmu_read(&m.dmu, dest) == want;
        for (uint8_t i = 0; i < 16; i++)
          if (i != dest && dmu_read(&m.dmu, i) != T[i]) ok = false;
        if (!ok) {
          if (fails < MAX_NOTES) note(F("exec opcode, op1*16+op2"), opcode, op1 * 16 + op2,
                                      (r.c != want) ? r.c : r.cpu_expected, want);   // shows whichever one is wrong
          fails++;
        }
      }
    }
  }
  return fails;
}

unit(exec_NOT) { EQ(exec_sweep(OP_NOT), 0); }
unit(exec_OR)  { EQ(exec_sweep(OP_OR),  0); }
unit(exec_AND) { EQ(exec_sweep(OP_AND), 0); }
unit(exec_ADD) { EQ(exec_sweep(OP_ADD), 0); }
unit(exec_NEG) { EQ(exec_sweep(OP_NEG), 0); }
unit(exec_SUB) { EQ(exec_sweep(OP_SUB), 0); }

unit(exec_unary_result_does_not_depend_on_operand1) {
  uint16_t fails = 0;
  const uint8_t unary[2] = {OP_NOT, OP_NEG};
  for (uint8_t u = 0; u < 2; u++)
    for (uint8_t vm = 0; vm < 2; vm++)
      for (uint8_t op2 = 0; op2 < 16; op2++) {
        uint8_t opcode = unary[u] | (vm ? VMODE : 0);
        Machine m;
        Result ref = exec_one(&m, IW(opcode, 9, 0, op2), good_cpu, T);
        for (uint8_t op1 = 1; op1 < 16; op1++) {
          Result r = exec_one(&m, IW(opcode, 9, op1, op2), good_cpu, T);
          if (r.c != ref.c || r.cpu_expected != ref.cpu_expected) fails++;
        }
      }
  EQ(fails, 0);
}

unit(exec_destination_may_equal_an_operand) {
  Machine m;
  Result r = exec_one(&m, IW(OP_ADD, 5, 5, 5), good_cpu, T);          // T[5] = 6 -> 6 + 6
  EQ(r.a, 6); EQ(r.b, 6); EQ(r.c, 12); EQ(dmu_read(&m.dmu, 5), 12);   // operands read BEFORE the write
  r = exec_one(&m, IW(OP_SUB, 5, 5, 5), good_cpu, T);
  EQ(r.c, 0); EQ(dmu_read(&m.dmu, 5), 0);
  r = exec_one(&m, IW(OP_ADD | VMODE, 7, 7, 15), good_cpu, T);        // T[7] = 4 + 15 = 19 -> 3
  EQ(r.a, 4); EQ(r.b, 15); EQ(r.c, 3); EQ(dmu_read(&m.dmu, 7), 3);
}

unit(exec_overflow_and_underflow_wrap) {
  Machine m;
  Result r = exec_one(&m, IW(OP_ADD | VMODE, 0, 4, 1), good_cpu, T);  // T[4] = 15, 15 + 1
  EQ(r.c, 0);
  r = exec_one(&m, IW(OP_ADD | VMODE, 0, 4, 15), good_cpu, T);        // 15 + 15
  EQ(r.c, 14);
  r = exec_one(&m, IW(OP_ADD | VMODE, 0, 3, 8), good_cpu, T);         // T[3] = 8, 8 + 8
  EQ(r.c, 0);
  r = exec_one(&m, IW(OP_SUB | VMODE, 0, 11, 1), good_cpu, T);        // T[11] = 0, 0 - 1
  EQ(r.c, 15);
  r = exec_one(&m, IW(OP_SUB, 0, 11, 4), good_cpu, T);                // 0 - 15
  EQ(r.c, 1);
  r = exec_one(&m, IW(OP_NEG | VMODE, 0, 0, 8), good_cpu, T);         // -8
  EQ(r.c, 8);
  r = exec_one(&m, IW(OP_NEG | VMODE, 0, 0, 0), good_cpu, T);         // -0
  EQ(r.c, 0);
}

unit(exec_nop_and_undefined_do_nothing) {
  const uint16_t words[5] = {IW(OP_NOP, 0, 0, 0), IW(OP_NOP, 5, 3, 9), IW(OP_NOP | VMODE, 5, 3, 9),
                             IW(OP_UND, 5, 3, 9), IW(OP_UND | VMODE, 5, 3, 9)};
  for (uint8_t k = 0; k < 5; k++) {
    Machine m;
    g_calls = 0;
    Result r = exec_one(&m, words[k], spy_cpu, T);
    EQ(g_calls, 0);                                  // the CPU is never asked
    EQ(r.dest_updated, 0);
    EQ(r.iw, words[k]);
    for (uint8_t i = 0; i < 16; i++) EQ(dmu_read(&m.dmu, i), T[i]);     // memory untouched
  }
  Machine m;
  EQ(exec_one(&m, IW(OP_NOP, 1, 1, 1), good_cpu, T).iw_data.opcode_, OP_NOP);
  EQ(exec_one(&m, IW(OP_UND, 1, 1, 1), good_cpu, T).iw_data.opcode_, OP_UND);
}

unit(exec_sends_the_full_4_bit_opcode_to_the_cpu) {
  Machine m;
  g_calls = 0;
  exec_one(&m, IW(OP_ADD, 2, 1, 3), spy_cpu, T);                      // T[1] = 10, T[3] = 8
  EQ(g_calls, 1); EQ(g_op, 0b0100); EQ(g_a, 10); EQ(g_b, 8);
  g_calls = 0;
  exec_one(&m, IW(OP_ADD | VMODE, 2, 1, 3), spy_cpu, T);              // value mode: B = 3
  EQ(g_calls, 1); EQ(g_op, 0b1100); EQ(g_a, 10); EQ(g_b, 3);          // bit 3 of the opcode is kept
  g_calls = 0;
  exec_one(&m, IW(OP_NOT | VMODE, 2, 1, 3), spy_cpu, T);
  EQ(g_calls, 1); EQ(g_op, 0b1001);
}

unit(exec_masks_the_cpu_result_to_4_bits) {
  Machine m;
  Result r = exec_one(&m, IW(OP_ADD, 6, 1, 2), ones_cpu, T);          // CPU "returns" 0xFF
  EQ(r.c, 15);
  EQ(dmu_read(&m.dmu, 6), 15);
  EQ(r.cpu_expected, oracle(OP_ADD, T[1], T[2]));
  EQ(r.dest_updated, 1);
}

unit(exec_flags_a_wrong_cpu_but_still_stores_its_value) {
  Machine m;
  Result r = exec_one(&m, IW(OP_ADD, 6, 1, 2), zero_cpu, T);          // really 10 + 1 = 11
  EQ(r.c, 0);
  EQ(r.cpu_expected, 11);
  EQ(r.c == r.cpu_expected, 0);                      // print_step uses exactly this comparison
  EQ(dmu_read(&m.dmu, 6), 0);                        // the hardware value is what gets stored
  EQ(r.dest_updated, 1);
}

unit(exec_records_every_result_field) {
  Machine m;
  const uint16_t iw = IW(OP_SUB | VMODE, 6, 2, 0b0011);               // T[2] = 1, 1 - 3 = 14
  Result r = exec_one(&m, iw, good_cpu, T);
  EQ(r.iw, iw);
  EQ(r.iw_data.opcode, 0b1110); EQ(r.iw_data.opcode_, OP_SUB); EQ(r.iw_data.vmode, 1);
  EQ(r.iw_data.dest, 6); EQ(r.iw_data.op1, 2); EQ(r.iw_data.op2, 3);
  EQ(r.a, 1); EQ(r.b, 3); EQ(r.c, 14); EQ(r.cpu_expected, 14); EQ(r.dest_updated, 1);
  EQ(imu_read(&m.imu, 0), iw);                       // the program memory is never modified
}

unit(exec_spec_examples_with_spec_data) {
  uint16_t prog[NUM_INSTRUCTIONS];
  blank_program(prog);
  prog[0] = 0b0001111000010010;                      // NOT  DMU[14] <- NOT DMU[2]
  prog[1] = 0b0100011100010101;                      // ADD  DMU[7]  <- DMU[1] + DMU[5]
  prog[2] = 0b1011100001011110;                      // AND  DMU[8]  <- DMU[5] & 1110
  const uint8_t spec[16] = {0, 1, 2, 4, 8, 9, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0};   // Table 6 of the spec
  Machine m;
  machine_init(&m, spec, prog);
  Step s = machine_step(&m, good_cpu);
  EQ(s.results.b, 0b0010); EQ(s.results.c, 0b1101); EQ(dmu_read(&m.dmu, 14), 0b1101);
  s = machine_step(&m, good_cpu);
  EQ(s.results.a, 0b0001); EQ(s.results.b, 0b1001); EQ(s.results.c, 0b1010); EQ(dmu_read(&m.dmu, 7), 0b1010);
  s = machine_step(&m, good_cpu);
  EQ(s.results.a, 0b1001); EQ(s.results.b, 0b1110); EQ(s.results.c, 0b1000); EQ(dmu_read(&m.dmu, 8), 0b1000);
}

unit(machine_init_state) {
  Machine m;
  machine_init(&m, DMU_INIT, PROGRAM);
  EQ(m.pc, 0); EQ(m.ended, 0); EQ(m.dmu_init == DMU_INIT, 1);
  for (uint8_t i = 0; i < 16; i++) {
    EQ(dmu_read(&m.dmu, i), DMU_INIT[i]);
    EQ(imu_read(&m.imu, i), PROGRAM[i]);
  }
}

unit(machine_step_advances_pc_one_instruction_at_a_time) {
  Machine m;
  machine_init(&m, DMU_INIT, PROGRAM);
  uint16_t fails = 0;
  for (uint8_t i = 0; i < NUM_INSTRUCTIONS - 1; i++) {
    Step s = machine_step(&m, good_cpu);
    if (s.pc != i || s.next_pc != i + 1 || s.restarted || s.machine_ended ||
        m.pc != i + 1 || m.ended || s.results.iw != PROGRAM[i]) {
      if (fails < MAX_NOTES) note(F("step pc, next_pc"), s.pc, s.next_pc, i, i + 1);
      fails++;
    }
  }
  EQ(fails, 0);
}

unit(machine_step_last_instruction_ends_the_program) {
  Machine m;
  machine_init(&m, DMU_INIT, PROGRAM);
  for (uint8_t i = 0; i < NUM_INSTRUCTIONS - 1; i++) machine_step(&m, good_cpu);
  Step s = machine_step(&m, good_cpu);               // instruction 15
  EQ(s.pc, 15); EQ(s.machine_ended, 1); EQ(s.next_pc, 0); EQ(s.restarted, 0);
  EQ(m.ended, 1); EQ(m.pc, 15);                      // pc never runs past the last instruction
  EQ(s.results.iw, PROGRAM[15]);
}

unit(machine_step_restarts_from_instruction_0_and_restores_dmu) {
  uint16_t prog[NUM_INSTRUCTIONS];
  blank_program(prog);
  prog[2] = IW(OP_ADD | VMODE, 12, 5, 2);            // DMU[12] <- DMU[5] + 2 = 6 + 2 = 8   (T[12] is 7)
  Machine m;
  machine_init(&m, T, prog);
  for (uint8_t i = 0; i < NUM_INSTRUCTIONS; i++) machine_step(&m, good_cpu);
  EQ(m.ended, 1);
  EQ(dmu_read(&m.dmu, 12), 8);                       // changed by the first run
  Step s = machine_step(&m, good_cpu);               // next button press
  EQ(s.restarted, 1); EQ(s.pc, 0); EQ(s.next_pc, 1); EQ(s.machine_ended, 0);
  EQ(m.ended, 0); EQ(m.pc, 1);
  EQ(dmu_read(&m.dmu, 12), T[12]);                   // DMU was restored before executing
  for (uint8_t i = 1; i < NUM_INSTRUCTIONS - 1; i++) machine_step(&m, good_cpu);
  s = machine_step(&m, good_cpu);
  EQ(s.pc, 15); EQ(s.machine_ended, 1);              // and it can finish again
}

unit(machine_runs_the_builtin_program_like_the_reference) {
  uint8_t want_dmu[16], want_c[16];
  bool ran[16];
  ref_run(want_dmu, want_c, ran);
  Machine m;
  machine_init(&m, DMU_INIT, PROGRAM);
  uint16_t fails = 0;
  for (uint8_t i = 0; i < NUM_INSTRUCTIONS; i++) {
    Step s = machine_step(&m, good_cpu);
    if (s.results.dest_updated != ran[i]) fails++;
    if (ran[i] && (s.results.c != want_c[i] || s.results.c != s.results.cpu_expected)) {
      if (fails < MAX_NOTES) note(F("program step, cpu_expected vs reference"), i, s.results.c, s.results.cpu_expected, want_c[i]);
      fails++;
    }
  }
  EQ(fails, 0);
  for (uint8_t i = 0; i < 16; i++) EQ(dmu_read(&m.dmu, i), want_dmu[i]);
}

unit(machine_second_run_gives_the_same_result) {
  uint8_t want_dmu[16], want_c[16];
  bool ran[16];
  ref_run(want_dmu, want_c, ran);
  Machine m;
  machine_init(&m, DMU_INIT, PROGRAM);
  for (uint8_t run = 0; run < 3; run++) {
    for (uint8_t i = 0; i < NUM_INSTRUCTIONS; i++) machine_step(&m, good_cpu);
    EQ(m.ended, 1);
    for (uint8_t i = 0; i < 16; i++) EQ(dmu_read(&m.dmu, i), want_dmu[i]);
  }
}

unit(machine_asks_the_cpu_once_per_real_instruction) {
  uint8_t want_dmu[16], want_c[16];
  bool ran[16];
  ref_run(want_dmu, want_c, ran);
  uint8_t real = 0;
  for (uint8_t i = 0; i < NUM_INSTRUCTIONS; i++) if (ran[i]) real++;   // everything except NOP / undefined
  Machine m;
  machine_init(&m, DMU_INIT, PROGRAM);
  g_calls = 0;
  for (uint8_t i = 0; i < NUM_INSTRUCTIONS; i++) machine_step(&m, spy_cpu);
  EQ(g_calls, real);
}

unit(machine_reset_midway_restores_dmu_and_pc) {
  Machine m;
  machine_init(&m, DMU_INIT, PROGRAM);
  for (uint8_t i = 0; i < 5; i++) machine_step(&m, good_cpu);
  EQ(m.pc, 5);
  machine_reset(&m);
  EQ(m.pc, 0); EQ(m.ended, 0);
  for (uint8_t i = 0; i < 16; i++) EQ(dmu_read(&m.dmu, i), DMU_INIT[i]);
  EQ(machine_step(&m, good_cpu).pc, 0);              // runs from the start again
}

unit(machine_reset_restores_the_dmu_it_was_started_with) {
  uint16_t prog[NUM_INSTRUCTIONS];
  blank_program(prog);
  prog[0] = IW(OP_ADD, 0, 1, 2);
  Machine m;
  machine_init(&m, T, prog);                         // a different initial DMU
  for (uint8_t i = 0; i < 16; i++) EQ(dmu_read(&m.dmu, i), T[i]);
  machine_step(&m, good_cpu);
  EQ(dmu_read(&m.dmu, 0), (T[1] + T[2]) & 15);
  machine_reset(&m);
  for (uint8_t i = 0; i < 16; i++) EQ(dmu_read(&m.dmu, i), T[i]);
}

#endif  // TESTS_MACHINE

// ===================================================
// ============ group 5: config, button, pins ========
// ===================================================
#if TESTS_IO

unit(config_pins_are_valid_and_distinct) {
  const uint8_t pins[8] = {OP_PIN, AB_PIN, CLK_PIN, C_PINS[0], C_PINS[1], C_PINS[2], C_PINS[3], BUTTON_PIN};
  for (uint8_t i = 0; i < 8; i++) {
    EQ(pins[i] >= 2, 1);                             // pins 0 and 1 belong to Serial
    EQ(pins[i] <= 19, 1);                            // Uno: D0-D13 + A0-A5
    for (uint8_t j = i + 1; j < 8; j++) EQ(pins[i] != pins[j], 1);
  }
  EQ(NUM_INSTRUCTIONS, 16);                          // memory code masks addresses with 0b1111
  EQ(SETTLE_MS > 0, 1);
  EQ(DEBOUNCE_MS > 0, 1);
}

// ---------- debouncer ----------
unit(debouncer_single_press_needs_more_than_the_debounce_time) {
  Debouncer d;
  debouncer_init(&d);
  EQ(debouncer_update(&d, false, 0, 30), 0);
  EQ(debouncer_update(&d, false, 500, 30), 0);       // idle: no press
  EQ(debouncer_update(&d, true, 1000, 30), 0);       // edge seen, not stable yet
  EQ(debouncer_update(&d, true, 1030, 30), 0);       // exactly 30 ms: still not > 30
  EQ(debouncer_update(&d, true, 1031, 30), 1);       // one press
  EQ(debouncer_update(&d, true, 1100, 30), 0);       // held: no repeat
  EQ(debouncer_update(&d, true, 9000, 30), 0);
}

unit(debouncer_press_release_press) {
  Debouncer d;
  debouncer_init(&d);
  debouncer_update(&d, true, 1000, 30);
  EQ(debouncer_update(&d, true, 1031, 30), 1);       // first press
  EQ(debouncer_update(&d, false, 2000, 30), 0);      // release
  EQ(debouncer_update(&d, false, 2031, 30), 0);      // release is never reported as a press
  EQ(debouncer_update(&d, true, 3000, 30), 0);
  EQ(debouncer_update(&d, true, 3031, 30), 1);       // second press
}

unit(debouncer_ignores_contact_bounce) {
  Debouncer d;
  debouncer_init(&d);
  EQ(debouncer_update(&d, true, 200, 30), 0);        // 1-0-1 bounce, then stays high
  EQ(debouncer_update(&d, false, 205, 30), 0);
  EQ(debouncer_update(&d, true, 210, 30), 0);
  EQ(debouncer_update(&d, true, 240, 30), 0);        // only 30 ms since the last change
  EQ(debouncer_update(&d, true, 241, 30), 1);        // exactly one press
  EQ(debouncer_update(&d, false, 500, 30), 0);       // bounce on release
  EQ(debouncer_update(&d, true, 504, 30), 0);
  EQ(debouncer_update(&d, false, 508, 30), 0);
  EQ(debouncer_update(&d, false, 600, 30), 0);       // no extra press from release bounce
  EQ(debouncer_update(&d, true, 1000, 30), 0);
  EQ(debouncer_update(&d, true, 1031, 30), 1);       // and the next real press still works
}

unit(debouncer_ignores_a_short_glitch) {
  Debouncer d;
  debouncer_init(&d);
  EQ(debouncer_update(&d, true, 300, 30), 0);
  EQ(debouncer_update(&d, false, 310, 30), 0);       // gone after 10 ms
  EQ(debouncer_update(&d, false, 400, 30), 0);
  EQ(debouncer_update(&d, false, 1000, 30), 0);
}

unit(debouncer_survives_millis_overflow) {
  Debouncer d;
  debouncer_init(&d);
  unsigned long t0 = ULONG_MAX - 5;                  // 6 ticks before the counter wraps
  EQ(debouncer_update(&d, true, t0, 30), 0);
  EQ(debouncer_update(&d, true, 10, 30), 0);         // 16 ticks later (after the wrap)
  EQ(debouncer_update(&d, true, 30, 30), 1);         // 36 ticks later
}

unit(debouncer_init_resets_state) {
  Debouncer d;
  debouncer_init(&d);
  debouncer_update(&d, true, 100, 30);
  debouncer_update(&d, true, 131, 30);               // pressed and held
  debouncer_init(&d);
  EQ(d.last_stable, 0); EQ(d.last_read, 0); EQ(d.last_change, 0);
  EQ(debouncer_update(&d, true, 5000, 30), 0);       // a fresh press is detected again
  EQ(debouncer_update(&d, true, 5031, 30), 1);
}

// ---------- breadboard through fake pins ----------
#define NPINS 20                                     // Uno: D0-D13 + A0-A5
static uint8_t g_level[NPINS], g_mode[NPINS];
static bool    g_written[NPINS], g_was_read[NPINS];
static uint8_t g_edges, g_delays;
static uint8_t g_s_op[8], g_s_ab[8];                 // data pins sampled at each rising CLK edge
static unsigned long g_last_delay;
static char    g_log[40];                            // 'M'ode, 'W'rite, 'R'ead, 'D'elay events
static uint8_t g_log_n;

static void push(char c) { if (g_log_n < sizeof g_log) g_log[g_log_n++] = c; }

static void f_mode(uint8_t p, uint8_t m)  { if (p < NPINS) g_mode[p] = m; push('M'); }
static void f_write(uint8_t p, uint8_t l) {
  if (p >= NPINS) return;
  g_level[p] = l; g_written[p] = true; push('W');
  if (p == CLK_PIN && l) {
    if (g_edges < 8) { g_s_op[g_edges] = g_level[OP_PIN]; g_s_ab[g_edges] = g_level[AB_PIN]; }
    g_edges++;
  }
}
static uint8_t f_read(uint8_t p)          { if (p >= NPINS) return 0; g_was_read[p] = true; push('R'); return g_level[p]; }
static void f_delay(unsigned long ms)     { g_delays++; g_last_delay = ms; push('D'); }
static const HardwareApi FAKE = {f_mode, f_write, f_read, f_delay};

static void fake_reset() {
  memset(g_level, 0, sizeof g_level);
  memset(g_mode, 0xFF, sizeof g_mode);
  memset(g_written, 0, sizeof g_written);
  memset(g_was_read, 0, sizeof g_was_read);
  memset(g_s_op, 0, sizeof g_s_op); memset(g_s_ab, 0, sizeof g_s_ab);
  g_edges = 0; g_delays = 0; g_last_delay = 0; g_log_n = 0;
}

unit(breadboard_begin_configures_only_the_breadboard_pins) {
  fake_reset();
  breadboard_begin(&FAKE);
  EQ(g_mode[OP_PIN], HARDWARE_OUTPUT);  EQ(g_mode[AB_PIN], HARDWARE_OUTPUT);
  EQ(g_mode[CLK_PIN], HARDWARE_OUTPUT);
  for (uint8_t i = 0; i < 4; i++) EQ(g_mode[C_PINS[i]], HARDWARE_INPUT);
  EQ(g_level[CLK_PIN], 0);                           // clock starts low
  uint8_t configured = 0;
  for (uint8_t p = 0; p < NPINS; p++) if (g_mode[p] != 0xFF) configured++;
  EQ(configured, 7);                                 // nothing else (e.g. the button pin) is touched
  EQ(g_edges, 0);                                    // no clock pulse during setup
}

// The serial protocol of breadboard_load(), as designed:
//   * 8 clock pulses, bit 0 (LSB) of each byte first
//   * AB pin: one byte, written from bit 7 down to bit 0 as   b3 b2 b1 b0 a0 a1 a2 a3
//             i.e. B in the upper nibble in its normal order (b0 = bit 4 ... b3 = bit 7)
//             and A in the lower nibble REVERSED (a3 = bit 0 ... a0 = bit 3)
//   * OP pin: one byte = the opcode REVERSED (bit 3 <-> bit 0, bit 2 <-> bit 1) in the lower
//             nibble, upper nibble 0, e.g. opcode 0001 is sent as 0000 1000
// After 8 pulses an 8-bit shift register (new bit in at the top) holds exactly that byte.
// If your breadboard needs a different layout, change these two helpers and the model below.
static uint8_t expected_ab(uint8_t a, uint8_t b) {
  uint8_t ab = 0;
  for (uint8_t i = 0; i < 4; i++) {
    ab |= ((a >> i) & 1) << (3 - i);                 // a0 -> bit 3 ... a3 -> bit 0
    ab |= ((b >> i) & 1) << (4 + i);                 // b0 -> bit 4 ... b3 -> bit 7
  }
  return ab;
}
static uint8_t rev4(uint8_t x) {                     // reverse the order of a 4-bit value
  uint8_t r = 0;
  for (uint8_t i = 0; i < 4; i++) r |= ((x >> i) & 1) << (3 - i);
  return r;
}
static uint8_t expected_op(uint8_t opcode)       { return rev4(opcode & 15); }

// Run breadboard_load() on the fake pins and rebuild the two bytes that were shifted out.
static void load_bytes(uint8_t op, uint8_t a, uint8_t b, uint8_t* ab, uint8_t* o) {
  g_edges = 0;
  breadboard_load(&FAKE, op, a, b);
  *ab = 0; *o = 0;
  for (uint8_t n = 0; n < 8; n++) { *ab |= g_s_ab[n] << n; *o |= g_s_op[n] << n; }
}

unit(breadboard_load_shifts_8_bits_lsb_first_for_every_input) {
  uint16_t fails = 0;
  for (uint8_t op = 0; op < 16; op++)
    for (uint8_t a = 0; a < 16; a++)
      for (uint8_t b = 0; b < 16; b++) {
        uint8_t ab, o;
        load_bytes(op, a, b, &ab, &o);
        bool ok = (g_edges == 8) && (g_level[CLK_PIN] == 0)             // 8 pulses, clock left low
                  && ab == expected_ab(a, b) && o == expected_op(op);
        if (!ok) {
          bool ab_bad = (ab != expected_ab(a, b));          // report whichever byte is wrong
          if (fails < MAX_NOTES) note(ab_bad ? F("load AB byte: op, a*16+b") : F("load OP byte: op, a*16+b"),
                                      op, a * 16 + b, ab_bad ? ab : o, ab_bad ? expected_ab(a, b) : expected_op(op));
          fails++;
        }
      }
  EQ(fails, 0);
}

unit(breadboard_load_packs_a_and_b_into_one_byte) {
  uint8_t ab, o;                                     // layout: b3 b2 b1 b0 a0 a1 a2 a3
  load_bytes(0, 0b0001, 0b0000, &ab, &o);  EQ(ab, 0x08);   // a0 alone  -> bit 3
  load_bytes(0, 0b1000, 0b0000, &ab, &o);  EQ(ab, 0x01);   // a3 alone  -> bit 0
  load_bytes(0, 0b0000, 0b0001, &ab, &o);  EQ(ab, 0x10);   // b0 alone  -> bit 4
  load_bytes(0, 0b0000, 0b1000, &ab, &o);  EQ(ab, 0x80);   // b3 alone  -> bit 7
  load_bytes(0, 0b0011, 0b1000, &ab, &o);  EQ(ab, 0x8C);   // 1000 1100
  load_bytes(0, 0b1011, 0b0100, &ab, &o);  EQ(ab, 0x4D);   // 0100 1101
  load_bytes(0, 0b0110, 0b1001, &ab, &o);  EQ(ab, 0x96);   // 1001 0110
  load_bytes(0, 0b1111, 0b1111, &ab, &o);  EQ(ab, 0xFF);
  load_bytes(0, 0b0000, 0b0000, &ab, &o);  EQ(ab, 0x00);
}

unit(breadboard_load_bit_positions_of_a_and_b) {
  uint8_t ab, o;
  for (uint8_t i = 0; i < 4; i++) {
    load_bytes(0, 1 << i, 0, &ab, &o);   EQ(ab, 1 << (3 - i));   // A is reversed: a_i -> bit 3-i
    load_bytes(0, 0, 1 << i, &ab, &o);   EQ(ab, 1 << (4 + i));   // B is not:      b_i -> bit 4+i
  }
}

unit(breadboard_load_puts_the_reversed_opcode_in_the_lower_nibble) {
  uint8_t ab, o;
  load_bytes(0b0001, 0, 0, &ab, &o);  EQ(o, 0x08);   // 0001 -> 1000
  load_bytes(0b1000, 0, 0, &ab, &o);  EQ(o, 0x01);   // 1000 -> 0001
  load_bytes(0b0011, 0, 0, &ab, &o);  EQ(o, 0x0C);   // 0011 -> 1100
  load_bytes(0b0100, 0, 0, &ab, &o);  EQ(o, 0x02);   // 0100 -> 0010
  load_bytes(0b0101, 0, 0, &ab, &o);  EQ(o, 0x0A);   // 0101 -> 1010
  load_bytes(0b1100, 0, 0, &ab, &o);  EQ(o, 0x03);   // ADD in value mode: bit 3 kept, ends up in bit 0
  load_bytes(0b1111, 0, 0, &ab, &o);  EQ(o, 0x0F);
  load_bytes(0b0110, 0, 0, &ab, &o);  EQ(o, 0x06);   // palindrome: unchanged
  load_bytes(0b0000, 0, 0, &ab, &o);  EQ(o, 0x00);
  for (uint8_t op = 0; op < 16; op++) {
    load_bytes(op, 5, 9, &ab, &o);
    EQ(o & 0xF0, 0);                                   // the upper nibble of OP is always 0
    EQ(o, expected_op(op));
    EQ(ab, 0x9A);                                      // and the opcode never leaks into AB (a=0101, b=1001)
  }
}

unit(breadboard_load_writes_only_op_ab_and_clk) {
  fake_reset();
  breadboard_load(&FAKE, 0b0101, 0b0011, 0b1000);
  uint8_t written = 0;
  for (uint8_t p = 0; p < NPINS; p++) if (g_written[p]) written++;
  EQ(written, 3);
  EQ(g_written[OP_PIN], 1); EQ(g_written[AB_PIN], 1); EQ(g_written[CLK_PIN], 1);
  for (uint8_t i = 0; i < 4; i++) EQ(g_written[C_PINS[i]], 0);    // C pins are inputs: never driven
}

unit(breadboard_read_c_every_pattern_and_only_c_pins) {
  fake_reset();
  for (uint8_t pattern = 0; pattern < 16; pattern++) {
    for (uint8_t i = 0; i < 4; i++) g_level[C_PINS[i]] = (pattern >> i) & 1;   // C_PINS[0] = LSB
    EQ(breadboard_read_c(&FAKE), pattern);
  }
  EQ(g_was_read[OP_PIN] || g_was_read[AB_PIN] || g_was_read[CLK_PIN] || g_was_read[BUTTON_PIN], 0);
}

unit(breadboard_compute_loads_then_waits_then_reads) {
  fake_reset();
  g_level[C_PINS[1]] = 1; g_level[C_PINS[2]] = 1;    // C = 0110
  EQ(breadboard_compute(&FAKE, 0b0100, 3, 8), 0b0110);
  EQ(g_edges, 8);
  EQ(g_delays, 1); EQ(g_last_delay, SETTLE_MS);
  int8_t d = -1;
  for (uint8_t i = 0; i < g_log_n; i++) if (g_log[i] == 'D') d = i;
  EQ(d >= 0, 1);
  uint8_t writes = 0, reads = 0;
  for (uint8_t i = 0; i < g_log_n; i++) {
    if (g_log[i] == 'W') { writes++; EQ(i < d, 1); }            // everything is written before the wait
    if (g_log[i] == 'R') { reads++;  EQ(i > d, 1); }            // C is only read after the wait
  }
  EQ(writes, 32); EQ(reads, 4);                      // 8 bits x (OP, AB, CLK high, CLK low); 4 C pins
}

// A software model of the breadboard: two 8-bit shift registers (new bit enters at
// the top, so after 8 pulses each register holds exactly the byte that was shifted
// in LSB first) feeding an ALU. B = upper nibble of AB, A = lower nibble reversed
// (b3 b2 b1 b0 a0 a1 a2 a3), opcode = lower nibble of OP, reversed.
static uint8_t m_op, m_ab;
static void m_write(uint8_t p, uint8_t l) {
  if (p >= NPINS) return;
  g_level[p] = l;
  if (p == CLK_PIN && l) {
    m_op = (m_op >> 1) | (g_level[OP_PIN] << 7);
    m_ab = (m_ab >> 1) | (g_level[AB_PIN] << 7);
  }
}
static uint8_t m_read(uint8_t p) {
  uint8_t opcode = rev4(m_op & 0x0F), a = rev4(m_ab & 0x0F), b = m_ab >> 4;
  uint8_t c = oracle(opcode & 7, a, b);
  for (uint8_t i = 0; i < 4; i++) if (p == C_PINS[i]) return (c >> i) & 1;
  return 0;
}
static void m_mode(uint8_t, uint8_t) {}
static void m_delay(unsigned long) {}
static const HardwareApi MODEL = {m_mode, m_write, m_read, m_delay};
static uint8_t model_cpu(uint8_t op, uint8_t a, uint8_t b) { return breadboard_compute(&MODEL, op, a, b); }

unit(breadboard_end_to_end_on_the_software_model) {
  fake_reset();
  uint16_t fails = 0;
  for (uint8_t op = 0; op < 16; op++)
    for (uint8_t a = 0; a < 16; a++)
      for (uint8_t b = 0; b < 16; b++) {
        uint8_t got = breadboard_compute(&MODEL, op, a, b);
        uint8_t want = oracle(op & 7, a, b);
        if (got != want) {
          if (fails < MAX_NOTES) note(F("model op, a*16+b"), op, a * 16 + b, got, want);
          fails++;
        }
      }
  EQ(fails, 0);
}

unit(whole_machine_on_the_software_model_breadboard) {
  Machine m;
  machine_init(&m, DMU_INIT, PROGRAM);
  uint16_t fails = 0;
  for (uint8_t i = 0; i < NUM_INSTRUCTIONS; i++) {
    Step s = machine_step(&m, model_cpu);
    if (s.results.dest_updated && s.results.c != s.results.cpu_expected) {
      if (fails < MAX_NOTES) note(F("step, c vs cpu_expected"), i, 0, s.results.c, s.results.cpu_expected);
      fails++;
    }
  }
  EQ(fails, 0);
  uint8_t want_dmu[16], want_c[16];
  bool ran[16];
  ref_run(want_dmu, want_c, ran);
  for (uint8_t i = 0; i < 16; i++) EQ(dmu_read(&m.dmu, i), want_dmu[i]);
}

#endif  // TESTS_IO

// ===================================================
// ======== real breadboard (RUN_HARDWARE_TESTS) =====
// ===================================================
#if RUN_HARDWARE_TESTS

// Every A and B, opcode bit 3 = 0 and 1, against the independent oracle.
// A is not prepared in any way, so NOT/NEG also prove that the breadboard
// ignores A. Returns the number of mismatches.
static uint16_t hw_sweep(uint8_t op3) {
  uint16_t fails = 0;
  for (uint8_t vm = 0; vm < 2; vm++) {
    uint8_t opcode = op3 | (vm ? VMODE : 0);
    for (uint8_t a = 0; a < 16; a++) {
      for (uint8_t b = 0; b < 16; b++) {
        uint8_t got  = breadboard_compute(&ARDUINO_API, opcode, a, b);
        uint8_t want = oracle(op3, a, b);
        if (got != want) {
          if (fails < MAX_NOTES) {
            Serial.print(F("  MISMATCH ")); Serial.print(op_name(op3));
            Serial.print(F(" opcode=")); Serial.print(opcode, BIN);
            Serial.print(F(" A="));      Serial.print(a, BIN);
            Serial.print(F(" B="));      Serial.print(b, BIN);
            Serial.print(F(" got="));    Serial.print(got, BIN);
            Serial.print(F(" want="));   Serial.println(want, BIN);
          }
          fails++;
        }
      }
    }
  }
  return fails;
}

unit(hw_NOT) { EQ(hw_sweep(OP_NOT), 0); }
unit(hw_OR)  { EQ(hw_sweep(OP_OR),  0); }
unit(hw_AND) { EQ(hw_sweep(OP_AND), 0); }
unit(hw_ADD) { EQ(hw_sweep(OP_ADD), 0); }   // includes overflow
unit(hw_NEG) { EQ(hw_sweep(OP_NEG), 0); }
unit(hw_SUB) { EQ(hw_sweep(OP_SUB), 0); }   // includes underflow

#endif  // RUN_HARDWARE_TESTS

#endif  // RUN_TESTS

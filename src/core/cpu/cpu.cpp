/**
 * @file cpu.cpp
 * @brief ARM7TDMI (ARMv4T) 32-bit RISC processor core implementation.
 *
 * Implements the 32-bit ARM and 16-bit Thumb instruction sets, a 3-stage
 * fetch/decode/execute pipeline, hardware register banking for R8..R14 and SPSR,
 * barrel shifting, and exception handling.
 */

#include "cpu.hpp"
#include "../bios/bios.hpp"

Cpu::Cpu(Bus& bus) : bus(bus) {
    reset();
}

/**
 * @brief Resets the ARM7TDMI core to Supervisor (`MODE_SVC`) mode with IRQ and FIQ masked.
 *
 * Clears all active and banked general-purpose registers, clears `halted`,
 * initializes `CPSR` to `FLAG_I | FLAG_F | MODE_SVC`, and refills the instruction pipeline.
 */
void Cpu::reset() {
    for (int i{}; i < 16; i++) {
        r[i] = 0;
    }

    for (int i{}; i < 5; i++) {
        r8_usr[i] = 0;
        r8_fiq[i] = 0;
    }

    for (int i{}; i < 6; i++) {
        r13_bank[i]  = 0;
        r14_bank[i]  = 0;
        spsr_bank[i] = 0;
    }

    halted = false;
    cpsr   = FLAG_I | FLAG_F | MODE_SVC;
    flushPipeline();
}

bool Cpu::getFlag(uint32_t flagMask) const {
    return (cpsr & flagMask) != 0;
}

void Cpu::setFlag(uint32_t flagMask, bool value) {
    if (value) {
        cpsr |= flagMask;
    } else {
        cpsr &= ~flagMask;
    }
}

uint32_t Cpu::getMode() const {
    return cpsr & MODE_MASK;
}

/**
 * @brief Maps a 5-bit ARMv4T processor mode (CPSR bits 4..0) to its internal register bank index.
 *
 * - Bank 0: USR (`0b10000`) and SYS (`0b11111`) — share R13/R14, no dedicated SPSR.
 * - Bank 1: FIQ (`0b10001`) — dedicated R8..R12, R13, R14, SPSR.
 * - Bank 2: IRQ (`0b10010`) — dedicated R13, R14, SPSR.
 * - Bank 3: SVC (`0b10011`) — dedicated R13, R14, SPSR.
 * - Bank 4: ABT (`0b10111`) — dedicated R13, R14, SPSR.
 * - Bank 5: UND (`0b11011`) — dedicated R13, R14, SPSR.
 */
int Cpu::modeToBankIndex(uint32_t mode) {
    switch (mode) {
        case MODE_USR:
        case MODE_SYS: return 0;
        case MODE_FIQ: return 1;
        case MODE_IRQ: return 2;
        case MODE_SVC: return 3;
        case MODE_ABT: return 4;
        case MODE_UND: return 5;
        default:       return 0;
    }
}

/**
 * @brief Switches processor mode, saving and restoring banked registers.
 *
 * Saves the outgoing mode's `R13` (SP) and `R14` (LR), swaps `R8..R12` when
 * entering or leaving FIQ mode, loads the incoming mode's `R13` and `R14`,
 * and writes the 5-bit mode field into `CPSR` bits 4..0.
 */
void Cpu::switchMode(uint32_t newMode) {
    uint32_t oldMode = getMode();
    newMode &= MODE_MASK;

    if (oldMode == newMode) return;

    int oldBank = modeToBankIndex(oldMode);
    int newBank = modeToBankIndex(newMode);

    r13_bank[oldBank] = r[13];
    r14_bank[oldBank] = r[14];

    if (oldMode == MODE_FIQ && newMode != MODE_FIQ) {
        for (int i{}; i < 5; i++) {
            r8_fiq[i] = r[8 + i];
            r[8 + i]  = r8_usr[i];
        }
    } else if (oldMode != MODE_FIQ && newMode == MODE_FIQ) {
        for (int i{}; i < 5; i++) {
            r8_usr[i] = r[8 + i];
            r[8 + i]  = r8_fiq[i];
        }
    }

    r[13] = r13_bank[newBank];
    r[14] = r14_bank[newBank];

    cpsr = (cpsr & ~MODE_MASK) | newMode;
}

uint32_t Cpu::getSPSR() const {
    int bank = modeToBankIndex(getMode());
    if (bank == 0) {
        return cpsr;
    }
    return spsr_bank[bank];
}

void Cpu::setSPSR(uint32_t value) {
    int bank = modeToBankIndex(getMode());
    if (bank == 0) {
        return;
    }
    spsr_bank[bank] = value;
}

/**
 * @brief Aligns `R15` (PC) and refills the 2-entry instruction prefetch pipeline.
 *
 * - Thumb state (`FLAG_T == 1`): Clears bit 0 (`~0b01u`) for 2-byte alignment and
 *   fetches two 16-bit instructions, leaving `r[15]` at `current_instruction + 4`.
 * - ARM state (`FLAG_T == 0`): Clears bits 1..0 (`~0b11u`) for 4-byte alignment and
 *   fetches two 32-bit instructions, leaving `r[15]` at `current_instruction + 8`.
 */
void Cpu::flushPipeline() {
    if (getFlag(FLAG_T)) {
        r[15] &= ~0b01u;
        pipeline[0] = bus.read16(r[15]);
        r[15] += 2;
        pipeline[1] = bus.read16(r[15]);
        r[15] += 2;
    } else {
        r[15] &= ~0b11u;
        pipeline[0] = bus.read32(r[15]);
        r[15] += 4;
        pipeline[1] = bus.read32(r[15]);
        r[15] += 4;
    }

    pipelineFlushed = true;
}

/**
 * @brief Evaluates a 4-bit ARMv4T condition code against CPSR N, Z, C, and V flags.
 *
 * Used by bits 31..28 of every ARM instruction and bits 11..8 of Thumb conditional branches.
 */
bool Cpu::checkCondition(uint32_t cond) const {
    bool n = getFlag(FLAG_N);
    bool z = getFlag(FLAG_Z);
    bool c = getFlag(FLAG_C);
    bool v = getFlag(FLAG_V);

    switch (cond & 0b1111u) {
        case 0b0000: return z;              // EQ: Equal (Z == 1)
        case 0b0001: return !z;             // NE: Not Equal (Z == 0)
        case 0b0010: return c;              // CS/HS: Carry Set / Unsigned >=
        case 0b0011: return !c;             // CC/LO: Carry Clear / Unsigned <
        case 0b0100: return n;              // MI: Minus / Negative (N == 1)
        case 0b0101: return !n;             // PL: Plus / Positive or Zero (N == 0)
        case 0b0110: return v;              // VS: Overflow (V == 1)
        case 0b0111: return !v;             // VC: No Overflow (V == 0)
        case 0b1000: return c && !z;        // HI: Unsigned Higher
        case 0b1001: return !c || z;        // LS: Unsigned Lower or Same
        case 0b1010: return n == v;         // GE: Signed >=
        case 0b1011: return n != v;         // LT: Signed <
        case 0b1100: return !z && (n == v); // GT: Signed >
        case 0b1101: return z || (n != v);  // LE: Signed <=
        case 0b1110: return true;           // AL: Always execute
        case 0b1111: return false;          // NV: Never (reserved on ARMv4T)
        default:     return false;
    }
}

/**
 * @brief Advances the CPU by one instruction cycle.
 *
 * Shifts `pipeline[1]` into `pipeline[0]`, prefetches the next opcode at `r[15]`,
 * executes the decoded ARM or Thumb instruction, and increments `r[15]` unless
 * a branch or exception flushed the pipeline.
 */
uint32_t Cpu::step() {
    if (halted) {
        return 1;
    }
    pipelineFlushed = false;

    uint32_t opcode = pipeline[0];
    pipeline[0] = pipeline[1];

    if (getFlag(FLAG_T)) {
        pipeline[1] = bus.read16(r[15]);
    } else {
        pipeline[1] = bus.read32(r[15]);
    }

    if (!getFlag(FLAG_T)) {
        uint32_t cond = (opcode >> 28) & 0b1111u;
        if (checkCondition(cond)) {
            executeARM(opcode);
        }
    } else {
        executeThumb(static_cast<uint16_t>(opcode));
    }

    if (!pipelineFlushed) {
        r[15] += getFlag(FLAG_T) ? 2 : 4;
        return 1;
    }

    return 3;
}

/**
 * @brief Decodes and dispatches a 32-bit ARM instruction.
 *
 * Specific bit patterns (BX, SWP, Halfword Transfer, Multiply, Multiply Long, PSR)
 * are checked before the general Data Processing (`bits 27..26 == 0b00`) fallback.
 */
void Cpu::executeARM(uint32_t opcode) {
    // Branch and Exchange (BX): bits 27..4 == 0b0001'0010'1111'1111'1111'0001
    if ((opcode & 0b0000'1111'1111'1111'1111'1111'1111'0000u) ==
        0b0000'0001'0010'1111'1111'1111'0001'0000u) {
        execBranchAndExchange(opcode);
        return;
    }

    // Software Interrupt (SWI): bits 27..24 == 0b1111; 8-bit comment in bits 23..16
    if (((opcode >> 24) & 0b1111u) == 0b1111u) {
        uint8_t comment = static_cast<uint8_t>((opcode >> 16) & 0b1111'1111u);
        Bios::handleSWI(comment, *this, bus);
        return;
    }

    // Block Data Transfer (LDM / STM): bits 27..25 == 0b100
    if (((opcode >> 25) & 0b111u) == 0b100u) {
        execBlockDataTransfer(opcode);
        return;
    }

    // Branch / Branch with Link (B / BL): bits 27..25 == 0b101
    if (((opcode >> 25) & 0b111u) == 0b101u) {
        execBranch(opcode);
        return;
    }

    // Single Data Transfer (LDR / STR / LDRB / STRB): bits 27..26 == 0b01
    if (((opcode >> 26) & 0b11u) == 0b01u) {
        execSingleDataTransfer(opcode);
        return;
    }

    // Single Data Swap (SWP / SWPB): bits 27..23 == 0b00010, bits 21..20 == 0b00, bits 11..4 == 0b0000'1001
    if ((opcode & 0b0000'1111'1011'0000'0000'1111'1111'0000u) ==
        0b0000'0001'0000'0000'0000'0000'1001'0000u) {
        execSwap(opcode);
        return;
    }

    // Halfword and Signed Data Transfer (LDRH / STRH / LDRSB / LDRSH):
    // bits 27..25 == 0b000, bit 7 == 1, bit 4 == 1, bits 6..5 != 0b00
    if (((opcode >> 25) & 0b111u) == 0b000u &&
        ((opcode & 0b1001'0000u) == 0b1001'0000u) &&
        (((opcode >> 5) & 0b11u) != 0b00u)) {
        execHalfwordTransfer(opcode);
        return;
    }

    // Multiply (MUL / MLA): bits 27..22 == 0b000000, bits 7..4 == 0b1001
    if ((opcode & 0b0000'1111'1100'0000'0000'0000'1111'0000u) ==
        0b0000'0000'0000'0000'0000'0000'1001'0000u) {
        execMultiply(opcode);
        return;
    }

    // Multiply Long (UMULL / UMLAL / SMULL / SMLAL): bits 27..23 == 0b00001, bits 7..4 == 0b1001
    if ((opcode & 0b0000'1111'1000'0000'0000'0000'1111'0000u) ==
        0b0000'0000'1000'0000'0000'0000'1001'0000u) {
        execMultiplyLong(opcode);
        return;
    }

    // PSR Transfer (MRS / MSR register / MSR immediate)
    if ((opcode & 0b0000'1111'1011'1111'0000'1111'1111'1111u) == 0b0000'0001'0000'1111'0000'0000'0000'0000u ||
        (opcode & 0b0000'1111'1011'0000'1111'1111'1111'0000u) == 0b0000'0001'0010'0000'1111'0000'0000'0000u ||
        (opcode & 0b0000'1111'1011'0000'1111'0000'0000'0000u) == 0b0000'0011'0010'0000'1111'0000'0000'0000u) {
        execPSRTransfer(opcode);
        return;
    }

    // Data Processing (ALU): bits 27..26 == 0b00
    if (((opcode >> 26) & 0b11u) == 0b00u) {
        execDataProcessing(opcode);
        return;
    }
}

/**
 * @brief Executes ARM Branch (`B`) and Branch with Link (`BL`).
 *
 * Opcode layout:
 * - Bit 24 (`L`): Link flag (`1` saves return address `r[15] - 4` into `r[14]`).
 * - Bits 23..0:   Signed 24-bit word offset, sign-extended and shifted left by 2.
 */
void Cpu::execBranch(uint32_t opcode) {
    bool link = ((opcode >> 24) & 0b1u) != 0;

    uint32_t rawOffset = opcode & 0b0000'0000'1111'1111'1111'1111'1111'1111u;
    int32_t offset = static_cast<int32_t>(rawOffset << 8) >> 6;

    if (link) {
        r[14] = r[15] - 4;
    }

    r[15] += offset;
    flushPipeline();
}

/**
 * @brief Executes ARM Data Processing instructions (`AND`..`MVN`).
 *
 * Opcode layout:
 * - Bit 25 (`I`): `1` = rotated 8-bit immediate, `0` = barrel-shifted register `Rm`.
 * - Bits 24..21:  4-bit ALU opcode (`0b0000`..`0b1111`).
 * - Bit 20 (`S`): Update CPSR flags (`1` = update; if `Rd == 15`, restores CPSR from SPSR).
 * - Bits 19..16:  First operand register `Rn`.
 * - Bits 15..12:  Destination register `Rd`.
 * - Bits 11..0:   Operand 2 specification.
 */
void Cpu::execDataProcessing(uint32_t opcode) {
    bool isImmediate = ((opcode >> 25) & 0b1u) != 0;
    uint32_t op      = (opcode >> 21) & 0b1111u;
    bool setFlags    = ((opcode >> 20) & 0b1u) != 0;
    uint32_t rn      = (opcode >> 16) & 0b1111u;
    uint32_t rd      = (opcode >> 12) & 0b1111u;

    bool shifterCarry = getFlag(FLAG_C);
    uint32_t op2 = 0;

    if (isImmediate) {
        uint32_t imm = opcode & 0b1111'1111u;
        uint32_t rot = ((opcode >> 8) & 0b1111u) * 2;
        if (rot == 0) {
            op2 = imm;
        } else {
            op2 = (imm >> rot) | (imm << (32 - rot));
            shifterCarry = (op2 >> 31) != 0;
        }
    } else {
        uint32_t rm        = opcode & 0b1111u;
        bool isRegShift    = ((opcode >> 4) & 0b1u) != 0;
        uint32_t shiftType = (opcode >> 5) & 0b11u;
        uint32_t shiftAmt  = isRegShift ? r[(opcode >> 8) & 0b1111u] : ((opcode >> 7) & 0b1'1111u);

        op2 = barrelShift(r[rm], shiftType, shiftAmt, isRegShift, shifterCarry);
    }

    uint32_t op1     = r[rn];
    uint32_t carry   = getFlag(FLAG_C) ? 1u : 0u;
    uint32_t result  = 0;
    bool writeResult = true;

    auto setLogicFlags = [&](uint32_t res) {
        if (setFlags) {
            setFlag(FLAG_N, (res >> 31) != 0);
            setFlag(FLAG_Z, res == 0);
            setFlag(FLAG_C, shifterCarry);
        }
    };

    auto doAdd = [&](uint32_t a, uint32_t b, uint32_t cIn) -> uint32_t {
        uint64_t sum = static_cast<uint64_t>(a) + b + cIn;
        uint32_t res = static_cast<uint32_t>(sum);
        if (setFlags) {
            setFlag(FLAG_N, (res >> 31) != 0);
            setFlag(FLAG_Z, res == 0);
            setFlag(FLAG_C, sum > 0b1111'1111'1111'1111'1111'1111'1111'1111ull);
            setFlag(FLAG_V, (~(a ^ b) & (a ^ res) & (1u << 31)) != 0);
        }
        return res;
    };

    auto doSub = [&](uint32_t a, uint32_t b, uint32_t borrow) -> uint32_t {
        uint64_t diff = static_cast<uint64_t>(a) - b - borrow;
        uint32_t res  = static_cast<uint32_t>(diff);
        if (setFlags) {
            setFlag(FLAG_N, (res >> 31) != 0);
            setFlag(FLAG_Z, res == 0);
            setFlag(FLAG_C, static_cast<uint64_t>(a) >= (static_cast<uint64_t>(b) + borrow));
            setFlag(FLAG_V, ((a ^ b) & (a ^ res) & (1u << 31)) != 0);
        }
        return res;
    };

    switch (op) {
        case 0b0000: result = op1 & op2;             setLogicFlags(result); break; // AND
        case 0b0001: result = op1 ^ op2;             setLogicFlags(result); break; // EOR
        case 0b0010: result = doSub(op1, op2, 0);    break;                        // SUB
        case 0b0011: result = doSub(op2, op1, 0);    break;                        // RSB
        case 0b0100: result = doAdd(op1, op2, 0);    break;                        // ADD
        case 0b0101: result = doAdd(op1, op2, carry); break;                       // ADC
        case 0b0110: result = doSub(op1, op2, 1u - carry); break;                  // SBC
        case 0b0111: result = doSub(op2, op1, 1u - carry); break;                  // RSC
        case 0b1000: result = op1 & op2;             setLogicFlags(result); writeResult = false; break; // TST
        case 0b1001: result = op1 ^ op2;             setLogicFlags(result); writeResult = false; break; // TEQ
        case 0b1010: result = doSub(op1, op2, 0);    writeResult = false;   break; // CMP
        case 0b1011: result = doAdd(op1, op2, 0);    writeResult = false;   break; // CMN
        case 0b1100: result = op1 | op2;             setLogicFlags(result); break; // ORR
        case 0b1101: result = op2;                   setLogicFlags(result); break; // MOV
        case 0b1110: result = op1 & ~op2;            setLogicFlags(result); break; // BIC
        case 0b1111: result = ~op2;                  setLogicFlags(result); break; // MVN
    }

    if (writeResult) {
        r[rd] = result;
        if (rd == 15) {
            if (setFlags) {
                uint32_t restored = getSPSR();
                switchMode(restored & MODE_MASK);
                cpsr = restored;
            }
            flushPipeline();
        }
    }
}

/**
 * @brief Executes ARM Single Data Transfer (`LDR`, `STR`, `LDRB`, `STRB`).
 *
 * Opcode layout:
 * - Bit 25 (`I`): `0` = 12-bit unsigned immediate offset, `1` = shifted register `Rm`.
 * - Bit 24 (`P`): `1` = pre-indexed addressing, `0` = post-indexed addressing.
 * - Bit 23 (`U`): `1` = add offset to base, `0` = subtract offset from base.
 * - Bit 22 (`B`): `1` = 8-bit byte transfer, `0` = 32-bit word transfer.
 * - Bit 21 (`W`): `1` = write back computed address into `Rn`.
 * - Bit 20 (`L`): `1` = load from memory, `0` = store to memory.
 * - Bits 19..16:  Base register `Rn`.
 * - Bits 15..12:  Source/destination register `Rd`.
 * - Bits 11..0:   Offset field.
 */
void Cpu::execSingleDataTransfer(uint32_t opcode) {
    bool isRegOffset = ((opcode >> 25) & 0b1u) != 0;
    bool preIndex    = ((opcode >> 24) & 0b1u) != 0;
    bool addOffset   = ((opcode >> 23) & 0b1u) != 0;
    bool byteAccess  = ((opcode >> 22) & 0b1u) != 0;
    bool writeBack   = ((opcode >> 21) & 0b1u) != 0;
    bool isLoad      = ((opcode >> 20) & 0b1u) != 0;

    uint32_t rn = (opcode >> 16) & 0b1111u;
    uint32_t rd = (opcode >> 12) & 0b1111u;

    uint32_t offset = 0;
    if (!isRegOffset) {
        offset = opcode & 0b1111'1111'1111u;
    } else {
        uint32_t rm        = opcode & 0b1111u;
        uint32_t shiftType = (opcode >> 5) & 0b11u;
        uint32_t shiftAmt  = (opcode >> 7) & 0b1'1111u;
        bool dummyCarry    = getFlag(FLAG_C);
        offset = barrelShift(r[rm], shiftType, shiftAmt, false, dummyCarry);
    }

    uint32_t baseAddr = r[rn];
    uint32_t newAddr  = addOffset ? (baseAddr + offset) : (baseAddr - offset);
    uint32_t addr     = preIndex ? newAddr : baseAddr;

    if (isLoad) {
        if (byteAccess) {
            r[rd] = bus.read8(addr);
        } else {
            // Unaligned 32-bit loads rotate the word right by (addr & 0b11u) * 8 bits.
            uint32_t val = bus.read32(addr);
            uint32_t rot = (addr & 0b11u) * 8u;
            if (rot != 0) {
                val = (val >> rot) | (val << (32u - rot));
            }
            r[rd] = val;
        }

        if (rd == 15) {
            flushPipeline();
        }
    } else {
        uint32_t val = (rd == 15) ? (r[15] + 4) : r[rd];
        if (byteAccess) {
            bus.write8(addr, static_cast<uint8_t>(val));
        } else {
            bus.write32(addr, val);
        }
    }

    if ((!preIndex || writeBack) && !(isLoad && rn == rd)) {
        r[rn] = newAddr;
    }
}

/**
 * @brief Performs ARMv4T barrel shifting and updates `carryOut`.
 *
 * Shift type encoding (`shiftType & 0b11u`):
 * - `0b00`: LSL (Logical Shift Left)
 * - `0b01`: LSR (Logical Shift Right; immediate 0 encodes shift by 32)
 * - `0b10`: ASR (Arithmetic Shift Right; immediate 0 encodes shift by 32)
 * - `0b11`: ROR (Rotate Right; immediate 0 encodes RRX — Rotate Right Extended through Carry)
 */
uint32_t Cpu::barrelShift(uint32_t value, uint32_t shiftType, uint32_t shiftAmount, bool isRegShift, bool& carryOut) const {
    if (isRegShift) {
        shiftAmount &= 0b1111'1111u;
        if (shiftAmount == 0) {
            return value;
        }
    }

    switch (shiftType & 0b11u) {
        case 0b00: // LSL
            if (shiftAmount == 0) {
                return value;
            } else if (shiftAmount < 32) {
                carryOut = ((value >> (32 - shiftAmount)) & 0b1u) != 0;
                return value << shiftAmount;
            } else if (shiftAmount == 32) {
                carryOut = (value & 0b1u) != 0;
                return 0;
            } else {
                carryOut = false;
                return 0;
            }

        case 0b01: // LSR
            if (shiftAmount == 0 || shiftAmount == 32) {
                carryOut = (value >> 31) != 0;
                return 0;
            } else if (shiftAmount < 32) {
                carryOut = ((value >> (shiftAmount - 1)) & 0b1u) != 0;
                return value >> shiftAmount;
            } else {
                carryOut = false;
                return 0;
            }

        case 0b10: { // ASR
            bool signBit = (value >> 31) != 0;
            if (shiftAmount == 0 || shiftAmount >= 32) {
                carryOut = signBit;
                return signBit ? 0b1111'1111'1111'1111'1111'1111'1111'1111u : 0u;
            } else {
                carryOut = ((value >> (shiftAmount - 1)) & 0b1u) != 0;
                return static_cast<uint32_t>(static_cast<int32_t>(value) >> shiftAmount);
            }
        }

        case 0b11: // ROR / RRX
            if (shiftAmount == 0) {
                bool oldCarry = carryOut;
                carryOut = (value & 0b1u) != 0;
                return (oldCarry ? (1u << 31) : 0u) | (value >> 1);
            } else {
                uint32_t rot = shiftAmount & 0b1'1111u;
                if (rot == 0) {
                    carryOut = (value >> 31) != 0;
                    return value;
                }
                uint32_t res = (value >> rot) | (value << (32 - rot));
                carryOut = (res >> 31) != 0;
                return res;
            }
    }
    return value;
}

/**
 * @brief Executes ARM Branch and Exchange (`BX Rm`).
 *
 * Bit 0 of `r[rm]` sets CPSR `FLAG_T` (`1` = switch to Thumb state, `0` = ARM state).
 */
void Cpu::execBranchAndExchange(uint32_t opcode) {
    uint32_t rm     = opcode & 0b1111u;
    uint32_t target = r[rm];

    setFlag(FLAG_T, (target & 0b1u) != 0);
    r[15] = target;
    flushPipeline();
}

/**
 * @brief Decodes and executes a 16-bit Thumb instruction (Formats 1..19).
 */
void Cpu::executeThumb(uint16_t opcode) {
    auto doAdd = [&](uint32_t a, uint32_t b, uint32_t cIn) -> uint32_t {
        uint64_t sum = static_cast<uint64_t>(a) + b + cIn;
        uint32_t res = static_cast<uint32_t>(sum);
        setFlag(FLAG_N, (res >> 31) != 0);
        setFlag(FLAG_Z, res == 0);
        setFlag(FLAG_C, sum > 0b1111'1111'1111'1111'1111'1111'1111'1111ull);
        setFlag(FLAG_V, (~(a ^ b) & (a ^ res) & (1u << 31)) != 0);
        return res;
    };

    auto doSub = [&](uint32_t a, uint32_t b, uint32_t borrow) -> uint32_t {
        uint64_t diff = static_cast<uint64_t>(a) - b - borrow;
        uint32_t res  = static_cast<uint32_t>(diff);
        setFlag(FLAG_N, (res >> 31) != 0);
        setFlag(FLAG_Z, res == 0);
        setFlag(FLAG_C, static_cast<uint64_t>(a) >= (static_cast<uint64_t>(b) + borrow));
        setFlag(FLAG_V, ((a ^ b) & (a ^ res) & (1u << 31)) != 0);
        return res;
    };

    // Format 2: Add/Subtract (bits 15..11 == 0b00011)
    if ((opcode >> 11) == 0b00011u) {
        bool isImm   = ((opcode >> 10) & 0b1u) != 0;
        bool isSub   = ((opcode >> 9)  & 0b1u) != 0;
        uint32_t rn  = (opcode >> 6) & 0b111u;
        uint32_t rs  = (opcode >> 3) & 0b111u;
        uint32_t rd  = opcode & 0b111u;
        uint32_t op2 = isImm ? rn : r[rn];
        r[rd] = isSub ? doSub(r[rs], op2, 0) : doAdd(r[rs], op2, 0);
        return;
    }

    // Format 1: Move Shifted Register (bits 15..13 == 0b000)
    if ((opcode >> 13) == 0b000u) {
        uint32_t shiftType = (opcode >> 11) & 0b11u;
        uint32_t offset5   = (opcode >> 6)  & 0b1'1111u;
        uint32_t rs        = (opcode >> 3)  & 0b111u;
        uint32_t rd        = opcode & 0b111u;
        bool carry   = getFlag(FLAG_C);
        uint32_t res = barrelShift(r[rs], shiftType, offset5, false, carry);
        r[rd] = res;
        setFlag(FLAG_N, (res >> 31) != 0);
        setFlag(FLAG_Z, res == 0);
        setFlag(FLAG_C, carry);
        return;
    }

    // Format 3: Move / Compare / Add / Subtract Immediate (bits 15..13 == 0b001)
    if ((opcode >> 13) == 0b001u) {
        uint32_t op   = (opcode >> 11) & 0b11u;
        uint32_t rd   = (opcode >> 8)  & 0b111u;
        uint32_t imm8 = opcode & 0b1111'1111u;
        switch (op) {
            case 0b00: r[rd] = imm8; setFlag(FLAG_N, false); setFlag(FLAG_Z, imm8 == 0); break; // MOV
            case 0b01: doSub(r[rd], imm8, 0); break;                                            // CMP
            case 0b10: r[rd] = doAdd(r[rd], imm8, 0); break;                                    // ADD
            case 0b11: r[rd] = doSub(r[rd], imm8, 0); break;                                    // SUB
        }
        return;
    }

    // Format 4: ALU Operations (bits 15..10 == 0b010000)
    if ((opcode >> 10) == 0b010000u) {
        uint32_t op     = (opcode >> 6) & 0b1111u;
        uint32_t rs     = (opcode >> 3) & 0b111u;
        uint32_t rd     = opcode & 0b111u;
        uint32_t a      = r[rd];
        uint32_t b      = r[rs];
        uint32_t carry  = getFlag(FLAG_C) ? 1u : 0u;
        bool shiftCarry = getFlag(FLAG_C);

        auto setNZ = [&](uint32_t res) {
            setFlag(FLAG_N, (res >> 31) != 0);
            setFlag(FLAG_Z, res == 0);
        };

        switch (op) {
            case 0b0000: r[rd] = a & b;  setNZ(r[rd]); break;                                                                // AND
            case 0b0001: r[rd] = a ^ b;  setNZ(r[rd]); break;                                                                // EOR
            case 0b0010: r[rd] = barrelShift(a, 0b00u, b, true, shiftCarry); setNZ(r[rd]); setFlag(FLAG_C, shiftCarry); break; // LSL
            case 0b0011: r[rd] = barrelShift(a, 0b01u, b, true, shiftCarry); setNZ(r[rd]); setFlag(FLAG_C, shiftCarry); break; // LSR
            case 0b0100: r[rd] = barrelShift(a, 0b10u, b, true, shiftCarry); setNZ(r[rd]); setFlag(FLAG_C, shiftCarry); break; // ASR
            case 0b0101: r[rd] = doAdd(a, b, carry); break;                                                                  // ADC
            case 0b0110: r[rd] = doSub(a, b, 1u - carry); break;                                                             // SBC
            case 0b0111: r[rd] = barrelShift(a, 0b11u, b, true, shiftCarry); setNZ(r[rd]); setFlag(FLAG_C, shiftCarry); break; // ROR
            case 0b1000: setNZ(a & b); break;                                                                                // TST
            case 0b1001: r[rd] = doSub(0, b, 0); break;                                                                      // NEG
            case 0b1010: doSub(a, b, 0); break;                                                                              // CMP
            case 0b1011: doAdd(a, b, 0); break;                                                                              // CMN
            case 0b1100: r[rd] = a | b;  setNZ(r[rd]); break;                                                                // ORR
            case 0b1101: r[rd] = a * b;  setNZ(r[rd]); break;                                                                // MUL
            case 0b1110: r[rd] = a & ~b; setNZ(r[rd]); break;                                                                // BIC
            case 0b1111: r[rd] = ~b;     setNZ(r[rd]); break;                                                                // MVN
        }
        return;
    }

    // Format 5: Hi Register Operations / Branch Exchange (bits 15..10 == 0b010001)
    if ((opcode >> 10) == 0b010001u) {
        uint32_t op = (opcode >> 8) & 0b11u;
        uint32_t h1 = (opcode >> 7) & 0b1u;
        uint32_t h2 = (opcode >> 6) & 0b1u;
        uint32_t rs = ((opcode >> 3) & 0b111u) | (h2 << 3);
        uint32_t rd = (opcode & 0b111u) | (h1 << 3);

        switch (op) {
            case 0b00: // ADD (no flags)
                r[rd] += r[rs];
                if (rd == 15) flushPipeline();
                break;
            case 0b01: // CMP (sets flags)
                doSub(r[rd], r[rs], 0);
                break;
            case 0b10: // MOV (no flags)
                r[rd] = r[rs];
                if (rd == 15) flushPipeline();
                break;
            case 0b11: { // BX Rs
                uint32_t target = r[rs];
                setFlag(FLAG_T, (target & 0b1u) != 0);
                r[15] = target;
                flushPipeline();
                break;
            }
        }
        return;
    }

    // Format 6: PC-Relative Load (bits 15..11 == 0b01001)
    if ((opcode >> 11) == 0b01001u) {
        uint32_t rd   = (opcode >> 8) & 0b111u;
        uint32_t imm8 = opcode & 0b1111'1111u;
        uint32_t addr = (r[15] & ~0b10u) + (imm8 << 2);
        r[rd] = bus.read32(addr);
        return;
    }

    // Format 7 & 8: Load/Store with Register Offset & Sign-Extended Byte/Halfword (bits 15..12 == 0b0101)
    if ((opcode >> 12) == 0b0101u) {
        uint32_t ro   = (opcode >> 6) & 0b111u;
        uint32_t rb   = (opcode >> 3) & 0b111u;
        uint32_t rd   = opcode & 0b111u;
        uint32_t addr = r[rb] + r[ro];

        if (((opcode >> 9) & 0b1u) == 0) {
            uint32_t op = (opcode >> 10) & 0b11u;
            switch (op) {
                case 0b00: bus.write32(addr, r[rd]); break;
                case 0b01: bus.write8(addr, static_cast<uint8_t>(r[rd])); break;
                case 0b10: r[rd] = bus.read32(addr); break;
                case 0b11: r[rd] = bus.read8(addr); break;
            }
        } else {
            uint32_t op = (opcode >> 10) & 0b11u;
            switch (op) {
                case 0b00: bus.write16(addr, static_cast<uint16_t>(r[rd])); break;
                case 0b01: r[rd] = static_cast<uint32_t>(static_cast<int32_t>(static_cast<int8_t>(bus.read8(addr)))); break;
                case 0b10: r[rd] = bus.read16(addr); break;
                case 0b11: r[rd] = static_cast<uint32_t>(static_cast<int32_t>(static_cast<int16_t>(bus.read16(addr)))); break;
            }
        }
        return;
    }

    // Format 9: Load/Store Word or Byte with Immediate Offset (bits 15..13 == 0b011)
    if ((opcode >> 13) == 0b011u) {
        bool byteAccess = ((opcode >> 12) & 0b1u) != 0;
        bool isLoad     = ((opcode >> 11) & 0b1u) != 0;
        uint32_t offset = (opcode >> 6) & 0b1'1111u;
        uint32_t rb     = (opcode >> 3) & 0b111u;
        uint32_t rd     = opcode & 0b111u;
        uint32_t addr   = r[rb] + (byteAccess ? offset : (offset << 2));

        if (isLoad) {
            r[rd] = byteAccess ? bus.read8(addr) : bus.read32(addr);
        } else {
            if (byteAccess) bus.write8(addr, static_cast<uint8_t>(r[rd]));
            else            bus.write32(addr, r[rd]);
        }
        return;
    }

    // Format 10: Load/Store Halfword with Immediate Offset (bits 15..12 == 0b1000)
    if ((opcode >> 12) == 0b1000u) {
        bool isLoad     = ((opcode >> 11) & 0b1u) != 0;
        uint32_t offset = ((opcode >> 6) & 0b1'1111u) << 1;
        uint32_t rb     = (opcode >> 3) & 0b111u;
        uint32_t rd     = opcode & 0b111u;
        uint32_t addr   = r[rb] + offset;
        if (isLoad) r[rd] = bus.read16(addr);
        else        bus.write16(addr, static_cast<uint16_t>(r[rd]));
        return;
    }

    // Format 11: SP-Relative Load/Store (bits 15..12 == 0b1001)
    if ((opcode >> 12) == 0b1001u) {
        bool isLoad   = ((opcode >> 11) & 0b1u) != 0;
        uint32_t rd   = (opcode >> 8) & 0b111u;
        uint32_t addr = r[13] + ((opcode & 0b1111'1111u) << 2);
        if (isLoad) r[rd] = bus.read32(addr);
        else        bus.write32(addr, r[rd]);
        return;
    }

    // Format 12: Load Address from PC or SP (bits 15..12 == 0b1010)
    if ((opcode >> 12) == 0b1010u) {
        bool useSP   = ((opcode >> 11) & 0b1u) != 0;
        uint32_t rd  = (opcode >> 8) & 0b111u;
        uint32_t imm = (opcode & 0b1111'1111u) << 2;
        r[rd] = (useSP ? r[13] : (r[15] & ~0b10u)) + imm;
        return;
    }

    // Format 13: Add Offset to Stack Pointer (bits 15..8 == 0b10110000)
    if ((opcode >> 8) == 0b1011'0000u) {
        bool isSub   = ((opcode >> 7) & 0b1u) != 0;
        uint32_t imm = (opcode & 0b0111'1111u) << 2;
        r[13] = isSub ? (r[13] - imm) : (r[13] + imm);
        return;
    }

    // Format 14: Push / Pop Registers (bits 15..12 == 0b1011, bits 10..9 == 0b10)
    if ((opcode >> 12) == 0b1011u && ((opcode >> 9) & 0b11u) == 0b10u) {
        bool isPop   = ((opcode >> 11) & 0b1u) != 0;
        bool pclr    = ((opcode >> 8)  & 0b1u) != 0;
        uint8_t list = static_cast<uint8_t>(opcode & 0b1111'1111u);

        if (!isPop) {
            if (pclr) {
                r[13] -= 4;
                bus.write32(r[13], r[14]);
            }
            for (int i = 7; i >= 0; --i) {
                if ((list >> i) & 0b1u) {
                    r[13] -= 4;
                    bus.write32(r[13], r[i]);
                }
            }
        } else {
            for (int i = 0; i < 8; ++i) {
                if ((list >> i) & 0b1u) {
                    r[i] = bus.read32(r[13]);
                    r[13] += 4;
                }
            }
            if (pclr) {
                r[15] = bus.read32(r[13]);
                r[13] += 4;
                flushPipeline();
            }
        }
        return;
    }

    // Format 15: Multiple Load/Store (LDMIA / STMIA, bits 15..12 == 0b1100)
    if ((opcode >> 12) == 0b1100u) {
        bool isLoad   = ((opcode >> 11) & 0b1u) != 0;
        uint32_t rb   = (opcode >> 8) & 0b111u;
        uint8_t list  = static_cast<uint8_t>(opcode & 0b1111'1111u);
        uint32_t addr = r[rb];

        for (int i = 0; i < 8; ++i) {
            if (((list >> i) & 0b1u) == 0) continue;
            if (isLoad) r[i] = bus.read32(addr);
            else        bus.write32(addr, r[i]);
            addr += 4;
        }
        if (!(isLoad && ((list >> rb) & 0b1u))) {
            r[rb] = addr;
        }
        return;
    }

    // Format 17: Software Interrupt (SWI, bits 15..8 == 0b11011111)
    if ((opcode >> 8) == 0b1101'1111u) {
        uint8_t comment = static_cast<uint8_t>(opcode & 0b1111'1111u);
        Bios::handleSWI(comment, *this, bus);
        return;
    }

    // Format 16: Conditional Branch (bits 15..12 == 0b1101, cond < 0b1110)
    if ((opcode >> 12) == 0b1101u) {
        uint32_t cond = (opcode >> 8) & 0b1111u;
        if (cond < 0b1110u && checkCondition(cond)) {
            int32_t offset = static_cast<int32_t>(static_cast<int8_t>(opcode & 0b1111'1111u)) * 2;
            r[15] += offset;
            flushPipeline();
        }
        return;
    }

    // Format 18: Unconditional Branch (bits 15..11 == 0b11100)
    if ((opcode >> 11) == 0b11100u) {
        uint32_t rawOffset = opcode & 0b0111'1111'1111u;
        int32_t offset = static_cast<int32_t>(rawOffset << 21) >> 20;
        r[15] += offset;
        flushPipeline();
        return;
    }

    // Format 19: Long Branch with Link (BL, 2-part 32-bit sequence, bits 15..12 == 0b1111)
    if ((opcode >> 12) == 0b1111u) {
        bool isSecond  = ((opcode >> 11) & 0b1u) != 0;
        uint32_t imm11 = opcode & 0b0111'1111'1111u;
        if (!isSecond) {
            int32_t offset = static_cast<int32_t>(imm11 << 21) >> 9;
            r[14] = r[15] + offset;
        } else {
            uint32_t nextInstr = r[15] - 2;
            r[15] = r[14] + (imm11 << 1);
            r[14] = nextInstr | 0b1u;
            flushPipeline();
        }
        return;
    }
}

/**
 * @brief Executes ARM Block Data Transfer (`LDM` / `STM`).
 *
 * Opcode layout:
 * - Bit 24 (`P`): Pre/Post indexing.
 * - Bit 23 (`U`): Up (`1` = increment) / Down (`0` = decrement).
 * - Bit 22 (`S`): PSR & force user mode (`1` restores CPSR from SPSR when loading R15).
 * - Bit 21 (`W`): Write-back final address into `Rn`.
 * - Bit 20 (`L`): Load (`1`) / Store (`0`).
 * - Bits 19..16:  Base register `Rn`.
 * - Bits 15..0:   16-bit register bitmask (bit `i` corresponds to `r[i]`).
 */
void Cpu::execBlockDataTransfer(uint32_t opcode) {
    bool preIndex  = ((opcode >> 24) & 0b1u) != 0;
    bool addOffset = ((opcode >> 23) & 0b1u) != 0;
    bool psrForce  = ((opcode >> 22) & 0b1u) != 0;
    bool writeBack = ((opcode >> 21) & 0b1u) != 0;
    bool isLoad    = ((opcode >> 20) & 0b1u) != 0;
    uint32_t rn    = (opcode >> 16) & 0b1111u;
    uint16_t list  = static_cast<uint16_t>(opcode & 0b1111'1111'1111'1111u);

    uint32_t count = 0;
    for (int i = 0; i < 16; i++) {
        if ((list >> i) & 0b1u) {
            ++count;
        }
    }

    uint32_t base    = r[rn];
    uint32_t newBase = addOffset ? (base + count * 4) : (base - count * 4);

    uint32_t addr = 0;
    if (addOffset) {
        addr = preIndex ? (base + 4) : base;
    } else {
        addr = preIndex ? newBase : (newBase + 4);
    }

    for (int i{}; i < 16; i++) {
        if (((list >> i) & 0b1u) == 0) {
            continue;
        }

        if (isLoad) {
            r[i] = bus.read32(addr);
            if (i == 15) {
                if (psrForce) {
                    uint32_t restored = getSPSR();
                    switchMode(restored & MODE_MASK);
                    cpsr = restored;
                }
                flushPipeline();
            }
        } else {
            uint32_t val = (i == 15) ? (r[15] + 4) : r[i];
            bus.write32(addr, val);
        }

        addr += 4;
    }

    if (writeBack && !(isLoad && ((list >> rn) & 0b1u))) {
        r[rn] = newBase;
    }
}

/**
 * @brief Executes ARM Halfword and Signed Data Transfer (`LDRH`, `STRH`, `LDRSB`, `LDRSH`).
 *
 * Opcode layout:
 * - Bit 24 (`P`): Pre/Post indexing.
 * - Bit 23 (`U`): Add (`1`) / Subtract (`0`) offset.
 * - Bit 22 (`I`): `1` = 8-bit immediate (`(bits 11..8 << 4) | bits 3..0`), `0` = register `Rm`.
 * - Bit 21 (`W`): Write-back into `Rn`.
 * - Bit 20 (`L`): Load (`1`) / Store (`0`).
 * - Bits 6..5 (`SH`): `0b01` = unsigned halfword, `0b10` = signed byte, `0b11` = signed halfword.
 */
void Cpu::execHalfwordTransfer(uint32_t opcode) {
    bool preIndex    = ((opcode >> 24) & 0b1u) != 0;
    bool addOffset   = ((opcode >> 23) & 0b1u) != 0;
    bool isImmediate = ((opcode >> 22) & 0b1u) != 0;
    bool writeBack   = ((opcode >> 21) & 0b1u) != 0;
    bool isLoad      = ((opcode >> 20) & 0b1u) != 0;

    uint32_t rn = (opcode >> 16) & 0b1111u;
    uint32_t rd = (opcode >> 12) & 0b1111u;
    uint32_t sh = (opcode >> 5) & 0b11u;
    uint32_t offset = 0;

    if (isImmediate) {
        uint32_t immH = (opcode >> 8) & 0b1111u;
        uint32_t immL = opcode & 0b1111u;
        offset = (immH << 4) | immL;
    } else {
        uint32_t rm = opcode & 0b1111u;
        offset = r[rm];
    }

    uint32_t baseAddr = r[rn];
    uint32_t newAddr  = addOffset ? (baseAddr + offset) : (baseAddr - offset);
    uint32_t addr     = preIndex ? newAddr : baseAddr;

    if (isLoad) {
        switch (sh) {
            case 0b01: // LDRH
                r[rd] = bus.read16(addr);
                break;
            case 0b10: // LDRSB
                r[rd] = static_cast<uint32_t>(static_cast<int8_t>(static_cast<uint8_t>(bus.read8(addr))));
                break;
            case 0b11: // LDRSH
                r[rd] = static_cast<uint32_t>(static_cast<int16_t>(static_cast<uint16_t>(bus.read16(addr))));
                break;
            default:
                break;
        }
        if (rd == 15) {
            flushPipeline();
        }
    } else if (sh == 0b01) {
        // STRH
        uint32_t val = (rd == 15) ? (r[15] + 4) : r[rd];
        bus.write16(addr, static_cast<uint16_t>(val & 0b1111'1111'1111'1111u));
    }

    if ((!preIndex || writeBack) && !(isLoad && rn == rd)) {
        r[rn] = newAddr;
    }
}

/**
 * @brief Executes 32-bit ARM Multiply (`MUL`) and Multiply-Accumulate (`MLA`).
 *
 * - Bit 21 (`A`): Accumulate `r[rn]` into product.
 * - Bit 20 (`S`): Update N and Z flags.
 */
void Cpu::execMultiply(uint32_t opcode) {
    bool accumulate = ((opcode >> 21) & 0b1u) != 0;
    bool setFlags   = ((opcode >> 20) & 0b1u) != 0;

    uint32_t rd = (opcode >> 16) & 0b1111u;
    uint32_t rn = (opcode >> 12) & 0b1111u;
    uint32_t rs = (opcode >> 8)  & 0b1111u;
    uint32_t rm = opcode & 0b1111u;

    uint32_t result = r[rm] * r[rs];
    if (accumulate) {
        result += r[rn];
    }

    r[rd] = result;

    if (setFlags) {
        setFlag(FLAG_N, (result >> 31) != 0);
        setFlag(FLAG_Z, result == 0);
    }
}

/**
 * @brief Executes 64-bit ARM Multiply Long (`UMULL`, `UMLAL`, `SMULL`, `SMLAL`).
 *
 * - Bit 22 (`U`): `1` = signed, `0` = unsigned.
 * - Bit 21 (`A`): Accumulate 64-bit `(r[rdHi] << 32) | r[rdLo]`.
 * - Bit 20 (`S`): Update N (bit 63) and Z flags.
 */
void Cpu::execMultiplyLong(uint32_t opcode) {
    bool isSigned   = ((opcode >> 22) & 0b1u) != 0;
    bool accumulate = ((opcode >> 21) & 0b1u) != 0;
    bool setFlags   = ((opcode >> 20) & 0b1u) != 0;

    uint32_t rdHi = (opcode >> 16) & 0b1111u;
    uint32_t rdLo = (opcode >> 12) & 0b1111u;
    uint32_t rs   = (opcode >> 8)  & 0b1111u;
    uint32_t rm   = opcode & 0b1111u;

    uint64_t result = 0;

    if (isSigned) {
        int64_t a = static_cast<int64_t>(static_cast<int32_t>(r[rm]));
        int64_t b = static_cast<int64_t>(static_cast<int32_t>(r[rs]));
        int64_t prod = a * b;
        if (accumulate) {
            uint64_t acc = (static_cast<uint64_t>(r[rdHi]) << 32) | r[rdLo];
            prod += static_cast<int64_t>(acc);
        }
        result = static_cast<uint64_t>(prod);
    } else {
        uint64_t a = static_cast<uint64_t>(r[rm]);
        uint64_t b = static_cast<uint64_t>(r[rs]);
        result = a * b;
        if (accumulate) {
            uint64_t acc = (static_cast<uint64_t>(r[rdHi]) << 32) | r[rdLo];
            result += acc;
        }
    }

    r[rdLo] = static_cast<uint32_t>(result & 0b1111'1111'1111'1111'1111'1111'1111'1111ull);
    r[rdHi] = static_cast<uint32_t>(result >> 32);

    if (setFlags) {
        setFlag(FLAG_N, (result >> 63) != 0);
        setFlag(FLAG_Z, result == 0);
    }
}

/**
 * @brief Enters an ARM hardware exception (e.g. IRQ at vector `0b0001'1000u`).
 *
 * Saves the current CPSR into the new mode's SPSR, stores the return address in
 * `r[14]` (`r[15]` in Thumb or `r[15] - 4` in ARM so `SUBS PC, LR, #4` resumes at
 * the next unexecuted instruction), switches to ARM state (`FLAG_T = 0`), masks
 * IRQs (`FLAG_I = 1`), and flushes the pipeline at `vector`.
 */
void Cpu::triggerException(uint32_t vector, uint32_t newMode) {
    uint32_t oldCpsr    = cpsr;
    uint32_t returnAddr = getFlag(FLAG_T) ? r[15] : (r[15] - 4u);

    switchMode(newMode);
    setSPSR(oldCpsr);
    r[14] = returnAddr;

    setFlag(FLAG_T, false);
    setFlag(FLAG_I, true);
    if (newMode == MODE_FIQ) {
        setFlag(FLAG_F, true);
    }

    r[15] = vector;
    flushPipeline();
}

/**
 * @brief Executes ARM PSR Transfer instructions (`MRS` and `MSR`).
 *
 * Field mask bits in `MSR`:
 * - Bit 19 (`f`): Flags byte (`0b1111'1111'0000'0000'0000'0000'0000'0000u`) — N, Z, C, V.
 * - Bit 18 (`s`): Status byte (`0b0000'0000'1111'1111'0000'0000'0000'0000u`).
 * - Bit 17 (`x`): Extension byte (`0b0000'0000'0000'0000'1111'1111'0000'0000u`).
 * - Bit 16 (`c`): Control byte (`0b0000'0000'0000'0000'0000'0000'1111'1111u`) — I, F, T, Mode.
 */
void Cpu::execPSRTransfer(uint32_t opcode) {
    bool useSPSR = ((opcode >> 22) & 0b1u) != 0;
    bool isMSR   = ((opcode >> 21) & 0b1u) != 0;

    if (!isMSR) {
        uint32_t rd = (opcode >> 12) & 0b1111u;
        r[rd] = useSPSR ? getSPSR() : cpsr;
        return;
    }

    uint32_t value = 0;
    bool isImmediate = ((opcode >> 25) & 0b1u) != 0;
    if (isImmediate) {
        uint32_t imm = opcode & 0b1111'1111u;
        uint32_t rot = ((opcode >> 8) & 0b1111u) * 2;
        value = (rot == 0) ? imm : ((imm >> rot) | (imm << (32 - rot)));
    } else {
        value = r[opcode & 0b1111u];
    }

    uint32_t mask = 0;
    if (opcode & (1u << 19)) mask |= 0b1111'1111'0000'0000'0000'0000'0000'0000u; // f
    if (opcode & (1u << 18)) mask |= 0b0000'0000'1111'1111'0000'0000'0000'0000u; // s
    if (opcode & (1u << 17)) mask |= 0b0000'0000'0000'0000'1111'1111'0000'0000u; // x
    if (opcode & (1u << 16)) mask |= 0b0000'0000'0000'0000'0000'0000'1111'1111u; // c

    if (useSPSR) {
        setSPSR((getSPSR() & ~mask) | (value & mask));
    } else {
        if (getMode() == MODE_USR) {
            mask &= 0b1111'1111'0000'0000'0000'0000'0000'0000u;
        }
        uint32_t newCpsr = (cpsr & ~mask) | (value & mask);
        if (mask & MODE_MASK) {
            switchMode(newCpsr & MODE_MASK);
        }
        cpsr = newCpsr;
    }
}

/**
 * @brief Executes ARM Single Data Swap (`SWP` / `SWPB`).
 *
 * Atomically reads `[r[rn]]`, writes `r[rm]` to `[r[rn]]`, and stores the
 * previous memory value into `r[rd]`. Bit 22 selects 8-bit (`1`) or 32-bit (`0`).
 */
void Cpu::execSwap(uint32_t opcode) {
    bool byteSwap = ((opcode >> 22) & 0b1u) != 0;
    uint32_t rn   = (opcode >> 16) & 0b1111u;
    uint32_t rd   = (opcode >> 12) & 0b1111u;
    uint32_t rm   = opcode & 0b1111u;

    uint32_t addr = r[rn];
    if (byteSwap) {
        uint8_t oldVal = bus.read8(addr);
        bus.write8(addr, static_cast<uint8_t>(r[rm] & 0b1111'1111u));
        r[rd] = oldVal;
    } else {
        uint32_t oldVal = bus.read32(addr);
        bus.write32(addr, r[rm]);
        r[rd] = oldVal;
    }
}
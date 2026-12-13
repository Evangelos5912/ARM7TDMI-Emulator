#pragma once
#include <cstdint>
#include "../bus/bus.hpp"

/**
 * @class Cpu
 * @brief Emulates the ARM7TDMI (ARMv4T) 32-bit RISC processor core.
 *
 * Implements both the 32-bit ARM and 16-bit Thumb instruction sets, a 3-stage
 * fetch/decode/execute pipeline, hardware register banking for R8..R14 and SPSR,
 * barrel shifting, and exception handling.
 */
class Cpu {
public:
    /**
     * @brief ARM7TDMI processor operating modes encoded in CPSR bits 4..0.
     *
     * - `0b10000` (USR): Unprivileged user mode (shares bank 0 with SYS).
     * - `0b10001` (FIQ): Fast Interrupt Request mode (banks R8..R12, R13, R14, SPSR).
     * - `0b10010` (IRQ): Standard Interrupt Request mode (banks R13, R14, SPSR).
     * - `0b10011` (SVC): Supervisor mode for software interrupts and reset.
     * - `0b10111` (ABT): Abort mode for memory prefetch/data aborts.
     * - `0b11011` (UND): Undefined instruction mode.
     * - `0b11111` (SYS): Privileged system mode (shares bank 0 with USR).
     */
    enum Mode : uint32_t {
        MODE_USR = 0b10000,
        MODE_FIQ = 0b10001,
        MODE_IRQ = 0b10010,
        MODE_SVC = 0b10011,
        MODE_ABT = 0b10111,
        MODE_UND = 0b11011,
        MODE_SYS = 0b11111,
    };

    /**
     * @brief CPSR (Current Program Status Register) bitmasks.
     *
     * - Bit 31 (`FLAG_N`): Negative condition flag (copy of result sign bit).
     * - Bit 30 (`FLAG_Z`): Zero condition flag (`1` if result == 0).
     * - Bit 29 (`FLAG_C`): Carry / Borrow / Extend flag.
     * - Bit 28 (`FLAG_V`): Signed arithmetic Overflow flag.
     * - Bit 7  (`FLAG_I`): IRQ disable (`1` = IRQs masked, `0` = IRQs enabled).
     * - Bit 6  (`FLAG_F`): FIQ disable (`1` = FIQs masked, `0` = FIQs enabled).
     * - Bit 5  (`FLAG_T`): State bit (`0` = 32-bit ARM state, `1` = 16-bit Thumb state).
     * - Bits 4..0 (`MODE_MASK`): Active processor mode.
     */
    static constexpr uint32_t FLAG_N    = 0b1000'0000'0000'0000'0000'0000'0000'0000u; // Bit 31
    static constexpr uint32_t FLAG_Z    = 0b0100'0000'0000'0000'0000'0000'0000'0000u; // Bit 30
    static constexpr uint32_t FLAG_C    = 0b0010'0000'0000'0000'0000'0000'0000'0000u; // Bit 29
    static constexpr uint32_t FLAG_V    = 0b0001'0000'0000'0000'0000'0000'0000'0000u; // Bit 28

    static constexpr uint32_t FLAG_I    = 0b0000'0000'0000'0000'0000'0000'1000'0000u; // Bit 7
    static constexpr uint32_t FLAG_F    = 0b0000'0000'0000'0000'0000'0000'0100'0000u; // Bit 6
    static constexpr uint32_t FLAG_T    = 0b0000'0000'0000'0000'0000'0000'0010'0000u; // Bit 5

    static constexpr uint32_t MODE_MASK = 0b0000'0000'0000'0000'0000'0000'0001'1111u; // Bits 4..0

    explicit Cpu(Bus& bus);

    /// Resets all general-purpose registers, banked registers, CPSR, halt state, and pipeline.
    void reset();

    /// Active general-purpose registers: R0..R12, R13 (SP), R14 (LR), R15 (PC).
    uint32_t r[16]{};

    /// Current Program Status Register.
    uint32_t cpsr = 0b0000'0000'0000'0000'0000'0000'0000'0000u;

    bool getFlag(uint32_t flagMask) const;
    void setFlag(uint32_t flagMask, bool value);

    uint32_t getMode() const;
    void switchMode(uint32_t newMode);

    uint32_t getSPSR() const;
    void setSPSR(uint32_t value);

    void flushPipeline();
    uint32_t step();
    bool checkCondition(uint32_t cond) const;

    void triggerException(uint32_t vector, uint32_t newMode);
    bool halted = false;

private:
    Bus& bus;

    static int modeToBankIndex(uint32_t mode);

    uint32_t r8_usr[5]{};    ///< Banked R8..R12 for non-FIQ modes
    uint32_t r8_fiq[5]{};    ///< Banked R8..R12 for FIQ mode
    uint32_t r13_bank[6]{};  ///< Banked Stack Pointer (R13) per mode bank
    uint32_t r14_bank[6]{};  ///< Banked Link Register (R14) per mode bank
    uint32_t spsr_bank[6]{}; ///< Banked Saved Program Status Register per mode bank

    uint32_t pipeline[2]{};  ///< Prefetch queue: [0] = execute, [1] = decode/next fetched opcode
    bool pipelineFlushed = false;

    void executeARM(uint32_t opcode);
    void execBranch(uint32_t opcode);
    void execDataProcessing(uint32_t opcode);
    void execSingleDataTransfer(uint32_t opcode);

    uint32_t barrelShift(uint32_t value, uint32_t shiftType, uint32_t shiftAmount, bool isRegShift, bool& carryOut) const;

    void execBranchAndExchange(uint32_t opcode);
    void executeThumb(uint16_t opcode);

    void execBlockDataTransfer(uint32_t opcode);
    void execHalfwordTransfer(uint32_t opcode);

    void execMultiply(uint32_t opcode);
    void execMultiplyLong(uint32_t opcode);

    void execPSRTransfer(uint32_t opcode);
    void execSwap(uint32_t opcode);
};
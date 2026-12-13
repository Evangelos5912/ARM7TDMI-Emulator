#pragma once
#include <cstdint>

class Cpu;
class Bus;

/**
 * @class Bios
 * @brief High-Level Emulation (HLE) of ARMv4T Software Interrupt (SWI) system calls.
 *
 * Intercepts ARM (`SWI #comment`, bits 23..16) and Thumb (`SWI #comment`, bits 7..0)
 * instructions and executes the corresponding math, idle/halt, and block memory
 * transfer routines directly in C++ without requiring an external ROM image.
 */
class Bios {
public:
    /// Dispatches a software interrupt identified by its 8-bit `comment` index.
    static void handleSWI(uint8_t comment, Cpu& cpu, Bus& bus);

private:
    /// Signed 32-bit division (`SWI 6` = Div, `SWI 7` = DivArm with swapped operand registers).
    static void swiDiv(Cpu& cpu, bool armOrder);

    /// Unsigned 32-bit integer square root (`SWI 8`).
    static void swiSqrt(Cpu& cpu);

    /// 16-bit or 32-bit block memory copy / fill (`SWI 11`).
    static void swiCpuSet(Cpu& cpu, Bus& bus);

    /// Word-aligned 32-bit block memory copy / fill in 8-word bursts (`SWI 12`).
    static void swiCpuFastSet(Cpu& cpu, Bus& bus);
};
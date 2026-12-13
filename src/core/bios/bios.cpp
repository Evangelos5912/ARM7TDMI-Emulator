/**
 * @file bios.cpp
 * @brief High-Level Emulation (HLE) implementation of ARMv4T SWI system routines.
 */

#include "bios.hpp"
#include "../cpu/cpu.hpp"
#include "../bus/bus.hpp"
#include <cmath>
#include <cstdlib>
#include <iostream>

/**
 * @brief Routes an 8-bit Software Interrupt (`comment`) to its HLE handler.
 *
 * Supported SWI numbers:
 * - `0b0000'0010` (2): Halt CPU until next enabled interrupt.
 * - `0b0000'0100` (4): IntrWait (enable global interrupts and halt).
 * - `0b0000'0101` (5): SyncIntrWait (enable global interrupts and halt).
 * - `0b0000'0110` (6): Signed 32-bit division (`R0 / R1`).
 * - `0b0000'0111` (7): Signed 32-bit division with swapped inputs (`R1 / R0`).
 * - `0b0000'1000` (8): Unsigned 32-bit integer square root (`sqrt(R0)`).
 * - `0b0000'1011` (11): 16-bit / 32-bit memory copy or fill (`CpuSet`).
 * - `0b0000'1100` (12): Fast 32-bit memory copy or fill in 8-word chunks (`CpuFastSet`).
 *
 * Global Interrupt Master Enable (`IME`) address breakdown (`0b0000'0100'0000'0000'0000'0010'0000'1000u`):
 * - Bits 31..24 (`0b0000'0100`): Memory-mapped I/O region.
 * - Bits 23..0  (`0b0000'0000'0000'0010'0000'1000`): Offset 520 (`IME`, bit 0 = master enable).
 */
void Bios::handleSWI(uint8_t comment, Cpu& cpu, Bus& bus) {
    switch (comment) {
        case 0b0000'0010: // SWI 2: Halt
        case 0b0000'0100: // SWI 4: IntrWait
        case 0b0000'0101: // SWI 5: SyncIntrWait
            bus.write16(0b0000'0100'0000'0000'0000'0010'0000'1000u, 0b1u);
            cpu.halted = true;
            break;

        case 0b0000'0110: // SWI 6: Div
            swiDiv(cpu, false);
            break;

        case 0b0000'0111: // SWI 7: DivArm
            swiDiv(cpu, true);
            break;

        case 0b0000'1000: // SWI 8: Sqrt
            swiSqrt(cpu);
            break;

        case 0b0000'1011: // SWI 11: CpuSet
            swiCpuSet(cpu, bus);
            break;

        case 0b0000'1100: // SWI 12: CpuFastSet
            swiCpuFastSet(cpu, bus);
            break;

        default:
            std::cerr << "Unhandled SWI: " << static_cast<int>(comment) << "\n";
            break;
    }
}

/**
 * @brief Signed 32-bit integer division (`SWI 6` / `SWI 7`).
 *
 * Register ABI:
 * - Inputs:  `armOrder == false` -> `r[0]` = numerator, `r[1]` = denominator.
 *            `armOrder == true`  -> `r[0]` = denominator, `r[1]` = numerator.
 * - Outputs: `r[0]` = quotient (`num / den`), `r[1]` = remainder (`num % den`),
 *            `r[3]` = absolute quotient (`|num / den|`).
 */
void Bios::swiDiv(Cpu& cpu, bool armOrder) {
    int32_t num = static_cast<int32_t>(armOrder ? cpu.r[1] : cpu.r[0]);
    int32_t den = static_cast<int32_t>(armOrder ? cpu.r[0] : cpu.r[1]);

    if (den == 0) {
        return;
    }

    int32_t quot = num / den;
    int32_t rem  = num % den;

    cpu.r[0] = static_cast<uint32_t>(quot);
    cpu.r[1] = static_cast<uint32_t>(rem);
    cpu.r[3] = static_cast<uint32_t>(std::abs(quot));
}

/**
 * @brief Unsigned 32-bit integer square root (`SWI 8`).
 *
 * Input:  `r[0]` = unsigned 32-bit radicand.
 * Output: `r[0]` = floor of `sqrt(r[0])`.
 */
void Bios::swiSqrt(Cpu& cpu) {
    uint32_t val = cpu.r[0];
    cpu.r[0] = static_cast<uint32_t>(std::sqrt(static_cast<double>(val)));
}

/**
 * @brief Block memory copy or fixed-source fill (`SWI 11`: CpuSet).
 *
 * Register ABI:
 * - `r[0]`: Source address.
 * - `r[1]`: Destination address.
 * - `r[2]`: Control word bit layout:
 *   - Bits 20..0 (`0b0001'1111'1111'1111'1111'1111u`): Transfer unit count.
 *   - Bit 24: `0` = copy (increment source), `1` = fill (keep source address fixed).
 *   - Bit 26: `0` = 16-bit halfword units (step = 2), `1` = 32-bit word units (step = 4).
 */
void Bios::swiCpuSet(Cpu& cpu, Bus& bus) {
    uint32_t src  = cpu.r[0];
    uint32_t dst  = cpu.r[1];
    uint32_t ctrl = cpu.r[2];

    uint32_t count = ctrl & 0b0001'1111'1111'1111'1111'1111u;
    bool fixedSrc  = (ctrl & (1u << 24)) != 0;
    bool is32Bit   = (ctrl & (1u << 26)) != 0;
    uint32_t step  = is32Bit ? 4u : 2u;

    for (uint32_t i = 0; i < count; ++i) {
        if (is32Bit) {
            bus.write32(dst, bus.read32(src));
        } else {
            bus.write16(dst, bus.read16(src));
        }
        if (!fixedSrc) src += step;
        dst += step;
    }
}

/**
 * @brief Word-aligned 32-bit block copy or fill (`SWI 12`: CpuFastSet).
 *
 * Register ABI:
 * - `r[0]`: Source address (word-aligned via `~0b11u`).
 * - `r[1]`: Destination address (word-aligned via `~0b11u`).
 * - `r[2]`: Control word bit layout:
 *   - Bits 20..0 (`0b0001'1111'1111'1111'1111'1111u`): Word count, rounded up to a
 *     multiple of 8 words (`(count + 7u) & ~0b111u`).
 *   - Bit 24: `0` = copy (increment source by 4), `1` = fill (fixed source word).
 */
void Bios::swiCpuFastSet(Cpu& cpu, Bus& bus) {
    uint32_t src  = cpu.r[0] & ~0b11u;
    uint32_t dst  = cpu.r[1] & ~0b11u;
    uint32_t ctrl = cpu.r[2];

    uint32_t count = (ctrl & 0b0001'1111'1111'1111'1111'1111u);
    count = (count + 7u) & ~0b111u;
    bool fixedSrc = (ctrl & (1u << 24)) != 0;

    for (uint32_t i = 0; i < count; ++i) {
        bus.write32(dst, bus.read32(src));
        if (!fixedSrc) src += 4u;
        dst += 4u;
    }
}
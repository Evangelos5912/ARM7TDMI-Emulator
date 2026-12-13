/**
 * @file bus.cpp
 * @brief 32-bit ARM7TDMI memory bus and address decoding implementation.
 */

#include "bus.hpp"
#include <cstring>
#include <fstream>
#include <iostream>

// Isolates bits 7..0 when splitting 16-bit or 32-bit values into byte lanes.
static constexpr uint32_t byteMask    = 0b1111'1111u;

// Clears bit 0 (~0b01u) to enforce 2-byte halfword alignment.
static constexpr uint32_t align16Mask = ~0b01u;

// Clears bits 1..0 (~0b11u) to enforce 4-byte word alignment.
static constexpr uint32_t align32Mask = ~0b11u;

Bus::Bus() {
    // Initialize the 10-bit active-low input register with bits 9..0 set to 1 (all idle).
    setKeyInput(0b0000'0011'1111'1111u);
    loadMiniBios();
}

/**
 * @brief Sets pending interrupt bit(s) in the Interrupt Request Flags register (`IF`).
 *
 * Address breakdown for `IF` (`0b0000'0100'0000'0000'0000'0010'0000'0010u`):
 * - Bits 31..24 (`0b0000'0100`): Memory-mapped I/O region.
 * - Bits 23..0  (`0b0000'0000'0000'0010'0000'0010`): Offset 514 (`IF`, 16-bit little-endian).
 */
void Bus::requestInterrupt(uint16_t mask) {
    uint16_t currentIF = read16(0b0000'0100'0000'0000'0000'0010'0000'0010u);
    currentIF |= mask;
    io[0b10'0000'0010] = static_cast<uint8_t>(currentIF & 0b1111'1111u);
    io[0b10'0000'0011] = static_cast<uint8_t>((currentIF >> 8) & 0b1111'1111u);
    updateIrqPending();
}

/**
 * @brief Writes the 10-bit active-low input state to I/O offsets `0b01'0011'0000`..`0b01'0011'0001`.
 */
void Bus::setKeyInput(uint16_t state) {
    io[0b01'0011'0000] = static_cast<uint8_t>(state & 0b1111'1111u);
    io[0b01'0011'0001] = static_cast<uint8_t>((state >> 8) & 0b0000'0011u);
}

bool Bus::loadROM(const std::string& path) {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file) {
        return false;
    }

    std::streamsize size = file.tellg();
    if (size <= 0) {
        return false;
    }

    file.seekg(0, std::ios::beg);
    rom.resize(static_cast<size_t>(size));
    return static_cast<bool>(file.read(reinterpret_cast<char*>(rom.data()), size));
}

void Bus::loadROMBytes(const std::vector<uint8_t>& data) {
    rom = data;
}

/**
 * @brief Reads a single byte from the 32-bit address space.
 *
 * Region decoding uses bits 31..24 (`addr >> 24`):
 * - `0b0000'0000`: System BIOS (16 KB, unmirrored).
 * - `0b0000'0010`: EWRAM (256 KB; bits 17..0 index the array).
 * - `0b0000'0011`: IWRAM (32 KB; bits 14..0 index the array).
 * - `0b0000'0100`: I/O Registers (1 KB; bits 23..0 checked against `io.size()`).
 * - `0b0000'0101`: Palette Memory (1 KB; bits 9..0 index the array).
 * - `0b0000'0110`: Video RAM (96 KB; bits 16..0 wrap every 128 KB, upper 32 KB mirrors back).
 * - `0b0000'0111`: Object Attribute Memory (1 KB; bits 9..0 index the array).
 * - `0b0000'1000`..`0b0000'1101`: External ROM (bits 24..0 address up to 32 MB).
 * - `0b0000'1110`: External SRAM (32 KB; bits 14..0 index the array).
 */
uint8_t Bus::read8(uint32_t addr) const {
    uint32_t region = addr >> 24;

    switch (region) {
        case 0b0000'0000: // System BIOS
            return (addr < bios.size()) ? bios[addr] : 0;
        case 0b0000'0010: // EWRAM (256 KB, bits 17..0)
            return ewram[addr & 0b0011'1111'1111'1111'1111u];
        case 0b0000'0011: // IWRAM (32 KB, bits 14..0)
            return iwram[addr & 0b0111'1111'1111'1111u];
        case 0b0000'0100: // I/O Registers (1 KB)
            return ((addr & 0b1111'1111'1111'1111'1111'1111u) < io.size())
                ? io[addr & 0b0011'1111'1111u] : 0;
        case 0b0000'0101: // Palette Memory (1 KB, bits 9..0)
            return palette[addr & 0b0011'1111'1111u];
        case 0b0000'0110: { // Video RAM (96 KB, mirrored every 128 KB via bits 16..0)
            uint32_t offset = addr & 0b0001'1111'1111'1111'1111u;
            if (offset >= 96u * 1024u) {
                offset -= 32u * 1024u;
            }
            return vram[offset];
        }
        case 0b0000'0111: // Object Attribute Memory (1 KB, bits 9..0)
            return oam[addr & 0b0011'1111'1111u];
        case 0b0000'1110: // External SRAM (32 KB, bits 14..0)
            return sram[addr & 0b0111'1111'1111'1111u];
        case 0b0000'1000:
        case 0b0000'1001:
        case 0b0000'1010:
        case 0b0000'1011:
        case 0b0000'1100:
        case 0b0000'1101: { // External ROM (up to 32 MB, bits 24..0)
            uint32_t offset = addr & 0b0000'0001'1111'1111'1111'1111'1111'1111u;
            return (offset < rom.size()) ? rom[offset] : 0;
        }
        default:
            return 0;
    }
}

/**
 * @brief Writes a single byte to the 32-bit address space.
 *
 * Special I/O register behaviors (region `0b0000'0100`):
 * - Offsets `0b0010'0000'0010u`..`0b0010'0000'0011u` (`IF`): Write-1-to-clear.
 *   Writing a `1` bit acknowledges and clears that pending interrupt flag.
 * - Offsets `0b0001'0000'0000u`..`0b0001'0000'1111u` with `(offset & 0b11u) < 2u`:
 *   Writes update the timer reload latch (`timerReload[ch]`) instead of the live counter.
 * - Offsets `0b0000'1011'0000u`..`0b0000'1101'1111u`: Sets `dmaDirty = true`.
 */
void Bus::write8(uint32_t addr, uint8_t value) {
    uint32_t region = addr >> 24;

    switch (region) {
        case 0b0000'0010: // EWRAM (256 KB, bits 17..0)
            ewram[addr & 0b0011'1111'1111'1111'1111u] = value;
            break;
        case 0b0000'0011: // IWRAM (32 KB, bits 14..0)
            iwram[addr & 0b0111'1111'1111'1111u] = value;
            break;
        case 0b0000'0100: { // I/O Registers
            uint32_t offset = addr & 0b1111'1111'1111'1111'1111'1111u;
            if (offset == 0b0010'0000'0010u || offset == 0b0010'0000'0011u) {
                io[offset] &= ~value; // IF: write-1-to-clear
            } else if (offset >= 0b0001'0000'0000u && offset <= 0b0001'0000'1111u && ((offset & 0b11u) < 2u)) {
                int ch = static_cast<int>((offset - 0b0001'0000'0000u) / 4u);
                if ((offset & 0b1u) == 0) {
                    timerReload[ch] = (timerReload[ch] & 0b1111'1111'0000'0000u) | value;
                } else {
                    timerReload[ch] = (timerReload[ch] & 0b0000'0000'1111'1111u) | (static_cast<uint16_t>(value) << 8);
                }
            } else if (offset < io.size()) {
                io[offset] = value;
                if (offset >= 0b0000'1011'0000u && offset <= 0b0000'1101'1111u) {
                    dmaDirty = true;
                }
            }
            updateIrqPending();
            break;
        }
        case 0b0000'0101: // Palette Memory (1 KB, bits 9..0)
            palette[addr & 0b0011'1111'1111u] = value;
            break;
        case 0b0000'0110: { // Video RAM (96 KB: 64 KB + 32 KB mirrored)
            uint32_t offset = addr & 0b0001'1111'1111'1111'1111u;
            if (offset >= vram.size()) {
                offset -= 0b1000'0000'0000'0000u; // Subtract 32 KB (32,768 bytes)
            }
            vram[offset] = value;
            break;
        }
        case 0b0000'0111: // Object Attribute Memory (1 KB, bits 9..0)
            oam[addr & 0b0011'1111'1111u] = value;
            break;
        case 0b0000'1110: // External SRAM (32 KB, bits 14..0)
            sram[addr & 0b0111'1111'1111'1111u] = value;
            break;
        default:
            break;
    }
}

/// Reads a little-endian 16-bit halfword (bit 0 forced to 0 via `align16Mask`).
uint16_t Bus::read16(uint32_t addr) const {
    addr &= align16Mask;
    uint32_t region = addr >> 24;
    uint16_t val = 0;

    switch (region) {
        case 0b0000'0000:
            if (addr + 1 < bios.size()) std::memcpy(&val, &bios[addr], 2);
            return val;
        case 0b0000'0010:
            std::memcpy(&val, &ewram[addr & 0b0011'1111'1111'1111'1111u], 2);
            return val;
        case 0b0000'0011:
            std::memcpy(&val, &iwram[addr & 0b0111'1111'1111'1111u], 2);
            return val;
        case 0b0000'0100: {
            uint32_t off = addr & 0b1111'1111'1111'1111'1111'1111u;
            if (off + 1 < io.size()) std::memcpy(&val, &io[off], 2);
            return val;
        }
        case 0b0000'0101:
            std::memcpy(&val, &palette[addr & 0b0011'1111'1111u], 2);
            return val;
        case 0b0000'0110: {
            uint32_t off = addr & 0b0001'1111'1111'1111'1111u;
            if (off >= 96u * 1024u) off -= 32u * 1024u;
            std::memcpy(&val, &vram[off], 2);
            return val;
        }
        case 0b0000'0111:
            std::memcpy(&val, &oam[addr & 0b0011'1111'1111u], 2);
            return val;
        case 0b0000'1000: case 0b0000'1001: case 0b0000'1010:
        case 0b0000'1011: case 0b0000'1100: case 0b0000'1101: {
            uint32_t off = addr & 0b0000'0001'1111'1111'1111'1111'1111'1111u;
            if (off + 1 < rom.size()) std::memcpy(&val, &rom[off], 2);
            return val;
        }
        default:
            return static_cast<uint16_t>(read8(addr) | (read8(addr + 1) << 8));
    }
}

/// Writes a little-endian 16-bit halfword (bit 0 forced to 0).
void Bus::write16(uint32_t addr, uint16_t value) {
    addr &= align16Mask;
    write8(addr + 0, static_cast<uint8_t>((value >> 0) & byteMask));
    write8(addr + 1, static_cast<uint8_t>((value >> 8) & byteMask));
}

/// Reads a little-endian 32-bit word (bits 1..0 forced to 0 via `align32Mask`).
uint32_t Bus::read32(uint32_t addr) const {
    addr &= align32Mask;
    uint32_t region = addr >> 24;
    uint32_t val = 0;

    switch (region) {
        case 0b0000'0000:
            if (addr + 3 < bios.size()) std::memcpy(&val, &bios[addr], 4);
            return val;
        case 0b0000'0010:
            std::memcpy(&val, &ewram[addr & 0b0011'1111'1111'1111'1111u], 4);
            return val;
        case 0b0000'0011:
            std::memcpy(&val, &iwram[addr & 0b0111'1111'1111'1111u], 4);
            return val;
        case 0b0000'0100: {
            uint32_t off = addr & 0b1111'1111'1111'1111'1111'1111u;
            if (off + 3 < io.size()) std::memcpy(&val, &io[off], 4);
            return val;
        }
        case 0b0000'0101:
            std::memcpy(&val, &palette[addr & 0b0011'1111'1111u], 4);
            return val;
        case 0b0000'0110: {
            uint32_t off = addr & 0b0001'1111'1111'1111'1111u;
            if (off >= 96u * 1024u) off -= 32u * 1024u;
            std::memcpy(&val, &vram[off], 4);
            return val;
        }
        case 0b0000'0111:
            std::memcpy(&val, &oam[addr & 0b0011'1111'1111u], 4);
            return val;
        case 0b0000'1000: case 0b0000'1001: case 0b0000'1010:
        case 0b0000'1011: case 0b0000'1100: case 0b0000'1101: {
            uint32_t off = addr & 0b0000'0001'1111'1111'1111'1111'1111'1111u;
            if (off + 3 < rom.size()) std::memcpy(&val, &rom[off], 4);
            return val;
        }
        default:
            return read8(addr) | (read8(addr + 1) << 8) | (read8(addr + 2) << 16) | (read8(addr + 3) << 24);
    }
}

/// Writes a little-endian 32-bit word (bits 1..0 forced to 0).
void Bus::write32(uint32_t addr, uint32_t value) {
    addr &= align32Mask;
    write8(addr + 0, static_cast<uint8_t>((value >> 0) & byteMask));
    write8(addr + 1, static_cast<uint8_t>((value >> 8) & byteMask));
    write8(addr + 2, static_cast<uint8_t>((value >> 16) & byteMask));
    write8(addr + 3, static_cast<uint8_t>((value >> 24) & byteMask));
}

void Bus::loadProgram(uint32_t startAddr, const std::vector<uint8_t>& program) {
    for (uint32_t i{}; i < program.size(); i++) {
        write8(startAddr + i, program[i]);
    }
}

/// Updates the live readable timer counter at I/O offset `0b0001'0000'0000u + ch * 4`.
void Bus::setTimerCounter(int ch, uint16_t val) {
    uint32_t offset = 0b0001'0000'0000u + static_cast<uint32_t>(ch) * 4u;
    io[offset]     = static_cast<uint8_t>(val & 0b1111'1111u);
    io[offset + 1] = static_cast<uint8_t>((val >> 8) & 0b1111'1111u);
}

/**
 * @brief Installs a 6-instruction ARM IRQ trampoline at the hardware IRQ vector (`0b0001'1000u`).
 *
 * 1. `0b0001'1000u`: `STMFD SP!, {R0-R3, R12, LR}` — Save caller-saved registers and link register.
 * 2. `0b0001'1100u`: `MOV R0, #0b0000'0100'0000'0000'0000'0000'0000'0000` — Load I/O base address.
 * 3. `0b0010'0000u`: `ADD LR, PC, #0` — Set return address to the `LDMFD` instruction.
 * 4. `0b0010'0100u`: `LDR PC, [R0, #-4]` — Jump to the user IRQ handler pointer at the top of IWRAM.
 * 5. `0b0010'1000u`: `LDMFD SP!, {R0-R3, R12, LR}` — Restore saved registers.
 * 6. `0b0010'1100u`: `SUBS PC, LR, #4` — Return from IRQ mode and restore CPSR from SPSR_irq.
 */
void Bus::loadMiniBios() {
    auto putBiosWord = [&](uint32_t addr, uint32_t word) {
        bios[addr + 0] = static_cast<uint8_t>(word & 0b1111'1111u);
        bios[addr + 1] = static_cast<uint8_t>((word >> 8) & 0b1111'1111u);
        bios[addr + 2] = static_cast<uint8_t>((word >> 16) & 0b1111'1111u);
        bios[addr + 3] = static_cast<uint8_t>((word >> 24) & 0b1111'1111u);
    };

    putBiosWord(0b0001'1000u, 0b1110'1001'0010'1101'0101'0000'0000'1111u);
    putBiosWord(0b0001'1100u, 0b1110'0011'1010'0000'0000'0100'0000'0100u);
    putBiosWord(0b0010'0000u, 0b1110'0010'1000'1111'1110'0000'0000'0000u);
    putBiosWord(0b0010'0100u, 0b1110'0101'0001'0000'1111'0000'0000'0100u);
    putBiosWord(0b0010'1000u, 0b1110'1000'1011'1101'0101'0000'0000'1111u);
    putBiosWord(0b0010'1100u, 0b1110'0010'0101'1110'1111'0000'0000'0100u);
}

/// Recomputes `irqPending` from `IE` (`0b0010'0000'0000u`) and `IF` (`0b0010'0000'0010u`).
void Bus::updateIrqPending() {
    uint16_t ie  = static_cast<uint16_t>(io[0b0010'0000'0000u] | (io[0b0010'0000'0001u] << 8));
    uint16_t if_ = static_cast<uint16_t>(io[0b0010'0000'0010u] | (io[0b0010'0000'0011u] << 8));
    irqPending = (ie & if_) != 0;
}
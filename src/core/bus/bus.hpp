#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

/**
 * @class Bus
 * @brief 32-bit little-endian memory bus and address decoder for the ARM7TDMI core.
 *
 * Decodes 32-bit addresses using the upper 8 bits (bits 31..24) as the region
 * selector and the lower 24 bits (bits 23..0) as the region offset (with
 * power-of-two address mirroring):
 *
 * - `0b0000'0000` : System BIOS / Exception Vector ROM (16 KB)
 * - `0b0000'0010` : EWRAM - External Work RAM (256 KB, mirrored)
 * - `0b0000'0011` : IWRAM - Internal Work RAM (32 KB, mirrored)
 * - `0b0000'0100` : Memory-Mapped I/O Registers (1 KB)
 * - `0b0000'0101` : Palette Memory (1 KB, mirrored)
 * - `0b0000'0110` : Video RAM (96 KB, mirrored every 128 KB)
 * - `0b0000'0111` : Object Attribute Memory (1 KB, mirrored)
 * - `0b0000'1000` .. `0b0000'1101` : External ROM (up to 32 MB across mirrored wait-state banks)
 * - `0b0000'1110` : External Non-Volatile SRAM (32 KB, mirrored)
 */
class Bus {
public:
    Bus();

    /// Loads a binary image from disk into External ROM storage.
    bool loadROM(const std::string& path);

    /// Copies a byte vector into External ROM storage.
    void loadROMBytes(const std::vector<uint8_t>& data);

    /// Set when any DMA I/O register is written so immediate transfers can be evaluated.
    bool dmaDirty = false;

    /// 16-bit reload latches for the 4 hardware timer channels (separate from live counters).
    std::array<uint16_t, 4> timerReload{};

    /// Writes the live 16-bit counter value for timer channel `ch` (0..3) into the I/O block.
    void setTimerCounter(int ch, uint16_t val);

    // 8-bit memory access
    uint8_t read8(uint32_t addr) const;
    void write8(uint32_t addr, uint8_t value);

    // 16-bit halfword memory access (bit 0 forced to 0 for alignment)
    uint16_t read16(uint32_t addr) const;
    void write16(uint32_t addr, uint16_t value);

    // 32-bit word memory access (bits 1..0 forced to 0 for alignment)
    uint32_t read32(uint32_t addr) const;
    void write32(uint32_t addr, uint32_t value);

    /// Writes raw machine-code bytes sequentially into the bus starting at `startAddr`.
    void loadProgram(uint32_t startAddr, const std::vector<uint8_t>& program);

    /// Sets the corresponding bit(s) in the Interrupt Request Flags register (`IF`).
    void requestInterrupt(uint16_t mask);

    /// Updates the 10-bit active-low Input State register (`0` = active, `1` = idle).
    void setKeyInput(uint16_t state);

    /// Installs a minimal 6-instruction ARM IRQ trampoline at the BIOS IRQ vector.
    void loadMiniBios();

    /// Cached flag indicating whether `(IE & IF) != 0` for fast per-cycle interrupt checks.
    bool irqPending = false;

    /// Recomputes `irqPending` from the current `IE` and `IF` I/O register values.
    void updateIrqPending();

    /// Direct read-only pointers to mapped display memory buffers.
    const uint8_t* vramData() const { return vram.data(); }
    const uint8_t* paletteData() const { return palette.data(); }
    const uint8_t* oamData() const { return oam.data(); }

private:
    std::array<uint8_t, 32 * 1024> sram{};    ///< Region `0b0000'1110`: 32 KB External SRAM
    std::array<uint8_t, 16 * 1024> bios{};    ///< Region `0b0000'0000`: 16 KB System BIOS
    std::array<uint8_t, 256 * 1024> ewram{};  ///< Region `0b0000'0010`: 256 KB EWRAM
    std::array<uint8_t, 32 * 1024> iwram{};   ///< Region `0b0000'0011`: 32 KB IWRAM
    std::array<uint8_t, 1 * 1024> io{};       ///< Region `0b0000'0100`: 1 KB I/O Registers
    std::array<uint8_t, 1 * 1024> palette{};  ///< Region `0b0000'0101`: 1 KB Palette Memory
    std::array<uint8_t, 96 * 1024> vram{};    ///< Region `0b0000'0110`: 96 KB Video RAM
    std::array<uint8_t, 1 * 1024> oam{};      ///< Region `0b0000'0111`: 1 KB Object Attribute Memory
    std::vector<uint8_t> rom;                 ///< Regions `0b0000'1000`..`0b0000'1101`: External ROM (up to 32 MB)
};
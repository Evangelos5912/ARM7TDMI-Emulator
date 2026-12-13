/**
 * @file main.cpp
 * @brief Interactive command-line machine-code runner for the ARM7TDMI CPU emulator.
 *
 * Accepts raw 32-bit ARM or 16-bit Thumb instructions from standard input (`std::cin`),
 * loads them sequentially into writable EWRAM starting at
 * `0b0000'0010'0000'0000'0000'0000'0000'0000u` (region `0b0000'0010`, offset 0),
 * and provides commands to step, run, inspect registers/CPSR flags, and dump memory.
 */

#include <bitset>
#include <cctype>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include "core/bus/bus.hpp"
#include "core/cpu/cpu.hpp"

/// Writable EWRAM base address (region `0b0000'0010`, offset 0) where user programs are loaded.
static constexpr uint32_t PROGRAM_BASE = 0b0000'0010'0000'0000'0000'0000'0000'0000u;

/// Initial System-mode Stack Pointer (`R13`) near the top of 32 KB IWRAM (region `0b0000'0011`).
static constexpr uint32_t STACK_BASE   = 0b0000'0011'0000'0000'0111'1111'0000'0000u;

/**
 * @brief Parses a 32-bit unsigned integer from binary (`0b...` or raw 0/1 digits) or hex (`0x...`).
 *
 * Allows visual digit separators (`'` and `_`) inside binary and hex tokens
 * (for example `0b1110'0011'1010'0000'0000'0000'0000'0101`).
 */
static bool parseNumber(const std::string& token, uint32_t& out) {
    if (token.empty()) return false;

    std::string clean;
    clean.reserve(token.size());
    for (char ch : token) {
        if (ch != '\'' && ch != '_') {
            clean.push_back(ch);
        }
    }
    if (clean.empty()) return false;

    // Explicit hex prefix (`0x` or `0X`)
    if (clean.size() > 2 && clean[0] == '0' && (clean[1] == 'x' || clean[1] == 'X')) {
        uint64_t val = 0;
        for (size_t i = 2; i < clean.size(); ++i) {
            char c = clean[i];
            uint32_t digit = 0;
            if (c >= '0' && c <= '9')      digit = static_cast<uint32_t>(c - '0');
            else if (c >= 'a' && c <= 'f') digit = static_cast<uint32_t>(c - 'a' + 10);
            else if (c >= 'A' && c <= 'F') digit = static_cast<uint32_t>(c - 'A' + 10);
            else return false;
            val = (val << 4) | digit;
        }
        out = static_cast<uint32_t>(val);
        return true;
    }

    // Explicit binary prefix (`0b` or `0B`) or raw binary string of 0s and 1s
    size_t start = 0;
    bool explicitBin = (clean.size() > 2 && clean[0] == '0' && (clean[1] == 'b' || clean[1] == 'B'));
    if (explicitBin) {
        start = 2;
    }

    bool allBin = (start < clean.size());
    for (size_t i = start; i < clean.size(); ++i) {
        if (clean[i] != '0' && clean[i] != '1') {
            allBin = false;
            break;
        }
    }

    if (allBin) {
        uint32_t val = 0;
        for (size_t i = start; i < clean.size(); ++i) {
            val = (val << 1) | static_cast<uint32_t>(clean[i] - '0');
        }
        out = val;
        return true;
    }

    return false;
}

/// Returns a human-readable name for the active 5-bit ARMv4T processor mode in CPSR bits 4..0.
static const char* modeName(uint32_t mode) {
    switch (mode) {
        case Cpu::MODE_USR: return "USR";
        case Cpu::MODE_FIQ: return "FIQ";
        case Cpu::MODE_IRQ: return "IRQ";
        case Cpu::MODE_SVC: return "SVC";
        case Cpu::MODE_ABT: return "ABT";
        case Cpu::MODE_UND: return "UND";
        case Cpu::MODE_SYS: return "SYS";
        default:            return "UNK";
    }
}

/// Prints all 16 registers (`R0`..`R15`), decoded CPSR condition/control flags, and halt state.
static void printRegisters(const Cpu& cpu) {
    std::cout << "\n--- ARM7TDMI State ---\n";
    for (int i = 0; i < 16; ++i) {
        std::cout << "R" << std::setw(2) << std::setfill(' ') << i << " = "
                  << std::setw(10) << cpu.r[i]
                  << " (0b" << std::bitset<32>(cpu.r[i]) << ")";
        if (i == 13) std::cout << " [SP]";
        if (i == 14) std::cout << " [LR]";
        if (i == 15) std::cout << " [PC]";
        std::cout << "\n";
    }

    std::cout << "CPSR = 0b" << std::bitset<32>(cpu.cpsr) << " | "
              << "N=" << cpu.getFlag(Cpu::FLAG_N) << " "
              << "Z=" << cpu.getFlag(Cpu::FLAG_Z) << " "
              << "C=" << cpu.getFlag(Cpu::FLAG_C) << " "
              << "V=" << cpu.getFlag(Cpu::FLAG_V) << " | "
              << "I=" << cpu.getFlag(Cpu::FLAG_I) << " "
              << "F=" << cpu.getFlag(Cpu::FLAG_F) << " "
              << "T=" << cpu.getFlag(Cpu::FLAG_T) << " | "
              << "MODE=" << modeName(cpu.getMode())
              << (cpu.halted ? " [HALTED]" : "") << "\n\n";
}

/// Resets the CPU to System mode, sets SP and PC, and optionally enters Thumb state.
static void initCpu(Cpu& cpu, bool thumbMode) {
    cpu.reset();
    cpu.switchMode(Cpu::MODE_SYS);
    cpu.r[13] = STACK_BASE;
    cpu.setFlag(Cpu::FLAG_I, false);
    cpu.setFlag(Cpu::FLAG_T, thumbMode);
    cpu.r[15] = PROGRAM_BASE;
    cpu.flushPipeline();
}

static void printHelp() {
    std::cout
        << "\nCommands:\n"
        << "  <machine_code>     Write a 32-bit ARM (or 16-bit Thumb) instruction at the load cursor\n"
        << "                     Accepts binary (0b1110'0011'...) or hex (0xE3A00005)\n"
        << "  step | s           Execute 1 instruction and print registers\n"
        << "  run [max_steps]    Execute until halted or PC leaves loaded code (default: 1000)\n"
        << "  regs | r           Print R0..R15 and CPSR flags\n"
        << "  mem <addr> [n]     Read `n` 32-bit words starting at `<addr>` (binary or hex)\n"
        << "  arm | thumb        Switch input/execution mode between 32-bit ARM and 16-bit Thumb\n"
        << "  reset              Reset CPU and clear the load cursor back to EWRAM base\n"
        << "  help               Show this help and an example program\n"
        << "  quit | q           Exit\n\n"
        << "Example ARM program (computes R2 = 5 + 7, then halts via SWI 2):\n"
        << "  0b1110'0011'1010'0000'0000'0000'0000'0101   (MOV R0, #5)\n"
        << "  0b1110'0011'1010'0000'0001'0000'0000'0111   (MOV R1, #7)\n"
        << "  0b1110'0000'1000'0000'0010'0000'0000'0001   (ADD R2, R0, R1)\n"
        << "  0b1110'1111'0000'0010'0000'0000'0000'0000   (SWI #2: Halt)\n"
        << "  run\n\n";
}

int main() {
    Bus bus;
    Cpu cpu(bus);

    bool thumbMode      = false;
    uint32_t loadCursor = PROGRAM_BASE;
    bool programDirty   = false;

    initCpu(cpu, thumbMode);

    std::cout << "ARM7TDMI Machine-Code Emulator (Type 'help' for commands)\n";
    std::cout << "Program load address: 0b" << std::bitset<32>(PROGRAM_BASE) << " (EWRAM)\n";

    std::string line;
    while (true) {
        std::cout << (thumbMode ? "[THUMB] > " : "[ARM]   > ") << std::flush;
        if (!std::getline(std::cin, line)) {
            break;
        }

        std::istringstream iss(line);
        std::string cmd;
        if (!(iss >> cmd)) {
            continue;
        }

        if (cmd == "quit" || cmd == "q" || cmd == "exit") {
            break;
        } else if (cmd == "help" || cmd == "h") {
            printHelp();
        } else if (cmd == "regs" || cmd == "r") {
            printRegisters(cpu);
        } else if (cmd == "arm") {
            thumbMode = false;
            loadCursor = PROGRAM_BASE;
            programDirty = false;
            initCpu(cpu, false);
            std::cout << "Switched to 32-bit ARM mode and reset CPU.\n";
        } else if (cmd == "thumb") {
            thumbMode = true;
            loadCursor = PROGRAM_BASE;
            programDirty = false;
            initCpu(cpu, true);
            std::cout << "Switched to 16-bit Thumb mode and reset CPU.\n";
        } else if (cmd == "reset") {
            loadCursor = PROGRAM_BASE;
            programDirty = false;
            initCpu(cpu, thumbMode);
            std::cout << "CPU reset. Load cursor restored to EWRAM base.\n";
        } else if (cmd == "step" || cmd == "s") {
            if (programDirty) {
                initCpu(cpu, thumbMode);
                programDirty = false;
            }
            cpu.step();
            printRegisters(cpu);
        } else if (cmd == "run") {
            uint32_t maxSteps = 1000;
            iss >> maxSteps;

            if (programDirty) {
                initCpu(cpu, thumbMode);
                programDirty = false;
            }

            uint32_t executed = 0;
            uint32_t pipelineOffset = thumbMode ? 4u : 8u;
            while (executed < maxSteps && !cpu.halted) {
                uint32_t currentPC = cpu.r[15] - pipelineOffset;
                if (currentPC < PROGRAM_BASE || currentPC >= loadCursor) {
                    break;
                }
                cpu.step();
                ++executed;
            }
            std::cout << "Executed " << executed << " instruction(s).\n";
            printRegisters(cpu);
        } else if (cmd == "mem") {
            std::string addrTok;
            uint32_t addr  = 0;
            uint32_t count = 4;
            if (!(iss >> addrTok) || !parseNumber(addrTok, addr)) {
                std::cout << "Usage: mem <addr> [count]\n";
                continue;
            }
            iss >> count;
            for (uint32_t i = 0; i < count; ++i) {
                uint32_t cur = addr + i * 4u;
                uint32_t val = bus.read32(cur);
                std::cout << "[0b" << std::bitset<32>(cur) << "] = "
                          << val << " (0b" << std::bitset<32>(val) << ")\n";
            }
        } else {
            // Treat unrecognized token as raw machine code and write it to EWRAM.
            uint32_t word = 0;
            if (!parseNumber(cmd, word)) {
                std::cout << "Unknown command or invalid binary/hex instruction. Type 'help'.\n";
                continue;
            }

            if (thumbMode) {
                bus.write16(loadCursor, static_cast<uint16_t>(word & 0b1111'1111'1111'1111u));
                std::cout << "Loaded 16-bit Thumb opcode at 0b" << std::bitset<32>(loadCursor) << "\n";
                loadCursor += 2u;
            } else {
                bus.write32(loadCursor, word);
                std::cout << "Loaded 32-bit ARM opcode at 0b" << std::bitset<32>(loadCursor) << "\n";
                loadCursor += 4u;
            }
            programDirty = true;
        }
    }

    return 0;
}
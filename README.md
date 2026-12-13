# ARM7TDMI (ARMv4T) CPU Emulator

A standalone, from-scratch C++17 emulator for the **ARM7TDMI (ARMv4T)** 32-bit RISC processor, paired with a 32-bit memory bus, High-Level Emulation (HLE) software interrupts, and an interactive command-line interface for writing, stepping, and debugging raw ARM and Thumb machine code.

---

## Features

- **Dual Instruction Sets:** Executes both 32-bit **ARM** instructions and 16-bit **Thumb** instructions (Formats 1–19), with dynamic state switching via `BX`.
- **3-Stage Instruction Pipeline:** Emulates ARM7TDMI fetch/decode/execute prefetching, including authentic `PC` offsets (`+8` bytes in ARM state, `+4` bytes in Thumb state) and pipeline flushes on branches or exceptions.
- **Hardware Mode Banking:** Full support for all 7 ARMv4T operating modes (`USR`, `FIQ`, `IRQ`, `SVC`, `ABT`, `UND`, `SYS`) with banked `R13` (SP), `R14` (LR), `SPSR`, and FIQ-banked `R8–R12`.
- **Complete Barrel Shifter:** Implements `LSL`, `LSR`, `ASR`, `ROR`, and `RRX` with accurate carry-out propagation.
- **32-Bit Memory Bus:** Region-decoded little-endian address space with power-of-two mirroring, alignment enforcement, and interrupt/DMA/timer register hooks.
- **HLE Software Interrupts (`SWI`):** Built-in C++ implementations for CPU halt/idle, signed division, integer square root, and block memory transfers.
- **Interactive Machine-Code CLI:** Enter raw binary (with optional `0b`, `'`, or `_` separators) or hexadecimal opcodes directly from `stdin`, single-step or batch-run programs, and inspect registers, CPSR flags, and memory live.

---

## Project Structure

```text
.
├── Makefile
└── src/
    ├── main.cpp                # Interactive machine-code CLI and debugger
    └── core/
        ├── cpu/
        │   ├── cpu.hpp         # ARM7TDMI core declarations, modes, CPSR masks
        │   └── cpu.cpp         # ARM/Thumb decoders, ALU, barrel shifter, pipeline
        ├── bus/
        │   ├── bus.hpp         # 32-bit memory bus and region map
        │   └── bus.cpp         # Address decoder, mirroring, alignment, IRQ trampoline
        └── bios/
            ├── bios.hpp        # HLE SWI dispatcher declarations
            └── bios.cpp        # SWI math, halt, and block memory routines

```

---

## Architecture Overview

### 1. CPU Core (`src/core/cpu/`)

#### Registers and Operating Modes

The ARM7TDMI exposes 16 active 32-bit registers (`R0`–`R15`) plus the Current Program Status Register (`CPSR`):

* `R0`–`R12`: General-purpose registers (`R8`–`R12` are banked when switching into/out of `FIQ` mode).
* `R13` (`SP`): Stack Pointer (banked per privileged mode).
* `R14` (`LR`): Link Register (stores return addresses on `BL` and exceptions; banked per privileged mode).
* `R15` (`PC`): Program Counter.

`CPSR` bits `4..0` encode the active operating mode:

| Mode | Binary (`CPSR[4:0]`) | Privilege | Banked Registers |
| --- | --- | --- | --- |
| `USR` | `0b10000` | Unprivileged | Shares Bank 0 with `SYS` |
| `FIQ` | `0b10001` | Privileged | `R8–R12`, `R13`, `R14`, `SPSR` |
| `IRQ` | `0b10010` | Privileged | `R13`, `R14`, `SPSR` |
| `SVC` | `0b10011` | Privileged | `R13`, `R14`, `SPSR` |
| `ABT` | `0b10111` | Privileged | `R13`, `R14`, `SPSR` |
| `UND` | `0b11011` | Privileged | `R13`, `R14`, `SPSR` |
| `SYS` | `0b11111` | Privileged | Shares Bank 0 with `USR` |

#### CPSR Bit Layout

* **Bit 31 (`N`)**: Negative / Less-than flag
* **Bit 30 (`Z`)**: Zero flag
* **Bit 29 (`C`)**: Carry / Borrow / Extend flag
* **Bit 28 (`V`)**: Signed arithmetic Overflow flag
* **Bit 7 (`I`)**: IRQ disable (`1` = masked, `0` = enabled)
* **Bit 6 (`F`)**: FIQ disable (`1` = masked, `0` = enabled)
* **Bit 5 (`T`)**: Execution state (`0` = 32-bit ARM, `1` = 16-bit Thumb)
* **Bits 4..0**: Operating mode

#### Instruction Pipeline

`Cpu::flushPipeline()` enforces instruction alignment (`~0b11u` in ARM, `~0b01u` in Thumb) and prefetches two instructions into `pipeline[0]` and `pipeline[1]`. During `Cpu::step()`:

1. `pipeline[0]` is decoded and executed.
2. `pipeline[1]` shifts into `pipeline[0]`.
3. The next instruction is fetched from `r[15]` into `pipeline[1]`.
4. If the instruction did not flush the pipeline (e.g., via a branch or writing to `R15`), `r[15]` advances by `4` (ARM) or `2` (Thumb).

#### Implemented Instruction Sets

- **32-bit ARM:**
  - Conditional execution (`EQ`, `NE`, `CS/HS`, `CC/LO`, `MI`, `PL`, `VS`, `VC`, `HI`, `LS`, `GE`, `LT`, `GT`, `LE`, `AL`)
  - Data Processing (`AND`, `EOR`, `SUB`, `RSB`, `ADD`, `ADC`, `SBC`, `RSC`, `TST`, `TEQ`, `CMP`, `CMN`, `ORR`, `MOV`, `BIC`, `MVN`)
  - Multiply & Multiply Long (`MUL`, `MLA`, `UMULL`, `UMLAL`, `SMULL`, `SMLAL`)
  - Single Data Transfer (`LDR`, `STR`, `LDRB`, `STRB`, including unaligned 32-bit load rotation)
  - Halfword & Signed Data Transfer (`LDRH`, `STRH`, `LDRSB`, `LDRSH`)
  - Block Data Transfer (`LDM`, `STM`, with optional PSR restore on `R15` load)
  - Single Data Swap (`SWP`, `SWPB`)
  - Branch, Branch with Link, and Branch & Exchange (`B`, `BL`, `BX`)
  - PSR Transfer (`MRS`, `MSR` register and immediate)
  - Software Interrupt (`SWI`)
- **16-bit Thumb:**
  - All 19 ARMv4T Thumb formats: shifted register moves, add/sub, immediate ALU, register ALU, hi-register operations/`BX`, PC-relative loads, register-offset and immediate-offset loads/stores, SP-relative loads/stores, `PUSH`/`POP`, `LDMIA`/`STMIA`, conditional/unconditional/long branches, and `SWI`.

---

### 2. Memory Bus (`src/core/bus/`)

The bus decodes 32-bit little-endian addresses using the upper 8 bits (`addr >> 24`) as the region selector:

| Region (`addr[31:24]`) | Size | Description |
| --- | --- | --- |
| `0b0000'0000` | 16 KB | System BIOS & Exception Vector ROM (includes ARM IRQ trampoline at offset `0b0001'1000`) |
| `0b0000'0010` | 256 KB | External Work RAM (`EWRAM`, mirrored) — default load target for user programs |
| `0b0000'0011` | 32 KB | Internal Work RAM (`IWRAM`, mirrored) — default stack region |
| `0b0000'0100` | 1 KB | Memory-Mapped I/O Registers (interrupt `IE`/`IF`/`IME`, timers, DMA, input) |
| `0b0000'0101` | 1 KB | Palette Memory (mirrored) |
| `0b0000'0110` | 96 KB | Video RAM (mirrored every 128 KB) |
| `0b0000'0111` | 1 KB | Object Attribute Memory (mirrored) |
| `0b0000'1000`–`0b0000'1101` | Up to 32 MB | External ROM banks |
| `0b0000'1110` | 32 KB | External SRAM (mirrored) |

Halfword (`read16`/`write16`) and word (`read32`/`write32`) accesses automatically mask off unaligned low address bits (`~0b01u` and `~0b11u`).

---

### 3. HLE Software Interrupts (`src/core/bios/`)

Executing `SWI #n` invokes `Bios::handleSWI()`:

| SWI Number | Name | Behavior |
| --- | --- | --- |
| `0b0000'0010` (2) | `Halt` | Enables global interrupts (`IME` bit 0) and halts the CPU |
| `0b0000'0100` (4) | `IntrWait` | Enables global interrupts and halts the CPU |
| `0b0000'0101` (5) | `SyncIntrWait` | Enables global interrupts and halts the CPU |
| `0b0000'0110` (6) | `Div` | Signed division: `R0 = R0 / R1`, `R1 = R0 % R1`, `R3 = |
| `0b0000'0111` (7) | `DivArm` | Same as `Div`, with swapped inputs (`R1 / R0`) |
| `0b0000'1000` (8) | `Sqrt` | Unsigned integer square root: `R0 = floor(sqrt(R0))` |
| `0b0000'1011` (11) | `CpuSet` | 16-bit or 32-bit block copy/fill (`R0` = src, `R1` = dst, `R2` = control) |
| `0b0000'1100` (12) | `CpuFastSet` | Word-aligned 32-bit block copy/fill in multiples of 8 words |

---

## Prerequisites

To build and run the emulator, you need:

* A **C++17-compatible compiler** (`g++` 7+ or `clang++` 5+)
* **GNU Make**
* A Linux, macOS, or Windows (MSYS2/WSL) terminal environment

No external libraries or dependencies are required.

---

## Building & Running

```bash
# Build the emulator
make

# Launch the interactive CLI
./build/arm7tdmi

```

To clean build artifacts:

```bash
make clean

```

---

## Interactive CLI Usage

When launched, the emulator initializes the CPU in **System (`SYS`)** mode with:

* **Program Load Base (`PC`)**: `0b0000'0010'0000'0000'0000'0000'0000'0000` (start of 256 KB EWRAM)
* **Stack Pointer (`SP` / `R13`)**: `0b0000'0011'0000'0000'0111'1111'0000'0000` (near top of 32 KB IWRAM)

### Commands

| Command | Description |
| --- | --- |
| `<machine_code>` | Writes a 32-bit ARM (or 16-bit Thumb) instruction at the current load cursor. Accepts binary (`0b1110'0011'...` or raw `0`/`1` bits) or hex (`0xE3A00005`). |
| `step` / `s` | Executes 1 instruction and prints all registers and CPSR flags. |
| `run [max_steps]` | Runs until the CPU halts (`SWI #2`) or `PC` exits the loaded program (default limit: `1000` steps). |
| `regs` / `r` | Displays `R0`–`R15` (decimal and 32-bit binary) and decoded CPSR flags. |
| `mem <addr> [n]` | Reads `n` 32-bit words (default `4`) starting at `<addr>` (binary or hex). |
| `arm` / `thumb` | Switches input and execution mode between 32-bit ARM and 16-bit Thumb, resetting the CPU. |
| `reset` | Resets the CPU and moves the program load cursor back to EWRAM base. |
| `help` / `h` | Prints the command reference and a sample program. |
| `quit` / `q` | Exits the emulator. |

### Example Session

This 4-instruction ARM program loads `5` into `R0`, loads `7` into `R1`, computes `R2 = R0 + R1`, and halts via `SWI #2`:

```text
[ARM]   > 0b1110'0011'1010'0000'0000'0000'0000'0101
Loaded 32-bit ARM opcode at 0b00000010000000000000000000000000
[ARM]   > 0b1110'0011'1010'0000'0001'0000'0000'0111
Loaded 32-bit ARM opcode at 0b00000010000000000000000000000100
[ARM]   > 0b1110'0000'1000'0000'0010'0000'0000'0001
Loaded 32-bit ARM opcode at 0b00000010000000000000000000001000
[ARM]   > 0b1110'1111'0000'0010'0000'0000'0000'0000
Loaded 32-bit ARM opcode at 0b00000010000000000000000000001100
[ARM]   > run
Executed 4 instruction(s).

--- ARM7TDMI State ---
R 0 =          5 (0b00000000000000000000000000000101)
R 1 =          7 (0b00000000000000000000000000000111)
R 2 =         12 (0b00000000000000000000000000001100)
...
CPSR = 0b00000000000000000000000000011111 | N=0 Z=0 C=0 V=0 | I=0 F=0 T=0 | MODE=SYS [HALTED]

```


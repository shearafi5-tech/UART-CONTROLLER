# UART RTL — Verilog Implementation

A production-quality, fully-parameterized **Universal Asynchronous Receiver/Transmitter (UART)** core written in synthesizable Verilog RTL. The design targets FPGA deployment and includes a comprehensive self-checking testbench with nine distinct test cases covering the full operating envelope.

---

## License

```
MIT License

Copyright (c) 2026

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

---

## Table of Contents

- [Features](#features)
- [Architecture Overview](#architecture-overview)
- [Module Reference](#module-reference)
  - [baud\_gen](#baud_gen)
  - [uart\_fifo](#uart_fifo)
  - [uart\_tx](#uart_tx)
  - [uart\_rx](#uart_rx)
  - [uart\_top](#uart_top)
- [Signal / Port Reference](#signal--port-reference)
- [Parameters & Configuration](#parameters--configuration)
- [Parity Mode Encoding](#parity-mode-encoding)
- [Timing & Clocking](#timing--clocking)
- [Error Handling](#error-handling)
- [Testbench](#testbench)
- [Simulation — ModelSim / Questa](#simulation--modelsim--questa)
- [Simulation — Icarus Verilog (open-source)](#simulation--icarus-verilog-open-source)
- [FPGA Implementation Guide](#fpga-implementation-guide)
  - [Xilinx Vivado (Artix-7 / Zynq / UltraScale)](#xilinx-vivado-artix-7--zynq--ultrascale)
  - [Intel Quartus Prime (Cyclone / Arria / Stratix)](#intel-quartus-prime-cyclone--arria--stratix)
  - [Typical Resource Utilization](#typical-resource-utilization)
- [Connecting to a PC via USB-to-UART Adapter](#connecting-to-a-pc-via-usb-to-uart-adapter)
- [Design Notes & Implementation Decisions](#design-notes--implementation-decisions)
- [Known Limitations & Future Work](#known-limitations--future-work)

---

## Features

- **Full-duplex operation** — independent TX and RX datapaths share a single baud-rate generator; both directions transmit simultaneously without interference.
- **Configurable baud rate** — any baud rate is achievable at elaboration time via the `BAUD_RATE` parameter; the divisor is computed at compile time using `$clog2` arithmetic. A simulation-time sanity check aborts with a `$finish` if the divisor underflows below 1.
- **16× oversampling** — the receiver samples each incoming bit at the center of the bit cell (tick 7 of 16), maximizing tolerance to clock-frequency mismatch and baud-rate offset between the two ends of the link.
- **Configurable parity** — even parity, odd parity, or no parity selectable at runtime through a 2-bit port; no re-synthesis required to switch modes.
- **Separate TX and RX FIFOs** — both sides use a generic synchronous FIFO parameterized by depth. The default depth is 16 bytes; this is independently adjustable.
- **Backpressure signaling** — `tx_fifo_full` and `rx_fifo_full` flags let the host controller stall writes/reads rather than losing data.
- **RX overrun detection** — a sticky latch (`rx_overrun`) captures the event when a received byte arrives while the RX FIFO is already full; cleared by asserting `err_clear`.
- **Framing error detection** — the stop bit is sampled at the center of its bit cell; a logic-0 during the stop window sets `rx_frame_error` for that frame.
- **Parity error detection** — the computed parity of the received data byte is compared against the received parity bit; a mismatch sets `rx_parity_error`.
- **Two-stage RX synchronizer** — the `rxd` input is double-registered before it enters any combinational logic, eliminating metastability for signals crossing from the external UART domain into the FPGA clock domain.
- **Synthesizable RTL** — no `initial` blocks in the RTL (only in simulation sanity checks), no `$display` outside simulation guards, no latches; all state is in synchronous `always @(posedge clk or negedge rst_n)` blocks.
- **Active-low asynchronous reset** — `rst_n` is wired to every flip-flop, compatible with most FPGA board reset networks.
- **Self-checking testbench** — nine test cases, pass/fail counters, VCD waveform dump, and a 50 ms simulation-time watchdog.

---

## Architecture Overview

```
                          uart_top
  ┌─────────────────────────────────────────────────────────┐
  │                                                         │
  │   tx_data / tx_wr_en ──► [ TX FIFO ] ──► [ uart_tx ] ──►── uart_txd
  │                               │               │         │
  │                          tx_fifo_full     tx_busy       │
  │                                                         │
  │                       ┌──[ baud_gen ]──┐               │
  │                       │   tick16 (16×) │               │
  │                       └───────┬────────┘               │
  │                               │                         │
  │   uart_rxd ──► [2-FF sync] ──► [ uart_rx ] ──► [RX FIFO] ──► rx_data / rx_rd_en
  │                                    │                │   │
  │                           parity_error          rx_fifo_full│
  │                           frame_error           rx_fifo_empty│
  │                                                  rx_overrun  │
  └─────────────────────────────────────────────────────────┘
```

The five modules that make up the design:

| Module | Role |
|---|---|
| `baud_gen` | Divides the system clock to produce a `tick` pulse at 16× the baud rate |
| `uart_fifo` | Generic synchronous FIFO used for both TX and RX buffering |
| `uart_tx` | 5-state FSM that serializes bytes onto `txd` |
| `uart_rx` | 5-state FSM that deserializes bits from `rxd`, with mid-bit sampling |
| `uart_top` | Structural wrapper that connects all sub-modules and manages the TX load sequencer |

---

## Module Reference

### baud_gen

Generates a single-cycle `tick` pulse at exactly `CLK_FREQ / (BAUD_RATE × OVERSAMPLE)` intervals.

```verilog
module baud_gen #(
    parameter CLK_FREQ   = 50_000_000,   // system clock frequency in Hz
    parameter BAUD_RATE  = 115200,       // desired baud rate
    parameter OVERSAMPLE = 16            // oversampling ratio
)(
    input  wire clk,
    input  wire rst_n,
    output reg  tick                     // single-cycle pulse at 16× baud
);
```

The counter width is computed as `$clog2(DIVISOR)` so the register is exactly wide enough regardless of the chosen baud rate — no hardcoded counter widths. An `initial` simulation guard aborts with a message if `DIVISOR < 1`, catching misconfigured parameters before they cause silent failures.

**Example divisors for common configurations:**

| CLK_FREQ | BAUD_RATE | DIVISOR | Error |
|---|---|---|---|
| 50 MHz | 115200 | 27 | +0.8% |
| 50 MHz | 9600 | 326 | +0.2% |
| 100 MHz | 115200 | 54 | +0.8% |
| 125 MHz | 115200 | 67 | –0.02% |

---

### uart_fifo

A synchronous, single-clock FIFO with show-ahead (fall-through) read semantics: `rd_data` presents the head-of-queue value continuously — the consumer reads it combinationally and then pulses `rd_en` to advance the pointer.

```verilog
module uart_fifo #(
    parameter WIDTH = 8,    // data width in bits
    parameter DEPTH = 16    // number of entries (must be a power of 2)
)(
    input  wire                       clk, rst_n,
    input  wire                       wr_en,
    input  wire [WIDTH-1:0]           wr_data,
    input  wire                       rd_en,
    output wire [WIDTH-1:0]           rd_data,
    output wire                       full,
    output wire                       empty,
    output wire [$clog2(DEPTH+1)-1:0] count    // number of valid entries
);
```

Overflow protection is built in: `wr_ok = wr_en && !full`. Writing into a full FIFO is silently ignored at the hardware level — the `full` flag is the signal for the producer to wait. This matches the behavior tested in TC7 and TC8 of the testbench.

---

### uart_tx

A 5-state Moore FSM (`IDLE → START → DATA → PARITY → STOP`) that serializes a byte onto `txd` LSB-first, following the RS-232/TTL-UART standard frame format.

```
  Idle  Start  D0  D1  D2  D3  D4  D5  D6  D7  [Parity]  Stop  Idle
   1     0    ...data bits LSB first...  [even/odd]   1     1
```

```verilog
module uart_tx #(
    parameter OVERSAMPLE = 16
)(
    input  wire       clk, rst_n,
    input  wire       tick16,          // 16× baud tick from baud_gen
    input  wire [1:0] parity_mode,     // 00=none, 01=even, 10=odd
    input  wire       load,            // pulse to load data_in and begin TX
    input  wire [7:0] data_in,
    output reg        busy,            // high while a frame is in progress
    output reg        txd              // serial output, idle-high
);
```

Key implementation points:
- The parity bit is computed combinationally at load time: `(^data_in) ^ (parity_mode == 2'b10)`. The XOR reduction of all data bits gives even parity; toggling with `parity_mode[1]` inverts it for odd parity.
- Each bit state (START, DATA, PARITY, STOP) counts `OVERSAMPLE` (16) ticks before transitioning, giving each bit exactly one full bit period at the configured baud rate.
- `txd` idles at logic-1 (mark state) in `IDLE` and `STOP`, matching the UART idle convention.
- `busy` stays asserted from `load` until the stop bit finishes, preventing back-to-back `load` pulses from corrupting a frame in flight.

---

### uart_rx

A 5-state FSM that deserializes an incoming frame from `rxd`. It samples each bit at the midpoint of the bit cell to maximize noise margin.

```verilog
module uart_rx #(
    parameter OVERSAMPLE = 16
)(
    input  wire       clk, rst_n,
    input  wire       tick16,
    input  wire [1:0] parity_mode,
    input  wire       rxd,
    output reg  [7:0] data_out,
    output reg        data_valid,      // single-cycle pulse when a frame completes
    output reg        parity_error,    // set with data_valid if parity mismatch
    output reg        frame_error      // set with data_valid if stop bit is 0
);
```

Key implementation points:

**Two-stage synchronizer:** Before `rxd` reaches any FSM logic it passes through two flip-flops (`rxd_meta → rxd_sync`). This is mandatory for any asynchronous input crossing into a clocked domain — it breaks the direct metastability path and gives the first flip-flop a full clock period to resolve.

**Start bit validation:** When the FSM detects a falling edge on `rxd_sync` it enters `START` and counts to the midpoint (`MID = OVERSAMPLE/2 - 1 = 7`). If `rxd_sync` is still low at tick 7, the start bit is genuine; if it has gone high, it was a glitch and the FSM returns to `IDLE` without latching anything. This is a fundamental false-start rejection mechanism.

**Mid-bit sampling:** In `DATA` state, bits are shifted into `shifter` at `tick_cnt == MID` — the center of each bit cell — where jitter-induced errors are minimized. The full bit period still elapses before the state machine advances to the next bit.

**Parity check:** In `STOP` state (at mid-bit), the XOR of all received data bits is compared against the received parity bit adjusted for the mode. A mismatch raises `parity_error` simultaneously with `data_valid`.

**Frame check:** The stop bit is expected to be logic-1. If it is logic-0 at the mid-stop sample, `frame_error` is raised alongside `data_valid`. The data byte is still delivered — the consumer can choose to discard framing-error frames or log them.

---

### uart_top

The structural top-level that instantiates and wires all sub-modules, adds the TX load sequencer, and implements the RX overrun latch.

```verilog
module uart_top #(
    parameter CLK_FREQ   = 50_000_000,
    parameter BAUD_RATE  = 115200,
    parameter FIFO_DEPTH = 16
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire [1:0]  parity_mode,
    // TX interface
    input  wire [7:0]  tx_data,
    input  wire        tx_wr_en,
    output wire        tx_fifo_full,
    output wire        tx_fifo_empty,
    output wire        tx_busy,
    // RX interface
    output wire [7:0]  rx_data,
    output wire        rx_fifo_empty,
    input  wire        rx_rd_en,
    output wire        rx_fifo_full,
    // Error flags
    output wire        rx_parity_error,
    output wire        rx_frame_error,
    output reg         rx_overrun,
    input  wire        err_clear,
    // Physical pins
    input  wire        uart_rxd,
    output wire        uart_txd
);
```

**TX load sequencer:** A single registered `tx_load` signal fires when `!tx_fifo_empty && !tx_busy && !tx_load`. This one-cycle handshake pops one byte from the TX FIFO and feeds it to `uart_tx`. The condition `!tx_load` prevents double-popping on back-to-back empty/busy transitions.

**RX overrun latch:** If `rx_core_valid` arrives while `rx_fifo_full` is asserted, the byte is dropped and `rx_overrun` latches to 1. The consumer clears it with a pulse on `err_clear`.

---

## Signal / Port Reference

| Port | Dir | Width | Description |
|---|---|---|---|
| `clk` | in | 1 | System clock |
| `rst_n` | in | 1 | Active-low asynchronous reset |
| `parity_mode` | in | 2 | Parity selection (see table below) |
| `tx_data` | in | 8 | Byte to transmit |
| `tx_wr_en` | in | 1 | Write strobe into TX FIFO |
| `tx_fifo_full` | out | 1 | TX FIFO is full — do not write |
| `tx_fifo_empty` | out | 1 | TX FIFO is empty |
| `tx_busy` | out | 1 | TX serializer is actively sending a frame |
| `rx_data` | out | 8 | Head of RX FIFO (show-ahead) |
| `rx_fifo_empty` | out | 1 | No data available to read |
| `rx_rd_en` | in | 1 | Read/pop strobe from RX FIFO |
| `rx_fifo_full` | out | 1 | RX FIFO is full |
| `rx_parity_error` | out | 1 | Parity mismatch in last received frame |
| `rx_frame_error` | out | 1 | Stop bit was logic-0 in last received frame |
| `rx_overrun` | out | 1 | Sticky — byte(s) dropped because RX FIFO was full |
| `err_clear` | in | 1 | Clear `rx_overrun` |
| `uart_rxd` | in | 1 | Physical RX line from external device |
| `uart_txd` | out | 1 | Physical TX line to external device |

---

## Parameters & Configuration

| Parameter | Default | Description |
|---|---|---|
| `CLK_FREQ` | `50_000_000` | System clock frequency in Hz |
| `BAUD_RATE` | `115200` | Target baud rate in bps |
| `FIFO_DEPTH` | `16` | Depth of both TX and RX FIFOs in bytes |
| `OVERSAMPLE` | `16` | Internal constant; 16× is standard and not user-overridable at top level |

To use a 100 MHz clock at 9600 baud with 32-byte FIFOs:

```verilog
uart_top #(
    .CLK_FREQ  (100_000_000),
    .BAUD_RATE (9600),
    .FIFO_DEPTH(32)
) u_uart (
    ...
);
```

---

## Parity Mode Encoding

| `parity_mode[1:0]` | Mode | Description |
|---|---|---|
| `2'b00` | None | 8N1 — no parity bit transmitted or checked |
| `2'b01` | Even | Parity bit makes total number of 1s even |
| `2'b10` | Odd | Parity bit makes total number of 1s odd |
| `2'b11` | Reserved | Do not use |

The mode is sampled at `load` time for TX and at `START` detection time for RX. Both sides must be configured identically.

---

## Timing & Clocking

```
  CLK period    = 1 / CLK_FREQ
  Tick period   = DIVISOR × CLK period  =  1 / (BAUD_RATE × OVERSAMPLE)
  Bit period    = OVERSAMPLE × Tick period  =  1 / BAUD_RATE

  Frame length (8N1)    = 10 bit periods  (1 start + 8 data + 1 stop)
  Frame length (8E1/O1) = 11 bit periods  (1 start + 8 data + 1 parity + 1 stop)

  At 115200 baud:
    Bit period   ≈ 8.68 µs
    8N1 frame    ≈ 86.8 µs   (~11520 frames/second)
    8E1 frame    ≈ 95.5 µs   (~10476 frames/second)
```

The RX mid-bit sample point is at tick 7 (counting from 0), so it sits at 50% of the bit cell, directly at the ideal sample center.

---

## Error Handling

### Parity Error (`rx_parity_error`)

Asserted for one clock cycle alongside `data_valid`. The data byte is still delivered to the RX FIFO and is still readable — the application decides whether to use or discard it.

### Frame Error (`rx_frame_error`)

Asserted when the stop bit samples as logic-0. This usually indicates a baud-rate mismatch, `parity_mode` misconfiguration, or line noise. As with parity errors, the data byte is still delivered.

### RX Overrun (`rx_overrun`)

A sticky flag that latches when a received byte arrives and the RX FIFO is already full. The incoming byte is **dropped** (not written into the FIFO). The flag stays set until `err_clear` is pulsed high for at least one clock cycle.

Recommended error-handling sequence in firmware:

```c
if (rx_overrun) {
    // log overrun event
    pulse(err_clear);        // clear the sticky flag
    drain_rx_fifo();         // discard stale data if needed
}
```

---

## Testbench

`uart_tb.v` instantiates two `uart_top` instances (A and B) cross-connected in full-duplex loopback plus a standalone `uart_rx` DUT fed by a bit-bang driver for precise error injection.

### Test Cases

| TC | Description | What is verified |
|---|---|---|
| TC1 | Single byte, 8N1 | `0x55`, `0x00`, `0xFF` round-trip; no false error flags |
| TC2 | 20-byte burst through 16-deep FIFO | Backpressure handling; all 20 bytes received in order |
| TC3 | Even parity, clean channel | `0xA5` received; `parity_error` stays low |
| TC4 | Odd parity, clean channel | `0x3C` received; `parity_error` stays low |
| TC5 | Injected bad parity bit | `parity_error` raised; data `0x5A` still recovered |
| TC6 | Injected bad stop bit | `frame_error` raised |
| TC7 | TX FIFO flood (30 writes into 16-deep FIFO) | `tx_fifo_full` asserts; link recovers after flood |
| TC8 | RX FIFO overrun (21 bytes, RX never drained) | `rx_overrun` latches; clears on `err_clear` |
| TC9 | Simultaneous full-duplex traffic (10+10 bytes) | A→B and B→A simultaneously; no cross-talk or drops |

### Simulation Output

On a passing run the transcript ends with:

```
=====================================================
 RESULTS: 32 passed, 0 failed
=====================================================
 ALL TESTS PASSED
```

VCD waveforms are written to `uart_tb.vcd` and can be viewed with GTKWave or the ModelSim Wave window.

---

## Simulation — ModelSim / Questa

The project ships with two `.mpf` files (`sim.mpf` and `uartcont.mpf`). The simplest approach is to use ModelSim/Questa in batch mode.

### GUI Flow

1. Open ModelSim / Questa.
2. **File → Open** → select `uartcont.mpf` (or `sim.mpf`).
3. In the Project panel both source files appear. Right-click → **Compile All**.
4. In the Library panel expand `work` → right-click `uart_tb` → **Simulate**.
5. In the vsim console: `run -all`
6. Open the Wave window and add signals to inspect waveforms.

### Command-line / Batch Flow

```bash
# From the project directory
vlib work
vlog uart.v uart_tb.v
vsim -c uart_tb -do "run -all; quit -f"
```

Add `-vcd uart_tb.vcd` if you want an explicit VCD dump trigger from the command line (the testbench already calls `$dumpfile`/`$dumpvars` internally).

### Viewing Waveforms

```bash
gtkwave uart_tb.vcd &
```

---

## Simulation — Icarus Verilog (open-source)

Icarus Verilog (`iverilog`) and GTKWave are free alternatives that work without a license.

### Install

```bash
# Ubuntu / Debian
sudo apt install iverilog gtkwave

# Fedora / RHEL
sudo dnf install iverilog gtkwave

# macOS with Homebrew
brew install icarus-verilog gtkwave
```

### Compile and Run

```bash
cd "uart sim"
iverilog -g2005 -o uart_sim uart.v uart_tb.v
vvp uart_sim
gtkwave uart_tb.vcd &
```

Expected console output ends with `ALL TESTS PASSED`.

---

## FPGA Implementation Guide

### Xilinx Vivado (Artix-7 / Zynq / UltraScale)

#### 1. Create a Project

```
Vivado → File → Project Wizard
  - Add Sources: uart.v
  - Add Constraints: uart_constraints.xdc  (create this — see below)
  - Select your target device
```

#### 2. Constraints File (`uart_constraints.xdc`)

```tcl
# Replace pin names and clock frequency to match your board

# 50 MHz system clock (Basys3 example)
create_clock -period 20.000 -name clk [get_ports clk]
set_input_jitter clk 0.5

# Pin assignments — Basys3 (Artix-7)
set_property PACKAGE_PIN W5   [get_ports clk]
set_property IOSTANDARD LVCMOS33 [get_ports clk]

set_property PACKAGE_PIN U18  [get_ports rst_n]
set_property IOSTANDARD LVCMOS33 [get_ports rst_n]

# USB-UART bridge on Basys3 (FTDI FT2232)
set_property PACKAGE_PIN B18  [get_ports uart_txd]
set_property IOSTANDARD LVCMOS33 [get_ports uart_txd]

set_property PACKAGE_PIN A18  [get_ports uart_rxd]
set_property IOSTANDARD LVCMOS33 [get_ports uart_rxd]

# parity_mode tied to slide switches SW1:SW0
set_property PACKAGE_PIN V16  [get_ports {parity_mode[0]}]
set_property IOSTANDARD LVCMOS33 [get_ports {parity_mode[0]}]
set_property PACKAGE_PIN W16  [get_ports {parity_mode[1]}]
set_property IOSTANDARD LVCMOS33 [get_ports {parity_mode[1]}]
```

#### 3. Instantiate in a Top-Level Wrapper

```verilog
module top (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [1:0]  parity_mode,
    input  wire        uart_rxd,
    output wire        uart_txd
    // ... your application ports
);
    // Example: loopback for test — RX FIFO head wired back to TX FIFO
    wire [7:0] rx_data_w;
    wire       rx_empty_w, rx_full_w;
    wire       tx_full_w;

    uart_top #(
        .CLK_FREQ  (50_000_000),
        .BAUD_RATE (115200),
        .FIFO_DEPTH(16)
    ) u_uart (
        .clk            (clk),
        .rst_n          (rst_n),
        .parity_mode    (parity_mode),
        .tx_data        (rx_data_w),
        .tx_wr_en       (!rx_empty_w && !tx_full_w),
        .tx_fifo_full   (tx_full_w),
        .tx_fifo_empty  (),
        .tx_busy        (),
        .rx_data        (rx_data_w),
        .rx_fifo_empty  (rx_empty_w),
        .rx_rd_en       (!rx_empty_w && !tx_full_w),
        .rx_fifo_full   (rx_full_w),
        .rx_parity_error(),
        .rx_frame_error (),
        .rx_overrun     (),
        .err_clear      (1'b0),
        .uart_rxd       (uart_rxd),
        .uart_txd       (uart_txd)
    );
endmodule
```

#### 4. Run Implementation

```
Flow Navigator → Run Synthesis → Run Implementation → Generate Bitstream
```

#### 5. Program the Board

```
Flow Navigator → Open Hardware Manager → Program Device → select .bit file
```

---

### Intel Quartus Prime (Cyclone / Arria / Stratix)

#### 1. Create a Project

```
Quartus Prime → File → New Project Wizard
  - Add uart.v as source file
  - Select target device (e.g. Cyclone IV EP4CE22F17C6 for DE0-Nano)
```

#### 2. Pin Assignment (`.qsf` entries)

```tcl
# DE0-Nano example (Cyclone IV, 50 MHz oscillator on PIN_R8)
set_location_assignment PIN_R8   -to clk
set_location_assignment PIN_J15  -to rst_n
set_location_assignment PIN_D3   -to uart_txd
set_location_assignment PIN_C3   -to uart_rxd
set_location_assignment PIN_M1   -to parity_mode[0]
set_location_assignment PIN_T8   -to parity_mode[1]

set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to clk
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to uart_txd
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to uart_rxd
```

#### 3. Compile and Program

```bash
# Command-line flow
quartus_sh --flow compile uart_top
quartus_pgm -m jtag -o "p;output_files/uart_top.sof"
```

Or use the Quartus Prime GUI: **Processing → Start Compilation**, then **Tools → Programmer**.

---

### Typical Resource Utilization

These figures are representative estimates for a 50 MHz / 115200 baud / 16-byte FIFO configuration. Actual numbers vary by device family and synthesis tool version.

| Resource | Artix-7 (xc7a35t) | Cyclone IV (EP4CE22) |
|---|---|---|
| LUTs / Logic Elements | ~80 | ~95 |
| Flip-Flops / Registers | ~120 | ~120 |
| Block RAM | 0 (distributed) | 0 (distributed) |
| DSP Blocks | 0 | 0 |
| Maximum Fmax | >200 MHz | >150 MHz |

The design is entirely combinational logic and flip-flops — no block RAMs or DSPs are required, making it resource-efficient on any FPGA family.

---

## Connecting to a PC via USB-to-UART Adapter

Most FPGA development boards include an on-board USB-to-UART bridge (FTDI FT2232, CP2102, CH340, etc.). For boards without one, use an external 3.3 V TTL USB-to-UART cable.

**Wiring:**

```
FPGA uart_txd  ──►  RXD  (USB-UART adapter)  ──►  USB to PC
FPGA uart_rxd  ◄──  TXD  (USB-UART adapter)
FPGA GND       ───  GND  (USB-UART adapter)
```

Note: FPGA TX connects to adapter RX, and FPGA RX connects to adapter TX (cross-connect).

**Terminal settings on the PC:**

| Setting | Value |
|---|---|
| Baud rate | Must match `BAUD_RATE` parameter |
| Data bits | 8 |
| Parity | Match `parity_mode` (None / Even / Odd) |
| Stop bits | 1 |
| Flow control | None |

Recommended terminal applications: `minicom` or `screen` on Linux/macOS, PuTTY or Tera Term on Windows.

```bash
# Linux example — replace ttyUSB0 with your adapter's device node
screen /dev/ttyUSB0 115200
# or
minicom -D /dev/ttyUSB0 -b 115200
```

---

## Design Notes & Implementation Decisions

**Why 16× oversampling?** The 16× factor is the industry standard for UART receivers. It allows the receiver to tolerate approximately ±3% clock frequency error between the transmitter and receiver (the sample drifts by at most half a tick from center, which at 16 ticks per bit is 1/32 of a bit period). Going higher (e.g. 8×) reduces tolerance proportionally.

**Show-ahead FIFO semantics.** The `rd_data` output is valid before `rd_en` is asserted, so the consumer can inspect the data first and then decide whether to consume it. This is idiomatic in synchronous FIFOs and avoids the extra cycle latency of a registered read.

**Sticky overrun flag.** `rx_overrun` is a latch, not a pulse. If the host controller is slow to respond, the flag remains set so no overrun event is silently missed between polling intervals.

**Parity computed at load time (TX).** Rather than recomputing the XOR tree in the PARITY state, the transmitter captures `parity_bit` when the byte is loaded. This avoids any dependency on the shifted `shifter` value mid-transmission.

**Avoiding shared loop indices in fork/join.** The testbench TC9 uses separate `i_a` and `i_b` variables for concurrent fork branches. Sharing the top-level `i` index across two parallel `for` loops is a classic simulation race — both branches would read and mutate the same variable, producing non-deterministic results.

---

## Known Limitations & Future Work

- **Single stop bit only.** The TX always emits exactly one stop bit; the RX expects exactly one. 2-stop-bit mode is not implemented.
- **8-bit data width only.** The `uart_tx` and `uart_rx` modules are hardcoded for 8-bit frames. The FIFO width is parameterized but the FSM bit counters are not.
- **No hardware flow control (RTS/CTS).** The design relies entirely on software/FIFO-level flow control. Adding RTS/CTS would require additional I/O pins and handshake logic.
- **Single clock domain.** Both TX and RX share the system clock. If your application has a separate fast clock and a slow peripheral bus, a CDC crossing layer would be needed for the FIFO interfaces.
- **No break detection.** A UART break condition (line held low for more than one frame) is not explicitly flagged.

---

*Generated from source analysis of `uart.v` and `uart_tb.v`. Simulation environment: ModelSim/Questa 2021.2 (`sim.mpf`). Open-source alternative: Icarus Verilog 11+.*

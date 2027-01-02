# BME463 SENDER Firmware

This repository contains the SENDER firmware for the UW-Madison `BME/ECE463: "Computers in Medicine"` laboratory course. It is intended to be used with the BME463 Motherboard, uploaded to the Pico 2 in the SENDER slot.

The SENDER Pico is responsible for:
1. Handling user inputs from a host terminal over a USB CDC serial connection.
2. Synthesizing waveforms, generating additive noise, and parsing Physionet files, including annotation files.
3. Simultaneous streaming of waveforms to a `MCP4728T` digital-to-analog converter (DAC) and to a slave Pico 2, henceforth the RECEIVER.

## Documentation (`docs/`)

This project follows an FDA `21 CFR 820.30` / `IEC 62304`-inspired traceability hierarchy (`User Needs` $\rightarrow$ `System Requirements` $\rightarrow$ `Architecture` $\rightarrow$ `Verification`):

* **[System Design Specification (`docs/system_design_spec.md`)](docs/system_design_spec.md):** Definitions for user needs, software/system requirements, architecture, and verification/debugging protocols.
* **[Hardware & Interface Description (`docs/hardware_desc.md`)](docs/hardware_desc.md):** Complete Pico 2 GPIO pinout, internal peripheral reservations, communication protocols, and an explanation of drivers for external peripherals.
* **[Traceability Matrix (`docs/traceability_matrix.csv`)](docs/traceability_matrix.csv):** End-to-end spreadsheet mapping requirements to source modules, test protocols, pass criteria, and hardware bring-up status.
* **[Developer & AI Coding Standards (`GEMINI.md`)](GEMINI.md):** Tailored NASA/JPL *Power of Ten* C11 rules, and mandatory traceability sync rules.

## Repository Structure

```text
BME463_SENDER/
|-- BME463_SENDER.c          # Core 0 main() entry point
|-- CMakeLists.txt           # Top-level Pico SDK 2.3.1 CMake build & BME463_Sender_Library
|-- GEMINI.md                # Coding standards and Agent instructions
|-- include/
|   |-- cust_types.h         # Fixed-width shorthand types
|   |-- ansi_terminal.h      # VT100 escape sequences & color-coded PRINT_* macros
|   |-- bme463_ann.h         # Custom 32-bit annotation masks
|   `-- bme463_version.h     # Single-source firmware release tag (BME463_FW_VERSION_STR)
|-- drivers/                 
|   |-- bme463_hw.c/h        # Hardware configuration, reservations for pins and peripherals
|   |-- hw_config.c          # FatFs configuration
|   |-- cat24c256.c/h        # CAT24C256 32 KB I2C1 EEPROM driver (semi-stub)
|   |-- mcp4728t.c/h         # MCP4728T quad channel 12-bit I2C0 DAC
|   |-- slave_spi.c/h        # 28-byte slave Pico communication protocol (stub)
|   `-- status_leds.c/h      # Discrete status/error LEDs (stub)
|-- app/                     
|   |-- bme463_cli.c/h       # Non-blocking USB CDC VT100 CLI
|   |-- bme463_cmd.c/h       # Tokenizer, command dispatch table, & status formatters
|   |-- bme463_wfdb.c/h      # Custom parsers for PhysioNet files
|   |-- bme463_wavegen.c/h   # 12-bit DDS wavegen & ECG simulator
|   |-- bme463_noise.c/h     # Noise generators
|   |-- bme463_patchbay.c/h  # Signal to DAC router
|   `-- bme463_stream.c/h    # 4096-frame SPSC ring FIFO & Core 1 Q32.32 real-time engine
|-- fatfs/                   # Unmodified third-party FatFs + RP2040/RP2350 DMA SPI driver
`-- docs/                    # System Design Spec, Hardware Guide, & Traceability Matrix
```

## Dependencies & Build Instructions

### Prerequisites
* **Hardware:** Raspberry Pi Pico 2 (`RP2350`, `PICO_BOARD=pico2`).
* **Toolchain (managed automatically by the official Raspberry Pi Pico VS Code Extension):**
  * Raspberry Pi Pico SDK **`2.3.1`**
  * GNU Arm Embedded Toolchain **`15.2.Rel1`** (`arm-none-eabi-gcc`, C11 / `gnu11`)
  * CMake `>= 3.13` & Ninja `1.13+`
* **Serial Terminal:** PuTTY or CoolTerm configured for the Pico 2 USB `COM` port (`8N1`, UTF-8 character set, ANSI/VT100 color enabled, ignores baud rate).
* **FatFs:** This project is dependent on the `no-OS-FatFS-SD-SDIO-SPI-RPi-Pico` by Carl John Kugler III, which is based on Elm-ChaN FatFs R0.15.

### Building & Flashing
1. Open the `BME463_SENDER` folder in **VS Code** with the **Raspberry Pi Pico** extension enabled (or run Ninja from an initialized `build/` directory):
   ```powershell
   ninja -C build
   ```
2. Hold `BOOTSEL` on the Pico 2 while connecting USB or releasing the reset button and copy `build/BME463_SENDER.uf2` onto the `RP2350` mass-storage volume.
3. Open your serial terminal on the enumerated COM port to receive the `> ` prompt.

## Supported PhysioNet Databases

Supports Physionet records up to 16 signals and a bit resolution of up to 16-bits, from single-segment WFDB databases (e.g., `mitdb`, `nstdb`, `ecgiddb`, `cudb`, `bidmc`, `slpdb/1.0.0`, `but-pdb/1.0.0`, `challenge/2011`, `challenge/2013`, `challenge/2015/training`, `challenge/2017/training`). Files can be stored on a microSD card, including any `ANNOTATORS` files when annotations are present, and plugged into the BME463 Motherboard. 

Supports `N`, `L`, `R`, `A`, `a`, `J`, `S`, `V`, `r`, `F`, `E`, `j`, `e`, `n`, `/`, `f`, `Q`, `p`, `t`, `u`, `!`, `~`, `|`, `x`, `"`, `[`, `]`, `+`, `(`, `)`, `W`, `1..4`, `R`, `H`, `HA`, `OA`, `CA`, and `X` annotators. During PhysioNet playback, `ANN_BIT_LOOP_START` (`Bit 31`, `0x80000000`) is broadcast on all 4 channels on the first sample of every loop, including the first pass, so the RECEIVER can identify loops.

## CLI Command Reference

Every command (except `help`) prioritizes `-h` to display usage without side effects. Commands with `-b <boxes>` accept single or comma-separated boxes (`A`, `A,B`, `a,c,d`).

| Command | Summary & Key Options |
| :--- | :--- |
| `help` | Lists all available CLI commands in a multi-column grid with a `-h` usage tip. |
| `cls [-h]` | Clears the terminal window and homes the cursor. |
| `mount` / `unmount` | Mounts or safely unmounts the microSD card on `0:` (and halts playback if the playback mode is `physionet`). |
| `cd [-h] [path]` | Changes working directory on `0:` (supports `.`, `..`, relative, and `0:/...` paths; bells if moving above `0:`). |
| `ls [-h] [-d] [-R] [path\|pat]` | Lists files/directories, can use `*`/`?` wildcards. |
| `reclist [-h] [path\|pat]` | Lists playable WFDB records (.hea + data file) without extensions. |
| `recinfo [-h] [-n <0..64>] <rec>` | Displays signal format, bit width, `Fs`, length, discovered annotators, `[1]..[16]` signal labels, and sample previews. |
| `anninfo [-h] [-n <0..64>] [-t\|-T] <rec[.ext]>` | Decodes WFDB binary annotator file(s), showing routing mode, per-code bitmask/count histogram, and timestamped events. |
| `recload [-h] [-a..-d <1..16>] <rec>` | Switches patchbay to `PhysioNet` mode, routes up to 4 signals into `[A]..[D]`, and halts active playback. |
| `ecgsim [-h] [-b <boxes>] [-R <20..240>] [-A <0..100>] [-P <N>] [-S <N>]` | Loads simulated ECG (`360 Hz` default, `60 BPM`, `30%` p-p, `-P` PVC, `-S` skip); hot-restarts if already playing in `ECGSim` mode, or halts on mode change. |
| `wavegen [-h] [-b <boxes>] [-A] [-F] [-O] [-P] [-D] <sine\|square\|triangle>` | Loads a 12-bit DDS waveform (`200 Hz` default); hot-restarts if already playing in `Wavegen` mode, or halts on mode change. |
| `noise [-h] [-b <boxes>] [opts] <sixty\|white\|perlin\|pink\|impulse>` | Assigns persistent additive noise (aliases: `60hz`, `emg`, `baseline`); updates live during active playback. |
| `clearsig [-h] [-a] [-b <boxes>]` | Clears signal slots in selected (`-b`) or all (`-a`) boxes; keeps playback rolling unless all signal and noise bays become empty. |
| `clearnoise [-h] [-a] [-b <boxes>]` | Clears additive noise in selected (`-b`) or all (`-a`) boxes live; resets mode to `NONE` and halts only if all bays become empty. |
| `clearall [-h]` | Stops playback and resets all signals, noise slots, mode, and playback bounds to defaults. |
| `clearhistory [-h]` | Scrubs stored commands from the history cache while incrementing page sequence numbers to preserve EEPROM wear tracking. |
| `play [-h] [-F <1..1000>] [-i <zoh\|lin>] [-t <s0,s1>] [-T <t0,t1>] [rec]` | Starts non-blocking dual-core background streaming using sticky rate, interpolation, and loop bounds. |
| `stop [-h]` | Halts Core 1 background streaming and parks DAC channels at mid-scale (`2048` / `1.65 V`). |
| `status [-h] [-p] [-m] [-c] [-d] [-a]` | Displays combinable status views: `-p` patchbay, `-m` Flash/SRAM/stacks/`MSPLIM`/FIFO, `-c` EEPROM health/CRC, `-d` SD card & filesystem, `-a` all. |
| `ping [-h] [-d] [-c] [-o] [-i] [-a]` | Probes external peripherals while stopped (`-d` SD card, `-c` EEPROM cache, `-o` MCP4728T DAC, `-i` RECEIVER interconnect, `-a` all). |
| `version [-h]` | Prints the firmware release string (BME463_FW_VERSION_STR). |

### Quick-Start Example Session

```text
> mount
SD card mounted at 0:
0:> cd mitbih
0:/mitbih> recinfo -n 2 100
0:/mitbih> anninfo -n 5 -T 0:00,0:10 100
0:/mitbih> recload -a 1 -b 2 100
Record 100.dat added to [A], [B].
0:/mitbih> noise -b A -A 15 sixty
Noise sixty added to [A].
0:/mitbih> status -p
0:/mitbih> play -F 360 -i lin -T 0:00,0:30
Playback started at 360.00 Hz (use 'stop' to halt).
0:/mitbih> status -pmcd
0:/mitbih> stop
```

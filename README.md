# BME463 SENDER Firmware (`RP2350` / Raspberry Pi Pico 2)

Firmware for the **Master Signal-Generator & PhysioNet Streamer (`SENDER` / `MCU1`)** on the BME 463 "Computers in Medicine" laboratory platform.

Connected over USB CDC serial to a host terminal (PuTTY / CoolTerm), the **SENDER** reads physiological records from a microSD card (or synthesizes calibrated waveforms and simulated ECGs), injects configurable real-time noise, and streams 4 synchronized channels simultaneously to:
1. **`MCP4728T` Quad 12-Bit DAC (`0..3.3 V`)** for live oscilloscope verification.
2. **Student `RECEIVER` Pico 2 (`SPI0` Master Mode 0 @ `4 MHz`)** as 28-byte CRC-protected packets containing raw `i16[4]` samples and curated `u32[4]` ground-truth annotation bitmasks across **`1..1000 SPS`**.

---

## Documentation & Design Controls (`docs/`)

This project follows an FDA `21 CFR 820.30` / `IEC 62304`-inspired traceability hierarchy (`User Needs` $\rightarrow$ `System Requirements` $\rightarrow$ `Architecture` $\rightarrow$ `Verification`):

* **[System Design Specification (`docs/system_design_spec.md`)](docs/system_design_spec.md):** User needs (`UN-01..05`), software/system requirements (`SRS-*`), dual-core architecture (`ARCH-*`), and verification/debugging protocols (`VER-*`).
* **[Hardware & Interface Description (`docs/hardware_desc.md`)](docs/hardware_desc.md):** Complete RP2350 GPIO pinout, bus parameters (`SPI0`, `SPI1`, `I2C0`, `I2C1`), 28-byte SPI wire packet table, DAC scaling & `LDACn` synchronization timing, EEPROM page geometry, and LED truth table.
* **[Traceability Matrix (`docs/traceability_matrix.csv`)](docs/traceability_matrix.csv):** End-to-end spreadsheet mapping requirements to source modules, test protocols, pass criteria, and hardware bring-up status.
* **[Developer & AI Coding Standards (`GEMINI.md`)](GEMINI.md):** Tailored NASA/JPL *Power of Ten* C11 rules (`< 80` cols, zero heap/VLAs, `< 384 B` stack frames, hardware `MSPLIM` guards) and mandatory traceability sync rules.

---

## Repository Structure

```text
BME463_SENDER/
|-- BME463_SENDER.c          # Core 0 main() entry point, stack guard, & 10s watchdog
|-- CMakeLists.txt           # Top-level Pico SDK 2.3.1 CMake build & BME463_Sender_Library
|-- GEMINI.md                # NASA Power-of-Ten coding standards & traceability rules
|-- include/
|   |-- cust_types.h         # Fixed-width shorthand types (u8..u64, i8..i64, f32, f64)
|   |-- ansi_terminal.h      # VT100 escape sequences & color-coded PRINT_* macros
|   |-- bme463_ann.h         # Shared 32-bit impulse & sustained-state annotation masks
|   `-- bme463_version.h     # Single-source firmware release tag (BME463_FW_VERSION_STR)
|-- drivers/                 # Hardware-dependent RP2350 peripheral layer (bme463_drivers)
|   |-- bme463_hw.c/h        # Pin map, Cortex-M33 MSPLIM stack guards, paint, & watchdog
|   |-- hw_config.c          # FatFs SPI1 single-socket microSD hardware descriptor
|   |-- cat24c256.c/h        # CAT24C256 32 KB (512 x 64 B) I2C1 EEPROM driver (mocked 0xFF)
|   |-- mcp4728t.c/h         # MCP4728T quad 12-bit I2C0 DAC + GP10 LDACn driver
|   |-- slave_spi.c/h        # 28-byte CRC-16 packetizer & 4 MHz SPI0 TX hook (stub)
|   `-- status_leds.c/h      # Discrete status/error LED state machine (GP0, GP2, GP4)
|-- app/                     # Hardware-agnostic application & DSP layer (bme463_app)
|   |-- bme463_cli.c/h       # Non-blocking USB CDC VT100 line editor & 512-page history
|   |-- bme463_cmd.c/h       # Tokenizer, 20-command dispatch table, & status formatters
|   |-- bme463_wfdb.c/h      # <=16-bit WFDB .hea/signal/annotator decoder & O(1) looper
|   |-- bme463_wavegen.c/h   # 12-bit DDS wavegen & 360 Hz-native 163-pt ECG simulator
|   |-- bme463_noise.c/h     # Per-box sixty, white, Perlin, pink (1/f^E), & impulse noise
|   |-- bme463_patchbay.c/h  # Exclusive 4-box router (A..D), ZOH/LIN resampler, & feeder
|   `-- bme463_stream.c/h    # 4096-frame SPSC ring FIFO & Core 1 Q32.32 real-time engine
|-- fatfs/                   # Unmodified third-party FatFs + RP2040/RP2350 DMA SPI driver
`-- docs/                    # System Design Spec, Hardware Guide, & Traceability Matrix
```

---

## Dependencies & Build Instructions

### Prerequisites
* **Hardware:** Raspberry Pi Pico 2 (`RP2350`, `PICO_BOARD=pico2`).
* **Toolchain (managed automatically by the official Raspberry Pi Pico VS Code Extension):**
  * Raspberry Pi Pico SDK **`2.3.1`**
  * GNU Arm Embedded Toolchain **`15.2.Rel1`** (`arm-none-eabi-gcc`, C11 / `gnu11`)
  * CMake `>= 3.13` & Ninja `1.13+`
* **Serial Terminal:** PuTTY or CoolTerm configured for the Pico 2 USB `COM` port (`115200 8N1`, UTF-8 character set, ANSI/VT100 color enabled).

### Building & Flashing
1. Open the `BME463_SENDER` folder in **VS Code** with the **Raspberry Pi Pico** extension enabled (or run Ninja from an initialized `build/` directory):
   ```powershell
   ninja -C build
   ```
2. Hold `BOOTSEL` on the Pico 2 while connecting USB (or use `picotool` / SWD) and copy `build/BME463_SENDER.uf2` onto the `RP2350` mass-storage volume.
3. Open your serial terminal on the enumerated COM port to receive the `> ` prompt.

---

## Supported PhysioNet Databases

Verified against the course's $\le 16$-bit single-segment WFDB databases (`mitdb`, `nstdb`, `ecgiddb`, `cudb`, `bidmc`, `slpdb/1.0.0`, `but-pdb/1.0.0`, `challenge/2011`, `challenge/2013`, `challenge/2015/training`, `challenge/2017/training`). Place each database in its own subfolder on a `FAT32` or `exFAT` microSD card (e.g., `0:/mitbih/`, `0:/but-pdb/`), including its `ANNOTATORS` file when annotations are present. During PhysioNet playback, `ANN_BIT_LOOP_START` (`Bit 31`, `0x80000000`) is broadcast on all 4 channels (`[A]..[D]`) on the first sample of Pass 1 and every loop wrap-around so the RECEIVER Pico can bracket exact single-pass captures.

---

## CLI Command Reference

Every command (except `help`) prioritizes `-h` to display usage without side effects. Commands with `-b <boxes>` accept single or comma-separated boxes (`A`, `A,B`, `a,c,d`).

| Command | Summary & Key Options |
| :--- | :--- |
| `help` | Lists all 20 available CLI commands in a multi-column grid with a `-h` usage tip. |
| `cls [-h]` | Clears the terminal window and homes the cursor (omitted from command history). |
| `mount` / `unmount` | Mounts or safely unmounts the microSD card on `0:` (halting active PhysioNet playback first and reporting missing card vs. incompatible filesystem). |
| `cd [-h] [path]` | Changes working directory on `0:` (supports `.`, `..`, relative, and `0:/...` paths; bells if moving above `0:`). |
| `ls [-h] [-d] [-R] [path\|pat]` | Lists files/directories with `*`/`?` wildcards, `-d` dirs-only, iterative `-R` tree, and WFDB green/magenta coloring. |
| `reclist [-h] [path\|pat]` | Lists playable WFDB record stems (verified `.hea` + existing $\le 16$-bit data file) without extensions. |
| `recinfo [-h] [-n <0..64>] <rec>` | Displays signal format, bit width, `Fs`, length, discovered annotators, `[1]..[16]` signal labels, and sample previews. |
| `anninfo [-h] [-n <0..64>] [-t\|-T] <rec[.ext]>` | Decodes WFDB binary annotator file(s), showing routing mode, per-code bitmask/count histogram, and timestamped events. |
| `recload [-h] [-a..-d <1..16>] <rec>` | Switches patchbay to `PhysioNet` mode, routes up to 4 signals into `[A]..[D]`, and halts active playback (waiting for `play`). |
| `ecgsim [-h] [-b <boxes>] [-R <20..240>] [-A <0..100>] [-P <N>] [-S <N>]` | Loads simulated ECG (`360 Hz` default, `60 BPM`, `30%` p-p, `-P` PVC, `-S` skip); hot-restarts if already playing in `ECGSim` mode, or halts on mode change. |
| `wavegen [-h] [-b <boxes>] [-A] [-F] [-O] [-P] [-D] <sine\|square\|triangle>` | Loads a 12-bit DDS waveform (`200 Hz` default); hot-restarts if already playing in `Wavegen` mode, or halts on mode change. |
| `noise [-h] [-b <boxes>] [opts] <sixty\|white\|perlin\|pink\|impulse>` | Assigns persistent additive noise (aliases: `60hz`, `emg`, `baseline`); updates live during active playback. |
| `clearsig [-h] [-a] [-b <boxes>]` | Clears signal slots in selected (`-b`) or all (`-a`) boxes; keeps playback rolling unless all signal and noise bays become empty. |
| `clearnoise [-h] [-a] [-b <boxes>]` | Clears additive noise in selected (`-b`) or all (`-a`) boxes live; resets mode to `NONE` and halts only if all bays become empty. |
| `clearall [-h]` | Stops playback and resets all signals, noise slots, mode, and playback bounds to defaults. |
| `play [-h] [-F <1..1000>] [-i <zoh\|lin>] [-t <s0,s1>] [-T <t0,t1>] [rec]` | Starts non-blocking dual-core background streaming using sticky rate, interpolation, and loop bounds. |
| `stop [-h]` | Halts Core 1 background streaming and parks DAC channels at mid-scale (`2048` / `1.65 V`). |
| `status [-h] [-p] [-m] [-c] [-d] [-a]` | Displays combinable status views: `-p` patchbay, `-m` Flash/SRAM/stacks/`MSPLIM`/FIFO, `-c` EEPROM health/CRC, `-d` SD card & filesystem, `-a` all. |
| `version [-h]` | Prints the firmware release string (`BME463 SENDER Firmware, v1.0.`). |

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

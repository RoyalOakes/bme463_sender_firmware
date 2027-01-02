# BME463 SENDER System Design Specification

**Document ID:** `BME463-SDS-001`  
**Revision:** `1.0`  
**Design Control Model:** Modeled after FDA `21 CFR 820.30` & `IEC 62304` (User Needs $\rightarrow$ System Requirements $\rightarrow$ Architecture $\rightarrow$ Verification)

---

## 1. Purpose & Pedagogical Context

The **BME463 SENDER** firmware runs on the instructor-maintained **Master Raspberry Pi Pico 2 (`MCU1`, RP2350)** on the BME 463 "Computers in Medicine" laboratory motherboard. Its purpose is to feed clean or controllably noisy physiological and synthetic waveforms—simultaneously as **analog voltages** (via an `MCP4728T` quad 12-bit DAC for oscilloscope inspection) and **time-synchronized digital packets with ground-truth annotations** (via `4 MHz` `SPI0` to a student-programmed **RECEIVER Pico 2, `MCU2`**).

By isolating FAT/exFAT SD card I/O, WFDB binary format decoding, resampling, noise synthesis, and hard real-time dual-core scheduling inside the SENDER, students work exclusively on DSP algorithms (filtering, QRS detection, arrhythmia classification, sleep/respiration analysis) on the RECEIVER.

---

## 2. User & Instructor Needs (`UN`)

| ID | Title | User / Instructor Need Statement |
| :--- | :--- | :--- |
| **`UN-01`** | Student DSP Isolation | The SENDER shall abstract file systems, signal generation, annotation parsing, and dual-core timing so students focus strictly on DSP on the RECEIVER without needing DMA, RTOS, or file-system knowledge. |
| **`UN-02`** | Real & Synthetic Signals | Students shall be able to stream unmodified PhysioNet physiological records (with ground-truth annotations) as well as configurable synthetic waveforms, simulated ECGs, and additive noise models. |
| **`UN-03`** | Real-Time Verification | Students shall be able to observe analog signals on an oscilloscope simultaneously with synchronized digital samples and annotation masks sent to the RECEIVER. |
| **`UN-04`** | Persistent Lab Workflow | The CLI shall provide a Linux-lite shell over USB serial with inline line editing and persistent command history across hardware and software resets. |
| **`UN-05`** | Instructor Maintainability | Architecture, wire protocols, safety guards, and verification procedures shall be documented and modularized so future professors and TAs can extend commands, update hardware drivers, and debug motherboards reliably. |

---

## 3. System & Software Requirements Specification (`SRS`)

### 3.1 Real-Time & Timing Requirements (`SRS-RT`)

* **`SRS-RT-01` (Sample Rate Range):** The firmware shall support user-configurable output sample rates (`Fs_out`) across **`1 SPS` to `1000 SPS`** (`1.0 Hz .. 1000.0 Hz`). *(Traces to: `UN-02`, `UN-03`)*
* **`SRS-RT-02` (Idle Peripheral Safety):** After startup and after `stop` (or `clearall`), Core 1 shall park DAC outputs at mid-scale (`2048` / `1.65 V`) and cease external signal bus traffic (`SPI0`, `I2C0`, background `SPI1` streaming) until `play` is issued. *(Traces to: `UN-01`, `UN-03`)*
* **`SRS-RT-03` (Sample Period Jitter):** At `1000 SPS` (`1000 us` period), Core 1 sample-to-sample output period jitter shall not exceed **`+/- 50 us` (`+/- 5%`)**, with zero cumulative frequency drift on non-integer-microsecond periods (e.g., `360 SPS = 2777.78 us`). *(Traces to: `UN-01`, `UN-03`)*
* **`SRS-RT-04` (CLI Responsiveness):** Core 0 shall echo keystrokes non-blockingly and complete any foreground CLI command within **`< 10 seconds`** while Core 1 streams continuously at up to `1000 SPS` without SPSC FIFO underrun. *(Traces to: `UN-01`, `UN-04`)*

### 3.2 Interconnect & DAC Interface Requirements (`SRS-IF`)

* **`SRS-IF-01` (Tear-Resistant SPI0/PIO Packet Format & Idle Ping):** On every output sample tick, Core 1 shall transmit one **28-byte (`224-bit`) little-endian packet** framed by `GP21` (`CSn`) containing: `u16 sync` (`0xA55A` for data frames; `0x5047` `"PG"` reserved for idle non-sample `ping` probes returning `"RXOK"` `0x52584F4B` on `GP20`), `i16 samples[4]` (raw unscaled signed 16-bit samples for Boxes `A..D`), `u32 ann[4]` (curated 32-bit annotation bitmasks for Boxes `A..D`), and `u16 crc16` (`CRC-16/CCITT-FALSE`, poly `0x1021`, seed `0xFFFF` over bytes `0..25`) so a mid-stream-reset RECEIVER can detect and discard torn frames. *(Traces to: `UN-01`, `UN-02`, `UN-03`)*
* **`SRS-IF-02` (SPI0 Bus Parameters):** `SPI0` (`GP18..GP21`) shall operate in **Master Mode 0 (`CPOL = 0`, `CPHA = 0`) at `4.0 MHz`**. *(Traces to: `UN-03`, `UN-05`)*
* **`SRS-IF-03` (DAC Reference & Saturating Scaling):** The `MCP4728T` DAC (`I2C0`, `0x60`) shall use the `3.3 V Vdd` reference (`12-bit`, `0.806 mV/LSB`), centering each channel's `adc_zero` at `2048` (`1.65 V`) and saturating out-of-range signal+noise sums cleanly to `[0, 4095]` without integer wrap-around. *(Traces to: `UN-03`)*
* **`SRS-IF-04` (SPI-to-DAC Synchronization):** Core 1 shall assert `LDACn` (`GP10`) to latch all 4 DAC analog channels within **`<= 100 us`** (design target `< 5 us`) of `SPI0` packet transmission completing. *(Traces to: `UN-03`)*
* **`SRS-IF-05` (Static DAC Accuracy):** Static `MCP4728T` output voltage shall be within **`+/- 15 mV`** of the commanded ideal voltage across `0.1 V` to `3.2 V`. *(Traces to: `UN-03`)*

### 3.3 Signal Processing, Annotations, & PhysioNet Requirements (`SRS-SIG`)

* **`SRS-SIG-01` (PhysioNet WFDB Record Support):** The firmware shall parse single-segment WFDB `.hea` headers and decode interleaved signal files with `1..16` signals (`spf = 1`, `skew = 0`) across all $\le 16$-bit formats (`8, 16, 61, 80, 160, 212, 310, 311`), allowing up to 4 signals to be routed to Boxes `A..D` (`recload`). *(Traces to: `UN-02`)*
* **`SRS-SIG-02` (Resampling & Interpolation Modes):** Core 0 shall resample PhysioNet records from native `Fs` to `Fs_out` (`1..1000 SPS`) using user-selectable **Zero-Order Hold (`ZOH`, default)** or **Linear (`LIN`)** interpolation (`play -i`). *(Traces to: `UN-02`)*
* **`SRS-SIG-03` (Exclusive Synthetic Sources & Empty-Box Midpoint):** Signal sources shall operate in an exclusive 4-box patchbay mode (`PhysioNet` XOR `wavegen` XOR `ecgsim`):
  * `wavegen`: 12-bit DDS `sine`, `square` (`1..99%` duty), and `triangle` waves (`0..100%` p-p amplitude, `>0..10000 Hz` frequency, `0..100%` offset, `0..360 deg` phase), printing a non-blocking yellow warning when `F >= Fs_out / 2`.
  * `ecgsim`: 360 Hz-native 163-point normal sinus (`ECG1`) and premature ventricular (`ECG3`) templates (`20..240 BPM`, default `30%` p-p amplitude, `-P <N>` PVC cadence, `-S <N>` skip cadence with PVC-before-SKIP collision priority).
  * Empty signal slots shall output a flat midpoint code (`2048`).
  * **Live Same-Mode Continuation vs. Mode-Change Halt:** Editing signals within the active `WAVEGEN` or `ECGSIM` mode (or clearing individual boxes via `clearsig`/`clearnoise` while at least one signal or noise bay remains populated) shall keep playback rolling via a glitch-free FIFO flush and `t = 0` restart (holding DAC voltage steady during the `< 2 ms` flush) and retain the active mode. Any mode transition (`NONE`/`PHYSIONET`/`WAVEGEN`/`ECGSIM`, including emptying all signal and noise bays to `NONE`) or any `recload` invocation shall halt active playback, park DAC outputs at `2048`, and emit a yellow CLI warning (`Mode: [OLD] -> [NEW]. Playback halted.` or `Playback halted.`). *(Traces to: `UN-02`, `UN-03`)*
* **`SRS-SIG-04` (Persistent Per-Box Noise Injection):** Each box `A..D` shall provide an independent additive noise slot (`sixty`/`60hz`, `white`/`emg`, `perlin`/`baseline`, `pink` $1/f^E$, and 50/50 `impulse`) parameterized by peak-to-peak `%` of channel full-scale, persisting across signal/mode switches and updating live on Core 1 during playback. *(Traces to: `UN-02`, `UN-03`)*
* **`SRS-SIG-05` (Bounded Playback, Seamless `O(1)` Looping, & Loop-Start Marker):** In PhysioNet mode, `play` shall loop continuously over `[start_samp, end_samp)` (specified via `-t <s0,s1>` samples or `-T <MM:SS,MM:SS>` time, defaulting to `0..nsamp`), rewinding both signal data and sustained annotation states in `O(1)` time via pre-rolled checkpoints, and broadcasting `ANN_BIT_LOOP_START` (`Bit 31`) across **all 4 channels (`A..D`)** on the first sample of Pass 1 and every subsequent loop pass. *(Traces to: `UN-01`, `UN-02`)*
* **`SRS-SIG-06` (Curated 32-Bit Annotation Bitmask & Database Quirks):** WFDB binary annotations (`annot(5)`, including PDP-11 32-bit `SKIP`, `NUM`, `SUB`, `CHN`, `AUX`, and `NOTQRS`/`##` header suppression), PhysioNet loop boundaries, and `ecgsim` fiducial peaks shall map into the shared 32-bit mask ([`include/bme463_ann.h`](../include/bme463_ann.h)):
  * **Impulse Bits (`0..15` & `31`):** `QRS_ANY (0)`, `NORMAL (1)`, `LBBB (2)`, `RBBB (3)`, `SVPB (4)`, `PVC (5)`, `FUSION (6)`, `ESCAPE (7)`, `PACED (8)`, `UNKNOWN (9)`, `PWAVE (10)` (including `.pwave` beat codes), `TWAVE (11)`, `UWAVE (12)`, `FLWAV (13)`, `ARTIFACT (14)`, `BREATH (15)` (`.breath` notes), and `LOOP_START (31)` (broadcast to all 4 channels on `start_samp`).
  * **Sustained State Bits (`16..24`):** `VFIB (16)` (`[`..`]`), `AFIB (17)`, `VT (18)`, `ARRHY (19)` (`+` rhythms), `WGATE (20)` (`(`..`)`), and `slpdb` `.st` 30-s epochs `WAKE (21)`, `NREM (22)`, `REM (23)`, `APNEA (24)`. *(Traces to: `UN-01`, `UN-02`)*
* **`SRS-SIG-07` (Multi-Annotator Merging, Routing, & Resample Integrity):** During PhysioNet playback, up to 4 discovered annotator files per record shall be decoded simultaneously and bitwise-ORed. Files without explicit `CHN (62)` switches broadcast to all active signal boxes; files with `CHN (62)` route `chan = k` to boxes holding Signal `k + 1`. Downsampling OR-accumulates skipped impulse bits; upsampling emits impulses on frame entry only while holding sustained state bits. *(Traces to: `UN-01`, `UN-02`)*

### 3.4 CLI & Command Set Requirements (`SRS-CLI`)

* **`SRS-CLI-01` (Interactive VT100 Shell, Welcome Banner, & Reconnect Handling):** Over USB CDC, the CLI shall scroll a 79-column `BME463` welcome banner displaying the firmware version (`v1.0`) followed by `"Type 'help' for a list of commands."` upon initial terminal connection, maintain a `58-byte` command buffer (`57` printable chars + `'\0'`), dynamic `0:/cwd> ` mount prompt, `Left/Right/Home/End/Backspace/Delete` cursor editing, `Up/Down` history browsing with live-input shadow buffer, `ESC` restore-to-end, and `\a` bell on boundary errors. On terminal disconnect, the CLI shall discard partial input state without interrupting Core 1 playback, and on reconnect shall reprint a fresh `0:/cwd> ` prompt with an empty input buffer. *(Traces to: `UN-04`)*
* **`SRS-CLI-02` (Core Command Set):** The firmware shall provide `anninfo`, `cd`, `clearall`, `clearhistory` (excluded from history), `clearnoise`, `clearsig`, `cls` (excluded from history), `ecgsim`, `help`, `ls` (`-d`, iterative `-R`, `*`/`?` wildcards, WFDB coloring), `mount`, `noise`, `ping` (`-d`, `-c`, `-o`, `-i`, `-a`), `play`, `recinfo`, `reclist`, `recload`, `status`, `stop`, `unmount`, `version`, and `wavegen`, with `-h` taking top priority on all commands except argumentless `help`. *(Traces to: `UN-02`, `UN-04`, `UN-05`)*
* **`SRS-CLI-03` (Non-Destructive Validation & Fault Recovery):** Invalid flags, malformed numbers, path traversal above `"0:"`, `ping` attempted during active playback, failed `mount` attempts (distinguishing missing SD card vs. incompatible/missing filesystem without raw third-party debug spam), or commands requiring an unmounted SD card shall print a descriptive error without crashing or interrupting active Core 1 playback. If a microSD card read error occurs mid-playback in `PHYSIONET` mode, the firmware shall immediately halt playback, unmount `0:`, print an instructive ejection error message, and redraw the prompt preserving any in-progress CLI input buffer. *(Traces to: `UN-01`, `UN-04`)*

### 3.5 Persistent Storage & EEPROM Health (`SRS-MEM`)

* **`SRS-MEM-01` (64-Byte Page-Aligned History Struct):** Command history shall use a packed 64-byte `HistorySlot` (`u32 seq`, `char cmd[58]`, `u16 crc` `CRC-16/CCITT-FALSE` over `seq + cmd`) aligned 1:1 with the `CAT24C256` (`512 x 64 B`) circular page table. *(Traces to: `UN-04`)*
* **`SRS-MEM-02` (Boot Cache Recovery & `clearhistory` Scrubbing):** At startup, the firmware shall read all 512 EEPROM pages into RAM (currently mocked to `0xFF` until `I2C1` hardware is populated), treat all-`0xFF`/`0x00` pages as empty, validate CRC-16 on programmed pages, locate `max(seq)`, and reconstruct chronological `Up/Down` history order (stopping recall at `cmd[0] == '\0'` pages scrubbed by `clearhistory` while still including their incremented `seq` in lifetime wear health). *(Traces to: `UN-04`)*
* **`SRS-MEM-03` (Wear-Leveling Health & Thresholds):** `status -c` shall compute `Health = 100.0% - (max(seq) / 512,000,000) * 100.0%` in `f64` precision (`0.0001%` resolution), displaying `[LOW]` in yellow below `10.0000%` and `[EXHAUSTED]` in red at `0.0000%`. *(Traces to: `UN-04`, `UN-05`)*
* **`SRS-MEM-04` (CRC Corruption Isolation & Fault Threshold):** Corrupt pages shall be skipped during history recall and counted in `status -c` (`1..16` highlighted in yellow; `> 16` flagged in red as `[FAULT > 16]`). *(Traces to: `UN-04`, `UN-05`)*

### 3.6 Status Indication & Safety Controls (`SRS-SYS`, `SRS-SAF`)

* **`SRS-SYS-01` (Hardware LED Mapping):** `GP25` shall indicate FatFs `SPI1` disk activity; `GP2` (`STAT0`) shall blink at `0.5 Hz` during active playback and stay off when stopped; `GP4` (`STAT1`) shall remain off (reserved); `GP0` (`ERR_N`, active-low red) shall indicate non-CLI errors (solid red on fatal boot fault, `2 Hz` blink when USB CLI disconnects *after* an initial connection has been established, off prior to first connect and while CLI is connected). *(Traces to: `UN-03`, `UN-05`)*
* **`SRS-SYS-02` (Combinable `status` Telemetry):** `status` (`-p`, `-m`, `-c`, `-d`, `-a`; bare `status` defaults to `-h`) shall report playback/patchbay/annotator state (`-p`), Flash/SRAM/painted stack peaks/`MSPLIM`/FIFO underruns (`-m`), EEPROM cache/CRC/health (`-c`), and microSD card mount/type/filesystem/capacity/`SPI1` clock (`-d`). *(Traces to: `UN-03`, `UN-05`)*
* **`SRS-SAF-01` (Hardware Stack Guards & Frame Limits):** Both Cortex-M33 cores shall run with dedicated 4 KB scratch stacks (`SCRATCH_Y` / `SCRATCH_X`) painted with `0xDEADBEEF` and protected by hardware `MSPLIM` limit registers, compiled under `-Wstack-usage=384` and `-fstack-protector-strong`. *(Traces to: `UN-01`, `UN-05`)*
* **`SRS-SAF-02` (10-Second Hardware Watchdog):** The RP2350 hardware watchdog (`10,000 ms`, paused on SWD debug) shall reset the system if Core 0 stalls or faults for `> 10 s`, printing a yellow intervention warning banner upon USB terminal reconnect. *(Traces to: `UN-01`, `UN-05`)*
* **`SRS-SAF-03` (NASA Power-of-Ten Static Determinism):** First-party firmware shall use zero dynamic heap (`malloc`/`free`), zero VLAs (`-Wvla`), zero recursion, and deterministic upper bounds on all inner loops. *(Traces to: `UN-05`)*

---

## 4. Software & Dual-Core Architecture (`ARCH`)

```mermaid
sequenceDiagram
    participant User as Host CLI (USB CDC)
    participant C0 as Core 0 (CLI + Patchbay + FatFs)
    participant FIFO as SPSC Ring FIFO (4096 x 24 B)
    participant C1 as Core 1 (Q32.32 Real-Time Engine)
    participant DAC as MCP4728T (I2C0 + GP10 LDACn)
    participant RX as RECEIVER Pico (SPI0 @ 4 MHz)

    User->>C0: recload / wavegen / ecgsim / noise / play
    C0->>FIFO: Pre-fill frames (i16 ch[4] + u32 ann[4])
    C0->>C1: stream_start(fs_out, scales, noises)
    loop Every 1 / Fs_out (Q32.32 us deadline)
        C0->>FIFO: patchbay_service() tops off <= 64 frames/pass
        C1->>FIFO: Pop 1 frame (or hold + strip impulses on underrun)
        C1->>C1: Mix per-box noise, clamp i16, scale 12-bit DAC, calc CRC-16
        C1->>DAC: I2C0 Fast-Write 4 ch (LDACn = HIGH, ~208 us)
        C1->>RX: SPI0 28-byte packet burst (GP21 CSn LOW, 56 us)
        C1->>DAC: Pulse GP10 LDACn LOW (< 5 us after SPI0 CSn HIGH)
    end
```

| Arch ID | Module(s) | Architectural Responsibility |
| :--- | :--- | :--- |
| **`ARCH-01`** | `CMakeLists.txt`, `drivers/`, `app/` | Two-tier `INTERFACE` library split (`bme463_drivers`, `bme463_app` under `BME463_Sender_Library`) with strict first-party GCC flags isolated from `fatfs/`. |
| **`ARCH-02`** | `drivers/bme463_hw.c/h`, `hw_config.c` | Board pin registry, FatFs `spi1` descriptor, Cortex-M33 `MSPLIM` + `0xDEADBEEF` stack painter, `__stack_chk_fail` trap, and `10 s` watchdog wrapper. |
| **`ARCH-03`** | `app/bme463_cli.c/h`, `drivers/cat24c256.c/h` | Non-blocking ECMA-48/VT100 line editor, shadow buffer, and 512-slot packed `HistorySlot` circular cache with boot-time `CAT24C256` scan & CRC-16 recovery. |
| **`ARCH-04`** | `app/bme463_cmd.c/h` | In-place whitespace tokenizer, NULL-terminated `cmd_table[]` dispatcher (with `hidden`/`no_history` entry flags), canonical `"0:"` path resolver, iterative `DIR` stack (`ls -R`), and `status`/`anninfo` formatters. |
| **`ARCH-05`** | `app/bme463_wfdb.c/h`, `include/bme463_ann.h` | `.hea` parser, $\le 16$-bit sample decoders (`8..311`), `ANNOTATORS` lookup, foreground `anninfo` scanner, and isolated background looped signal + 4-stream annotator decoder with `O(1)` checkpoints. |
| **`ARCH-06`** | `app/bme463_wavegen.c/h` | 12-bit DDS waveform synthesizer (`sine`, `square`, `triangle`) and 360 Hz-native 163-point `ECG1`/`ECG3` beat scheduler with synthetic P/QRS/T annotation emission. |
| **`ARCH-07`** | `app/bme463_noise.c/h` | Per-box `xorshift32`-seeded real-time additive noise generators (`sixty`, `white`, `perlin`, `pink` $1/f^E$ octave EMA shelf bank, `impulse`) scaled to channel bit width. |
| **`ARCH-08`** | `app/bme463_patchbay.c/h` | Exclusive source state machine, persistent noise slots, Core 0 `ZOH`/`LIN` resampler with impulse-OR / state-hold annotation rules, and rate-scaled FIFO producer (`<= 4.1 s` depth). |
| **`ARCH-09`** | `app/bme463_stream.c/h` | Lock-free 4096-frame (`96 KB`) Core 0 $\rightarrow$ Core 1 SPSC ring buffer (`__dmb()` barriers), spinlock-guarded live noise updates, and Core 1 Q32.32 microsecond deadline loop. |
| **`ARCH-10`** | `drivers/slave_spi.c/h` | Packed 28-byte little-endian `slave_spi_packet_t` serializer (`0xA55A` sync + `4 x i16` + `4 x u32` + `CRC-16/CCITT-FALSE`) and `4 MHz` `SPI0` Mode 0 TX hook. |
| **`ARCH-11`** | `drivers/mcp4728t.c/h` | `400 kHz` `I2C0` (`0x60`) DAC driver with volatile `Vref=Vdd` (`0x80`) / `Gain=1x` (`0xC0`) self-healing config, bounded `600 us` timeout, split `mcp4728t_preload_frame()` (`LDACn = HIGH` Fast-Write), and `1 us` `mcp4728t_latch()` (`GP10`) post-`SPI0` pulse (`< 5 us` skew). |
| **`ARCH-12`** | `drivers/status_leds.c/h` | Non-blocking Core 0 LED state machine driving `GP2` (`0.5 Hz` play blink), `GP4` (off), and `GP0` (active-low red disconnect blink / fatal solid), while FatFs drives `GP25`. |

---

## 5. Verification Protocols (`VER`) & Debugging Guide

Full requirement-to-test mapping lives in [`docs/traceability_matrix.csv`](traceability_matrix.csv). Summary of verification methods:

* **Compile-Time & Static Checks (`VER-01`, `VER-24..26`):** Zero-warning Ninja build under `-Wall -Wextra -Wshadow -Wvla -Wstack-usage=384 -fstack-protector-strong`, `_Static_assert` struct/buffer invariants, and `< 80`-column source scan.
* **CLI, Filesystem, & WFDB Functional Tests (`VER-10..19`):** Interactive PuTTY verification of cursor editing, 512-slot history + `ESC`, `mount`/`unmount`, `cd ..` root-guard bell, iterative `ls -R`, `reclist`, `recinfo -n`, and `anninfo` across `mitdb`, `but-pdb` (`.pwave` + `.qrs`), `ecgiddb`, `bidmc`, `slpdb`, and `challenge-2013`.
* **Patchbay, Resampling, & Loop Tests (`VER-13..16`):** Verify mode-exclusivity with noise persistence (`status -p`), `ZOH` vs `LIN` resampling across `1..1000 SPS`, seamless `-t`/`-T` loop wrap-around without `VFIB` state leak or `FIFO` underruns (`status -m`).
* **Hardware Timing, Analog, & Fault-Injection Tests (`VER-02..09`, `VER-20..23`):**
  * **Oscilloscope / Logic Analyzer (`VER-03..08`):** Measure `GP21` period (`1.000 ms +/- 50 us` at `1000 SPS`), `SPI0` `4.0 MHz` Mode 0 framing + CRC recovery after resetting RECEIVER mid-stream, `GP21`-to-`GP10` `LDACn` delay (`<= 100 us`), and `MCP4728T` DMM accuracy (`+/- 15 mV`, clean `0 V`/`3.3 V` saturation).
  * **EEPROM & LEDs (`VER-20..22`):** Power-cycle persistence check on `CAT24C256`, corrupt-byte injection in one EEPROM page verifying `Corrupt Pages: 1` skip behavior, and USB cable unplug during playback verifying `GP2` `0.5 Hz` green blink + `GP0` `2 Hz` red blink.
  * **Watchdog & `MSPLIM` (`VER-23`, `VER-25`):** Verify `status -m` reports `[MSPLIM: ON]` and `< 45%` stack peak on both cores; inject a `> 10 s` test stall to confirm automatic hardware reset and the yellow `"Watchdog intervened"` reconnect banner.

### Troubleshooting Quick Reference
* **`status -m` shows `Underruns > 0` during PhysioNet playback:** Check microSD card health/fragmentation or `SPI1` baud rate (`12.5 MHz` in `bme463_hw.h`); the 4096-frame FIFO absorbs up to `4.09 s` of SD stall at `1000 SPS`.
* **RECEIVER drops packets (`crc16` mismatch):** Check ground return between SENDER and RECEIVER headers and verify RECEIVER `SPI0` is configured for Slave Mode 0 (`CPOL = 0, CPHA = 0`).
* **Yellow Watchdog banner on PuTTY connect:** A prior command or fault stalled Core 0 for `> 10 s`; inspect the last command in history (`Up Arrow`) and check `status -mc`.

# BME463 SENDER Hardware & Interface Description

**Target MCU:** Raspberry Pi Pico 2 (`RP2350`, Dual Arm Cortex-M33 @ 150 MHz, 520 KB SRAM, 4 MB QSPI Flash)  
**Role:** Signal Generator, PhysioNet Streamer, & Ground-Truth Annotator (`MCU1 / SENDER`)

---

## 1. System Block Diagram

```mermaid
flowchart LR
    PC["Host PC (PuTTY / CoolTerm)"] <-->|"USB CDC Serial"| PICO1["SENDER Pico 2 (RP2350)"]
    SD["microSD Card (FAT32 / exFAT)"] <-->|"SPI1 @ 12.5 MHz (GP12..15)"| PICO1
    EEP["CAT24C256 32 KB EEPROM (0x50)"] <-->|"I2C1 @ 400 kHz + WP (GP5..7)"| PICO1
    PICO1 -->|"I2C0 @ 400 kHz + LDACn (GP10, GP16..17)"| DAC["MCP4728T Quad 12-Bit DAC (Vref = 3.3 V)"]
    DAC -->|"Ch A..D (0..3.3 V)"| SCOPE["Oscilloscope / Analog Test Points"]
    PICO1 -->|"SPI0 Master Mode 0 @ 4 MHz (GP18..21)"| PICO2["RECEIVER Pico 2 (Student DSP Target)"]
    PICO1 -->|"GP0, GP2, GP4, GP25"| LEDS["Status & Fault LEDs"]
```

---

## 2. RP2350 GPIO Pin Allocation (`bme463_hw.h`)

All board-level pin assignments are centralized in [`drivers/bme463_hw.h`](../drivers/bme463_hw.h) and [`drivers/hw_config.c`](../drivers/hw_config.c).

| GPIO | RP2350 Peripheral | Direction | Polarity | Connected Component / Net | Status |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `GP0` | SIO Output | Out | **Active-Low** | Discrete Red Error LED (`ERR_N`) | Reserved (Stubbed) |
| `GP2` | SIO Output | Out | Active-High | Discrete Green Status LED 0 (`STAT0`) | Reserved (Stubbed) |
| `GP4` | SIO Output | Out | Active-High | Discrete Green Status LED 1 (`STAT1`, off) | Reserved (Stubbed) |
| `GP5` | SIO Output | Out | Active-High | `CAT24C256` Write Protect (`WP`) | Reserved (Stubbed) |
| `GP6` | `I2C1 SDA` | Bi-Dir | Open-Drain | `CAT24C256` Serial Data (`0x50`) | Reserved (Mocked) |
| `GP7` | `I2C1 SCL` | Out | Open-Drain | `CAT24C256` Serial Clock (`400 kHz`) | Reserved (Mocked) |
| `GP10` | SIO Output | Out | **Active-Low** | `MCP4728T` Synchronous Latch (`LDACn`) | **Implemented** |
| `GP11` | SIO Input | In | Active-Low | microSD Socket Card Detect (`CD`) | Reserved (Disabled) |
| `GP12` | `SPI1 RX` (`MISO`) | In | Push-Pull | microSD `DAT0 / MISO` (pull-up required) | **Implemented** |
| `GP13` | SIO Output (`CSn`) | Out | **Active-Low** | microSD `DAT3 / CS` | **Implemented** |
| `GP14` | `SPI1 SCK` | Out | Push-Pull | microSD `CLK / SCLK` (`12.5 MHz`) | **Implemented** |
| `GP15` | `SPI1 TX` (`MOSI`) | Out | Push-Pull | microSD `CMD / MOSI` | **Implemented** |
| `GP16` | `I2C0 SDA` | Bi-Dir | Open-Drain | `MCP4728T` Serial Data (`0x60`) | **Implemented** |
| `GP17` | `I2C0 SCL` | Out | Open-Drain | `MCP4728T` Serial Clock (`400 kHz`) | **Implemented** |
| `GP18` | `SPI0 SCK` / PIO | Out | Push-Pull | To RECEIVER Pico `SPI SCK` (`4.0 MHz`) | Reserved (Stubbed) |
| `GP19` | `SPI0 TX` / PIO | Out | Push-Pull | To RECEIVER Pico `SPI MOSI` | Reserved (Stubbed) |
| `GP20` | `SPI0 RX` / PIO | In | Push-Pull | From RECEIVER Pico `SPI MISO` | Reserved (Stubbed) |
| `GP21` | `SPI0 CSn` / PIO | Out | **Active-Low** | To RECEIVER Pico `SPI CSn` (packet frame) | Reserved (Stubbed) |
| `GP25` | SIO Output | Out | Active-High | Pico 2 On-Board Green LED (FatFs activity) | **Implemented** |

---

## 3. Peripheral Bus Specifications

### 3.1 microSD Storage (`SPI1` — `GP12..GP15`)
* **Controller:** `spi1` driven by DMA-backed `FatFs_SPI` (`12.5 MHz` clock after card initialization).
* **Filesystems Supported:** `FAT32` and `exFAT` with UTF-8 Long File Names (`FF_USE_LFN = 3`).
* **Logical Drive:** Single logical volume `"0:"` (`HW_SD_DRIVE_NAME`).
* **Activity Indicator:** `GP25` is driven high during `sd_spi_select()` and low on `sd_spi_deselect()`.

### 3.2 Inter-Processor Link to RECEIVER Pico (`SPI0` — `GP18..GP21`)
* **Bus Mode:** SPI Master Mode 0 (`CPOL = 0`, `CPHA = 0`), MSB-first per byte, **`4.0 MHz`** bit clock, framed by active-low `GP21` (`CSn`) asserted for the full 28-byte packet.
* **Wire Packet Duration:** `28 bytes = 224 bits` (`7 x 32-bit` words) $\rightarrow$ **`56.0 us`** active burst per sample tick (`5.6%` bus duty cycle at the `1000 SPS` maximum rate, leaving `~944 us` `CSn = HIGH` inter-packet idle time for RECEIVER resynchronization).
* **Byte-Level Wire Layout (`slave_spi_packet_t`, Little-Endian):**

| Byte Offset | Field | C Type | Value / Encoding | Purpose |
| :--- | :--- | :--- | :--- | :--- |
| `0..1` | `sync` | `u16` | `0xA55A` (data) or `0x5047` (`"PG"`, idle ping) | Magic header for mid-stream frame lock / ping |
| `2..3` | `samples[0]` | `i16` | Raw unscaled sample, Box `[A]` | Channel A digital DSP input |
| `4..5` | `samples[1]` | `i16` | Raw unscaled sample, Box `[B]` | Channel B digital DSP input |
| `6..7` | `samples[2]` | `i16` | Raw unscaled sample, Box `[C]` | Channel C digital DSP input |
| `8..9` | `samples[3]` | `i16` | Raw unscaled sample, Box `[D]` | Channel D digital DSP input |
| `10..13` | `ann[0]` | `u32` | 32-bit annotation mask, Box `[A]` | Channel A ground-truth impulse/state bits |
| `14..17` | `ann[1]` | `u32` | 32-bit annotation mask, Box `[B]` | Channel B ground-truth impulse/state bits |
| `18..21` | `ann[2]` | `u32` | 32-bit annotation mask, Box `[C]` | Channel C ground-truth impulse/state bits |
| `22..25` | `ann[3]` | `u32` | 32-bit annotation mask, Box `[D]` | Channel D ground-truth impulse/state bits |
| `26..27` | `crc16` | `u16` | CRC-16/CCITT-FALSE (`0x1021`, seed `0xFFFF`) | Integrity check over bytes `0..25` (`26 B`) |

> [!TIP]
> **Mid-Stream RECEIVER Reset & Single-Pass Capture:**
> * **Frame Integrity:** If a student resets their RECEIVER Pico while the SENDER is streaming, the RECEIVER waits for `CSn` (`GP21`) falling edge, reads 28 bytes, verifies `pkt.sync == 0xA55A` and `slave_spi_crc16(&pkt, 26) == pkt.crc16`, and discards any partial first frame.
> * **Exact Loop Window Capture (`ANN_BIT_LOOP_START`, Bit `31` = `0x80000000`):** In PhysioNet mode, `Bit 31` is broadcast across all 4 `ann[0..3]` masks on the first sample of Pass 1 and on the first sample of every subsequent loop wrap-around, allowing the RECEIVER to start recording on the first `ANN_BIT_LOOP_START` pulse and stop cleanly on the next.

### 3.3 Quad 12-Bit Analog Output (`MCP4728T` on `I2C0` — `GP10, GP16..GP17`)
* **I2C Address, Speed, & Bounded Timeout:** 7-bit address `0x60`, `400 kHz` Fast Mode (`I2C0`) with a bounded `600 us` per-transaction timeout (`i2c_write_timeout_us`) so a disconnected bus never stalls Core 0 or Core 1.
* **Volatile Reference & Self-Healing Init:** At boot (and automatically upon bus recovery if the DAC powers up after the MCU), the driver issues volatile `Write Vref` (`0x80` $\rightarrow$ `Vref = Vdd` for Ch A..D) and volatile `Write Gain` (`0xC0` $\rightarrow$ `Gain = 1x` for Ch A..D) without writing to the DAC's internal EEPROM, then parks all 4 channels at `2048` (`1.650 V`). This gives `4096` codes (`0..4095`) at **`0.8057 mV / LSB`**:
  $$V_{\text{out}}(c) = 3.300\text{ V} \times \frac{\text{clamp}_{[0,\,4095]}(c)}{4096}$$
* **Universal Raw-to-DAC Scaling (Core 1 `stream_scale_to_dac12`):**
  $$c_{\text{DAC}} = \text{clamp}_{[0,\,4095]}\!\left(2048 + \left\lfloor\frac{(\text{sample} - \text{adc\_zero}) \times 2048}{2^{\text{adc\_res} - 1}}\right\rfloor\right)$$
  * Synthetic `wavegen` / `ecgsim` and empty boxes use `adc_zero = 2048, adc_res = 12`, mapping `[0..4095]` 1:1 with mid-scale `2048` (`1.650 V`).
  * PhysioNet signals use each channel's `.hea` `adc_zero` and `adc_res` (`8..16` bits), centering baseline at `1.650 V` and saturating cleanly at `0` (`0.000 V`) and `4095` (`3.299 V`) without integer wrap-around.
* **`<= 100 us` SPI-to-DAC Synchronization Protocol (`LDACn` Pre-Load):**
  1. Because a 9-byte `MCP4728T` Fast-Write (`1` address byte + `8` payload bytes) takes `~210 us` at `400 kHz`, Core 1 holds `LDACn` (`GP10`) **HIGH** and writes all 4 DAC input registers over `I2C0` *before* starting the `SPI0` packet (DAC analog outputs remain latched at sample $n - 1$).
  2. Core 1 transmits the 28-byte `SPI0` packet (`56 us` at `4 MHz`).
  3. Immediately upon `SPI0 CSn` rising edge, Core 1 pulses `LDACn` (`GP10`) **LOW** for `1 us` (`>= 100 ns` `t_LDAC` minimum), updating all 4 analog channels simultaneously within **`< 5 us`** of digital packet completion.

### 3.4 Command History EEPROM (`CAT24C256` on `I2C1` — `GP5..GP7`)
* **Geometry & Endurance:** `32,768 B` organized as **`512 pages x 64 bytes/page`**, `1,000,000` program/erase cycles per page (`5.12 x 10^8` total circular command write budget).
* **7-Bit I2C Address & Write Protect:** `0x50` on `I2C1` (`400 kHz`); `GP5` drives `WP` **HIGH** during idle/read to block accidental brown-out writes, and pulls `WP` **LOW** only during a 64-byte page write (`<= 5 ms` self-timed write cycle).
* **Page Layout (`HistorySlot`, 64 B packed):**
  * Bytes `0..3`: `u32 seq` (monotonic 1-based write counter; `max(seq)` equals lifetime page writes).
  * Bytes `4..61`: `char cmd[58]` (`<= 57` ASCII characters + `'\0'`).
  * Bytes `62..63`: `u16 crc` (CRC-16/CCITT-FALSE `0x1021`, seed `0xFFFF` over bytes `0..61`).

---

## 4. Discrete LED Indicator Truth Table (`SRS-SYS-01`)

| Pin | Color / Label | Electrical | Normal Idle (CLI Open) | Active Playback (`play`) | Non-CLI Fault States |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `GP25` | On-Board Green | Active-High | `OFF` (pulses on `ls`/`recinfo`) | Pulses on SD sector reads (`RECORD` mode) | N/A |
| `GP2` | `STAT0` Green | Active-High | `OFF` | **Blinks at `0.5 Hz`** (`1 s ON / 1 s OFF`) | `OFF` when stopped |
| `GP4` | `STAT1` Green | Active-High | `OFF` (Reserved) | `OFF` (Reserved) | `OFF` (Reserved) |
| `GP0` | `ERR_N` Red | **Active-Low** | `OFF` (`GP0 = HIGH`, incl. pre-connect boot) | `OFF` while USB CLI connected | **Blinks `2 Hz`** if USB CLI disconnects *after* connecting; **Solid Red** on fatal init fault |

*(All recoverable warnings/faults—such as FIFO underruns, EEPROM CRC corruption, Nyquist aliasing, or prior watchdog resets—are reported directly through the CLI and `status -pmc`.)*

---

## 5. Hardware Bring-Up & Debugging Checklist

1. **Power & USB CDC Enumeration:** Connect Pico 2 USB; verify `COMx` enumerates and PuTTY (`115200 8N1`, VT100) displays `> `. Run `status -mc` to confirm `[MSPLIM: ON]` on both cores and `100.0000%` mock/blank EEPROM health.
2. **microSD `SPI1` Verification (`GP12..15`):** Insert FAT32/exFAT card, run `mount`, `ls`, and `recinfo -n 4 mitbih/100`. If `mount` fails with `FR_DISK_ERR`, probe `GP13` (`CSn`) and `GP14` (`SCK`) and verify `10 kOhm` pull-up on `GP12` (`MISO`).
3. **`CAT24C256` `I2C1` Verification (`GP5..7`):** Check `3.3 V` pull-ups (`2.2–4.7 kOhm`) on `GP6/GP7`. Confirm `0x50` ACK on `I2C1`, enter 3 CLI commands, power-cycle, and run `status -c` to verify `Cached Pages: 3 / 512` and `Corrupt Pages: 0`.
4. **`MCP4728T` `I2C0` + `LDACn` Verification (`GP10, GP16..17`):** Run `wavegen -b A,B,C,D -A 100 -F 10 sine` and `play -F 1000`. Measure `0.00–3.30 V` 10 Hz sine on DAC `VOUTA..D` and verify static midpoint (`clearsig -a`, `clearnoise -a`, `play`) measures `1.650 V +/- 15 mV`.
5. **`SPI0`-to-`LDACn` Sync & Jitter Check (`GP10, GP18..21`):** Trigger a mixed-signal oscilloscope on `GP21` (`SPI0 CSn`) rising edge while streaming at `1000 SPS`:
   * Verify `GP21` rising-edge period is `1.000 ms +/- 50 us` (`SRS-RT-03`).
   * Verify `GP10` (`LDACn`) falling edge occurs `< 100 us` (target `< 5 us`) after `GP21` rises (`SRS-IF-04`).

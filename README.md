# RP2040-Zero 3-Channel High-Side PWM Light Controller

Complete KiCad 8 schematic, visual diagram, Bill of Materials (BOM), and hardware design notes for a 12V DC 3-channel PWM light dimmer built around a **Waveshare RP2040-Zero**, an **L7805** 5V regulator, and three **AO21357 (AOD21357)** 30V P-Channel MOSFETs.

![Schematic Preview](schematic.png)

## Repository Files

| File | Description |
| :--- | :--- |
| [`light-controller.kicad_pro`](light-controller.kicad_pro) | KiCad 8 project file |
| [`light-controller.kicad_sch`](light-controller.kicad_sch) | Complete KiCad 8 schematic with embedded symbols & footprints |
| [`schematic.svg`](schematic.svg) / [`schematic.png`](schematic.png) | Vector & high-resolution PNG exports synchronized from the schematic |
| [`BOM.csv`](BOM.csv) | Complete Bill of Materials with MPNs and KiCad footprints |
| [`scripts/generate_schematic.py`](scripts/generate_schematic.py) | Single-source schematic generator, SVG exporter, and automated ERC netlist verifier |
| [`firmware/`](firmware/) | PlatformIO (Arduino-Pico / C++) firmware for Waveshare RP2040-Zero + host unit tests |

---

## Hardware Architecture

### 1. Power Supply (`12V DC -> L7805 -> 5V -> RP2040-Zero`)
- **Input Protection (`J1`, `F1`, `D1`, `C1`, `C2`)**: Main 12V DC enters via a 5.08 mm screw terminal (`J1`) through a `15A` automotive ATO blade fuse (`F1`, size to match your total 3-channel lighting load). `D1` (`SMBJ15A`) clamps voltage transients, while `C1` (`470 µF / 25V` low-ESR) and `C2` (`100 nF`) supply local PWM ripple currents.
- **5V Regulation (`D2`, `D3`, `U2`, `C3`–`C5`)**: `D2` (`1N4007`) protects the logic rail against accidental input reverse polarity. `U2` (`L7805CV`) regulates ~11.3V down to `+5V_REG` with datasheet stability capacitors (`C3 = 330 nF`, `C4 = 100 nF`, `C5 = 10 µF`) and an output-to-input reverse discharge diode (`D3 = 1N4007`). At ~50 mA total logic draw, `U2` dissipates only **~0.32 W** (~16 °C rise in TO-220, no heatsink required).
- **USB-C Backfeed Protection (`D4 = SS14`)**: On the Waveshare RP2040-Zero, the `5V` header pin is tied directly to USB-C `VBUS` with **no onboard blocking diode**. `D4` (`SS14` Schottky, `Vf ≈ 0.35V`) blocks USB 5V from backfeeding `U2` when plugged into a computer and feeds `~4.65V` (`+5V_MCU`) to Pin 1 (`5V`), leaving >1.1V headroom for the RP2040-Zero's onboard 3.3V LDO.

### 2. Three High-Side PWM Output Stages (`MMBT4401` NPN + `AOD21357` P-Channel MOSFET)
The **21357** family from Alpha & Omega Semiconductor (`AOD21357` TO-252 / `AOI21357` TO-251A) is a **30V, 70A, 8 mΩ P-Channel MOSFET** (`V_GS(max) = ±25V`, `Q_g ≈ 50 nC` @ −10V). Because it switches `+12V` on the **high side** (Source to `+12V`, Drain to `OUT_CHn+`, lamp returns to `GND`), a 3.3V RP2040 GPIO drives it via a simple inverting NPN transistor stage (`Q11`/`Q12`, `Q21`/`Q22`, `Q31`/`Q32`):

1. **NPN High-Side Gate Driver (`R_pd = 10 kΩ`, `R_b = 1 kΩ`, `MMBT4401` NPN, `R_pu = 1 kΩ 0.25W`, `R_g = 100 Ω`)**:
   - **Active-HIGH Logic**: When `PWM_CHn = HIGH` (`3.3V`), `R_b` feeds ~2.6 mA into `MMBT4401`, saturating its collector to ~0.1V and pulling the `AOD21357` gate low through `R_g` (`100 Ω`, limiting peak turn-on surge to ~120 mA) -> `V_GS ≈ −11.9V` (`R_DS(on) ≤ 8 mΩ`, **Light ON**).
   - **Boot-Safe OFF**: When `PWM_CHn = LOW` or Hi-Z during reset/boot, `R_pd` (`10 kΩ`) keeps the NPN strictly OFF, and `R_pu` (`1 kΩ`, 0.25W / 1206, dissipates 0.144 W max at 100% duty) pulls the `AOD21357` gate cleanly to `+12V` (`V_GS = 0V`, **Light OFF**).
   - **PWM Frequency**: With `Q_g ≈ 50 nC` and a `1 kΩ` pull-up, turn-off time is ~5.5 µs. Running PWM at **500 Hz – 2 kHz** avoids visible flicker while keeping MOSFET switching loss minimal (~0.28–0.37 W total at 5A continuous).
2. **Inductive Flyback Protection (`D101`, `D201`, `D301 = SS34`)**: 3A 40V Schottky freewheeling diode (Cathode to `OUT_CHn+`, Anode to `GND`) clamps negative inductive spikes caused by long lighting wire runs.

### 3. User Controls (3 × Rotary Encoder + Push Switch + 3 × External On/Off Switch)
Each circuit has:
- One **EC11E** rotary encoder with integrated momentary push-button (`SW1`–`SW3`)
- One 2-pin connector (`J2`–`J4`) for an external dry-contact **SPST on/off toggle or wall switch** wired to `GND`

Every input line passes through an RC hardware debounce and ESD-limiting network (`10 kΩ` pull-up to `+3V3` → `1 kΩ` series resistor → filter cap to `GND`: `10 nF` on fast encoder `A`/`B` lines, `100 nF` on push-button and toggle switch lines).

---

## RP2040-Zero Pinout Assignment

All 15 required signals fit on the outer castellated pins (1–23, anticlockwise from top-left USB-C). Underside pads (`GP17`–`GP25`) are unused, and `GP12`–`GP15` plus `GP29` (`ADC3`) remain free.

| Circuit | Signal | RP2040 GPIO | Physical Pin | Peripheral / Notes |
| :--- | :--- | :--- | :---: | :--- |
| **Power** | `+5V_MCU` | `5V` | 1 | Regulated 5V via `D4` (`SS14`) |
| **Power** | `GND` | `GND` | 2 | Common system ground |
| **Power** | `+3V3` | `3V3` | 3 | Onboard 3.3V LDO output (feeds input pull-ups) |
| **CH1** | `ENC1_A` | `GP0` | 23 | Consecutive pair (`GP0`/`GP1`) for PIO quadrature |
| **CH1** | `ENC1_B` | `GP1` | 22 | Active-LOW w/ `10k/1k/10nF` RC filter |
| **CH1** | `ENC1_SW` | `GP2` | 21 | Encoder push-button (active-LOW, `100nF` filter) |
| **CH1** | `SW1_IN` | `GP3` | 20 | External on/off switch (dry contact to GND) |
| **CH1** | `PWM_CH1` | `GP26` | 7 | `PWM5A` — Active-HIGH NPN gate drive |
| **CH2** | `ENC2_A` | `GP4` | 19 | Consecutive pair (`GP4`/`GP5`) for PIO quadrature |
| **CH2** | `ENC2_B` | `GP5` | 18 | Active-LOW w/ `10k/1k/10nF` RC filter |
| **CH2** | `ENC2_SW` | `GP6` | 17 | Encoder push-button (active-LOW, `100nF` filter) |
| **CH2** | `SW2_IN` | `GP7` | 16 | External on/off switch (dry contact to GND) |
| **CH2** | `PWM_CH2` | `GP27` | 6 | `PWM5B` — Active-HIGH NPN gate drive |
| **CH3** | `ENC3_A` | `GP8` | 15 | Consecutive pair (`GP8`/`GP9`) for PIO quadrature |
| **CH3** | `ENC3_B` | `GP9` | 14 | Active-LOW w/ `10k/1k/10nF` RC filter |
| **CH3** | `ENC3_SW` | `GP10` | 13 | Encoder push-button (active-LOW, `100nF` filter) |
| **CH3** | `SW3_IN` | `GP11` | 12 | External on/off switch (dry contact to GND) |
| **CH3** | `PWM_CH3` | `GP28` | 5 | `PWM6A` — Active-HIGH NPN gate drive |
| **Spare** | `NC` | `GP12–GP15`, `GP29` | 11–8, 4 | Unconnected (spare GPIOs / `ADC3`) |

---

## Firmware Behavior Specification

For each independent light circuit `i ∈ {1, 2, 3}` maintaining `{ is_on: bool, brightness: float ∈ [MIN_LEVEL, 1.0] }`:

1. **Brightness Control (`ENCi_A`, `ENCi_B`)**:
   - Decode quadrature steps (using RP2040 PIO or edge interrupts).
   - Increment/decrement `brightness` clamped between `MIN_LEVEL` (e.g., `0.02` for minimum visible glow) and `1.0` (100% max).
   - Apply gamma correction (`duty = pow(brightness, 2.2)`) before writing to the 12–16 bit PWM register so rotation feels perceptually smooth from low to max.
2. **Dual On/Off Toggle (3-Way Switch Logic)**:
   - **Encoder Push-Button (`ENCi_SW`)**: Toggle `is_on = !is_on` on **falling edge** (button press) after ~30 ms software debounce.
   - **External On/Off Switch (`SWi_IN`)**: Sample initial switch state at boot (do not trigger on boot). Thereafter, toggle `is_on = !is_on` on **BOTH rising and falling edges** (any position change) after ~50 ms software debounce.
3. **PWM Output (`PWM_CHi`)**:
   - When `is_on == false`: drive `0%` duty cycle (`LOW`).
   - When `is_on == true`: drive `gamma(brightness)` duty cycle at `500 Hz – 2 kHz`.

---

## Through-Hole Substitutions (Breadboard / Perfboard Builds)

If prototyping without SMD soldering, every active SMD part has a drop-in through-hole equivalent with identical circuit behavior (double-check pinout before soldering):

| Schematic SMD Part | Through-Hole Equivalent |
| :--- | :--- |
| `AOD21357` (TO-252) | `AOI21357` (TO-251A / IPAK) |
| `MMBT4401` (SOT-23) | `2N4401`, `2N3904`, or `2N2222A` (TO-92) |
| `SS14` (SMA) / `SS34` (SMC) | `1N5819` (1A) / `1N5822` (3A) (DO-41 / DO-201AD) |
| `SMBJ15A` (SMB) | `1.5KE15A` or `P6KE15A` (DO-15) |

---

## Firmware (`firmware/`)

The RP2040-Zero firmware is a PlatformIO C++ project (`earlephilhower/arduino-pico`) located in [`firmware/`](firmware/):

- [`firmware/platformio.ini`](firmware/platformio.ini) — Targets `waveshare_rp2040_zero` (`60 MHz` low-power clock) and `native` (Unity host tests)
- [`firmware/include/config.h`](firmware/include/config.h) — Pinout (`GP0–GP11`, `GP26–GP28`), 1 kHz PWM, gamma 2.2, debounce, fade, dormant sleep, and flash-save settings
- [`firmware/lib/light_ctrl/`](firmware/lib/light_ctrl/) — Hardware-independent Gray-code quadrature decoder, wrap-safe debouncers, channel controller, gamma LUT, clock-independent PWM scaling, idle power tracker, and CRC-8 flash store scheduler
- [`firmware/src/main.cpp`](firmware/src/main.cpp) — RP2040 hardware PWM with idle slice gating, GPIO edge wake + `__wfi()` light sleep, standalone `xosc_dormant()` deep sleep, EEPROM persistence, and non-blocking USB-CDC serial logs
- [`firmware/test/test_light_ctrl/test_main.cpp`](firmware/test/test_light_ctrl/test_main.cpp) — Native C++ unit tests

### Build, Test & Flash

```bash
cd firmware

# Run host unit tests
pio test -e native

# Build Waveshare RP2040-Zero firmware (.uf2 / .elf)
pio run -e waveshare_rp2040_zero

# Flash to RP2040-Zero (hold BOOT while plugging USB-C, or use auto-reset)
pio run -e waveshare_rp2040_zero -t upload
```

> **Note:** Remember to disconnect external 12V power or rely on `D4` (`SS14`) backfeed protection when flashing over USB-C. You can also drag-and-drop `firmware/.pio/build/waveshare_rp2040_zero/firmware.uf2` directly onto the `RPI-RP2` USB drive.

---

## Regenerating & Running ERC Verification

```bash
python3 scripts/generate_schematic.py
rsvg-convert -w 3600 -o schematic.png schematic.svg
```

<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

**Kitchen e-ink 7-segment display** (`tt_um_pcider_eink_kitchen`) drives a 1.54" 200x200 black-and-white e-paper panel with an **SSD1681** controller directly over 4-wire SPI with **no framebuffer**. Every pixel is computed on the fly while streaming 5,000 bytes (`0x24` write B/W RAM) to the display at 2.5 MHz (SPI mode 0, MSB first, `clk / 4` from a 10 MHz system clock).

![Simulated panel after typing EGGS](eggs.png)

*The 200x200 panel as drawn in simulation after typing E, G, G, S.*

### Display layout

- **200x200 pixels** (25 bytes per row, MSB = leftmost pixel, `1` = white, `0` = black).
- **2 px black border** around all four edges (`x <= 1`, `x >= 198`, `y <= 1`, `y >= 198`) to confirm the panel was written.
- **4 large 7-segment character slots** (`40 x 96 px` each, stride 48 px): slot `i` starts at `x = 8 + 48*i`, `y = 52`. Unsupported ASCII characters light a `6 x 6 px` error dot at local `x = 41..46, y = 90..95`.
- **Colon** in `TIMER` mode between slots 1 and 2 (`x = 97..102`, `y = 72..79` and `y = 116..123`).

### Operating modes

- **After reset**: The 4-character text buffer initializes to spaces (`"    "`) and draws one blank framed screen.
- **TEXT mode (`ui[7] = 1`)**: Each debounced rising edge of `KEY` (`uio[2]`, 20 ms debounce) shifts the 4-character buffer left by one slot, appends the 7-bit ASCII code on `ui[6:0]`, and triggers a redraw.
- **TIMER mode (`ui[7] = 0`)**: A debounced `KEY` press loads `MM = ui[5:0]` (`0` maps to `1` minute) and `SS = 00`, starts counting down once per second, and displays `MM:SS` with the colon. The panel redraws on start, every time seconds is a multiple of 10 (`:50`, `:40`, `:30`, `:20`, `:10`), and at `00:00`. At `00:00` the timer stops, asserts `ALARM` (`uo[2] = 1`), drives a ~2 kHz square wave on `BUZZER` (`uo[0]`), and redraws `"donE"`. Pressing `KEY` silences the alarm immediately; it also stops automatically after 60 s.
- **Queued redraws & deep sleep**: Each redraw pulses `RSTB` low for 10 ms, waits 10 ms and `BUSY = 0` (with a 5 s timeout so the chip never hangs if no panel is connected), runs the full SSD1681 init + `0x24` pixel stream + `0x22 F7` / `0x20` OTP refresh, waits for `BUSY = 0`, and puts the panel into deep sleep (`0x10 0x01`). Any redraw requested while an update is in progress is latched and executed right after the current update finishes.
- **CTF lock**: Entering a hidden 5-character code in `TEXT` mode unlocks a hidden 4-character message on the display and sets `uo[4]` high until reset. The lock compares the last 5 characters typed (the 4-character display buffer plus one older character register, all reset to spaces), so the panel only ever shows the last 4 characters of the code, and earlier characters typed before the code do not matter.

## Pinout

| Pin | Signal | Direction | Description |
| --- | --- | --- | --- |
| `ui[6:0]` | `DATA[6:0]` | Input | 7-bit ASCII code (`TEXT` mode) or `ui[5:0]` minutes `0..63` (`TIMER` mode) |
| `ui[7]` | `MODE` | Input | `1` = `TEXT` mode, `0` = `TIMER` mode |
| `uo[0]` | `BUZZER` | Output | ~2 kHz square wave while alarm is active, else `0` |
| `uo[1]` | `TIMER_RUN` | Output | `1` while countdown timer is running |
| `uo[2]` | `ALARM` | Output | `1` while alarm is active (timer reached `00:00`) |
| `uo[3]` | `PANEL_BUSY` | Output | `1` while a panel redraw sequence is in progress |
| `uo[4]` | `LOCK_STATUS` | Output | Lock status (part of a CTF challenge) |
| `uo[7:5]` | | Output | Unused, tied to `0` |
| `uio[0]` | `ECS` | Output | Panel SPI chip select (active low) |
| `uio[1]` | `MOSI` | Output | SPI MOSI (MSB first, mode 0) |
| `uio[2]` | `KEY` | Input | Enter / Start / Silence alarm button (active high, 20 ms debounced) |
| `uio[3]` | `SCK` | Output | SPI clock (`clk / 4`, 2.5 MHz at 10 MHz clock) |
| `uio[4]` | `SRCS` | Output | SRAM chip select, held high (`1`) to deselect SRAM on Adafruit breakouts |
| `uio[5]` | `RSTB` | Output | Panel hardware reset (active low) |
| `uio[6]` | `BUSY` | Input | Panel busy status (`1` = busy, `0` = ready) |
| `uio[7]` | `D/C` | Output | Panel data/command select (`0` = command, `1` = data) |

`uio_oe` is fixed at `8'b1011_1011` (compatible with the `tt_um_rte_eink_driver` PMOD wiring).

## External hardware

### Wiring to the Tiny Tapeout demo board bidirectional PMOD (`uio`)

The `uio[7:0]` header on the Tiny Tapeout demo board uses a standard 12-pin double-row PMOD (pins 1–4 = `uio[0:3]`, pins 7–10 = `uio[4:7]`, pins 5/11 = `GND`, pins 6/12 = `3V3`).

| TT PMOD Pin | TT Signal | Waveshare 1.54" V2 Module | Adafruit 1.54" Mono Breakout (4196 / 4868) | Notes |
| --- | --- | --- | --- | --- |
| 1 | `uio[0]` (`ECS`) | `CS` | `ECS` | Active-low display CS |
| 2 | `uio[1]` (`MOSI`) | `DIN` | `MOSI` | SPI data in |
| 3 | `uio[2]` (`KEY`) | *(not connected)* | *(not connected)* | Wire to momentary button to `3V3` with 10 kOhm pull-down to `GND` |
| 4 | `uio[3]` (`SCK`) | `CLK` | `SCK` | SPI clock (2.5 MHz) |
| 5 / 11 | `GND` | `GND` | `GND` | Common ground |
| 6 / 12 | `3V3` | `VCC` | `VIN` / `3Vo` | 3.3 V supply |
| 7 | `uio[4]` (`SRCS`) | *(not connected)* | `SRCS` | Held high to keep onboard SRAM deselected |
| 8 | `uio[5]` (`RSTB`) | `RST` | `RST` | Active-low hardware reset |
| 9 | `uio[6]` (`BUSY`) | `BUSY` | `BUSY` | High while panel is resetting/refreshing |
| 10 | `uio[7]` (`D/C`) | `DC` | `D/C` | `0` = command, `1` = data |

Connect a passive piezo buzzer (or small piezo transducer via a ~100 Ohm series resistor) between `uo[0]` and `GND` for the 2 kHz alarm tone.

## How to test

### Hardware test (Tiny Tapeout demo board)

1. Set the board clock to **10 MHz** and wire the 1.54" SSD1681 panel and `KEY` pushbutton as shown above.
2. Release reset (`rst_n = 1`): `uo[3]` (`PANEL_BUSY`) goes high while the panel clears to a blank white screen with a 2 px black border.
3. **TEXT mode**: Set `ui[7] = 1`. Put ASCII codes on `ui[6:0]` (for example `'E'` = `0x45`, `'G'` = `0x47`, `'G'` = `0x47`, `'S'` = `0x53`) and press `KEY` after each code. The display shifts left and draws `"EGGS"`.
4. **TIMER mode**: Set `ui[7] = 0` and `ui[5:0] = 1` (1 minute), then press `KEY`. `uo[1]` (`TIMER_RUN`) goes high and the panel displays `01:00`, updating every 10 seconds (`00:50` down to `00:10`). At `00:00`, `uo[1]` drops, `uo[2]` (`ALARM`) goes high, the piezo buzzer sounds on `uo[0]`, and the panel draws `"donE"`. Press `KEY` to silence the alarm.

### Simulation tests

- **Full SSD1681 panel model & image capture**: run `bash test/run_eink.sh` from the repository root. This simulates reset, `"EGGS"` in `TEXT` mode, two wrong 5-character codes (wrong last character; wrong first character with the last 4 correct) that must stay locked, the correct code typed after other characters (must unlock, show the hidden word and set `uo[4]`), a 1-minute countdown (`01:00` through `"donE"`) + alarm/buzzer check + `KEY` silence in `TIMER` mode, checks all SSD1681 protocol rules, and writes viewable frames to `test/out/frame_<n>.pbm` and `test/out/frame_<n>.png`.
- **Cocotb testbench**: run `make -C test` (used by `.github/workflows/test.yaml`).

## Silicon art in Metal4

The layout carries the outline of the Tamafopchi badge (a fox head with ears, a tail and a round screen), about 150 um tall, drawn in Metal4 after place and route. A few more drawings are hidden in the layout for reverse engineers to find; they are part of the CTF. All art is floating metal placed only where it keeps the GF180 spacing from every routed Metal4 wire, via and power stripe, so routing and timing are untouched; where the outline would cross a wire it is broken. The project is therefore submitted as a custom GDS (`gds/`, `lef/`, `gl/` from the same build, `.github/workflows/gds.yaml` uses `tt-gds-action/custom_gds`).

Checked before submission: Tiny Tapeout precheck 13/13 on the final GDS (including the full KLayout GF180 DRC), and LVS extracted from the final GDS (not the DEF) against the powered netlist: circuits match uniquely.

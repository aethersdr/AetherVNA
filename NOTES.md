# LiteVNA AI firmware port: working notes

Goal: API-driven, open firmware for the bench LiteVNA 64, so every reading,
setting and identity comes over USB (the stock firmware shows its build only on
screen). Clean-room: written from public datasheets and reference manuals, our
own probe firmware, and the licensed parts of the open NanoVNA V2 firmware.

## Decisions (maintainer, 2026-11-10)

- **Port only.** No source request to Zeenko or DiSlord.
- **V2 firmware as the model, core rewritten.** The open NanoVNA V2 firmware
  (github.com/nanovna-v2/NanoVNA2-firmware, d9c768b) is read as a reference.
  Its licensed files may be used: `main2.cpp` and `bootloader/bootloader.cpp`
  (LGPL-3.0-or-later), `ui.cpp`, `ili9341.cpp` and the fonts (GPL), `fft.*` and
  `xpt2046.*` (MIT). The other 45 files, including the measurement core,
  synthesizer and board code, carry no licence and are **not copied**; nor is
  `mculib` (no licence). Synthesizer and switch programming come from the chip
  datasheets.
- **Hardware discovery only through our own probe firmware**, inputs-only first.
  Not opening the case, not observing the stock firmware's signals, not reading
  register state the closed bootloader or firmware leave behind, never
  disassembling the stock image (Principle IV).
- **External chips are read only from their own power-on state.** The
  MS5351M, MAX2871 and others keep their registers across an MCU reset, so
  after stock has run they hold stock's configuration. Before reading one, the
  unit is power-cycled with our probe installed, so stock never runs first.
  (A first MS5351M read on 2026-11-10 was taken after stock had run; it was
  discarded unrecorded.)
- After each session the stock image is restored (`~/bench-firmware/litevna/`)
  and the thru check rerun: stock v1.4.10 read 0 dB ±0.014 dB to 3 GHz after
  calibration; that is the acceptance bar for the port.

## Decisions (maintainer, 2026-12-14)

- **Human workflows, reimplemented clean-room from NanoVNA-DipStick's UX.** We
  are bringing DipStick's approachable handheld-analyzer screens (Antenna Check
  first) to AetherVNA, but **keeping the firmware agent-centric**: every workflow
  is a full-screen readout *and* a parseable console verb, so nothing is
  screen-only. DipStick (github.com/HamRadioDude/NanoVNA-DipStick, GPL-3) is a
  NanoVNA-D fork for STM32F303; its C does not run on our AT32F403A / display
  stack. We reproduce the **design** (screens, tasks, ratings, the
  lengthen/shorten hint, the band-plan-by-ITU-region idea) on our own engine and
  write our own code. No source is copied — the clean-room, V2-as-model
  provenance above is unchanged; DipStick and its lineage (DiSlord, edy555) are
  credited in README and on the About screen as the design inspiration.
- **Stage 26 (Antenna Check), 2026-12-14:** `fw/antcheck.c` (hardware-free
  SWR / rating / 2:1-bandwidth / dip / hint math, with a host test
  `fw/test/antcheck_test.c`), `fw/bandplan.c` (band presets + per-mode target
  segments, seeded with Region-2 values — **to be checked on the bench**), and
  the `MODE_ANTCHECK` screen + `antcheck`/`band`/`region` console verbs in
  `fw/ui.c`. Host-tested (`antcheck_test.c`, 7 cases) and **bench-proven on the
  LiteVNA 64**: flashed with `aether-fabric/bench/litevna/flash.py`, driven over
  the console across bands/modes/targets, screen captured with `screenshot.py`.
  Two bugs found and fixed on the bench: (1) the console verb reported on stale
  pts before the reconfigured band had swept — now it takes a blocking
  `sweep_once()` first (`ac_sweep_fresh`); (2) a flat <=2:1 load was mislabelled
  "no 2:1 bandwidth" — now distinguished as "<=2:1 across the sweep" (`bw_edge`).
  Band-plan segment frequencies are still a Region-2 seed to review.
- **Stage 27 (Tune Mode), 2026-12-14:** `MODE_TUNE` in `fw/ui.c` — one frequency
  (a 1-point sweep at `tune_freq`), live, with a best-seen SWR mark, plus Z, |Z|,
  return loss, Z phase, Q and the reactance as a series L or C; `tunemode [<MHz>]`
  console verb. The workflows now live under a new `MN_WORK` (ANALYZER) submenu
  (the home menu was full at `MROWS`). Bench-proven on the LiteVNA 64 (console +
  screenshot); the best-seen resets on a frequency change.
- **Flicker fix, 2026-12-14:** the workflow screens cleared the whole display on
  every sweep (a `D_FULL` from `ac_recompute`/`tune_update`), so Tune Mode's fast
  one-point sweep black-flashed. Now the full clear is entry-only; periodic
  updates are `D_GRAPH` and each field repaints over itself (`fline()` clears just
  its own tail); the content area clears only on a view transition.
- **Stage 28 (Cable Check), 2026-12-14:** `MODE_CABLE` in `fw/ui.c` reuses the
  engine's `MS_CABLE` math (far-end open/short, length at VF, Z0, one-way loss)
  behind a full-screen workflow with a coax velocity-factor picker (`fw/coaxtypes.c`;
  the jog cycles it) and a "matched load or no cable" guard (little reflection
  across the band). `cablecheck` / `coax [list|<type>|vf <v>]` console verbs. The
  path, picker, guard and rendering were checked on the LiteVNA 64; a real-coax
  (open/short far end) measurement is a maintainer bench step. A dedicated
  two-step open+short Coax Z0 (Z0 = sqrt(Zopen*Zshort)) is a possible follow-on.
- **Stage 29 (Guided cal wizard), 2026-12-14:** `MODE_CALWIZ` in `fw/ui.c` walks
  OPEN/SHORT/LOAD on port 1 with wrong-standard detection (SHORT must be ~180 deg
  from OPEN; LOAD must reflect far less than OPEN), then a new reflection-only
  solve `cal_solve_osl()` in `fw/vna.c` (the S11 error terms from O/S/L; no thru,
  S21 left pass-through). The engine's full `cal_solve` needs OSLT; antenna cal is
  OSL, hence the new function. `calwiz [open|short|load|done|reset]` console verb.
  **Important: a cal is valid only for the sweep it was taken on** (`same_cfg`), so
  the wizard calibrates the CURRENT sweep; each workflow's band is a different
  sweep, so a per-range cal store with auto-load is a needed follow-on. Flow,
  detection, rendering and console parity bench-proven on the LiteVNA 64 (the same
  ~50 ohm load correctly tripped both wrong-standard warnings); a real OSL cal
  needs physical standards.
- **Stage 30 (Per-range cal store, SD), 2026-12-14:** a cal is valid only for its
  sweep, so each cal is saved to an SD file named by a FNV hash of the range
  (`cal_file_for_sweep` in `fw/ui.c`), via new `sd_save_cal_named()` in `fw/sd.c`
  (the existing `prepare()` forces `AETHER.CAL`, so a named variant was needed).
  Workflows call `cal_autoload()` after each sweep reconfig; the wizard
  `cal_autosave()`s on solve. Added OSL re-solve (`(have&7)==7 -> cal_solve_osl`)
  to BOTH `sd_load_cal` and `store_recall` (they only re-solved full OSLT). A
  `[CAL]` header indicator and `calwiz save`/`recall` verbs. **Bench-proven**:
  calibrate 20m -> auto-save -> `cal reset` -> re-enter antcheck -> "Calibration:
  applied" + `[CAL]`. Gotcha fixed: `calwiz load` was ambiguous (LOAD standard vs
  SD load) -> SD load is now `calwiz recall`. (Test cals were bogus same-load-3x
  and were deleted from the card afterward.)
- **Stage 31 (Coax Z0, two-step), 2026-12-14:** `MODE_COAXZ` in `fw/ui.c` — far-end
  OPEN then SHORT, Z0 = sqrt(Zopen * Zshort), averaged as sqrt(|Zoc||Zsc|) over 16
  samples across the sweep (small `coaxz_zo[16]` buffer, no 2x full-sweep arrays).
  `coaxz [open|short|reset]` verb; sixth item of the ANALYZER menu. Bench-proven
  computation: the ~50 ohm load as both open and short gave **Z0 49.8 ohm** (= sqrt
  50x50); a real two-step needs a cable with an open/short far end. VF-from-length
  is a possible refinement (needs the delay, which MS_CABLE already computes).
- **Stage 32 (Multi-band scan), 2026-12-14:** `MODE_MBAND` in `fw/ui.c` sweeps each
  band of a group (HF: hi<=55 MHz; VHF/UHF: 55 MHz<hi<=500 MHz; all) in turn,
  auto-loading any saved cal per band, and shows a per-band table of best SWR +
  frequency + rating. On-screen the scan is progressive (one band per `ui_background`
  tick); `mbandscan [hf|vhf|all]` does a blocking scan and prints the table. Results
  in a small `mband_r[16]` array (no per-point storage). Bench-proven on the LiteVNA
  64: HF (11 bands) and VHF/UHF (3 bands) tables, SWR trending 1.28->1.01 on the
  ~50 ohm load. Note: 6m (hi 54 MHz) lands in the HF group by the hi<=55 rule.
- **Stage 33 (Portrait UI), 2026-12-14:** the whole display is portrait 320x480,
  ports up. `W`/`H` swapped in `lcd.h`; `madctl = 0x48` (MX+BGR) in `lcd.c`
  (confirmed on the unit: 0x08 was mirrored, +MX fixed it). The main chart UI
  re-bases from the geometry constants (`GX1=320`, `MX=224` -> a 96px right-column
  menu, `DIV_PX=44`/`SR=130`). The 7 ANALYZER workflow screens were re-laid-out for
  portrait in AetherVNA's chrome (white/green/gray, not DipStick yellow; big
  instructional prompts white, amber only for warnings/ratings), via a
  `rating_row()` helper. `host/screenshot.py` now reads the capture dimensions
  from the reply. **Touch needs a one-time TOUCH CAL in portrait** (jog is
  orientation-independent); `tcal_pt` moved to portrait corners. The panel
  primitives only pass coordinates to the controller, so this was a geometry +
  MADCTL change, not a driver rewrite.
- **Stage 34 (Saved-results compare), 2026-12-14:** `MODE_ACOMPARE` in `fw/ui.c`.
  `acsave` downsamples the current Antenna Check SWR to `acsave_swr[128]` (512 B;
  BSS is tight, so no full-trace buffer) + the band; `accompare` takes one fresh
  sweep of that band and draws a portrait SWR chart (1..4, 2:1 line) overlaying
  the saved curve (amber dots) under the live sweep (green), a before/after-trim
  snapshot (hold right re-measures). `acsave` / `accompare` console verbs.
  Bench-proven: on the ~50 ohm load both curves sit at SWR~1 (overlap); a real
  antenna trimmed between save and compare would separate them. One in-RAM slot;
  SD-persisted multiple readings are a follow-on.
- **config save / bootloader quirk (2026-12-14):** `config save` (flash write of
  the config sector) stalled USB enough that the unit reset into the ZeenKo
  bootloader; the config DID persist (touch cal survived) and `flash.py --no-wait`
  from the bootloader recovered the app. Pre-existing `config_save` fragility (not
  touched by this work); save works, recovery is rough. Flagged, not chased.

## Hardware (public sources)

From Kerry Wong's teardown of a LiteVNA 62, board "LiteVNA 62-0.3"
(kerrywong.com, 2022-03-22; the 64 differs in display and battery):

| Part | Marking | Role |
|---|---|---|
| MCU | Artery AT32F403ACGT7 (LQFP48) | Cortex-M4F, 1 MB flash |
| Synthesizer | MAX2871 ("2871E", U17) | Above ~140 MHz |
| Clock generator | MS5351M | Below ~140 MHz (Si5351-compatible) |
| RF switch | Maxscend MXD8641 (SP4T) | Path selection (one mixer, switched) |
| Op-amp | Gainsil GS8722 (U16) | IF / ADC driver |
| Touch | HR2046 (U20) | TSC2046/XPT2046-compatible |
| Edge header | UART TX/RX, GND, VCC, 5V, SWDIO, SWCLK, GND, NRST, 3V, BOOT0 | Debug and ROM-bootloader access |

Zeenko's *LiteVNA User Guide* documents the USB protocol (V2 register map,
FIFO format, DFU registers) and says the unit uses one mixer with internal RF
switching for S11 and S21.

## Facts measured with our probe (stage 0, 2026-11-10)

- Runs at 0x08004000 behind Zeenko's bootloader, from the 48 MHz HICK with ACC
  trimming to USB SOF; the internal D+ pull-up enumerates with no GPIO.
- `id`: IDCODE 0x70050346, 1024 KB flash, UID 07e1a417 88650000 0020a179,
  series 0x07 (AT32F403A), **flash access protection off**, USD 0x03fffffc.
- **Bootloader entry from our firmware works:** writing 0xDEADBABE at the top
  of 48 KB or 96 KB of RAM (both are written) and resetting leaves Zeenko's
  bootloader in update mode, as in the open V2 bootloader. Hands-only entry
  (power on with the jog held) also works. So the loop flash → test →
  `bootloader` → flash stock runs from the bench host.

## Stage 1 results: every pin as an input (2026-11-10)

Probe stage 1 (`pins`, `activity`, `adc`) on the bench LiteVNA 64. Nothing was
driven: pins were only floating, pulled (internal ~70 kOhm) or analog inputs.
PA11/PA12 (USB) and PA13/PA14 (SWD) were left alone; JTAG was released so
PA15/PB3/PB4 read as GPIO.

**Digital (read floating, with pull-up, with pull-down):**

| Pins | Result | Reading (hypothesis, to be tested) |
|---|---|---|
| PB10, PB11 | held high | Pull-ups: I2C2 SCL/SDA, likely the MS5351M bus |
| PB8 | held high | Pull-up: an interrupt line (the V2 used PB8 for the touch controller's PENIRQ) |
| PA0 | held high (1.5 V, see ADC) | Analog: biased signal into ADC ch0 |
| PA5, PB2 | held low | PB2 is BOOT1; PA5 tied low |
| PC14, PC15 | held low | 32 kHz crystal pins (LEXT) |
| PD0, PD1 | read 0 | Main crystal pins; not GPIO without remap, not interpreted |
| all others | follow the pull | Floating at rest: driven only when the firmware drives them (chip selects, SPI, switch controls, LCD) |

**Activity:** with every pin a floating input, no pin changed in 337 ms
(200,000 samples, 1.7 us apart): nothing on the board clocks or signals the MCU
unprompted.

**Analog (VDDA 3.02 V from VINTRV; each pin charged high, then low, before the
reading):**

| Pin | After pull-up / pull-down | Reading |
|---|---|---|
| PA0 (ch0) | 1606 / 1460 mV | Driven near VDDA/2: op-amp (GS8722) output biased for the ADC; ch0 is the V2's receive channel |
| PA5 (ch5) | 0 / 0 mV | Tied to ground |
| PB0 (ch8) | 1465 / 1738 mV | Held near 1.6 V through a resistance (a divider) |
| PB1 (ch9) | 2908 / 1931 mV | Weakly held near 2 V: consistent with a high-resistance divider on the 3.97 V battery |
| PA1-PA4, PA6, PA7 | follow the charge | Floating or high impedance at rest |

## Stage 2a: I2C scan (approved, 2026-11-10)

`i2cscan`: software I2C on PB10/PB11, open-drain only (lines pulled low or
released, never driven high), ~100 kHz, an address-only read probe per address,
NACKed at once, so no register is written.

| Wiring | Answering |
|---|---|
| SCL = PB10, SDA = PB11 (I2C2's own pins) | **0x60**: the MS5351M's address |
| swapped | none |

So the MS5351M is on I2C2, SCL PB10, SDA PB11, with board pull-ups; nothing
else is on that bus. Both lines read pulled-high again afterwards.

## Stage 2b: MS5351M registers at power-on (approved, read-only, 2026-11-10)

`ms5351`: read-only reads from 0x60 (a one-byte pointer write, then a repeated
start), open-drain only. Read after a power cycle with the probe installed, so
the chip was at its own power-on state. Register meanings from Silicon Labs
AN619 (Si5351), which the MS5351M follows.

| Register | Value | Meaning |
|---|---|---|
| 0 status | 0x11 | SYS_INIT 0 (ready), LOL_A 0 and LOL_B 0 (both PLLs locked), LOS 1 (nothing on CLKIN: normal with a crystal/TCXO reference), REVID 1 |
| 1 sticky | 0xF8 | |
| 2 mask | 0x03 | |
| 3 output disable | 0x00 | all outputs enabled (power-on default) |
| 16-18 CLK0-2 control | 0x00 0x00 0x00 | powered up, reference as source (default) |
| 19-23 CLK3-7 control | 0x80 x5 | powered down: the MS5351M has three outputs |
| 183 crystal load | 0xD2 | AN619 default (10 pF) |
| 187 fanout | 0x02 | |

So the MS5351M's reference is present and both PLLs lock at power-on. With
its outputs passing the reference through, `activity` still saw no MCU pin
change: CLK0-2 go to the RF side, not to the MCU. `pins` matched stage 1.

## Stage 2c: buses found by the chips' own responses (approved, 2026-11-10)

Pins were driven for these tests (maintainer: "do them all"). Pin map so far:

| Function | Pins | How it was established |
|---|---|---|
| Touch controller HR2046 | SCK PB3, MISO PB4, MOSI PB5, CS PB7 (IRQ PB8, pulled up) | `touch`: TEMP0 789 and TEMP1 967 counts (~0.60 V and ~0.78 V, TEMP1 > TEMP0 as the TSC2046 datasheet says), VBAT 1299 counts (~4.1 V through its /4 input; stock reported 4.07 V), X/Z1 0 with nothing touching |
| Display | SCK PB3, MOSI PB5 (shared with touch), CS PA15, D/C PB6; no read-back (ID reads return 0xFF: MISO not driven by the display) | `lcdred`: MIPI-DCS reset, sleep-out, 16-bit pixels, display-on and a solid fill lit the screen. Sent 0xF800 (red in RGB565) shows **blue**: the controller defaults to BGR order |
| Backlight | **PA5, active high** (board pull-down holds it off) | screen dark with every other candidate driven high or low; lit with PA5 high alone |
| MS5351M | I2C2: SCL PB10, SDA PB11, address 0x60 | stage 2a/2b |
| Jog | LEFT pulls **PB1** (analog, ~2.1 V idle) to 0 V; RIGHT drives **PB13** low; IN changed no GPIO | `buttons` and `jog` with the maintainer pressing |
| Receive ADC | PA0 (ch0), biased near VDDA/2 | stage 1 |

**MAX2871 not found by response.** `synthsearch` tried every (CLK, DATA, LE)
assignment over 28 candidate pins (all GPIOs except PA0, PA11-PA14), writing
register 2 (SHDN set, MUX = D_VDD then D_GND) and register 5 (LD pin high
then low), and watched every pin: none followed. The MAX2871's serial
interface works in shutdown (datasheet), so the likely reading is that
neither its MUX nor its LD pin reaches the MCU, as in the open V2 design
(which waits fixed times instead of reading lock). Finding its bus needs an RF
method: program a candidate wiring for a known output and look for the carrier
with a spectrum analyzer.

**Incidents:**
- With PB10/PB11 among the `synthsearch` candidates, the bit patterns reached
  the MS5351M as I2C writes: its output-disable register went from 0x00 to
  0x07. Harmless (a power cycle restores defaults, stock reprograms it), but an
  unintended write. I2C pins are excluded from future searches.
- **Holding the jog during a reset starts Artery's ROM bootloader**
  (USB 2e3c:df11, "AT32 Bootloader DFU"): the maintainer was pressing the jog
  (left first) when a flash rebooted the unit. Nothing was sent to it; a full
  power cycle (USB unplugged, switch off) returned to our probe. The ROM
  bootloader can erase flash including Zeenko's bootloader: never send it
  commands, and keep hands off the jog during reboots. Holding the jog IN
  while powering on still gives Zeenko's bootloader.

## Stage 2d: MAX2871 by its RF output, first attempt (approved, 2026-11-10)

Setup: LiteVNA port 1 to the tinySA Ultra+ RF input, tinySA at 10 dB
attenuation (the strongest possible source is the MAX2871's +5 dBm), scans
150-420 MHz (450 points, 850 kHz RBW). `synthrf k` clocks the datasheet
start-up sequence (registers 5..0 twice, int-N, R=1, N=100, output A /16 at
+5 dBm) on candidate pair k as (CLK, DATA), pulsing every other candidate high
together as LE and leaving them high (CE, RFOUT_EN if MCU-driven).

- **Carriers appear:** 24 dB over baseline at 172.85 MHz (-56.7 dBm) after
  pair 20 (CLK PA2, DATA PA3) in the search; 30.5 dB at 401.96 MHz
  (-50.5 dBm) after pair 21 (CLK PA2, DATA PA4) in a replay. So our pin
  activity can wake the MAX2871 and its output reaches port 1.
- **Not attributable:** neither pair reproduces it on its own (`rfprog` with
  the same pins and N = 90, 100, 110, 120 shows nothing above the 5-8 dB scan
  noise), and replaying pairs 13-20 did not reproduce the first hit. The
  method is confounded: the "LE group" includes every non-(CLK, DATA)
  candidate, so the real CLK and DATA, if among them, are toggled too and
  shift partial words into the chip; each result depends on earlier tests.
- **Next design:** start from a known chip state (power cycle with the probe
  installed), hold every candidate static, and change one role at a time; or
  record the exact pin history around a hit and bisect it. Find the reference
  frequency first so a correct wiring gives a locked, predictable carrier
  (N x fREF / 16) instead of a free-running VCO.

## Stage 2e: MAX2871 bus found, reference 24 MHz, stimulus switches (2026-11-10)

Clean method (after the confounded attempt in 2d): only the three tested pins
move; every other candidate is held static.

- The carrier in 2d came from programming, not from pin levels: with no words
  sent, no combination of static levels (all high, all low, PA2/PA3/PA4 low)
  produced it. Once loaded, the chip kept it, which is why every later test
  showed it.
- **LE found by turning the carrier off:** with the carrier on, the "off"
  words (register 4 with RFA_EN = 0, register 2 with SHDN = 1) were sent
  through each LE candidate in turn; only **PA1** switched it off. Off via
  LE = PA4 left it on; off via DATA = PA4 left it on; via DATA = PA3 it went off.
- **MAX2871 bus: CLK PA2, DATA PA3, LE PA1.** CE and RFOUT_EN are not MCU pins:
  the carrier appears with every pin but PA1-PA3 floating.
- **Reference 24.000 MHz:** int-N, R = 1, output A / 16: N = 150 gives
  225.0000 MHz and N = 200 gives 300.0000 MHz (tinySA, 3 kHz RBW), so the PLL
  locks and fREF = 24.000 MHz. Below N = 120 the VCO stays at its lower limit
  (172.78 MHz x 16 = 2.765 GHz).
- **Stimulus path (225 MHz tone at port 1, tinySA at 10 dB attenuation):**
  with every other pin floating the tone is -55.3 dBm. **PA6 low: -5.3 dBm**
  (+50 dB: the synthesizer is routed to port 1). **PA8 low: -79.3 dBm**
  (-25 dB). No other candidate changes it, low or high. Receive-side switch
  lines need the receive chain to find.

## Stage 3: MS5351M role and the receive path, low band (2026-11-10)

`msw` writes MS5351M registers (AN619 map: integer and fractional PLL and
multisynth words); `adc0 n` captures PA0 at 1.714 MS/s (the first sample is the
converter's start-up value and is dropped). MAX2871 off throughout.

**Stimulus (tinySA on port 1):** PLL A = 24 MHz x 32, CLK0/1/2 = /64, /72, /80.
Only **CLK2** reaches port 1: 9.5999 MHz at -0.5 dBm (1 kHz RBW), so the
**MS5351M reference is 24.000 MHz** (same TCXO as the MAX2871). It needs **PA6
low** (path to port 1; PA6 high: -91 dBm) and **PA8 low** (source select;
PA8 high: -68.5 dBm, and high selects the MAX2871). A released pin keeps its
last level on its own capacitance, which first made PA8 alone look sufficient.

**Receiver:** stimulus CLK2 = 9.600 MHz (PLL A), candidate LO 9.612 MHz on
PLL B (24 x (32 + 1/25), /80): a 12 kHz IF at PA0.

| Condition | IF at PA0 |
|---|---|
| LO = **CLK0**, PA7 low | ~410 counts (port 1 on the tinySA's 50 ohm) |
| LO = CLK1, PA7 low | 6 counts (leakage) |
| PA7 not low, any other single pin | noise (~0.2 counts) |

**CLK0 is the receiver LO.** Channel select **PA7: low = port 1 reflection,
high = port 2 transmission**:

| Port setup | PA7 low (port 1) | PA7 high (port 2) |
|---|---|---|
| port 1 to the tinySA (matched) | 418 counts | - |
| port 1 open | 2576 counts (clipping) | 0.3 counts |
| thru (port 2 cable on port 1) | 319 counts | 2584 counts (clipping, 0..4095) |

**IF gain: PB14, PB15** (the V2's baseband-gain pair): low cuts the IF (PB14
-12.5 dB, PB15 -8.6 dB; both -18 dB). The transmission channel still clips
with both low at full MS5351M drive (8 mA): drive strength or gain must be
chosen per band.

No other pin (PA4, PA9, PA10, PB0, PB2, PB9, PB12, PC13-PC15) changes the
stimulus or the IF in this band; no separate reference channel was found. They
may act only with the MAX2871 (high band), which is next: its LO arrangement
(CLK0 harmonics or otherwise) and the remaining pins.

## Stage 4: high band, a second MAX2871 for the LO (2026-11-10)

New commands: `mx <hex>...` writes raw 32-bit words to the MAX2871 on CLK
PA2 / DATA PA3 / LE PA1; `mxl <le> <hex>...` the same with another LE pin.
Fractional words from the datasheet (fREF 24 MHz, R = 1, fPFD 24 MHz, M = 4000,
band-select divider 480 so the VAS clock stays under 50 kHz). Thru connected.

- **MS5351M harmonics are not the high-band LO.** With the stimulus MAX2871 at
  300.000 MHz, CLK0 or CLK1 at 150.006 / 100.004 / 75.003 MHz (2nd/3rd/4th
  harmonic 12 kHz away) gives at most ~7 counts of 12 kHz IF (CLK0, 3rd).
  Nor is the stimulus MAX2871 an LO for MS5351M harmonics (CLK2 at 100 MHz,
  MAX2871 at 300.012 MHz on output A, B or both, PA8 low or high): nothing.
- **A second MAX2871 is the LO, LE = PA4**, sharing CLK PA2 and DATA PA3. With
  the stimulus at 300.000 MHz (LE PA1), the LO at 300.012 / 300.020 / 299.970
  MHz written via LE PA4 gives a 12 / 20 / 30 kHz IF on the port 2 channel at
  full scale (clipping); the LO shut down via PA4, or the stimulus shut down
  via PA1, removes it; a shutdown word via LE PA9 changes nothing. (The
  teardown photographed one 2871E outside the cans; this one is presumably
  under a can.) Like the open V2 design: two synthesizers, stimulus and LO.
- **Levels:** both MAX2871s at APWR 0 and both gain pins low: 538 counts on the
  port 2 channel (thru), 1.4 counts on port 1 (terminated by the thru).
- **A 16.35 kHz tone** (~20 counts, harmonic at 32.7 kHz) appears on the port 1
  channel whenever PA8 is high, also with both MAX2871s shut down: a board
  spur, probably a switching regulator. IF frequencies should avoid it.
- **No other pin matters:** PA9, PA10, PB0, PB2, PB9, PB12, PC13, PC14, PC15
  change neither channel in either band (the microSD slot is the likely owner of
  some; not checked).

### The measurement chain

| Function | Control |
|---|---|
| Reference | 24.000 MHz TCXO, shared by the MS5351M and both MAX2871s |
| Low-band stimulus | MS5351M CLK2 (PA8 low) |
| Low-band LO | MS5351M CLK0 |
| High-band stimulus | MAX2871 #1, LE PA1 (PA8 high) |
| High-band LO | MAX2871 #2, LE PA4 |
| MAX2871 bus | CLK PA2, DATA PA3 (shared) |
| Stimulus to port 1 | PA6 low |
| Receiver channel | PA7: low = port 1 (reflection), high = port 2 (transmission) |
| IF gain | PB14, PB15 (low = less gain) |
| IF | PA0, ADC channel 0 (biased at VDDA/2); 1.714 MS/s measured |

## Stage 5: first sweep from our own firmware (2026-11-10)

**The reference channel is a switch state:** PA6 high (stimulus cut from port 1)
with PA7 low routes the stimulus into an internal reference path (1361 counts
at 9.6 MHz with the thru; PA6 high + PA7 high gives nothing). PB0 (ADC ch8)
carries the same IF as PA0 at a fixed ratio and phase (1.039 at 12.8 deg on
the port 2 channel), so it is a second tap of the same path, not a reference.

**Phase coherence:** stimulus and LO start at a random relative phase after
each retune, so only port / reference ratios are repeatable, and only if the
three are related in time. `meas3 <n> <settle>` captures reference, port 1
and port 2 as one continuous PA0 run (1.714 MS/s), switching PA6/PA7 at fixed
sample indices; the host fits the IF frequency from the reference segment
(the MCU clock is ~0.1% off the TCXO: the IF reads ~11 985 Hz for 12 000 Hz)
and reads all three phases against sample zero. Across three retunes the raw
ratios then repeat within ~0.3% in magnitude and a few degrees in phase.

**Sweep (host prototype, `host/prototype.py`):** below 100 MHz the MS5351M
(CLK2 stimulus on PLL A, CLK0 LO on PLL B, same even divider, fractional PLLs
for an exact 12 kHz offset, 2 mA drive); from 100 MHz the MAX2871 pair (output
divider keeping the VCO at 3-6 GHz, output power 0); IF gain pins low. 14
points 1 MHz-1 GHz in 1.6 s; raw S21 continuous across the 100 MHz crossover.

**Calibrated with our own sweeps:** open, short, load and thru (60 log-spaced
points, 1 MHz-1 GHz, 2 averages) solved with the bench's SOLT math. Checks:

| Check | Result | Stock firmware, same caps |
|---|---|---|
| Fresh short, corrected | 0 dB +/- 0.33 dB, 180 +/- 4.2 deg | +/- 0.009 dB, +/- 0.06 deg |
| Fresh thru, corrected, 1-100 MHz | within +/- 0.09 dB | within +/- 0.015 dB |
| Fresh thru, corrected, 100 MHz-1 GHz | within +/- 0.24 dB | |
| Fresh thru phase | within +/- 7 deg | within +/- 0.07 deg |

It measures correctly, end to end, on our firmware. Repeatability is the gap.
Likely causes, to work on next: ~1.2 ms of integration per segment (14 IF
cycles) and 2 averages; 200-sample settling after each switch; the MCU timed
from its own oscillator rather than the 24 MHz TCXO; the low-band port 2
segment near clipping. Then: the sweep loop on the device, and the console API.

## Stage 6: repeatability (2026-11-10)

Each cause measured on its own (S21 on the thru, std over 8 captures), then
fixed:

| Step | 10 MHz | 300 MHz |
|---|---|---|
| Stage 5 method (HICK clock, 1.714 MS/s, fitted IF) | 0.0038 dB, 3.2 deg | 0.11 dB, 2.9 deg |
| Uniform sampling: ADC sample time 28.5 cycles, exactly 24 MHz / 41 = 585.4 kS/s (the 1.7 MS/s polling loop missed conversions) | 0.0081 dB, 1.1 deg | 0.025 dB, 1.0 deg |
| **MCU from the 24 MHz TCXO** (`clk hext`: HEXT, PLL x2 = 48 MHz; USB stays on HICK48 + ACC). The IF then fits at 12 000.02 +/- 0.13 Hz: sampling is coherent with the synthesizers | 0.029 dB, 0.48 deg | 0.018 dB, 0.44 deg |
| Exact IF instead of a fit | 0.020 dB, 0.14 deg | 0.021 dB, 0.12 deg |
| **Hann window** (the 16.35 kHz spur and the switching edges leak into a rectangular window) | **0.0013 dB, 0.003 deg** | **0.0015 dB, 0.015 deg** |

**Retuning** then still added ~0.03 dB at 0.8-1 GHz, with the reference and
port 2 amplitudes moving in opposite directions: an extra 12 kHz signal of
unrelated phase. The other band's synthesizers were still running (the
MS5351M's CLK2/CLK0 pair sits 12 kHz apart, as does the MAX2871 pair), and
their leakage made a second IF. **Switching the other band off at each band
change** (MS5351M outputs off in the high band; both MAX2871s shut down in the
low band) brings retune scatter to 0.001-0.002 dB, 0.02-0.07 deg (high band)
and 0.0005-0.001 dB, under 0.01 deg (low band). The MAX2871's low-spur modes
made no difference.

**Final calibration** (60 points, 1 MHz-1 GHz, 1 capture per point, 7 s per
sweep; standards in stock's order, thru last, checks without re-mating):

| Check | Our firmware | Stock (same caps) |
|---|---|---|
| Fresh short, corrected | 0 dB +/- 0.0046 dB, 180 +/- 0.062 deg | +/- 0.009 dB, +/- 0.06 deg |
| Fresh thru, 1-100 MHz | -0.0032..+0.0054 dB | +/- 0.015 dB |
| Fresh thru, 100 MHz-1 GHz | -0.0060..+0.0026 dB | (+/- 0.007 dB to 200 MHz) |
| Fresh thru phase | -0.054..+0.159 deg | +/- 0.07 deg |
| Sweep-to-sweep S21 (raw, thru) | 0.005 dB, 0.12 deg | |

Measuring the thru first and checking it after the caps adds the SMA
re-mating error (0.05-0.08 dB near 1 GHz); the checks above avoid it, as
stock's procedure does.

## Stage 7: firmware on the device, full range (2026-11-10)

`fw/` is the firmware proper (not the probe; named LiteVNAAI until 2026-11-11): the sweep runs on the
device, a NanoVNA-D-compatible text console drives it, and it tunes
50 kHz-6.3 GHz. Flashed through its own `bootloader` command
(`host/reflash.sh`), hands-free; thru connected for every number below.

**Safety built in:** watchdog from the first instruction (about 2 s); after
two watchdog resets in a row the firmware hands over to Zeenko's bootloader,
so a broken image can be replaced from the host. If a USB host is seen but
the console is not configured within 10 s, it also hands over. `bootloader`
and `reset` refuse while the jog reads pressed (Artery's ROM bootloader hazard).

**Settling, measured** (sweep-to-sweep, thru, 4 sweeps):

| Band | Settle after retune | Result |
|---|---|---|
| MS5351M (< 100 MHz) | 1.5 ms | 0.097 dB worst |
| | 3.5 ms | 0.008 dB |
| | 6.5 ms / 16.5 ms | 0.006 / 0.007 dB (no further gain) |
| MAX2871 (>= 100 MHz) | 300 us; +1 ms or +5 ms extra changed nothing | noise-limited, see below |

Settling bias (8 interleaved sweeps per setting, 50 kHz-99 MHz, against
16 ms): scatter is the same at every setting (median sd 0.0011-0.0014 dB), but
4 ms leaves a repeatable offset of -0.0017 dB mean (0.0044 dB worst point,
far outside the 0.0001 dB noise of the mean); 6 ms -0.0006 dB (0.0022 dB);
10 ms 0.0000 dB (0.0012 dB). Time for those 34 points: 1.01, 1.08, 1.21, 1.42 s.

Chosen: 6 ms low band (most of the bias gone for 7 % more low-band time;
10 ms buys the last 0.0006 dB for 13 % more, below calibration and SMA
re-mating at 0.05-0.08 dB), 300 us high band, 10 ms at a band change.

**Range, raw thru levels** (`flags`, IF gain x1): reference 1557 counts at
50 kHz, 651 at 1 MHz, about 200 at 1-3 GHz, 40-50 at 5.5-6.3 GHz. Every point
from 50 kHz to 6.3 GHz tunes and reads without clip or low-reference flags;
6.0-6.3 GHz is beyond the MAX2871's 6 GHz specification and works on this
unit. Tuned frequency error is at most 3 kHz (6 kHz VCO steps at divider 1),
reported per point by `flags`.

**IF gain** (PB14 x3, PB15 x1.9, both x8): the S21 ratio is the same at every
gain within 0.03 dB wherever nothing clips, so a fixed gain per frequency
keeps a calibration valid. Clipping starts near 2000 counts. Table
(`gain auto`): x1 below 100 MHz, x1.9 to 2.8 GHz, x3 to 5.3 GHz, x8 above,
keeping the largest segment (port 2 on the thru) at about 1100-1400 counts.
Validated with the thru only; an open/short `flags` pass above 1 GHz is still
to do. Extra gain did not improve repeatability: the top band is not ADC-noise
limited.

**Repeatability, final defaults** (5 sweeps, deviation from the mean, S21 thru):

| Sweep | Time | Max | Median sd | Phase sd (median) |
|---|---|---|---|---|
| 1 MHz-1 GHz, 101 pts | 1.88 s | 0.0042 dB | 0.0009 dB | 0.025 deg |
| 50 kHz-100 MHz (in a 401-pt full sweep) | | 0.0043 dB | 0.0011 dB | 0.008 deg |
| 0.1-1.5 GHz | | 0.0053 dB | 0.0010 dB | 0.039 deg |
| 1.5-3 GHz | | 0.0146 dB | 0.0022 dB | 0.108 deg |
| 3-5 GHz | | 0.0136 dB | 0.0032 dB | 0.204 deg |
| 5-6.3 GHz | | 0.0520 dB | 0.0065 dB | 0.273 deg |
| 50 kHz-6.3 GHz, 401 pts | 7.18 s | 0.052 dB | 0.0027 dB | |

Above 3 GHz the scatter is synthesizer phase noise: averaging reduces it as
random noise would, extra settling does not, and a second reference capture
after port 2 (`bracket 1`, interpolated) cuts the median by about 25 % for
30 % more time, the same as averaging. `bracket` stays off by default.

**Known limitation, MAX2871 near-integer fractions:** at output dividers 2-4
(about 190 MHz-1.5 GHz) a stimulus fraction word near zero (F = 0, and
intermittently small values such as 4, 8, 16, 32, 64 or -4, -16 of M = 4000)
lands in one of several states at each retune: 0.01-0.02 dB sd that does not
average down within a tuning and persists until the next retune. 300, 600,
612 and 1200 MHz are examples; 301 and 601 MHz are clean. The sigma-delta
low-spur modes (R2 SDN = 10, 11) do not change it. A 1-2 MHz grid like the
101-point sweep above misses most of them. Open: integer mode for F = 0, or
re-tuning with a different modulus at those points.

**Frequency axis:** raw thru group delay -1.13 ns, constant from 0.5 to
6.3 GHz (band means -1.08 to -1.17 ns) with no phase step at the divider
boundaries (0.75, 1.5, 3 GHz); negative because the raw ratio's reference path
is longer than the thru.

**Calibration maths on the device:** the host's stage-6 standards (60 points)
loaded with `cal put`, solved on the device, read back with `cal get terms`:
every error term matches the host's within 6e-5 relative (float precision);
the device's correction of a live sweep matches the host formula within 2e-6.
A full SOLT check with real standards needs the maintainer's caps.

**Console additions:** `gain [auto|0..3]`, `bracket [0|1]`,
`cal get <open|short|load|thru|terms>`, `cal put <std> <i> s11re s11im s21re s21im`
(a host can save and restore a calibration), `flags` (tuned frequency,
reference level, status per point), `raw <freq>` (samples and the device DFT).

## Stage 8: display UI (2026-11-10)

Hardware SPI1 (remapped PB3/PB4/PB5) at 12 MHz for the panel and 375 kHz for
the HR2046. Eyes-free proof that the bus works: `vbat` 1323 counts through
hardware SPI (the probe's bit-banged read was 1299), `touch` y 4095 / z2 4085
with nothing touching. Battery scale set so 1299 counts reads 4.07 V, the
value stock showed for that state (a 3.3 V reference would read 0.25 V high).

The panel cannot be read back, so what it shows is **not confirmed by eye**.
Defaults: MIPI-DCS reset, sleep-out, 16-bit pixels, MADCTL 0x28 (row/column
exchange for landscape, BGR so red is red), inversion off, 480x320. `lcd test`
draws a self-describing card (corner labels, labelled colour bars, a white
480x320 edge and a magenta 320x240 corner); `lcd madctl <hex>` and
`lcd inv 0|1` change it at run time.

UI (`lcd ui`, and at power-on 1.5 s after start so USB enumerates first):
status line (range, points, calibration, battery, sweep count), log
magnitude +10 to -70 dB with S11 yellow and S21 cyan, a marker moved by the
jog with frequency, S11 dB/phase/SWR and S21 dB/phase, and point flags. No
framebuffer: drawn in 32-column strips through the ADC buffer, between
points. Repeatability with the UI drawing is unchanged (101 points,
1 MHz-1 GHz: 0.005 dB max, 0.0009 dB median sd).

**Jog ladder:** PB1 floats at rest (0.97-2.8 V over 30 reads with no pull, so
a digital read was unsafe for the reset guard). The internal pull-up holds it
at 2.48-2.85 V; left still pulls it to 0 V; it is read with the ADC
(pressed below 1000 counts). The jog push (in) changes no pin we can read and
may be wired to BOOT0, which would explain the ROM bootloader hazard: the
reset guard cannot see it.

## Stage 9: settling, averaging and the detector, tuned for accuracy (2026-11-10)

Bias tests interleave the settings over 12-16 rounds and compare each with
the longest; a bias counts only if it stands out from that point's own noise.

| Setting | Finding | Chosen |
|---|---|---|
| RF switch settle (samples discarded after each ref/port switch) | 50, 200 and 300 samples: mean bias below 0.0006 dB, nothing above noise | 200 (unchanged) |
| MAX2871 retune settle | mean phase bias against 3 ms: 0.040 deg at 0.3 ms, 0.026 at 0.5 ms, 0.011 at 1 ms; magnitude below 0.0005 dB | 1 ms (+0.3 s on 401 points) |
| Band change settle | first point after entering the high band 0.0012 dB off at 10 ms (z 3.4), the next point clean; a 6.3 GHz to 100 MHz jump and a low-band jump showed nothing significant | 20 ms (+10 ms per crossing) |
| Averaging | sd falls as random noise would; plain averaging does nothing for the near-integer MAX2871 states, a retune before each capture does (600 MHz: 0.018 dB at avg 4 without, 0.0057 with); avg 8 costs twice avg 4 for about 25 % less | `avg auto` with `retune 1`: x1 below 187.5 MHz, x2 to 3 GHz, x4 above |

**Detector inside the capture loop:** the Hann DFT now runs between ADC
conversions (82 core cycles each; the work is about 20) instead of after the
capture, which had cost 5.8 ms per capture, 34 % of it. Checks, every band,
with and without bracketing: the inline result matches the separate DFT
within 2.5e-6 relative, and each capture takes exactly (samples - 1) x 82
cycles plus a constant 63-66 (`raw` prints both), so no conversion is
missed. The nominal 2048 offset replaces the segment mean: a periodic Hann
window has no response to DC at the IF bin.

Result with the defaults (thru, 5-6 sweeps, S21):

| Sweep | Before stage 9 | Now | Worst deviation |
|---|---|---|---|
| 1 MHz-1 GHz, 101 pts | 1.88 s | 2.63 s | 0.0042 dB -> 0.0026 dB |
| 50 kHz-6.3 GHz, 401 pts | 7.2 s | 15.5 s | 0.052 dB -> 0.028 dB |

Median sd now 0.0008-0.0009 dB below 1.5 GHz, 0.0017 dB / 0.078 deg at
1.5-3 GHz, 0.0023 dB / 0.10 deg above 3 GHz. With `avg 1` the 401-point
sweep takes 5.4 s (detector change alone). Near-integer points (600, 612 MHz)
0.012 dB sd, from 0.016-0.019. A calibration now stays valid when `avg` or
`retune` change (they change noise, not the expected value); `gain` and
`bracket` still invalidate it.

## Stage 10: the HF band (50 kHz-55 MHz) and the board's temperature (2026-11-10)

The bench works at HF, so the low band (MS5351M, below 100 MHz) was tested on
its own, 50 kHz-55.05 MHz, 101 points.

| Test | Result | Kept |
|---|---|---|
| Averaging (avg 1/4/8, with and without retune) | sd 0.0044-0.005 dB in every case over a 3.5-minute run: the scatter there was a temperature step, not noise | avg x1 below 187.5 MHz (unchanged) |
| IF gain x1.9 instead of x1 | no less noise; clips at 50 kHz; S21 ratio 0.02 dB different (calibration would absorb it) | x1 |
| Drift, high band unused, 10 min | mean +0.0012 dB, single points within about +/-0.005 dB | |

**The MAX2871 pair heats the board.** After 3 minutes of high-band sweeping
the raw low band read up to 0.048 dB high below 1.5 MHz (650 kHz worst; less
at 50 kHz and above 1.25 MHz), recovering to +0.011 dB 6 minutes later;
after hours of the screen's 1 MHz-1 GHz sweep the step was about 0.1 dB at
600 kHz. Keeping the pair powered with its outputs off in the low band
("parked") does not help: the board kept warming for 13 minutes (+0.069 dB
below 1.3 MHz, -0.011 dB at 1.3-55 MHz) and a 0.008 dB ripple at 2.25 MHz
appeared, possibly a spur from the parked VCOs. So the rule is to keep the
pair off for HF work:

- The default sweep (the screen, from power-on) is 50 kHz-55.05 MHz,
  101 points, which never wakes the pair.
- A host sweep and `pause` shut every synthesizer down when they end.
- `info` reports `High band: on`, `off for N s` or `not used since power-on`.
- Note that `scan` sets the screen's sweep range (as in NanoVNA-D), so a
  host scan above 100 MHz leaves the screen sweeping there; the bench driver
  puts the range back when it closes.

These are raw readings; a calibration and the measurement it corrects at the
same temperature cancel most of it. Allow about 15 minutes after any
high-band use before an HF calibration or measurement.

## Stage 11: first full calibration on this firmware (2026-11-11)

The project was renamed AetherVNA the same day (repository, firmware name,
version banner, USB product string); earlier sections keep the old name.

SOLT on the HF plan (50 kHz-55.05 MHz, 1101 points at 50 kHz steps, four
sweeps averaged per standard, 88 s per standard), solved by the host, then
each standard refitted and swept again with the correction applied:

| Check | 50 kHz-1.8 MHz | 1.8-30 MHz | 30-55 MHz |
|---|---|---|---|
| Load, \|S11\| worst | -61.3 dB | -66.4 dB | -72.0 dB |
| Short, \|S11\| | -0.0106..+0.0008 dB | -0.0051..+0.0014 dB | -0.0032..+0.0022 dB |
| Open, \|S11\| | -0.0015..+0.0017 dB | -0.0019..+0.0028 dB | -0.0023..+0.0030 dB |
| Thru, S21 | +0.0009..+0.0211 dB | -0.0074..+0.0020 dB | -0.0048..+0.0004 dB |
| Thru, phase | -0.035..+0.084 deg | -0.047..+0.057 deg | -0.150..+0.199 deg |

The low-band error is a smooth hump, largest at 0.2-0.4 MHz and gone by
1.5 MHz. Raw thru sweeps 1.5 h after the standards read up to +0.025 dB
higher there than at calibration time. A reboot changed nothing (within
0.003 dB). The high band was not used. The likely cause is temperature
drift in the low-frequency path; a recalibration close to the measurement
is the remedy below 1.5 MHz for now.

**The low-band drift against the MCU's temperature sensor** (`temp`, ADC1
channel 16, reported in mV; it rises as the chip warms). Raw thru, 50 kHz-2
MHz, every 20-30 s for 34 min with the thru left on: 5 min baseline, 4 min
of high-band sweeps (3-6 GHz) to warm the board, 25 min cooling.

| Phase | Sensor | Raw S21 at 0.3 MHz, from the start |
|---|---|---|
| Baseline (just after a reflash) | +3 mV (the MCU warming after reboot) | within +/-0.003 dB |
| Heating, 4 min | +5.5 mV | +0.0235 dB |
| Cooling, 25 min | settled about 2.5 mV above the start | down through zero to -0.008 dB, still falling |

The sensor moved while the low band did not (after the reboot), and the
low band kept moving after the sensor settled: the MCU sensor is not a
proxy for what drives it (the analog front end's or the room's temperature).
No correction is built on it (revised in stage 23: with a 240 s lag the
sensor does track screen and room heat). At 1 MHz the same run moved 0.0024 dB; at
2 MHz 0.004 dB. Rule: below 1.5 MHz expect +/-0.01 dB within about 20 min
of a calibration with the high band unused and up to 0.025 dB over hours or
after high-band use; recalibrate close to measurements that need better.

**USB: a reply ending on a full packet.** The first check sweep hung waiting
for the prompt. Linux cdc-acm queues 128-byte bulk reads, and a reply whose
last packet was exactly 64 bytes left the read open until the next reply
arrived. That was 2 stalls in about 30 401-point scans, both on the last row
of the scan. The firmware now ends such a reply with a zero-length packet:
84 scans, no stall.

**Isolation is the receiver's noise floor.** Raw S21 with port 2's cable
open is about -83 dB single-shot (median, 1-55 MHz) and falls exactly as
noise does with averaging (three sweeps: 4.8-5 dB). No coherent leak shows
above -95 dB. Screen, backlight and LCD off: no change (within 0.3 dB, three
alternations). IF gain x1.9: 2.6 dB lower, x3 no further, so above x1.9 the
front end's noise dominates, not the ADC. Each segment is 2000 samples at
585 kS/s (3.4 ms). The host now takes the isolation term from the mean S21
of the open, short and load (all three leave port 2 the same), which cuts
the noise that term adds to every corrected S21 by 4.8 dB at no cost in
time. The device's own `cal` still takes it from the load only (three
stored arrays would cost 6 KB of RAM).

## Stage 12: stock-style UI (2026-11-11)

Asked for by the maintainer: multi-trace like stock with a Smith chart,
touch menus with the jog as a fallback, menus for display, sweep,
calibration and markers. Our own design, not modelled on any firmware's
code.

- Four traces, each S11 or S21 in log magnitude, phase, SWR, Smith, linear,
  R, X or \|Z\| (defaults: S11 and S21 log magnitude, S11 Smith, S21
  phase); the Smith chart is drawn over the rectangular grid. Values are
  computed from the stored points (calibration applied) as each 32-column
  strip is drawn: nothing per trace in RAM (the UI adds 460 bytes).
- Smith grid: unit circle, r = 0.2-5 circles, x = +/-0.2-5 arcs, each found
  by solving its crossings with every column and row of a strip (no gaps).
- Four markers: jog, point index, min SWR, max, min, marker to centre.
  Readout: frequency, Z = R+jX, SWR, the equivalent L or C, S11 and S21.
- Menus as an 84-96 px column over the graph's right side; keypad for
  start/stop/centre/span/scale/reference (frequencies parsed in integer Hz);
  band presets 160 m-6 m and the 50 kHz-55.05 MHz default; on-device SOLT
  with the standards marked as measured and a second tap to reset.
- Jog: with the menu closed, left/right move the marker (repeat when held)
  and a double click right opens the menu; in a menu, a click moves the
  highlight, holding right (700 ms) selects, holding left goes back.
- Touch: HR2046 pen line (PB8) and pressure, four-sample average; mapped by
  a three-cross TOUCH CAL (which raw channel is screen x is found from the
  taps). The maintainer's TOUCH CAL on the bench unit (ax -0.131839,
  bx 519.89, ay 0.094118, by -35.39, swap 1: the panel's x is the
  controller's Y channel) is the built-in default; taps then opened the menu
  and hit the right buttons. A new TOUCH CAL lasts until power-off.
- Text: anti-aliased Noto Sans Medium (SIL OFL 1.1, fonts/OFL.txt) at 12,
  17 and 24 px, 4-bit coverage blended between text and background colours
  (fw/fonts.c, 29 KB, generated by host/mkfont.py with ImageMagick). The
  5x7 font stays for the test card only. Asked for by the maintainer ("The
  menu fonts are very blocky").
- **Menu tree after the LiteVNA's published menu map** (the maintainer's
  "LiteVNA Menu Structure Map" 1.2: names and layout only; the code is ours).
  Phase 1, built: HOME (display, marker, stimulus, calibrate, recall,
  measure, SD card, config, pause sweep); all S11 formats (log mag, phase,
  delay, Smith with nine readouts, SWR, R, X, |Z|, polar, linear, real,
  imaginary, Q, G, B, |Y|, Z phase, series and parallel R/X/L/C) and the S21
  ones (series/shunt R and X, Q, Smith with shunt/series readouts); scale,
  reference value and position, electrical delay, S21 offset, grid values,
  dot grid, autoscale, averaging (auto, none, 2-64x), port impedance
  (renormalises S11); 8 markers with delta (to marker 1), tracking, search
  max/min and left/right, operations (>start, >stop, >center, >span from
  marker 1, >E-delay from the group delay); stimulus start/stop/center/span,
  CW, jog step, points, HF band presets (ours); calibration open, short,
  load, isolation (on its own, both ports terminated), thru, done, reset
  range, reset, reset all, apply, enhanced response on/off; config touch
  cal, touch test, version, flip display, bootload (waits for the jog to be
  released: the ROM bootloader hazard). Items not built yet are shown dimmed.
  Phase 2 (save/recall, save/clear config) is stage 14, phase 3 (measure)
  stage 16. Still to come:
  4) transform (time domain) and stored traces (need RAM); 5) SD card
  files are stage 15; 6) brightness (PA5 PWM?), TX power, calibration standard model,
  expert settings.
- Console mirror: `trace`, `marker`, `display`, `ui state|tap|jog|menu|select`, `touch cal|map`.
  `lcd capture` redraws the screen while streaming every window's pixels
  as RGB565 runs; `host/screenshot.py` rebuilds a PNG (480x320 in about 2 s).
  The menus, keypad and band grid were driven and checked this way.

## Stage 13: the microSD slot (2026-11-11)

The LQFP48 AT32F403A has no SDIO pins, so the slot runs in SPI mode; the
only free SPI is SPI1, shared with the panel and the touch controller
(PB3 SCK, PB4 MISO, PB5 MOSI). `sd probe` (approved by the maintainer, card
inserted) drove each unassigned pin high, then low for one CMD0 at 375 kHz
after 80 idle clocks, then back to a floating input; PB10/PB11 excluded.

| Pin | R1 to CMD0 |
|---|---|
| PA9, PA10, PB0, PB2, PB12, PC13 | 0xFF (nothing) |
| **PB9** | **0x01 (idle): the card's chip select** |

The maintainer's test card (2 GB, CID name SA02G, MBR, FAT32 at LBA 8192,
4 KiB clusters, VERIFY.TXT, PATTERN.BIN with byte i = i ^ ((i >> 9) * 37)):

| Check | Result |
|---|---|
| `sd init` | SDSC (byte addressed), CID "SA02G" rev 0.7, CSD 1858 MiB |
| `sd mount` | MBR type 0x0C at 8192, 3,796,992 sectors; 473,694 clusters, label "AetherVNA" |
| `sd ls` | VERIFY.TXT 390 B, PATTERN.BIN 262,144 B, 66 clusters used (fsck's figure) |
| VERIFY.TXT | CRC32 0x464177C7, first line "AETHERVNA SD TEST v1" |
| PATTERN.BIN | every byte matches, CRC32 0x81CB8188, 1.26 s (single-block reads, 12 MHz) |
| `sd write` | WRITE.TXT, 18 bytes, cluster 68; both FATs and FSInfo updated; 67 clusters used |

**A bug found by the write test, and the repair.** The first `sd write`
gave WRITE.TXT cluster 3, PATTERN.BIN's first cluster: the driver cached a
FAT sector in a buffer borrowed from adc_buf, and between console commands
the display and the background sweep reuse that memory, so the stale cache
read cluster 3 as free. It overwrote PATTERN.BIN's first sector and ended
its chain at cluster 3. The cache is now dropped at the start of every
command. Repair, from known contents: FAT[3] back to 4 in both FATs
(`sd fatrange` showed 4..66 intact), cluster 3's first sector rewritten from
the formula (`sd patsec`), the bad entry unlinked without freeing its
cluster, FSInfo's free count restored (473,628; next hint unknown); then
PATTERN.BIN verified again (CRC32 0x81CB8188) and the write redone
correctly. Expected on the PC: fsck.fat "4 files, 67/473694 clusters",
clean, and WRITE.TXT = "AETHERVNA WRITE OK".

No card-detect line was found (not looked for: it needs the card removed).
Next: S1P/S2P, screen and calibration files from the SD CARD menu.

## Stage 14: saved settings and calibrations in flash (2026-11-11)

Phase 2 of the stock menu map: SAVE 0-6 (CALIBRATE > SAVE, and after DONE),
RECALL 0-6, CONFIG > SAVE CONFIG, EXPERT > CLEAR CONFIG (asks twice);
console `save <n>`, `recall <n>`, `config [save|erase]`.

| Where | What |
|---|---|
| 0x08050000 + n x 24 KB, n = 0-6 | slot: sweep and measurement settings, display (traces, markers, scales, E-delay, S21 offset, port Z, averaging), and the calibration standards for that sweep (open, short, load with its isolation, thru, a separate isolation), re-solved on recall |
| 0x0807F000, 4 KB | config: touch map, display flip |

Bank 1 only, above the image; link.ld refuses an image reaching 0x08050000
and the erase routine refuses any address outside 0x08050000-0x0807FFFF, so
the bootloader (0x08000000-0x08003FFF) and option bytes are never touched.
Each record is erased (checked blank), written by halfwords (each read
back), and given its header (magic, length, CRC32, layout sizes) last, so an
interrupted save or a different firmware layout reads as empty. Slot 0 is
recalled at power-on, as on stock.

Tests: slot 1 restored traces, markers and E-delay; a synthetic calibration
(cal put, 101 points) solved, saved to slot 2, cleared and recalled gave
identical error terms at every point; slot 0 and the config came back after
a reset. The test data was then erased (`config erase`). Before restoring
the stock firmware, run `config erase` (stock keeps its own settings
somewhere in flash we have not looked at).

**Menu text, one size.** The maintainer asked for a single size: the 12 px
font CALIBRATE used. Labels that did not fit are abbreviated (CHAN S11, REF
POS, CAL KIT, CLEAR CFG, CONDUCT G, SUSCEPT B, RESIST R, REACT X, SHUNT Z,
SERIES Z, PAUSE, GRID VALS, ENH RESP, FLIP); the legend keeps the full
format names. `ui labels` checks every label against its button: 181, none
too wide.

## Stage 15: SD CARD menu files (2026-11-11)

SD CARD (home menu): SAVE S1P, SAVE S2P, SAVE SCREEN, SAVE CAL, AUTONAME,
LOAD. Console: `sd save s1p|s2p|cal|bmp [fixed]`, `sd load <file>`,
`sd cat <file>`, `sd hex <file>`, `sd rm <file>`.

SAVE SCREEN without a framebuffer: the screen is redrawn with the panel
muted and every window and pixel run recorded into free clusters at the
far end of the volume (writing free clusters changes no file; they are
kept out of allocation meanwhile), then a 24-bit bottom-up 480x320 BMP is
assembled 18 rows at a time, re-reading the recording per band. 14 s for
the main screen; checked against a USB capture of the same paused screen:
identical except the battery reading, which had changed (4.20 / 4.21 V).

- Names: AUTONAME numbers them (AVNA0001.S1P, one above the highest on the
  card); off, AETHER.S1P etc. is replaced (the old chain freed first).
- Touchstone v1, `# Hz S RI R 50`, the current sweep with the calibration
  applied when it is valid (the header says calibrated or UNCALIBRATED);
  S2P writes S12 and S22 as 0 and says so (one-path instrument).
- .CAL: binary, exact (magic AVNACAL1, the measurement settings, the
  standards for the sweep they were measured on); LOAD sets that sweep and
  re-solves. A file from a different settings layout is refused.
- FAT32 writing streams any length: clusters taken as bytes need them (no
  spare cluster at a boundary), linked in both FATs, FSInfo's free count
  kept; deletion frees the chain.

Checked on the maintainer's test card: S1P 3,844 bytes and S2P 7,370 bytes
(two clusters) read back as written; a synthetic calibration saved to
AVNA0001.CAL, cleared and loaded gave identical error terms at every point;
the LOAD menu lists the card's .CAL files. The test files were then
removed: 4 files and 67 clusters again, PATTERN.BIN and VERIFY.TXT intact.

## Stage 16: MEASURE modes (2026-11-11)

Phase 3 of the stock menu map. The map gives only the names; the maths are
our own, from circuit models, on the calibrated data. Results are drawn as
a block over the graph and printed by `measure`; Rl is the termination the
S21 modes assume, VF the cable's velocity factor (set here until a
TRANSFORM menu exists).

| Mode | From | Gives |
|---|---|---|
| L/C MATCH | S11 at the active marker, to the port impedance | up to four L networks (shunt or series element at the load), as L and C values |
| CABLE S11 | a cable open or shorted at the far end | lambda/4 frequency (unwrapped phase reaching -180 or 0), one-way delay = 1/(4 f), length at VF, Z0 from the reactance near lambda/8, loss at lambda/4 |
| SHUNT LC | S21 of a series RLC across the line | R at the notch, L and C solved from X = wL - 1/(wC) either side, f0 = 1/(2 pi sqrt(LC)), Q |
| SERIES L | S21 of a series element, at the marker | L, R, Q; self-resonance where X crosses zero |
| XTAL | S21 across fs and fp | fs and fp (parabolic peaks), Rm at fs, C0 from the admittance at the sweep start (B = wC0 [1 + r/(1 - (f/fs)^2)], r = (fp/fs)^2 - 1), Cm = r C0, Lm, Q |

Checked with exact model responses written into the sweep by the `point`
diagnostic (paused): a 20+j30 ohm load at 7.15 MHz gave four networks,
each of which transforms it to 50.00 ohm; a lossless 75 ohm stub with 5 ns
one way gave lambda/4 50.000 MHz, 5.000 ns, 0.989 m at VF 0.66 and Z0 75.0
ohm, open or shorted; R 2 ohm, 1 uH, 100 pF across the line gave f0
15.9155 MHz, 2.000 ohm, 1000.0 nH, 100.0 pF, Q 50.0; 1 uH + 0.5 ohm in
series gave 1.000 uH, 0.500 ohm, Q 346.3 (at 27.55 MHz); a crystal (10 ohm,
10 mH, fs 10 MHz, C0 4 pF) gave fs 9.999996 MHz, fp 10.031616 MHz (model
10.031613), Rm 10.00 ohm, Lm 10.00 mH, Cm 25.32 fF, C0 3.997 pF, Q 62855.
Two first versions were wrong and fixed: the cable delay from the phase
slope (biased when the line is not 50 ohm) and the notch frequency from a
parabola (skewed); both now come from exact relations.

## Stage 17: RAM, and stored traces A-D (2026-11-11)

Static RAM down 6.3 KB: sweep points reordered (the 64-bit frequency after
the floats: 32 bytes a point instead of 40, 3.2 KB) and the USB transmit
ring 4 KB -> 1 KB. Capture unchanged: 541,184 cycles for 6600 samples
(expected 541,118), inline DFT = reference DFT, HF repeatability median sd
0.0011 dB (raw thru, 8 sweeps).

**Stored traces A-D** (DISPLAY > TRACE > STORE A-D; `trace <n> store A-D`,
`trace clear A-D`): the active rectangular trace's values at that moment,
drawn dimmed in its source trace's colour and with that trace's scale while
its format is unchanged; 6.4 KB. Checked: S21 stored as A, then a -6 dB
S21 offset moved the live trace 6 dB below A.

**Tried and reverted: a half-size cosine table** (cos(x + pi) = -cos x,
4 KB more). The extra branch in the capture loop's three table lookups
pushed it past the 82 core cycles one ADC conversion allows: 650,382
cycles instead of 541,118, conversions missed, the reference collapsed
from ~570 to ~10 counts. Caught by `raw`'s cycle count before anything was
measured or committed. The capture loop has no spare cycles for that.

## Stage 18: TRANSFORM, the time domain (2026-11-11)

DISPLAY > TRANSFORM: TD ON, LP IMPULSE, LP STEP, BANDPASS, WINDOW (minimum,
normal, maximum: Kaiser beta 0, 6, 13), VEL FACTOR, and TD SPAN (ours);
console `transform [on|off|impulse|step|bandpass|window ..|span <s>]`.

No RAM for an FFT, so the response is evaluated directly at the displayed
times from the calibrated, windowed spectrum (about 40 ms a channel):

- Low pass: point k is harmonic k+1 of the step (set start = step; a
  warning says so otherwise), DC extrapolated from the first two points,
  real impulse h(t) = [X0 + 2 Re sum X_k e^(j 2 pi (k+1) df t)] normalised by
  the window's weight (an open peaks at 1); the step is the running sum,
  normalised by 2n+1 so it settles at the DC value. Range: half a period,
  1/(2 df).
- Band pass: complex sum over a whole period, 1/df, normalised by the
  window's weight.
- TD SPAN shows any part of that range at full resolution (the direct
  evaluation takes arbitrary times; an FFT could not).

Results sit in adc_buf above the 8 KB the drawing uses (graph strips are 16
columns now, text uses half the buffer), keyed on the capture counter, the
sweep and every setting that changes them, and recomputed before a frame,
never during one. The capture counter is incremented after the capture
loop (541,179 cycles for 6600 samples, as before).

Checked with an ideal line written in by `point` (harmonic sweep 125 kHz x
401, 20 ns one way, open): impulse peak 0.000 dB at 39.9 ns (40 ns, 10 ns
steps), 40.00 ns exactly with a 200 ns span; step +0.9986 (open) and
-0.9986 (short); band pass 0.000 dB at 39.9 ns; a second reflection of 0.3
at 120 ns shows at -10.5 dB. Smith and polar traces are not drawn in the
time domain; the readout gives time and distance at the velocity factor
(S11 halved for the round trip).

A first build showed noise in some strips: the key that decides a
recompute was compared byte by byte with uninitialised padding, so it
recomputed mid-frame into the drawing's buffer. Zeroed now, and a
recompute is refused while a frame is drawn.

## Stage 19: TX POWER, measured (2026-11-11)

STIMULUS > CFG SWEEP > TX POWER (2/4/6/8 mA; above 100 MHz the stimulus
MAX2871's APWR -4/-1/+2/+5 dBm), console `power [0-3]` (NanoVNA-D's name).
Only the stimulus changes, never the LO. The level is part of the sweep
settings, so a calibration at one level is not applied at another. Default
0, the level everything before was measured at.

Raw thru, level against level 0 (the S21 ratio should not move):

| Level | 50 kHz-55 MHz (gain x1) | 200 MHz-1 GHz (gain x1.9) |
|---|---|---|
| 1 | reference to 2211 counts, 1 point clipped, S21 up to +2.3 dB | 558-813 counts, no clip, within 0.03 dB |
| 2 | every point clipped, up to +3.8 dB | 6 of 11 clipped, up to -0.37 dB |
| 3 | every point clipped, up to +4.3 dB | all clipped, -1.7 to -2.4 dB |

The receiver has no headroom for more drive (the IF gain is already x1
below 100 MHz), so level 0 is the one to use; level 1 is clean above 100
MHz. The menu says so when a level is chosen. (This run used the high band
briefly: HF readings below 1.5 MHz need about 15 minutes to settle after.)

## Stage 20: CAL KIT, the standards model (2026-11-11)

CALIBRATE > CALIBRATE > CAL KIT: OPEN (C0-C3, offset delay), SHORT (L0-L3,
offset delay), LOAD (R, series L, offset delay), THRU DLY, IDEAL; console
`calkit [ideal|open ..|short ..|load ..|thru ..]`; kept by SAVE CONFIG; a
change re-solves the calibration in hand. Units: fF, 1e-27 F/Hz, 1e-36,
1e-45; pH, 1e-24 H/Hz, 1e-33, 1e-42; ps; ohm.

The solve uses each standard's actual reflection (e00 + G Gm e11 - G de =
Gm with G from the model, offsets as lossless 50 ohm lines), and the thru's
delay T is taken out of both port 2 terms: e22 = g / T^2 and e10e32 =
(S21m - e30)(1 - e11 g) / T, g being port 2's match seen through the thru.
With the ideal kit this is exactly the previous solve (the host's
calibrate.py still matches it).

Checked with a synthetic error box (e00 0.08+j0.03, e11 0.15-j0.1, tracking
0.85 with 200 ps), non-ideal standards (open 80 fF behind 30 ps, short 40 pH
behind 25 ps, load 50 ohm + 100 pH, thru 50 ps) and a 25 ohm + 1 nH DUT,
100 MHz-3 GHz: with that kit entered, R 25.0000 ohm and X = wL to 0.0001
ohm at every point; with the ideal kit, up to 3.0 ohm and 22.9 ohm off.

## Stage 21: expert settings (2026-11-11)

CONFIG > EXPERT: SPLIT, TCXO, VBAT OFFS, REMEMBER, SAMPLES, SET TIME, FLIP,
>MORE (DUMP FW, CLEAR CFG, >BOOTLOAD). Console: `split`, `tcxo`, `time`,
`sd save fw`. Kept by SAVE CONFIG: TCXO trim, VBAT offset, REMEMBER, the
cal kit, the touch map, flip.

- SPLIT (stock: THRESHOLD): where the MAX2871 pair takes over, 50-112.5
  MHz (112.5 is the MS5351M's top with even dividers >= 8 on a 900 MHz PLL);
  part of the sweep settings, so of calibration validity; the IF gain
  follows it. Thru 95-112 MHz on each path: all points ok, median sd 0.0006
  dB (MAX2871) and 0.0012 dB (MS5351M); raw S21 differs 0.2-0.4 dB between
  the paths, which is what the calibration takes out.
- TCXO: the measured TCXO frequency (or ppb); words are computed for
  f / (1 + ppb) and the tuned frequency reported as what comes out
  (rounded). The IF and ADC share the TCXO, so the detector is unaffected.
  +1 ppm: a 10 MHz request reports 10,000,000 Hz.
- REMEMBER: slot 0 follows the state, written when a checksum of what a
  slot holds has changed and then stayed for 20 s (console polling cannot
  wear the flash).
- SAMPLES: one capture at the active marker, 6600 conversions drawn as
  per-column ranges with the reference, port 1 and port 2 segments; with
  the thru on, port 1 is near flat and port 2 large, as they should be.
- SET TIME: the RTC runs on the 32.768 kHz crystal (it started); seconds
  since 2000 in the battery-powered domain, which kept time across a reset
  (to the second against the host), and across a power-off (switched off
  and USB unplugged for ~10 s by the maintainer: still to the second), so
  the chip's VBAT stays powered. SD files get the date and time.
- BRIGHTNESS (CONFIG): PA5, the backlight control, is also DAC channel 2.
  The maintainer watched it step from 3.3 V to 0 V and it dimmed
  gradually, so: 100% drives PA5 high as before, 80-20% are DAC levels on
  0.6-2.0 V. `backlight level <10-100>`; kept by SAVE CONFIG.
- DUMP FW: our image, 0x08004000 to its end (link.ld `_image_end`), to
  AVNAFW.BIN; read back byte-identical to the built image (152,532 bytes).
  Never the bootloader below it.

## Stage 22: USB hot replug; on-device calibration unplugged (2026-11-11)

**Hot replug: found and fixed.** A replug while the unit ran failed to
enumerate (error -71, device descriptor reads); a cold boot always worked.
Not the clock trim (restoring it changed nothing; Artery's RM: HICKCAL needs
a key to be written, and the ACC's trim never moved). A forced reconnect
from the console (`usb restart`) reproduced it with nothing unplugged, and
with the sweep paused the same reconnect worked every time: USB here is
polled, and a running sweep goes 6-20 ms without polling (synthesizer
settles, band changes, captures), while a host expects the new address
within 2 ms of SET_ADDRESS. A boot enumerates before the sweep starts.
Now:
- the background sweep waits while a host enumerates (a bus reset not yet
  followed by SET_CONFIGURATION, usually under 0.3 s): 9 forced reconnects
  while sweeping all enumerated (one single -71, retried by the host);
- USB runs from the TCXO PLL (exactly 48 MHz: USBDIV = PLL/1, HICK_TO_USB =
  0; the TCXO is started before USB at boot), not the HICK at its +/-1%
  factory accuracy; HICK with ACC remains the fallback without a TCXO;
- a watchdog: a bus reset not followed by configuration within 1.5 s
  restarts USB (pull-up off 50 ms, core reset), twice, then resets the chip
  (never with the jog held); `usb` shows the counters.

**On-device calibration with USB unplugged** (the maintainer, HF 101 points,
avg 4x, slot 1; checks saved as S1P/S2P to the card and read afterwards):
1.8-55 MHz short -0.009..+0.004 dB, open +/-0.002 dB, thru -0.003..+0.005 dB;
below 1.8 MHz the same pattern as the host calibration with USB connected:
the 50 kHz point off (short +0.133 dB, open -0.09 dB and 3.5 deg, load
-29 dB, thru 1.7 deg) and a +0.018 dB hump near 0.6 MHz. Unplugging USB
changes nothing: no ground loop through the PC. At 50 kHz the raw
directivity is only 5.7 dB, so the correction magnifies any change in how
a standard seats; the error falls as the directivity improves with
frequency. Agent-driven tests now run with the screen off (bench driver).

## Stage 23: low-band temperature: tracked with a lag; warning, gated correction (2026-11-11)

Two heat cycles with a short on port 1, the screen as the heater, the host
sweeping 50 kHz-2 MHz (40 points, avg 8) every 30 s with the screen off
between sweeps (bench driver), logging the MCU sensor and the touch
controller's TEMP0/TEMP1 alongside the raw S11:

| Run | Cycle | Room | Raw short, largest move |
|---|---|---|---|
| 1 (fit) | screen off 45 min, on 25 min | 70.0 F at the start, 68.5 F at the end | 0.137 dB and 1.1 deg at 0.3 MHz; 0.088 dB at 0.5 MHz; 0.014 dB at 1 MHz |
| 2 (check) | on 15 min, off 25 min, on 15 min | not read at the end | 0.083 dB and 0.59 deg at 0.3 MHz (RMS 0.053 dB) |

The low band follows the sensors with a delay. Each sensor was put through
a first-order lag (0-1800 s tried) and fitted, per frequency, on run 1; at
0.3 MHz the best lags were 240 s (TEMP0/TEMP1, 0.0035 dB RMS left) and 480 s
(MCU, 0.0055 dB). Run 1's coefficients at a 240 s lag, unchanged, were then
scored on run 2 (RMS of the corrected drift):

| f | Uncorrected | MCU sensor | TEMP1 |
|---|---|---|---|
| 0.15 MHz | 0.065 dB | 0.0050 dB (max 0.012) | |
| 0.3 MHz | 0.053 dB | 0.0037 dB (max 0.009); phase 0.027 deg | 0.014 dB; phase 0.073 deg |
| 0.5 MHz | 0.037 dB | 0.0028 dB | 0.011 dB |
| 1 MHz | 0.0054 dB | 0.0012 dB | 0.0025 dB |
| 1.95 MHz | 0.0064 dB | 0.0015 dB | |

The touch controller's readings fitted run 1 best and failed on run 2 (they
lose track when the screen goes off); the MCU sensor held through all three
parts of run 2. Not correctable: 50 kHz phase (7.6 deg in run 2, no sensor
predicts it; see below: it is not thermal). This revises stage 11, where the sensor was compared without
a lag and with the high band as the heater: a lag explains "kept moving
after the sensor settled", but high-band heat (local to the MAX2871s) has
not been checked against this model, so its own warning stays.

Built:
- the firmware keeps the MCU reading lagged 240 s (a reading every 2 s,
  between sweep points); `temp` prints it;
- a calibration records the lagged reading at each standard (the mean is
  the calibration's), kept by save/recall in flash slots (byte 3 of the
  calibration header, 1 = a float follows; older slots read as unknown) and
  in SD .CAL files (an optional 4-byte tail; older files read as unknown);
  `cal temp [mV]` shows it or sets it for a calibration restored over the
  console;
- a warning, on screen ("CAL on TEMP MOVED") and in `cal` / `temp`, when the
  lagged reading has moved more than 4 mV (`temp warn`) from the
  calibration's: about 0.02 dB and 0.12 deg at 0.1-0.3 MHz;
- a correction of raw S11, 0.1-2 MHz, from run 1's coefficients
  (0.0054 dB/mV and 0.026 deg/mV at 0.1 MHz, 0.0005 dB/mV at 1 MHz), **off
  by default** (`temp comp 1`, "TC" on screen). Before it can be turned on:
  an open and a load (directivity) and S21 checked the same way, and a heat
  run in a different room temperature; only reflection with a short and
  68.5-70 F were seen.
- the bench's host calibration (calibrate.py) records the same reading per
  standard and warns when a calibration is used more than 4 mV away.

Not thermal: **50 kHz phase moves in whole IF samples with the screen.**
Its 7.4-7.6 deg swings in both runs are steps of exactly one sample
(41/2000 of the 12 kHz IF, 7.38 deg): +1 when the screen came on in run 1,
-1 when it went off and back when it came on in run 2. Found in stage 24:
lost ADC conversions in the first capture after the UI has run; 50 kHz
was simply each sweep's first point.

Checks on the unit:
- the capture: (6600 - 1) x 82 cycles plus 223, not 63-66. Not from this
  stage: stage 21's build already took 222, two lost conversions (stage 24);
- the correction: with an identity calibration and the calibration's
  temperature set 10 mV below the lagged reading, corrected/raw matched
  the table within 1e-5 dB (e.g. 0.1 MHz -0.0535 dB, -0.258 deg), and was
  1 at 50 kHz and 2.05 MHz;
- readings between sweep points: 25 snapshots of a 30-point continuous
  sweep (avg 1, a reading every 2 s) scattered 0.0012 dB SD, max 0.0042 dB,
  against 0.0014 / 0.0071 dB for host scans without readings;
- save/recall of the temperature in a flash slot, the warning (threshold
  set to 0.01 mV), `cal put` reading as unknown.
- the SD calibration file's tail: a 5-point calibration given 1432.10 mV,
  saved through the menu (screen on briefly, with the maintainer's leave)
  as AVNA0001.CAL, 368 bytes (364 without the tail); after `cal reset`,
  LOAD restored it with 1432.10 mV, and it reported "temp moved" at once
  (the board read about 6 mV higher).
After a reset the lag starts from
that moment's reading, and stage 11 saw the sensor rise 3-5 mV after a
reboot while the low band stayed flat: the warning can be wrong for the
first several minutes after a reset or power-on.

## Stage 24: two ADC conversions lost per capture since stage 21; fixed and guarded (2026-11-11)

The capture loop reads each conversion within its 82-cycle period. Builds
by stage (`raw 1000000`, 6600 samples, expected 541,118 cycles):

| Build | Cycles | Over | Raw S11 / S21 at 1 MHz, the thru on |
|---|---|---|---|
| c962801 (stage 20) | 541,179 | 61 | 60.19 / -16.14 deg |
| 264229b (stage 21) | 541,340 | 222 | 67.54 / -1.38 deg |
| 47b36e2 (stage 23) | 541,341 | 223 | 67.58 / -1.38 deg |
| stage 24 | 541,177 | 59 | 60.23 / -16.07 deg |

From stage 21, every capture lost one conversion at each segment boundary
(reference to port 1, port 1 to port 2): +161 cycles, and raw S11 rotated
+7.36..+7.46 deg, S21 +14.76..+14.77 deg (one and two samples) at 0.3, 1
and 10 MHz alike. Stage 21 changed nothing in the capture; adding rtc.c
moved code, and (inferred, not traced) the boundary, two `pin_set` calls and the segment's
scaling, no longer fitted in one period. Consistent losses calibrate out,
so measurements made and calibrated on one build were right (the stage 23
thru check: 1.8-55 MHz -0.003..+0.004 dB). But the loop had no slack left:
on 05cf1ae, with the screen on, the first capture after the UI ran took
308 over (a third conversion lost), the next 222. In stage 23's heat runs
that was each sweep's first point, 50 kHz, and it followed the screen.
Modelled through the stage 23 hf55 calibration, one such capture at
1.8-55 MHz puts a thru 7.4 deg and up to 0.014 dB off, a short or open up
to 0.2 dB and 8 deg off, and a load's return loss down to 33.5 dB, with
nothing flagged.

Fixed:
- the boundary does no arithmetic and makes no calls: the segment's sums
  are stored and scaled after the loop, and the two pins are set by two
  stores of precomputed masks;
- the guard: a capture whose cycles show a lost conversion (over by one
  period or more; the fixed part is 57-65) is recaptured, up to three
  times, and the point is flagged `missed` if it never comes clean. `raw`
  prints `missed`, `info` the count of recaptures;
- calibrations carry the capture timing (CAPTURE_REV 2; 1 for stages
  21-23): flash slots in byte 3, bits 4-7, SD files in the magic's digit
  (AVNACAL2); an older one is refused (a slot's settings still load), and
  the bench's calibrate.py refuses a host calibration made under another
  timing. Stage 20 and earlier ran this timing too but carry no mark, so
  they are refused as well.

Checked on the unit: 59 over at 50 kHz, 1 MHz, 54 MHz, 100 MHz, 1 GHz and
6 GHz; 59 on every first and second capture after 10 UI redraws with the
screen on, and with the display sweeping; 57-65 in bracket mode (four
segments); inline and separate DFTs agree; raw phases back on stage 20's
within 0.1 deg. Slot 1 (the maintainer's, stage 22) and the stage 23 hf55
host session are refused and must be redone. The guard, on a throwaway
build delaying the first boundary by 120 cycles: on alternate captures,
`raw` showed `missed 2` on the delayed ones and a 5-point scan came back
all `ok` after 5 recaptures; on every capture, all 5 points were flagged
`missed` after 3 recaptures each. SD files under the new magic: checked
below.

The bench's hf55 host calibration redone on 359e704 (aether-fabric
bench/litevna/records, session `2026-11-11-fw359e704`): the raw standards
moved -14.7..-14.8 deg (thru S21) and -7.2..-7.5 deg (open, short S11)
from the stage 23 session, magnitudes within 0.03 dB: the two lost
conversions coming back out, nothing else. Corrected, a short with the
screen drawn (paused) against off differed by at most 0.004 dB anywhere
in 50 kHz-55 MHz, and a thru at 50 kHz with the display sweeping by at
most 0.003 dB and 0.06 deg; recaptures 0. The 50 kHz steps that followed
the screen on rev-1 builds were lost conversions, and a calibration need
not match the screen state. Still open: 0.3 MHz ramped +0.027 dB over a
few sweeps with the display sweeping, faster than stage 23's 240 s lag.

Slot 1 redone by the maintainer on 359e704 (HF 101 points, 50 kHz-55.05
MHz, avg 4x; open, short, load with the port-2 cable open, thru; no
isolation). Its own correction of the thru, left on and read straight
after with the screen off (`scan`, `data`, four sweeps averaged): 50 kHz
+0.0005 dB, -0.03 deg (stage 22: 1.7 deg); 0.6 MHz +0.005 dB (stage 22:
a +0.018 dB hump); 1.8-55 MHz -0.002..+0.002 dB, -0.05..+0.09 deg, S11
-48.9 dB at worst; no flagged points. The thru was the last standard, so
this checks the thru path only; the short, open and load were not re-read.

SD calibration files under the new magic, with the screen on: `sd save
cal` wrote AVNA0002.CAL, 6512 bytes, magic AVNACAL2. After `cal reset`,
`sd load` restored every standard and term (`cal get` of all five, 505
lines, byte-identical) and the calibration's temperature (1440.26 mV);
SD CARD > LOAD of the same file did the same. LOAD of AVNA0001.CAL
(AVNACAL1, stage 23) said "refused: made under an older capture timing"
and left the calibration in hand unchanged. The console's `sd load` said
"not a calibration file" for it; 9590723 names the refusal. On 9590723:
59 cycles over at 50 kHz, 1 MHz, 54 MHz, 100 MHz, 1 GHz and 6 GHz, and on
the first two captures after a redraw with the screen on, missed 0;
RECALL 1 gave the same 505 lines as before the reflash.

## Stage 25: a cold boot on battery; a hot plug after one (2026-11-11)

Found by the maintainer: with USB unplugged, a power cycle left the unit
restarting about every 5 s. Noise on the floating data lines read as a
bus reset; stage 22's enumeration watchdog took it for a host failing to
enumerate, restarted USB twice and then reset the chip, and every boot did
the same. A system reset is not a watchdog reset, so the boot guard never
counted it. Confirmed before the fix: `usb` chip-resets-for-usb went from 2
to 8 over a 30 s reproduction, plugged back in without powering off.

The same false reset also marked a host present, and the main loop handed
over to Zeenko's bootloader once a host had been seen with no console
configured and the clock past 10 s from boot. With the loop fixed, that
showed: plugging USB in more than 10 s after a battery boot went straight
to the bootloader (blank screen, 04b4:0008).

Fixed in cbda8fb and 7487574:
- a host counts only after 3 SOFs or a SETUP following a bus reset; without
  one the enumeration watchdog stands down (`usb` counts `noise-resets`
  and shows `host`). A real host sends an SOF every millisecond, and the
  USB clock runs from the TCXO, so the stage 22 hot-replug recovery still
  sees one;
- the 10 s no-console hand-over runs from when a host is first seen, not
  from boot, so a broken image plugged in at power-on still hands over.

Checked: power cycle on battery, up past 15 s, then USB plugged in: it
stayed up and enumerated as AetherVNA, `noise-resets 1`, `restarts 0`; a
console `usb restart` still re-enumerates; capture 59 cycles over at
50 kHz, 54 MHz, 1 GHz and 6 GHz, missed 0. On the way, a build (not kept)
timed the hand-over from `ms_ticks | 1`, which wraps when the tick is
even and handed over at once when a host appeared; Zeenko's bootloader
then looked stuck, because each reboot ran that build. Flashed over from
the bootloader.

## Recovery

**End every probe session with a real power cycle** (USB unplugged, switch
off), not just a reflash. The MAX2871 and MS5351M keep their registers until
power is removed, and stock does not rewrite all of them: after the MAX2871
tests, restored stock read the thru -3.35 dB / -28.9 deg off above 100 MHz
(raw S21, a step at its 100 MHz crossover, nothing below). A power cycle
brought the raw thru back to within 0.008 dB / 0.07 deg of the calibration-time
recording (2026-11-10).

0. On our firmware, `config erase` first (clears 0x08050000-0x0807FFFF,
   where our saved settings and calibrations live).
1. Our firmware's `bootloader` command, or power on with the jog held.
2. Write the stock image (`liteVNA64-260713.bin`) at 0x08004000 with the bench's V2-protocol flash tool, which follows Zeenko's documented DFU registers.
3. Zeenko's bootloader (0x08000000–0x08003FFF) and the option bytes are never
   written by anything here. Artery's ROM bootloader (BOOT0) is not used.

## Next

- Stage 1 (inputs only): done, results above.
- Stage 2a (I2C scan): done, MS5351M at 0x60 on PB10/PB11.
- Stage 2c: touch, display, backlight and jog mapped; MAX2871 not found by
  MUX/LD response.
- Stage 6: repeatability matches or beats stock (thru +/-0.006 dB, short
  +/-0.0046 dB, 1 MHz-1 GHz).
- Stage 7: sweep, console and calibration on the device, 50 kHz-6.3 GHz.
- Stage 8: display UI built, starts at power-on; to be confirmed by eye.
- Stage 9: settling, averaging and the detector tuned for accuracy.
- Stage 10: HF band tested; the MAX2871 pair's heat found and kept off for HF work.
- Stage 11: first full calibration; USB zero-length-packet fix; isolation
  found to be the noise floor; low-band temperature drift below 1.5 MHz.
  Next: saved settings and calibration in flash, touch input, an open/short
  level check above 1 GHz, the near-integer MAX2871 states, the low-band
  drift (characterised: not tracked by the MCU sensor; recalibrate near the
  measurement below 1.5 MHz; revised in stage 23: tracked with a 240 s lag).
- Stage 12: stock-style UI with Smith chart, menus, touch and jog, console
  mirror and screen capture; menu tree after the stock map, phase 1.
- Stage 13: microSD on SPI1 with chip select PB9; FAT32 read and write
  checked against the maintainer's test card.
- Stage 14: save/recall slots 0-6 and config in flash; one menu font size.
- Stage 15: SD CARD menu: S1P/S2P Touchstone, BMP screenshots, calibration
  files and LOAD.
- Stage 16: MEASURE modes (L/C match, cable, shunt LC, series L, crystal).
- Stage 17: stored traces A-D. Stage 18: TRANSFORM (time domain).
  Next: brightness, TX power, cal kit, expert settings. Next: touch map, settings and calibration in flash.
- Stages 19-22: TX power, cal kit, expert settings, USB hot replug.
- Stage 23: low-band drift tracked by the MCU sensor with a 240 s lag;
  calibrations record it and warn; a correction is built, off until validated.
- Stage 24: two conversions lost per capture since stage 21: fixed, guarded,
  calibrations marked with the capture timing (older ones refused).
- Stage 25: no reset loop on a cold boot with USB unplugged; a hot plug after
  a battery boot enumerates instead of handing over to the bootloader.

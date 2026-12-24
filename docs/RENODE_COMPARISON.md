# 3H scenarios: this emulator against the Renode suites

The firmware repository runs its simulation scenarios as Robot suites on
Renode 1.16.1 (`sim/renode/tests/*.robot`). Each suite listed here has a
Rust port in `crates/purifier/tests/`, step for step, against the same
firmware image. The images are not vendored: the tests read them from the
environment (`PEMU_APP3H_SIM_ELF`, `PEMU_APP3H_ELF`,
`PEMU_APP3H_BRAKE_ELF`, `PEMU_APP3H_PARAMS_UNKNOWN_ELF`, and the builds
the firmware's `cargo xtask sim` makes for two suites:
`PEMU_APP3H_FAULT_ELF` = features `sim,sim-fault-inject`,
`PEMU_APP3H_BRAKE_FAULT_ELF` = `sim,sim-fault-inject,fan-brake`,
`PEMU_APP3H_CURVE_ELF` = `sim,sim-curve-forced`) and are skipped when
unset. Test names are the Robot scenario names in snake case.

Where the two emulators disagree, the table says which one the hardware
evidence in the firmware repository supports, or that there is none.

## Results

| Suite | Rust port | Scenarios | Pass here |
|---|---|---|---|
| safety.robot | tests/safety.rs | 17 | 17 |
| climate.robot | tests/climate.rs | 5 | 5 |
| nv.robot | tests/nv.rs | 6 | 6 (3 with longer waits) |
| pm.robot | tests/pm.rs | 11 (+1 new) | 12 (5 with longer first waits) |
| display.robot | tests/display.rs | 7 | 7 (frames pixel-exact against the goldens) |
| touch.robot, button.robot | tests/keys.rs | 3 + 6 (+1 new) | 10 (compare-0 scenario inverted, see below) |
| buzzer.robot | tests/buzzer.rs | 5 | 5 (2 with longer waits) |
| input.robot | tests/input.rs | 9 | 9 |
| (none) | tests/leds.rs | 2 new | 2 |
| (none; Renode has no reader) | tests/rfid.rs | 8 new | 8 |
| nv.robot (extension) | tests/nv.rs | +1 new (tag fitted) | 1 |
| (none; stock image) | tests/stock_v17.rs | 4 new | 4 |
| (none; Renode erases at once) | tests/flash.rs | 3 new | 3 |
| smoke.robot | tests/smoke.rs | 4 | 4 (erased loader sectors, see below) |
| handoff.robot | tests/handoff.rs | 3 | 3 |
| update.robot | tests/update.rs | 3 | 3 (one wait plus the flag erase time) |
| bootattempt.robot | tests/bootattempt.rs | 5 | 5 |
| link.robot | tests/link.rs | 5 | 5 (3 with longer first waits) |
| events.robot | tests/events.rs | 6 | 6 |
| filter.robot | tests/filter.rs | 8 | 8 |
| fault.robot | tests/fault.rs | 24 | 24 (UDF log and HardFault entry differ, see below) |
| curve.robot | tests/curve.rs | 2 | 2 (wait for the EEPROM read-out first) |
| (none; Renode has no reader) | tests/rfid.rs | +1 new (fixed password) | 1 |
| e2e_update.robot | tests/e2e_update.rs | 7 | 7 (copy time added to three waits); the upgrade scenario found an ESP32 bug, see below |
| products.robot | tests/products.rs | 3, on 4 boards, from ELF and packed file (+10 new) | 24 + 10 |
| e2e_emu.robot | not applicable | 7 | - |

All 20 suites of `sim/renode/tests` at bd01619 hold 143 scenarios: 136
are ported here; `e2e_emu.robot` (7) runs the real ESP32 image in
Espressif's esp-emu, a second emulator this repository does not drive.
The inputs of `e2e_update.robot` are all the firmware repository's own:
the stand-in loader and stock application of `sim/standin`, the packed
sim build signed with a key drawn for the run, and the ESP32-side process
`sim/e2e/build-host.sh` builds from the ESP32 sources
(`PEMU_E2E_STANDIN_DIR`, `PEMU_E2E_APP_SLOT`, `PEMU_E2E_APP_KEY`,
`PEMU_E2E_HOST`).

Four suites check things that exist only in Renode's fan model and have
no counterpart here: the teardown "Model Shadow Should Match Timer"
compares the model's copy of the TIM5 registers with the registers; this
fan follows the timer's output waves and keeps no copy. The fault suite's
gate observations (feeds, writes to the stopped deadline count, gate
stops) come from a write watch on TIM4/TIM5 and TIM4's TRGO history
(`System::watch_writes`) instead of the fan model.

## Disagreements

### First motor start ~2 s after boot instead of within 1 s (safety)

The firmware reads the whole 8 KiB EEPROM twice before it starts the
motor. Here I2C1 runs at the configured 100 kHz with byte times (9 SCL
periods per byte), so the read-out ends about 1.98 s after reset; Renode's
I2C completes every byte at once, so its first start is well within the
suite's 1000 ms limit. The ports wait up to 3000 ms for the first clock.
Evidence: the physics of the bus (FT24C64A at 100 kHz, `PINMAP_AC-M6-B01.md`)
supports this emulator; no bench capture of the boot-to-first-clock time
exists in the repository.

### The EEPROM read-out takes bus time (nv)

The same cause as above, seen from the settings side. Each full 8 KiB pass
takes about 0.84 s here and none in Renode, so:

| Scenario | Renode | Here |
|---|---|---|
| A read glitch is caught by the second pass | recognised within 3 s | recognised at ~3.8 s (third pass) |
| A stored Off never runs the motor, even with a slow read-out | `power=false` within 3 s | at ~3.8 s; the motor stays off throughout |
| An EEPROM that never reads the same twice ... the bus stays in use | first T/RH reading before 1.3 s | at ~2.7 s |

In the last one the firmware's claim holds (the pauses between read-outs do
release the bus) but the first T/RH fetch falls inside the second pass: the
periodic start command goes out in the first pause and the fetch a period
later finds the bus taken. On the board the passes take bus time as here,
so the 1.3 s bound looks Renode-only; there is no bench measurement of it.

### PM sensor model: first motor start and header 0x43 (pm)

Waits that span the first motor start get 2 s more (the read-out above).
Renode's model only transmits; this one also answers the Cubic requests a
header-0x43 sensor gets (bench behaviour in `DRIVER_PMS.md`): the stream
stops at the first request and comes back after the firmware's 1 s SET
pulse. All pm.robot scenarios pass with it. One added scenario checks the
identity path Renode cannot run: three requests, serial number on 91:13,
the stream back, and the value reported with the calibration divided out.
The version string, serial number and coefficient in the model are the
bench values from the document, except the serial number, which is
synthetic.

### The sim build's log channel masks interrupts long enough to lose MIIO replies

The sim build sends defmt frames on USART2 from inside a critical section
(`boards/board-3h/src/sim_log.rs`), busy-waiting on TXE at a nominal
115200 baud. With byte times on USART2 a typical log line keeps interrupts
off for about a millisecond; a 3-byte host reply on USART1 (115200) arriving
in that window overruns (SR showed ORE|RXNE|IDLE, only the first byte
read), the link waits out its 1 s reply timeout, and a `get_properties`
sent meanwhile is ignored. `climate.robot`'s silent-sensor scenario hit it
(the `th bus errors` warnings coincide with host replies). Renode's UARTs
send in zero time, so it never shows. The file itself calls the channel
Renode-only and notes that a real UART would need the baud rate.
By default the board now makes USART2 zero-time as Renode does
(`Options::instant_log_uart`); with it off the loss is reproducible.
Evidence: none on hardware (the hardware build has no such logger); the
mechanism is the documented behaviour of a blocking UART in a critical
section.

### defmt slices

Not an emulator difference, a tool note: defmt 1.x encodes the length of
`str`, `[u8]` and `[T]` as a 4-byte usize, and a `[T]` carries its element
format once. The decoder in `crates/purifier/src/defmt.rs` follows that;
the suites' log checks (`nv:`, `pm:`, `motor:`) run on it.

### Blocking SPI to the panel delays the beep task (buzzer)

`buzzer.robot`'s update-hold scenario expects the tone gone 10 ms after
`down update_fw`. The key press that started the chirp also redraws the
panel: a 6 KiB frame sent by `oled::Bus::send` with blocking SPI at 7 MHz
(SPI2 BR = fPCLK/4, PCLK1 28 MHz, from the registers), about 10 ms of
thread mode in which the beep task cannot run. The tone stops 14.4 ms after
the line here; the port waits 20 ms. The same panel frame, plus the
debounce (30 ms at a 10 ms poll), puts a press's chirp at 43 ms instead of
Renode's < 40 ms. Renode's SPI takes no time. Evidence: none on hardware;
the bus time follows from the register settings and RM0402 §28.
During the first ~2 s the EEPROM read-out (above) adds ~18 ms more, so the
scenario starts after it.

### A timer compare value of 0 (button)

`button.robot`'s last scenario documents a Renode 1.16.1 defect: CCR = 0
never matches, so embassy's time driver stalls unless a repair model
rewrites it. Here TIM2 follows RM0402 §17.3.7 (the compare matches when
the counter wraps to 0): the same stimulus shows the timers going on and
the press arriving (`thread_mode_timers_survive_a_compare_value_of_zero`).
Evidence: the reference manual; no hardware run of the scenario.

### The update hand-over resets the chip

`down update_fw` ends in `update_entry::enter`: the sector-2 flag
protocol, then SYSRESETREQ. The emulator now resets the chip
(`Mcu::system_reset`): every peripheral at its reset value (DBGMCU and
the backup domain kept, RCC_CSR gets SFTRSTF|PINRSTF), SRAM and flash
kept, and the core halted, which is how Renode 1.16.1 leaves it and how
the stock loader looks from outside while it waits for an update
(`Options::after_reset`, or `AfterReset::Boot` to start the application
again). The update-hold scenario checks the flag byte, VTOR and TIM5 ARR
after the reset as `update.robot` does.

Writing the flag found an emulator bug: FLASH_CR kept its reset LOCK bit
in the stored value, so the firmware's read-modify-write after unlocking
locked the interface again and the flag write was reported as an
unmodelled flash store. Fixed, with a unit test.

### Filter tag: a CPU bug found, and the EEPROM is written at start

Renode has no CLRC663 model, so the tag path never ran there. Here
(`devices/clrc663.rs`, an NTAG213 behind a CLRC663-family reader; the
module lists which parts rest on the bench, the datasheets or ISO/IEC
14443 alone) it runs, and it found an emulator bug: LDREX/STREX added
their 8-bit offset in bytes instead of words (ARMv7-M A7.7.52/167:
imm32 = imm8:'00'). The firmware's `TARGET[32].swap` (the tag UID cell) then
landed on `TARGET[8]`, and the save loop wrote the UID over
`AQI_THRESHOLD_GOOD_H` (0x01F4) and `LEVEL_SPEED[0]` (0x0200). Fixed, with
an ISA test. The same line is in the SweeperSim core this crate came from.

With a tag fitted the firmware records its UID at EEPROM 0x0400/0x0404
at start (DRIVER_RFID.md), so nv.robot's "never written" holds only
without a tag, which is how the suites run and the board's default
(`Options::filter_tag` false). `a_fitted_filter_tag_is_recorded_in_the_eeprom`
covers the other case.

### The stock v17 image (no Renode counterpart)

The suites run only the project's firmware. `tests/stock_v17.rs` boots
the stock v17 flash read-out (loader plus application, private, named by
`PEMU_V17_FLASH`, never vendored) through its own loader, strict. It
needed models the project's build never touches: the DMA streams (MIIO
receive on DMA2 stream 2, transmit on stream 7, the particle sensor on
stream 1), the RTC on the LSI, the backup domain (DBP, BDRST), the
independent watchdog it starts and feeds, TIM1/TIM8 master modes nobody
listens to, and the flash alias at address 0, which it reads through a
null pointer about 4.5 s after start. With those it runs 0 unmapped and
0 unmodelled for 40 s, answers the link, turns the fan on from
`set_properties 2 2 true` and reports a corrected PM2.5 from the sensor.

Two observations, no hardware evidence either way:

- A `set_properties 2 2 true` that arrives during the display start-up
  (first ~3 s) is acknowledged with result 0 and has no effect. The test
  waits 12 s.
- With a tag fitted the stock image reads it behind its password. Earlier
  versions of the reader model stopped a StopRx timer only at the end of an
  answer. The firmware's timer then ran out during the answer, and it took the
  tag for missing.

### Flash erase time and interrupted erases (no Renode counterpart)

Renode erases a sector at once. Here the busy time follows the sector
size and CR.PSIZE (datasheet typical values: 16 KiB x8 400 ms, x16
300 ms, x32 250 ms; 64 and 128 KiB likewise). The firmware erases the
update flag sector with PSIZE x8, so the hand-over's erase takes 400 ms,
not 250 ms as before; `update_hold_silences_the_panel` still passes.

A reset during an erase leaves the sector as `Mcu::torn_erase` says:
erased in address order in proportion to the elapsed time (default),
fully erased, or untouched. Silicon leaves it undefined; these are
choices for fault-injection tests, not measurements. `tests/flash.rs`
resets the board through NRST 100 ms into the hand-over erase: a quarter
of the sector is erased, the flag byte is never programmed and the core
waits.

### The remaining suites (smoke to curve)

Ported scenario for scenario; no assertion is weaker. Where a value
differs it is listed here with the reason.

| Scenario | Renode | Here | Evidence |
|---|---|---|---|
| smoke: Boots From The Primary Slot | `0x08000000` reads 0 | reads `0xFFFFFFFF` | Renode's flash starts zero-filled; erased flash reads all ones. Both say the image wrote nothing below the slot. |
| update: The Same Path Works For A Host That Never Probed Service 91 | flag programmed within 1500 ms | at 1530 ms; the port allows 1500 ms + the sector-2 erase time (400 ms) | Renode erases at once; the part takes up to 400 ms (16 KiB sector, x8; the datasheet's erase times, `flash::erase_us`). Stop 130 ms, standstill, erase, flag. |
| link: S5, S4, S1 (first clock) | within 1000 ms | up to 3000 ms (`FIRST_START_MS`) | the EEPROM read-out, as for safety above |
| curve: both | caps bit 2 1000 ms after the link is up | after the EEPROM read-out (~1.98 s), then 1000 ms | same cause: the curve is qualified once the EEPROM is read |
| fault: S3a Undefined Instruction | log `unexpected interrupt -10` | log `fault: HardFault` | Renode delivers the disabled UsageFault through DefaultHandler. The core escalates it to HardFault (ARMv7-M priority escalation: UsageFault is off at reset, SHCSR.USGFAULTENA), as the scenario's own documentation says hardware does. |
| fault: S3a HardFault Entry With An Exhausted Stack | PC and SP set in thread mode | PC and SP set at the HardFault's level (IPSR 3, priority -1), no frame pushed | In thread mode a pending interrupt can enter before the handler's first instruction and stack below SRAM (it did here: the deadline tick). In a real HardFault nothing at a programmable priority preempts. The scenario's checks are the same. |
| fault: Three Faulting Starts End In The Loader Window | RunEpisodes is 0 | no new episode since the fourth entry | Renode resets its fan model with the machine; this fan counts from power-on. |

Porting the fault suite found five emulator bugs, all fixed with unit
tests:

- the defmt decoder read `Display2Format` arguments (`{=__internal_Display}`)
  as length-prefixed strings; they are text ended by 0xFF, so every panic
  message decoded as `<?>`;
- ICSR.VECTACTIVE returned the low bits last written to ICSR, not the
  active exception: the firmware's DefaultHandler reported "unexpected
  interrupt -16" for line 85;
- a byte store to an NVIC IPR word at a 4-byte boundary (as CMSIS and
  embassy `set_priority` do) was written as a whole word and cleared the
  priorities of the next three lines: line 85 ended at 0, above the
  critical-section mask;
- NMI and HardFault ranked 0 and 1 in the same space as programmable
  priorities, so a priority-0 interrupt preempted HardFault and tied with
  NMI; they now rank -2 and -1;
- UDF stopped the core even with exception delivery on; it now raises
  UsageFault or, disabled or masked, HardFault with the UDF's address
  stacked (CFSR.UNDEFINSTR, HFSR.FORCED).

The hw and sim images' 30 s traces are unchanged by these fixes
(b37c95e6d1261bbe, d7e23abd7edd1218).

### The other boards (products)

The three scenarios run on the Elite, 4, 4 Pro and Smartmi with the checks and
limits of the Robot file, and pass on every board from both images. Nothing
was lengthened and no verdict differs. The boards are in BOARDS.md. What the
models show and Renode's do not:

| Point | Renode | Here |
|---|---|---|
| Particle frame | arrives at once | 32 bytes at 9600 Bd take 33 ms |
| Fan and its tach | not modelled on these boards; the timer registers are read | the same registers, and a fan that follows the clock, with a delay and inertia that are placeholders |
| Change of the fan clock | invisible | the HAL stops the timer for about 1 us; the fan rides through it |
| Panel command 0xCB of the SSD1327 boards | ignored | counted as one unknown command: it is not in the controller's datasheet |

New here: 15 s with every device at its own pace on each board, and the top
Favorite level, which the 4 and 4 Pro allow only with a filter tag, and each
board through the co-simulation interface, with a power cut.

### The end-to-end update (e2e_update)

The test drives the update host process in lockstep with the MCU as
`E2eUpdate.py` does (20 ms steps, 2 ms while blocks flow), with the MCU
booting from its own flash: stand-in loader, flag, primary slot. A power
cut is a reset with PORRSTF|BORRSTF, SRAM zeroed and an erase under way
torn; the write trap is a debug watchpoint on COPY_MIDDLE.

Two things the stand-ins need that the part does not do, both opt-in for
USART1 in this test only (`F4Hub::uart_rx_fifo`, unit test
`usart_receive_overruns_unless_the_fifo_mode_is_on`):

- the stand-ins poll RXNE once per 1 ms tick (WFI between polls, RXNEIE
  off). On the part the single receive register overruns; the first
  attempt here lost the `down update_fw` line and the sender ended with
  `not-accepted`. Renode's UART queues every byte;
- they keep the reset clock (HSI 16 MHz, documented in
  `sim/standin/README.md`) with the divisor 0x1E6 meant for the stock
  loader's PLL clock: 32.9 kBd, not 115200. Paced at BRR the transfer
  reached 99 % at 90 s. In the FIFO mode bytes arrive at the sender's
  115200 Bd.

| Scenario | Renode | Here | Evidence |
|---|---|---|---|
| Stock Application Should Be Running, This Firmware Should Be Running, after a transfer | 3000 / 15000 ms | + the copy time: sectors 3-5 erased (3.6 s, x8 typical) and one program operation per byte (16 us each): +3.7 s for the stock stand-in, +6.4 s for this firmware | Renode's flash operations take no time; the loader copies a byte per operation (STOCK_BOOTLOADER.md sections 6-7) |
| Power cut during the copy: trap | within 2000 ms | within 2000 ms + the three erases (3.6 s) | same |
| **Upgrade From The Stock Application To This Firmware** | `verdict == 'confirmed'` | `confirmed`; **`mismatch`** before the ESP32 fix | see below |

The upgrade failed on a timing that Renode cannot show, until
Xiaomi-ESP32-Matter 6c395a2 fixed it. The transfer ends
at 36.66 s; the ESP32 side marks the MCU restarted and queues its probe
of 91:1. The bootloader then erases and copies for about 8 s and sends
nothing, so the probe is never sent and its RPC times out after 4 s
(`MIOT_RPC_MS`, `main/miot_protocol.h`): at 40.68 s the ext state is
`absent` and `stm32_update_link_observe` returns `MISMATCH`, which
stands ("a verdict stands"). The firmware starts at 44.62 s, is probed
again, reports 91:4 `175504,efd655e9` and 91:5 `0.0.0+00000001`, which
match the image sent, but the verdict stays `mismatch`. With typical
datasheet flash times the copy of a 175 KiB image is 6.4 s or more, so
on a unit the ESP32 would report a successful install as a mismatch.
The fault was in the ESP32 firmware (the 4 s probe deadline counted
while the MCU was copying), not in the emulator. A probe that was never
sent now counts as no answer yet and is asked again.


# Timing in the 3H scenarios

The scenarios in `crates/purifier/tests/` and in Xiaomi-STM32-Embassy's
`sim/cortexsim/tests/` wait for buses and flash operations that take time, as
on the part. This page gives the reason for each such wait, and for the
settings the test images need. The times follow from register settings, the
manuals and typical datasheet values. None was measured on a board.

## EEPROM read-out bus time

The firmware reads the whole 8 KiB EEPROM twice before it starts the motor.
I2C1 runs at the configured 100 kHz with 9 SCL periods per byte, so a pass
takes about 0.84 s and the read-out ends about 1.98 s after reset.

- **First motor start** (safety, link, fault, pm): up to 3000 ms
  (`FIRST_START_MS`), or 2 s more on a longer wait.
- **Curve:** the board qualifies the curve once the EEPROM is read, so the
  scenarios wait for the read-out first.
- **A read glitch, or a slow read-out** (nv): settled by the third pass, at
  about 3.8 s.
- **First temperature reading while the EEPROM never reads the same twice**
  (nv): about 2.7 s. The start command goes out in the first pause between
  passes, and the fetch a period later finds the bus taken.
- **Buzzer:** the read-out holds the control task for about 18 ms, so the
  update-hold scenario starts after it.

With a filter tag fitted the firmware writes the tag's UID to EEPROM
0x0400/0x0404 at start (DRIVER_RFID.md in the firmware repository). "Never
written" therefore holds only without a tag, which is the board's default
(`Options::filter_tag` false).

## Panel frames and the beep task

A key press redraws the panel: a 6 KiB frame sent with blocking SPI at 7 MHz
(SPI2 BR = fPCLK/4, PCLK1 28 MHz), about 10 ms in which the beep task cannot
run.

- The tone stops 14.4 ms after `down update_fw`; the scenario waits 20 ms.
- A press's chirp starts after the 30 ms debounce at a 10 ms poll plus the
  frame, at 43 ms.

## Flash erase and copy

The busy time follows the sector size and CR.PSIZE (typical values: 16 KiB x8
400 ms, x16 300 ms, x32 250 ms; 64 and 128 KiB likewise).

- **Update hand-over:** the firmware erases the flag sector with PSIZE x8.
  The scenario allows 1500 ms plus the 400 ms erase.
- **The loader's copy** (e2e_update): sectors 3 to 5 erased (3.6 s) and one
  program operation of 16 us per byte. That is 3.7 s for the stock stand-in
  and 6.4 s for this firmware, added to the limits after a transfer. The
  loader sends nothing meanwhile, so the ESP32 side must treat a probe it
  could not send as unanswered, not as a silent MCU.
- **A reset during an erase** leaves the sector as `Mcu::torn_erase` says:
  erased in address order in proportion to the elapsed time (default), fully
  erased, or untouched. Silicon leaves it undefined; these are choices for
  fault injection.
- **Unwritten flash** reads 0xFF, so `0x08000000` reads `0xFFFFFFFF` when only
  the slot is loaded.

## Resets and faults

- `down update_fw` ends in SYSRESETREQ. `Mcu::system_reset` puts every
  peripheral at its reset value, keeps DBGMCU, the backup domain, SRAM and
  flash, and sets SFTRSTF and PINRSTF. By default the core then waits, as a
  loader looks from outside; `AfterReset::Boot` starts the application again.
- An undefined instruction is logged as `fault: HardFault`: UsageFault is off
  at reset (SHCSR.USGFAULTENA), so the core escalates it.
- The scenario that enters HardFault with an exhausted stack sets PC and SP at
  the HardFault's own level (IPSR 3, priority -1) with no frame pushed. In
  thread mode a pending interrupt could enter first and stack below SRAM.
- The fan counts run episodes from power-on, not from the last reset.

## Serial lines

- **The log channel:** the sim build sends defmt frames on USART2 from inside a
  critical section. At the baud rate a log line would mask interrupts for about
  a millisecond, long enough to overrun a host reply on USART1. By default
  USART2 therefore takes no time (`Options::instant_log_uart`).
- **The update stand-ins** poll RXNE once per 1 ms tick and keep the reset
  clock with a divisor meant for the stock loader's PLL clock (32.9 kBd). The
  update test opts in to a receiver that queues bytes at the sender's rate
  (`F4Hub::uart_rx_fifo`). The part has one receive register and overruns.
- **The particle sensor** answers the Cubic requests a header-0x43 sensor gets:
  the stream stops at the first request and comes back after the firmware's
  1 s SET pulse. A 32-byte frame takes 33 ms at 9600 Bd.

## The stock image

`tests/stock_v17.rs` boots a private read-out of the stock v17 flash, named by
`PEMU_V17_FLASH`, through its own loader. A `set_properties 2 2 true` that
arrives during the display start-up (the first 3 s or so) is acknowledged with
result 0 and has no effect, so the test waits 12 s.

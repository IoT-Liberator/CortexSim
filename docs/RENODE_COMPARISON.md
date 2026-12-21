# 3H scenarios: this emulator against the Renode suites

The firmware repository runs its simulation scenarios as Robot suites on
Renode 1.16.1 (`sim/renode/tests/*.robot`). Each suite listed here has a
Rust port in `crates/purifier/tests/`, step for step, against the same
firmware image. The images are not vendored: the tests read them from the
environment (`PEMU_APP3H_SIM_ELF`, `PEMU_APP3H_ELF`,
`PEMU_APP3H_BRAKE_ELF`, `PEMU_APP3H_PARAMS_UNKNOWN_ELF`) and are skipped
when unset.

Where the two emulators disagree, the table says which one the hardware
evidence in the firmware repository supports, or that there is none.

## Results

| Suite | Rust port | Scenarios | Pass here |
|---|---|---|---|
| safety.robot | tests/safety.rs | 17 | 17 |
| climate.robot | tests/climate.rs | 5 | 5 |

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

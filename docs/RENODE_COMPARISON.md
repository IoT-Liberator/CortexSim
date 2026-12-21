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
| nv.robot | tests/nv.rs | 6 | 6 (3 with longer waits) |
| pm.robot | tests/pm.rs | 11 (+1 new) | 12 (5 with longer first waits) |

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

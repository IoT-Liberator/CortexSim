# Co-simulation

A co-simulation server puts an emulated board in the hands of another
program: a test harness that also runs the other end of a serial line, such as
a radio module, and moves the bytes and the time between the two.
`tools/cortexsim_cosim.py` is the client for Python.

The protocol and the server are in `cortexsim-host`; the boards are the
program's that serves them. `cortexsim-cosim` (`crates/runner`) serves one
synthetic board, `synthetic`: an STM32F412RE with a contact on PB4 and an
SHT3x and a 24C64 on I2C1.

```
cargo build --release -p cortexsim-run --bin cortexsim-cosim
target/release/cortexsim-cosim              # requests on stdin, replies on stdout
target/release/cortexsim-cosim --tcp 0      # one connection on 127.0.0.1; prints "listening on 127.0.0.1:PORT"
```

One process is one board. The end of the input or `quit` ends it with exit
code 0. The TCP port listens on the loopback only and has no authentication;
a request can name any file the process may read.

## Rules

- One JSON object per line in each direction, one reply per request, in
  order. `id` (any value) comes back as it was. Numbers are integers;
  addresses are numbers or strings like `"0x08008000"`; bytes are strings of
  hexadecimal digits.
- A reply has `"ok":true`, or `"ok":false` with
  `"error":{"kind":...,"message":...}`. Unknown operations, unknown fields and
  values out of range are errors.
- **Nothing is dropped in silence.** Every byte of every USART, every reset
  and every trap is in the reply of the `run` it happened in. When the core
  stops (an access no model covers, an instruction it cannot execute), that `run` is an error, still with everything up to the stop, and so is every
  later `run` until `reset`, `power_cut` or `open`. A fault the firmware has a
  handler for is the firmware's to deal with, as on the part. The emulator has
  no lockup state: a HardFault handler that faults itself is entered again until
  its stack leaves the RAM, and that is the `strict` error reported.
- **Virtual time is exact.** After `run` by 20 ms the clock is 20 ms further.
  The clock counts from `open` and goes on through resets and power cuts.
- **The same requests give the same replies**, byte for byte, on any machine
  and at any speed. With no bytes going in, the step length changes nothing
  in what the MCU sends or when.

Error kinds: `request` (the request is wrong), `state` (not possible now),
`load` (an image that does not fit), `strict`, `fault`, `stop` (the core
stopped; `pc`, and `addr` for `strict`), `internal` (a failure of the emulator
itself; the process ends with exit code 1).

## Operations

| `op` | Fields | Reply |
|---|---|---|
| `hello` | | `protocol` (1), `version`, `boards` |
| `open` | `board`, `image`, and optionally `start`, `after_reset`, `eeprom`, `rx_fifo`, `stop_on_strict` | `chip`, `flash`, `ram` (address, size), `uarts`, `link_uart`, `inputs` |
| `run` | one of `ns`, `us`, `ms`, `until_ns` | see below |
| `send` | `uart`, `hex`, optionally `at_ns` | |
| `read` / `write` | `addr`, `len` / `hex`: flash or RAM, up to 1 MiB | `hex` |
| `reg_read` / `reg_write` | `addr`, optionally `size` (1, 2, 4), `value` | `value` |
| `trap` | `addr`, optionally `len` | |
| `release` | | |
| `reset` | the NRST pin | |
| `power_cut` | | |
| `eeprom_read` / `eeprom_write` | `addr`, `len` / `hex` | `hex` |
| `eeprom_blank`, `eeprom_counts` | | counts: `reads`, `read_bytes`, `data_writes`, `write_cycles`, `busy_nacks`, `aborted_writes` |
| `set` | `name`, `value` | |
| `get` | | `values` |
| `regs` | | `r` (r0 to r15), `at` (the PC with its symbol) |
| `status` | | clock, `halted`, `held_at_trap`, `stopped`, counts, `not_yet_received` |
| `quit` | | |

**open** puts a new unit at power-on, at time 0. `image` is a list of parts,
loaded in order: `{"elf":PATH}`, `{"bin":PATH,"at":ADDR}` or
`{"hex":BYTES,"at":ADDR}`. A whole flash image goes to 0x08000000. The core
starts from the vector table at `start`. Without `start` that is the
beginning of the flash if the image has something there, and otherwise the
board's `app_vectors`, where its own loader would hand over. `after_reset`
says what runs after a reset: `boot` (the same vector table; the default when
starting from the beginning of the flash) or `halt` (nothing: the loader that
would run is not in the image; the default otherwise). `eeprom` is the whole
contents; without it the EEPROM holds what the board puts there at power-on
(the synthetic board: erased).
`stop_on_strict:false` lists accesses no model covers in the replies
(`strict`) instead of stopping. `rx_fifo` lists USARTs whose receiver queues
bytes, for firmware that counts on that; the part has one
receive register and overruns.

**run** answers with

```json
{"ok":true,"now_ns":40000000,
 "uart":{"1":{"hex":"6765745f646f776e0d","ns":[21385750, ...]}},
 "resets":[{"ns":...,"cause":"SYSRESETREQ"}],
 "traps":[{"ns":...,"addr":"0x08015c00"}],
 "halted":false}
```

`ns` has the time each byte ended on the line. A log on a USART (defmt frames,
for instance) is there too, as bytes. `halted` is true while the core stands after a
reset with `after_reset:halt`, or at a trap.

**send** puts bytes on the MCU's receive line, back to back at the line's
rate, from now or from `at_ns` (which may lie inside a later `run`). A harness
can feed a sensor's USART in the same way. Bytes sent while the receiver is
off wait until the firmware turns it on.

**trap** holds the core right after its first write to `len` bytes at `addr`
(1 by default; one shot, up to four at a time). Time, timers, sensors and the
watchdog go on; `release` lets the core go on, and a reset or a power cut
starts it over. This is how to stop a copy in flash in the middle.

**power_cut** takes the supply away and gives it back at once. Flash and
EEPROM keep what they hold; a sector erase under way is torn (the part it had
not reached keeps its old bytes). RAM reads 0, bytes already on their way into
the MCU are lost, every peripheral is at its reset value, and the reset flags
say power-on. Bytes scheduled with `at_ns` still come. Which devices start
over is the board's: on the synthetic board the SHT3x and the EEPROM's
transfer. An armed trap stays armed.

**set** and **get** are the board's: `open` lists the names `set` takes, and
`get` returns what its devices and outputs do. The synthetic board takes
`contact_open` (0 or 1) and `temperature_deci_c`, and returns those and
`contact_changes`.

## Python

```python
from cortexsim_cosim import Cosim, CosimError, elf, binary, data

with Cosim('target/release/cortexsim-cosim') as mcu:
    mcu.open('synthetic', [binary('flash.bin', 0x08000000)], rx_fifo=[1])
    mcu.run_ms(20)
    mcu.take(1)              # bytes USART1 sent since the last call
    mcu.take_stamped(1)      # the same with their times
    mcu.send(1, b'hello')
    mcu.word(0xE000ED08)     # memory or a register
```

Standard library only. Errors raise `CosimError` with `kind` and `detail`;
what the MCU sent before the stop can still be taken.

## Lockstep

Neither side may run ahead of the other by more than one step. For each step:

1. run the MCU by the step and take what it sent on `link_uart`;
2. give those bytes to the other side;
3. let that side run for the same time;
4. `send` its answer to the MCU, which gets it at the start of the next step.

So a byte reaches the other end up to one step late. 20 ms suits polling;
2 ms while blocks of an update flow, where each block waits for an answer.

With esp-emu, steps 2 to 4 use its two sockets: `--uart1-tcp` carries the
bytes and `--cosim-tcp` the clock. The harness claims the clock once
(`time_claim`), then grants the step (`time_grant`) after each `run`. Both
clocks then move only when the harness says so, and the host's speed has no
influence on the MCU's side. Whether esp-emu answers a network request within
the same step still depends on the host.

## Adding a board

Implement `CosimBoard` (`crates/host/src/cosim/mod.rs`) for it, list it as a
`BoardEntry` and call `cortexsim_host::cosim::serve_command_line` with the
list. `crates/runner/src/bin/cortexsim-cosim` is a complete example. The trait
asks for the run to an absolute time, the serial bytes with their cycles, the
reset log, the persistent memory if there is one, the names of inputs and
outputs and the devices that forget something in a power cut; `cut_power` does
the chip's part, and `cortexsim_devices::Devices` serves the devices. The
protocol and the client need no change.

## The purifier boards

`purifier-cosim` (`cargo build --release -p cortexsim-purifier --bin
purifier-cosim`) serves the boards `3h`, `meb1`, `mb4`, `mb4a`, `mb5`, `mb5a`,
`rmb1`, `vb4` and `za1`. This section leaves with `crates/purifier`.

Without `eeprom` their EEPROM is erased but for the board's marker. The 3H's
log is on USART2. In a power cut the humidity sensor and the EEPROM's transfer
start over; the display, the touch key, the filter reader, the particle sensor
and the fan's speed keep their state.

Inputs on the 3H: `door_open`, `button`, `touch`, `fan_stalled` (0 or 1),
`pm1`, `pm25`, `pm10`, `pm_period_ms` (0: off), `temperature_deci_c`,
`humidity_permille`. The other boards ([BOARDS.md](BOARDS.md)) have
`door_open` and the sensor values too (no climate on the 3C), with `pm_index`
and `pm_flag` for the fourth and the last word of the frame; the 4 and 4 Pro
`lid_open`; `key_0` to `key_2` (`key_1` on the Smartmi, 3C and 4 Lite), or the
bits of `touch_keys` on the Elite. Their particle sensor sends a frame every
second: set `pm_period_ms` to 0 when the harness feeds that USART itself.
`get` returns the fan's clock, speed and brake, the display's state, the LEDs
and the buzzer.

`tools/test_cosim_update.py` is a complete example with a host process instead
of esp-emu: the 3H's update, both ways, with power cuts in the transfer and in
the copy.

### How long an update is silent

After the transfer the stock loader erases three sectors and programs the
image a byte at a time, with no byte on the serial line. Measured with
`tools/test_cosim_update.py` as the time between two bytes of the MCU, with
the stand-in loader and the typical flash times of the datasheet:

| Update | Image | Silent for |
|---|---|---|
| stock stand-in to this project's firmware | 175504 bytes | 7974 ms |
| this project's firmware to the stock stand-in | about 5 KB | 3819 ms |

Of the 7974 ms, 3600 ms are the three erases and 2808 ms the programming (16 us
a byte); the rest is the loader's checks and the start of the new firmware.
An image that fills the slot (208 KiB) adds about 600 ms of programming. The
other side must not take this for a dead MCU, and a unit can be slower than
typical: the emulator has no maximum times.

### Filter and outputs

`open` lists the inputs of a board, `get` returns its values. On the boards with a
tag reader:

| Name | In | Meaning |
|---|---|---|
| `filter_tag` | `set` | 1 puts a filter with a tag in, 0 takes it out. It is out at first. The same filter comes back with what is written on it |
| `filter_used_s` | `set`, `get` | Seconds of use on the tag, page 8. Without a tag `set` is an error and `get` leaves it out |

The firmware looks for a tag at its start and after a door closes, so change the
filter with the door open, as on a unit. The tag has a made-up UID.

`get` also has the outputs that charge the air, 1 for on: `ionizer` on `mb5` and
`vb4`, `plasma` and `uv` on `meb1`.

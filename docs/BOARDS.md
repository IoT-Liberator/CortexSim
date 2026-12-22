# The boards of the other purifiers

`cortexsim_purifier::product` holds the Elite (`meb1`), 3C (`mb4` and `mb4a`),
4 (`mb5` and `mb5a`), 4 Lite (`rmb1`), 4 Pro (`vb4`) and Smartmi (`za1`): one `Product` table each, and one
`ProductBoard` that wires the device models and runs. The 3H has its own board
(`board.rs`).

**Nobody traced these boards.** The wiring is what the firmware repository's
pin maps (`docs/PINMAP_*.md` there) read out of the stock images. That
firmware is itself a simulator build for `meb1`, `mb5`, `vb4` and `za1`: it was
never run on a unit. A passing test says that the firmware and these models
agree. There is no such firmware for the `mb4`, `mb4a`, `mb5a` and `rmb1`: their
wiring was found by running the stock images on these boards, and only those
images test it.

## What is on them

UARTs, I2C and SPI by their STM32 numbers, as in the pin maps: USART1, I2C1
and TIM2 are USART0, I2C0 and TIMER1 of the GD32.

| | Elite | 4 | 4 (`mb5a`) | 4 Pro | Smartmi |
|---|---|---|---|---|---|
| Chip | STM32F412RE | GD32F303RC | STM32F412RE | GD32F303RC | GD32F303RE |
| Clock of the firmware | 72 MHz | 72 MHz, 16 MHz crystal | 72 MHz, 16 MHz crystal | 72 MHz | 120 MHz |
| Program at | 0x08008000 | 0x08008000 | 0x0800C200 | 0x08008000 | 0x08002000 |
| MIIO link | USART1 | USART1 | USART1 | UART4 | USART2 |
| Particle sensor, 9600 Bd | USART2 | UART4 | USART3 | USART2 | UART4 |
| EEPROM 0x50, tag reader 0x28 | I2C1 | I2C1 | I2C1 | I2C2 | I2C1 |
| Climate 0x44 | SHT4x, I2C3 | SHT4x, I2C1 | SHT4x, I2C1 | SHT4x, I2C2 | SHT3x, I2C2 |
| Gas 0x58 | - | - | - | - | SGP30 type, I2C2 |
| Keys | touch controller 0x15 on I2C3, line PA10 | PB10, PB11, PC12 low | PB10, PC9, PC12 low | PB7, PB6, PB0 low | PC7 high, PC15 low; gestures on USART1 |
| Display on SPI2 | SSD1327 | SSD1327 | SSD1327 | SSD1327 | SSD1320, by DMA1 channel 5 |
| Fan clock, tach | PB5, PB4 | PA1, PA0 | PA1, PA0 | PB8, PB9 | PA1, PA0 |
| Guard, lid (high: open) | PA5, - | PB4, PD2 | PB4, PD2 | PC4, PA5 | PB4, - |

The smaller ones, with a STM32F030C8 that runs at 48 MHz from its internal
oscillator and the program at 0x08002000:

| | 3C (`mb4`) | 3C (`mb4a`) | 4 Lite (`rmb1`) |
|---|---|---|---|
| MIIO link | USART1 on PB6, PB7 | the same | USART2 |
| Particle sensor, 9600 Bd | USART2 | USART2 | USART1 |
| EEPROM 0x50 | I2C2 | I2C2 | I2C1 |
| Climate 0x44 | - | - | SHT4x, I2C2 on PF6, PF7 |
| Keys, low: power and the other | PB14, PB13 | PB13, PB14 | PB14, PB15 |
| Digits | clock PB8, data PB9 | the same | strobe PB10, clock PB7, data PB11 |
| Fan clock, tach | PB0, PA5 | PB0, PA5 | PA4, PA6 |
| Fan brake, low | PB2 | PB2 | - |
| Filter door (high: open) | PB12 | PB12 | PB4 |
| Held | - | - | PA11 high |

None has a tag reader.

## Use

```rust
let mut b = ProductBoard::new(&product::VB4, &elf, ProductOptions::default())?;
b.run_ms(3000);
b.host.queue.push_back("down set_properties 2 1 true".into());
b.set_guard(true);
```

`from_transfer` takes the packed file instead, checks its length and
checksums, and places the program where the boot loader would.
`ProductOptions` chooses the EEPROM contents, the reader (absent, empty, with
a tag), the particle sensor's period and what follows a reset. From the
command line: `cortexsim-run --board vb4 <elf or transfer file>`.

For a co-simulation the boards have the same names
([COSIM.md](COSIM.md)).

## What is inferred

- **The Smartmi's chip.** The marking and the SRAM size are not known. A
  GD32F303 is inferred from the 120 MHz clock. The RE is assumed because the
  firmware builds for an STM32F103RE, which has the same memory sizes. No test
  here shows that a smaller part would not do.
- **The chip of the `mb5a`** is that of the 3H: the image has the vector table
  of an STM32F412, sets up its clock and pins like one, uses USART3 and TIM5 on
  pins that part has, and runs without an access the model reports. The package
  and the memory sizes are assumed.
- **The chip of the 3C and 4 Lite.** Their images have the vector table of the
  STM32F030x8 (32 entries with that part's reserved ones empty), set up HSI, the
  flash wait state and the pins like one, copy the table to the SRAM because the
  core has no VTOR, and fit 64 KiB of flash and 8 KiB of SRAM. The C8 is assumed
  for its 48 pins; an R8, an STM32F030CC or a clone would run them too.
- **The LED digits.** The drivers take the commands of the TM1628 family over two
  or three wires. The parts, and which segment is which, are not known. The model
  does not answer: reading keys through the driver is not modelled.
- **Single pins of the `mb5a`, 3C and 4 Lite** that are weak or unknown. Every
  other pin in the tables above had its effect in a run of the stock image.

  | Board | Pin | What the image does | Role |
  |---|---|---|---|
  | `mb5a` | PA5, PA11, PC3, PC7 | drives them high | unknown |
  | `mb5a` | PA6, PA7, PB0 | PWM | an indicator each; colours unknown |
  | `mb5a` | PC9 | reads it as a key; held 7 s it locks the keys | mode key, weak: a short press showed nothing |
  | `mb5a` | PA15 | high while on | sensor control; its effect on the sensor is unknown |
  | `mb4`, `mb4a` | PB2 | low for some ms around the moment the fan clock stops | fan brake, weak; by default it does nothing to the fan here |
  | `mb4`, `mb4a` | PA8 | high ahead of the sensor's wake command | supply or wake of the particle sensor |
  | `mb4` | PC13 | raised when the link is set up | enable of the Wi-Fi module, weak |
  | `mb4a` | PB5 | switched with the link | enable of the Wi-Fi module, weak |
  | `mb4a` | PA15 | raised at the start | unknown |
  | `rmb1` | PA7 | raised 500 ms before the fan starts | a supply switch, weak; of the fan or the sensors |
  | `rmb1` | PB0 | follows a stored flag | enable of the Wi-Fi module, weak |
  | `rmb1` | PA12 | high while the display is lit | a panel light |
  | `rmb1` | PA1, PA5 | drives them low and high | unknown |
  | `rmb1` | PB6 | writes it, never makes it an output | unknown |
  | `rmb1` | PA11 | low at power-on starts a factory test | the board holds it high; the other end is unknown |

- **All pins, buses and polarities** (see above), and that nothing else hangs
  on these buses.
- **The fan.** Tach rate equal to the clock and 15 pulses a turn follow from
  the speed formulas of the stock images. Start delay, inertia and coasting
  are the placeholders of the 3H profile. The fan has no brake line here.
- **The particle sensor** sends 32-byte frames with the header byte 0x44. The
  meaning of the words after PM10 (an index, a flag) is what the firmware
  makes of them. Its control line does nothing by default, because the
  firmware holds it low and still expects frames; `pms_control` makes low
  mean sleep, for images that raise it.
- **The climate sensor** of the first three answers SHT4x commands. The part
  is not identified.
- **The gas sensor** answers SGP30 commands. Its run times are recalled from
  the datasheet, except 1 ms for the feature set, which is short enough for a
  stock image that reads it after 2 ms. The raw values are those of the
  firmware's Renode model, not of a sensor in air.
- **The touch controller** of the Elite has one register here (0x22, a bit per
  key) and holds its line low while a key is touched.
- **The gesture sensor** only sends what a test gives it.
- **The EEPROM** starts erased; the 4 (both boards) and 4 Pro get the family's marker text at
  0x20.
- **The boot loader** is a made-up vector table at the start of the flash. A
  null pointer reads it through the boot alias.
- The complementary outputs of TIMER0 and TIMER7 are reported and not
  modelled. A stock image enables one on PB15, which is also the display's data
  line; the model gives the pin to the display.

## Tests

`crates/purifier/tests/products.rs` ports the three scenarios of
`sim/renode/tests/products.robot`, for the four boards with a firmware, from the ELF and from
the packed file (24 tests). It adds a 15 s run per board with every device at
its own pace, a run per board through the co-simulation interface with a power
cut, and the top Favorite level with and without a filter tag.

`crates/purifier/tests/stock_products.rs` runs the vendor's own programs when
`PEMU_MEB1_STOCK` and so on name them. They are private and not part of this
repository. All of them start, announce themselves, poll the link, take a
power-on, clock the fan and report the particle value, for 28 s without a
reset. No CI job runs them. The test accepts a short list of accesses that the chips ignore, such
as stores to locked flash or to a block without a clock; on the STM32F030 the
registers TIM14 and port F do not have, and an own I2C address that nobody asks
for. The host answers
`mac` and, for the Smartmi, `country_code` there: without the first, the 4 and
4 Pro keep asking and refuse a request that crosses the question.

These images run an RTOS with threads on the process stack, which none of the
Rust images do. They showed a fault of the core: when an interrupt preempted
another handler, the main stack pointer was not restored on the return to such
a thread, and the main stack lost a frame each time. Fixed, with the unit test
`a_nested_return_leaves_the_msp_of_a_psp_thread_balanced`.

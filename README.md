# CortexSim

A deterministic Cortex-M emulator, shared by the open source projects of
IoT-Liberator: SweeperSim and the purifier firmware. It runs a firmware image
headless, with the devices of its board, in virtual time.

CortexSim models chips and components; an application describes the board it
builds from them. The purifier boards in `crates/purifier` are such an
application. They are still in this repository and will move to their own.

## Chips

| Chip | Core | Used in | Document |
|---|---|---|---|
| STM32F103 | M3 | Roborock S50 (SweeperSim) | [STM32F103](docs/chips/STM32F103.md) |
| STM32F412RE | M4F | Air Purifier 3H, Elite | [STM32F412](docs/chips/STM32F412.md) |
| GD32F303RC, GD32F303RE | M4F | Air Purifier 4, 4 Pro (RC), Smartmi (RE) | [GD32F303RC](docs/chips/GD32F303RC.md) |
| STM32F030C8 | M0 | Air Purifier 3C, 4 Lite | [STM32F030C8](docs/chips/STM32F030C8.md) |
| RTL8762CMF | M4F | SwitchBot robots (Bluetooth) | [RTL8762C](docs/chips/RTL8762C.md), [in a board simulator](docs/chips/RTL8762C_INTEGRATION.md) |

**No chip model was checked on silicon.** The models follow documents, and
the tests compare them with those documents.

## Boards

These are the boards of `crates/purifier`.

| Board | Chip | Firmware tests | Document |
|---|---|---|---|
| Air Purifier 3H (AC-M6-B01) | STM32F412RE | the firmware's 3H scenarios, and more | [timing](docs/SCENARIO_TIMING.md) |
| Air Purifier Elite (`meb1`) | STM32F412RE | 3 product scenarios and two more | [boards](docs/BOARDS.md) |
| Air Purifier 4 (`mb5`) | GD32F303RC | the same, and the top Favorite level | [boards](docs/BOARDS.md) |
| Air Purifier 4 Pro (`vb4`) | GD32F303RC | the same as the 4 | [boards](docs/BOARDS.md) |
| Smartmi Air Purifier (`za1`) | GD32F303RE, assumed | the same as the Elite | [boards](docs/BOARDS.md) |
| Air Purifier 4 (`mb5a`) | STM32F412RE, assumed | none: no firmware yet | [boards](docs/BOARDS.md) |
| Air Purifier 3C (`mb4`, `mb4a`), 4 Lite (`rmb1`) | STM32F030C8, assumed | none: no firmware yet | [boards](docs/BOARDS.md) |

The RTL8762CMF has a chip model but no board.

## Layout

| Path | What |
|---|---|
| `crates/core` (`cortexsim-core`) | Thumb-2 interpreter (M0, M3, M4F), FPv4-SP, DSP, NVIC, SCB, SysTick; chip descriptions (`chip/`) and their peripheral models; the `Mcu` API (`mcu.rs`) with an event scheduler and idle fast-forward |
| `crates/devices` (`cortexsim-devices`) | component models and instruments, connected and configured by the board that uses them, the driver that serves them (`Devices`) and the fingerprint of a run (`Trace`) |
| `crates/host` (`cortexsim-host`) | what a program needs to host a board: ELF loader, defmt decoder, PNG helpers, reset semantics and the co-simulation interface and server |
| `crates/runner` (`cortexsim-run`) | programs: `cortexsim-run` (a chip booted from an ELF), `cortexsim-cosim` (a synthetic test board driven by another program, [docs/COSIM.md](docs/COSIM.md)), `cortexsim-rtl8762c` (an RTL8762C application, with a report of where it stopped) |
| `crates/purifier` (`cortexsim-purifier`) | leaving: the 3H board (`board.rs`), the others (`product.rs`), their appliance devices and the MIIO host on the other end of the serial line; the programs `purifier-run` (a 3H firmware image, or another board with `--board`) and `purifier-cosim` |
| `probes/` | small firmware of our own that measures a chip model or answers a test |
| `tools/cortexsim_cosim.py` | Python client of the co-simulation protocol, standard library only |
| `tools/diffuzz` | differential fuzzing against Unicorn |

`cortexsim-devices` and `cortexsim-host` depend on `cortexsim-core` only, not
on each other: a board joins them.

## Use

A chip with nothing on its pins:

```
cargo build --release -p cortexsim-run
./target/release/cortexsim-run --chip STM32F412RE path/to/firmware.elf --ms 1000
```

It prints why it stopped, the instruction count, the simulated and the wall
time, and the decoded defmt log if the ELF has a defmt table (`--log-uart`
names its USART).

The purifier boards:

```
cargo build --release -p cortexsim-purifier
./target/release/purifier-run path/to/app-3h --ms 60000
./target/release/purifier-run --board vb4 path/to/app-purifier --ms 60000
```

Acceptance test (firmware from your own build; nothing is vendored):

```
PEMU_APP3H_ELF=.../thumbv7em-none-eabihf/release/app-3h \
PEMU_APP3H_SIM_ELF=.../sim/thumbv7em-none-eabihf/release/app-3h \
cargo test --release --workspace
```

Scenarios whose images are not named skip and say so, and still count as
passed; with `PEMU_REQUIRE_INPUTS=1`, as CI sets it, a missing input of any
test that is not ignored is a failure. The tests that need
an input no build of ours provides (private stock images, `PEMU_*_STOCK` and
`PEMU_V17_FLASH`; the ESP32 side, `PEMU_E2E_*`) are reported as ignored; run
them with `cargo test --release -p cortexsim-purifier -- --include-ignored`,
which fails for an input that is not set. To build the firmware
images from a checkout of Xiaomi-STM32-Embassy at `firmware-revision.txt`:

```
tools/build-firmware.sh PATH/TO/Xiaomi-STM32-Embassy "$PWD/target/firmware.env"
set -a; . target/firmware.env; set +a
```

CI (`.github/workflows/ci.yml`) runs the tests of the generic crates with the
probe firmware
and the scenarios of all five purifiers on that revision. The MCU update together with the
ESP32's code, and tests that take private images, are local checks.

The other boards take `PEMU_MEB1_ELF` and `PEMU_MEB1_TRANSFER` (the packed
file), and the same for `MB5`, `VB4` and `ZA1`.

Fuzzing (needs a Unicorn 2 shared library):

```
cd tools/diffuzz
UNICORN_LIB_DIR=/path/to/lib cargo run --release -- 100000 <seed>
DIFFUZZ_MODES=default ...   # FPSCR at reset values (what firmware runs with)
```

## Strictness

A chip described by a `ChipDesc` runs strict: an access to an address that
is not mapped, or to a register or mode that no model implements, is
recorded as a `StrictError` and stops the run (`Stop::Strict`). Nothing
reads as a silent 0. The F1 path (no description) keeps SweeperSim's
behaviour.

## Simplifications

- Timing: one instruction per cycle, without flash wait states or pipeline.
- The purifier fan model has parameters for speed, delay, coasting and braking. The
  defaults are placeholders, not measured on a fan (`crates/purifier/src/devices/fan.rs`).
- The PM sensor sends whole frames byte by byte at 9600 baud, by default the
  same values every second. Tests can change values, timing and faults.
- The display keeps the 128x128 picture and applies the panel settings. The
  touch key reports what a test presses; its pulse width is a placeholder.
- The EEPROM starts erased except for a marker text at 0x20, unless a test
  gives its contents.
- Pull-ups and pull-downs count for input levels.
- Each chip's document lists what its models cover, simplify and refuse.
- Still specific to SweeperSim's S50 inside `cortexsim-core`:
  `ext_devices/bq24773.rs`, `peripherals/bosch.rs`, and the F1 memory map and
  RCC hooks used when no `ChipDesc` is given.

## Upstream

The core is derived from
[danish9661/STM32F1-emulator](https://github.com/danish9661/STM32F1-emulator)
(MIT, see NOTICE). This repository shares its git history, with upstream's
`src/` in `crates/core/src/`. To take later upstream changes:

```sh
git remote add upstream https://github.com/danish9661/STM32F1-emulator.git  # once
git fetch upstream
git checkout -b upstream-sync main
git merge upstream/master   # rename detection maps upstream's src/ to crates/core/src/
```

The shared history lets git follow the move, so upstream changes to `src/`
land in `crates/core/src/` (checked with a test merge). Files upstream adds
outside `src/` (site, pkg, tests, docs) come in as additions; delete those
again in the merge commit. Review the core changes like any other PR: run the whole test suite
and compare the trace hash `purifier-run` prints for the same image before
and after the merge.

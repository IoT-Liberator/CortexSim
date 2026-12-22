# CortexSim

A deterministic Cortex-M emulator, shared by the open source projects of
IoT-Liberator: RobotSim and the purifier firmware. It runs a firmware image
headless, with the devices of its board, in virtual time. It grew from
RobotSim's core (MIT, see NOTICE).

## Chips

| Chip | Core | Used in | Document |
|---|---|---|---|
| STM32F103 | M3 | Roborock S50 (RobotSim) | [differences from RobotSim's own core](docs/ROBOTSIM_MIGRATION.md#what-is-different-on-the-f103) |
| STM32F412RE | M4F | Air Purifier 3H, Elite | [STM32F412](docs/chips/STM32F412.md) |
| GD32F303RC, GD32F303RE | M4F | Air Purifier 4, 4 Pro (RC), Smartmi (RE) | [GD32F303RC](docs/chips/GD32F303RC.md) |
| STM32F030C8 | M0 | Air Purifier 3C, 4 Lite | [STM32F030C8](docs/chips/STM32F030C8.md) |
| RTL8762CMF | M4F | SwitchBot robots (Bluetooth) | [RTL8762C](docs/chips/RTL8762C.md), [in a board simulator](docs/chips/RTL8762C_INTEGRATION.md) |

**No chip model was checked on silicon.** The models follow documents, and
the tests compare them with those documents.

## Boards

| Board | Chip | Firmware tests | Document |
|---|---|---|---|
| Air Purifier 3H (AC-M6-B01) | STM32F412RE | every Renode suite of the firmware, and more | [comparison](docs/RENODE_COMPARISON.md) |
| Air Purifier Elite (`meb1`) | STM32F412RE | `products.robot`, 3 scenarios, and one more | [boards](docs/BOARDS.md) |
| Air Purifier 3C (`mb4`, `mb4a`), 4 Lite (`rmb1`) | STM32F030C8, inferred | none; their stock images run, see the document | [boards](docs/BOARDS.md) |
| Air Purifier 4 (`mb5`) | GD32F303RC | the same | [boards](docs/BOARDS.md) |
| Air Purifier 4 (`mb5a`) | STM32F412RE, inferred | none; its stock image runs, see the document | [boards](docs/BOARDS.md) |
| Air Purifier 4 Pro (`vb4`) | GD32F303RC | the same | [boards](docs/BOARDS.md) |
| Smartmi Air Purifier (`za1`) | GD32F303RE, assumed | the same | [boards](docs/BOARDS.md) |

The RTL8762CMF has a chip model but no board.

## Layout

| Path | What |
|---|---|
| `crates/core` (`cortexsim-core`) | Thumb-2 interpreter (M0, M3, M4F), FPv4-SP, DSP, NVIC, SCB, SysTick; chip descriptions (`chip/`) and their peripheral models; the `Mcu` API (`mcu.rs`) with an event scheduler and idle fast-forward |
| `crates/purifier` (`cortexsim-purifier`) | the 3H board (`board.rs`), the others (`product.rs`) and their devices: fan, SHT3x, SHT4x, gas sensor, EEPROM, touch keys, SSD1327, SSD1320, LED digits, laser PM sensor, filter RFID, buzzer and LEDs, and the MIIO host on the other end of the serial line |
| `crates/runner` | `cortexsim-run` (a 3H firmware image, or another board with `--board`), `cortexsim-rtl8762c` (an RTL8762C application, with a report of where it stopped), `cortexsim-cosim` (a board driven by another program, [docs/COSIM.md](docs/COSIM.md)) |
| `probes/` | small firmware of our own that measures a chip model |
| `tools/cortexsim_cosim.py` | Python client of `cortexsim-cosim`, standard library only |
| `tools/diffuzz` | differential fuzzing against Unicorn |

## Use

```
cargo build --release -p cortexsim-run
./target/release/cortexsim-run path/to/app-3h --ms 60000
./target/release/cortexsim-run --board vb4 path/to/app-purifier --ms 60000
```

Acceptance test (firmware from your own build; nothing is vendored):

```
PEMU_APP3H_ELF=.../thumbv7em-none-eabihf/release/app-3h \
PEMU_APP3H_SIM_ELF=.../sim/thumbv7em-none-eabihf/release/app-3h \
cargo test --release --workspace
```

Scenarios whose images are not named skip and say so. To build all of
them from a checkout of Xiaomi-STM32-Embassy at `firmware-revision.txt`:

```
tools/build-firmware.sh PATH/TO/Xiaomi-STM32-Embassy "$PWD/target/firmware.env"
set -a; . target/firmware.env; set +a
```

CI (`.github/workflows/ci.yml`) runs the core tests with the probe firmware
and the scenarios of all five purifiers on that revision. The MCU update together with the
ESP32's code, and the stock image, are local checks.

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
reads as a silent 0. The F1 path (no description) keeps RobotSim's
behaviour.

## Simplifications

- Timing: one instruction per cycle, without flash wait states or pipeline.
- The fan model has parameters for speed, delay, coasting and braking. The
  defaults follow the firmware repository's Renode model and are not measured
  on a fan (`crates/purifier/src/devices/fan.rs`).
- The PM sensor sends whole frames byte by byte at 9600 baud, by default the
  same values every second. Tests can change values, timing and faults.
- The display keeps the 128x128 picture and applies the panel settings. The
  touch key reports what a test presses; its pulse width is a placeholder.
- The EEPROM starts erased except for a marker text at 0x20, as in the Renode
  model, unless a test gives its contents.
- Pull-ups and pull-downs count for input levels.
- Each chip's document lists what its models cover, simplify and refuse.
- Still specific to RobotSim's S50 inside `cortexsim-core`:
  `ext_devices/bq24773.rs`, `peripherals/bosch.rs`, and the F1 memory map and
  RCC hooks used when no `ChipDesc` is given.

## History and upstream

This repository is a fork, with its complete history, of
[danish9661/STM32F1-emulator](https://github.com/danish9661/STM32F1-emulator)
(MIT). Its history starts there and runs to commit 1ac029b7; then one commit
moves upstream's `src/` to `crates/core/src/` and removes the web build
(moves and removals only, so `git log --follow` and `git blame` reach
upstream), one commit carries RobotSim's changes to the core (RobotSim keeps
no history of its own), and our commits follow. Later RobotSim snapshots are
commits on the branch line tagged `robotsim-core-<date>`, merged into `main`.
RobotSim itself moves to this crate as docs/ROBOTSIM_MIGRATION.md describes.

The repository is public and stands on its own: GitHub does not list it as a
fork. To take later upstream changes:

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
and compare the traces in docs/BENCHMARK.md before merging.

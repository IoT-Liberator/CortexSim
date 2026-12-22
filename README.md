# CortexSim

A deterministic, instance-based Cortex-M emulator for RobotSim and the
purifier MCUs, grown from RobotSim's core (`crates/core`, MIT, see NOTICE). Milestone M1:
the STM32F412RE on the AC-M6-B01 board running app-3h.

## Layout

| crate | what |
|---|---|
| `crates/core` (`cortexsim-core`) | Thumb-2 interpreter (M0/M3/M4F), FPv4-SP, DSP, NVIC/SCB/SysTick, chip descriptions (`chip.rs`), STM32F4 models (`f4/`), the `Mcu` API (`mcu.rs`) with an event scheduler and idle fast-forward; RobotSim's F1 models stay for the F103 |
| `crates/purifier` (`cortexsim-purifier`) | ELF loader, AC-M6-B01 board wiring, SHT3x, 24C64, touch, SSD1327 sink, PMS feed, the MIIO host (the rules of `sim/renode/tests/MiioHost.py`) |
| `crates/runner` (`cortexsim-run`) | headless runner |
| `tools/diffuzz` | differential fuzzing of FPv4-SP and DSP instructions against Unicorn |

## Use

```
cargo build --release -p cortexsim-run
./target/release/cortexsim-run path/to/app-3h --ms 60000
```

Acceptance test (firmware from your own build; nothing is vendored):

```
PEMU_APP3H_ELF=.../thumbv7em-none-eabihf/release/app-3h \
PEMU_APP3H_SIM_ELF=.../sim/thumbv7em-none-eabihf/release/app-3h \
cargo test --release --workspace
```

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

## M1 simplifications (stubs)

- EEPROM starts erased (Renode's test resource writes a marker); 8 KiB, 32-byte pages.
- No fan model: tach input PA0 is held low; TIM5 PWM duty is recorded only.
- PMS sensor: a fixed frame (PM2.5 = 86) every 1000 ms, whole frame at once (no byte pacing).
- SSD1327: a sink that keeps the frame buffer; touch controller answers but reports no touches.
- GPIO pull-ups/pull-downs are modelled for input levels; no analog.
- Reported as unmodelled when used (strict stop): RTC, DMA, ADC, CAN, input capture,
  centre-aligned and encoder timer modes, timer master modes other than reset/enable,
  RCC ready interrupts, clock security and MCO.
- Not modelled and NOT reported: SCR.SLEEPDEEP (WFI/WFE always behave as sleep).
- Instruction timing: one instruction per cycle (no flash wait states or pipeline).
- Still F1/S50-specific inside `cortexsim-core` (not moved out in M1): `ext_devices/bq24773.rs`,
  `peripherals/bosch.rs`, the F1 memory map and RCC hooks used when no `ChipDesc` is given.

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

The repository is private and standalone (not a GitHub fork, which would
make it public). To take later upstream changes:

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

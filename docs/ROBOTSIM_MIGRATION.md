# Moving RobotSim from `crates/stm32` to CortexSim

RobotSim (IoT Liberator S50 Simulator) replaces its own copy of the
emulator with the crate `cortexsim-core` of this repository. No Rust source
of RobotSim changes: Cargo keeps the old crate name, `s50_stm32`.

`cortexsim-core` at `v0.1.0` contains RobotSim's `crates/stm32` as it was on
2026-12-22 at 08:54 EET (commit "RobotSim's core changes of 2026-12-22"),
including the FPEC and option bytes, backup domain, RTC and STOP clocks,
EXTI, AFIO/TIM2, ADC and BMI160 work of that morning.

## Before you start

1. Finish or stop any run that edits `crates/stm32`.
2. Check that the core did not change after the snapshot. With a clone of
   CortexSim next to it:

   ```
   git -C CortexSim archive robotsim-core-20261222 crates/core | tar -x -C /tmp/rscore
   diff -r /tmp/rscore/crates/core RobotSim/crates/stm32
   ```

   An empty diff: go on. Otherwise bring the difference to CortexSim first,
   as a commit on top of the tag `robotsim-core-20261222`, merged into `main`
   through a pull request with its tests. Do not patch a vendored copy.

## The change

1. `crates/sim-core/Cargo.toml`:

   ```toml
   s50-stm32 = { package = "cortexsim-core", git = "https://github.com/IoT-Liberator/CortexSim.git", tag = "v0.1.0" }
   ```

   `Cargo.lock` records the exact commit; keep it committed and build with
   `--locked`. The repository is private: the first fetch needs network and
   your Git credentials (`CARGO_NET_GIT_FETCH_WITH_CLI=true` makes Cargo use
   the `git` command and its credential helper). After that `--offline` works.
   RobotSim's `env.sh` moves `CARGO_HOME` into `.work/cargo`, so fetch once
   after sourcing it.
2. `Cargo.toml` of the workspace: remove `"crates/stm32"` from `members` and
   rename `[profile.dev.package.s50-stm32]` to
   `[profile.dev.package.cortexsim-core]`.
3. Delete `crates/stm32`.
4. `tools/compare_cores.py`: `-p s50-stm32` becomes `-p cortexsim-core`.
5. Text that names `crates/stm32`: `README.md`, `CONTRIBUTING.md`, `NOTICE`,
   `.github/PULL_REQUEST_TEMPLATE.md`. Keep the MIT notice of danish9661; it
   is also in `crates/core/LICENSE` here.

The thread named `s50-stm32` (`tools/check-threads.py`) is RobotSim's own and
keeps its name.

## What is different on the F103

RobotSim creates its MCU without a `ChipDesc`. That path keeps RobotSim's
peripherals and defaults, is not strict (an unmapped access reads 0 as
before), and has no FPU, DSP or WFE event register. These corrections do
apply to it:

| area | change |
|---|---|
| LDREX/STREX | the immediate offset is scaled by four |
| CLREX, STREXB/H | all encodings decode; STREXB/H write the status to Rd (bits 3:0) |
| USAT, USAT16 | negative input saturates to 0 and sets Q |
| undefined instruction | UsageFault/HardFault through the vector table when interrupts are delivered inline; before, the CPU stopped |
| MSR/MRS APSR | the mask bits select what is written |
| exceptions | frame aligned to 8 bytes only when CCR.STKALIGN is set (0 after reset on the F103 model, as before); EXC_RETURN is recognised only in handler mode |
| NVIC | HardFault and NMI rank above priority 0; a byte store to IPR keeps the other lanes |
| ICSR | VECTACTIVE reports the active exception |
| CPACR | only CP10/CP11 are kept |

The S50 firmware does not depend on any of them: the comparison below is
identical.

## Tests and expected results

Compare against the same RobotSim sources on the old core. Take that
baseline before the change. Do not update a golden to make a difference go
away; explain it first.

1. All tests, with the private images and Unicorn, as documented in
   `crates/sim-core/tests/headless.rs`:

   ```
   cargo test --release --workspace --locked --no-fail-fast
   cargo test --release --workspace --locked --no-fail-fast -- --ignored --test-threads 1
   ```

   The core's own tests now run in CortexSim, so RobotSim's total drops by
   that many. `FUZZ_OUT` must name a file, not a directory.
2. 900 s cleaning run, `--sync parallel` and `--sync serial`, compared with
   `tools/compare-r16-native.py`. Remove lines starting with `IPC ` from both
   logs first: they hold a process ID and host timings.

## Trial of 2026-12-22

Two copies of RobotSim's sources from 08:58, one with its own core and one
with `cortexsim-core` at the merge commit `c3aed01`, same images and scene.

| Check | Own core | cortexsim-core |
|---|---|---|
| 900 s, `--sync parallel` | reference | identical: 4498 poses, 8958 LED samples, 1394960 lidar rays, console |
| 900 s, `--sync serial` | reference | identical: 4497 poses, 8899 LED samples, 1394861 lidar rays, console |
| Default tests | 751 passed, 0 failed, 45 ignored | 541 passed, 0 failed, 40 ignored |
| `--ignored`, private images | 32 passed, 13 failed | 29 passed, 11 failed |

The first default run on the own core had one failure, caused by `FUZZ_OUT`
naming a directory; that test passed when rerun. The three session tests of
`headless.rs` need a `S50_REF_60_LOG` made from the same sources; with an
older log they fail on both cores, with a fresh one they pass on both.

Failures of the `--ignored` run, the same on both cores:

- nine probes and writers that want parameters (`S50_RUG_PROBE`,
  `S50_STEP_PROBE`, `S50_PROBE`, `S50_RAM_DUMP_FILE`,
  `S50_WRITE_DUTY_FIXTURE` and similar);
- `real_mcu_no_translation_with_spinning_tyres`: 4847 pulses against 4848;
- `live_continues_after_version_and_reports_only_new_traffic`: first rising
  edge at 1800000 cycles, 360000 expected.

The last two are RobotSim's to look at; the core does not change them. The
own core also fails the two `periph39_*` tests, whose expectation CortexSim
corrected.

## Going back

The change touches three manifests and one tool; reverting that commit
restores `crates/stm32`.

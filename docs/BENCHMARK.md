# M1 benchmark: pemu vs Renode 1.16.1 (2026-12-21)

Machine: Apple M2 Max (arm64), macOS 27.3; both emulators natively on it, one
run at a time. Firmware: app-3h hardware build of main bd01619 (same ELF for
both). Renode: v1.16.1.15013 (build 8e4e7b80, macOS arm64, .NET), a portable
copy in scratch, with the repository's sim/renode platform, models and
ac-m6-b01.resc; defaults (quantum 100 us, PerformanceInMips 100) unless
noted. Renode is driven over its monitor port by tools/bench/renode_bench.py,
which applies the rules of MiioHost.py (RunFor 20 ms steps, one WriteChar per
byte); this is leaner than robot-based CI, not heavier.

Scenario: boot + 60 s virtual time. "host" = MIIO host answering every
20 ms; "no host" = one 60 s run, nobody answers.

| run | Renode wall (s) | pemu wall (s) | ratio |
|---|---|---|---|
| host, defaults (3 / 5 runs) | 73.4, 75.6, 76.0 | 2.26-2.32 | 33x |
| host, AdvanceImmediately (2) | 77.0, 80.0 | - | 34x |
| no host, defaults (3 / 5 runs) | 69.3, 69.5, 72.8 | 1.91-1.92 | 36x |
| no host, AdvanceImmediately (2) | 70.0, 69.7 | - | 36x |
| Renode startup (load + C# models) | 3.6-4.4 | < 0.01 | |

10 s spot checks: Renode with AdvanceImmediately 13.4 s, quantum 1 ms
11.8 s, both 11.0 s: no setting changes the picture.

Counters: Renode executed 146.0 M instructions (host) / 135.3 M (no host);
pemu 255.5 M / 226.8 M instructions plus 3.10 G / 3.13 G cycles skipped
asleep (WFE/WFI fast-forward to the next event). Per executed instruction
pemu is ~61x faster (8.4 ns vs 514 ns); end to end 33-36x. Both skip idle
time, so the gain is not the idle fast-forward: it is per-instruction and
per-MMIO cost.

Where the extra instructions go (measured, not assumed). Per-function
instruction counts over the first 10 s, no host: Renode from an execution
trace (`cpu CreateExecutionTracing ... PC`, 27.0 M lines = its instruction
count), pemu from `PEMU_PROFILE=1` (126.3 M):

| function (embassy_stm32 blocking I2C master unless noted) | pemu | Renode |
|---|---|---|
| check_and_clear_error_flags | 55.1 M | 5.0 M |
| recv_byte | 39.4 M | 48 |
| write_bytes | 7.6 M | 4.5 M |
| blocking_read_timeout | 2.9 M | 85 |
| oled Bus::send (SPI) | 2.3 M | 0.5 M |
| UI drawing (lighten, draw_pixmap, scale, put, glyph) | 10.7 M | 9.5 M |
| oled / supervisor task polls | 4.7 M | 4.9 M |

The whole difference is the firmware polling I2C status flags while a byte
is on the bus: our I2C takes 9 SCL periods per byte from CCR and the APB1
clock, Renode's STM32F4 I2C completes a byte at once. It is at boot (the
60 s totals differ by 91.5 M, the first 10 s alone by 99.3 M; afterwards
pemu runs slightly fewer). Physically a byte at 100/400 kHz takes
22-90 us, so the bus timing is on our side. Starting with Renode's EEPROM
marker instead of an erased EEPROM changes nothing (227.2 M).

Model weight: Renode's CI platform runs C# models (fan, PMS pacing, OLED
memory) that our M1 board lacks. How much of the gap that explains is
measured again once our full models are in (see the re-run below).

All runs gave the same result each time: pemu trace 97bf63a7e26fb9fe (host)
and a52766ae09ab3651 (no host) in every run; Renode the same instruction
count in every run. MIIO: Renode 308 lines / 300 polls answered, pemu 313 /
300.

## Re-run with the full 3H board (2026-12-22)

Same machine, ELF, Renode copy and driver (one Renode run per mode as a
drift check; tools/bench/renode_bench.py). pemu now runs every 3H model:
fan with tach, door, EEPROM, SHT3x, PM sensor, OLED panel, touch,
button, buzzer, LEDs, CLRC663 reader, plus the chip models added for the
stock image (DMA, RTC, flash timing). Boot + 60 s virtual time.

| run | Renode wall (s) | pemu wall (s), 5 runs | ratio |
|---|---|---|---|
| host | 76.1 (M1: 73.4-76.0) | 2.27-2.28 (M1: 2.26-2.32) | 33x |
| no host | 65.9 (M1: 69.3-72.8) | 1.83-1.84 (M1: 1.91-1.92) | 36x |

pemu executed 257.4 M instructions (host) / 223.4 M (no host), against
255.5 M / 226.8 M with the M1 board: the device models cost no measurable
wall time, because they run only at slice boundaries when an event is
due. The no-host run got slightly faster (1.83 vs 1.91 s). Renode is
unchanged (same 146.0 M instruction count). The answer to "how much of
the gap do Renode's C# models explain" is: none we can see. The 33-36x
holds with both boards complete.

Determinism: trace af2852344d48f612 (host, 3904 events, 311 MIIO lines /
300 polls answered) and 68322ef9191d2ee6 (no host) in all five runs each.
Instruction profile, first 10 s, no host: 128.4 M in every run (M1:
126.3 M).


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
per-MMIO cost. The instruction counts differ because busy-wait loops spin a
different number of times against different peripheral delays.

All runs gave the same result each time: pemu trace 97bf63a7e26fb9fe (host)
and a52766ae09ab3651 (no host) in every run; Renode the same instruction
count in every run. MIIO: Renode 308 lines / 300 polls answered, pemu 313 /
300.

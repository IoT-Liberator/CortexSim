# CortexSim direction

CortexSim is the Cortex-M emulator shared by the
IoT-Liberator projects: SweeperSim (S50, STM32F103) and the Xiaomi purifier
firmware. It runs headless in the CI of the purifier firmware. A purifier simulator with
SwiftUI, WinUI and GTK4 interfaces may follow.

## Done

- Components and assemblies apart: `cortexsim-devices` (component models and
  their driver), `cortexsim-host` (hosting and co-simulation) and
  `crates/runner` (programs) know no product. `crates/purifier` uses them as
  any outside program would.
- One interpreter; the variant M0, M3 or M4F is chosen by the chip without
  slowing the hot loop. Memory map and interrupt table per chip (`ChipDesc`).
- SweeperSim's S50 behaviour in the core: request-driven
  DMA, byte-paced USART2, ADC3/DMA2 routing, prescaler carry between batches,
  one-pulse mode, TIM8 capture, BASEPRI/IT/PSP. SweeperSim carries a copy of
  the core.
- Chips: STM32F412RE, GD32F303RC and RE, STM32F030C8 and RTL8762CMF, beside SweeperSim's
  STM32F103. See chips/.
- Board: AC-M6-B01 (Air Purifier 3H). The firmware's 3H scenarios run on
  it; SCENARIO_TIMING.md gives the reasons for their waiting times.
- Boards: Air Purifier Elite, 4, 4 Pro and Smartmi (BOARDS.md), with the
  firmware's product scenarios. The 4 with an STM32F412 (`mb5a`), the 3C
  (`mb4`, `mb4a`) and the 4 Lite (`rmb1`), for which there is no firmware yet.
- In the CI of both purifier firmware repositories.

## Open

- Moving `crates/purifier`, its tests, tools and documents to the repository
  of the purifier firmware.
- The exact chip of the Smartmi, and what BOARDS.md marks as inferred.
- Moving SweeperSim's Bosch IMU and bq24773 out of `cortexsim-core`, behind the
  device interface of `cortexsim-devices`.
- RTL8762CMF: running a real application to its main loop. What the ROM does is
  replaced by stand-ins; see chips/RTL8762C_INTEGRATION.md.
- Checking any of the chip models on silicon.

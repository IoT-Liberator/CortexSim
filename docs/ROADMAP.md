# CortexSim direction

CortexSim (first called purifier-emu) is the Cortex-M emulator shared by the
IoT-Liberator projects: RobotSim (S50, STM32F103) and the Xiaomi purifier
firmware. It is meant to run headless in their CI. A purifier simulator with
SwiftUI, WinUI and GTK4 interfaces may follow.

## Done

- One interpreter; the variant M0, M3 or M4F is chosen by the chip without
  slowing the hot loop. Memory map and interrupt table per chip (`ChipDesc`).
- RobotSim's core merged, with its S50 fixes as the reference: request-driven
  DMA, byte-paced USART2, ADC3/DMA2 routing, prescaler carry between batches,
  one-pulse mode, TIM8 capture, BASEPRI/IT/PSP fixes. A trial copy of RobotSim
  gives identical runs on it (ROBOTSIM_MIGRATION.md).
- Chips: STM32F412RE, GD32F303RC and RE, STM32F030C8 and RTL8762CMF, beside RobotSim's
  STM32F103. See chips/.
- Board: AC-M6-B01 (Air Purifier 3H). The firmware's Renode scenarios are
  ported and compared in RENODE_COMPARISON.md.
- Boards: Air Purifier Elite, 4, 4 Pro and Smartmi (BOARDS.md), with the
  firmware's product scenarios.

## Open

- A board for the Air Purifier 3C (STM32F030C8).
- The exact chip of the Smartmi, and what BOARDS.md marks as inferred.
- Use in the CI of the firmware repositories. They still use Renode.
- A way for a test harness outside this repository to drive a board step by
  step, for runs together with an ESP32 emulator.
- Moving RobotSim's Bosch IMU and bq24773 out of `cortexsim-core`, behind the
  device interface the purifier board uses.
- RTL8762CMF: running a real application to its main loop. What the ROM does is
  replaced by stand-ins; see chips/RTL8762C_INTEGRATION.md.
- Checking any of the chip models on silicon.

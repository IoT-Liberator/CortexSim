# CortexSim direction (owner's plan, 2026-12-21)

purifier-emu is the M1 prototype of a shared Cortex-M emulator ("CortexSim")
for RobotSim (S50, STM32F103) and the Xiaomi purifiers, headless in
IoT-Liberator CI, with a SwiftUI/WinUI/GTK4 purifier simulator later.

- Core: one interpreter, variant M0/M3/M4F chosen by configuration without
  slowing the hot loop; memory map and NVIC table per SoC (`ChipDesc`).
- Board devices behind a device interface, outside the core (RobotSim's
  Bosch IMU and bq24773 are still inside `pemu-core` today).
- Chips: STM32F412 (Pro H, M1), GD32F303RC (4 Pro), STM32F030C8 (3C),
  STM32F103 (S50). RTL8762C (Realtek Bee2, M4F; XIP from QSPI, ROM calls
  need a ROM image or high-level emulation) for the SwitchBot robots' BLE,
  needed around mid-January 2027.
- When merging with RobotSim, its S50 fixes are the reference:
  request-driven DMA, byte-paced USART2, ADC3/DMA2 routing, prescaler carry
  between batches, one-pulse mode, TIM8 capture, BASEPRI/IT/PSP fixes.

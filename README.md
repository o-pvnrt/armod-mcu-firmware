# ARMoD MCU Firmware (`armod-mcu`)

STM32 HAL firmware for the ARMoD NUCLEO-F446RE (STM32F446RE) controller, built with STM32CubeIDE.

## Quickstart

### 1. Open in STM32CubeIDE
Import this repository via **File → Open Projects from File System...**

### 2. Build & Flash
Connect the NUCLEO-F446RE via USB (ST-LINK), build the project, and flash using `armod-mcu Debug.launch`.

### 3. Update API Docs (Optional)
```bash
doxygen
```

## Overview
- **Pi Link (`USART1`)** — `PA9`/`PA10` at `115200` baud (DMA), binary protocol (`HEARTBEAT`, `SET_JOINTS`, `SET_LED`, `TELEMETRY`) with a `1500 ms` link watchdog.
- **Servos (`st3215` / `servo_ctrl`)** — 10 Feetech ST3215 joints (4 left arm, 4 mirrored right arm, 2 neck) at `1,000,000` baud via Waveshare adapter (mode `A`).
- **Status LED (`LD2`)** — fast blink when connected to the Pi, slow blink when waiting or timed out.
- **Planned** — LTC4162 battery monitoring (`power_mon`) and WS2812B LEDs (`led_ctrl`).

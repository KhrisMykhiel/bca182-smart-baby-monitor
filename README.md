# Smart Baby Monitor (BCA182)

Standalone nursery monitoring firmware for the **RT-Spark (`STM32F407ZGT6`)** built with PlatformIO, STM32Cube HAL, and FreeRTOS, paired with a live 240×240 onboard LCD dashboard and a Python serial monitor GUI.

## Features

- **Real-Time Environmental & Safety Telemetry:** Tracks ambient temperature (`°C`), humidity (`%`), ambient light (`LX` with automatic `DAY` / `DARK` state), and accelerometer-based posture/motion (`FLAT`, `TILT`, `PRONE!`, `JOLT!`, plus `AZ` in mg).
- **Audio Cry Detection:** Captures audio over `I2S3`/`SPI3` with `DMA1_Stream5` (`ES8388` codec over `GPIOF` I2C) and outputs a `0–100` cry score with a trigger threshold at `32` (`CRY_UI_TRIGGER`).
- **Tiered Alerting:** Drives onboard alert indicators and switches the dashboard banner between:
  - `NURSERY MONITOR` — Emerald green (day) / indigo (night-dark)
  - `WARNING ALERT` — Amber
  - `CRITICAL ALERT!` — Flashing red/white
- **Standalone Onboard LCD UI:** Runs independently of a PC via a FreeRTOS task (`LcdDash`, 768-word stack, `tskIDLE_PRIORITY + 1`, 250 ms refresh rate) with partial redraws and a blinking green heartbeat indicator.
- **PC Companion Dashboard:** Python GUI (`firmware/src/dashboard.py`) for viewing live serial telemetry over UART at `115200` baud.

## Hardware & Pinout

- **MCU Board:** RT-Spark (`STM32F407ZGT6`, PlatformIO board `rt_spark_f407zg`, `HSE_VALUE=8000000`)
- **Onboard Display:** 240×240 **ST7789V3** LCD on **8-bit 8080 FSMC parallel bus** (Bank 3, base `0x68000000`, *not* SPI)
- **Debug / Upload Probe:** ST-Link (`upload_protocol = stlink`)
- **Serial Telemetry:** `115200` baud (e.g., `COM12` on Windows)

### ST7789V3 FSMC Bank 3 Display Mapping

| Signal | STM32 Pin | Function / Configuration |
| :--- | :--- | :--- |
| **Backlight (`BL`)** | `PF9` | GPIO output, active **HIGH** |
| **Reset (`RST`)** | `PD3` | GPIO output, active **LOW** (100 ms pulse) |
| **Chip Select (`CS`)** | `PG10` | `FSMC_NE3` (`AF12_FSMC`) |
| **Data/Command (`DCX` / `RS`)** | `PD13` | `FSMC_A18` (`AF12_FSMC`) |
| **Read Enable (`RD`)** | `PD4` | `FSMC_NOE` (`AF12_FSMC`) |
| **Write Enable (`WR`)** | `PD5` | `FSMC_NWE` (`AF12_FSMC`) |
| **Data `D0–D3`** | `PD14`, `PD15`, `PD0`, `PD1` | `FSMC_D0–D3` (`AF12_FSMC`) |
| **Data `D4–D7`** | `PE7`, `PE8`, `PE9`, `PE10` | `FSMC_D4–D7` (`AF12_FSMC`) |

- **FSMC Register Addresses:** `LCD_REG = 0x6803FFFE` (`A18 = 0`), `LCD_RAM = 0x68040000` (`A18 = 1`)
- **FSMC Bank 3 Timing (Mode A, Extended Mode):** Read `ADDSET=15, DATAST=60`; Write `ADDSET=9, DATAST=8`
- **ST7789V3 Key Settings:** `MADCTL (0x36) = 0x00`, `COLMOD (0x3A) = 0x65`, Display Inversion ON (`0x21`)

### Other Key Peripherals

| Peripheral | Pins | Notes |
| :--- | :--- | :--- |
| **Audio (`SPI3` / `I2S3`)** | `PA15`, `PB3`, `PB5`, `PC7`, `PC11` (or `PB4`) | `ES8388` codec + `DMA1_Stream5` (`DMA_CHANNEL_0`) |
| **Alert LEDs** | `PF11` (Red), `PF12` (Blue) | `alert_led.c` drives `PF12` |
| **Shared I2C Bus** | `GPIOF` (`PF0`/`PF1`) | Thread-safe locking via `SharedI2C_Lock()` / `SharedI2C_Unlock()` |

> **Hardware Note:** The onboard ST7789V3 screen uses FSMC Bank 3 directly via `FSMC_Bank1->BTCR[4..5]` and `FSMC_Bank1E->BWTR[4]`, leaving `SPI2` and `PB12`/`PB13`/`PB15` untouched. Backlight (`PF9`) stays OFF until the initial background fill completes to avoid boot flicker.

## Project Structure

```text
bca182-smart-baby-monitor/
├── firmware/
│   ├── boards/
│   │   └── rt_spark_f407zg.json
│   ├── include/
│   │   ├── alert_manager.h
│   │   ├── audio_cry.h
│   │   └── main.h
│   ├── lib/
│   │   └── FreeRTOS/
│   │       ├── include/
│   │       │   ├── alert_led.h
│   │       │   └── lcd_dashboard.h
│   │       └── portable/GCC/ARM_CM4F/
│   ├── src/
│   │   ├── alert_led.c         # Onboard alert LED driver (PF12)
│   │   ├── alert_manager.c     # Alert thresholds, flags & snapshot API
│   │   ├── audio_cry.c         # ES8388 / I2S3 DMA audio capture & cry scoring
│   │   ├── dashboard.py        # PC serial telemetry dashboard GUI
│   │   ├── lcd_dashboard.c     # FSMC Bank 3 ST7789V3 driver & UI task
│   │   ├── main.c              # FreeRTOS task setup & scheduler startup
│   │   └── sensors.c           # Environmental, light & motion sensor polling
│   ├── fpu_flags.py
│   └── platformio.ini
└── README.md
```

## Getting Started

### 1. Build & Flash Firmware (PlatformIO)

1. Open the `firmware/` folder in **VS Code** with the **PlatformIO IDE** extension installed.
2. Close any running `dashboard.py` instance or open Serial Monitor so your COM port is free.
3. Click **Upload (`→`)** on the VS Code bottom status bar, or open the **PlatformIO Core CLI** (`` `>_` ``) and run:
   ```bash
   pio run -t upload
   ```
4. Press the physical **RESET** button on the RT-Spark. The onboard LCD boots straight into the Nursery Monitor dashboard with no PC required.

### 2. Verify Serial Diagnostics (Optional)

Open the PlatformIO **Serial Monitor** (plug icon) or run:

```bash
pio device monitor -b 115200 -p COM12
```

Replace `COM12` with your board's port if it enumerates differently. After reset, look for:
- `[LCD] FSMC ST7789V3 ID=` (non-`00`/`FF` hex bytes)
- `BCR3=0x00005001`
- `[LCD] Dashboard drawn | Stack Margin: ... words`

### 3. Run the PC Dashboard (Optional)

Close the Serial Monitor first (`Ctrl + C`), then run:

```bash
python firmware/src/dashboard.py
```

## Troubleshooting

- **Access denied / port busy on `COM12`:** Only one app can open a serial port at a time. Stop any active VS Code `Monitor` terminal tab and close `dashboard.py` before uploading or switching tools.
- **`pio` is not recognized in PowerShell:** Use the bottom VS Code PlatformIO icons (**Build `✓`**, **Upload `→`**, **Monitor**, or **Core CLI `` `>_` ``**) instead of a plain PowerShell prompt.
- **Screen stays dark after flashing:** Confirm `src/lcd_dashboard.c` initializes FSMC Bank 3 (`BTCR[4..5]` / `BWTR[4]`), sets `PD3` high after a low pulse, and drives `PF9` high for the backlight.

## Contributors

- **KhrisMykhiel** — Firmware & repository maintainer
- **KJFraser03** (`kenjhim.villanueva@g.msuiit.edu.ph`) — Co-author & collaborator
- **JuswangX** (joshua.rocamora@g.msuiit.edu.ph`)
- **Binyusoph Sansarona** (binyusoph.sansarona@g.msuiit.edu.ph)
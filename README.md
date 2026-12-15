# STM32 Modbus RTU Master-Slave Industrial Controller

A bare-metal **Modbus RTU** Master-Slave communication stack built from scratch in C/C++ for an **STM32 Nucleo-C031C6**, paired with a custom C simulated industrial sensor node in **Wokwi**.

This project demonstrates deterministic protocol handling without external Modbus libraries—implementing a non-blocking state machine, half-duplex RS-485 transceiver flow control (`DE/RE`), silent-interval (`t3.5`) frame boundary detection, and bitwise **CRC-16/MODBUS** validation.

---

## Live Simulation
* **Wokwi Project Link:** `[(https://wokwi.com/projects/483481576223505409)]`
* **Interactive Controls:** Click the green **Modbus RTU Sensor Slave** chip during simulation to adjust live Temperature (`20.0 °C – 85.0 °C`) and Pressure (`90 – 250 kPa`) registers.

---

## System Architecture

```text
+-----------------------------------+           Half-Duplex UART (9600 bps)           +-----------------------------------+

|      STM32 Nucleo-C031C6          |                                                 |   Custom C Modbus Slave (ID 0x01) |
|         (Modbus Master)           |                                                 |     (Industrial Sensor Node)      |
|                                   |  PB6 (TX) --------------------------> RX        |                                   |
|  - Non-Blocking State Machine     |  PB7 (RX) <-------------------------- TX        |  - Input Reg 0x0000: Temp (0.1°C) |
|  - CRC-16/MODBUS (0xA001)         |  PA8 (GPIO) -----------------------> DE/RE      |  - Input Reg 0x0001: Press (kPa)  |
|  - t3.5 Inter-Frame Timer         |                                                 |  - Coil 0x0000: Cooling Fan LED   |
|  - Closed-Loop Alarm (>= 45.0°C)  |  PA2/PA3 ---> USB Virtual COM (115200 bps)      |  - Exception 0x02 Handling        |
+-----------------------------------+                                                 +-----------------------------------+
```

---

## Key Firmware Features

* **Zero-Library Protocol Stack:** Custom frame builder and parser supporting **Function Code `0x04`** (Read Input Registers) and **Function Code `0x05`** (Write Single Coil).
* **Non-Blocking State Machine:** Uses a 3-state architecture (`MB_IDLE` → `MB_RX_WAIT` → `MB_PARSE`) driven by `millis()` timers to prevent CPU blocking and handle slave response timeouts (`250 ms`).
* **RS-485 Half-Duplex Bus Control:** Manages transceiver direction via `PA8` (`DE/RE`), ensuring hardware TX shift-register completion (`flush()`) before switching back to receive mode.
* **Frame Framing & Integrity:** Detects packet completion via the `3.5`-character silent interval (`t3.5`) and verifies every frame with a little-endian **CRC-16 (`0xA001`)** checksum.
* **Closed-Loop Actuation:** Automatically triggers Coil `0x0000` (`0xFF00`) to activate a cooling fan indicator whenever measured temperature exceeds `45.0 °C`.

---

## Hardware & Pinout

| STM32 Nucleo Pin | Peripheral | Connected To | Function |
| :--- | :--- | :--- | :--- |
| **`PB6`** | `USART1_TX` | Slave `RX` | Outgoing Modbus RTU request frames (`9600` baud) |
| **`PB7`** | `USART1_RX` | Slave `TX` | Incoming Modbus RTU response frames (`9600` baud) |
| **`PA8`** | `GPIO_OUT` | Slave `DE_RE` & Green LED | RS-485 Driver/Receiver Enable direction control |
| **`PA2` / `PA3`** | `USART2` | Wokwi Serial Monitor | Diagnostic hex & telemetry logging (`115200` baud) |

---

## Modbus Memory Map (Slave ID `0x01`)

| Register Type | Address | Access | Data Format | Description |
| :--- | :--- | :--- | :--- | :--- |
| **Input Register** | `0x0000` | Read-Only (`FC 0x04`) | `uint16_t` (Big-Endian) | Temperature in tenths of `°C` (e.g., `325` = `32.5 °C`) |
| **Input Register** | `0x0001` | Read-Only (`FC 0x04`) | `uint16_t` (Big-Endian) | Barometric / line pressure in `kPa` (`90 – 250`) |
| **Coil** | `0x0000` | Read/Write (`FC 0x05`) | `0xFF00` / `0x0000` | Thermal alarm cooling fan actuator (`ON` / `OFF`) |

---

## Sample Serial Monitor Output

```text
=== STM32 Nucleo Modbus RTU Master Initialized ===
[TX] 01 04 00 00 00 02 71 CB 
[RX] 01 04 04 01 45 00 65 2B 86 
[DATA] Temp: 32.5 C | Pressure: 101 kPa
[TX] 01 05 00 00 00 00 CD CA 
[RX] 01 05 00 00 00 00 CD CA 
[COIL] Cooling Fan Actuator: OFF (NORMAL)
```

### Frame Breakdown (`[TX] 01 04 00 00 00 02 71 CB`)
* `01` — Target Slave Address (`0x01`)
* `04` — Function Code (`0x04`: Read Input Registers)
* `00 00` — Starting Register Address (`0x0000`)
* `00 02` — Register Quantity (`2` registers = `4` bytes)
* `71 CB` — CRC-16 Checksum (`0xCB71`, transmitted low-byte first)

---

## Repository Structure

```text
├── src/
│   └── sketch.ino               # STM32 Master state machine & CRC-16 firmware
├── custom-chip/
│   ├── modbus-slave.chip.c      # Simulated Modbus RTU slave node in C
│   └── modbus-slave.chip.json   # Custom chip pinout & interactive UI sliders
├── diagram.json                 # Wokwi circuit schematic & connections
└── README.md                    # Project documentation
```

---

## How to Run Locally or on Wokwi
1. Open [Wokwi](https://wokwi.com) and create a new **STM32 Nucleo-C031C6** project.
2. Add a **Custom Chip** named `modbus-slave` (C language) and paste `modbus-slave.chip.c` and `modbus-slave.chip.json`.
3. Copy `sketch.ino` and `diagram.json` into their respective tabs.
4. Click **Start Simulation**, open the **Serial Monitor** at `115200` baud, and adjust the slave chip sliders to test threshold triggering.

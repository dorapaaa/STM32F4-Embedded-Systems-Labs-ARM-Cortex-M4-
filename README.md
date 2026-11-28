# Embedded Systems & Peripherals Labs on STM32 (ARM Cortex-M4)

A collection of three bare-metal embedded systems laboratories developed in **C** and **ARM Thumb-2 Assembly** for the **STMicroelectronics NUCLEO-F411RE** (`ARM Cortex-M4`) microcontroller using **Keil MDK-ARM uVision5**.

---

## Architecture Overview

Across the three laboratories, the firmware progresses from low-level **C / Assembly interoperability (AAPCS)** and stack-based recursion to a fully **event-driven, non-blocking embedded architecture**. To maximize responsiveness and minimize power consumption, the CPU enters sleep mode via **`__WFI()`** and wakes exclusively on hardware interrupts (**SysTick**, **UART RX**, and **EXTI**), using **FIFO ring buffers**, **bitwise event flags (`pending_msgs`)**, and **Hardware Abstraction Layers (HAL)** to decouple time-critical ISRs from main-loop processing.

---

## Lab 1: Smart Access Control System (`lab1/`)

Implements a PIN authentication and cryptographic unlock pipeline combining **C** test orchestration with **ARM Thumb-2 Assembly** routines adhering to the **ARM Architecture Procedure Call Standard (AAPCS)** (`R0` argument/return passing and shared global data variables):

* **`access_functions.s`**: Implements four Assembly routines with global result mirroring (`access_hash_value`, `clearance_level_value`, `lucas_value`, `checksum_value`):
  * **`Access_Hash`**: Iterates over the PIN string via **`LDRB`**, incorporating string length and applying **`LSLS #1`** for uppercase letters, bitmask **`0xDF`** for lowercase letters, and a prime-number **Look-Up Table (`digit_lut`)** for decimal digits.
  * **`Clearance_Level`**: Computes the **Hamming Weight** (population count) of the hash via **`ANDS #1`** and **`LSRS`**, followed by modulo-6 reduction (`0`–`5`) using **`UDIV`** and **`MLS`**.
  * **`Lucas`**: Recursively evaluates the $n$-th **Lucas number** ($L_0 = 2, L_1 = 1$), preserving callee-saved registers and the Link Register across nested calls via **`PUSH {R4, R5, R6, LR}`** and **`POP {R4, R5, R6, PC}`**.
  * **`Salted_Checksum`**: Computes a salted XOR checksum (`salt = 0xAA`) across all input PIN characters using **`EORS`**.
* **`main.c`**: Executes automated verification across five PIN test vectors (`"A9b3"`, `"1234"`, `"aZ0!"`, `"Hello42"`, `"M4"`) and outputs register return values alongside memory-stored globals via **ITM Stimulus Port 0 (`printf`)**.

---

## Lab 2: Interrupt-Driven Profile Control System (`lab2/`)

Implements a deterministic, non-blocking LED frequency-profile controller driven by **UART serial commands** and a hardware **Emergency Stop (E-STOP)** button:

* **`main_solution.c`**: Integrates a **4-state Finite State Machine** (`SYS_IDLE`, `SYS_RUNNING`, `SYS_HALTED`, `SYS_UNLOCK_WAIT`), **1 ms SysTick time-base (`elapsed()`)**, and NVIC-prioritized interrupts (`PRIO_ESTOP = 0`, `PRIO_TIMER = 1`, `PRIO_UART = 3`):
  * **UART & FIFO Buffering**: Decouples `uart_rx_isr` from command parsing using a circular **FIFO Queue (`rx_queue`)** and **critical sections (`__disable_irq()` / `__enable_irq()`)** to prevent race conditions on `pending_msgs`.
  * **Zero-Division Frequency Synthesis**: Maps profile digits (`1`–`9`) to half-period toggle intervals (`500 ms` down to `56 ms`) via a precomputed **Look-Up Table (`toggle_ms_lut`)**, supporting both one-shot (`"4152"`) and continuous loop (`"415-"`) execution.
  * **Hardware E-STOP & Recovery**: Configures User Button **`PC13`** on **`EXTI15_10_IRQHandler`** (falling edge, `200 ms` software debounce) to trigger an immediate safety halt (`SYS_HALTED`), requiring a two-step override (`PC13` press $\rightarrow$ `"UNLOCK"` command within `5 s`) to resume operation.
* **`queue.c` / `queue.h` & `leds.c` / `leds.h`**: Modular circular byte buffer and onboard LED control drivers.

---

## Lab 3: BMP280 Environmental Telemetry & Alarm System (`lab3/`)

Implements an **I2C-based environmental telemetry and safety-monitoring node** interfacing with a **Bosch BMP280** barometric pressure and temperature sensor:

* **`bmp280.c` / `bmp280.h`**: Bus-agnostic **Hardware Abstraction Layer (HAL)** sensor driver supporting both **I2C** (`0x76` / `0x77`) and **SPI** via board-level function-pointer callbacks (`i2c_read`, `i2c_write`, `spi_transfer`), chip-ID verification (`0x58`), factory calibration register extraction, fixed-point temperature/pressure compensation, configurable **IIR filtering**, and **Active (`Normal`) / Eco (`Forced`)** power modes.
* **`i2c.c` / `i2c.h`**: Configures **`I2C1`** (`PB8` SCL, `PB9` SDA, `100 kHz`) with timeout-protected bus transactions returning explicit status codes (`0` on success, `-1` on bus/timeout error).
* **`main.c`**: Coordinates a **3-state FSM** (`SYS_ACTIVE`, `SYS_ECO`, `SYS_ALARM`) with state retention (`previous_state`), a **10-sample Circular Buffer (`pressure_buffer`)** for historical pressure tracking and barometric altitude estimation, a **unified EXTI callback (`unified_button_callback`)** shared between **`PC13`** (ground-pressure $P_0$ calibration) and **`PA4`** (Active/Eco mode toggle, `500 ms` debounce), and UART runtime commands (`f` IIR filter toggle, `c` alarm clear, `s` status & history report).

---

## Verification & Testing

All three laboratories were verified on physical **NUCLEO-F411RE** hardware using **Keil uVision5 Debug Mode (ITM Trace)** and **Tera Term (`9600 baud`)**:

| Lab | Core Peripherals & Interfaces | Verification & Stress Scenarios | Status |
| :--- | :--- | :--- | :---: |
| **Lab 1** | ARM Core Registers, Stack, ITM SWO Trace | 5 PIN vectors (`"A9b3"`, `"1234"`, `"aZ0!"`, `"Hello42"`, `"M4"`), step-by-step register & memory inspection | **Verified** |
| **Lab 2** | UART2, SysTick (`1 ms`), EXTI (`PC13`), GPIO LEDs | Valid/looping profiles, invalid input rejection, `4 s` / `5 s` timeouts, E-STOP halt & `"UNLOCK"` recovery | **Verified** |
| **Lab 3** | I2C1 (`PB8`/`PB9`), UART2, SysTick, EXTI (`PC13`, `PA4`), `PA8` LED | BMP280 register read & IIR filtering (`f`), $P_0$ calibration, 3-rule alarm triggers ($T > 35^\circ\text{C}$, $\Delta P > 10\text{ hPa}$, rapid drop $> 5\text{ hPa}$), state recovery (`c`) | **Verified** |

---

## Tools & Documentation

* **Target Hardware:** STMicroelectronics **NUCLEO-F411RE** (`STM32F411RET6`, ARM Cortex-M4), Bosch **BMP280** Sensor
* **Languages & Toolchain:** Embedded C, ARM Thumb-2 Assembly, **Keil MDK-ARM uVision5**, **Tera Term**
* **Technical Reports:** Full laboratory reports (in Greek, covering architecture design, debugging challenges, and test logs) are included inside `Lab1/`, `Lab2/`, and `Lab3/`.
* **Authors:** Developed collaboratively by a 2-member student team (**Team 12**) for the *Microprocessors and Peripherals* laboratory course.

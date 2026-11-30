# STM32 Self-Balancing Robot

[![Tests](https://github.com/corki1337/stm32-self-balancing-robot/actions/workflows/tests.yml/badge.svg)](https://github.com/corki1337/stm32-self-balancing-robot/actions/workflows/tests.yml)

A two-wheeled inverted-pendulum robot built on the **STM32L476RG** with **FreeRTOS**. It can balance with either of two controllers: a **cascaded PID** (PI wheel-speed loop + PD tilt-angle loop) or a **full-state LQR** designed from a physical model of the robot in MATLAB. Tilt angle is estimated from an **MPU6050** by a two-state **Kalman filter** (angle + gyroscope bias), with a complementary filter running alongside as a reference. Drive and steering commands come from an RC transmitter through an **ExpressLRS** receiver over the **CRSF** protocol, implemented from scratch and covered by host-side unit tests that run in GitHub Actions.

<p align="center">
  <img src="docs/demo.gif" alt="Robot balancing and driving under RC control" width="480">
</p>

---

## Table of Contents

- [Key Features](#key-features)
- [Hardware](#hardware)
- [Wiring (Pinout)](#wiring-pinout)
- [Software Architecture](#software-architecture)
- [State Measurement](#state-measurement)
- [Controllers](#controllers)
  - [Cascaded PID](#cascaded-pid)
  - [LQR](#lqr)
  - [PID vs LQR](#pid-vs-lqr)
- [Motor Drive](#motor-drive)
- [CRSF Reception from ExpressLRS](#crsf-reception-from-expresslrs)
- [Telemetry Logging](#telemetry-logging)
- [Unit Tests and CI](#unit-tests-and-ci)
- [Safety](#safety)
- [Project Structure](#project-structure)
- [Building and Flashing](#building-and-flashing)
- [Tuning](#tuning)
---

## Key Features

- **1 kHz stabilization loop** in a high-priority FreeRTOS task, using `vTaskDelayUntil` for zero period drift.
- **Two interchangeable controllers** behind a common interface (`balance_update()`): cascaded PID or LQR, selected with a single field.
- **LQR designed from a physical model**: 4-state linearized model (position, velocity, tilt, tilt rate) with a DC motor model including back-EMF; gains computed in MATLAB (`tools/robot_model.m`).
- **Cascaded PID**: outer PI wheel-speed loop (100 Hz) sets the tilt reference for an inner PD angle loop (1 kHz), with the D-term taken from the gyroscope and anti-windup.
- **Kalman filter for tilt**: estimates the tilt angle and the residual gyroscope bias, tuned from logged comparisons against a complementary filter.
- **Wheel speed at 1 kHz** from a 10 ms sliding window over encoder counts, without losing resolution.
- **Custom CRSF parser**: sync on the address byte, CRC-8 (DVB-S2) verification, and unpacking of 16 × 11-bit channels.
- **UART with DMA in Receive-to-Idle mode**: one interrupt per frame instead of per byte; processing runs in a task, not in the ISR.
- **Telemetry logging** at 100 Hz over UART, with Python scripts to record CSV logs and plot them.
- **Host-side unit tests** (Unity + AddressSanitizer) for the CRSF decoder, run on every push and pull request via **GitHub Actions**.
- **Failsafe**: no receiver data for 200 ms zeros out the drive and steering commands.
- **Motor shutdown** when the robot tips over (tilt exceeds 50°).

---

## Hardware

| Component | Model | Role |
|---|---|---|
| Microcontroller | STM32L476RG (Nucleo-L476RG), Cortex-M4F, 80 MHz | logic, control, FreeRTOS |
| IMU | MPU6050 (I²C) | accelerometer and gyroscope |
| Motor drivers | 2× TI DRV8874 (PH/EN mode) | H-bridges for DC motors |
| Motors | 2× DC, 18.75:1 gearbox, 11 PPR Hall encoders | drive and wheel speed measurement |
| Wheels | Ø 65 mm | |
| RC receiver | ExpressLRS ER4 (CRSF output) | receives commands from transmitter |
| Transmitter | RC transmitter with ExpressLRS module | control |

---

## Wiring (Pinout)

| Signal | STM32 Pin | Peripheral | Notes |
|---|---|---|---|
| Left motor PWM (EN) | PA0 | TIM2_CH1 | 20 kHz |
| Right motor PWM (EN) | PA1 | TIM2_CH2 | 20 kHz |
| Left motor direction (PH) | PA8 | GPIO `LEFT_MOTOR_PH` | |
| Right motor direction (PH) | PC9 | GPIO `RIGHT_MOTOR_PH` | |
| Left encoder A/B | PA6 / PA7 | TIM3_CH1 / CH2 | encoder mode |
| Right encoder A/B | PB6 / PB7 | TIM4_CH1 / CH2 | encoder mode |
| MPU6050 SCL / SDA | PB8 / PB9 | I2C1 | Fast Mode, 400 kHz |
| CRSF from receiver (RX TX pin) | PA10 | USART1_RX | 420000 baud, DMA1 Ch5 |
| CRSF to receiver (RX RX pin) | PA9 | USART1_TX | unused (no telemetry) |
| Telemetry log | PA2 / PA3 | USART2 | 921600 baud, via ST-LINK VCP |

---

## Software Architecture

The system runs on **FreeRTOS** (CMSIS-RTOS v2) with three application tasks:

```mermaid
flowchart LR
    RX[ExpressLRS ER4] -- CRSF 420 kbaud --> UART[USART1 + DMA<br/>Receive-to-Idle]
    UART -- IDLE IRQ --> ISR[HAL_UARTEx_RxEventCallback]
    ISR -- xTaskNotifyFromISR<br/>frame size --> COMM[vCommunicationTask<br/>low priority]
    COMM -- CRSF decode<br/>deadzone, scaling --> Q[(rcQueue<br/>depth 1)]
    Q -- xQueueReceive --> CTRL[vControlTask<br/>high priority, 1 kHz]
    IMU[MPU6050] -- I2C --> CTRL
    ENC[Encoders<br/>TIM3 / TIM4] --> CTRL
    CTRL -- PWM + PH --> DRV[DRV8874 ×2]
    CTRL -- every 10 ms --> LQ[(logQueue<br/>depth 5)]
    LQ --> LOG[vLoggingTask<br/>low priority]
    LOG -- CSV lines<br/>921600 baud --> PC[PC: tools/log_to_csv.py]
```

| Task | Priority | Period | Responsibility |
|---|---|---|---|
| `vControlTask` | `osPriorityHigh` | 1 ms | IMU read, angle filter, wheel odometry, controller, motor drive |
| `vCommunicationTask` | `osPriorityLow` | event-driven (CRSF frame) or every 200 ms | CRSF reception and decoding, command forwarding to queue |
| `vLoggingTask` | `osPriorityLow` | event-driven (log frame) | formatting log frames and sending them over USART2 |

### Inter-Task Communication

- **ISR → communication task**: *direct-to-task notification* (`xTaskNotifyFromISR` with `eSetValueWithOverwrite`). The notification value carries the number of bytes received, so no separate queue or semaphore is needed.
- **Communication task → control task**: a queue `rcQueue` of **depth 1**, written via `xQueueOverwrite`. It always holds only the most recent command (`RC_Command_t { speed, turn }`), so the controller never acts on stale stick positions.
- **Control task → logging task**: a queue `logQueue` of depth 5, written with zero timeout. If the logger falls behind, frames are dropped; the control loop never blocks on logging.

---

## State Measurement

Both controllers read the same state, gathered every 1 ms into `Balance_State_t`:

| Field | Source | Unit |
|---|---|---|
| `angle` | Kalman filter (IMU) | ° |
| `angle_rate` | gyroscope Y axis | °/s |
| `wheel_speed` | encoders, 10 ms sliding window + low-pass filter | ticks / 10 ms |
| `wheel_pos` | encoders, accumulated | ticks |

### Tilt Angle

The gyroscope tracks fast changes but drifts when integrated; the accelerometer gives an absolute angle relative to gravity but is noisy and disturbed by the robot's own accelerations. Both filters below combine the two: short-term motion from the gyroscope, long-term reference from the accelerometer.

Both use the same accelerometer angle (`accel_angle()` in `filters.c`):

```
θ_acc = atan2(a_x, √(a_y² + a_z²))
```

The Kalman filter drives the controllers. The complementary filter still runs every cycle and is logged next to it for comparison.

#### Kalman Filter (used by the controllers)

**State and inputs**

```
x = [ θ, b ]ᵀ        tilt angle [°], gyroscope bias [°/s]
ω = −gyro_y          gyroscope rate, used in the prediction step
z = θ_acc            accelerometer angle, used in the correction step
```

**Model**

```
θ_k = θ_{k−1} + dt · (ω − b)
b_k = b_{k−1}
```

The gyroscope is already zeroed at startup (see below), so `b` tracks only the **residual bias**, for example drift as the sensor warms up. The accelerometer measures only the angle, but the filter still estimates the bias through the correlation between angle error and bias error that builds up in `P` during prediction.

**Every 1 ms (`KalmanUpdate()` in `filters.c`)**

1. **Predict**: integrate the bias-corrected gyro rate, then grow the covariance: `P = F·P·Fᵀ + Q·dt`, with `F = [[1, −dt], [0, 1]]`.
2. **Correct**: innovation `y = θ_acc − θ`, innovation variance `S = P₀₀ + R`, gains `K = [P₀₀, P₁₀]ᵀ / S`. Update `θ` and `b` with `K·y`, then shrink the covariance: `P = (I − K·H)·P`, with `H = [1, 0]`.

**Parameters**

| Parameter | Value | Meaning |
|---|---|---|
| `Q_angle` | 0.001 | process noise of the angle (gyroscope noise) |
| `Q_bias` | 0.0003 | how fast the gyroscope bias may drift |
| `R_measure` | 1.0 | accelerometer angle noise |
| initial `θ` | first accelerometer reading | not 0°, so the filter does not need to converge at startup |
| initial `b` | 0 | gyroscope already calibrated |
| initial `P` | diag(1, 0.1) | ≈ 1° angle and ≈ 0.3 °/s bias uncertainty |

At steady state the angle gain settles near `K₀ ≈ √(Q_angle·dt / R) ≈ 0.001`. That is about half the complementary filter's `1 − α = 0.002`, so the Kalman filter relies on the accelerometer less, with a time constant of roughly 1 s.

#### Tuning From Logs

The parameters were chosen by logging both filters side by side (`tools/plot_filters.py`) during manual pushes:

| Setting | Observation |
|---|---|
| `R = 0.03`, `Q_bias = 0.003` (common values from online examples) | Kalman gain ≈ 3× the complementary one. Pushes produced **6–9° spikes** in the Kalman angle that the gyroscope did not confirm: horizontal acceleration from the push corrupts `θ_acc`. |
| `R = 0.3` | Spikes gone; both filters nearly identical. Slow **±0.75° waves** remained after each push, as the bias estimate absorbed push transients and then relaxed back over 2–3 s. |
| `R = 1.0`, `Q_bias = 0.0003` | Waves reduced and gone within about 1 s; the difference between the filters is flat at rest. The robot balances on this estimate with the LQR, gains unchanged. |

At rest the complementary angle sits about 0.1–0.25° away from the Kalman angle, with the offset changing between power-ups. This is consistent with a residual gyroscope bias, which a complementary filter turns into a constant angle error (≈ bias × τ). The Kalman filter estimates the bias and removes it.

<p align="center">
  <img src="docs/filters_comparison.png" alt="Complementary vs Kalman tilt angle during manual pushes, and their difference" width="800">
  <br><em>Complementary vs Kalman filter (final tuning), robot balancing with the LQR on the Kalman estimate</em>
</p>

#### Complementary Filter (reference)

```
θ = α · (θ_prev − ω_y · dt) + (1 − α) · θ_acc
```

| Parameter | Value | Meaning |
|---|---|---|
| `α` | 0.998 | trust in the gyroscope |
| `dt` | 1 ms | loop period |
| time constant | ≈ 0.5 s | `τ = α·dt / (1 − α)` |

This is the same structure as the Kalman correction step with a fixed gain `K = 1 − α`, but without a bias state.

**MPU6050 configuration**: accelerometer ±2 g, gyroscope ±500 °/s, DLPF setting 3 (≈ 44 Hz), all 14 data bytes read in one I²C transfer from `0x3B`. The gyroscope zero offset is averaged over 500 samples at startup, so **the robot must remain stationary during calibration**.

### Wheel Speed and Position

Encoders run in TIM3/TIM4 encoder mode (`TI1`, both edges of channel A), giving **412.5 ticks per wheel revolution** (2 × 11 PPR × 18.75).

Counting ticks over a single 1 ms period would give only a few counts and a heavily quantized signal. Instead, the last 10 counter readings are kept in a ring buffer and the speed is the difference against the reading from 10 ms ago. This gives the resolution of a 10 ms measurement, refreshed every 1 ms. A first-order low-pass filter (`α = 0.035` at 1 kHz) smooths it further. Differences are computed on `int16_t`, so 16-bit counter overflow is handled automatically.

Wheel position is the running sum of per-cycle encoder increments (average of both wheels).

---

## Controllers

The controller is selected by `mode` in `Balance_Controller_t` (`control_task.c`): `0` = cascaded PID, `1` = LQR. Both return the motor command `u` as a duty cycle in percent (±100), which then goes through the turn mixer:

```
left  = u − turn
right = u + turn
```

If adding the turn command would push either motor beyond ±100%, the turn is ignored. **Staying upright takes priority** over executing a turn.

### Cascaded PID

```mermaid
flowchart LR
    SP[speed setpoint<br/>from transmitter] --> PS[PI speed<br/>100 Hz]
    WS[wheel speed] --> PS
    PS -- angle setpoint<br/>±5° --> PA[PD angle<br/>1 kHz]
    ANG[tilt angle] --> PA
    GYR[tilt rate<br/>from gyroscope] -- D-term --> PA
    PA -- u ±100% --> MIX[turn mixer]
```

**Inner loop: angle (1 kHz)**

| Parameter | Value |
|---|---|
| `kp` | 10 |
| `kd` | 0.45 |
| `ki` | 0 |
| saturation | ±100 (% PWM duty) |

The derivative term does not differentiate the error; it takes the angular rate straight from the gyroscope:

```
u = kp · (θ_ref − θ) − kd · ω_gyro + ki · ∫e dt
```

This gives a clean D signal without numerical differentiation noise and without jerks when the angle setpoint changes.

**Outer loop: speed (100 Hz)**

A PI controller (`kp = 1.5`, `ki = 0.1`) compares the wheel speed with the commanded speed and outputs the **angle setpoint** for the inner loop, clamped to **±5°**. To drive forward the robot must first lean forward: the speed loop tilts the robot and the angle loop "catches up" with the tilt. With zero commanded speed, the same loop corrects slow drift.

**Anti-windup**: when the output saturates, the last integrator increment is rolled back (*conditional integration*).

### LQR

The LQR uses a linearized model of the robot as a cart with an inverted pendulum, driven by two DC motors. The model and gain design are in [`tools/robot_model.m`](tools/robot_model.m).

**State and input**

```
x = [ x, ẋ, θ, θ̇ ]ᵀ        position [m], velocity [m/s], tilt [rad], tilt rate [rad/s]
u = motor voltage [V]     same voltage on both motors
```

**Model**

- Body mass, center-of-mass height and moment of inertia are computed from the individual parts (motors, main body block, top part).
- Wheel inertia is modeled as a solid disc.
- The motors are modeled from winding resistance (14.8 Ω), motor constant (0.0191 V·s/rad) and gear ratio (18.75), including **back-EMF**. The motor torque therefore depends on the relative speed between the wheel and the body (`ẋ/r − θ̇`).

**Gain design**

```matlab
Q   = diag([200, 5, 500, 20]);   % x, ẋ, θ, θ̇
R_u = 20;
K   = lqr(A, B, Q, R_u);         % K = [-3.162, -23.120, -25.932, -2.902]
```

`Q(1)` sets how firmly the robot holds its position, `Q(3)` how stiffly it holds the upright, and `R_u` scales down the overall aggressiveness. A smaller `R_u` gave noticeably higher gains on the tilt rate, which made the robot vibrate due to gyro noise, gearbox backlash and the motor deadzone.

**Implementation (`balance.c`)**

Every 1 ms the firmware converts the measured state to the SI units the model expects:

| State | Conversion |
|---|---|
| θ | `angle · π/180` |
| θ̇ | `angle_rate · π/180` |
| x | `wheel_pos · (2πr / 412.5) + r · θ` |
| ẋ | `wheel_speed · (2πr / 412.5) / 0.01 s + r · θ̇` |

The `+ r·θ` terms are needed because the encoders measure wheel rotation **relative to the body**, not relative to the ground.

The control law `u = −K · (x − x_ref)` gives volts, which are converted to duty cycle with a fixed supply voltage: `u_% = u_V / 12 V · 100`. The commanded speed from the transmitter becomes the velocity reference, and the position reference is integrated from it (`x_ref += v_ref · dt`), so the robot holds position when the stick is centered and follows it when driving.

The model is continuous-time. At a 1 kHz loop rate, gains from a discrete design (`lqrd`, Ts = 1 ms) differ by about 1%, so the continuous gains are used directly.

### PID vs LQR

Both controllers balancing in place and recovering from manual pushes (complementary filter, same robot and surface):

<p align="center">
  <img src="docs/PID_CascadeController.png" alt="Cascaded PID: tilt angle, angle setpoint and motor output" width="800">
  <br><em>Cascaded PID</em>
</p>

<p align="center">
  <img src="docs/LQRcontroller.png" alt="LQR: tilt angle and motor output" width="800">
  <br><em>LQR</em>
</p>

Observations:

- **PID**: after a push, the speed loop drives the angle setpoint into its ±5° limit and holds it there while the robot brakes, so a recovery takes about 2 s. In the last part of the log the robot leans about −2° while the speed loop slowly removes the drift.
- **LQR**: pushes of up to about 7–9° are recovered within roughly 1 s, with a single overshoot. Because position is part of the state, the LQR also pulls the robot back toward its starting point; the PID cascade only controls speed. Bursts of vibration may appear while braking (around 10 s in the plot), caused by encoder quantization and gearbox backlash at low wheel speed.
- The pushes were applied by hand, so their size differs between runs, and wheel position was not logged. The plots show qualitative behavior and are not a strict benchmark.

---

## Motor Drive

The **DRV8874** driver operates in **PH/EN mode**:

- **EN** is the PWM output from TIM2: 80 MHz / 4000 = **20 kHz**, above the audible range.
- **PH** is a GPIO pin that sets the direction of rotation.

The input to `DRV8874_set_speed()` is a duty cycle in percent, from −100 to +100. Before reaching the PWM, the value passes through `motor_logic()`:

| Input range | Result | Purpose |
|---|---|---|
| \|u\| < 2 | 0 | deadzone, prevents motor buzzing while standing |
| 2 ≤ \|u\| < 3 | ±3 | static friction compensation, motor won't spin below a certain threshold |
| \|u\| > 100 | ±100 | saturation |
| NaN | 0 | protection against invalid controller output |

`motor_logic()` has no HAL dependencies, so it can be tested on the host.

---

## CRSF Reception from ExpressLRS

### Physical Layer

- **USART1, 420000 baud, 8N1**, pin PA10.
- **DMA in Receive-to-Idle mode** (`HAL_UARTEx_ReceiveToIdle_DMA`). Bytes are transferred to the buffer without CPU involvement; an interrupt fires only when the line goes idle, i.e. after a complete frame. The DMA half-transfer interrupt is disabled.

### RC Frame Format (`RC_CHANNELS_PACKED`)

| Byte | Content |
|---|---|
| 0 | address: `0xC8` (flight controller) |
| 1 | length: `24` (type + payload + CRC) |
| 2 | type: `0x16` (RC channels packed) |
| 3–24 | 16 channels × 11 bits = 22 bytes, little-endian |
| 25 | CRC-8 |

### Decoding (`crsf.c`)

1. **Synchronization**: scan the buffer for `0xC8`, length `24` and type `0x16`. The DMA buffer does not always start at the beginning of a frame.
2. **CRC-8 DVB-S2** (polynomial `0xD5`, 256-entry lookup table) computed over the bytes from the type field through the end of the payload and compared to the last byte of the frame.
3. **Channel unpacking**: for channel `i`, the bit offset is `i · 11`. Bytes are read from the payload as a 32-bit word, shifted by `bit_offset % 8` and masked with `0x7FF`.

### Mapping to Commands

CRSF channel values: **172** (min), **992** (center), **1811** (max).

| Channel | Command | Scaled range |
|---|---|---|
| CH1 | `turn` (steering) | ±30 |
| CH2 | `speed` (drive) | ±5 encoder ticks / 10 ms (≈ ±0.25 m/s) |

```
value = (channel − 992) · MAX / 819     # deadzone ±8 around center
```

---

## Telemetry Logging

Every 10 ms the control task sends a `Log_Frame_t` to the logging task, which formats it as one CSV line and sends it over USART2 (ST-LINK virtual COM port, **921600 baud**):

| Column | Content |
|---|---|
| `tick` | FreeRTOS tick [ms] |
| `complementary_angle` | tilt angle from the complementary filter (reference) [°] |
| `kalman_angle` | tilt angle from the Kalman filter (used by the controllers) [°] |
| `angle_setpoint` | angle setpoint of the PID cascade [°] |
| `u` | controller output [% PWM] |
| `wheel_speed` | filtered wheel speed [ticks / 10 ms] |

On the PC side (`tools/`, requires Python 3):

```bash
pip install -r tools/requirements.txt
python tools/log_to_csv.py    # records to logs/<timestamp>.csv, stop with Ctrl+C
python tools/plot_control.py  # most recent log: tilt angle, angle setpoint, controller output
python tools/plot_filters.py  # most recent log: complementary vs Kalman angle and their difference
```

The serial port is set by `PORT` in `log_to_csv.py`. The `logs/` directory is git-ignored.

---

## Unit Tests and CI

The CRSF decoder is tested on the host (no hardware needed) with the [Unity](https://github.com/ThrowTheSwitch/Unity) framework, included as a git submodule in `test/unity`. Tests are built with **AddressSanitizer**, so out-of-bounds reads in the parser fail the test run.

Test cases (`test/test_crsf.c`) cover:

- CRC-8 against a standard check vector,
- valid frames: all channels at maximum, single channels (CH1, CH2, CH16) at maximum, center values,
- rejection of a wrong sync byte, wrong length, wrong frame type, bad CRC and a too-short buffer,
- frame synchronization when the frame is shifted in the buffer or preceded by a false sync byte.

Running locally:

```bash
git submodule update --init
cmake -S test -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

**GitHub Actions** (`.github/workflows/tests.yml`) runs the same steps on Ubuntu on every push to `main` and on every pull request. The badge at the top of this README shows the current status.

---

## Safety

| Condition | Response |
|---|---|
| No receiver data for 200 ms | `speed = 0`, `turn = 0`: robot stands in place and keeps balancing |
| Corrupted frame (bad CRC) | ignored, last valid command is kept |
| Tilt > 50° (tip-over) | motors disabled permanently until reset |
| IMU read error | 2 ms I²C timeout, loop uses the last valid angle |

Failsafe works via the `xTaskNotifyWait` timeout: if no UART notification arrives within 200 ms, the communication task writes zeros to the queue on its own. The short I²C timeout keeps a failed IMU read from stalling the 1 kHz loop.

---

## Project Structure

```
Core/
├── Inc/                       # headers for the modules below
└── Src/
    ├── main.c                 # peripheral init, task and queue creation
    ├── control_task.c         # 1 kHz loop: IMU, odometry, controller, motors, log frames
    ├── balance.c              # controller selection, PID cascade, LQR state conversion
    ├── pid.c                  # PID with D-from-measurement and anti-windup
    ├── lqr.c                  # state-feedback law u = −K(x − x_ref) with saturation
    ├── filters.c              # accelerometer angle, Kalman filter, complementary filter
    ├── mpu6050.c              # init, gyroscope calibration, I²C read
    ├── encoder.c              # encoder timers
    ├── DRV8874.c              # PWM + PH output, tip-over stop
    ├── motor_logic.c          # deadzone, minimum duty, saturation (HAL-free)
    ├── communication_task.c   # UART/DMA reception, failsafe, scaling
    ├── crsf.c                 # sync, CRC-8, channel unpacking
    └── logging_task.c         # CSV formatting, USART2 output
test/
├── test_crsf.c                # CRSF unit tests
├── CMakeLists.txt
└── unity/                     # Unity test framework (submodule)
tools/
├── robot_model.m              # robot model and LQR gain design (MATLAB)
├── log_to_csv.py              # serial log recorder
├── plot_control.py            # controller log plotter
├── plot_filters.py            # tilt filter comparison plotter
└── requirements.txt
docs/                          # demo GIF and plots
.github/workflows/tests.yml    # CI
```

Peripheral and FreeRTOS configuration is in `robocik.ioc` (STM32CubeMX).

---

## Building and Flashing

**Requirements:** STM32CubeIDE 1.16+ and a Nucleo-L476RG board (or an STM32L476RG with ST-LINK).

1. Clone with submodules: `git clone --recursive https://github.com/corki1337/stm32-self-balancing-robot.git`
2. `File → Import → Existing Projects into Workspace` and select the repository directory.
3. Choose the controller: `mode` in `Balance_Controller_t` in `control_task.c` (`0` = PID, `1` = LQR).
4. `Project → Build Project`.
5. `Run → Debug` flashes via ST-LINK.

**At startup** the robot must remain stationary (ideally propped upright) for about 2 seconds while the gyroscope calibration runs.

### ExpressLRS Receiver Settings

- Output protocol: **CRSF**.
- Receiver baud rate: **420000** (ELRS default).
- Transmitter channel order: **AETR**.

---

## Tuning

### Cascaded PID

1. **Angle loop only** (speed loop disabled, angle setpoint = 0): increase `kp` until the robot starts oscillating, then increase `kd` until the oscillations disappear.
2. **Speed loop**: start with a small `kp` until the robot stops drifting away. `ki` removes slow drift in one direction.
3. **Angle setpoint saturation (±5°)** limits how far the speed loop can tilt the robot, effectively capping the maximum acceleration.

### LQR

1. Change `Q` / `R_u` in `tools/robot_model.m`, run it and paste the printed `K` into `control_task.c`.
2. Change one weight at a time, by a factor of 2–3, and compare logs from the same test.
3. Vibrations while standing: increase `R_u` or reduce `Q(4)`. Slow position drift: increase `Q(1)`.

### Kalman Filter

Parameters are set in the `KalmanFilter_t` initializer in `control_task.c`. Compare both filters with `tools/plot_filters.py` and change one value per test.

1. **Spikes during pushes or braking** (the accelerometer's own acceleration leaking in): increase `R_measure`.
2. **Slow correction of drift** (angle takes long to settle after a disturbance): decrease `R_measure` or increase `Q_angle`.
3. **Slow waves in the difference plot after pushes** (bias estimate reacting to transients): decrease `Q_bias`. The real bias drifts over minutes, not seconds.

`MAX_SPEED` and `MAX_TURN` in `communication_task.c` set the stick sensitivity for both controllers.

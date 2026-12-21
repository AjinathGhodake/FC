# STM32 Flight Controller

In-progress custom quadcopter flight controller for Aj's S500 (not finished; the drone flies on its Pixhawk 2.4.8), on an STM32F411 Black Pill with MPU-6050, BMP280, QMC5883P compass, NEO-6M GPS and an ExpressLRS receiver.

Code, pin map and architecture are in `README.md`. Sibling project: `~/workspace/IOT/esp32-wifi-ble-mavlink` (ESP32-S3 companion that can bridge this controller's MAVLink to QGroundControl over Wi-Fi). Moved here from `~/development/python/POC/` on 2026-11-22; remote `git@personal.github.com:AjinathGhodake/FC.git`.

## Hardware Procurement Status

This section tracks which components have already been purchased and which are planned for future phases.

---

# Sensors and Modules Purchased

## STM32 Development Board
Board: STM32F411CEU6 (Black Pill)

Purpose:
- Embedded development
- Sensor integration testing
- Flight controller experiments

Status: Purchased

---

## Magnetometer (Compass)

Module: GY-271 board with **QMC5883P** chip (by QST Corporation)

IMPORTANT: The GY-271 module was labeled/sold as HMC5883L but actually contains a QMC5883P chip.
This is a completely different chip with a different register map.
- QMC5883P I2C address: 0x2C
- HMC5883L address: 0x1E (NOT this chip)
- QMC5883L address: 0x0D (NOT this chip either)
- Chip ID: register 0x00 = 0x80

QMC5883P Register Map:
- 0x00: Chip ID (0x80)
- 0x01-0x06: Data registers (X_LSB, X_MSB, Y_LSB, Y_MSB, Z_LSB, Z_MSB)
- 0x09: STATUS register (read-only, bit 0 = DRDY)
- 0x0A: CONF1/CTL1 (mode, ODR, oversample) — control register
- 0x0B: CONF2/CTL2 (range, set/reset, soft reset bit 7)
- 0x0D: Hidden init register (write 0x40)
- 0x29: XYZ sign/unlock register (write 0x06)

CONF1 (0x0A) bits: [7:6]=DSR, [5:4]=OSR, [3:2]=ODR, [1:0]=MODE
MODE: 00=Suspend, 01=Normal, 10=Single, 11=Continuous

Purpose:
- Heading detection
- Navigation correction
- Used along with GPS for orientation

Interface:
I2C (works with STM32 internal pull-ups, external pull-ups NOT needed)

Connection:
SCL → PB6
SDA → PB7

Status: Purchased

---

## GPS Module

Module: GY-NEO6MV2 (u-blox NEO-6M GPS chipset)

Specs:
- Receiver: u-blox NEO-6M
- Sensitivity: -161 dBm (tracking)
- Positioning accuracy: <2500mm (2.5m)
- Flash memory: 24C32 EEPROM (32Kb) for config storage
- Antenna: Built-in ceramic + external active antenna included
- Protocol: NMEA standard output
- Features: Real-time 3D positioning, velocity output, LED indicator

Purpose:
- Position tracking (latitude, longitude)
- Waypoint navigation
- Return-to-home capability
- Speed and altitude data

Interface:
UART (TTL serial), default baud rate 9600

Connection:
GPS TX → PA10 (UART1 RX)
GPS RX → PA9  (UART1 TX)
VCC → 5V  (IMPORTANT: must be 5V, not 3.3V — module has onboard LDO regulator)
GND → GND

IMPORTANT: Power from 5V pin, NOT 3.3V. The GY-NEO6MV2 needs ~45mA during
satellite acquisition. The STM32 3.3V LDO cannot supply enough current and
causes the GPS to boot-loop continuously. 5V comes from USB directly (500mA).

Driver notes:
- Use Serial1 directly (STM32 core already defines it — do NOT redeclare HardwareSerial)
- Set pins explicitly: Serial1.setRx(PA10); Serial1.setTx(PA9); before Serial1.begin()
- Parse $GPGGA (fix, satellites, lat/lon/alt) and $GPRMC (speed, course, fix status)
- Also handles $GNGGA / $GNRMC variants
- NMEA checksum validated (XOR between $ and *)
- Coordinate format: DDMM.MMMM → decimal degrees conversion
- DO NOT send cold start commands ($PMTK104 or UBX cold start) — erases almanac EEPROM
- After almanac wipe: 10–15 min cold start needed outdoors
- After first fix: warm start in 30–60 sec; hot start (same day) in < 5 sec

Verified location: Pune, Maharashtra, India (18.5337°N, 73.9501°E)
Verified altitude: ~565m
Verified 3D fix with 4 satellites (PRN 02, 10, 31, 26)

Status: Purchased and working

---

# Sensors Not Purchased Yet

These sensors are planned for later stages of the drone development.

---

## IMU (Accelerometer + Gyroscope)

Module: MPU-6050

Purpose:
- Detect drone orientation
- Measure acceleration
- Stabilization of drone flight

Interface: I2C (address 0x68)
Connection: SCL → PB6, SDA → PB7

Status: Purchased and working

---

## Barometer (Altitude Sensor)

Module: BMP280

Purpose:
- Measure altitude
- Improve flight stability
- Used for altitude hold

Interface: I2C (address 0x76, CSB→3.3V, SDO→GND)

Status: Purchased and working

---

## Camera Module

Candidate:
Raspberry Pi Camera Module 3

Purpose:
- Computer vision
- Object detection
- Video recording

Connected to:
Jetson Orin Nano

Status: Not purchased yet

Priority: Medium

---

## Telemetry Radio

Purpose:
- Long distance communication
- Send telemetry data to ground station
- Receive commands

Typical range:
1–3 km

Examples:
433 MHz SiK Telemetry
915 MHz Telemetry Radio

Status: Not purchased yet

Priority: HIGH

---

## LiDAR Sensor (Advanced Phase)

Example:
Livox MID-360

Purpose:
- 3D environment mapping
- Obstacle avoidance
- Autonomous navigation

Note:
Very expensive and not required for initial prototype.

Status: Not purchased yet

Priority: Low (Future phase)

---

# Components Planned but Not Yet Purchased

## Companion Computer

Board:
Jetson Orin Nano

Purpose:
- AI processing
- Object detection
- Vision navigation

Status: Not purchased yet

---

## FPV Video System

Purpose:
- Live video transmission
- Manual monitoring

Options:
Analog FPV
Digital FPV

Status: Not purchased yet

---

# Battery System

Battery type:
4S LiPo Battery

Reason:
- Good balance of power
- Lower cost compared to 6S
- Compatible with most ESC systems

Status: Planned (not purchased yet)

---

# Procurement Summary

Purchased Components:
- STM32F411CEU6 development board
- MPU-6050 IMU (I2C 0x68) — working
- BMP280 barometer (I2C 0x76) — working
- QMC5883P compass module (GY-271, sold as HMC5883L but actually QMC5883P at 0x2C) — working
- GPS NEO-6M module (UART1 PA10/PA9, 5V power) — working, 3D fix confirmed

Not Yet Purchased:
- Telemetry radio
- Jetson Orin Nano
- Camera module
- FPV system
- LiDAR
- Battery
# Next Plan (saved 2026-12-22, not started)


Goal: a live 3D "aw" demo now, and a proven estimator before the custom FC ever drives motors.

## Plan: Sensors (owned, working)
- MPU-6050 IMU (0x68), BMP280 baro (0x76), QMC5883P compass (0x2C), NEO-6M GPS (3D fix) on the STM32F411 Black Pill.
- ELRS receiver: named in the FC notes but not in the purchase list; confirm before relying on it.

## Plan: Step 0: make the code testable
- Fusion code as plain C, no Arduino headers, so it builds on the Mac and on the STM32.
- Fix the broken host tests (old `../<module>.h` includes, Arduino.h): add an Arduino stub and correct paths.

## Plan: Step 1: live 3D attitude view (about a week)
- Mahony (or Madgwick) filter: gyro + accel + tilt-compensated compass, at 200-500 Hz on the STM32.
- Calibrate gyro bias, accel offsets, compass hard/soft iron.
- STM32 sends attitude over UART; an ESP32 (MAVLink-bridge style) forwards it over Wi-Fi.
- Web page with a 3D drone that copies the board's tilt in real time.
- Done when: tilt in hand matches on screen, yaw drift small over 5 minutes at rest.

## Plan: Step 2: estimator vs ArduPilot EKF3 (the R&D)
- Mount the sensor board on the S500 next to the Pixhawk; log raw sensors + estimates to SD or over Wi-Fi.
- Fly normally on the Pixhawk (VLOS, green zone, usual rules).
- Align by GPS time; compare roll/pitch/yaw and altitude against the Pixhawk log.
- Done when: roll/pitch error within a few degrees in flight; know where it fails (vibration, yaw).

## Plan: Step 3: altitude and position fusion
- Baro + accel complementary/Kalman filter for altitude and climb rate (altitude hold input).
- Add GPS for position; test short GPS dropouts with IMU dead reckoning.

## Plan: Later, side builds
- Variometer (BMP280 + desk-bot speaker), pocket compass/altimeter on the OLED.
- Hand-tilt control of a simulated drone (ArduPilot SITL on Anvil) only.

## Plan: Where it lives
- `IOT/stm32_flight_controller/` (repo FC.git, personal SSH alias); commit and push each verified step.

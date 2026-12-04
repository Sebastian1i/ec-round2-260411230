# Demo and Acceptance Record

## STM32 4-DOF Robotic Arm

### 1. Development Environment

- MCU: STM32F103C8T6
- IDE: STM32CubeIDE 2.3.0
- Firmware framework: STM32 HAL
- Build system: CubeIDE build and CMake + Ninja project configuration
- Compiler: ARM GNU Toolchain 14.3.1
- Debug interface: ST-Link / SWD

### 2. Completed Development and Verification

| Item | Status | Record |
|---|---|---|
| STM32 board initialization and debugging | Completed | Board-level debugging performed |
| Servo PWM generation | Implemented; partial hardware test | TIM2, four PWM channels configured; three-servo feasibility test documented |
| Mechanical arm assembly | Completed | Four-DOF mechanical structure assembled |
| MPU6050 communication | Tested | I2C device detected; WHO_AM_I verified |
| MPU6050 initialization | Tested | Sensor initialization successful |
| Gyroscope calibration | Tested | Bias calibration performed |
| Accelerometer angle calculation | Tested | Pitch and roll response verified |
| Debug build | Passed | STM32CubeIDE Debug Clean Build: 0 errors, 0 warnings |
| Release build | Passed with evidence limitation | Release incremental build log: 0 errors, 0 warnings; a separate complete Clean-build log was not retained |
| Release firmware download | Passed | ST-Link programmed 56,332 bytes at 0x08000000; Download verified successfully |
| Firmware startup observation | Basic observation passed | Project owner reported no obvious abnormal behavior after resuming execution |

### 3. Final Servo Calibration Reference

Pulse-width values are in microseconds (μs).

| Servo | Function | Minimum | Maximum |
|---|---|---:|---:|
| A1 | Right shoulder | 1200 | 1900 |
| A2 | Base rotation | 500 | 2500 |
| A3 | Left shoulder | 1500 | 1900 |
| A4 | Gripper | 900 | 1000 |

Refer to FINAL_PWM_CALIBRATION.md for the detailed calibration record.

### 4. Release Build Size

Release arm-none-eabi-size output:

- text: 29,880 bytes
- data: 488 bytes
- bss: 7,384 bytes
- Flash estimate (text + data): 30,368 bytes
- RAM estimate (data + bss): 7,872 bytes

These figures are the linker size report, not a measurement of runtime stack/heap high-water usage.

### 5. Remaining Acceptance Checks

The following items must not be considered passed until verified on the actual integrated hardware:

- Complete four-servo coordinated operation and safe full travel
- Four-channel PWM frequency/pulse-width error and repeatability measurements
- Actual 200 Hz interpolation, axis synchronization and missed-tick behavior
- Gripper opening and closing under normal operating conditions
- Physical zero repeatability after power cycling
- Limit-event reporting through the agreed protocol
- MPU6050 disconnect fault response and recovery
- USB CDC protocol interoperability with the assessment host
- 10-minute communication stability and USB reconnect recovery
- Power topology, common ground, IO levels and protection checks
- Complete demonstration sequence and final integrated acceptance test

### 6. Demonstration Procedure

1. Inspect the mechanical structure and wiring.
2. Keep servo power disconnected during initial MCU/USB checks.
3. Power the MCU and verify startup behavior.
4. Check sensor initialization and MPU6050 readings.
5. Verify servo outputs only within the documented safe pulse-width ranges.
6. Connect the assessment host and verify USB CDC communication when available.
7. Execute the integrated motion demonstration under supervision.
8. Record abnormal behavior and corrective actions.

### 7. Acceptance Statement

The project has completed Debug Clean Build, a Release build with a successful incremental-build log, Release firmware programming and download verification. Basic MPU6050 communication, calibration and angle-direction checks have prior test records.

These results do not establish that all task-book quantitative targets or full integrated functions have passed. Items in Section 5 require actual hardware and assessment-host verification.

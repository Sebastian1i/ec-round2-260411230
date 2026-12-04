\# Demo and Acceptance Record



\## STM32 4-DOF Robotic Arm



\### 1. Development Environment



\- MCU: STM32F103C8T6

\- IDE: STM32CubeIDE 2.3.0

\- Firmware framework: STM32 HAL

\- Build system: CMake + Ninja

\- Compiler: ARM GNU Toolchain 14.3.1

\- Debug interface: ST-Link / SWD



\### 2. Completed Development and Verification



| Item | Status | Record |

|---|---|---|

| STM32 board initialization and debugging | Completed | Board-level debugging performed |

| Servo PWM generation | Completed | TIM2, four PWM channels configured |

| Three-servo feasibility test | Completed | Three-servo test documented |

| Mechanical arm assembly | Completed | Four-DOF mechanical structure assembled |

| MPU6050 communication | Completed | I2C device detected; WHO\_AM\_I verified |

| MPU6050 initialization | Completed | Sensor initialization successful |

| Gyroscope calibration | Completed | Bias calibration performed |

| Accelerometer angle calculation | Completed | Pitch and roll response verified |

| CMake configuration | Passed | Debug preset configured successfully |

| Independent CMake build | Passed | ELF, HEX and BIN generated successfully |



\### 3. Final Servo Calibration Reference



Pulse-width values are in microseconds (μs).



| Servo | Function | Minimum | Maximum |

|---|---|---:|---:|

| A1 | Right shoulder | 1200 | 1900 |

| A2 | Lower rotating joint | 500 | 2500 |

| A3 | Left shoulder | 1500 | 1900 |

| A4 | Gripper | 500 | 2500 |



Refer to `FINAL\_PWM\_CALIBRATION.md` for the detailed calibration record.



\### 4. Build Results



Independent CMake Debug build:



\- Configuration: Successful

\- Compilation: Successful

\- Linking: Successful

\- ELF generated

\- HEX generated

\- BIN generated

\- MAP generated



Memory usage reported by the build:



\- RAM: 7,872 bytes / 20 KB (38.44%)

\- Flash: 35,772 bytes / 64 KB (54.58%)



The build reported unused-parameter warnings in USB middleware and HAL source files. No build errors occurred.



\### 5. Remaining Acceptance Checks



The following items must not be considered passed until verified on the actual hardware:



\- Complete four-servo coordinated operation

\- Full motion range and mechanical interference checks

\- Gripper opening and closing under normal operating conditions

\- MPU6050-assisted motion behavior in the complete control loop

\- USB CDC communication with the host computer

\- Complete demonstration sequence

\- Final integrated acceptance test



\### 6. Demonstration Procedure



1\. Inspect the mechanical structure and wiring.

2\. Power the MCU and servo power supply.

3\. Connect the ST-Link for debugging if required.

4\. Check sensor initialization and MPU6050 readings.

5\. Verify servo outputs within the documented safe pulse-width ranges.

6\. Verify host communication through USB CDC.

7\. Execute the integrated motion demonstration.

8\. Record any abnormal behavior and corrective actions.



\### 7. Acceptance Statement



The project has successfully completed independent CMake configuration, compilation and linking. Core hardware development and MPU6050 communication and angle-measurement tests have been completed.



Items listed as remaining acceptance checks require actual integrated hardware verification before the project can be declared fully accepted.


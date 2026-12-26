
| Supported Targets | ESP32 | ESP32-S2 | ESP32-S3 |
| ----------------- | ----- | -------- | -------- |

# ULP Pulse Counting Project

This project demonstrates ultra-low-power pulse counting using the ULP FSM coprocessor on ESP32-family chips. It counts pulses on a GPIO while the main CPU is running or in deep sleep, and saves results to NVS.

## Features
- ULP RISC-V pulse counting on GPIO21. A falling edge counts immediately.
  After either edge, the ULP ignores changes for about two seconds (80 sampling
  intervals of 20 ms sleep plus 5 ms input settling). It sleeps between samples
  and checks the wakeup threshold at the end of the falling-edge debounce window.
- Deep sleep and wakeup on pulse threshold
- NVS storage of pulse count
- Battery voltage monitoring
- Fast bootloader wakeup
- GPIO event simulation

## Hardware Requirements
- ESP32, ESP32-S2, or ESP32-S3 development board
- Active-low input from a switch or pulse generator on GPIO21

## Source Overview
- `main/pulse_cnt_main.c`: Main application logic
- `main/battery.c`: Battery monitoring
- `main/ulp/`: ULP assembly source files
- `pytest_ulp_fsm.py`: Automated hardware tests

## Configuration

Project configuration is managed using ESP-IDF's `menuconfig` utility. You can set options such as ULP wakeup period, GPIO pin selection, battery thresholds, bootloader behavior, and network settings.

Wi-Fi SSID/password and MQTT broker details must also be configured via `menuconfig` under the relevant networking and MQTT sections. This ensures your device can connect to your network and publish pulse data.

To configure:
1. Run:
	```
	idf.py menuconfig
	```
2. Navigate through the menu to adjust:
	- ULP wakeup period
	- GPIO pin for pulse input
	- Battery voltage threshold
	- Bootloader options (e.g., skip validation in deep sleep)
3. Save and exit. Your settings will be stored in `sdkconfig`.

You can also edit `sdkconfig.defaults` for default values.

---
## Build & Flash
1. Install ESP-IDF and set up your environment
2. Build the project:
	```
	idf.py build
	```
3. Flash to your device:
	```
	idf.py -p <PORT> flash
	```

## Running the Project
1. Connect your board to your computer
2. Open serial monitor:
	```
	idf.py -p <PORT> monitor
	```
3. Pull GPIO21 low and release it, allowing over two seconds at each level.
4. Observe pulse counting, deep sleep, and wakeup events in the serial output

## Example Output
```
Not ULP wakeup, initializing ULP
Entering deep sleep

ULP wakeup, saving pulse count
Read pulse count from NVS:   384
Pulse count from ULP:     5
Wrote updated pulse count to NVS:   389
Entering deep sleep
... (repeats)
```

## Testing
Automated hardware tests are provided in `pytest_ulp_fsm.py` using the `pytest-embedded` framework.

### To run tests:
1. Install dependencies:
	```
	pip install pytest pytest-embedded pytest-embedded-idf
	```
2. Connect your device and ensure firmware is flashed
3. Run:
	```
	pytest pytest_ulp_fsm.py
	```

## Power Consumption
With default configuration (20ms ULP wakeup period), average current in deep sleep on ESP32 is ~16uA.

![CurrentConsumption](image/ulp_power_graph.png)

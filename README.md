# ESP32 Smart Helmet Firmware

This repository contains the firmware for an ESP32-based Smart Helmet, built using the ESP-IDF framework. The smart helmet is designed to enhance rider safety by integrating multiple environmental, biological, and positional sensors, along with a web-based dashboard for real-time monitoring and alert management.

## Features

- **Accident Detection**: Uses an MPU9250 IMU (I2C) with multi-sample averaging and a configurable threshold to detect sudden impacts or falls (accidents) reliably.
- **Alcohol Detection**: Integrates an MQ-3 alcohol sensor with dynamic baseline calibration, noise filtering, and a configurable threshold to detect alcohol consumption.
- **Helmet Wear Detection**: Employs a TCRT5000 IR sensor with debounce logic to verify if the rider is actually wearing the helmet.
- **Location Tracking**: Integrates a NEO-M9N GPS module via UART to parse NMEA sentences and provide real-time location data.
- **Web Dashboard**: An embedded web server that serves an HTML/CSS dashboard (`index.html`) to display live telemetry, sensor statuses, and an accident counter.
- **Emergency Alerts & Controls**: Features an active buzzer for auditory alerts, and a physical push button for manually resetting accident states and alarms.

## Hardware Configuration (Pin Mapping)

| Component | ESP32 Pin | Interface/Type |
| :--- | :--- | :--- |
| **MPU9250 (IMU)** | GPIO21 (SDA), GPIO22 (SCL) | I2C |
| **NEO-M9N (GPS)** | GPIO4 (TX), GPIO5 (RX) | UART |
| **MQ-3 (Alcohol)** | GPIO34 | Analog (ADC) |
| **TCRT5000 (IR)** | GPIO26 | Digital Input |
| **Active Buzzer** | GPIO25 | Digital Output |
| **Push Button** | GPIO27 | Digital Input (Reset) |

## Prerequisites

- [ESP-IDF framework](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/get-started/) (v5.x or newer is recommended, supports v6.0)
- An ESP32 development board.
- The hardware components listed in the configuration table above.

## Build and Flash

1. **Set up the ESP-IDF environment**:
   Open an ESP-IDF terminal and export the necessary tools.
   ```bash
   . $IDF_PATH/export.sh
   ```

2. **Configure the Project**:
   If needed, you can modify configuration parameters using menuconfig (e.g., WiFi credentials if hardcoded or configurable).
   ```bash
   idf.py menuconfig
   ```

3. **Build the Firmware**:
   Compile the source code.
   ```bash
   idf.py build
   ```

4. **Flash to the ESP32**:
   Connect your ESP32 to your computer and flash the firmware. Replace `/dev/ttyUSB0` or `COM3` with your actual serial port.
   ```bash
   idf.py -p (PORT) flash
   ```

5. **Monitor Serial Output**:
   To view debugging and telemetry logs:
   ```bash
   idf.py -p (PORT) monitor
   ```

## Project Structure

- `main/`: Contains the primary application source code (`main.c`), the web dashboard (`index.html`), and component build instructions (`CMakeLists.txt`).
- `CMakeLists.txt`: Root CMake configuration file.

## Usage

1. **Power On**: Upon booting, the system initializes sensors and connects to WiFi (or sets up an AP, depending on your configuration). It spends roughly 20 seconds calibrating the MQ-3 sensor.
2. **Wear Detection**: Ensure the helmet is worn (IR sensor triggered). 
3. **Web Dashboard**: Access the ESP32's IP address through a web browser to view the live dashboard.
4. **Alarms**: In case of a detected accident (high g-force) or high alcohol levels, the buzzer will trigger, and the dashboard will update. You can press the physical push button to reset the accident state.

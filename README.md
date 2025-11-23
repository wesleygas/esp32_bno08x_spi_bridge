# ESP32-C3 BNO08x SPI Bridge Firmware

This repository contains the PlatformIO firmware for an ESP32-C3 to act as a high-speed SPI bridge for the BNO086 IMU. It reads sensor data via I2C (handling clock stretching and SHTP protocol) and streams it to a Master device (e.g., NVIDIA Jetson, Raspberry Pi) via SPI.

This firmware is designed to work with the [ros_bno08x_spi_bridge](https://github.com/wesleygas/ros_bno08x_spi_bridge) ROS2 node.

## Hardware Setup

### Pinout (ESP32-C3)

| Signal | ESP32-C3 Pin | Description |
| :--- | :--- | :--- |
| **MOSI** | GPIO 6 | SPI Master Out Slave In |
| **MISO** | GPIO 5 | SPI Master In Slave Out |
| **SCK** | GPIO 4 | SPI Clock |
| **SS** | GPIO 7 | SPI Slave Select |
| **SDA** | GPIO 8 | I2C Data (BNO086) |
| **SCL** | GPIO 9 | I2C Clock (BNO086) |
| **INT** | GPIO 3 | BNO086 Interrupt |
| **RST** | GPIO 10 | BNO086 Reset |

### BNO086 Configuration
- **I2C Address**: `0x4B` (Default)
- **I2C Clock**: 300 kHz

## Data Protocol

The ESP32 acts as an **SPI Slave**. The Master should configure the SPI bus as follows:
- **Mode**: 0 (CPOL=0, CPHA=0)
- **Clock Speed**: Up to 4 MHz supported (tested)
- **Transaction Size**: 60 Bytes

### Data Structure
The data is streamed as a packed binary structure (Little Endian):

```cpp
struct __attribute__((packed)) IMUData {
  float quatI;
  float quatJ;
  float quatK;
  float quatReal;
  float quatRadianAccuracy;
  float accelX;
  float accelY;
  float accelZ;
  float gyroX;
  float gyroY;
  float gyroZ;
  float magX;
  float magY;
  float magZ;
  uint32_t timestamp; // ESP32 millis()
};
```

**Total Size**: 60 Bytes

### Timestamping
The `timestamp` field is updated whenever **any** new sensor event (Rotation, Accel, Gyro, or Mag) is received from the BNO086. This ensures the timestamp reflects the most recent data update, minimizing jitter for high-frequency sensors.

## Building and Flashing

This project uses **PlatformIO**.

1.  Install [PlatformIO](https://platformio.org/).
2.  Clone this repository.
3.  Connect your ESP32-C3.
4.  Upload the firmware:
    ```bash
    pio run --target upload
    ```

## Dependencies
- [SparkFun BNO08x Arduino Library](https://github.com/sparkfun/SparkFun_BNO08x_Arduino_Library)
- [ESP32SPISlave](https://github.com/hideakitai/ESP32SPISlave)

# MPU-6050 Library for CH32V003j4m6

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![Platform: CH32V003](https://img.shields.io/badge/Platform-CH32V003-blue.svg)](http://www.wch-ic.com/products/CH32V003.html)

This library provides a complete interface for the MPU-6050 6-axis motion tracking device (3-axis accelerometer and 3-axis gyroscope) using the CH32V003j4m6 microcontroller.

## Features

- Complete 6-axis motion sensing (accelerometer and gyroscope)
- Temperature sensor readings
- Configurable measurement ranges:
  - Accelerometer: ±2g, ±4g, ±8g, ±16g
  - Gyroscope: ±250°/s, ±500°/s, ±1000°/s, ±2000°/s
- Digital low-pass filter configuration
- Power management functions
- Simple calibration capabilities
- Measurement units in g (acceleration) and °/s (gyroscope)

## Installation

1. Add this library to your PlatformIO project's `lib` folder
2. Include the header file in your project: `#include "mpu6050.h"`

## Usage

```c
#include "ch32v003fun.h"
#include "uart.h"
#include "mpu6050.h"

int main() {
    SystemInit();

    // Initialize UART with 115200 baud rate
    UART_Init(115200);
    UART_SendString("MPU6050 Test\r\n");

    // Initialize MPU6050
    if(!mpu6050_init()) {
        UART_SendString("MPU6050 initialization failed!\r\n");
        while(1);
    }

    UART_SendString("MPU6050 initialized successfully\r\n");

    // Set ranges
    mpu6050_setAccelRange(MPU6050_ACCEL_FS_4G);  // ±4g acceleration range
    mpu6050_setGyroRange(MPU6050_GYRO_FS_500);   // ±500 °/s gyroscope range
    mpu6050_setDLPFBandwidth(MPU6050_DLPF_BW_42); // 42Hz low-pass filter

    char buffer[64];

    while(1) {
        mpu6050_data_t sensor_data;

        if(mpu6050_readData(&sensor_data)) {
            UART_SendString("MPU6050 Readings:\r\n");

            // Format and send accelerometer data
            UART_SendString("Accelerometer (g):\r\n");

            int16_t ax_int = (int16_t)(sensor_data.accel_x * 100);
            sprintf(buffer, "X: %s%d.%02d\r\n", (ax_int < 0 ? "-" : ""),
                    abs(ax_int) / 100, abs(ax_int) % 100);
            UART_SendString(buffer);

            int16_t ay_int = (int16_t)(sensor_data.accel_y * 100);
            sprintf(buffer, "Y: %s%d.%02d\r\n", (ay_int < 0 ? "-" : ""),
                    abs(ay_int) / 100, abs(ay_int) % 100);
            UART_SendString(buffer);

            int16_t az_int = (int16_t)(sensor_data.accel_z * 100);
            sprintf(buffer, "Z: %s%d.%02d\r\n", (az_int < 0 ? "-" : ""),
                    abs(az_int) / 100, abs(az_int) % 100);
            UART_SendString(buffer);

            // Format and send gyroscope data
            UART_SendString("Gyroscope (°/s):\r\n");

            int16_t gx_int = (int16_t)(sensor_data.gyro_x * 100);
            sprintf(buffer, "X: %s%d.%02d\r\n", (gx_int < 0 ? "-" : ""),
                    abs(gx_int) / 100, abs(gx_int) % 100);
            UART_SendString(buffer);

            int16_t gy_int = (int16_t)(sensor_data.gyro_y * 100);
            sprintf(buffer, "Y: %s%d.%02d\r\n", (gy_int < 0 ? "-" : ""),
                    abs(gy_int) / 100, abs(gy_int) % 100);
            UART_SendString(buffer);

            int16_t gz_int = (int16_t)(sensor_data.gyro_z * 100);
            sprintf(buffer, "Z: %s%d.%02d\r\n", (gz_int < 0 ? "-" : ""),
                    abs(gz_int) / 100, abs(gz_int) % 100);
            UART_SendString(buffer);

            // Format and send temperature data
            int16_t temp_int = (int16_t)(sensor_data.temp * 100);
            sprintf(buffer, "Temperature: %s%d.%02d °C\r\n", (temp_int < 0 ? "-" : ""),
                    abs(temp_int) / 100, abs(temp_int) % 100);
            UART_SendString(buffer);

            UART_SendString("\r\n");
        }

        Delay_Ms(1000);
    }
}
```

## Connections

- VCC → 3.3V
- GND → GND
- SCL → PC2
- SDA → PC1
- AD0 → GND (for I2C address 0x68) or VCC (for address 0x69)
- INT → Not connected (optional, can be used for interrupts)

## Function Reference

### Initialization
- `bool mpu6050_init(void)`: Initialize the MPU-6050 sensor

### Configuration
- `bool mpu6050_setAccelRange(mpu6050_accel_range_t range)`: Set accelerometer range
- `bool mpu6050_setGyroRange(mpu6050_gyro_range_t range)`: Set gyroscope range
- `bool mpu6050_setDLPFBandwidth(mpu6050_dlpf_bandwidth_t bandwidth)`: Set digital low-pass filter bandwidth

### Reading Data
- `bool mpu6050_readData(mpu6050_data_t* data)`: Read processed acceleration, gyroscope, and temperature data
- `bool mpu6050_readRawData(mpu6050_raw_data_t* data)`: Read raw sensor data
- `float mpu6050_readTemperature(void)`: Read only temperature data

### Power Management
- `void mpu6050_powerDown(void)`: Put the sensor in sleep mode
- `void mpu6050_powerUp(void)`: Wake up the sensor from sleep mode

### Miscellaneous
- `bool mpu6050_testConnection(void)`: Test if the sensor is responding
- `bool mpu6050_calibrate(void)`: Perform a simple calibration

## License
MIT License

## Author

**Shakir Abdo**
- GitHub: [@shakir-abdo](https://github.com/shakir-abdo)
- Email: shicolare1@gmail.com

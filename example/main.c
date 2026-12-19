#include <stdio.h>
#include <stdlib.h>
#include "ch32v003fun.h"
#include "mpu6050.h"

int main() {
    SystemInit();

    printf("=== MPU6050 6-Axis IMU Sensor Test ===\r\n");

    // Initialize MPU6050 (uses hardcoded PC1=SDA, PC2=SCL)
    if (!mpu6050_init()) {
        printf("ERROR: MPU6050 initialization failed!\r\n");
        printf("Check connections:\r\n");
        printf("- VCC to 3.3V\r\n");
        printf("- GND to GND\r\n");
        printf("- SDA to PC1 (Pin 5)\r\n");
        printf("- SCL to PC2 (Pin 6)\r\n");
        while (1);
    }

    printf("MPU6050 initialized successfully\r\n");

    // Configure sensor ranges
    mpu6050_setAccelRange(MPU6050_ACCEL_FS_4G);    // ±4g acceleration range
    mpu6050_setGyroRange(MPU6050_GYRO_FS_500);     // ±500 °/s gyroscope range
    mpu6050_setDLPFBandwidth(MPU6050_DLPF_BW_42);  // 42Hz low-pass filter

    printf("Sensor configuration complete\r\n");
    printf("Reading sensor data...\r\n\r\n");

    while (1) {
        mpu6050_data_t sensor_data;

        if (mpu6050_readData(&sensor_data)) {
            printf("MPU6050 Readings:\r\n");
            
            // Convert float to integer for display (x100 for 2 decimal places)
            // This is needed because CH32V003 printf doesn't support float formatting
            int16_t ax = (int16_t)(sensor_data.accel_x * 100);
            int16_t ay = (int16_t)(sensor_data.accel_y * 100);
            int16_t az = (int16_t)(sensor_data.accel_z * 100);
            
            int16_t gx = (int16_t)(sensor_data.gyro_x * 100);
            int16_t gy = (int16_t)(sensor_data.gyro_y * 100);
            int16_t gz = (int16_t)(sensor_data.gyro_z * 100);
            
            int16_t temp = (int16_t)(sensor_data.temp * 100);
            
            printf("Accelerometer (g): X=%d.%02d, Y=%d.%02d, Z=%d.%02d\r\n", 
                   ax/100, abs(ax%100), ay/100, abs(ay%100), az/100, abs(az%100));
            printf("Gyroscope (°/s): X=%d.%02d, Y=%d.%02d, Z=%d.%02d\r\n", 
                   gx/100, abs(gx%100), gy/100, abs(gy%100), gz/100, abs(gz%100));
            printf("Temperature: %d.%02d°C\r\n", temp/100, abs(temp%100));
            printf("\r\n");
        } else {
            printf("Failed to read MPU6050 data\r\n");
        }

        Delay_Ms(1000);  // Read every second
    }
}

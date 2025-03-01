#include "ch32v003fun.h"
#include "mpu6050.h"
#include "uart.h"

int main() {
    SystemInit();

    // Initialize UART with 115200 baud rate
    UART_Init(115200);
    UART_SendString("MPU6050 Test\r\n");

    // Initialize MPU6050
    if (!mpu6050_init()) {
        UART_SendString("MPU6050 initialization failed!\r\n");
        while (1);
    }

    UART_SendString("MPU6050 initialized successfully\r\n");

    // Set ranges
    mpu6050_setAccelRange(MPU6050_ACCEL_FS_4G);    // ±4g acceleration range
    mpu6050_setGyroRange(MPU6050_GYRO_FS_500);     // ±500 °/s gyroscope range
    mpu6050_setDLPFBandwidth(MPU6050_DLPF_BW_42);  // 42Hz low-pass filter

    char buffer[64];

    while (1) {
        mpu6050_data_t sensor_data;

        if (mpu6050_readData(&sensor_data)) {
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
            sprintf(buffer, "Temperature: %s%d.%02d °C\r\n",
                    (temp_int < 0 ? "-" : ""), abs(temp_int) / 100,
                    abs(temp_int) % 100);
            UART_SendString(buffer);

            UART_SendString("\r\n");
        }

        Delay_Ms(1000);
    }
}

#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>
#include <stdint.h>

#include "ch32fun.h"

// MPU6050 I2C Address
#define MPU6050_ADDR 0x68  // Default address when AD0 pin is grounded

// MPU6050 Registers
#define MPU6050_SMPLRT_DIV 0x19    // Sample Rate Divider
#define MPU6050_CONFIG 0x1A        // Configuration
#define MPU6050_GYRO_CONFIG 0x1B   // Gyroscope Configuration
#define MPU6050_ACCEL_CONFIG 0x1C  // Accelerometer Configuration
#define MPU6050_MOT_THR 0x1F       // Motion detection threshold
#define MPU6050_MOT_DUR 0x20       // Motion detection duration
#define MPU6050_FIFO_EN 0x23       // FIFO Enable
#define MPU6050_INT_PIN 0x37       // Interrupt Pin
#define MPU6050_INT_ENABLE 0x38    // Interrupt Enable
#define MPU6050_INT_STATUS 0x3A    // Interrupt Status
#define MPU6050_ACCEL_XOUT_H 0x3B  // Accelerometer X-axis High Byte
#define MPU6050_ACCEL_XOUT_L 0x3C  // Accelerometer X-axis Low Byte
#define MPU6050_ACCEL_YOUT_H 0x3D  // Accelerometer Y-axis High Byte
#define MPU6050_ACCEL_YOUT_L 0x3E  // Accelerometer Y-axis Low Byte
#define MPU6050_ACCEL_ZOUT_H 0x3F  // Accelerometer Z-axis High Byte
#define MPU6050_ACCEL_ZOUT_L 0x40  // Accelerometer Z-axis Low Byte
#define MPU6050_TEMP_OUT_H 0x41    // Temperature High Byte
#define MPU6050_TEMP_OUT_L 0x42    // Temperature Low Byte
#define MPU6050_GYRO_XOUT_H 0x43   // Gyroscope X-axis High Byte
#define MPU6050_GYRO_XOUT_L 0x44   // Gyroscope X-axis Low Byte
#define MPU6050_GYRO_YOUT_H 0x45   // Gyroscope Y-axis High Byte
#define MPU6050_GYRO_YOUT_L 0x46   // Gyroscope Y-axis Low Byte
#define MPU6050_GYRO_ZOUT_H 0x47   // Gyroscope Z-axis High Byte
#define MPU6050_GYRO_ZOUT_L 0x48   // Gyroscope Z-axis Low Byte
#define MPU6050_PWR_MGMT_1 0x6B    // Power Management 1
#define MPU6050_PWR_MGMT_2 0x6C    // Power Management 2
#define MPU6050_WHO_AM_I 0x75      // Who Am I (Device ID)

// Gyroscope Full-Scale Range settings
typedef enum {
    MPU6050_GYRO_FS_250 = 0x00,   // ±250 °/s
    MPU6050_GYRO_FS_500 = 0x08,   // ±500 °/s
    MPU6050_GYRO_FS_1000 = 0x10,  // ±1000 °/s
    MPU6050_GYRO_FS_2000 = 0x18   // ±2000 °/s
} mpu6050_gyro_range_t;

// Accelerometer Full-Scale Range settings
typedef enum {
    MPU6050_ACCEL_FS_2G = 0x00,  // ±2g
    MPU6050_ACCEL_FS_4G = 0x08,  // ±4g
    MPU6050_ACCEL_FS_8G = 0x10,  // ±8g
    MPU6050_ACCEL_FS_16G = 0x18  // ±16g
} mpu6050_accel_range_t;

// Low Pass Filter settings
typedef enum {
    MPU6050_DLPF_BW_256 = 0x00,
    MPU6050_DLPF_BW_188 = 0x01,
    MPU6050_DLPF_BW_98 = 0x02,
    MPU6050_DLPF_BW_42 = 0x03,
    MPU6050_DLPF_BW_20 = 0x04,
    MPU6050_DLPF_BW_10 = 0x05,
    MPU6050_DLPF_BW_5 = 0x06
} mpu6050_dlpf_bandwidth_t;

// High Pass Filter settings
typedef enum {
    MPU6050_DHPF_BW_DISABLE = 0x00,
    MPU6050_DHPF_BW_5 = 0x01,
    MPU6050_DHPF_BW_2_5 = 0x02,
    MPU6050_DHPF_BW_1_25 = 0x03,
    MPU6050_DHPF_BW_0_63 = 0x04,
    MPU6050_DHPF_BW_HOLD = 0x06,
} mpu6050_dhpf_bandwidth_t;

// Sensor data structure
typedef struct {
    float accel_x;  // Acceleration in g
    float accel_y;
    float accel_z;
    float temp;    // Temperature in °C
    float gyro_x;  // Angular velocity in °/s
    float gyro_y;
    float gyro_z;
} mpu6050_data_t;

// Raw sensor data structure
typedef struct {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t temp;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} mpu6050_raw_data_t;

typedef enum mpu6050_sleep_mode_t {
    MPU6050_MODE_ACTIVE = 0xFF,     // Fully functional
    MPU6050_MODE_CYCLE_1_25 = 0x00, // Accel-only, reading at 1.25 Hz
    MPU6050_MODE_CYCLE_5 = 0x01,    // Accel-only, reading at 5 Hz
    MPU6050_MODE_CYCLE_20 = 0x02,   // Accel-only, reading at 20 Hz
    MPU6050_MODE_CYCLE_50 = 0x03,   // Accel-only, reading at 50 Hz
} mpu6050_sleep_mode_t;

// Setup
bool mpu6050_init(void); // **MUST** be called > 200ms post-boot
bool mpu6050_setAccelRange(mpu6050_accel_range_t range);
bool mpu6050_setGyroRange(mpu6050_gyro_range_t range);
bool mpu6050_setDLPFBandwidth(mpu6050_dlpf_bandwidth_t bandwidth);
bool mpu6050_setDHPFBandwidth(mpu6050_dhpf_bandwidth_t bandwidth);
bool mpu6050_testConnection(void);
bool mpu6050_setMotionThreshold(uint8_t threshold);

// Read
bool mpu6050_readData(mpu6050_data_t* data);
bool mpu6050_readRawData(mpu6050_raw_data_t* data);
float mpu6050_readTemperature(void);
bool mpu6050_readMotionInterrupt(void);

// Power Management
void mpu6050_powerDown(void);
void mpu6050_powerUp(void);
void mpu6050_setSleepMode(mpu6050_sleep_mode_t mode);

// I2C communication functions
bool i2c_write(uint8_t addr, uint8_t reg, uint8_t data);
bool i2c_read_multi(uint8_t addr, uint8_t reg, uint8_t* data, uint8_t len);

#endif  // MPU6050_H
